//! The step streams of the MKS Robin Nano V1.2 (`step-engine-dma`): each motor plays its steps from
//! a ring of absolute times, one per edge (see [hwa::step_streams]).
//!
//! No STEP pin of the board is an output of a free timer, but the DMA2 of the STM32F103 writes the
//! GPIO ports (APB2). So the STEP pins stay GPIO outputs, and **TIM8 runs free** with a frozen
//! compare per motor. At a match:
//! - **the DMA writes the edge** into the `BSRR` of the port, at its time whatever the CPU is
//!   doing: the pin alternately set and reset (a circular buffer of two words);
//! - **the compare interrupt** (`TIM8_CC`, level 0) loads the next time of the motor's ring. Held
//!   off (a critical section), it delays nothing unless the next step is due meanwhile: a time
//!   already past goes a few counts ahead.
//!
//! | Motor | STEP | Compare of TIM8 | DMA2 channel (RM0008 Table 79) |
//! |---|---|---|---|
//! | E | PD6 | `CC1` | 3 |
//! | X | PE3 | `CC2` | 5 |
//! | Y | PE0 | `CC3` | 1 |
//! | Z | PB5 | `CC4` | 2 |
//!
//! - **The time** of the engine is in counts of 2⁻⁶ of a tick, which are no whole number of clocks
//!   at 72 MHz (28.125 at 40 kHz). TIM8 counts 8/9 of one, a whole number for every tick of whole
//!   microseconds (25 clocks at 40 kHz): a time `t` is `⌊9t/8⌋` of TIM8 ([timer_time]), and
//!   [StreamHw::now] goes the other way. TIM8 wraps every 22.7 ms at 40 kHz, far beyond what the
//!   engine writes ahead.
//! - **The engine's interrupt** is TIM6, one-shot, level 1: the interrupt of the streams preempts
//!   it. The other interrupts of the board go below it (`irq_priority`).
//! - **The DIR pins**, the enables and the tools are written by the engine's interrupt at their time.
//!
//! No conflict with the other functions of the board: TIM6, TIM8 and these DMA2 channels are free
//! (the SDIO is polled).
use core::sync::atomic::{AtomicU32, Ordering};
use embassy_stm32::interrupt::InterruptExt;
use embassy_stm32::pac;
use hwa::step_engine::StepPulseMode;
use hwa::step_streams::{COUNTS_PER_TICK, MOTORS, Ring, StreamHw, Width};
use printhor_hwa_common as hwa;

/// The step mode (`STEP_PULSE_MODE`): `edge` (one edge per step: the TMC2209 with `dedge`, which
/// `with-trinamic` sets) or `pulsed` (a pulse per step: every driver)
#[cfg(feature = "with-trinamic")]
#[const_env::env_item("STEP_PULSE_MODE")]
const STEP_PULSE_MODE: &str = "edge";
/// The step mode (`STEP_PULSE_MODE`): `pulsed` (a pulse per step), or `edge` (one edge per step,
/// only for drivers that step on both edges: `dedge`)
#[cfg(not(feature = "with-trinamic"))]
#[const_env::env_item("STEP_PULSE_MODE")]
const STEP_PULSE_MODE: &str = "pulsed";

/// What the engine was measured to keep up with, all the motors together (`MAX_STEP_RATE`, steps/s;
/// `0`: no cap), edge mode: X and Y at the limit of the 40 kHz step clock (2026-12-28, a bare board
/// on a logic analyzer), on plan, the host answered as at rest
#[cfg(feature = "with-trinamic")]
#[const_env::env_item("MAX_STEP_RATE")]
pub(super) const MAX_STEP_RATE: u32 = 78_000;
/// What the engine was measured to keep up with, all the motors together (`MAX_STEP_RATE`, steps/s;
/// `0`: no cap), pulsed (two interrupts per step): clean at 66 K, an underrun at 80 K
#[cfg(not(feature = "with-trinamic"))]
#[const_env::env_item("MAX_STEP_RATE")]
pub(super) const MAX_STEP_RATE: u32 = 64_000;

/// The width of a step pulse, `pulsed` mode (`STEP_PULSE_WIDTH_NS`, nanoseconds): the high time,
/// and as much low time after it at least. Half a tick at least (12.5 µs at 40 kHz): the interrupt
/// loads the fall
#[const_env::env_item("STEP_PULSE_WIDTH_NS")]
const STEP_PULSE_WIDTH_NS: u32 = 2_000;

/// The entries of each motor's ring (`STEP_ENGINE_RING_ENTRIES`, a power of two), four bytes each
/// (64: 1 KB the four). The steps of a motor at its fastest (a step per tick) between two
/// interrupts of the engine, with room to spare: 64 at least pulsed (two entries per step), 32 in
/// edge mode
#[const_env::env_item("STEP_ENGINE_RING_ENTRIES")]
const STEP_ENGINE_RING_ENTRIES: usize = 64;

const LEN: usize = STEP_ENGINE_RING_ENTRIES;
const MASK: u32 = LEN as u32 - 1;

const fn pulse_mode(name: &str) -> StepPulseMode {
    match name.as_bytes() {
        b"edge" => StepPulseMode::Edge,
        b"pulsed" => StepPulseMode::Pulsed,
        _ => panic!("STEP_PULSE_MODE: `edge` or `pulsed`"),
    }
}

const MODE: StepPulseMode = pulse_mode(STEP_PULSE_MODE);

#[cfg(not(feature = "with-trinamic"))]
const _: () = assert!(
    !matches!(MODE, StepPulseMode::Edge),
    "STEP_PULSE_MODE=edge needs drivers that step on both edges (the TMC2209's dedge, set by with-trinamic)"
);

/// The clock of TIM8 (APB2) and TIM6 (twice PCLK1): the system clock
const TIMER_HZ: u32 = <super::Contract as hwa::HwiContract>::PROCESSOR_SYS_CK_MHZ;
const TICK_HZ: u32 = <super::Contract as hwa::HwiContract>::STEP_PLANNER_CLOCK_FREQUENCY;

/// The counts of the timers in a tick: 9 for each 8 of the engine's (see [timer_time])
const TIMER_COUNTS_PER_TICK: u32 = COUNTS_PER_TICK / 8 * 9;

const _: () = assert!(
    1_000_000 % TICK_HZ == 0 && TIMER_HZ % (TICK_HZ * TIMER_COUNTS_PER_TICK) == 0,
    "STEP_PLANNER_CLOCK_FREQUENCY (step-engine-dma): 1 MHz divided by a whole number (40000, 50000, 62500, 100000...)"
);
const _: () = assert!(
    TICK_HZ <= 100_000,
    "STEP_PLANNER_CLOCK_FREQUENCY (step-engine-dma): 100 kHz at most (an interrupt per step)"
);

/// The prescaler of both timers
const PSC: u32 = TIMER_HZ / (TICK_HZ * TIMER_COUNTS_PER_TICK) - 1;
const _: () = assert!(PSC <= u16::MAX as u32, "STEP_PLANNER_CLOCK_FREQUENCY: too slow for the prescaler");

/// The shortest time between two edges of a motor, counts (half a tick, 12.5 µs at 40 kHz): the
/// interrupt loads the next time within it, unless a critical section holds it off
const GAP: u32 = COUNTS_PER_TICK / 2;

/// A pulse (pulsed: the high time, and the low time after it at least), counts
const PULSE_COUNTS: u32 = {
    let counts = (STEP_PULSE_WIDTH_NS as u64 * (TICK_HZ * COUNTS_PER_TICK) as u64).div_ceil(1_000_000_000) as u32;
    if counts > GAP { counts } else { GAP }
};
const _: () = assert!(
    matches!(MODE, StepPulseMode::Edge) || 2 * PULSE_COUNTS <= COUNTS_PER_TICK,
    "STEP_PULSE_WIDTH_NS: a tick of the step clock holds the pulse and as much low time"
);

/// A time already past goes this far ahead of the counter (counts of TIM8): what the interrupt
/// takes from the read of the counter to the write of the compare
const AHEAD: u16 = 3;

/// A time this far behind the counter at most (counts of TIM8, 1.4 ms at 40 kHz) is past. The guard
/// of a ring ([hwa::step_streams::guard]) reads as `0x2000` behind: never taken for one (it is
/// loaded, and the engine parks the motor long before the counter comes to it)
const PAST: u16 = 0x1000;

/// Between two edges of a motor at least (counts of TIM8): [StreamHw::MIN_GAP], less what the
/// rounding of two times takes
const CLEARANCE: u16 = {
    let gap = match MODE {
        StepPulseMode::Pulsed => PULSE_COUNTS,
        StepPulseMode::Edge => GAP,
    };
    (gap + gap / 8 - 1) as u16
};

/// The motors, as the engine indexes them (Z, 3, is the rest): the compare of TIM8 of each is the same index
const E: usize = 0;
const X: usize = 1;
const Y: usize = 2;

/// The motors of the board's axes
const HAS: [bool; MOTORS] = [
    cfg!(feature = "with-e-axis"),
    cfg!(feature = "with-x-axis"),
    cfg!(feature = "with-y-axis"),
    cfg!(feature = "with-z-axis"),
];

/// The STEP pin of each motor in its port ([port]): PD6, PE3, PE0, PB5
const STEP_PINS: [usize; MOTORS] = [6, 3, 0, 5];

/// The channel of DMA2 on the compare of each motor (from 0): `TIM8_CH1` 3, `CH2` 5, `CH3` 1, `CH4` 2
const DMA_CHANNELS: [usize; MOTORS] = [2, 4, 0, 1];

/// The words of `BSRR` each stream writes in turn: two of them, from the first (the pin low) or
/// the second (high) on
static EDGES: [[u32; 3]; MOTORS] = {
    let mut edges = [[0; 3]; MOTORS];
    let mut m = 0;
    while m < MOTORS {
        let set = 1 << STEP_PINS[m];
        edges[m] = [set, set << 16, set];
        m += 1;
    }
    edges
};

/// The port of the STEP pin of motor `m`
#[inline(always)]
fn port(m: usize) -> pac::gpio::Gpio {
    match m {
        E => pac::GPIOD,
        X | Y => pac::GPIOE,
        _ => pac::GPIOB,
    }
}

/// The level of the STEP pin of motor `m`
#[inline(always)]
fn level(m: usize) -> bool {
    port(m).odr().read().0 & (1 << STEP_PINS[m]) != 0
}

/// The bits of motor `m` in `TIMx_DIER`: `CCxIE` and `CCxDE`
const fn requests(m: usize) -> u32 {
    (1 << (m + 1)) | (1 << (m + 9))
}

/// The compare flags in `TIMx_SR`, and their enables in `TIMx_DIER`
const COMPARES: u32 = 0b1_1110;

/// The rings: written by the engine's interrupt only (zeros: in `.bss`)
struct RingsCell(core::cell::UnsafeCell<[[u32; LEN]; MOTORS]>);

// SAFETY: only the engine's interrupt writes them (see `StreamHw`); the streams' interrupt reads
unsafe impl Sync for RingsCell {}

static RINGS: RingsCell = RingsCell(core::cell::UnsafeCell::new([[0; LEN]; MOTORS]));

/// The slot of each ring the interrupt loads next (wrapping: the engine takes it modulo the ring)
static NEXT: [AtomicU32; MOTORS] = [const { AtomicU32::new(0) }; MOTORS];

/// The time in each compare, whole (the compare holds [timer_time] of it)
static LOADED: [AtomicU32; MOTORS] = [const { AtomicU32::new(0) }; MOTORS];

/// The last time [MksStreams::now] took as a reference, a multiple of 8 counts, and TIM8's at that
/// time: only the engine's interrupt reaches them
static REF_TIME: AtomicU32 = AtomicU32::new(0);
static REF_TIMER: AtomicU32 = AtomicU32::new(0);

/// A time of the engine as TIM8 counts it: `⌊9t/8⌋`, its low half. Exact across the wrap of `t`
/// (2³² is a multiple of 8, and 9/8 of it, of 2¹⁶)
#[inline(always)]
const fn timer_time(t: u32) -> u16 {
    t.wrapping_add(t >> 3) as u16
}

/// Sets the timers, the DMA streams and the interrupts up, and starts TIM8, once at boot (the
/// peripherals taken: nobody else uses them). The STEP pins are the GPIO outputs of the step
/// actuator, for good; every motor parked
pub fn init(
    _tim8: embassy_stm32::Peri<'static, embassy_stm32::peripherals::TIM8>,
    _tim6: embassy_stm32::Peri<'static, embassy_stm32::peripherals::TIM6>,
    _dma_e: embassy_stm32::Peri<'static, embassy_stm32::peripherals::DMA2_CH3>,
    _dma_x: embassy_stm32::Peri<'static, embassy_stm32::peripherals::DMA2_CH5>,
    _dma_y: embassy_stm32::Peri<'static, embassy_stm32::peripherals::DMA2_CH1>,
    _dma_z: embassy_stm32::Peri<'static, embassy_stm32::peripherals::DMA2_CH2>,
) {
    embassy_stm32::rcc::enable_and_reset::<embassy_stm32::peripherals::TIM8>();
    embassy_stm32::rcc::enable_and_reset::<embassy_stm32::peripherals::TIM6>();
    let (t8, t6) = (pac::TIM8, pac::TIM6);

    // TIM8: the whole range. Its compares as after the reset: frozen (a flag and its request, no
    // output), not preloaded, the DMA requests at the compare
    t8.psc().write_value(PSC as u16);
    t8.arr().write_value(pac::timer::regs::ArrCore(0xFFFF));
    t8.egr().write(|w| w.set_ug(true));
    t8.sr().write_value(pac::timer::regs::SrAdv(0));

    // TIM6: one-shot, its flag at the overflow only (not when it is reloaded)
    t6.psc().write_value(PSC as u16);
    t6.cr1().write(|w| {
        w.set_opm(true);
        w.set_urs(pac::timer::vals::Urs::COUNTER_ONLY);
    });
    t6.dier().write(|w| w.set_uie(true));

    // The streams: the edges into the ports (the clock of DMA2 is on since embassy's init)
    for m in 0..MOTORS {
        let ch = pac::DMA2.ch(DMA_CHANNELS[m]);
        ch.cr().write(|_| {});
        ch.par().write_value(port(m).bsrr().as_ptr() as u32);
    }

    t8.cr1().write(|w| w.set_cen(true));

    embassy_stm32::interrupt::TIM8_CC.set_priority(super::irq_priority::STEP_STREAMS);
    embassy_stm32::interrupt::TIM6.set_priority(super::irq_priority::STEP_ENGINE);
    // SAFETY: their handlers are below
    unsafe {
        embassy_stm32::interrupt::TIM8_CC.enable();
        embassy_stm32::interrupt::TIM6.enable();
    }
}

/// The step streams of the board ([StreamHw]): TIM8, its DMA streams and interrupt, and TIM6
pub struct MksStreams;

impl MksStreams {
    /// The stream of motor `m` off: no request, no interrupt, the DMA channel disabled
    #[inline(always)]
    fn disarm(m: usize) {
        pac::TIM8.dier().modify(|w| w.0 &= !requests(m));
        pac::DMA2.ch(DMA_CHANNELS[m]).cr().write(|_| {});
    }
}

impl StreamHw for MksStreams {
    const NEW: Self = Self;
    const MODE: StepPulseMode = MODE;
    const LEN: usize = LEN;
    /// The rings hold whole times (the interrupt converts them)
    const WIDTH: [Width; MOTORS] = [Width::Word; MOTORS];
    const PULSE: [u32; MOTORS] = [PULSE_COUNTS; MOTORS];
    const MIN_GAP: [u32; MOTORS] = [
        match MODE {
            StepPulseMode::Pulsed => PULSE_COUNTS,
            StepPulseMode::Edge => GAP,
        };
        MOTORS
    ];
    /// 100 µs at 40 kHz: the latency of the engine's interrupt (the critical sections of the tasks,
    /// the interrupt of the streams) and the setup time of the DIR pins it writes
    const LEAD: u32 = 4 * COUNTS_PER_TICK;

    /// The latest time whose [timer_time] TIM8 reached. Called once per turn of TIM8 at least while
    /// a train plays (the engine's interrupt comes every 16 ticks); stopped, the time may lose turns
    #[inline(always)]
    fn now(&self) -> u32 {
        let timer = pac::TIM8.cnt().read().cnt();
        let from = REF_TIMER.load(Ordering::Relaxed) as u16;
        let elapsed = timer.wrapping_sub(from) as u32;
        let (turns, rest) = (elapsed / 9, elapsed % 9);
        let time = REF_TIME.load(Ordering::Relaxed).wrapping_add(turns * 8);
        REF_TIME.store(time, Ordering::Relaxed);
        REF_TIMER.store(from.wrapping_add((turns * 9) as u16) as u32, Ordering::Relaxed);
        time.wrapping_add(rest.min(7))
    }

    #[inline(always)]
    fn ring(&mut self, motor: usize) -> Ring<'_> {
        // SAFETY: only the engine's interrupt holds the handle (see `StreamHw`)
        let rings = unsafe { &mut *RINGS.0.get() };
        Ring::Word(&mut rings[motor & (MOTORS - 1)])
    }

    #[inline(always)]
    fn read_index(&self, motor: usize) -> u32 {
        NEXT[motor & (MOTORS - 1)].load(Ordering::Relaxed) & MASK
    }

    #[inline(always)]
    fn compare(&self, motor: usize) -> u32 {
        LOADED[motor & (MOTORS - 1)].load(Ordering::Relaxed)
    }

    #[inline(always)]
    fn set_compare(&mut self, motor: usize, t: u32) {
        let m = motor & (MOTORS - 1);
        LOADED[m].store(t, Ordering::Relaxed);
        pac::TIM8.ccr(m).write_value(pac::timer::regs::Ccr1ch(timer_time(t) as u32));
    }

    fn park(&mut self, motor: usize, high: bool) {
        let m = motor & (MOTORS - 1);
        Self::disarm(m);
        port(m).bsrr().write_value(pac::gpio::regs::Bsrr(EDGES[m][!high as usize]));
    }

    fn unpark(&mut self, motor: usize) {
        let m = motor & (MOTORS - 1);
        let ch = pac::DMA2.ch(DMA_CHANNELS[m]);
        // The first edge from the level of the pin
        ch.cr().write(|_| {});
        ch.mar().write_value(&raw const EDGES[m][level(m) as usize] as u32);
        ch.ndtr().write(|w| w.set_ndt(2));
        ch.cr().write(|w| {
            w.set_dir(pac::bdma::vals::Dir::FROM_MEMORY);
            w.set_circ(true);
            w.set_minc(true);
            w.set_psize(pac::bdma::vals::Size::BITS32);
            w.set_msize(pac::bdma::vals::Size::BITS32);
            w.set_pl(pac::bdma::vals::Pl::VERY_HIGH);
            w.set_en(true);
        });
        // A stale flag would interrupt at once
        pac::TIM8.sr().write_value(pac::timer::regs::SrAdv(!(1 << (m + 1))));
        pac::TIM8.dier().modify(|w| w.0 |= requests(m));
    }

    fn set_event(&mut self, t: Option<u32>) {
        let t6 = pac::TIM6;
        t6.cr1().modify(|w| w.set_cen(false));
        t6.sr().write_value(pac::timer::regs::SrCore(0));
        let Some(t) = t else {
            return;
        };
        let ahead = t.wrapping_sub(self.now()) as i32;
        if ahead <= 0 {
            Self::pend();
            return;
        }
        // Farther than the timer reaches: the interrupt comes back sooner, and sets it again
        let ahead = (ahead as u32).min(0x7000);
        t6.arr().write_value(pac::timer::regs::ArrCore(ahead + (ahead >> 3)));
        t6.egr().write(|w| w.set_ug(true));
        t6.cr1().modify(|w| w.set_cen(true));
    }

    #[inline(always)]
    fn pend() {
        embassy_stm32::interrupt::TIM6.pend();
    }

    /// The STEP pins are GPIO outputs all along: only their levels (the step ticker may have
    /// stepped them)
    fn steps_to_timer(&mut self) -> u8 {
        let mut high = 0;
        for m in 0..MOTORS {
            Self::disarm(m);
            high |= ((HAS[m] && level(m)) as u8) << m;
        }
        high
    }
}

unsafe extern "Rust" {
    fn step_streams_irq();
}

/// The engine's interrupt: TIM6's one shot, or pended
#[unsafe(no_mangle)]
#[allow(non_snake_case)]
unsafe extern "C" fn TIM6() {
    pac::TIM6.sr().write_value(pac::timer::regs::SrCore(0));
    // SAFETY: the firmware's handler, called from this interrupt only
    unsafe { step_streams_irq() }
}

/// The interrupt of the streams: the compares that matched (the DMA wrote their edges). The next
/// time of each ring into its compare; a time not ahead of the counter, [AHEAD] of it
#[unsafe(no_mangle)]
#[allow(non_snake_case)]
unsafe extern "C" fn TIM8_CC() {
    let t8 = pac::TIM8;
    let mut matched = t8.sr().read().0 & t8.dier().read().0 & COMPARES;
    t8.sr().write_value(pac::timer::regs::SrAdv(!matched));
    while matched != 0 {
        let m = (matched.trailing_zeros() as usize - 1) & (MOTORS - 1);
        matched &= matched - 1;
        let next = NEXT[m].load(Ordering::Relaxed);
        // SAFETY: in range (masked); a slot the engine wrote before (it writes them ahead)
        let t = unsafe { RINGS.0.get().cast::<u32>().add(m * LEN + (next & MASK) as usize).read_volatile() };
        NEXT[m].store(next.wrapping_add(1), Ordering::Relaxed);
        LOADED[m].store(t, Ordering::Relaxed);
        // A step held off: the edge after it keeps its distance (the width of a pulse)
        let at = timer_time(t);
        let clear = (t8.ccr(m).read().0 as u16).wrapping_add(CLEARANCE);
        let at = if clear.wrapping_sub(at) < PAST { clear } else { at };
        let soon = t8.cnt().read().cnt().wrapping_add(AHEAD);
        let at = if soon.wrapping_sub(at) < PAST { soon } else { at };
        t8.ccr(m).write_value(pac::timer::regs::Ccr1ch(at as u32));
    }
}
