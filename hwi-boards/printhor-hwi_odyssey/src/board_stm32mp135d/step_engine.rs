//! The step engine (`step-engine-dma`): a timer plays the step pulses from a ring of entries that
//! circular DMA streams write into it and into the GPIO ports, instead of an interrupt per tick (see
//! [hwa::step_engine]). As that of the MKS Robin Nano V3.1:
//!
//! - **TIM8 sets the periods.** At each update (`DMA2` stream 1) a burst of 6 half-words loads `ARR`,
//!   `RCR`, `CCR1` (the event: its compare interrupt, `TIM8_CC`, is the engine's) and `CCR2`..`CCR4`,
//!   constant: the compares that trigger the ports.
//! - **One stream per port** (`DMA2` streams 2 to 4) writes its `BSRR` at a compare of each period: the
//!   ports D, F and E. The STEP and DIR pins stay GPIO outputs.
//!
//! The ring is in the SRAM of the DMA, which has no cache.
use embassy_stm32mp13 as hal;
use hal::dma::RingPlayer;
use hal::interrupt::Priority;
use hal::peripherals;
use hal::timer::burst::BurstTimer;
use hwa::step_engine::{BsrrEncoder, BsrrLayout, BsrrRing, Ccr, MASTER_WORDS, StepEngineHw, StepPulseMode, burst_slot, nibble_table};
use printhor_hwa_common as hwa;

use super::TIMER_HZ;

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

/// The width of a step pulse, `pulsed` mode (`STEP_PULSE_WIDTH_NS`, nanoseconds): the high time,
/// and as much low time after it at least. 2 µs covers every common driver (A4988 1 µs, DRV8825
/// 1.9 µs, TMC2209 100 ns)
#[const_env::env_item("STEP_PULSE_WIDTH_NS")]
const STEP_PULSE_WIDTH_NS: u32 = 2_000;

/// The setup and hold times of a DIR pin around a step edge (`STEP_DIR_HOLD_NS`, nanoseconds):
/// 1 µs covers every common driver (TMC2209 20 ns, A4988 200 ns, DRV8825 650 ns)
#[const_env::env_item("STEP_DIR_HOLD_NS")]
const STEP_DIR_HOLD_NS: u32 = 1_000;

/// The entries of the ring (`STEP_ENGINE_RING_ENTRIES`, a power of two): 24 bytes each, of the 32 KB of
/// the SRAM of the DMA
#[const_env::env_item("STEP_ENGINE_RING_ENTRIES")]
const STEP_ENGINE_RING_ENTRIES: usize = 256;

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

const TICK_HZ: u32 = <super::Contract as hwa::HwiContract>::STEP_PLANNER_CLOCK_FREQUENCY;
const _: () = assert!(
    TIMER_HZ % TICK_HZ == 0,
    "STEP_PLANNER_CLOCK_FREQUENCY (step-engine-dma): 208 MHz divided by a whole number (40000, 50000, 80000, 100000, 200000...): \
     a tick is a whole number of clocks of the timer"
);

/// Timer clocks of `ns` nanoseconds, rounded up
const fn clocks_of(ns: u32) -> u32 {
    (ns as u64 * TIMER_HZ as u64).div_ceil(1_000_000_000) as u32
}

const fn at_least(clocks: u32, min: u32) -> u32 {
    if clocks > min { clocks } else { min }
}

/// A pin of an axis of the build, `-1` without the axis
const fn pin(axis: bool, pin: i8) -> i8 {
    if axis { pin } else { -1 }
}

const X: bool = cfg!(feature = "with-x-axis");
const Y: bool = cfg!(feature = "with-y-axis");
const Z: bool = cfg!(feature = "with-z-axis");
const E: bool = cfg!(feature = "with-e-axis");

/// When the ports are written in each entry (timer clocks from its start): 0.5 µs, after the burst of
/// the update (6 transfers), so that a step edge does not wait for it
const PORT_AT: u16 = 104;

/// The writes of the ports in an entry done (timer clocks from its start): their compares, and
/// the transfers of their streams
const PORT_WRITTEN: u32 = PORT_AT as u32 + 40;

/// The ports, in the order of their streams (0: A)
const PORTS: [u8; 3] = [3, 5, 4];

/// The ports D, F and E ([BsrrLayout]). The pins of each table in the order E, X, Y, Z
pub struct Layout;

impl BsrrLayout for Layout {
    const MODE: StepPulseMode = MODE;
    const TICK_CLOCKS: u32 = TIMER_HZ / TICK_HZ;
    const PULSE_CLOCKS: u32 = at_least(clocks_of(STEP_PULSE_WIDTH_NS), Self::MIN_CLOCKS);
    /// After the ports are written (1 µs)
    const EVENT_OFFSET: u32 = 208;
    /// 1 µs: the burst and the port writes end well within it
    const MIN_CLOCKS: u32 = 208;
    const DIR_HOLD_CLOCKS: u32 = at_least(clocks_of(STEP_DIR_HOLD_NS), Self::MIN_CLOCKS);
    const DIR_SETUP_CLOCKS: u32 = clocks_of(STEP_DIR_HOLD_NS);
    /// 25 µs: the latency of the engine's interrupt (the critical sections of the tasks) to write
    /// the tools and the enables
    const LEAD_CLOCKS: u32 = TIMER_HZ / 40_000;
    const MASTER: [Ccr; 4] = [Ccr::Event, Ccr::Const(PORT_AT), Ccr::Const(PORT_AT), Ccr::Const(PORT_AT)];
    const PORT_CCR: &'static [usize] = &[1, 2, 3];
    const STEP_PINS: &'static [[u16; 16]] = &[
        nibble_table([pin(E, 3), pin(X, 4), -1, pin(Z, 5)]),
        nibble_table([-1, -1, pin(Y, 10), -1]),
        nibble_table([-1, -1, -1, -1]),
    ];
    const DIR_PINS: &'static [[u16; 16]] = &[
        nibble_table([pin(E, 11), -1, -1, -1]),
        nibble_table([-1, -1, -1, pin(Z, 9)]),
        nibble_table([-1, pin(X, 10), pin(Y, 14), -1]),
    ];
}
/// Every pin above, by port
const PINS: [u16; 3] = [1 << 3 | 1 << 4 | 1 << 5 | 1 << 11, 1 << 9 | 1 << 10, 1 << 10 | 1 << 14];

/// The encoder of the ring
pub type Encoder = BsrrEncoder<Layout, STEP_ENGINE_RING_ENTRIES, 3>;

type Ring = BsrrRing<STEP_ENGINE_RING_ENTRIES, 3>;

/// The ring the DMA plays: written by the engine's interrupt only
#[repr(C, align(8))]
struct RingCell(core::cell::UnsafeCell<core::mem::MaybeUninit<Ring>>);

// SAFETY: only the engine's interrupt writes it (see `StepEngineHw`); the DMA reads it
unsafe impl Sync for RingCell {}

/// In the memory of the DMA, which nothing loads: [init] writes it first
#[unsafe(link_section = ".sram")]
static RING: RingCell = RingCell(core::cell::UnsafeCell::new(core::mem::MaybeUninit::uninit()));

const _: () = assert!(
    MASTER_WORDS * STEP_ENGINE_RING_ENTRIES <= u16::MAX as usize,
    "STEP_ENGINE_RING_ENTRIES: the DMA counts the words of the ring in 16 bits"
);
const _: () = assert!(MASTER_WORDS == hal::timer::burst::BURST);

/// The streams: DMA2, 1 for the burst and 2 to 4 for the ports
const BURST_STREAM: u8 = 9;
const PORT_STREAMS: [u8; 3] = [10, 11, 12];

/// Sets the timer, the DMA streams and the engine's interrupt up, once at boot (the peripherals
/// taken: nobody else uses them). The STEP and DIR pins are the GPIO outputs of the step actuator
pub fn init(
    tim8: hal::Peri<'static, peripherals::TIM8>,
    burst: hal::Peri<'static, peripherals::DMA2_CH1>,
    port_d: hal::Peri<'static, peripherals::DMA2_CH2>,
    port_f: hal::Peri<'static, peripherals::DMA2_CH3>,
    port_e: hal::Peri<'static, peripherals::DMA2_CH4>,
    priority: Priority,
) {
    // SAFETY: before the engine starts: nobody else has it
    unsafe { (*RING.0.get()).write(<Encoder as hwa::step_engine::TrainEncoder>::RING) };
    let timer = BurstTimer::new(tim8, priority);
    timer.burst_player(burst);
    timer.port_player(port_d, 2, PORTS[0]);
    timer.port_player(port_f, 3, PORTS[1]);
    timer.port_player(port_e, 4, PORTS[2]);
    for (port, pins) in PORTS.into_iter().zip(PINS) {
        hal::dma::open_pins(port, pins);
    }
}

/// The step engine of the board ([StepEngineHw]): TIM8 and its DMA streams
pub struct OdysseyStepEngine;

impl OdysseyStepEngine {
    // SAFETY: of both: [init] has set them up before the engine starts
    const TIMER: BurstTimer<peripherals::TIM8> = unsafe { BurstTimer::steal() };
    const BURST: RingPlayer<u16> = unsafe { RingPlayer::steal(BURST_STREAM) };

    fn ports() -> [RingPlayer<u32>; 3] {
        // SAFETY: as above
        PORT_STREAMS.map(|id| unsafe { RingPlayer::steal(id) })
    }
}

impl StepEngineHw for OdysseyStepEngine {
    const NEW: Self = Self;
    type Encoder = Encoder;

    #[inline(always)]
    fn ring(&mut self) -> &mut Ring {
        // SAFETY: only the engine's interrupt holds the handle (see `StepEngineHw`), and [init] wrote it
        unsafe { (*RING.0.get()).assume_init_mut() }
    }

    fn start(&mut self) {
        let ring = self.ring();
        // Entry 0 to the active registers, entry 1 to the preload ones (the burst plays from entry
        // 2 on: the first slot of the ring). The ports from entry 0: written at their compares
        Self::TIMER.load(
            ring.master[burst_slot(0, STEP_ENGINE_RING_ENTRIES)],
            ring.master[burst_slot(1, STEP_ENGINE_RING_ENTRIES)],
        );
        // SAFETY: the ring is static, in the memory of the DMA
        unsafe {
            Self::BURST.start(ring.master.as_ptr().cast(), (MASTER_WORDS * STEP_ENGINE_RING_ENTRIES) as u16);
            for (player, port) in Self::ports().iter().zip(ring.ports.iter()) {
                player.start(port.as_ptr(), STEP_ENGINE_RING_ENTRIES as u16);
            }
        }
        Self::TIMER.start();
    }

    fn stop(&mut self) {
        // The writes of the ports of the entry playing done first (the engine may stop at the
        // start of the STOP, which ends a pulse): their compares passed, and the transfers
        let mut spins = 256;
        while spins > 0 && Self::TIMER.count() < PORT_WRITTEN {
            spins -= 1;
        }
        Self::TIMER.stop_counter();
        // A burst in flight ends first (6 transfers at most): the timer would keep the index of
        // the register it reached
        let mut spins = 256;
        while spins > 0 && !Self::BURST.remaining().is_multiple_of(MASTER_WORDS as u32) {
            spins -= 1;
        }
        Self::TIMER.stop_requests();
        Self::BURST.stop();
        Self::ports().iter().for_each(RingPlayer::stop);
    }

    /// From the burst's stream: 6 half-words per entry, the burst of entry `n + 1` loaded while
    /// `n` plays
    #[inline(always)]
    fn active_index(&self) -> u32 {
        let words = (MASTER_WORDS * STEP_ENGINE_RING_ENTRIES) as u32;
        ((words - Self::BURST.remaining()) / MASTER_WORDS as u32) & (STEP_ENGINE_RING_ENTRIES as u32 - 1)
    }

    #[inline(always)]
    fn pend() {
        BurstTimer::<peripherals::TIM8>::pend();
    }

    /// The levels of the STEP pins (edge mode: the next step is the other edge) from the output
    /// registers of the ports: the step ticker may have stepped them since the last train
    fn sync(&mut self, encoder: &mut Encoder) {
        encoder.sync_levels(PORTS.map(hal::gpio::port_output));
    }
}

unsafe extern "Rust" {
    fn step_engine_irq(event: bool);
}

/// The engine's interrupt: the event compare of TIM8, or pended
#[unsafe(no_mangle)]
#[allow(non_snake_case)]
extern "C" fn TIM8_CC() {
    let event = OdysseyStepEngine::TIMER.take_event();
    // SAFETY: the firmware's handler, called from this interrupt only
    unsafe { step_engine_irq(event) }
}
