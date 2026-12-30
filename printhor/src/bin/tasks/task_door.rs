//! The safety door (GRBL's): opened (its input, or the byte `0x84`), the motion slows down to a
//! standstill in a feed hold, the laser/spindle and the coolant go off and, with a spindle, Z is raised
//! (the parking). Closed, the cycle start (`~`) brings everything back and the motion goes on from where
//! it stood. The states of the reports are GRBL's (see [Door]).
//!
//! A homing and a probing cannot be held: the machine halts. A jog is cancelled.
//!
//! The position reported meanwhile is the one the motion goes on from, not the parked one. A stop while
//! Z is parked loses it (a homing is needed).
use crate::hwa;
use crate::motion::feed_hold;
use crate::processing::{GCodeProcessor, HaltReason, grbl};
use crate::tasks::task_inputs;
use crate::tasks::task_stepper::{aborted_since, aborts};
use core::sync::atomic::{AtomicBool, AtomicU8, Ordering};
use embassy_time::{Duration, Instant, Timer};
use hwa::EventFlags;
use hwa::controllers::ToolActions;

const PERIOD: Duration = Duration::from_millis(10);

/// How much the parking raises Z (mm), once homed and with a spindle (`$32=0`). 0: no parking
#[cfg(all(feature = "with-homing", feature = "with-z-axis"))]
#[const_env::env_item("PARKING_LIFT_MM")]
const PARKING_LIFT_MM: f32 = 0.0;

/// The time the spindle takes to its speed before the motion goes on (ms). Not for a laser
#[const_env::env_item("SAFETY_DOOR_SPINDLE_DELAY_MS")]
#[cfg_attr(feature = "with-spindle-vfd", allow(unused))]
const SAFETY_DOOR_SPINDLE_DELAY_MS: u32 = 4000;

/// The same for the coolant
#[const_env::env_item("SAFETY_DOOR_COOLANT_DELAY_MS")]
const SAFETY_DOOR_COOLANT_DELAY_MS: u32 = 1000;

/// The scenarios park, and do not wait as long
const SIMULATED: bool = cfg!(any(test, feature = "integration-test"));

const fn delay_ms(ms: u32) -> u32 {
    if SIMULATED { 300 } else { ms }
}

fn probing() -> bool {
    #[cfg(all(feature = "with-homing", feature = "with-z-axis"))]
    return crate::processing::probing::active();
    #[cfg(not(all(feature = "with-homing", feature = "with-z-axis")))]
    false
}

/// The state of an opened door
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u8)]
pub enum Door {
    /// Closed again: it waits for the cycle start
    Ready = 1,
    /// Stopped, and the door is open
    Ajar = 2,
    /// Stopping and parking
    Parking = 3,
    /// Coming back
    Restoring = 4,
}

impl Door {
    pub fn report(self) -> &'static str {
        match self {
            Door::Ready => "<Door:0",
            Door::Ajar => "<Door:1",
            Door::Parking => "<Door:2",
            Door::Restoring => "<Door:3",
        }
    }
}

static STATE: AtomicU8 = AtomicU8::new(0);
static REQUESTED: AtomicBool = AtomicBool::new(false);
static START: AtomicBool = AtomicBool::new(false);

/// The state of the door (`None`: nothing going on)
pub fn state() -> Option<Door> {
    match STATE.load(Ordering::Acquire) {
        1 => Some(Door::Ready),
        2 => Some(Door::Ajar),
        3 => Some(Door::Parking),
        4 => Some(Door::Restoring),
        _ => None,
    }
}

fn set_state(state: Option<Door>) {
    STATE.store(state.map_or(0, |s| s as u8), Ordering::Release);
}

/// The byte `0x84`: as if the door opened and closed. The motion is held right now
pub fn request() {
    REQUESTED.store(true, Ordering::Release);
}

/// The cycle start (`~`), only with the door closed and the machine stopped
pub fn cycle_start() {
    if state() == Some(Door::Ready) {
        START.store(true, Ordering::Release);
    }
}

/// Whether the door input says open
fn open() -> bool {
    task_inputs::active(task_inputs::Role::Door)
}

/// Waits to turn a tool on until the door is done. `false`: a stop came meanwhile
pub async fn allows(actions: &ToolActions) -> bool {
    let on = actions.cutter.is_some_and(|c| c.is_on())
        || [actions.coolant_mist, actions.coolant_flood].into_iter().flatten().any(|s| s.is_on());
    let begun = aborts();
    while on && state().is_some() {
        if aborted_since(begun) {
            return false;
        }
        Timer::after(PERIOD).await;
    }
    true
}

/// The tool is under the part (`G87`): Z is not raised. A stop leaves it there, until the homing, the end of
/// a program or that of the next of these cycles
static UNDER: AtomicBool = AtomicBool::new(false);

pub fn set_under(on: bool) {
    UNDER.store(on, Ordering::Release);
}

/// Why the sequence of the door ended before its time: a stop, or an alarm
struct Stopped;

struct Sequence<'a> {
    processor: &'a GCodeProcessor,
    /// The stops before it began
    begun: u32,
    /// What was on, to come back
    tools: ToolActions,
    /// How much Z is raised now
    #[cfg(all(feature = "with-homing", feature = "with-z-axis"))]
    parked: hwa::math::Real,
}

impl Sequence<'_> {
    async fn check(&self) -> Result<(), Stopped> {
        match aborted_since(self.begun) || self.processor.event_bus.has_flags(EventFlags::SYS_ALARM).await {
            true => Err(Stopped),
            false => Ok(()),
        }
    }

    async fn run(&mut self) -> Result<(), Stopped> {
        self.stand_still().await?;
        self.tools = grbl::suspend_tools();
        loop {
            set_state(Some(Door::Parking));
            self.park().await?;
            self.wait_for_start().await?;
            set_state(Some(Door::Restoring));
            if self.restore().await? {
                return Ok(());
            }
            // Opened again
            let _ = grbl::suspend_tools();
        }
    }

    async fn stand_still(&self) -> Result<(), Stopped> {
        while self.processor.event_bus.has_flags(EventFlags::MOVING).await && !feed_hold::held() {
            self.check().await?;
            Timer::after(PERIOD).await;
        }
        self.check().await
    }

    async fn wait_for_start(&self) -> Result<(), Stopped> {
        START.store(false, Ordering::Release);
        loop {
            self.check().await?;
            // Opened and closed again: nothing else to do
            REQUESTED.store(false, Ordering::Release);
            match open() {
                true => {
                    START.store(false, Ordering::Release);
                    set_state(Some(Door::Ajar));
                }
                false if START.load(Ordering::Acquire) => return Ok(()),
                false => set_state(Some(Door::Ready)),
            }
            Timer::after(PERIOD).await;
        }
    }

    /// `false`: the door opened meanwhile
    async fn restore(&mut self) -> Result<bool, Stopped> {
        let driver = &hwa::controllers::motion_control::STEP_DRIVER;
        let spindle = hwa::controllers::spindle_mode() && self.tools.cutter.is_some();
        // The spindle up to its speed before it touches the part. The laser comes last, with the motion:
        // it would burn a spot
        if spindle {
            driver.apply_tools_now(&ToolActions { cutter: self.tools.cutter, ..ToolActions::NONE });
            #[cfg(not(feature = "with-spindle-vfd"))]
            if !self.wait(delay_ms(SAFETY_DOOR_SPINDLE_DELAY_MS)).await? {
                return Ok(false);
            }
            #[cfg(feature = "with-spindle-vfd")]
            if !self.spindle_turns().await? {
                return Ok(false);
            }
        }
        self.unpark().await?;
        if self.tools.coolant_mist.is_some() || self.tools.coolant_flood.is_some() {
            driver.apply_tools_now(&ToolActions { cutter: None, ..self.tools });
            if !self.wait(delay_ms(SAFETY_DOOR_COOLANT_DELAY_MS)).await? {
                return Ok(false);
            }
        }
        if open() || REQUESTED.load(Ordering::Acquire) {
            return Ok(false);
        }
        if !spindle && self.tools.cutter.is_some() {
            driver.apply_tools_now(&ToolActions { cutter: self.tools.cutter, ..ToolActions::NONE });
        }
        Ok(true)
    }

    /// The spindle is at its speed again. `false`: the door opened meanwhile
    #[cfg(feature = "with-spindle-vfd")]
    async fn spindle_turns(&self) -> Result<bool, Stopped> {
        use crate::tasks::task_vfd;
        let end = Instant::now() + Duration::from_millis(task_vfd::SPEED_TIMEOUT_MS.into());
        loop {
            if !self.wait(20).await? {
                return Ok(false);
            }
            if task_vfd::at_speed() {
                return Ok(true);
            }
            if Instant::now() > end {
                self.processor.emergency_stop(HaltReason::SpindleSpeed).await;
                return Err(Stopped);
            }
        }
    }

    /// `false`: the door opened meanwhile
    async fn wait(&self, ms: u32) -> Result<bool, Stopped> {
        let end = Instant::now() + Duration::from_millis(ms.into());
        while Instant::now() < end {
            self.check().await?;
            if open() || REQUESTED.load(Ordering::Acquire) {
                return Ok(false);
            }
            Timer::after(PERIOD).await;
        }
        Ok(true)
    }

    #[cfg(all(feature = "with-homing", feature = "with-z-axis"))]
    async fn park(&mut self) -> Result<(), Stopped> {
        use hwa::math::{self, CoordSel, Real};
        // The windows queued before the hold, and the ones an input shaper delays
        let settled = Instant::now() + Duration::from_micros(u64::from(feed_hold::SETTLE_US) + 50_000);
        while Instant::now() < settled {
            self.check().await?;
            Timer::after(PERIOD).await;
        }
        let planner = &self.processor.motion_planner;
        let status = planner.motion_status();
        let position = status.get_current_position();
        let (_, top) = planner.motion_config().get_logical_travel();
        let lift = match (position.world_pos.get_coord(CoordSel::Z), top.get_coord(CoordSel::Z)) {
            (Some(z), Some(top))
                if position.is_set
                    && status.homed_axes().contains(CoordSel::Z)
                    && hwa::controllers::spindle_mode()
                    && !UNDER.load(Ordering::Acquire)
                    && self.parked.is_zero() =>
            {
                Real::from_f32(if SIMULATED { 5.0 } else { PARKING_LIFT_MM }).min(top - z)
            }
            _ => math::ZERO,
        };
        if lift.is_defined_positive() {
            self.parked = lift;
            if !planner.motion_driver().lock().await.park_z(planner.motion_config(), lift).await {
                return Err(Stopped);
            }
        }
        Ok(())
    }

    #[cfg(all(feature = "with-homing", feature = "with-z-axis"))]
    async fn unpark(&mut self) -> Result<(), Stopped> {
        let planner = &self.processor.motion_planner;
        if self.parked.is_defined_positive() {
            let down = -self.parked;
            if !planner.motion_driver().lock().await.park_z(planner.motion_config(), down).await {
                return Err(Stopped);
            }
            self.parked = hwa::math::ZERO;
        }
        Ok(())
    }

    #[cfg(not(all(feature = "with-homing", feature = "with-z-axis")))]
    async fn park(&mut self) -> Result<(), Stopped> {
        Ok(())
    }

    #[cfg(not(all(feature = "with-homing", feature = "with-z-axis")))]
    async fn unpark(&mut self) -> Result<(), Stopped> {
        Ok(())
    }
}

#[embassy_executor::task(pool_size = 1)]
pub async fn task_door(processor: GCodeProcessor) -> ! {
    loop {
        Timer::after(PERIOD).await;
        let flags = processor.event_bus.get_status().await;
        if flags.contains(EventFlags::SYS_ALARM) {
            REQUESTED.store(false, Ordering::Release);
            continue;
        }
        if !open() && !REQUESTED.load(Ordering::Acquire) {
            continue;
        }
        // The tap is in the hole: it comes out first
        if crate::motion::overrides::tapping() {
            continue;
        }
        REQUESTED.store(false, Ordering::Release);
        if flags.contains(EventFlags::HOMING) || probing() {
            processor.emergency_stop(HaltReason::SafetyDoor).await;
            continue;
        }
        set_state(Some(Door::Parking));
        if flags.contains(EventFlags::MOVING) && grbl::jogging() {
            processor.cancel_jog().await;
        }
        let mut sequence = Sequence {
            processor: &processor,
            begun: aborts(),
            tools: ToolActions::NONE,
            #[cfg(all(feature = "with-homing", feature = "with-z-axis"))]
            parked: hwa::math::ZERO,
        };
        feed_hold::request(true);
        match sequence.run().await {
            Ok(()) => feed_hold::request(false),
            Err(Stopped) => {
                #[cfg(all(feature = "with-homing", feature = "with-z-axis"))]
                if !sequence.parked.is_zero() {
                    // Z is not where the motion stood
                    processor.motion_planner.motion_status().invalidate_position();
                    processor.write_all("[MSG:Stopped while parked: home the machine]\n").await;
                }
            }
        }
        set_state(None);
    }
}
