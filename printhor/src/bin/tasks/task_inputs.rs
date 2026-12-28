//! The control inputs of the machine: buttons and switches that act as the real-time commands of GRBL.
//! Each board names its own (`StepActuatorTrait::control_inputs`), and the build says what each one does
//! (`CONTROL_INPUT_<n>_ROLE`, see [Role]).
//!
//! An input counts once two readings in a row agree (a spike is no order).
use crate::hwa;
use crate::processing::{GCodeProcessor, HaltReason};
use core::sync::atomic::{AtomicU8, Ordering};
use embassy_time::{Duration, Timer};
use hwa::{CommChannel, EventFlags};

const PERIOD: Duration = Duration::from_millis(5);

/// What an input does
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u8)]
pub enum Role {
    /// The board has it, the machine does not use it
    Unused = 0,
    /// The soft reset (Ctrl-X)
    Reset = 1,
    /// The machine halts, and stays halted while it is active
    EmergencyStop = 2,
    /// The feed hold (`!`)
    Hold = 3,
    /// The safety door (see `tasks::task_door`)
    Door = 4,
    /// The cycle start (`~`)
    Start = 5,
}

const fn role(n: u8) -> Role {
    match n {
        0 => Role::Unused,
        1 => Role::Reset,
        2 => Role::EmergencyStop,
        3 => Role::Hold,
        4 => Role::Door,
        5 => Role::Start,
        _ => panic!("CONTROL_INPUT_<n>_ROLE: 0 (unused), 1 (reset), 2 (emergency stop), 3 (hold), 4 (door) or 5 (start)"),
    }
}

/// What the control inputs do: 0 nothing, 1 reset, 2 emergency stop, 3 feed hold, 4 safety door, 5 cycle start
#[const_env::env_item("CONTROL_INPUT_1_ROLE")]
const CONTROL_INPUT_1_ROLE: u8 = 4;
#[const_env::env_item("CONTROL_INPUT_2_ROLE")]
const CONTROL_INPUT_2_ROLE: u8 = 1;
#[const_env::env_item("CONTROL_INPUT_3_ROLE")]
const CONTROL_INPUT_3_ROLE: u8 = 5;

/// The control input is closed at rest (a cut wire then counts as active)
#[const_env::env_item("CONTROL_INPUT_1_INVERTED")]
const CONTROL_INPUT_1_INVERTED: bool = false;
#[const_env::env_item("CONTROL_INPUT_2_INVERTED")]
const CONTROL_INPUT_2_INVERTED: bool = false;
#[const_env::env_item("CONTROL_INPUT_3_INVERTED")]
const CONTROL_INPUT_3_INVERTED: bool = false;

/// The last two are of the simulator, whose scenarios try every role
const SIMULATED: bool = cfg!(any(test, feature = "integration-test"));
const ROLES: [Role; 5] = [
    role(CONTROL_INPUT_1_ROLE),
    role(CONTROL_INPUT_2_ROLE),
    role(CONTROL_INPUT_3_ROLE),
    if SIMULATED { Role::EmergencyStop } else { Role::Unused },
    if SIMULATED { Role::Hold } else { Role::Unused },
];
const INVERTED: u8 =
    CONTROL_INPUT_1_INVERTED as u8 | (CONTROL_INPUT_2_INVERTED as u8) << 1 | (CONTROL_INPUT_3_INVERTED as u8) << 2;

/// The roles active now (a bit each, see [Role])
static ACTIVE: AtomicU8 = AtomicU8::new(0);

/// The inputs active now, whatever their role (bit 0: the input 1)
static LEVELS: AtomicU8 = AtomicU8::new(0);

/// Whether an input is active, counted from 0
pub fn level(input: u8) -> bool {
    LEVELS.load(Ordering::Acquire).checked_shr(input.into()).is_some_and(|l| l & 1 != 0)
}

/// Whether an input with that role is active
pub fn active(role: Role) -> bool {
    ACTIVE.load(Ordering::Acquire) & (1 << role as u8) != 0
}

/// The letters of the inputs active, as the status report gives them (`Pn:`)
pub fn letters() -> impl Iterator<Item = &'static str> {
    [(Role::Door, "D"), (Role::Hold, "H"), (Role::Reset, "R"), (Role::Start, "S"), (Role::EmergencyStop, "E")]
        .into_iter()
        .filter(|(role, _)| active(*role))
        .map(|(_, letter)| letter)
}

/// The roles of the inputs that a reading gives as active
fn roles(on: u8) -> u8 {
    ROLES
        .iter()
        .enumerate()
        .filter(|(n, role)| on & (1 << n) != 0 && **role != Role::Unused)
        .fold(0, |roles, (_, role)| roles | 1 << *role as u8)
}

/// The inputs of a reading that are active
fn levels(inputs: hwa::traits::ControlInputs) -> u8 {
    inputs.wired & (inputs.active ^ INVERTED)
}

#[embassy_executor::task(pool_size = 1)]
pub async fn task_inputs(processor: GCodeProcessor) -> ! {
    let mut last = 0;
    loop {
        Timer::after(PERIOD).await;
        // Once for all the bytes of a burst: chaining the whole queue again takes tens of ms on a slow MCU
        if crate::motion::overrides::take_raised() {
            processor.motion_planner.replan_feed().await;
        }
        let now = levels(processor.motion_planner.step_actuator().control_inputs());
        // Those that changed and stay so
        let before = LEVELS.load(Ordering::Acquire);
        let settled = !(now ^ last);
        last = now;
        let next = (before & !settled) | (now & settled);
        LEVELS.store(next, Ordering::Release);
        let (before, next) = (roles(before), roles(next));
        ACTIVE.store(next, Ordering::Release);
        let pressed = |role: Role| next & !before & (1 << role as u8) != 0;
        // Also one pressed since before the start
        if active(Role::EmergencyStop) && !processor.event_bus.has_flags(EventFlags::SYS_ALARM).await {
            processor.emergency_stop(HaltReason::EmergencyInput).await;
        }
        if pressed(Role::Reset) {
            processor.soft_reset().await;
            #[cfg(grbl_replies)]
            processor.write_all(crate::processing::grbl::GREETING).await;
        }
        if pressed(Role::Hold) {
            processor.grbl_real_time(CommChannel::Internal, b'!').await;
        }
        if pressed(Role::Start) {
            processor.grbl_real_time(CommChannel::Internal, b'~').await;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hwa::traits::ControlInputs;

    #[test]
    fn the_inputs_act_by_their_role() {
        let of = |wired, active| roles(levels(ControlInputs { wired, active }));
        assert_eq!(of(0, 0xff), 0);
        assert_eq!(of(0b1, 0b1), 1 << Role::Door as u8);
        assert_eq!(of(0b11111, 0b11010), 1 << Role::Reset as u8 | 1 << Role::EmergencyStop as u8 | 1 << Role::Hold as u8);
        assert_eq!(of(0b11111, 0), 0);
    }
}
