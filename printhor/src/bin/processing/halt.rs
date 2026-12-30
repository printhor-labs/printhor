//! Why the machine is halted (alarm mode, `EventFlags::SYS_ALARM`), kept from the halt until `M999`.
//!
//! Every message of the alarm mode says it: the alert of the halt (see
//! `GCodeProcessor::alert_halt`), the commands refused meanwhile and `M114 H`. The alert goes out
//! once per halt: from the halt itself (`GCodeProcessor::emergency_stop`) or, for an alarm raised
//! where no host can be written (the stepper task: a homing that failed, the motion not ready),
//! from the first one that notices it (a refused command, the print job that it aborts).
//!
//! The refusals of the alarm mode are written to a channel once in a while at most (see
//! [say_refusal]): a BTT TFT printing from its own media (its SD card or USB stick) sends the lines
//! it had queued after the halt, and would pop each refusal up over the alert.
//!
//! A few bytes of RAM: the reason (a variant and its static texts), a flag and a time per channel.
use crate::hwa;
use core::cell::Cell;
use core::sync::atomic::{AtomicU32, Ordering};
use hwa::CommChannel;
use strum::EnumCount;

/// Why the machine halted
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "with-defmt", derive(defmt::Format))]
#[allow(unused)]
pub enum HaltReason {
    /// `M112`
    EmergencyStop,
    /// A probing that failed
    ProbingFailed,
    /// A homing that failed (an end-stop not reached)
    HomingFailed,
    /// The motion is not ready in time (power or TMC drivers)
    MotionNotReady,
    /// A TMC driver reported a fault
    TmcDriverFault,
    /// A heater fault: its description and the heater (Marlin's `Heater_ID`: `0` the first hot-end,
    /// `-1` the bed, `-2` the chamber)
    Heater { fault: &'static str, id: &'static str },
    /// The emergency stop input (`tasks::task_inputs`)
    #[cfg(feature = "dialect-rs274ngc")]
    EmergencyInput,
    /// The inverter of the spindle (`tasks::task_vfd`) does not answer
    #[cfg(feature = "with-spindle-vfd")]
    SpindleDrive,
    /// The spindle does not reach its speed, or lost it
    #[cfg(feature = "with-spindle-vfd")]
    SpindleSpeed,
    /// The safety door opened where a hold is not possible (a homing, a probing)
    SafetyDoor,
    /// A hard limit (`tasks::task_limits`, or the frame of the simulator): the axis and whether at its maximum
    HardLimit { axis: &'static str, at_max: bool },
}

#[cfg(grbl_replies)]
impl HaltReason {
    /// The alarm of GRBL (grblHAL's for the emergency stop input) the halt is told with. `None`: GRBL has none
    /// for it, or who halted told it already (the probing)
    pub fn alarm(self) -> Option<&'static str> {
        match self {
            // The position is lost, as in a reset in motion
            HaltReason::EmergencyStop => Some("ALARM:3\n"),
            HaltReason::HardLimit { .. } => Some("ALARM:1\n"),
            HaltReason::SafetyDoor => Some("ALARM:7\n"),
            HaltReason::HomingFailed => Some("ALARM:9\n"),
            #[cfg(feature = "dialect-rs274ngc")]
            HaltReason::EmergencyInput => Some("ALARM:10\n"),
            #[cfg(feature = "with-spindle-vfd")]
            HaltReason::SpindleDrive | HaltReason::SpindleSpeed => Some("ALARM:14\n"),
            _ => None,
        }
    }
}

impl core::fmt::Display for HaltReason {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            HaltReason::EmergencyStop => f.write_str("Emergency stop (M112)"),
            HaltReason::ProbingFailed => f.write_str("Probing failed"),
            HaltReason::HomingFailed => f.write_str("Homing failed"),
            HaltReason::MotionNotReady => f.write_str("Motion not ready (power / TMC drivers)"),
            #[cfg(feature = "dialect-rs274ngc")]
            HaltReason::EmergencyInput => f.write_str("Emergency stop pressed"),
            #[cfg(feature = "with-spindle-vfd")]
            HaltReason::SpindleDrive => f.write_str("The spindle drive does not answer: cut its power"),
            #[cfg(feature = "with-spindle-vfd")]
            HaltReason::SpindleSpeed => f.write_str("The spindle is not at its speed"),
            HaltReason::SafetyDoor => f.write_str("Safety door opened"),
            HaltReason::TmcDriverFault => f.write_str("TMC driver fault"),
            // Marlin's words: hosts and displays know them
            HaltReason::Heater { fault, id } => write!(f, "{}, system stopped! Heater_ID: {}", fault, id),
            HaltReason::HardLimit { axis, at_max } => {
                write!(f, "Hard limit: {} at its {}", axis, if *at_max { "maximum" } else { "minimum" })
            }
        }
    }
}

/// The longest reason written ([HaltReason::Heater] with the longest fault and id: 51 chars)
pub const REASON_CAPACITY: usize = 64;

/// The reason of the halt in effect (`None`: not halted, or halted before any reason was kept)
static REASON: critical_section::Mutex<Cell<Option<HaltReason>>> = critical_section::Mutex::new(Cell::new(None));

/// Whether the alert of the halt in effect is still to be written (see [take_alert])
/// (a critical section: no atomic swap on the Cortex-M0+)
static ALERT_PENDING: critical_section::Mutex<Cell<bool>> = critical_section::Mutex::new(Cell::new(false));

/// How long a channel told of the halt (the alert, a refusal) gets no other refusal message (ms):
/// its refusals meanwhile are only answered
const REFUSAL_QUIET_MS: u32 = 2_000;

/// When each channel was last told of the halt (ms since boot, wrapping; `0`: not yet)
static LAST_TOLD: [AtomicU32; CommChannel::COUNT] = [const { AtomicU32::new(0) }; CommChannel::COUNT];

fn now_ms() -> u32 {
    // Never 0 (not told yet)
    (embassy_time::Instant::now().as_millis() as u32).max(1)
}

/// Whether a refusal of the alarm mode is to be written to `channel` (it was not told of the halt
/// for [REFUSAL_QUIET_MS]): then it is told now
pub fn say_refusal(channel: CommChannel) -> bool {
    let now = now_ms();
    let last = &LAST_TOLD[channel as usize];
    let told = last.load(Ordering::Relaxed);
    if told != 0 && now.wrapping_sub(told) < REFUSAL_QUIET_MS {
        return false;
    }
    last.store(now, Ordering::Relaxed);
    true
}

/// Every channel was told of the halt now (its alert)
pub fn told_all() {
    let now = now_ms();
    for last in LAST_TOLD.iter() {
        last.store(now, Ordering::Relaxed);
    }
}

/// Keeps the reason of a halt, with its alert pending. The first one of a halt is kept: what
/// fails after it (a heater shut down by the halt, another fault) is not why it halted
pub fn raise(reason: HaltReason) {
    let first = critical_section::with(|cs| {
        let cell = REASON.borrow(cs);
        match cell.get() {
            Some(_) => false,
            None => {
                cell.set(Some(reason));
                true
            }
        }
    });
    if first {
        critical_section::with(|cs| ALERT_PENDING.borrow(cs).set(true));
    }
}

/// The reason of the halt in effect
pub fn reason() -> Option<HaltReason> {
    critical_section::with(|cs| REASON.borrow(cs).get())
}

/// Takes the alert of the halt in effect: `true` once per halt, for who writes it
pub fn take_alert() -> bool {
    critical_section::with(|cs| ALERT_PENDING.borrow(cs).replace(false))
}

/// The halt is over (`M999`)
pub fn clear() {
    critical_section::with(|cs| REASON.borrow(cs).set(None));
    critical_section::with(|cs| ALERT_PENDING.borrow(cs).set(false));
    for last in LAST_TOLD.iter() {
        last.store(0, Ordering::Relaxed);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_heater_reason_reads_as_marlin() {
        let r = HaltReason::Heater { fault: "Thermal Runaway", id: "0" };
        assert_eq!(std::format!("{}", r), "Thermal Runaway, system stopped! Heater_ID: 0");
    }

    #[test]
    fn the_longest_reason_fits() {
        for fault in ["MAXTEMP triggered", "MINTEMP triggered", "Temperature sensor error", "Heating failed", "Thermal Runaway"] {
            let r = HaltReason::Heater { fault, id: "-2" };
            assert!(std::format!("{}", r).len() <= REASON_CAPACITY);
        }
        let r = HaltReason::HardLimit { axis: "X", at_max: false };
        assert!(std::format!("{}", r).len() <= REASON_CAPACITY);
        assert!(std::format!("{}", HaltReason::MotionNotReady).len() <= REASON_CAPACITY);
    }
}
