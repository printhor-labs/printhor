//! The hard limits (GRBL's `$21`): an end-stop pressed during a motion, where it should not be, halts
//! the machine (`ALARM:1`). A lost step, a wrong work origin before the homing or a clamp on the way of
//! the head end there, instead of against the frame.
//!
//! X and Y. Z only when the build says so ([HARD_LIMIT_Z]): its input is also the one of the probe (see
//! `processing::probing`), and a touch plate or a BLTouch on it is no limit. Never during a probing.
//!
//! The motors stop within a window of steps (see `task_stepper::kill_motion`): those queued are dropped.
//! The switches are polled, not wired to interrupts: every board can, also those whose inputs share an
//! interrupt line, and the poll is a small part of the time to stop.
//!
//! The homing leaves an axis at its end-stop, which may be pressed there: it is no alarm within
//! [HARD_LIMIT_MARGIN_MM] of it once homed, nor for a switch pressed when the motion began, until it is
//! released (the head has to be able to leave it).
use crate::hwa;
use crate::processing::{GCodeProcessor, HaltReason, rs274};
use embassy_time::Duration;
use hwa::EventFlags;
use hwa::math::{CoordSel, Real};

/// How often the switches are read during a motion
const PERIOD: Duration = Duration::from_millis(1);
/// A switch counts when it is still pressed this long after: not a spike
const CONFIRM: Duration = Duration::from_micros(200);
/// How often it looks for a motion, or for the hard limits to be on
const IDLE_PERIOD: Duration = Duration::from_millis(5);

/// How far from its end-stop a homed axis may press it (mm)
#[const_env::env_item("HARD_LIMIT_MARGIN_MM")]
const HARD_LIMIT_MARGIN_MM: f32 = 2.0;

/// The Z end-stop is a limit switch too, not a probe
#[cfg(all(feature = "with-z-axis", not(feature = "with-probe")))]
#[const_env::env_item("HARD_LIMIT_Z")]
const HARD_LIMIT_Z: bool = false;

const AXES: &[(CoordSel, &str)] = &[
    #[cfg(feature = "with-x-axis")]
    (CoordSel::X, "X"),
    #[cfg(feature = "with-y-axis")]
    (CoordSel::Y, "Y"),
    #[cfg(all(feature = "with-z-axis", not(feature = "with-probe")))]
    (CoordSel::Z, "Z"),
];

/// The switches pressed, of the axes with a limit now
fn pressed(processor: &GCodeProcessor) -> CoordSel {
    let actuator = processor.motion_planner.step_actuator();
    let mut pressed = CoordSel::empty();
    for (axis, _) in AXES {
        #[cfg(all(feature = "with-z-axis", not(feature = "with-probe")))]
        if *axis == CoordSel::Z && (!(HARD_LIMIT_Z || cfg!(test)) || crate::processing::probing::active()) {
            continue;
        }
        pressed.set(*axis, actuator.end_stop_triggered(*axis));
    }
    pressed
}

/// Whether the axis is where its end-stop is expected to be pressed
fn at_end_stop(processor: &GCodeProcessor, axis: CoordSel) -> bool {
    let status = processor.motion_planner.motion_status();
    let position = status.get_live_position();
    if !position.is_set || !status.homed_axes().contains(axis) {
        return false;
    }
    let (min, max) = processor.motion_planner.motion_config().get_logical_travel();
    let end = match at_max(axis) {
        true => max.get_coord(axis),
        false => min.get_coord(axis),
    };
    match (position.world_pos.get_coord(axis), end) {
        (Some(at), Some(end)) => (at - end).abs() <= Real::from_f32(HARD_LIMIT_MARGIN_MM),
        _ => false,
    }
}

fn at_max(axis: CoordSel) -> bool {
    hwa::controllers::HomingPlan::homed_to_max().contains(axis)
}

#[embassy_executor::task(pool_size = 1)]
pub async fn task_limits(processor: GCodeProcessor) -> ! {
    // Pressed since before the motion
    let mut before = CoordSel::empty();
    let mut moving = false;
    loop {
        let flags = processor.event_bus.get_status().await;
        if !rs274::hard_limits()
            || !flags.contains(EventFlags::MOVING)
            || flags.intersects(EventFlags::SYS_ALARM | EventFlags::HOMING)
        {
            moving = false;
            embassy_time::Timer::after(IDLE_PERIOD).await;
            continue;
        }
        let mut now = pressed(&processor);
        if !moving {
            moving = true;
            before = now;
        }
        before = before.intersection(now);
        if !now.difference(before).is_empty() {
            embassy_time::Timer::after(CONFIRM).await;
            now = now.intersection(pressed(&processor));
        }
        let hit = AXES.iter().find(|(a, _)| now.contains(*a) && !before.contains(*a) && !at_end_stop(&processor, *a));
        if let Some((axis, name)) = hit {
            // Before telling anyone
            crate::tasks::task_stepper::kill_motion();
            processor.emergency_stop(HaltReason::HardLimit { axis: name, at_max: at_max(*axis) }).await;
        }
        embassy_time::Timer::after(PERIOD).await;
    }
}
