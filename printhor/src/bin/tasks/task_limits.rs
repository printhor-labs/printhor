//! The hard limits (GRBL's `$21`): an end-stop pressed during a motion, where it should not be, halts
//! the machine (`ALARM:1`). A lost step, a wrong work origin before the homing or a clamp on the way of
//! the head end there, instead of against the frame.
//!
//! Only X and Y: the input of the Z end-stop is the one of the probe (see `processing::probing`).
//!
//! The homing leaves an axis at its end-stop, which may be pressed there: it is no alarm within
//! [HARD_LIMIT_MARGIN_MM] of it once homed, nor for a switch pressed when the motion began, until it is
//! released (the head has to be able to leave it).
use crate::hwa;
use crate::processing::{GCodeProcessor, HaltReason, rs274};
use embassy_time::Duration;
use hwa::EventFlags;
use hwa::math::{CoordSel, Real};

/// How often the switches are read during a motion: the head goes on this long, twice, at most (a
/// switch counts when read twice: not a spike)
const PERIOD: Duration = Duration::from_millis(1);
/// How often it looks for a motion, or for the hard limits to be on
const IDLE_PERIOD: Duration = Duration::from_millis(5);

/// How far from its end-stop a homed axis may press it (mm)
#[const_env::env_item("HARD_LIMIT_MARGIN_MM")]
const HARD_LIMIT_MARGIN_MM: f32 = 2.0;

const AXES: &[(CoordSel, &str)] = &[
    #[cfg(feature = "with-x-axis")]
    (CoordSel::X, "X"),
    #[cfg(feature = "with-y-axis")]
    (CoordSel::Y, "Y"),
];

/// Whether the axis is where its end-stop is expected to be pressed
fn at_end_stop(processor: &GCodeProcessor, axis: CoordSel) -> bool {
    let status = processor.motion_planner.motion_status();
    let position = status.get_current_position();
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
    // Pressed since before the motion, and read pressed once
    let mut before = CoordSel::empty();
    let mut once = CoordSel::empty();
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
        let actuator = processor.motion_planner.step_actuator();
        let mut pressed = CoordSel::empty();
        for (axis, _) in AXES {
            pressed.set(*axis, actuator.end_stop_triggered(*axis));
        }
        if !moving {
            moving = true;
            before = pressed;
            once = CoordSel::empty();
        }
        before = before.intersection(pressed);
        let hit = AXES
            .iter()
            .find(|(a, _)| pressed.contains(*a) && once.contains(*a) && !before.contains(*a) && !at_end_stop(&processor, *a));
        once = pressed;
        if let Some((axis, name)) = hit {
            #[cfg(grbl_replies)]
            processor.write_all("ALARM:1\n").await;
            processor.emergency_stop(HaltReason::HardLimit { axis: name, at_max: at_max(*axis) }).await;
        }
        embassy_time::Timer::after(PERIOD).await;
    }
}
