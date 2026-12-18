//! The state of the firmware for the simulator panel of the browser board (`wasm`): five times per
//! second, a JSON object that the board hands over with its own state (see
//! `printhor_hwi_wasm::telemetry`):
//!
//! - `flags`: the event flags set (`SYS_READY`, `ATX_ON`, `MOVING`, `HOMING`, `SYS_ALARM`...)
//! - `static_bytes`: the shared state allocated at the start
//! - `motion`: the last planned and the current position (world units, by axis), the size of the
//!   world (`bounds`), the moves queued, the positioning mode and the active extruder
//! - `heaters`: every heater controller: its reading, target, power, whether it is on, autotuning,
//!   and its fault (`null` without one)
//! - `tools`: the active tool (`active`, the `n` of `T<n>`), the extruders, the laser/spindle
//!   (`cutter`: its tool number, `M3`, `M4` or `M5` and its power, percent) and the coolant
//!   (`mist`, `flood`), as the motion applies them (in its order)
//!
//! It also raises the hard limits of the simulated machine: a step lost against its frame (the head
//! beyond the world bounds, see `printhor_hwi_wasm::simulation::hard_limit`) halts the firmware
//! (an alarm, as GRBL's hard limits), keeping the position: never on a real board
use crate::hwa;
use crate::processing::GCodeProcessor;
#[allow(unused)]
use alloc::format;
use alloc::string::String;
use core::fmt::Write;
#[allow(unused)]
use hwa::HwiContract;

/// The period of the reports
const PERIOD: embassy_time::Duration = embassy_time::Duration::from_millis(200);

#[embassy_executor::task(pool_size = 1)]
pub async fn task_sim_telemetry(processor: GCodeProcessor) {
    let mut ticker = embassy_time::Ticker::every(PERIOD);
    loop {
        let json = report(&processor).await;
        printhor_hwi_wasm::telemetry::publish_firmware_state(json);
        #[cfg(feature = "with-motion")]
        {
            use embassy_futures::select::{Either, select};
            if let Either::Second(limit) = select(ticker.next(), printhor_hwi_wasm::simulation::hard_limit()).await {
                hard_limit(&processor, limit).await;
            }
        }
        #[cfg(not(feature = "with-motion"))]
        ticker.next().await;
    }
}

/// A step lost against the frame of the simulated machine: the firmware halts (the alarm of the
/// GRBL hard limits: `ALARM:1` with the GRBL replies, the emergency stop of Marlin otherwise),
/// unless it is homing (whose touches stop at the end-stops: never one) or halted already.
///
/// The halt marks the position unknown (a real machine may slip when it stops at once), but the
/// simulator knows where its head is: the position is kept, less the steps lost (see
/// [keep_position]). `M999` (`$X`) then unlocks a machine that can move off the limit, as GRBL does
#[cfg(feature = "with-motion")]
async fn hard_limit(processor: &GCodeProcessor, limit: printhor_hwi_wasm::simulation::HardLimit) {
    use printhor_hwi_wasm::simulation::Axis;
    let flags = processor.event_bus.get_status().await;
    if flags.intersects(hwa::EventFlags::SYS_ALARM | hwa::EventFlags::HOMING) {
        // Halted already, with the position settled, or homing, which sets it again: the steps lost
        // are not those of a position to keep
        let _ = printhor_hwi_wasm::simulation::take_lost_steps();
        return;
    }
    let status = processor.motion_planner.motion_status();
    let known = status.get_current_position().is_set;
    let homed = status.homed_axes();
    let axis = match limit.axis {
        Axis::X => "X",
        Axis::Y => "Y",
        Axis::Z => "Z",
    };
    let bound = if limit.at_max { "maximum" } else { "minimum" };
    let reason = format!("Hard limit: {} beyond its {} (simulator)", axis, bound);
    processor.halt(&reason).await;
    if known {
        keep_position(processor, homed);
    }
    #[cfg(not(grbl_replies))]
    {
        // The messages of `GCodeProcessor::emergency_stop`
        processor.write_all("Error:").await;
        processor.write_all(&reason).await;
        processor.write_all("\nError:Printer halted. kill() called!\n").await;
    }
    #[cfg(grbl_replies)]
    {
        processor.write_all("ALARM:1\n[MSG:").await;
        processor.write_all(&reason).await;
        processor.write_all(". '$X' to unlock]\n").await;
    }
}

/// The position where the motion stopped (the halt marked it unknown), kept with the axes homed
/// before (`homed`): where the firmware believes the motors are, less the steps the simulator lost
/// against the frame (whole steps: the position stays exact). The halt waited for the motion to
/// stop, so no step is lost after it
#[cfg(feature = "with-motion")]
fn keep_position(processor: &GCodeProcessor, homed: hwa::math::CoordSel) {
    use hwa::math::{CoordSel, Real};
    let lost = printhor_hwi_wasm::simulation::take_lost_steps();
    let status = processor.motion_planner.motion_status();
    let steps_per_su = processor.motion_planner.motion_config().get_steps_per_space_unit_as_vector();
    let mut position = status.get_current_position();
    let mut space = position.space_pos;
    // The motors of the simulator are the space axes (on Core-XY, A and B are X and Y)
    for (coord, lost) in [CoordSel::X, CoordSel::Y, CoordSel::Z].into_iter().zip(lost) {
        if let (Some(at), Some(spu)) = (space.get_coord(coord), steps_per_su.get_coord(coord)) {
            if lost != 0 && !spu.is_zero() {
                space.set_coord(coord, Some(at - Real::from_lit(lost, 0) / spu));
            }
        }
    }
    position.update_from_space_coordinates(&space);
    if position.is_set {
        status.update_current_position(0, &position);
        status.update_last_planned_position(0, &position);
        status.set_homed_axes(homed);
    }
}

/// A JSON string (quoted and escaped)
fn push_str(out: &mut String, s: &str) {
    printhor_hwi_wasm::telemetry::json_str(out, s);
}

/// A JSON number (`null` when not finite)
#[cfg(any(feature = "with-motion", feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))]
fn push_f32(out: &mut String, v: f32) {
    printhor_hwi_wasm::telemetry::json_f32(out, v);
}

async fn report(processor: &GCodeProcessor) -> String {
    let mut out = String::with_capacity(1024);
    out.push_str("{\"flags\":[");
    let flags = processor.event_bus.get_status().await;
    for (i, (name, _)) in flags.iter_names().enumerate() {
        if i > 0 {
            out.push(',');
        }
        push_str(&mut out, name);
    }
    let _ = write!(out, "],\"static_bytes\":{}", hwa::Contract::stack_reservation_current_size());

    #[cfg(feature = "with-motion")]
    {
        let status = processor.motion_planner.motion_status();
        out.push_str(",\"motion\":{");
        for (i, (label, vector)) in [
            ("planned", status.get_last_planned_position().world_pos),
            ("current", status.get_current_position().world_pos),
            ("bounds", processor.motion_planner.motion_config().get_machine_bounds()),
        ]
        .into_iter()
        .enumerate()
        {
            if i > 0 {
                out.push(',');
            }
            push_str(&mut out, label);
            out.push_str(":{");
            let mut first = true;
            for coord in hwa::CoordSel::motion_relevant_axis().iter() {
                if !first {
                    out.push(',');
                }
                first = false;
                push_str(&mut out, coord.name());
                out.push(':');
                match vector.get_coord(coord) {
                    Some(v) => push_f32(&mut out, v.to_f64() as f32),
                    None => out.push_str("null"),
                }
            }
            out.push('}');
        }
        let _ = write!(
            out,
            ",\"queued\":{},\"queue_size\":{},\"absolute\":{}",
            processor.motion_planner.num_queued().await,
            hwa::Contract::SEGMENT_QUEUE_SIZE,
            status.is_absolute_positioning()
        );
        #[cfg(feature = "with-e-axis")]
        {
            out.push_str(",\"logical_e\":");
            push_f32(&mut out, status.get_logical_e().to_f64() as f32);
        }
        #[cfg(all(feature = "with-e-axis", any(feature = "with-hot-end", multi_extruder)))]
        let _ = write!(out, ",\"extruder\":{}", crate::processing::active_extruder());
        out.push('}');
    }

    out.push_str(",\"heaters\":[");
    #[allow(unused_macros)]
    macro_rules! heater {
        ($name:expr, $controller:expr) => {{
            let mut h = $controller.lock().await;
            if !out.ends_with('[') {
                out.push(',');
            }
            out.push_str("{\"name\":");
            push_str(&mut out, $name);
            out.push_str(",\"temp_c\":");
            push_f32(&mut out, h.get_current_temp());
            out.push_str(",\"target_c\":");
            push_f32(&mut out, h.get_target_temp());
            out.push_str(",\"power\":");
            push_f32(&mut out, h.get_current_power());
            let _ = write!(out, ",\"on\":{},\"autotune\":{},\"fault\":", h.is_on(), h.is_autotuning());
            match h.fault() {
                Some(fault) => push_str(&mut out, fault.description()),
                None => out.push_str("null"),
            }
            out.push('}');
        }};
    }
    #[cfg(feature = "with-hot-end")]
    heater!("hot-end", processor.hot_end);
    #[cfg(all(feature = "with-hot-end", multi_extruder))]
    for (index, controller) in processor.extra_hot_ends.iter().enumerate() {
        heater!(format!("hot-end {}", index + 1).as_str(), controller);
    }
    #[cfg(feature = "with-hot-bed")]
    heater!("bed", processor.hot_bed);
    #[cfg(feature = "with-chamber")]
    heater!("chamber", processor.chamber);
    out.push(']');

    let _ = write!(out, ",\"tools\":{{\"active\":{}", active_tool());
    #[cfg(feature = "with-e-axis")]
    let _ = write!(out, ",\"extruders\":{}", hwa::NUM_EXTRUDERS);
    #[cfg(feature = "with-motion")]
    {
        #[allow(unused)]
        let applied = hwa::controllers::motion_control::STEP_DRIVER.applied_tools();
        #[cfg(feature = "with-laser-or-spindle")]
        {
            use hwa::controllers::CutterState;
            // After the extruders on an FDM machine, the only tool of a CNC
            #[cfg(laser_spindle_tool)]
            let tool = crate::processing::LASER_SPINDLE_TOOL;
            #[cfg(not(laser_spindle_tool))]
            let tool = 0;
            let (mode, power) = match applied.cutter {
                Some(CutterState::Clockwise(power)) => ("M3", power),
                Some(CutterState::CounterClockwise(power)) => ("M4", power),
                _ => ("M5", 0),
            };
            let _ = write!(out, ",\"cutter\":{{\"tool\":{tool},\"mode\":\"{mode}\",\"power\":{power}}}");
        }
        #[cfg(feature = "with-coolant")]
        {
            let on = |switch| switch == Some(hwa::controllers::Switch::On);
            let _ = write!(
                out,
                ",\"coolant\":{{\"mist\":{},\"flood\":{}}}",
                on(applied.coolant_mist),
                on(applied.coolant_flood)
            );
        }
    }
    out.push_str("}}");
    out
}

/// The active tool: the `n` of the last `T<n>` (the laser/spindle after the extruders on an FDM
/// machine), 0 with a single one
fn active_tool() -> u8 {
    #[cfg(laser_spindle_tool)]
    if crate::processing::laser_spindle_selected() {
        return crate::processing::LASER_SPINDLE_TOOL;
    }
    #[cfg(all(feature = "with-e-axis", any(feature = "with-hot-end", multi_extruder)))]
    let tool = crate::processing::active_extruder();
    #[cfg(not(all(feature = "with-e-axis", any(feature = "with-hot-end", multi_extruder))))]
    let tool = 0;
    tool
}
