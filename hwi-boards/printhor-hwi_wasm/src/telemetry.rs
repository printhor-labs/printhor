//! The state of the board and of the firmware, for the simulator panel of Printhor Studio: a JSON
//! object the host asks for (`printhor_telemetry`), several times per second.
//!
//! - `uptime_us`: the clock of the board
//! - `board`: the machine type, the memory of the module, the watchdog pets
//! - `ticker`: whether the step ticker runs, its ticks since the start and its frequency
//! - `pins`: the digital pins the firmware took (`pin`, `name`, `level`)
//! - `pwm`: the PWM channels the firmware used (`channel`, `name`, `power`, 0 to 1)
//! - `heaters`: the simulated heaters (`name`, `temp_c` of the heater, `sensor_c` its thermistor
//!   reads, `power` applied)
//! - `machine`: the simulated mechanics: `head_steps` (X, Y, Z, from the end-stops), `motor_steps`,
//!   `endstops` (active), `limits` (the head at the minimum, at the maximum of its travel: the
//!   world bounds), `extruder_steps`
//! - `probe` (`with-probe`): the BLTouch: its `state` (`stowed`, `deployed`, `triggered`,
//!   `self_test`, `alarm`) and the width of its last servo pulse (`pulse_us`, 0: no signal)
//! - `serial`: the traffic of the serial ports (`port`, bytes and lines each way, `pending`,
//!   `dropped`)
//! - `firmware`: what the firmware published (see [publish_firmware_state]): its event flags,
//!   positions, heaters, queues... or `null` before its first report

use std::fmt::Write;
use std::sync::Mutex;

/// The last state the firmware published (a JSON value)
static FIRMWARE_STATE: Mutex<Option<String>> = Mutex::new(None);

/// Keeps the state of the firmware (a JSON value, built by its telemetry task) for the next
/// snapshots
pub fn publish_firmware_state(json: String) {
    *FIRMWARE_STATE.lock().unwrap_or_else(std::sync::PoisonError::into_inner) = Some(json);
}

/// The bytes of the memory of the module (its WebAssembly pages; 0 off the browser)
pub fn module_memory_bytes() -> usize {
    #[cfg(target_arch = "wasm32")]
    return core::arch::wasm32::memory_size(0) * 65536;
    #[cfg(not(target_arch = "wasm32"))]
    0
}

/// The name of a pin of the board (the numbers of the board setup)
pub fn pin_name(pin: u8) -> String {
    const AXES: [&str; 4] = ["X", "Y", "Z", "E"];
    match pin {
        4..=7 => format!("{}_EN", AXES[(pin - 4) as usize]),
        8..=11 => format!("{}_STOP", AXES[(pin - 8) as usize]),
        12..=15 => format!("{}_STEP", AXES[(pin - 12) as usize]),
        16..=19 => format!("{}_DIR", AXES[(pin - 16) as usize]),
        20 => "PWM1".into(),
        21 => "PS_ON".into(),
        23 => "TH_E0".into(),
        24 => "TH_BED".into(),
        25 => "TH_CHAMBER".into(),
        26..=28 => format!("TH_E{}", pin - 25),
        40..=42 => format!("E{}_STEP", pin - 39),
        50..=52 => format!("E{}_DIR", pin - 49),
        60..=62 => format!("E{}_EN", pin - 59),
        _ => format!("P{pin}"),
    }
}

/// The name of a PWM channel (the channels of the board setup)
pub fn pwm_name(channel: u8) -> String {
    match channel {
        0 => "PROBE".into(),
        1 => "HE0".into(),
        2 => "BED".into(),
        3 => "FAN0".into(),
        4 => "LASER".into(),
        5 => "FAN1".into(),
        6 => "COOLANT".into(),
        7 => "CHAMBER".into(),
        8..=10 => format!("HE{}", channel - 7),
        _ => format!("CH{channel}"),
    }
}

/// A JSON string (quoted and escaped)
pub fn json_str(out: &mut String, s: &str) {
    out.push('"');
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => {
                let _ = write!(out, "\\u{:04x}", c as u32);
            }
            c => out.push(c),
        }
    }
    out.push('"');
}

/// A JSON number (`null` when not finite)
pub fn json_f32(out: &mut String, v: f32) {
    if v.is_finite() {
        let _ = write!(out, "{}", (v * 1000.0).round() / 1000.0);
    } else {
        out.push_str("null");
    }
}

/// The simulated heaters of the machine profile: their name and model heater
#[allow(unused_mut)]
fn heaters() -> Vec<(String, crate::simulation::Heater)> {
    use crate::simulation::Heater;
    let mut heaters = Vec::new();
    #[cfg(feature = "with-hot-end")]
    heaters.push(("hot-end".to_string(), Heater::HotEnd));
    #[cfg(all(feature = "with-hot-end", feature = "with-e-axis"))]
    for index in 1..printhor_hwa_common::NUM_EXTRUDERS {
        heaters.push((format!("hot-end {index}"), Heater::hot_end(index)));
    }
    #[cfg(feature = "with-hot-bed")]
    heaters.push(("bed".to_string(), Heater::HotBed));
    #[cfg(feature = "with-chamber")]
    heaters.push(("chamber".to_string(), Heater::Chamber));
    let _ = Heater::HotEnd;
    heaters
}

/// The state of the board and of the firmware (see the module documentation)
pub fn snapshot() -> String {
    use crate::board::mocked_peripherals as peri;
    use crate::simulation;
    let mut out = String::with_capacity(4096);
    let _ = write!(out, "{{\"uptime_us\":{}", crate::host::now_us());

    out.push_str(",\"board\":{\"machine\":");
    json_str(&mut out, <crate::Contract as printhor_hwa_common::HwiContract>::MACHINE_TYPE);
    let _ = write!(
        out,
        ",\"memory_bytes\":{},\"watchdog_pets\":{}}}",
        module_memory_bytes(),
        peri::watchdog_pets()
    );

    #[cfg(feature = "with-motion")]
    {
        let (running, ticks) = crate::board::ticker::status();
        let _ = write!(
            out,
            ",\"ticker\":{{\"running\":{running},\"ticks\":{ticks},\"hz\":{}}}",
            <crate::Contract as printhor_hwa_common::HwiContract>::STEP_PLANNER_CLOCK_FREQUENCY
        );
    }

    #[cfg(all(feature = "with-motion", feature = "with-endstops"))]
    peri::sync_end_stop_pins();
    out.push_str(",\"pins\":[");
    for (i, (pin, level)) in peri::pin_levels().into_iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        let _ = write!(out, "{{\"pin\":{pin},\"name\":");
        json_str(&mut out, &pin_name(pin));
        let _ = write!(out, ",\"level\":{}}}", level as u8);
    }
    out.push(']');

    out.push_str(",\"pwm\":[");
    for (i, (channel, power)) in peri::pwm_powers().into_iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        let _ = write!(out, "{{\"channel\":{channel},\"name\":");
        json_str(&mut out, &pwm_name(channel));
        out.push_str(",\"power\":");
        json_f32(&mut out, power);
        out.push('}');
    }
    out.push(']');

    out.push_str(",\"heaters\":[");
    for (i, (name, heater)) in heaters().into_iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        out.push_str("{\"name\":");
        json_str(&mut out, &name);
        out.push_str(",\"temp_c\":");
        json_f32(&mut out, simulation::heater_temperature(heater));
        out.push_str(",\"sensor_c\":");
        let sensor = simulation::thermistor_temperature(simulation::HEATER_ADC_PIN[heater as usize]).map(|(_, t)| t);
        json_f32(&mut out, sensor.unwrap_or(f32::NAN));
        out.push_str(",\"power\":");
        json_f32(&mut out, simulation::heater_power(heater));
        out.push('}');
    }
    out.push(']');

    let head = simulation::head_position();
    let motors = simulation::motor_position();
    let endstops = [simulation::Axis::X, simulation::Axis::Y, simulation::Axis::Z].map(simulation::end_stop_active);
    let limits = simulation::at_limits();
    let _ = write!(
        out,
        ",\"machine\":{{\"head_steps\":[{},{},{}],\"motor_steps\":[{},{},{}],\"endstops\":[{},{},{}],\"limits\":[[{},{}],[{},{}],[{},{}]],\"extruder_steps\":[",
        head[0], head[1], head[2], motors[0], motors[1], motors[2], endstops[0], endstops[1], endstops[2],
        limits[0][0], limits[0][1], limits[1][0], limits[1][1], limits[2][0], limits[2][1]
    );
    for index in 0..simulation::MAX_EXTRUDERS {
        if index > 0 {
            out.push(',');
        }
        let _ = write!(out, "{}", simulation::extruder_position(index));
    }
    out.push_str("]}");

    #[cfg(feature = "with-probe")]
    {
        let (state, pulse_us) = simulation::probe_state();
        let _ = write!(out, ",\"probe\":{{\"state\":\"{}\",\"pulse_us\":{pulse_us}}}", state.name());
    }

    out.push_str(",\"serial\":[");
    for (i, (name, stats)) in ["usb", "serial1", "serial2"].iter().zip(peri::port_stats()).enumerate() {
        if i > 0 {
            out.push(',');
        }
        let _ = write!(
            out,
            "{{\"port\":\"{name}\",\"rx_bytes\":{},\"rx_lines\":{},\"tx_bytes\":{},\"tx_lines\":{},\"pending\":{},\"dropped\":{}}}",
            stats.rx_bytes, stats.rx_lines, stats.tx_bytes, stats.tx_lines, stats.pending, stats.dropped
        );
    }
    out.push(']');

    out.push_str(",\"firmware\":");
    match FIRMWARE_STATE.lock().unwrap_or_else(std::sync::PoisonError::into_inner).as_deref() {
        Some(json) => out.push_str(json),
        None => out.push_str("null"),
    }
    out.push('}');
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn names_the_pins_and_channels_of_the_board() {
        assert_eq!(pin_name(4), "X_EN");
        assert_eq!(pin_name(15), "E_STEP");
        assert_eq!(pin_name(26), "TH_E1");
        assert_eq!(pin_name(41), "E2_STEP");
        assert_eq!(pin_name(99), "P99");
        assert_eq!(pwm_name(1), "HE0");
        assert_eq!(pwm_name(9), "HE2");
    }

    #[test]
    fn escapes_json_strings() {
        let mut out = String::new();
        json_str(&mut out, "a\"b\\c\nd\u{1}");
        assert_eq!(out, "\"a\\\"b\\\\c\\nd\\u0001\"");
        let mut n = String::new();
        json_f32(&mut n, f32::NAN);
        json_f32(&mut n, 1.23456);
        assert_eq!(n, "null1.235");
    }

    #[test]
    fn a_snapshot_is_a_json_object_with_the_firmware_state() {
        publish_firmware_state("{\"flags\":[\"SYS_READY\"]}".into());
        let json = snapshot();
        assert!(json.starts_with("{\"uptime_us\":") && json.ends_with('}'), "{json}");
        assert!(json.contains("\"serial\":[{\"port\":\"usb\""), "{json}");
        assert!(json.contains("\"firmware\":{\"flags\":[\"SYS_READY\"]}"), "{json}");
    }
}
