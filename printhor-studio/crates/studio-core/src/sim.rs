//! The browser simulator (the `wasm` board, `printhor-hwi_wasm`): the state its module publishes
//! ten times a second ([Telemetry]), the lines of its serial ports, and the figures of its panel.

use std::collections::BTreeMap;

use serde::Deserialize;

// The state the board publishes (see `printhor-hwi_wasm/src/telemetry.rs` and the firmware's
// `task_sim_telemetry.rs`): every field optional, an older module may lack some

#[derive(Clone, Debug, Default, Deserialize, PartialEq)]
#[serde(default)]
pub struct Telemetry {
    pub uptime_us: f64,
    pub board: BoardInfo,
    pub ticker: Ticker,
    pub pins: Vec<Pin>,
    pub pwm: Vec<PwmChannel>,
    pub heaters: Vec<HeaterModel>,
    pub machine: Mechanics,
    /// The BLTouch (`with-probe`)
    pub probe: Option<ProbeModel>,
    pub serial: Vec<SerialPortStats>,
    pub firmware: Option<FirmwareState>,
}

#[derive(Clone, Debug, Default, Deserialize, PartialEq)]
#[serde(default)]
pub struct BoardInfo {
    pub machine: String,
    pub memory_bytes: u64,
    pub watchdog_pets: u64,
}

#[derive(Clone, Debug, Default, Deserialize, PartialEq)]
#[serde(default)]
pub struct Ticker {
    pub running: bool,
    pub ticks: u64,
    pub hz: u64,
}

#[derive(Clone, Debug, Default, Deserialize, PartialEq)]
#[serde(default)]
pub struct Pin {
    pub pin: u32,
    pub name: String,
    pub level: u8,
}

#[derive(Clone, Debug, Default, Deserialize, PartialEq)]
#[serde(default)]
pub struct PwmChannel {
    pub channel: u32,
    pub name: String,
    pub power: Option<f64>,
}

#[derive(Clone, Debug, Default, Deserialize, PartialEq)]
#[serde(default)]
pub struct HeaterModel {
    pub name: String,
    pub temp_c: Option<f64>,
    pub sensor_c: Option<f64>,
    pub power: Option<f64>,
}

#[derive(Clone, Debug, Default, Deserialize, PartialEq)]
#[serde(default)]
pub struct Mechanics {
    pub head_steps: Vec<i64>,
    pub motor_steps: Vec<i64>,
    pub endstops: Vec<bool>,
    /// By axis: the head at the minimum, at the maximum of its travel (the world bounds)
    pub limits: Vec<[bool; 2]>,
    pub extruder_steps: Vec<i64>,
}

#[derive(Clone, Debug, Default, Deserialize, PartialEq)]
#[serde(default)]
pub struct ProbeModel {
    /// `stowed`, `deployed`, `triggered`, `self_test` or `alarm`
    pub state: String,
    /// The width of its last servo pulse (µs, 0: no signal)
    pub pulse_us: u32,
}

#[derive(Clone, Debug, Default, Deserialize, PartialEq)]
#[serde(default)]
pub struct SerialPortStats {
    pub port: String,
    pub rx_bytes: u64,
    pub rx_lines: u64,
    pub tx_bytes: u64,
    pub tx_lines: u64,
    pub pending: u64,
    pub dropped: u64,
}

#[derive(Clone, Debug, Default, Deserialize, PartialEq)]
#[serde(default)]
pub struct FirmwareState {
    pub flags: Vec<String>,
    pub static_bytes: u64,
    pub motion: Option<MotionState>,
    pub heaters: Vec<HeaterState>,
    pub tools: Option<ToolsState>,
}

/// The tools of the firmware, as the motion applies them
#[derive(Clone, Debug, Default, Deserialize, PartialEq)]
#[serde(default)]
pub struct ToolsState {
    /// The `n` of the last `T<n>`
    pub active: u32,
    /// The extruders (with an E axis)
    pub extruders: Option<u32>,
    pub cutter: Option<CutterState>,
    pub coolant: Option<CoolantState>,
}

/// The laser/spindle
#[derive(Clone, Debug, Default, Deserialize, PartialEq)]
#[serde(default)]
pub struct CutterState {
    /// Its tool number (`T<n>`)
    pub tool: u32,
    /// `M3`, `M4` or `M5`
    pub mode: String,
    /// The programmed power, percent
    pub power: u32,
}

#[derive(Clone, Debug, Default, Deserialize, PartialEq)]
#[serde(default)]
pub struct CoolantState {
    pub mist: bool,
    pub flood: bool,
}

#[derive(Clone, Debug, Default, Deserialize, PartialEq)]
#[serde(default)]
pub struct MotionState {
    pub planned: BTreeMap<String, Option<f64>>,
    pub current: BTreeMap<String, Option<f64>>,
    pub bounds: BTreeMap<String, Option<f64>>,
    pub queued: u32,
    pub queue_size: u32,
    pub absolute: bool,
    pub logical_e: Option<f64>,
    pub extruder: Option<u32>,
}

#[derive(Clone, Debug, Default, Deserialize, PartialEq)]
#[serde(default)]
pub struct HeaterState {
    pub name: String,
    pub temp_c: Option<f64>,
    pub target_c: Option<f64>,
    /// Percent (0 to 100)
    pub power: Option<f64>,
    pub on: bool,
    pub autotune: bool,
    pub fault: Option<String>,
}

impl MotionState {
    /// The axes in the order shown: the ones the motion reports, X Y Z first
    pub fn axes(&self) -> Vec<String> {
        let mut axes: Vec<String> = self.current.keys().cloned().collect();
        let rank = |a: &str| ["X", "Y", "Z"].iter().position(|x| *x == a).unwrap_or(3);
        axes.sort_by(|a, b| rank(a).cmp(&rank(b)).then(a.cmp(b)));
        axes
    }
}

impl ToolsState {
    /// The name of a tool (`T<n>`) of the firmware
    pub fn name(&self, tool: u32) -> String {
        match &self.cutter {
            Some(cutter) if cutter.tool == tool => crate::t!("Laser/spindle"),
            _ => crate::t!("Extruder {n}", n = tool + 1),
        }
    }
}

/// What a serial port sent, added to what was `pending` of it: its whole lines (trimmed, the empty
/// ones left out), the rest kept in `pending` for the next bytes
pub fn complete_lines(pending: &mut String, text: &str) -> Vec<String> {
    pending.push_str(text);
    let mut complete = Vec::new();
    while let Some(end) = pending.find('\n') {
        let line: String = pending.drain(..=end).collect();
        let line = line.trim_end().to_string();
        if !line.is_empty() {
            complete.push(line);
        }
    }
    complete
}

/// h:mm:ss
pub fn duration(seconds: f64) -> String {
    let s = seconds.max(0.0) as u64;
    format!("{}:{:02}:{:02}", s / 3600, (s / 60) % 60, s % 60)
}

/// A figure with `decimals` decimals, a dash when unknown
pub fn number(v: Option<f64>, decimals: usize) -> String {
    match v {
        Some(v) if v.is_finite() => format!("{v:.decimals$}"),
        _ => "\u{2013}".into(),
    }
}

/// The share of a bar (0 to 1) as a CSS width (percent, clamped)
pub fn bar_width(share: f64) -> String {
    format!("width: {:.1}%", (share * 100.0).clamp(0.0, 100.0))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn telemetry_of_the_board() {
        let json = r#"{"uptime_us":1217036,"board":{"machine":"Browser simulator","memory_bytes":1245184,"watchdog_pets":1},
            "ticker":{"running":false,"ticks":0,"hz":40000},"pins":[{"pin":4,"name":"X_EN","level":1}],
            "pwm":[{"channel":0,"name":"PROBE","power":0.074}],"heaters":[{"name":"hot-end","temp_c":25,"sensor_c":25,"power":0}],
            "machine":{"head_steps":[100,100,100],"motor_steps":[100,100,100],"endstops":[false,false,false],"limits":[[false,false],[true,false],[false,true]],"extruder_steps":[0,0,0,0]},
            "probe":{"state":"deployed","pulse_us":647},
            "serial":[{"port":"usb","rx_bytes":10,"rx_lines":2,"tx_bytes":888,"tx_lines":36,"pending":0,"dropped":0}],
            "firmware":{"flags":["SYS_READY"],"static_bytes":19356,"motion":{"planned":{"X":0,"Y":0,"Z":10},
            "current":{"X":110,"Y":110,"Z":10},"bounds":{"X":220,"Y":220,"Z":220},"queued":1,"queue_size":40,"absolute":true,
            "logical_e":0,"extruder":0},"heaters":[{"name":"hot-end","temp_c":41.001,"target_c":40,"power":3.998,"on":true,
            "autotune":false,"fault":null}],"tools":{"active":1,"extruders":1,"cutter":{"tool":1,"mode":"M4","power":40},
            "coolant":{"mist":false,"flood":true}}}}"#;
        let t: Telemetry = serde_json::from_str(json).unwrap();
        assert_eq!(t.pins[0].name, "X_EN");
        assert_eq!(t.machine.limits, vec![[false, false], [true, false], [false, true]]);
        assert_eq!(t.probe, Some(ProbeModel { state: "deployed".into(), pulse_us: 647 }));
        let f = t.firmware.unwrap();
        let tools = f.tools.clone().unwrap();
        assert_eq!(tools.cutter, Some(CutterState { tool: 1, mode: "M4".into(), power: 40 }));
        assert_eq!(tools.coolant, Some(CoolantState { mist: false, flood: true }));
        assert_eq!(tools.name(1), "Laser/spindle");
        assert_eq!(tools.name(0), "Extruder 1");
        let m = f.motion.unwrap();
        assert_eq!(m.bounds["X"], Some(220.0));
        assert_eq!(m.axes(), vec!["X", "Y", "Z"]);
        assert_eq!(f.heaters[0].fault, None);
        // Before the first report of the firmware, and with numbers it could not tell
        let t: Telemetry = serde_json::from_str(r#"{"uptime_us":5,"firmware":null,"heaters":[{"name":"bed","temp_c":null}]}"#).unwrap();
        assert!(t.firmware.is_none() && t.heaters[0].temp_c.is_none());
    }

    #[test]
    fn axes_in_order() {
        let mut m = MotionState::default();
        for axis in ["E", "Z", "A", "Y", "X"] {
            m.current.insert(axis.into(), None);
        }
        assert_eq!(m.axes(), vec!["X", "Y", "Z", "A", "E"]);
    }

    #[test]
    fn serial_lines() {
        let mut pending = String::new();
        assert!(complete_lines(&mut pending, "ok T:2").is_empty());
        assert_eq!(complete_lines(&mut pending, "5.0\r\n\nok\nech"), vec!["ok T:25.0", "ok"]);
        assert_eq!(pending, "ech");
    }

    #[test]
    fn figures() {
        assert_eq!(duration(0.0), "0:00:00");
        assert_eq!(duration(3725.4), "1:02:05");
        assert_eq!(duration(-3.0), "0:00:00");
        assert_eq!(number(Some(1.234), 2), "1.23");
        assert_eq!(number(Some(f64::NAN), 1), "\u{2013}");
        assert_eq!(number(None, 0), "\u{2013}");
        assert_eq!(bar_width(0.4567), "width: 45.7%");
        assert_eq!(bar_width(1.5), "width: 100.0%");
        assert_eq!(bar_width(-1.0), "width: 0.0%");
    }
}
