//! Verify and adjust (the last step of the studio): what the guided tests send to the running
//! printhor and how its replies are read, and the calculations of the calibrations. The page
//! (`studio-web`, `pages/verify.rs`) drives them; everything here runs and is tested natively.
//!
//! Safety, the rules every test follows:
//! - one STOP sends [STOP] (`M112`) past the queue of commands: printhor stops the motion, turns
//!   the heaters, the fans and the tool off and releases the motors; [RESUME] (`M999`) leaves the
//!   alarm, the position must be found again (homing);
//! - the Cancel of what runs sends [QUICK_STOP] (`M410`) the same way: the motion stops (also a
//!   probing, G29 or G30, which printhor reads while it runs), the machine stays on;
//! - the moves are short, slow and relative ([jog]), and the direction test runs before any
//!   homing, from the middle of each axis (`G92`, [middle_of_travel]), so that a motor turning the
//!   wrong way cannot crash the head into an end;
//! - the temperatures are capped ([Limits]: what printhor accepts, from the max temperatures of the
//!   build) and the heaters turned off when a test ends ([heaters_off]).

use crate::geometry::GeometryLayout;

/// The emergency stop: motion, heaters, fans and tool off, motors released
pub const STOP: &str = "M112";
/// Out of the emergency stop
pub const RESUME: &str = "M999";
/// The quick stop of what runs (Cancel): the queued moves discarded, the ongoing one interrupted
/// (a probing too), the heaters and the motors kept
pub const QUICK_STOP: &str = "M410";
/// The margin of printhor below the max temperature (MAXTEMP) of each heater: it refuses a higher
/// target (`TARGET_MAX_TEMP_MARGIN`)
pub const TARGET_MARGIN: f64 = 15.0;

/// The highest temperatures (°C) the tests set: what printhor accepts, the max temperature of each
/// heater in the build (`HOT_END_MAX_TEMP`, `HOT_BED_MAX_TEMP`, `CHAMBER_MAX_TEMP`, build-time
/// parameters) less [TARGET_MARGIN]
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Limits {
    pub hot_end: f64,
    pub bed: f64,
    pub chamber: f64,
}

impl Limits {
    /// Those of printhor's defaults: 310, 150 and 80 °C
    pub const DEFAULT: Limits =
        Limits { hot_end: 310.0 - TARGET_MARGIN, bed: 150.0 - TARGET_MARGIN, chamber: 80.0 - TARGET_MARGIN };

    /// Those of a build: its max temperatures (a heater the build lacks keeps the default)
    pub fn of(r: &crate::spec::ResolvedSpec) -> Limits {
        let limit = |name: &str, default: f64| {
            r.scalar(name).filter(|t| t.is_finite() && *t > TARGET_MARGIN).map_or(default, |t| t - TARGET_MARGIN)
        };
        Limits {
            hot_end: limit("HOT_END_MAX_TEMP", Self::DEFAULT.hot_end),
            bed: limit("HOT_BED_MAX_TEMP", Self::DEFAULT.bed),
            chamber: limit("CHAMBER_MAX_TEMP", Self::DEFAULT.chamber),
        }
    }
}

impl Default for Limits {
    fn default() -> Self {
        Self::DEFAULT
    }
}
/// The feed rate of the test moves (mm/min): slow enough to stop by hand
pub const JOG_FEED: f64 = 600.0;
/// The feed rate of the Z test moves (mm/min)
pub const JOG_FEED_Z: f64 = 300.0;

/// The state of the end-stops, as `M119` reports it (`None`: the build has no such axis)
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Endstops {
    pub x: Option<bool>,
    pub y: Option<bool>,
    pub z: Option<bool>,
}

impl Endstops {
    pub fn get(&self, axis: usize) -> Option<bool> {
        [self.x, self.y, self.z][axis]
    }
}

/// Reads `M119`: Marlin's `x_min: TRIGGERED` / `open` (with `marlin-compat`), or printhor's own
/// `M119 X 0 Y 1 Z 0`
pub fn parse_m119<S: AsRef<str>>(lines: &[S]) -> Endstops {
    let mut out = Endstops::default();
    for line in lines.iter().map(|l| l.as_ref().trim()) {
        let lower = line.to_ascii_lowercase();
        for (i, name) in crate::geometry::XYZ.iter().enumerate() {
            for suffix in ["_min:", "_max:"] {
                if let Some(rest) = lower.strip_prefix(&format!("{name}{suffix}")) {
                    let state = rest.trim().starts_with("triggered");
                    let slot = [&mut out.x, &mut out.y, &mut out.z];
                    *slot.into_iter().nth(i).unwrap() = Some(state);
                }
            }
        }
        if let Some(rest) = line.strip_prefix("M119") {
            let words: Vec<&str> = rest.split_whitespace().collect();
            for pair in words.chunks(2) {
                if let [axis, value] = pair {
                    let state = Some(*value == "1");
                    match *axis {
                        "X" => out.x = state,
                        "Y" => out.y = state,
                        "Z" => out.z = state,
                        _ => {}
                    }
                }
            }
        }
    }
    out
}

/// A heater as `M105` reports it
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HeaterTemp {
    pub current: f64,
    pub target: f64,
}

#[derive(Clone, Debug, Default, PartialEq)]
pub struct Temps {
    /// The hot-end of the active extruder (`T:`)
    pub hot_end: Option<HeaterTemp>,
    pub bed: Option<HeaterTemp>,
    /// The chamber (`C:`, `with-chamber`)
    pub chamber: Option<HeaterTemp>,
    /// The hot-end of every extruder (`T0:`, `T1:`..., with more than one): empty with one
    pub hot_ends: Vec<HeaterTemp>,
}

impl Temps {
    /// Whether it reports any heater
    pub fn any(&self) -> bool {
        self.hot_end.is_some() || self.bed.is_some() || self.chamber.is_some()
    }
}

/// Reads `M105` (` T:25.1 /0.0 T@:0 B:24.8 /60.0 B@:127`, after `ok` or alone; ` T0:… /… @0:…
/// T1:…` with more than one extruder, ` C:… /… C@:…` with the chamber). The `echo:` lines are not
/// temperatures (`M802` has a `C:`, the temperature of its thermistor)
pub fn parse_m105<S: AsRef<str>>(lines: &[S]) -> Temps {
    let mut out = Temps::default();
    for line in lines.iter().map(|l| l.as_ref()) {
        if line.trim_start().starts_with("echo:") {
            continue;
        }
        let words: Vec<&str> = line.split_whitespace().collect();
        for (i, word) in words.iter().enumerate() {
            let Some((name, value)) = word.split_once(':') else { continue };
            let Ok(current) = value.parse::<f64>() else { continue };
            let target = words.get(i + 1).and_then(|w| w.strip_prefix('/')).and_then(|v| v.parse::<f64>().ok()).unwrap_or(0.0);
            let heater = HeaterTemp { current, target };
            match name {
                "T" => out.hot_end = Some(heater),
                "B" => out.bed = Some(heater),
                "C" => out.chamber = Some(heater),
                _ => {
                    // `T<n>:` in order (`T0:` first)
                    if let Some(n) = name.strip_prefix('T').and_then(|n| n.parse::<usize>().ok())
                        && n == out.hot_ends.len()
                    {
                        out.hot_ends.push(heater);
                    }
                }
            }
        }
    }
    out
}

/// The commands that turn every heater of a build off: the hot-end of each extruder (`M104 T<n>
/// S0` with more than one), the bed and the chamber
pub fn heaters_off(hot_end: bool, extruders: usize, bed: bool, chamber: bool) -> Vec<String> {
    let mut out = Vec::new();
    if hot_end {
        match extruders {
            0 | 1 => out.push("M104 S0".to_string()),
            n => out.extend((0..n).map(|t| format!("M104 T{t} S0"))),
        }
    }
    if bed {
        out.push("M140 S0".to_string());
    }
    if chamber {
        out.push("M141 S0".to_string());
    }
    out
}

/// The command that turns off the heater of an autotune (`M303 E<heater>`): the hot-end of an
/// extruder (0..., `M104 T<n> S0` with more than one), the bed (-1) or the chamber (-2). A new
/// target ends the autotune that runs
pub fn heater_off(heater: i32, extruders: usize) -> String {
    match heater {
        -2 => "M141 S0".to_string(),
        -1 => "M140 S0".to_string(),
        n if extruders > 1 => format!("M104 T{n} S0"),
        _ => "M104 S0".to_string(),
    }
}

/// A temperature a thermistor reads at room temperature, with the heater off: below it, an open
/// thermistor (unplugged, broken wire); above, a short or the wrong thermistor type
pub fn plausible_room_temp(t: f64) -> bool {
    (5.0..=45.0).contains(&t)
}

/// A thermistor as `M802` reports it
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Thermistor {
    /// `T` (hot-end), `B` (bed) or `C` (chamber)
    pub heater: char,
    /// Measured resistance (Ohm)
    pub resistance: f64,
    /// The temperature it gives (°C)
    pub celsius: f64,
    /// The model: nominal resistance at 25 °C, beta, pull-up (Ohm)
    pub r25: f64,
    pub beta: f64,
    pub pull_up: f64,
    /// What the ADC measured, when the firmware reports it (`adc:`, `vadc:`, `vref:`/`vnom:`):
    /// the 12-bit sample, its voltage at the ADC pin and the reference of the ADC (its full scale),
    /// in millivolts
    pub sample: Option<f64>,
    pub adc_mv: Option<f64>,
    pub reference_mv: Option<f64>,
    /// The board measured its reference (its internal one, `vref:`); else it is the nominal one
    /// (`vnom:`)
    pub reference_measured: bool,
}

/// What a thermistor reading says
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ThermistorState {
    /// A huge resistance: unplugged, or a broken wire
    Open,
    /// Close to 0: two wires touching, or a wrong connector
    Short,
    /// Within the range of the model at room temperature (heater cold)
    RoomOk,
    /// Plausible, but not at room temperature (the heater is warm, or the model is not this
    /// thermistor: check the beta and the nominal resistance)
    Other,
}

/// Reads `M802` (`echo:M802 T R:98765.43 C:24.90 R25:100000.00 beta:3950.00 pullup:4700.00
/// adc:3923 vadc:3161 vref:3300`; the ADC part only since printhor 0.1.0)
pub fn parse_m802<S: AsRef<str>>(lines: &[S]) -> Vec<Thermistor> {
    lines
        .iter()
        .filter_map(|l| {
            let rest = l.as_ref().trim().strip_prefix("echo:M802 ")?;
            let mut words = rest.split_whitespace();
            let heater = words.next()?.chars().next()?;
            let optional = |key: &str| rest.split_whitespace().find_map(|w| w.strip_prefix(key)).and_then(|v| v.parse::<f64>().ok());
            let value = |key: &str| optional(key).unwrap_or(f64::NAN);
            let measured = optional("vref:");
            Some(Thermistor {
                heater,
                resistance: value("R:"),
                celsius: value("C:"),
                r25: value("R25:"),
                beta: value("beta:"),
                pull_up: value("pullup:"),
                sample: optional("adc:"),
                adc_mv: optional("vadc:"),
                reference_mv: measured.or_else(|| optional("vnom:")),
                reference_measured: measured.is_some(),
            })
        })
        .collect()
}

impl Thermistor {
    /// What the reading says, with the heater cold (the room at 10 to 40 °C)
    pub fn state(&self) -> ThermistorState {
        if !self.resistance.is_finite() || self.resistance > 50.0 * self.r25 {
            ThermistorState::Open
        } else if self.resistance < 10.0 {
            ThermistorState::Short
        } else if (0.3 * self.r25..=1.7 * self.r25).contains(&self.resistance) {
            ThermistorState::RoomOk
        } else {
            ThermistorState::Other
        }
    }
}

/// Reads the position of `M114` (` X:10.00 Y:20.00 Z:5.00 E:0.00 Count X:...`): X, Y, Z, E
pub fn parse_m114<S: AsRef<str>>(lines: &[S]) -> [Option<f64>; 4] {
    let mut out = [None; 4];
    for line in lines.iter().map(|l| l.as_ref()) {
        // The step counts follow "Count": not positions
        let positions = line.split("Count").next().unwrap_or("");
        for word in positions.split_whitespace() {
            for (i, prefix) in ["X:", "Y:", "Z:", "E:"].iter().enumerate() {
                if out[i].is_none()
                    && let Some(v) = word.strip_prefix(prefix).and_then(|v| v.parse::<f64>().ok())
                {
                    out[i] = Some(v);
                }
            }
        }
    }
    out
}

/// The result of a PID autotune (`M303`): the final `#define DEFAULT_Kp 21.73` lines, else the
/// last ` Kp: … Ki: … Kd: …` estimate. `None` when it failed
pub fn parse_pid<S: AsRef<str>>(lines: &[S]) -> Option<[f64; 3]> {
    if lines.iter().any(|l| l.as_ref().contains("PID Autotune failed")) {
        return None;
    }
    let mut defines = [None; 3];
    let mut last = None;
    for line in lines.iter().map(|l| l.as_ref().trim()) {
        if let Some(rest) = line.strip_prefix("#define DEFAULT_") {
            let mut words = rest.split_whitespace();
            if let (Some(name), Some(value)) = (words.next(), words.next().and_then(|v| v.parse::<f64>().ok())) {
                for (i, k) in ["Kp", "Ki", "Kd"].iter().enumerate() {
                    if name.ends_with(k) {
                        defines[i] = Some(value);
                    }
                }
            }
        }
        let value = |key: &str| {
            let words: Vec<&str> = line.split_whitespace().collect();
            words.iter().position(|w| *w == key).and_then(|i| words.get(i + 1)).and_then(|v| v.parse::<f64>().ok())
        };
        if let (Some(p), Some(i), Some(d)) = (value("Kp:"), value("Ki:"), value("Kd:")) {
            last = Some([p, i, d]);
        }
    }
    match defines {
        [Some(p), Some(i), Some(d)] => Some([p, i, d]),
        _ => last,
    }
}

/// The steps per mm of the extruder from a test: `requested` mm asked for, `extruded` measured
pub fn e_steps(current: f64, requested: f64, extruded: f64) -> Option<f64> {
    (current > 0.0 && requested > 0.0 && extruded > 0.0 && extruded < 2.0 * requested).then(|| current * requested / extruded)
}

/// The query of the extrusion mode before the extruder tests: `M200` without words reports
/// `M200 S<0/1> D<diameter> L<limit>`
pub const VOLUMETRIC_QUERY: &str = "M200";
/// The volumetric extrusion back on after an extruder test that turned it off ([extrude])
pub const VOLUMETRIC_ON: &str = "M200 S1";
/// The volumetric extrusion back off after an extruder test in strand out of the nozzle that turned
/// it on ([extrude_in])
pub const VOLUMETRIC_OFF: &str = "M200 S0";

/// Whether the reply to [VOLUMETRIC_QUERY] reports the volumetric extrusion enabled (`S1`): the E
/// words are then volumes (mm³), after `M200 S1`, or from the boot with `VOLUMETRIC_DEFAULT_ON`
/// (Marlin's, off by default). A firmware without `with-volumetric-extrusion` (Marlin's
/// `NO_VOLUMETRICS`) does not know `M200` (`Unknown command`, an error): disabled
pub fn volumetric_enabled<S: AsRef<str>>(reply: &[S]) -> bool {
    crate::console::parse_report(reply).get("M200").and_then(|words| words.get(&'S').copied()).is_some_and(|s| s != 0.0)
}

/// The flow the extruder tests extrude at by default (mm³/s): what any hot-end melts, also for the
/// steps per mm test (100 mm of 1.75 mm filament in about a minute)
pub const EXTRUDE_FLOW: f64 = 4.0;
/// The highest flow at which the steps per mm test is right (mm³/s): above it a hot-end may not melt
/// all the filament, the extruder slips and the steps come out too high
pub const STEPS_TEST_MAX_FLOW: f64 = 5.0;
/// The slowest and the fastest the extruder tests extrude (mm/s of filament)
pub const MIN_EXTRUDE_SPEED: f64 = 0.1;
pub const MAX_EXTRUDE_SPEED: f64 = 30.0;

/// The cross-section of the filament (mm²): 0 for a diameter that is not above zero
fn filament_area(filament: f64) -> f64 {
    match filament.is_finite() && filament > 0.0 {
        true => std::f64::consts::PI * filament * filament / 4.0,
        false => 0.0,
    }
}

/// The flow of `speed` mm/s of filament of `filament` mm (mm³/s)
pub fn extrude_flow(speed: f64, filament: f64) -> f64 {
    speed * filament_area(filament)
}

/// The filament speed (mm/s) of a `flow` (mm³/s) of filament of `filament` mm, within what the
/// extruder tests take ([MIN_EXTRUDE_SPEED], `max`), to a tenth
pub fn speed_of_flow(flow: f64, filament: f64, max: f64) -> f64 {
    let area = filament_area(filament);
    let speed = if area > 0.0 { flow / area } else { MIN_EXTRUDE_SPEED };
    extrude_speed((speed * 10.0).floor() / 10.0, max)
}

/// An extrusion speed typed (mm/s) within what the extruder tests take: [MIN_EXTRUDE_SPEED] to
/// `max` (the top speed of E on the board, [MAX_EXTRUDE_SPEED] at most)
pub fn extrude_speed(speed: f64, max: f64) -> f64 {
    let max = if max.is_finite() { max.clamp(MIN_EXTRUDE_SPEED, MAX_EXTRUDE_SPEED) } else { MAX_EXTRUDE_SPEED };
    if speed.is_finite() { speed.clamp(MIN_EXTRUDE_SPEED, max) } else { MIN_EXTRUDE_SPEED }
}

/// The longest retraction the extruder tests try (mm): the firmware retraction length allows 20
pub const MAX_RETRACT_LENGTH: f64 = 20.0;
/// The fastest retraction the extruder tests try (mm/s)
pub const MAX_RETRACT_SPEED: f64 = 150.0;

/// The retraction of the extruder tests: what a print does at the end of a line, so that the nozzle
/// stops oozing. Sent as E moves, not `G10`/`G11`: the filament moved is exactly this, whatever
/// the firmware retraction keeps (its recover extra, its Z lift, whether it is retracted already)
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Retraction {
    /// Filament pulled back (mm)
    pub length: f64,
    /// Its speed (mm/s)
    pub speed: f64,
    /// The speed it is given back at (mm/s)
    pub recover_speed: f64,
}

impl Retraction {
    /// Within what the tests try: 0 to [MAX_RETRACT_LENGTH] mm, 1 to [MAX_RETRACT_SPEED] mm/s
    pub fn clamped(self) -> Self {
        let speed = |v: f64| if v.is_finite() { v.clamp(1.0, MAX_RETRACT_SPEED) } else { 1.0 };
        Self {
            length: if self.length.is_finite() { self.length.clamp(0.0, MAX_RETRACT_LENGTH) } else { 0.0 },
            speed: speed(self.speed),
            recover_speed: speed(self.recover_speed),
        }
    }

    /// The filament that goes into the extruder with [extrude]: the `recover` mm given back
    /// first, the `mm` extruded, less this retraction at the end
    pub fn fed(&self, mm: f64, recover: f64) -> f64 {
        recover + mm - self.length
    }
}

/// The commands that feed `mm` of filament at `feed` mm/min as a print does, and wait for it:
/// relative E (`M83`), the `recover` mm retracted before given back (at its recover speed), the
/// move, the `retraction` at the end, `M400`. With the volumetric extrusion enabled (`volumetric`,
/// [volumetric_enabled]) its E words would be mm³, 2.4 times less filament of 1.75 mm (the extruder
/// calibration would suggest 2.4 times its steps per mm): it is turned off for the moves (`M200
/// S0`, the diameter kept), and back on after them with [VOLUMETRIC_ON], also when they fail
pub fn extrude(mm: f64, feed: f64, recover: f64, retraction: &Retraction, volumetric: bool) -> Vec<String> {
    use crate::settings::gcode_number as n;
    let r = retraction.clamped();
    let mut out: Vec<String> = volumetric.then(|| "M200 S0".to_string()).into_iter().collect();
    out.push("M83".into());
    if recover > 0.0 {
        out.push(format!("G1 E{} F{}", n(recover), n(r.recover_speed * 60.0)));
    }
    out.push(format!("G1 E{} F{}", n(mm), n(feed)));
    if r.length > 0.0 {
        out.push(format!("G1 E-{} F{}", n(r.length), n(r.speed * 60.0)));
    }
    out.push("M400".into());
    out
}

/// How the lengths of the extruder tests are meant
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ExtrudeUnits {
    /// Filament going into the extruder (mm). Always for the steps per mm test, which measures it
    Filament,
    /// Strand coming out of a nozzle of this diameter (mm), as wide as the nozzle: its volume, with
    /// the volumetric extrusion (`with-volumetric-extrusion`), as a print gives it
    Nozzle(f64),
}

impl ExtrudeUnits {
    /// The filament (mm, of `filament` mm) that `mm` of these units take
    pub fn filament_of(self, mm: f64, filament: f64) -> f64 {
        match self {
            Self::Filament => mm,
            Self::Nozzle(nozzle) => match filament_area(filament) {
                a if a > 0.0 => mm * filament_area(nozzle) / a,
                _ => 0.0,
            },
        }
    }

    /// The volume (mm³) of `mm` of these units, the filament of `filament` mm
    pub fn volume_of(self, mm: f64, filament: f64) -> f64 {
        match self {
            Self::Filament => mm * filament_area(filament),
            Self::Nozzle(nozzle) => mm * filament_area(nozzle),
        }
    }
}

/// The extrusion mode a board reports to [VOLUMETRIC_QUERY]: whether enabled ([volumetric_enabled]),
/// and its filament diameter (`D`, mm; `None` when not reported: a firmware without the volumetric
/// extrusion)
pub fn board_volumetric<S: AsRef<str>>(reply: &[S]) -> (bool, Option<f64>) {
    let report = crate::console::parse_report(reply);
    let words = report.get("M200");
    let enabled = words.and_then(|w| w.get(&'S').copied()).is_some_and(|s| s != 0.0);
    let diameter = words.and_then(|w| w.get(&'D').copied()).filter(|d| d.is_finite() && *d > 0.0);
    (enabled, diameter)
}

/// [extrude] in `units`. Of filament: [extrude]. Of strand out of the nozzle: with the volumetric
/// extrusion, turned on for the moves when the board has it off (`volumetric`), as it was after
/// them ([extrude_restore]): the extrusion its volume (mm³), the retraction and what it gives back
/// the volume of their filament (of the board's `filament` diameter, mm): the same filament as with
/// [extrude]. The speeds stay mm/s of filament: the firmware moves an extruder-only move at its F
/// along the filament (the E word over the filament cross-section)
pub fn extrude_in(units: ExtrudeUnits, mm: f64, feed: f64, recover: f64, retraction: &Retraction, volumetric: bool, filament: f64) -> Vec<String> {
    let ExtrudeUnits::Nozzle(_) = units else {
        return extrude(mm, feed, recover, retraction, volumetric);
    };
    use crate::settings::gcode_number as n;
    let thread = ExtrudeUnits::Filament;
    let r = retraction.clamped();
    let mut out: Vec<String> = (!volumetric).then(|| VOLUMETRIC_ON.to_string()).into_iter().collect();
    out.push("M83".into());
    if recover > 0.0 {
        out.push(format!("G1 E{} F{}", n(thread.volume_of(recover, filament)), n(r.recover_speed * 60.0)));
    }
    out.push(format!("G1 E{} F{}", n(units.volume_of(mm, filament)), n(feed)));
    if r.length > 0.0 {
        out.push(format!("G1 E-{} F{}", n(thread.volume_of(r.length, filament)), n(r.speed * 60.0)));
    }
    out.push("M400".into());
    out
}

/// What [extrude_in] leaves to undo after its moves, also when they fail: the volumetric extrusion
/// back as the board had it (`volumetric`)
pub fn extrude_restore(units: ExtrudeUnits, volumetric: bool) -> Option<&'static str> {
    match (units, volumetric) {
        (ExtrudeUnits::Filament, true) => Some(VOLUMETRIC_ON),
        (ExtrudeUnits::Nozzle(_), false) => Some(VOLUMETRIC_OFF),
        _ => None,
    }
}

/// The query of the pressure advance factor of the board: `M900` without words reports it
pub const PRESSURE_ADVANCE_QUERY: &str = "M900";

/// The pressure advance factor (s) a board reports: the `echo:Advance K=0.5` of `M900` without
/// words, or the `M900 K0.5` of `M503`. `None`: not in the reply (a firmware without it)
pub fn board_pressure_advance<S: AsRef<str>>(lines: &[S]) -> Option<f64> {
    let valid = |k: f64| (k.is_finite() && k >= 0.0).then_some(k);
    lines.iter().rev().find_map(|l| {
        let text = l.as_ref().trim();
        let text = text.strip_prefix("echo:").unwrap_or(text).trim();
        match text.strip_prefix("Advance K=") {
            Some(k) => k.trim().parse().ok().and_then(valid),
            None => crate::console::parse_report(&[text]).get("M900").and_then(|w| w.get(&'K').copied()).and_then(valid),
        }
    })
}

/// The extrusions of the extruder tests without pressure advance, the board's factor being `k`:
/// `K0` before their moves and `k` back after them (also when they fail). Synchronized with the
/// motion (each move takes the factor in effect when it is planned): no wait needed. `None` when
/// the board has none (`k` 0)
pub fn without_pressure_advance(k: f64) -> Option<[String; 2]> {
    (k > 0.0).then(|| ["M900 K0".to_string(), format!("M900 K{}", crate::settings::gcode_number(k))])
}

/// The probe Z offset after the paper test: the nozzle touched the paper at `touch_z` (it should
/// have been 0), as Marlin's `M851 Z` adjustment
pub fn probe_z_after_paper(offset_z: f64, touch_z: f64) -> f64 {
    offset_z + touch_z
}

/// The query of the probe offset of the board: `M851` without words reports it
pub const PROBE_OFFSET_QUERY: &str = "M851";

/// The tool to probe offset a board reports (X, Y, Z; `None`: not in the reply): the
/// `echo:Probe Offset X33.00 Y-4.00 Z-4.80` of `M851` without words, or the `M851 X33.00 Y-4.00
/// Z-4.80` of `M503`. The offset the board uses now: its EEPROM (`M500`) may hold another one than
/// the configuration
pub fn parse_probe_offset<S: AsRef<str>>(lines: &[S]) -> Option<[Option<f64>; 3]> {
    parse_xyz_words(lines, &["Probe Offset", "M851"])
}

/// The X, Y, Z words of the last line (`echo:` or not) that starts with one of `prefixes`, up to a
/// `;` (`X33.00`, `X:33.00`; `None`: not in the line). `None` without such a line with any of them
fn parse_xyz_words<S: AsRef<str>>(lines: &[S], prefixes: &[&str]) -> Option<[Option<f64>; 3]> {
    lines.iter().rev().find_map(|l| {
        let text = l.as_ref().trim();
        let text = text.strip_prefix("echo:").unwrap_or(text).trim();
        let rest = prefixes.iter().find_map(|p| text.strip_prefix(p))?;
        let mut out = [None; 3];
        for word in rest.split(';').next().unwrap_or_default().split_whitespace() {
            let Some(i) = word.chars().next().and_then(|c| "XYZ".find(c.to_ascii_uppercase())) else { continue };
            if let Ok(v) = word[1..].trim_start_matches(':').parse::<f64>() {
                out[i] = Some(v);
            }
        }
        out.iter().any(Option::is_some).then_some(out)
    })
}

/// The difference between a probe offset of the board and one of the configuration beyond which
/// they are not the same: the board reports it with two decimals (rounded)
pub const PROBE_OFFSET_TOLERANCE: f64 = 0.006;

/// A probe offset axis (X, Y, Z) the board (`M851`) does not share with the configuration
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OffsetMismatch {
    pub axis: char,
    pub board: f64,
    pub config: f64,
}

/// The axes whose probe offset the board (`M851`) and the configuration do not share: the board
/// was built with another one, or its EEPROM keeps an older one (`M500`, restored at every boot).
/// An axis either one does not know is left out
pub fn probe_offset_mismatch(board: &[Option<f64>; 3], config: &[Option<f64>; 3]) -> Vec<OffsetMismatch> {
    (0..3)
        .filter_map(|i| match (board[i], config[i]) {
            (Some(b), Some(c)) if (b - c).abs() > PROBE_OFFSET_TOLERANCE => Some(OffsetMismatch { axis: ['X', 'Y', 'Z'][i], board: b, config: c }),
            _ => None,
        })
        .collect()
}

/// The command that sets the probe offset of the axes given (`M851 X33 Y-4 Z-4.8`); `None` without
/// any
pub fn probe_offset_command(offset: &[Option<f64>; 3]) -> Option<String> {
    let words: Vec<String> = (0..3)
        .filter_map(|i| offset[i].map(|v| format!("{}{}", ['X', 'Y', 'Z'][i], crate::settings::gcode_number(v))))
        .collect();
    (!words.is_empty()).then(|| format!("M851 {}", words.join(" ")))
}

/// The logical Z a full homing (`G28`) leaves the nozzle at, as printhor computes it: the Z of the
/// homing point (`origin_z`, the bed plane) shifted by the home offset (`M206`), plus
/// `Z_AFTER_HOMING_MM` above the plane where the probe (or the Z end-stop) triggered, where the
/// nozzle is `-probe_z` above the bed (Marlin's convention: a negative Z, a probe below the nozzle)
pub fn homing_z(origin_z: f64, home_offset_z: f64, probe_z: Option<f64>, z_after_homing: f64) -> f64 {
    origin_z + home_offset_z - probe_z.unwrap_or(0.0) + z_after_homing
}

/// The difference between the Z a homing reports (`M114`, two decimals) and [homing_z] beyond
/// which the board does not use the offsets of the configuration
pub const HOMING_Z_TOLERANCE: f64 = 0.05;

/// The laser/spindle of an FDM machine (`with-laser-or-spindle` with an extruder): the tool after
/// the extruders (`T1` with one). Selected, the G-code positions are those of its tip, shifted by
/// its offset (`M218`: from the probe, plus the probe offset `M851`; from the nozzle without a
/// probe)
pub fn laser_spindle_tool(extruders: usize) -> usize {
    extruders
}

/// The query of the laser/spindle tool offset of the board: `M218` without words reports it
pub const LASER_SPINDLE_OFFSET_QUERY: &str = "M218";

/// How far the tip goes up (and back down) along the test fire of the laser (mm)
pub const LASER_TEST_FIRE_RISE: f64 = 5.0;

/// The test fire of the laser, the tip at the height `z` (G-code coordinate): constant mode (`M3`,
/// also along `G1` jogs; a `G0` switches it off) at 1 % of its power (`S3` of 255: a dot to aim
/// with, not to burn), and a `G1` [LASER_TEST_FIRE_RISE] mm up and back down to `z` with it on.
/// `M3` fires while stopped too, but the dot shows up as well where the laser only fires along a
/// motion, and its size changing with the height marks the focus. Up first (never towards the
/// bed), and absolute: back at `z` exactly, also when the rise was clamped at the end of the travel.
/// The `M5` of after waits for the motion queued before it: a quick stop (`M410`) turns it off at once
pub fn laser_test_fire(z: f64) -> Vec<String> {
    let n = crate::settings::gcode_number;
    vec![
        "G90".into(),
        "M3 S3".into(),
        format!("G1 Z{} F{}", n(z + LASER_TEST_FIRE_RISE), n(JOG_FEED_Z)),
        format!("G1 Z{} F{}", n(z), n(JOG_FEED_Z)),
    ]
}

/// The laser (or the spindle) off
pub const LASER_OFF: &str = "M5";

/// The test fire lasts this long at most (seconds): then off by itself
pub const LASER_TEST_FIRE_S: u32 = 20;

/// How high the nozzle marks the paper: over the bed, the mark right under its tip
pub const MARK_Z: f64 = 1.0;

/// The laser/spindle tool offset a board reports (X, Y, Z; `None`: not in the reply): the
/// `echo:M218 T1 X20.00 Y-10.00 Z-2.00` of `M218` without words, or the same line of `M503`
pub fn parse_laser_spindle_offset<S: AsRef<str>>(lines: &[S]) -> Option<[Option<f64>; 3]> {
    parse_xyz_words(lines, &["M218"])
}

/// The nozzle over the point to mark (X, Y), [MARK_Z] above the bed: the nozzle selected (`T0`),
/// up first, then over the point, then down
pub fn nozzle_to_mark(mark: [f64; 2]) -> Vec<String> {
    let n = crate::settings::gcode_number;
    vec![
        "T0".into(),
        "G90".into(),
        format!("G1 Z{} F{}", n(MARK_Z + 5.0), n(JOG_FEED_Z)),
        format!("G1 X{} Y{} F{}", n(mark[0]), n(mark[1]), n(JOG_FEED * 5.0)),
        format!("G1 Z{} F{}", n(MARK_Z), n(JOG_FEED_Z)),
        "M400".into(),
    ]
}

/// The laser/spindle (tool `tool`) over the mark (X, Y): 5 mm up first, with the nozzle, then the
/// tool selected (its frame: the position does not change), then over the point. Its height stays:
/// it is lowered by hand to the focus (or to touch the paper)
pub fn laser_spindle_to_mark(tool: usize, mark: [f64; 2]) -> Vec<String> {
    let n = crate::settings::gcode_number;
    let mut commands = jog('Z', 5.0, JOG_FEED_Z);
    commands.extend([
        format!("T{tool}"),
        "G90".into(),
        format!("G1 X{} Y{} F{}", n(mark[0]), n(mark[1]), n(JOG_FEED * 5.0)),
        "M400".into(),
    ]);
    commands
}

/// The laser/spindle tool offset once its tip was brought over the mark left by the nozzle:
/// `reached` is the position read then (`M114`, in the frame of the laser/spindle, shifted by its
/// offset `current` and, with a probe, by the probe offset P too) and `mark` where the nozzle
/// marked (X, Y, and Z the surface of the paper). The nozzle is at `reached - P - current`, the tip
/// at `mark`: the offset is `mark - reached + current`, P out of it (the offset is from the
/// probe, P stays). `with_z`: Z too (the focus of the laser, the bit touching the paper), else kept
pub fn laser_spindle_offset_from_mark(current: [f64; 3], reached: [f64; 3], mark: [f64; 3], with_z: bool) -> [f64; 3] {
    let mut out = current;
    for i in 0..if with_z { 3 } else { 2 } {
        out[i] = mark[i] - reached[i] + current[i];
    }
    out
}

/// The check of the offset: away from the mark and back, with the tool still selected (its tip
/// must end over the mark)
pub fn away_and_back(mark: [f64; 2], away: f64) -> Vec<String> {
    let n = crate::settings::gcode_number;
    vec![
        "G90".into(),
        format!("G1 X{} Y{} F{}", n(mark[0] + away), n(mark[1] + away), n(JOG_FEED * 5.0)),
        format!("G1 X{} Y{} F{}", n(mark[0]), n(mark[1]), n(JOG_FEED * 5.0)),
        "M400".into(),
    ]
}

/// A probing (`G30`, each point of `G29`): where the probe touched the bed (X, Y) and the height
/// of the bed there above the bed plane of the homing (Z), from `Bed X: 110.00 Y: 110.00 Z: 0.12`
pub fn parse_probe<S: AsRef<str>>(lines: &[S]) -> Option<[f64; 3]> {
    lines.iter().rev().find_map(|l| {
        let words: Vec<&str> = l.as_ref().trim().strip_prefix("Bed")?.split_whitespace().collect();
        let value = |key: &str| words.iter().position(|w| *w == key).and_then(|i| words.get(i + 1)).and_then(|v| v.parse::<f64>().ok());
        Some([value("X:")?, value("Y:")?, value("Z:")?])
    })
}

/// The geometry after measuring where the true origin is: the head reports `measured` (G-code
/// coordinate) where `X0 Y0` (or `Z0`) should be. The offset to origin (the frame coordinate of the
/// travel minimum) moves by `-measured`; the world size and the world center stay
pub fn shift_origin(layout: &GeometryLayout, axis: usize, measured: f64) -> GeometryLayout {
    let mut out = *layout;
    out.homing_point[axis] -= measured;
    out
}

/// A relative test move of one axis (`mm`, negative backwards) at a slow feed rate
pub fn jog(axis: char, mm: f64, feed: f64) -> Vec<String> {
    vec!["G91".into(), format!("G1 {axis}{} F{}", crate::settings::gcode_number(mm), crate::settings::gcode_number(feed)), "G90".into()]
}

/// The middle of the travel of each axis (G-code coordinates): where `G92` puts the head the user
/// placed in the middle by hand, before the direction test
pub fn middle_of_travel(layout: &GeometryLayout) -> [f64; 3] {
    layout.travel_center()
}

/// The square of the speed test: around the center of the operating area (the travel), `half` mm
/// each side (the corners of the path)
pub fn speed_square(layout: &GeometryLayout, half: f64) -> [[f64; 2]; 4] {
    let c = layout.travel_center();
    [[c[0] - half, c[1] - half], [c[0] + half, c[1] - half], [c[0] + half, c[1] + half], [c[0] - half, c[1] + half]]
}

/// The dynamics of an axis: its top speed (mm/s), acceleration (mm/s²) and jerk (mm/s³, the slope
/// of the acceleration of the S-curve profile)
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Dynamics {
    pub speed: f64,
    pub accel: f64,
    pub jerk: f64,
}

impl Dynamics {
    /// The runtime commands of the speed, the acceleration and the jerk, in this order
    pub const CODES: [&'static str; 3] = ["M203", "M201", "M800"];

    pub const fn new(speed: f64, accel: f64, jerk: f64) -> Self {
        Self { speed, accel, jerk }
    }

    /// The speed (0), the acceleration (1) or the jerk (2)
    pub fn get(&self, i: usize) -> f64 {
        match i {
            0 => self.speed,
            1 => self.accel,
            _ => self.jerk,
        }
    }

    /// With the speed (0), the acceleration (1) or the jerk (2) set to `value`
    pub fn with(self, i: usize, value: f64) -> Self {
        match i {
            0 => Self { speed: value, ..self },
            1 => Self { accel: value, ..self },
            _ => Self { jerk: value, ..self },
        }
    }

    /// Each value, the larger of both
    pub fn max(self, other: Self) -> Self {
        Self::new(self.speed.max(other.speed), self.accel.max(other.accel), self.jerk.max(other.jerk))
    }

    /// The speed never above `max_speed` (the maximum of the board)
    pub fn capped(self, max_speed: Option<f64>) -> Self {
        match max_speed {
            Some(max) if max > 0.0 && self.speed > max => Self { speed: max, ..self },
            _ => self,
        }
    }

    /// Every value a number above zero (a value a test can send)
    pub fn is_valid(&self) -> bool {
        [self.speed, self.accel, self.jerk].iter().all(|v| v.is_finite() && *v > 0.0)
    }

    /// The dynamics of `axis` (`'X'`) a report of `M503` gives (`M203`, `M201`, `M800`): `None`
    /// when one of them is missing
    pub fn of_report(report: &crate::console::Report, axis: char) -> Option<Self> {
        let value = |i: usize| report.get(Self::CODES[i]).and_then(|w| w.get(&axis.to_ascii_uppercase()).copied());
        Some(Self::new(value(0)?, value(1)?, value(2)?))
    }
}

/// The runtime command that sets the speed (0, `M203`), the acceleration (1, `M201`) or the jerk
/// (2, `M800`) of `axes`: `M201 X3000 Y3000 Z200`
pub fn dynamics_command(i: usize, axes: &[(char, Dynamics)]) -> String {
    let words: Vec<String> = axes.iter().map(|(axis, d)| format!("{}{}", axis.to_ascii_uppercase(), crate::settings::gcode_number(d.get(i)))).collect();
    format!("{} {}", Dynamics::CODES[i.min(2)], words.join(" "))
}

/// A limit the board runs (`M503`) that is not the one of the configuration
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LimitMismatch {
    pub axis: char,
    /// The speed (0), the acceleration (1) or the jerk (2)
    pub i: usize,
    pub board: f64,
    pub config: f64,
}

/// The limits of `axes` where the board and the configuration differ, beyond the rounding of the
/// report (two decimals, or 0.1 %): the board was built with other values, or its EEPROM keeps
/// older ones (`M500`, restored at every boot). An axis either one does not know is left out
pub fn limits_mismatch(axes: &[char], board: &[Option<Dynamics>], config: &[Option<Dynamics>]) -> Vec<LimitMismatch> {
    let mut out = Vec::new();
    for (k, axis) in axes.iter().enumerate() {
        let (Some(Some(b)), Some(Some(c))) = (board.get(k), config.get(k)) else { continue };
        for i in 0..3 {
            let (vb, vc) = (b.get(i), c.get(i));
            if (vb - vc).abs() > 0.01f64.max(vc.abs() * 1e-3) {
                out.push(LimitMismatch { axis: *axis, i, board: vb, config: vc });
            }
        }
    }
    out
}

/// The target of the speed test, picked in a list: the limits of the configuration, those of the
/// board as they are, a target print speed (low, medium, high) or the values of the user
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum SpeedProfile {
    /// The limits of the configuration (`DEFAULT_MAX_SPEED_PS`, `DEFAULT_MAX_ACCEL_PS`,
    /// `DEFAULT_MAX_JERK_PS`): what the next build boots with
    #[default]
    Config,
    /// The limits of the board now (`M203`, `M201`, `M800`)
    Board,
    /// Quality: fine details and overhangs
    Low,
    /// Everyday printing
    Medium,
    /// Fast drafts
    High,
    /// The values of the user: editing any value picks it
    Custom,
}

impl SpeedProfile {
    pub const ALL: [SpeedProfile; 6] =
        [SpeedProfile::Config, SpeedProfile::Board, SpeedProfile::Low, SpeedProfile::Medium, SpeedProfile::High, SpeedProfile::Custom];

    pub fn id(self) -> &'static str {
        match self {
            SpeedProfile::Config => "config",
            SpeedProfile::Board => "board",
            SpeedProfile::Low => "low",
            SpeedProfile::Medium => "medium",
            SpeedProfile::High => "high",
            SpeedProfile::Custom => "custom",
        }
    }

    pub fn from_id(id: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|p| p.id() == id)
    }

    /// The target dynamics of a print speed for `axis` (`'X'`, `'Y'`, `'Z'`), before the cap of
    /// the board (see [Dynamics::capped]). X and Y: a slicer's print speed, the acceleration a well
    /// built printer keeps at it, and the jerk reaching that acceleration in 60-100 ms. Z: a lead
    /// screw's. `None` for the configuration, the board and the custom values (not fixed) and for
    /// the other axes
    pub fn preset(self, axis: char) -> Option<Dynamics> {
        let xy = match axis.to_ascii_uppercase() {
            'X' | 'Y' => true,
            'Z' => false,
            _ => return None,
        };
        Some(match (self, xy) {
            (SpeedProfile::Low, true) => Dynamics::new(50.0, 1000.0, 10_000.0),
            (SpeedProfile::Medium, true) => Dynamics::new(100.0, 2500.0, 30_000.0),
            (SpeedProfile::High, true) => Dynamics::new(200.0, 5000.0, 80_000.0),
            (SpeedProfile::Low, false) => Dynamics::new(5.0, 100.0, 1000.0),
            (SpeedProfile::Medium, false) => Dynamics::new(10.0, 200.0, 2500.0),
            (SpeedProfile::High, false) => Dynamics::new(15.0, 400.0, 6000.0),
            (SpeedProfile::Config | SpeedProfile::Board | SpeedProfile::Custom, _) => return None,
        })
    }
}

/// The nozzle diameters (mm) the ideal limits of the extruder can be computed for
pub const NOZZLES: [f64; 8] = [0.2, 0.25, 0.3, 0.4, 0.5, 0.6, 0.8, 1.0];

/// What the ideal limits of the extruder depend on (see [extruder_dynamics]): the largest line the
/// nozzle extrudes, the filament, the firmware retraction (`M207`, `M208`), the pressure advance
/// (`M900`) and the steps of the extruder (`M92 E`)
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Extrusion {
    /// Nozzle diameter (mm)
    pub nozzle: f64,
    /// Filament diameter (mm)
    pub filament: f64,
    /// Retraction length (mm, `M207 S`)
    pub retract_length: f64,
    /// Retraction speed (mm/s, `M207 F` in mm/min)
    pub retract_speed: f64,
    /// Recover speed (mm/s, `M208 F` in mm/min)
    pub recover_speed: f64,
    /// Pressure advance factor (s, `M900 K`): 0 without it
    pub pressure_advance: f64,
    /// Steps per mm of filament of the extruder (`M92 E`): 0 when not known
    pub steps_per_mm: f64,
}

impl Default for Extrusion {
    /// A 0.4 mm nozzle, 1.75 mm filament and the firmware retraction of printhor (3 mm at 45 mm/s,
    /// recovered at 25 mm/s), without pressure advance; the steps of the extruder not known
    fn default() -> Self {
        Self { nozzle: 0.4, filament: 1.75, retract_length: 3.0, retract_speed: 45.0, recover_speed: 25.0, pressure_advance: 0.0, steps_per_mm: 0.0 }
    }
}

impl Extrusion {
    /// The filament fed per mm of path of the largest line: its cross-section, 4 × nozzle²
    /// (Klipper's `max_extrude_cross_section`), over the one of the filament. 0.27 for a 0.4 mm
    /// nozzle and 1.75 mm filament
    pub fn max_ratio(&self) -> f64 {
        if self.filament <= 0.0 {
            return 0.0;
        }
        4.0 * self.nozzle * self.nozzle / (std::f64::consts::PI * self.filament * self.filament / 4.0)
    }

    /// With the retraction of a report of `M503` (`M207 S F`, `M208 F`, in mm/min), its filament
    /// (`M200 D`, when above zero), its pressure advance (`M900 K`) and the steps of its extruder
    /// (`M92 E`, when above zero), where it has them
    pub fn with_report(self, report: &crate::console::Report) -> Self {
        let word = |code: &str, w: char| report.get(code).and_then(|words| words.get(&w).copied()).filter(|v| v.is_finite() && *v >= 0.0);
        Self {
            filament: word("M200", 'D').filter(|d| *d > 0.0).unwrap_or(self.filament),
            retract_length: word("M207", 'S').unwrap_or(self.retract_length),
            retract_speed: word("M207", 'F').map_or(self.retract_speed, |f| f / 60.0),
            recover_speed: word("M208", 'F').map_or(self.recover_speed, |f| f / 60.0),
            pressure_advance: word("M900", 'K').unwrap_or(self.pressure_advance),
            steps_per_mm: word("M92", 'E').filter(|s| *s > 0.0).unwrap_or(self.steps_per_mm),
            ..self
        }
    }

    /// The retraction reaches its speed within half its length (`v²/L`, mm/s²); 0 without it
    fn retract_accel(&self) -> f64 {
        match self.retract_length > 0.0 {
            true => self.retract_speed * self.retract_speed / self.retract_length,
            false => 0.0,
        }
    }

    /// The top speed of the extruder (mm/s): the steps per second the board keeps up with
    /// (`step_rate`, all its motors together) over its steps per mm. `None` when either is not known
    pub fn top_speed(&self, step_rate: Option<f64>) -> Option<f64> {
        step_rate.filter(|r| *r > 0.0).zip(Some(self.steps_per_mm).filter(|s| *s > 0.0)).map(|(r, s)| r / s)
    }

    /// The top speed of the motor of the extruder (mm/s) with the pressure advance for the dynamics
    /// `xy` of X and Y, before any cap (see [extruder_dynamics]): it leads the filament of the
    /// extrusions by `K` times its speed, so it runs at `v + K·a` along the largest line (the
    /// retractions and the recovers are not advanced). 0 without pressure advance
    pub fn lead_speed(&self, xy: Dynamics) -> f64 {
        let k = self.pressure_advance;
        if !k.is_finite() || k <= 0.0 {
            return 0.0;
        }
        self.max_ratio() * (xy.speed + k * xy.accel)
    }
}

/// `value` rounded up to a multiple of `step`
fn round_up(value: f64, step: f64) -> f64 {
    (value / step - 1e-9).ceil() * step
}

/// The ideal limits of the extruder for the dynamics `xy` of X and Y (the larger of both):
/// - the extrusion never limits X and Y: the largest line ([Extrusion::max_ratio]) follows their
///   speed, acceleration and jerk (as Klipper's extruder-only limits);
/// - the retraction keeps its speed (and the recover), and reaches it within half its length
///   (`v²/L`);
/// - the jerk lets the S-curve reach that acceleration (`a²/v`);
/// - with pressure advance (`K`) the firmware plans every extrusion within the limits of its motor,
///   which leads the filament by `K` times its speed (its `motion::motor_constraints`): the motor
///   runs at `v + K·a` ([Extrusion::lead_speed]) and accelerates at `a + K·j` along the largest
///   line along X and Y. The retractions and the recovers are not advanced: as without it. The
///   speed is capped at what the steps of the extruder keep up with ([Extrusion::top_speed] of
///   `step_rate`): above it, the firmware lowers the acceleration of the moves that need more.
///
/// Rounded up (1 mm/s, 10 mm/s², 100 mm/s³)
pub fn extruder_dynamics(xy: Dynamics, extrusion: &Extrusion, step_rate: Option<f64>) -> Dynamics {
    let ratio = extrusion.max_ratio();
    let speed = (ratio * xy.speed).max(extrusion.retract_speed).max(extrusion.recover_speed);
    let retract_accel = extrusion.retract_accel();
    let accel = (ratio * xy.accel).max(retract_accel);
    let reach = match speed > 0.0 {
        true => accel * accel / speed,
        false => 0.0,
    };
    let jerk = (ratio * xy.jerk).max(reach);
    // The pressure advance: the lead of the motor (none without it)
    let k = extrusion.pressure_advance;
    let (speed, accel) = match k.is_finite() && k > 0.0 {
        true => {
            let lead = extrusion.lead_speed(xy);
            let lead = extrusion.top_speed(step_rate).map_or(lead, |top| lead.min(top));
            (speed.max(lead), accel.max(ratio * (xy.accel + k * xy.jerk)))
        }
        false => (speed, accel),
    };
    Dynamics::new(round_up(speed, 1.0), round_up(accel, 10.0), round_up(jerk, 100.0))
}

/// The height the speed test starts and ends at (Z, mm)
pub const SPEED_TEST_Z: f64 = 10.0;

/// The Z strokes of the speed test: up from [SPEED_TEST_Z], 20 mm at most and half the travel
/// left above (none when there is no room)
pub fn speed_test_z_stroke(layout: &GeometryLayout) -> Option<f64> {
    let stroke = ((layout.travel_max()[2] - SPEED_TEST_Z) / 2.0).min(20.0);
    (stroke >= 2.0).then_some(stroke)
}

/// The homing before the speed test (`G28` parks the head at the start of the X/Y travel), then
/// the nozzle over the center of the travel at [SPEED_TEST_Z]: where the test starts and ends
pub fn speed_test_home(layout: &GeometryLayout) -> Vec<String> {
    use crate::settings::gcode_number as n;
    let c = layout.travel_center();
    vec![
        "G28".to_string(),
        "G90".to_string(),
        format!("G1 Z{} F300", n(SPEED_TEST_Z)),
        format!("G1 X{} Y{} F3000", n(c[0]), n(c[1])),
        "M400".to_string(),
    ]
}

/// The speed of the X/Y move to the homing park when the build has no default travel speed (mm/s):
/// that of the other moves of the checks
pub const PARK_TRAVEL_FALLBACK: f64 = 50.0;

/// Back to where the homing parks the head, once homed: X and Y at the start of their travel (the
/// homing corner, where `G28` leaves them) at the default travel speed `travel` (mm/s; the
/// firmware's own park runs at it too), and Z at `z` (the height the homing leaves above the bed).
/// From Z `z_now`: Z first when it rises, so that the nozzle never crosses the bed low; last when
/// it comes down, over the corner. Not known: first
pub fn to_homing_park(layout: &GeometryLayout, z: f64, z_now: Option<f64>, travel: f64) -> Vec<String> {
    use crate::settings::gcode_number as n;
    let park = layout.travel_min();
    let z_move = format!("G1 Z{} F300", n(z));
    let xy_move = format!("G0 X{} Y{} F{}", n(park[0]), n(park[1]), n((travel * 60.0).round()));
    let (first, then) = match z_now.is_some_and(|now| now > z) {
        true => (xy_move, z_move),
        false => (z_move, xy_move),
    };
    vec!["G90".to_string(), first, then, "M400".to_string()]
}

/// The moves of the speed test, from the center of the travel at [SPEED_TEST_Z]: three squares
/// (`half` mm each side) and their diagonals, each line at the speed of the axis it moves (`xy`,
/// mm/s; the diagonals at the lower of both, as a print line), then, with `z` (its speed in mm/s
/// and the stroke), three strokes up and down; back at the center
pub fn speed_test_moves(layout: &GeometryLayout, half: f64, xy: [f64; 2], z: Option<(f64, f64)>) -> Vec<String> {
    use crate::settings::gcode_number as n;
    let square = speed_square(layout, half);
    let c = layout.travel_center();
    let feed = |mm_s: f64| n(mm_s * 60.0);
    let line = |p: [f64; 2], mm_s: f64| format!("G1 X{} Y{} F{}", n(p[0]), n(p[1]), feed(mm_s));
    let center = format!("G1 X{} Y{} F3000", n(c[0]), n(c[1]));
    let diagonal = xy[0].min(xy[1]);
    let mut moves = vec!["G90".to_string(), format!("G1 Z{} F300", n(SPEED_TEST_Z)), center.clone()];
    for _ in 0..3 {
        moves.push(line(square[0], diagonal));
        // The sides: along X, Y, X and Y
        for k in 1..=4 {
            moves.push(line(square[k % 4], xy[(k - 1) % 2]));
        }
        // The diagonals: both motors at once
        moves.push(line(square[2], diagonal));
        moves.push(line(square[0], diagonal));
    }
    if let Some((speed, stroke)) = z {
        for _ in 0..3 {
            moves.push(format!("G1 Z{} F{}", n(SPEED_TEST_Z + stroke), feed(speed)));
            moves.push(format!("G1 Z{} F{}", n(SPEED_TEST_Z), feed(speed)));
        }
    }
    moves.push(center);
    moves.push("M400".to_string());
    moves
}

/// The bed mesh off (`M420 S0`): the moves before the leveling go by the bed plane of the homing
pub const MESH_OFF: &str = "M420 S0";

/// The bed mesh applied (`M420 S1`: it fails without a valid mesh)
pub const MESH_ON: &str = "M420 S1";

/// How far inside the printable area the tramming corners are (mm, see [tramming_corners])
pub const TRAMMING_INSET: f64 = 30.0;

/// The corners for the bed tramming (leveling screws), `inset` mm inside the printable area the
/// nozzle reaches (the bed, not the travel from the end-stops)
pub fn tramming_corners(layout: &GeometryLayout, inset: f64) -> [[f64; 2]; 4] {
    let (lo, hi) = (layout.reachable_min(), layout.reachable_max());
    [[lo[0] + inset, lo[1] + inset], [hi[0] - inset, lo[1] + inset], [hi[0] - inset, hi[1] - inset], [lo[0] + inset, hi[1] - inset]]
}

/// Where the probe measures the tramming corners (`G30 X Y`: the probe goes there): the
/// [tramming_corners], each within the reach of the probe (see [probe_points]). The points the
/// nozzle visits while tramming, unless the probe can not get there
pub fn probe_corners(layout: &GeometryLayout, inset: f64, probe: [f64; 2]) -> [[f64; 2]; 4] {
    tramming_corners(layout, inset).map(|c| probe_point_near(layout, c, probe))
}

/// How far inside the edge of the bed the probe measures (mm, printhor's `MESH_LEVELING_INSET_MM`,
/// Marlin's `PROBING_MARGIN`)
pub const PROBING_MARGIN: f64 = 10.0;

/// Where the probe measures the bed nearest `p` (`G30 X Y`): within the reach of the probe
/// (`probe`, the tool to probe offset X and Y: the nozzle within the travel, as printhor checks
/// it) and [PROBING_MARGIN] inside the bed
fn probe_point_near(layout: &GeometryLayout, p: [f64; 2], probe: [f64; 2]) -> [f64; 2] {
    let (lo, hi) = (layout.travel_min(), layout.travel_max());
    let (bed_lo, bed_hi) = (layout.box_min(), layout.box_max());
    std::array::from_fn(|k| {
        let (low, high) = ((lo[k] + probe[k]).max(bed_lo[k] + PROBING_MARGIN), (hi[k] + probe[k]).min(bed_hi[k] - PROBING_MARGIN));
        if low <= high { p[k].clamp(low, high) } else { p[k].min(hi[k] + probe[k]).max(lo[k] + probe[k]) }
    })
}

/// Where the probe measures the bed for the leveling screws at `screws` (see [probe_corners])
pub fn probe_points(layout: &GeometryLayout, screws: &[[f64; 2]], probe: [f64; 2]) -> Vec<[f64; 2]> {
    screws.iter().map(|s| probe_point_near(layout, *s, probe)).collect()
}

/// The difference to the bed plane of the homing up to which a tramming corner is level (mm): the
/// drag of the paper tells no less
pub const TRAMMING_TOLERANCE: f64 = 0.05;

/// A tramming corner measured by the probe (`G30`)
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CornerReading {
    /// Where the probe touched (X, Y)
    pub at: [f64; 2],
    /// The height of the bed there above the bed plane of the homing (the Z probe point, where the
    /// paper test sets Z0), as `G30` reports it: below zero the nozzle stays above the paper at Z0
    /// there (that corner of the bed is low), above zero it presses it (high)
    pub bed: f64,
    /// The correction of the bed mesh there (`None`: no mesh)
    pub mesh: Option<f64>,
}

impl CornerReading {
    /// What the nozzle finds at Z0 there: the height of the bed, less the correction of the mesh
    /// with it applied (`with_mesh`, when there is one)
    pub fn left(&self, with_mesh: bool) -> f64 {
        match (with_mesh, self.mesh) {
            (true, Some(m)) => self.bed - m,
            _ => self.bed,
        }
    }
}

/// The metric threads of the leveling screws: (name, pitch in mm per turn)
pub const SCREW_PITCHES: [(&str, f64); 3] = [("M3", 0.5), ("M4", 0.7), ("M5", 0.8)];

/// The leveling screws of the bed: where they are and how their knobs move it
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BedScrews {
    /// The pitch of the thread (mm per turn, [SCREW_PITCHES])
    pub pitch: f64,
    /// A knob turned clockwise, seen from above, raises the bed there (closes the gap to the
    /// nozzle): the knobs under the bed of most printers (Klipper's `CW-M3`)
    pub clockwise_raises: bool,
    /// Where the screws are (X, Y), from the front left, counter-clockwise seen from above.
    /// `None`: at the [tramming_corners]
    #[serde(default)]
    pub at: Option<Vec<[f64; 2]>>,
}

impl Default for BedScrews {
    fn default() -> Self {
        Self { pitch: 0.5, clockwise_raises: true, at: None }
    }
}

impl BedScrews {
    /// Where the screws are: the ones given, else the [tramming_corners]
    pub fn positions(&self, layout: &GeometryLayout) -> Vec<[f64; 2]> {
        self.at.clone().filter(|a| !a.is_empty()).unwrap_or_else(|| tramming_corners(layout, TRAMMING_INSET).to_vec())
    }

    /// The turns of a knob (above zero clockwise, seen from above) that move the bed `mm` up there
    pub fn turns(&self, mm: f64) -> f64 {
        let turns = mm / self.pitch;
        if self.clockwise_raises { turns } else { -turns }
    }
}

/// What to do with a leveling screw
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ScrewTurn {
    /// Where the screw is (X, Y)
    pub at: [f64; 2],
    /// The height of the bed there above the bed plane of the homing (mm), from the probed points
    pub height: f64,
    /// How much the bed must go up there (mm, below zero: down) to be as high as at the reference
    pub change: f64,
    /// The turns of its knob for it: above zero clockwise, seen from above
    pub turns: f64,
}

impl ScrewTurn {
    /// Within [TRAMMING_TOLERANCE]: nothing to turn
    pub fn level(&self) -> bool {
        self.change.abs() <= TRAMMING_TOLERANCE
    }
}

/// How to tram the bed by its screws, from the bed measured by the probe
#[derive(Clone, Debug, PartialEq)]
pub struct TrammingPlan {
    /// The screw left as it is: the one that makes the largest change of the others the smallest
    pub reference: usize,
    /// Every screw, in the order given
    pub screws: Vec<ScrewTurn>,
    /// With four screws, how far the fourth is from the plane of the other three (mm): the bed or
    /// the frame twisted that much. The knobs take it out only by bending the bed; the mesh
    /// corrects what is left
    pub twist: f64,
}

impl TrammingPlan {
    /// Every screw within [TRAMMING_TOLERANCE] of the reference
    pub fn level(&self) -> bool {
        self.screws.iter().all(ScrewTurn::level)
    }
}

/// Solves `a x = b` (Gaussian elimination, partial pivoting); `None` when singular
fn solve<const N: usize>(mut a: [[f64; N]; N], mut b: [f64; N]) -> Option<[f64; N]> {
    for col in 0..N {
        let pivot = (col..N).max_by(|i, j| a[*i][col].abs().total_cmp(&a[*j][col].abs()))?;
        if a[pivot][col].abs() < 1e-9 {
            return None;
        }
        a.swap(col, pivot);
        b.swap(col, pivot);
        for row in col + 1..N {
            let f = a[row][col] / a[col][col];
            for k in col..N {
                a[row][k] -= f * a[col][k];
            }
            b[row] -= f * b[col];
        }
    }
    let mut x = [0.0; N];
    for row in (0..N).rev() {
        let s: f64 = (row + 1..N).map(|k| a[row][k] * x[k]).sum();
        x[row] = (b[row] - s) / a[row][row];
    }
    Some(x)
}

/// The heights of the bed at `points` from the probed `readings` (at their X, Y): the surface
/// `a + b x + c y + d x y` through four of them (bilinear, as the mesh: exact at the probed
/// points), the plane that fits them best otherwise (three, or four that the bilinear surface can
/// not pass through). `None` with fewer than three, or all on a line
pub fn bed_heights(readings: &[CornerReading], points: &[[f64; 2]]) -> Option<Vec<f64>> {
    let n = readings.len() as f64;
    if readings.len() < 3 {
        return None;
    }
    // Around the middle of the probed points: better conditioned
    let mid = [0, 1].map(|k| readings.iter().map(|r| r.at[k]).sum::<f64>() / n);
    let local = |p: [f64; 2]| [p[0] - mid[0], p[1] - mid[1]];
    if readings.len() == 4 {
        let rows = std::array::from_fn(|i| {
            let [x, y] = local(readings[i].at);
            [1.0, x, y, x * y]
        });
        if let Some(c) = solve(rows, std::array::from_fn(|i| readings[i].bed)) {
            return Some(points.iter().map(|p| {
                let [x, y] = local(*p);
                c[0] + c[1] * x + c[2] * y + c[3] * x * y
            }).collect());
        }
    }
    // The least squares plane (normal equations)
    let mut a = [[0.0; 3]; 3];
    let mut b = [0.0; 3];
    for r in readings {
        let [x, y] = local(r.at);
        let row = [1.0, x, y];
        for i in 0..3 {
            for j in 0..3 {
                a[i][j] += row[i] * row[j];
            }
            b[i] += row[i] * r.bed;
        }
    }
    let c = solve(a, b)?;
    Some(points.iter().map(|p| {
        let [x, y] = local(*p);
        c[0] + c[1] * x + c[2] * y
    }).collect())
}

/// How to tram the bed by its `screws` from the bed probed near them (`readings`, [probe_points]):
/// the height of the bed at each screw ([bed_heights]), the screw left as it is (the reference) and
/// the turns of the others to bring the bed there as high as at the reference. `None` without a
/// screw, three probed points or a pitch
pub fn tramming_plan(readings: &[CornerReading], screws: &BedScrews, at: &[[f64; 2]]) -> Option<TrammingPlan> {
    if at.is_empty() || screws.pitch <= 0.0 {
        return None;
    }
    let heights = bed_heights(readings, at)?;
    // The largest change of the others with each one as the reference: the smallest wins. Two
    // alike (the middle two of a flat bed always are): the one nearer the bed plane of the homing,
    // the Z0 of the probe point moves less
    let worst = |i: usize| heights.iter().fold(0.0f64, |m, h| m.max((heights[i] - h).abs()));
    let best = (0..heights.len()).map(worst).fold(f64::INFINITY, f64::min);
    let alike: Vec<usize> = (0..heights.len()).filter(|i| worst(*i) <= best + 0.005).collect();
    let nearest = alike.iter().map(|i| heights[*i].abs()).fold(f64::INFINITY, f64::min);
    // The first of those as near (the rounding of the probe and of the fit does not choose)
    let reference = alike.into_iter().find(|i| heights[*i].abs() <= nearest + 0.005)?;
    let list = at
        .iter()
        .zip(&heights)
        .map(|(p, h)| {
            let change = heights[reference] - h;
            ScrewTurn { at: *p, height: *h, change, turns: screws.turns(change) }
        })
        .collect();
    let twist = match (at.len(), heights.as_slice()) {
        (4, [h0, h1, h2, h3]) => {
            // The plane through the first three, at the fourth
            let rows = [0, 1, 2].map(|i| [1.0, at[i][0], at[i][1]]);
            solve(rows, [*h0, *h1, *h2]).map_or(0.0, |c| (h3 - (c[0] + c[1] * at[3][0] + c[2] * at[3][1])).abs())
        }
        _ => 0.0,
    };
    Some(TrammingPlan { reference, screws: list, twist })
}

/// Whether the knobs moved the bed the other way than asked: the change at each screw since
/// `before` (the plan followed), against its reference, by the change asked for. `Some(true)`: the
/// other way (the knobs turn opposite to [BedScrews::clockwise_raises]), `Some(false)`: the way
/// asked, `None`: not turned enough to tell
pub fn turned_the_other_way(before: &TrammingPlan, now: &TrammingPlan) -> Option<bool> {
    if before.screws.len() != now.screws.len() {
        return None;
    }
    let r = before.reference;
    let (mut along, mut turned) = (0.0, 0);
    for (j, (b, n)) in before.screws.iter().zip(&now.screws).enumerate() {
        if j == r || b.change.abs() <= 2.0 * TRAMMING_TOLERANCE {
            continue;
        }
        // How much the bed went up there against the reference
        let moved = (n.height - now.screws[r].height) - (b.height - before.screws[r].height);
        if moved.abs() > TRAMMING_TOLERANCE {
            along += moved * b.change.signum();
            turned += 1;
        }
    }
    (turned > 0).then_some(along < 0.0)
}

/// What the paper finds at the tramming corners with the bed mesh applied: the Z where it drags
/// at each one (the paper test set it to drag at Z0 over the probe point)
#[derive(Clone, Debug, PartialEq)]
pub enum MeshCheck {
    /// Every corner within [TRAMMING_TOLERANCE] of Z0: the mesh matches the bed
    Matches,
    /// Every corner off alike (mm, the mean): the Z offset, not the mesh
    ZOffset(f64),
    /// The corners where the mesh leaves more than [TRAMMING_TOLERANCE] (indices)
    Corners(Vec<usize>),
}

/// The verdict of the paper at the tramming corners with the mesh applied (`z`: the Z where it
/// drags at each one). `None` without a corner
pub fn mesh_check(z: &[f64]) -> Option<MeshCheck> {
    if z.is_empty() {
        return None;
    }
    if z.iter().all(|v| v.abs() <= TRAMMING_TOLERANCE) {
        return Some(MeshCheck::Matches);
    }
    if z.len() > 1 && spread(z).is_some_and(|s| s <= TRAMMING_TOLERANCE) {
        return Some(MeshCheck::ZOffset(z.iter().sum::<f64>() / z.len() as f64));
    }
    Some(MeshCheck::Corners((0..z.len()).filter(|i| z[*i].abs() > TRAMMING_TOLERANCE).collect()))
}

/// The spread of repeated probe measurements at one point (mm) up to which the probe is good
pub const PROBE_REPEATABILITY: f64 = 0.02;

/// The spread (max - min) of repeated probe measurements: within [PROBE_REPEATABILITY] a good
/// probe
pub fn spread(values: &[f64]) -> Option<f64> {
    let max = values.iter().cloned().fold(None, |m: Option<f64>, v| Some(m.map_or(v, |m| m.max(v))))?;
    let min = values.iter().cloned().fold(f64::INFINITY, f64::min);
    Some(max - min)
}

/// The Z a `G30` reports (`Bed X: 110.00 Y: 110.00 Z: 0.12`)
pub fn parse_probe_z<S: AsRef<str>>(lines: &[S]) -> Option<f64> {
    lines.iter().rev().find_map(|l| {
        let line = l.as_ref();
        let i = line.find("Z:")?;
        line[i + 2..].split_whitespace().next()?.parse::<f64>().ok()
    })
}

/// The bed mesh a board reports (`M420 V`, the end of `G29`)
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MeshReport {
    /// Applied (`echo:Bed Leveling ON`)
    pub enabled: bool,
    /// The fade height (mm, 0: no fade)
    pub fade: Option<f64>,
    /// The probed area: [[x min, x max], [y min, y max]]
    pub area: Option<[[f64; 2]; 2]>,
    /// The X of the columns of the grid and the Y of its rows (`echo:Mesh columns X:`, `echo:Mesh
    /// rows Y:`): evenly spaced over the area but next to the probe point, which is one of them.
    /// Empty: a firmware that does not report them (an evenly spaced grid over the area)
    pub lines: [Vec<f64>; 2],
    /// The probe point (`echo:Mesh probe point X: Y:`): where the probe homed Z, the correction zero
    pub probe_point: Option<[f64; 2]>,
    /// The corrections (mm, the heights relative to the probe point), the rows from the front, the
    /// points from the left. Empty: no mesh
    pub grid: Vec<Vec<f64>>,
}

impl MeshReport {
    /// The lowest and the highest point
    pub fn range(&self) -> Option<(f64, f64)> {
        let mut all = self.grid.iter().flatten().copied();
        let first = all.next()?;
        Some(all.fold((first, first), |(lo, hi), h| (lo.min(h), hi.max(h))))
    }

    /// The correction of the mesh at `x`, `y`, as printhor applies it: bilinear between the four
    /// points around it, extrapolated outside the probed area (the cell at the edge goes on as it
    /// is, linear along X and along Y). `None` without a grid (two points at least each way) or its
    /// area
    pub fn height(&self, x: f64, y: f64) -> Option<f64> {
        let [[x0, x1], [y0, y1]] = self.area?;
        let (rows, columns) = (self.grid.len(), self.grid.first()?.len());
        if rows < 2 || columns < 2 || self.grid.iter().any(|r| r.len() != columns) {
            return None;
        }
        // The cell of a coordinate and where in it (0..1; below 0 or above 1 beyond the edges:
        // the cell at the edge, extrapolated)
        let cell = |v: f64, lo: f64, hi: f64, n: usize| {
            let last = (n - 1) as f64;
            let u = if hi > lo { (v - lo) / (hi - lo) * last } else { 0.0 };
            let i = (u.floor().max(0.0) as usize).min(n - 2);
            (i, u - i as f64)
        };
        // The cell between the reported lines, when they match the grid
        let in_lines = |v: f64, lines: &[f64]| -> Option<(usize, f64)> {
            let n = lines.len();
            let i = lines.iter().skip(1).take(n.checked_sub(2)?).take_while(|l| **l <= v).count();
            let (a, b) = (lines[i], lines[i + 1]);
            Some((i, if b > a { (v - a) / (b - a) } else { 0.0 }))
        };
        let along = |v: f64, lo: f64, hi: f64, k: usize, n: usize| match self.lines[k].len() == n {
            true => in_lines(v, &self.lines[k]),
            false => Some(cell(v, lo, hi, n)),
        };
        let ((i, tx), (j, ty)) = (along(x, x0, x1, 0, columns)?, along(y, y0, y1, 1, rows)?);
        let g = &self.grid;
        let front = g[j][i] + (g[j][i + 1] - g[j][i]) * tx;
        let back = g[j + 1][i] + (g[j + 1][i + 1] - g[j + 1][i]) * tx;
        Some(front + (back - front) * ty)
    }

    /// Whether `x`, `y` is within the probed area (outside it the mesh is extrapolated), up to the
    /// rounding of the report
    pub fn covers(&self, x: f64, y: f64) -> bool {
        self.area.is_some_and(|[[x0, x1], [y0, y1]]| (x0 - 0.01..=x1 + 0.01).contains(&x) && (y0 - 0.01..=y1 + 0.01).contains(&y))
    }
}

/// What a line of the board says about the bed leveling: every `M420` and `G29` report it
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LevelingLine {
    /// `echo:Bed Leveling ON` (`true`) or `OFF`
    Applied(bool),
    /// `echo:Fade Height 10.00` (mm; 0: it never fades)
    Fade(f64),
}

/// The bed leveling state a line of the board reports, if it reports one (see [LevelingLine])
pub fn leveling_line(line: &str) -> Option<LevelingLine> {
    let line = line.trim();
    let text = line.strip_prefix("echo:").unwrap_or(line).trim();
    match text {
        "Bed Leveling ON" => Some(LevelingLine::Applied(true)),
        "Bed Leveling OFF" => Some(LevelingLine::Applied(false)),
        _ => text.strip_prefix("Fade Height").and_then(|v| v.trim().parse().ok()).map(LevelingLine::Fade),
    }
}

/// The homing when the position is not known only (Marlin's `G28 O`): nothing moves when the
/// board is homed already, which then says so ([HOMED_ALREADY])
pub const HOME_IF_NEEDED: &str = "G28 O";

/// What printhor answers to `G28 O` when homed already
pub const HOMED_ALREADY: &str = "Homed already (G28 O)";

/// What printhor says when the position is lost (`echo: <why>. Homing (G28) is required`): a
/// probing aborted, the resume after a halt (M999), a stepper driver reset
pub const HOMING_REQUIRED: &str = "Homing (G28) is required";

/// The position and then the axes homed (printhor: `echo:Homed axes: X Y Z`, or `none`). A plain
/// `M114` has no homed line: hosts and displays poll it, and show the `echo:` lines they do not
/// know (a BTT TFT pops each one up)
pub const HOMED_REPORT: &str = "M114 H";

/// Whether a line of the board says it is halted (alarm mode: after `M112`, a failed probing or
/// homing, a heater fault): only [RESUME] (`M999`) leaves it. printhor says so when it halts
/// (`Error:Printer halted. kill() called!`, as Marlin), to every command it refuses meanwhile and
/// to `M114 H` (`echo: Printer halted. Send M999 to resume`)
pub fn halted_line(line: &str) -> bool {
    let line = line.to_ascii_lowercase();
    line.contains("printer halted") || line.contains("send m999")
}

/// The Z jog of the head bar (the Verify and Tests pages): `mm` up (or down, negative) at
/// [JOG_Z_FEED], relative (`G91`, then `G90` back). Without the homing the position may not be
/// known (printhor moves nothing then): `set_z`, the Z to take as the current one (`G92`, what
/// `M114` reports: the same when it was set). Then it waits for the move (`M400`)
pub fn z_jog(mm: f64, set_z: Option<f64>) -> Vec<String> {
    let mut out: Vec<String> = set_z.map(|z| format!("G92 Z{}", crate::settings::gcode_number(z))).into_iter().collect();
    out.extend(["G91".to_string(), format!("G1 Z{} F{JOG_Z_FEED}", crate::settings::gcode_number(mm)), "G90".to_string(), "M400".to_string()]);
    out
}

/// The feed rate of the Z jog and of the raise of the park (mm/min)
pub const JOG_Z_FEED: u32 = 300;

/// The feed rate of the X, Y travel of the park (mm/min)
pub const PARK_XY_FEED: u32 = 3000;

/// How far the park raises Z first (mm; the soft end-stops stop it at the top)
pub const PARK_LIFT: f64 = 10.0;

/// The park of the head bar: Z up [PARK_LIFT], then X, Y to `at` (the start of the travel, where
/// `G28` parks), and it waits for the moves (`M400`). The position must be known (homed)
pub fn park(at: [f64; 2]) -> Vec<String> {
    let n = crate::settings::gcode_number;
    vec![
        "G91".to_string(),
        format!("G1 Z{} F{JOG_Z_FEED}", n(PARK_LIFT)),
        "G90".to_string(),
        format!("G1 X{} Y{} F{PARK_XY_FEED}", n(at[0]), n(at[1])),
        "M400".to_string(),
    ]
}

/// Whether the board homed for a `G28 O` (its reply): not when homed already. A firmware without
/// `O` homes always
pub fn homed_now<S: AsRef<str>>(reply: &[S]) -> bool {
    !reply.iter().any(|l| l.as_ref().contains(HOMED_ALREADY))
}

/// Whether the board is homed (X, Y and Z), if the line says it: the report of `M114 H`
/// ([HOMED_REPORT]: `echo:Homed axes: X Y Z`, or `none`; printhor), the reply of `G28 O` when
/// homed already, and the lines of a position lost ([HOMING_REQUIRED]: a probing aborted, the
/// resume after a halt, a driver reset)
pub fn homed_line(line: &str) -> Option<bool> {
    let line = line.trim();
    let text = line.strip_prefix("echo:").unwrap_or(line).trim();
    if text == HOMED_ALREADY {
        return Some(true);
    }
    if text.contains(HOMING_REQUIRED) {
        return Some(false);
    }
    let axes = text.strip_prefix("Homed axes:")?;
    let axes: Vec<&str> = axes.split_whitespace().collect();
    Some(["X", "Y", "Z"].iter().all(|a| axes.contains(a)))
}

/// Whether a command homes every axis once it is answered: `G28`, `G28 O` (not `G28 X`, which
/// homes only the axes it names). The board reports it homed only when asked (`M114 H`)
pub fn homes_every_axis(command: &str) -> bool {
    let code = command.split(';').next().unwrap_or_default();
    let mut words = code.split_whitespace();
    words.next().is_some_and(|w| w.eq_ignore_ascii_case("G28")) && words.all(|w| w.eq_ignore_ascii_case("O"))
}

/// Parses the bed mesh of a report (`M420 V`): the state, the fade, the area and the grid
pub fn parse_mesh<S: AsRef<str>>(lines: &[S]) -> MeshReport {
    let mut out = MeshReport::default();
    let mut in_grid = false;
    for line in lines.iter().map(|l| l.as_ref().trim()) {
        let text = line.strip_prefix("echo:").unwrap_or(line).trim();
        if text == "Bed Leveling ON" {
            out.enabled = true;
        } else if text == "Bed Leveling OFF" {
            out.enabled = false;
        } else if let Some(v) = text.strip_prefix("Fade Height") {
            out.fade = v.trim().parse().ok();
        } else if let Some(rest) = text.strip_prefix("Mesh X:") {
            let range = |r: &str| -> Option<[f64; 2]> {
                let (a, b) = r.trim().split_once("..")?;
                Some([a.trim().parse().ok()?, b.trim().parse().ok()?])
            };
            out.area = rest.split_once(" Y:").and_then(|(x, y)| Some([range(x)?, range(y)?]));
        } else if let Some(rest) = text.strip_prefix("Mesh columns X:") {
            out.lines[0] = rest.split_whitespace().filter_map(|v| v.parse().ok()).collect();
        } else if let Some(rest) = text.strip_prefix("Mesh rows Y:") {
            out.lines[1] = rest.split_whitespace().filter_map(|v| v.parse().ok()).collect();
        } else if let Some(rest) = text.strip_prefix("Mesh probe point") {
            let word = |key: &str| rest.split_whitespace().find_map(|w| w.strip_prefix(key)).and_then(|v| v.parse::<f64>().ok());
            out.probe_point = word("X:").zip(word("Y:")).map(|(x, y)| [x, y]);
        } else if text.starts_with("Bilinear Leveling Grid") {
            in_grid = true;
            out.grid.clear();
        } else if in_grid {
            let mut words = text.split_whitespace();
            // The header (the indices of the points), then a row per line: its index, its heights
            if words.next().and_then(|w| w.parse::<u32>().ok()).is_none() {
                in_grid = false;
                continue;
            }
            let heights: Vec<&str> = words.collect();
            if heights.is_empty() || !heights.iter().all(|w| w.starts_with('+') || w.starts_with('-')) {
                continue;
            }
            match heights.iter().map(|w| w.parse::<f64>()).collect::<Result<Vec<_>, _>>() {
                Ok(row) => out.grid.push(row),
                Err(_) => in_grid = false,
            }
        }
    }
    out
}

// The sequences of the Verify page: built here so that their G-code is tested

/// Waits for the moves queued to end
pub const WAIT: &str = "M400";

/// The soft end-stops back on (the paper test turns them off: `M211 S0`)
pub const SOFT_ENDSTOPS_ON: &str = "M211 S1";

/// The part cooling fan at half speed (the fan check)
pub const FAN_HALF: &str = "M106 S128";

/// The part cooling fan off
pub const FAN_OFF: &str = "M107";

/// The part cooling fan at `percent` of its power (0 to 100, `M106 S<0-255>`): [FAN_OFF] at 0
pub fn fan_at(percent: f64) -> String {
    let pwm = (percent.clamp(0.0, 100.0) * 255.0 / 100.0).round() as u32;
    match pwm {
        0 => FAN_OFF.to_string(),
        pwm => format!("M106 S{pwm}"),
    }
}

/// The bed mesh stored on the board, reported (`M420 V`)
pub const MESH_REPORT: &str = "M420 V";

/// The motors released (the axes move by hand)
pub const MOTORS_OFF: &str = "M84";

/// The motion metrics of the MCU bench reset
pub const METRICS_RESET: &str = "M800 S0";

/// The nozzle (tool 0) selected, waiting for the change
pub fn nozzle_selected() -> Vec<String> {
    vec!["T0".into(), WAIT.into()]
}

/// A test move ([jog]) that waits for its end (`M400`)
pub fn jog_wait(axis: char, mm: f64, feed: f64) -> Vec<String> {
    let mut out = jog(axis, mm, feed);
    out.push(WAIT.into());
    out
}

/// `G92` with the head at `at` on the axes of the machine (`axes`: X, Y, Z): the middle of the
/// travel the user placed it at by hand ([middle_of_travel])
pub fn set_position(at: [f64; 3], axes: [bool; 3]) -> String {
    let words: Vec<String> =
        (0..3).filter(|i| axes[*i]).map(|i| format!("{}{}", crate::geometry::XYZ_LETTERS[i], crate::settings::gcode_number(at[i]))).collect();
    format!("G92 {}", words.join(" "))
}

/// The target of the hot-end selected (`M104`, °C)
pub fn hot_end_target(celsius: f64) -> String {
    format!("M104 S{}", crate::settings::gcode_number(celsius))
}

/// The firmware retraction (`M207`: length and speed) and its recover (`M208`: speed); speeds in
/// mm/s
pub fn firmware_retraction(length: f64, speed: f64, recover_speed: f64) -> Vec<String> {
    let n = crate::settings::gcode_number;
    vec![format!("M207 S{} F{}", n(length), n(speed * 60.0)), format!("M208 F{}", n(recover_speed * 60.0))]
}

/// The E steps per mm measured, applied and saved (`M92 E`, `M500`)
pub fn e_steps_saved(steps: f64) -> Vec<String> {
    vec![format!("M92 E{}", crate::settings::gcode_number(steps)), "M500".into()]
}

/// A probing at a point of the bed (`G30`)
pub fn probe_at(at: [f64; 2]) -> String {
    let n = crate::settings::gcode_number;
    format!("G30 X{} Y{}", n(at[0]), n(at[1]))
}

/// The nozzle over a point of the bed at `z`: 5 mm up first, then over it, then down, and below Z0
/// allowed for the paper (`M211 S0`: the soft end-stops back on when the paper drags)
pub fn over_point(at: [f64; 2], z: f64) -> Vec<String> {
    let n = crate::settings::gcode_number;
    vec![
        "G90".into(),
        "G1 Z5 F300".into(),
        format!("G1 X{} Y{} F3000", n(at[0]), n(at[1])),
        format!("G1 Z{} F300", n(z)),
        WAIT.into(),
        "M211 S0".into(),
    ]
}

/// The nozzle over a corner of the tramming at `z` ([over_point]: the Z where the paper dragged in
/// the paper test, Z0 once the board homes with it), the soft end-stops on first (the paper test
/// turns them off) and the bed mesh applied or not (`mesh`: when the build has one)
pub fn to_tramming_corner(at: [f64; 2], z: f64, mesh: Option<bool>) -> Vec<String> {
    let mut out = vec![SOFT_ENDSTOPS_ON.to_string()];
    out.extend(mesh.map(|on| if on { MESH_ON } else { MESH_OFF }.to_string()));
    out.extend(over_point(at, z));
    out
}

/// The nozzle 5 mm up, then over the G-code origin (X0 Y0)
pub fn to_origin() -> Vec<String> {
    vec!["G90".into(), "G1 Z5 F300".into(), "G1 X0 Y0 F3000".into(), WAIT.into()]
}

/// Off the paper of the paper test: 5 mm up, the soft end-stops back on
pub fn off_the_paper() -> Vec<String> {
    vec!["G1 Z5 F300".into(), WAIT.into(), SOFT_ENDSTOPS_ON.into()]
}

/// The Z offset of the probe set and saved (`M851 Z`, `M500`)
pub fn probe_offset_z_saved(z: f64) -> Vec<String> {
    vec![format!("M851 Z{}", crate::settings::gcode_number(z)), "M500".into()]
}

/// The fade height of the bed mesh (`M420 Z`, mm; not below 0)
pub fn fade_height(z: f64) -> String {
    format!("M420 Z{}", crate::settings::gcode_number(z.max(0.0)))
}

/// The offset of a tool (`M218`) from the nozzle (X, Y, Z)
pub fn tool_offset(tool: usize, offset: [f64; 3]) -> String {
    let n = crate::settings::gcode_number;
    format!("M218 T{tool} X{} Y{} Z{}", n(offset[0]), n(offset[1]), n(offset[2]))
}

/// The PID autotune of a heater (`M303`: `E-1` the bed, `E-2` the chamber), 8 cycles, the result
/// used (`U1`)
pub fn autotune(heater: i32, target: f64) -> String {
    format!("M303 E{heater} S{} C8 U1", crate::settings::gcode_number(target))
}

/// The start of a probing: the soft end-stops back on, absolute moves
pub fn probing_start() -> Vec<String> {
    vec![SOFT_ENDSTOPS_ON.into(), "G90".into()]
}

#[cfg(test)]
mod tests {
    #[test]
    fn the_laser_spindle_offset_from_the_mark() {
        // Over the mark, the tip reads X113 Y109 Z0.5 in its frame (the mark is X110 Y110 Z0): its
        // offset was 3 mm too large in X, 1 mm too small in Y, 0.5 mm too large in Z
        let current = [20.0, -10.0, -2.0];
        let reached = [113.0, 109.0, 0.5];
        let mark = [110.0, 110.0, 0.0];
        assert_eq!(laser_spindle_offset_from_mark(current, reached, mark, true), [17.0, -9.0, -2.5]);
        assert_eq!(laser_spindle_offset_from_mark(current, reached, mark, false), [17.0, -9.0, -2.0]);
        // Already right: unchanged
        assert_eq!(laser_spindle_offset_from_mark(current, [110.0, 110.0, 0.0], mark, true), current);
        assert_eq!(laser_spindle_tool(1), 1);
        let to = laser_spindle_to_mark(1, [110.0, 110.0]);
        assert_eq!(to[..4], ["G91".to_string(), "G1 Z5 F300".into(), "G90".into(), "T1".into()]);
        assert_eq!(nozzle_to_mark([110.0, 110.0])[0], "T0");
        // The test fire: on, then the tip up and back down to where it was (absolute)
        assert_eq!(laser_test_fire(2.5), ["G90", "M3 S3", "G1 Z7.5 F300", "G1 Z2.5 F300"]);
        assert_eq!(laser_test_fire(-1.14)[2..], ["G1 Z3.86 F300", "G1 Z-1.14 F300"]);
    }

    #[test]
    fn the_mesh_report_is_read() {
        let report = super::parse_mesh(&[
            "echo:Bed Leveling ON",
            "echo:Fade Height 10.00",
            "echo:Mesh X:10.00..210.00 Y:10.00..210.00",
            "echo:Mesh columns X:10.00 82.00 210.00",
            "echo:Mesh rows Y:10.00 110.00 210.00",
            "echo:Mesh probe point X:82.00 Y:110.00",
            "Bilinear Leveling Grid:",
            "        0      1      2",
            " 0 +0.000 +0.114 +0.227",
            " 1 +0.057 +0.000 -0.284",
            " 2 +0.114 +0.227 +0.341",
            "ok",
        ]);
        assert!(report.enabled);
        assert_eq!(report.fade, Some(10.0));
        assert_eq!(report.area, Some([[10.0, 210.0], [10.0, 210.0]]));
        assert_eq!(report.lines, [vec![10.0, 82.0, 210.0], vec![10.0, 110.0, 210.0]]);
        assert_eq!(report.probe_point, Some([82.0, 110.0]));
        // The probe point: no correction
        assert_eq!(report.height(82.0, 110.0), Some(0.0));
        assert_eq!(report.grid, vec![vec![0.0, 0.114, 0.227], vec![0.057, 0.0, -0.284], vec![0.114, 0.227, 0.341]]);
        assert_eq!(report.range(), Some((-0.284, 0.341)));
        let none = super::parse_mesh(&["echo:Bed Leveling OFF", "echo:Fade Height 0.00", "echo:No mesh: probe it (G29)", "ok"]);
        assert!(!none.enabled && none.grid.is_empty() && none.range().is_none());
    }

    #[test]
    fn the_leveling_state_is_read_from_any_line() {
        use super::{LevelingLine, leveling_line};
        assert_eq!(leveling_line("echo:Bed Leveling ON"), Some(LevelingLine::Applied(true)));
        assert_eq!(leveling_line("echo:Bed Leveling OFF\r"), Some(LevelingLine::Applied(false)));
        assert_eq!(leveling_line("echo:Fade Height 10.00"), Some(LevelingLine::Fade(10.0)));
        assert_eq!(leveling_line("Fade Height 0.00"), Some(LevelingLine::Fade(0.0)));
        // Other reports, and the mesh lines of the same report
        for line in ["ok", "echo:Mesh X:10.00..210.00 Y:10.00..210.00", "echo:MESH G30 X:32.0000", "echo:Bed Leveling", "X:0.00 Y:0.00 Z:0.00"] {
            assert_eq!(leveling_line(line), None, "{line}");
        }
    }

    #[test]
    fn the_homing_is_read_from_the_board() {
        use super::{homed_line, homed_now};
        assert_eq!(homed_line("echo:Homed axes: X Y Z"), Some(true));
        assert_eq!(homed_line("echo:Homed axes: X Y Z\r"), Some(true));
        assert_eq!(homed_line("echo:Homed axes: none"), Some(false));
        // Some axes only (`G28 X Y`): not homed
        assert_eq!(homed_line("echo:Homed axes: X Y"), Some(false));
        assert_eq!(homed_line("echo:Homed already (G28 O)"), Some(true));
        // The position lost
        for line in [
            "echo: TMC driver reset (Z). Homing (G28) is required",
            "echo: Resumed. Homing (G28) is required",
            "echo: G30: probing aborted. Homing (G28) is required\r",
        ] {
            assert_eq!(homed_line(line), Some(false), "{line}");
        }
        for line in ["ok", "X:0.00 Y:0.00 Z:0.00 E:0.00 Count X:0 Y:0 Z:0", "echo:Homed", "echo:Bed Leveling ON"] {
            assert_eq!(homed_line(line), None, "{line}");
        }
        assert!(!homed_now(&["echo:Homed already (G28 O)", "ok"]));
        assert!(homed_now(&["ok"]));
    }

    #[test]
    fn the_extruder_tests_feed_filament_lengths_whatever_the_extrusion_mode() {
        // printhor with with-volumetric-extrusion, enabled or not (as it boots by default)
        assert!(super::volumetric_enabled(&["echo:  M200 S1 D1.75 L0.00", "ok"]));
        assert!(!super::volumetric_enabled(&["echo:  M200 S0 D1.75 L0.00", "ok"]));
        // Without it (Marlin's NO_VOLUMETRICS): unknown, with marlin-compat or without
        assert!(!super::volumetric_enabled(&["echo:Unknown command: \"M200\"", "ok"]));
        assert!(!super::volumetric_enabled(&["error; M200 (NotImplemented)", "ok"]));
        let none = super::Retraction { length: 0.0, speed: 45.0, recover_speed: 25.0 };
        assert_eq!(super::extrude(100.0, 120.0, 0.0, &none, false), ["M83", "G1 E100 F120", "M400"]);
        // Enabled: off for the move (its E would be mm³), back on by the page after it
        assert_eq!(super::extrude(100.0, 120.0, 0.0, &none, true), ["M200 S0", "M83", "G1 E100 F120", "M400"]);
        assert_eq!(super::VOLUMETRIC_ON, "M200 S1");
    }

    /// Every extrusion of the tests ends with a retraction, as a print does (the nozzle stops
    /// oozing), and gives back the one before first: the filament gone in is what was extruded
    #[test]
    fn the_extruder_tests_retract_as_a_print() {
        let r = super::Retraction { length: 3.0, speed: 45.0, recover_speed: 25.0 };
        // The first one: nothing to give back
        assert_eq!(super::extrude(10.0, 120.0, 0.0, &r, false), ["M83", "G1 E10 F120", "G1 E-3 F2700", "M400"]);
        assert_eq!(r.fed(10.0, 0.0), 7.0);
        // The next ones: the 3 mm retracted given back first, 100 mm in net
        assert_eq!(super::extrude(100.0, 100.0, 3.0, &r, true), ["M200 S0", "M83", "G1 E3 F1500", "G1 E100 F100", "G1 E-3 F2700", "M400"]);
        assert_eq!(r.fed(100.0, 3.0), 100.0);
        // A longer retraction tried after a shorter one: the shorter one given back
        let longer = super::Retraction { length: 4.5, ..r };
        assert_eq!(longer.fed(5.0, 3.0), 3.5);
        // Out of range: clamped (a typo never pulls the filament out of the extruder)
        let wild = super::Retraction { length: 80.0, speed: 0.0, recover_speed: f64::NAN }.clamped();
        assert_eq!(wild, super::Retraction { length: super::MAX_RETRACT_LENGTH, speed: 1.0, recover_speed: 1.0 });
        assert_eq!(super::extrude(5.0, 120.0, 0.0, &super::Retraction { length: 80.0, ..r }, false)[2], "G1 E-20 F2700");
        // In strand out of a 0.4 mm nozzle (the volumetric extrusion on): 10 mm of strand are
        // 1.2566 mm³, 0.5224 mm of 1.75 mm filament; the 3 mm retraction and what it gives back,
        // 7.2158 mm³ of filament, the same filament as above; the speeds of the filament
        use super::ExtrudeUnits::{Filament, Nozzle};
        let nozzle = Nozzle(0.4);
        assert_eq!(super::extrude_in(nozzle, 10.0, 120.0, 3.0, &r, true, 1.75), ["M83", "G1 E7.2158 F1500", "G1 E1.2566 F120", "G1 E-7.2158 F2700", "M400"]);
        assert!((nozzle.filament_of(10.0, 1.75) - 0.5224).abs() < 1e-4);
        assert!((nozzle.volume_of(10.0, 1.75) - 1.2566).abs() < 1e-4);
        // The board with it off: on for the moves, off again after them
        let none = super::Retraction { length: 0.0, ..r };
        assert_eq!(super::extrude_in(nozzle, 10.0, 120.0, 0.0, &none, false, 1.75), ["M200 S1", "M83", "G1 E1.2566 F120", "M400"]);
        assert_eq!(super::extrude_restore(nozzle, false), Some("M200 S0"));
        assert_eq!(super::extrude_restore(nozzle, true), None);
        // In filament: as before, the volumetric extrusion off for the moves and back on after
        assert_eq!(super::extrude_in(Filament, 100.0, 100.0, 3.0, &r, true, 1.75), super::extrude(100.0, 100.0, 3.0, &r, true));
        assert_eq!(super::extrude_restore(Filament, true), Some("M200 S1"));
        assert_eq!(super::extrude_restore(Filament, false), None);
        assert_eq!(Filament.filament_of(10.0, 1.75), 10.0);
        // The board's mode and filament diameter (M200 without words)
        assert_eq!(super::board_volumetric(&["echo:  M200 S1 D1.75 L0.00", "ok"]), (true, Some(1.75)));
        assert_eq!(super::board_volumetric(&["echo:  M200 S0 D2.85 L0.00", "ok"]), (false, Some(2.85)));
        assert_eq!(super::board_volumetric(&["echo:Unknown command: \"M200\"", "ok"]), (false, None));
    }

    /// The pressure advance of the board (`M900` without words, or `M503`), and the extrusions of
    /// the extruder tests without it: K0 around their moves, the board's back after them
    #[test]
    fn extrusions_without_pressure_advance() {
        assert_eq!(super::board_pressure_advance(&["echo:Advance K=0.5", "ok"]), Some(0.5));
        assert_eq!(super::board_pressure_advance(&["echo:Advance K=0", "ok"]), Some(0.0));
        assert_eq!(super::board_pressure_advance(&["echo:; Linear Advance:", "echo:  M900 K0.04", "ok"]), Some(0.04));
        assert_eq!(super::board_pressure_advance(&["echo:Unknown command: \"M900\"", "ok"]), None);
        assert_eq!(super::board_pressure_advance(&["ok"]), None);
        assert_eq!(super::board_pressure_advance(&["echo:Advance K=-1", "ok"]), None);
        assert_eq!(super::without_pressure_advance(0.5), Some(["M900 K0".to_string(), "M900 K0.5".to_string()]));
        assert_eq!(super::without_pressure_advance(0.0), None);
    }

    /// The extrusion speed of the extruder tests: by default the flow any hot-end melts, within
    /// what they take and the top speed of E on the board
    #[test]
    fn the_extrusion_speed_and_its_flow() {
        // 1.75 mm filament: 2.405 mm³ per mm
        assert!((super::extrude_flow(2.0, 1.75) - 4.81).abs() < 0.01);
        assert_eq!(super::extrude_flow(2.0, 0.0), 0.0);
        // The default flow: 1.6 mm/s of 1.75 mm filament (about 100 mm a minute), 0.6 of 2.85 mm
        assert_eq!(super::speed_of_flow(super::EXTRUDE_FLOW, 1.75, super::MAX_EXTRUDE_SPEED), 1.6);
        assert_eq!(super::speed_of_flow(super::EXTRUDE_FLOW, 2.85, super::MAX_EXTRUDE_SPEED), 0.6);
        assert!(super::extrude_flow(1.6, 1.75) <= super::STEPS_TEST_MAX_FLOW);
        // No diameter: the slowest
        assert_eq!(super::speed_of_flow(super::EXTRUDE_FLOW, 0.0, super::MAX_EXTRUDE_SPEED), super::MIN_EXTRUDE_SPEED);
        // Typed: within the minimum and the top speed of the board (never above the tests' own)
        assert_eq!(super::extrude_speed(8.0, 5.0), 5.0);
        assert_eq!(super::extrude_speed(0.0, 5.0), super::MIN_EXTRUDE_SPEED);
        assert_eq!(super::extrude_speed(f64::NAN, 5.0), super::MIN_EXTRUDE_SPEED);
        assert_eq!(super::extrude_speed(80.0, 200.0), super::MAX_EXTRUDE_SPEED);
        assert_eq!(super::extrude_speed(3.0, f64::NAN), 3.0);
    }

    use super::*;

    #[test]
    fn reads_the_endstops() {
        let marlin = ["Reporting endstop status", "x_min: open", "y_min: TRIGGERED", "z_min: open"];
        assert_eq!(parse_m119(&marlin), Endstops { x: Some(false), y: Some(true), z: Some(false) });
        assert_eq!(parse_m119(&["M119 X 1 Y 0 Z 0"]), Endstops { x: Some(true), y: Some(false), z: Some(false) });
        assert_eq!(parse_m119(&["x_max: TRIGGERED"]).x, Some(true));
        assert_eq!(parse_m119::<&str>(&[]), Endstops::default());
    }

    #[test]
    fn reads_the_temperatures() {
        let t = parse_m105(&["ok T:25.10 /0.00 T@:0 B:24.80 /60.00 B@:127"]);
        assert_eq!(t.hot_end, Some(HeaterTemp { current: 25.1, target: 0.0 }));
        assert_eq!(t.bed, Some(HeaterTemp { current: 24.8, target: 60.0 }));
        assert!(t.any() && t.chamber.is_none() && t.hot_ends.is_empty());
        // Two extruders and the chamber (printhor, without marlin-compat: the thermistor
        // resistances too)
        let t = parse_m105(&["ok T:200.00 /200.00 T@:80.00 TZ:1000.00 B:60.00 /60.00 B@:40.00 BZ:2000.00 T0:24.00 /0.00 @0:0.00 T1:200.00 /200.00 @1:80.00 C:35.50 /40.00 C@:255.00 CZ:50000.00"]);
        assert_eq!(t.hot_end, Some(HeaterTemp { current: 200.0, target: 200.0 }));
        assert_eq!(t.hot_ends, vec![HeaterTemp { current: 24.0, target: 0.0 }, HeaterTemp { current: 200.0, target: 200.0 }]);
        assert_eq!(t.chamber, Some(HeaterTemp { current: 35.5, target: 40.0 }));
        // M802: not temperatures
        assert!(!parse_m105(&["echo:M802 C R:98765.43 C:24.90 R25:100000.00 beta:3950.00 pullup:4700.00"]).any());
        assert_eq!(heaters_off(true, 1, true, false), ["M104 S0", "M140 S0"]);
        assert_eq!(heaters_off(true, 2, false, true), ["M104 T0 S0", "M104 T1 S0", "M141 S0"]);
        assert_eq!([heater_off(0, 1), heater_off(1, 2), heater_off(-1, 2), heater_off(-2, 1)], ["M104 S0", "M104 T1 S0", "M140 S0", "M141 S0"]);
        assert!(plausible_room_temp(22.0) && !plausible_room_temp(-14.0) && !plausible_room_temp(310.0));
    }

    #[test]
    fn reads_the_thermistors() {
        let t = parse_m802(&["echo:M802 T R:98765.43 C:24.90 R25:100000.00 beta:3950.00 pullup:4700.00", "echo:M802 B R:nan C:nan R25:100000.00 beta:3950.00 pullup:4700.00", "ok"]);
        assert_eq!(t.len(), 2);
        assert_eq!((t[0].heater, t[0].resistance, t[0].r25), ('T', 98765.43, 100000.0));
        // A firmware before 0.1.0: no ADC part
        assert_eq!((t[0].sample, t[0].adc_mv, t[0].reference_mv, t[0].reference_measured), (None, None, None, false));
        // The ADC part: the reference measured (`vref`) or nominal (`vnom`)
        let adc = parse_m802(&[
            "echo:M802 T R:111945.00 C:22.48 R25:100000.00 beta:3950.00 pullup:4700.00 adc:3930 vadc:3141 vref:3273",
            "echo:M802 B R:111945.00 C:22.48 R25:100000.00 beta:3950.00 pullup:4700.00 adc:3930 vadc:3167 vnom:3300",
        ]);
        assert_eq!((adc[0].sample, adc[0].adc_mv, adc[0].reference_mv, adc[0].reference_measured), (Some(3930.0), Some(3141.0), Some(3273.0), true));
        assert_eq!((adc[1].adc_mv, adc[1].reference_mv, adc[1].reference_measured), (Some(3167.0), Some(3300.0), false));
        assert_eq!((adc[0].resistance, adc[0].pull_up), (111945.0, 4700.0));
        assert_eq!(t[0].state(), ThermistorState::RoomOk);
        assert_eq!(t[1].state(), ThermistorState::Open);
        assert_eq!(Thermistor { resistance: 3.0, ..t[0] }.state(), ThermistorState::Short);
        assert_eq!(Thermistor { resistance: 6_000_000.0, ..t[0] }.state(), ThermistorState::Open);
        // Warm (about 100 °C on a 100k NTC): plausible, not the room
        assert_eq!(Thermistor { resistance: 6_700.0, ..t[0] }.state(), ThermistorState::Other);
    }

    #[test]
    fn reads_the_position() {
        let p = parse_m114(&["X:10.00 Y:20.50 Z:5.00 E:0.00 Count X:800 Y:1640 Z:2000"]);
        assert_eq!(p, [Some(10.0), Some(20.5), Some(5.0), Some(0.0)]);
    }

    #[test]
    fn reads_the_motor_counts_of_old_and_new_firmwares_alike() {
        // printhor before 2026-12-19 (`Count:` and the logical position) and Marlin's
        for line in ["X:30.00 Y:30.00 Z:0.00 E:0.00 Count: X:2400 Y:2400 Z:0 E:0", "X:30.00 Y:30.00 Z:0.00 E:0.00 Count X:2400 Y:2400 Z:125"] {
            assert_eq!(parse_m114(&[line]), [Some(30.0), Some(30.0), Some(0.0), Some(0.0)], "{line}");
        }
    }

    #[test]
    fn a_homing_of_every_axis_is_told_by_its_command() {
        for c in ["G28", "G28 O", "g28 o", "G28 ; Homing first", "  G28  "] {
            assert!(homes_every_axis(c), "{c}");
        }
        for c in ["G28 X", "G28 Z O", "G29", "G280", "M114 H", "; G28", ""] {
            assert!(!homes_every_axis(c), "{c}");
        }
    }

    #[test]
    fn a_halted_board_is_told_by_its_lines() {
        for line in [
            "Error:Printer halted. kill() called!",
            "echo: Printer halted. Send M999 to resume",
            "echo: Printer halted: Thermal Runaway, system stopped! Heater_ID: 0. Send M999 to resume",
            "echo: Heater in fault state (1). Send M999 to clear",
        ] {
            assert!(halted_line(line), "{line}");
        }
        for line in ["ok", "echo: Resumed. Homing (G28) is required", "Error:Emergency stop (M112)", "X:0.00 Y:0.00 Z:0.00 E:0.00 Count X:0 Y:0 Z:0"] {
            assert!(!halted_line(line), "{line}");
        }
    }

    #[test]
    fn the_fan_at_a_percentage() {
        assert_eq!(fan_at(50.0), "M106 S128");
        assert_eq!(fan_at(100.0), "M106 S255");
        assert_eq!(fan_at(150.0), "M106 S255");
        assert_eq!(fan_at(0.0), FAN_OFF);
        assert_eq!(fan_at(-5.0), FAN_OFF);
        assert_eq!(fan_at(0.1), FAN_OFF);
        assert_eq!(fan_at(1.0), "M106 S3");
    }

    #[test]
    fn the_head_bar_jogs_z_and_parks() {
        // Homed: relative, and back to absolute
        assert_eq!(z_jog(10.0, None), ["G91", "G1 Z10 F300", "G90", "M400"]);
        // Not homed: the Z it reports taken as the current one first
        assert_eq!(z_jog(-10.0, Some(14.86)), ["G92 Z14.86", "G91", "G1 Z-10 F300", "G90", "M400"]);
        assert_eq!(park([-1.0, -18.0]), ["G91", "G1 Z10 F300", "G90", "G1 X-1 Y-18 F3000", "M400"]);
    }

    #[test]
    fn reads_the_autotune() {
        let lines = [
            "PID Autotune start",
            " bias: 92 d: 92 min: 196.2 max: 203.9 Ku: 30.6 Tu: 38.1",
            " Classic PID",
            " Kp: 18.36 Ki: 0.96 Kd: 87.45",
            "PID Autotune finished! Put the last Kp, Ki and Kd constants from below into Configuration.h",
            "#define DEFAULT_Kp 18.40",
            "#define DEFAULT_Ki 0.97",
            "#define DEFAULT_Kd 87.50",
        ];
        assert_eq!(parse_pid(&lines), Some([18.4, 0.97, 87.5]));
        assert_eq!(parse_pid(&lines[..4]), Some([18.36, 0.96, 87.45]));
        assert_eq!(parse_pid(&["PID Autotune failed! timeout"]), None);
        assert_eq!(parse_pid(&["#define DEFAULT_bedKp 50", "#define DEFAULT_bedKi 1", "#define DEFAULT_bedKd 600"]), Some([50.0, 1.0, 600.0]));
    }

    #[test]
    fn extruder_steps() {
        // 100 mm asked, 95 mm went in: 93 → 97.89 steps/mm
        let s = e_steps(93.0, 100.0, 95.0).unwrap();
        assert!((s - 97.894).abs() < 0.01);
        assert_eq!(e_steps(93.0, 100.0, 0.0), None);
        assert_eq!(e_steps(93.0, 100.0, 250.0), None, "a typo, not a measurement");
    }

    #[test]
    fn z_offset_from_the_paper() {
        // The nozzle touched the paper at Z 0.3 instead of 0: the probe is 0.3 mm less below it
        assert!((probe_z_after_paper(-1.5, 0.3) - -1.2).abs() < 1e-9);
        assert!((probe_z_after_paper(-1.5, -0.2) - -1.7).abs() < 1e-9);
    }

    #[test]
    fn reads_the_probe_offset_and_the_probings() {
        // The replies of printhor (native simulator): M851 without words, the M851 of M503, G30
        assert_eq!(parse_probe_offset(&["echo:Probe Offset X0.00 Y0.00 Z-1.50", "ok"]), Some([Some(0.0), Some(0.0), Some(-1.5)]));
        assert_eq!(parse_probe_offset(&["echo:; Z-Probe Offset (mm):", "echo:  M851 X33.0 Y-4.0 Z-4.8"]), Some([Some(33.0), Some(-4.0), Some(-4.8)]));
        // Marlin: a comment after the words; a Z only
        assert_eq!(parse_probe_offset(&["echo:  M851 X-30.00 Y-10.00 Z-1.86 ; (mm)"]), Some([Some(-30.0), Some(-10.0), Some(-1.86)]));
        assert_eq!(parse_probe_offset(&["M851 Z-2.1"]), Some([None, None, Some(-2.1)]));
        assert_eq!(parse_laser_spindle_offset(&["echo:M218 T1 X20.00 Y-10.00 Z-2.00", "ok"]), Some([Some(20.0), Some(-10.0), Some(-2.0)]));
        assert_eq!(parse_laser_spindle_offset(&["echo:; Laser/spindle tool offset (mm):", "echo:  M218 T1 X0 Y0 Z0"]), Some([Some(0.0), Some(0.0), Some(0.0)]));
        assert_eq!(parse_laser_spindle_offset(&["ok"]), None);
        assert_eq!(parse_probe_offset(&["error; M851 (NotImplemented)", "ok"]), None);
        assert_eq!(parse_probe(&["Bed X: 170.00 Y: 30.00 Z: -0.30", "ok"]), Some([170.0, 30.0, -0.3]));
        assert_eq!(parse_probe(&["echo: G30: probing aborted", "ok"]), None);
    }

    /// The X, Y, Z words of the last line with a prefix: `X:` too, the other words skipped
    #[test]
    fn reads_the_xyz_words_of_a_reply() {
        let lines = ["echo:M218 T1 X1 Z2", "M999", "echo:M218 T1 X:3.5 y4 E7 ; Z9", "ok"];
        assert_eq!(parse_xyz_words(&lines, &["M218"]), Some([Some(3.5), Some(4.0), None]));
        assert_eq!(parse_xyz_words(&lines, &["G92", "M218"]), Some([Some(3.5), Some(4.0), None]));
        assert_eq!(parse_xyz_words(&lines, &["M851"]), None);
        assert_eq!(parse_xyz_words(&["M218 T1"], &["M218"]), None);
    }

    #[test]
    fn the_probe_offset_of_the_board_against_the_configuration() {
        let config = [Some(33.0), Some(-4.0), Some(-4.8)];
        // The same, as the board reports it (two decimals, rounded)
        assert!(probe_offset_mismatch(&[Some(33.0), Some(-4.0), Some(-4.8)], &config).is_empty());
        assert!(probe_offset_mismatch(&[Some(33.0), Some(-4.0), Some(-4.81)], &[Some(33.0), Some(-4.0), Some(-4.805)]).is_empty());
        // An older Z kept in the EEPROM
        assert_eq!(
            probe_offset_mismatch(&[Some(33.0), Some(-4.0), Some(-24.56)], &config),
            vec![OffsetMismatch { axis: 'Z', board: -24.56, config: -4.8 }]
        );
        // An axis either one does not know is left out
        assert!(probe_offset_mismatch(&[None, Some(-4.0), Some(-4.8)], &[Some(20.0), Some(-4.0), None]).is_empty());
        assert_eq!(probe_offset_command(&config).as_deref(), Some("M851 X33 Y-4 Z-4.8"));
        assert_eq!(probe_offset_command(&[None, None, Some(-1.25)]).as_deref(), Some("M851 Z-1.25"));
        assert_eq!(probe_offset_command(&[None; 3]), None);
    }

    #[test]
    fn where_the_homing_leaves_z() {
        // The probe 4.8 mm below the nozzle: it triggers with the nozzle 4.8 above the bed, then 10 up
        assert!((homing_z(0.0, 0.0, Some(-4.8), 10.0) - 14.8).abs() < 1e-9);
        // An older probe offset in the EEPROM leaves it far higher than the configuration says
        assert!((homing_z(0.0, 0.0, Some(-24.56), 10.0) - 34.56).abs() < 1e-9);
        // The Z end-stop: the bed plane, shifted by the homing point and the home offset (M206)
        assert!((homing_z(-0.5, 2.0, None, 10.0) - 11.5).abs() < 1e-9);
    }

    #[test]
    fn the_mesh_is_interpolated_as_printhor_applies_it() {
        // A plane rising 0.1 mm per 100 mm along X and 0.2 along Y, probed on 3×3 points
        let plane = |x: f64, y: f64| 0.001 * (x - 10.0) + 0.002 * (y - 20.0);
        let (xs, ys) = ([10.0, 110.0, 210.0], [20.0, 110.0, 200.0]);
        let mesh = MeshReport {
            enabled: true,
            fade: Some(10.0),
            area: Some([[10.0, 210.0], [20.0, 200.0]]),
            grid: ys.iter().map(|y| xs.iter().map(|x| plane(*x, *y)).collect()).collect(),
            ..Default::default()
        };
        for (x, y) in [(10.0, 20.0), (210.0, 200.0), (60.0, 155.0), (171.8, 30.0)] {
            assert!((mesh.height(x, y).unwrap() - plane(x, y)).abs() < 1e-9, "{x} {y}");
            assert!(mesh.covers(x, y));
        }
        // Outside the probed area: extrapolated (a plane goes on as it is)
        for (x, y) in [(0.0, 210.0), (220.0, 5.0), (100.0, 215.0), (-5.0, 100.0)] {
            assert!((mesh.height(x, y).unwrap() - plane(x, y)).abs() < 1e-9, "{x} {y}");
        }
        assert!(!mesh.covers(0.0, 100.0) && !mesh.covers(100.0, 205.0));
        // A warp: bilinear within each cell
        let bowl = MeshReport { grid: vec![vec![0.2, 0.0, 0.2], vec![0.0, -0.1, 0.0], vec![0.2, 0.0, 0.2]], ..mesh.clone() };
        assert!((bowl.height(60.0, 20.0).unwrap() - 0.1).abs() < 1e-9);
        assert!((bowl.height(110.0, 110.0).unwrap() - -0.1).abs() < 1e-9);
        assert_eq!(MeshReport::default().height(0.0, 0.0), None);
        assert_eq!(MeshReport { area: None, ..mesh.clone() }.height(0.0, 0.0), None);
        // A grid not evenly spaced (its middle lines on the probe point, 82, 112): between its lines
        let (xs, ys) = ([10.0, 82.0, 210.0], [20.0, 112.0, 200.0]);
        let uneven = MeshReport {
            lines: [xs.to_vec(), ys.to_vec()],
            grid: ys.iter().map(|y| xs.iter().map(|x| plane(*x, *y)).collect()).collect(),
            ..mesh
        };
        for (x, y) in [(10.0, 20.0), (82.0, 112.0), (60.0, 155.0), (171.8, 30.0), (209.0, 199.0)] {
            assert!((uneven.height(x, y).unwrap() - plane(x, y)).abs() < 1e-9, "{x} {y}");
        }
        assert!((uneven.height(250.0, 0.0).unwrap() - plane(250.0, 0.0)).abs() < 1e-9);
    }

    #[test]
    fn the_tramming_corners_are_probed_where_the_probe_reaches() {
        // P3Steel: a 220 mm bed, the end-stops at X -18.2 Y -21, the probe at X +33 Y -4: the probe
        // reaches every corner, measured where the nozzle trams
        let p3 = GeometryLayout { world_size: [220.0, 220.0, 220.0], homing_point: [-18.2, -21.0, 0.0], world_center: [110.0, 110.0, 110.0], ..Default::default() };
        assert_eq!(probe_corners(&p3, TRAMMING_INSET, [33.0, -4.0]), tramming_corners(&p3, TRAMMING_INSET));
        // A probe 40 mm left of the nozzle can not get to the right corners (the nozzle would pass
        // the end of the X travel, 235): 195 at most
        let sapphire = GeometryLayout { world_size: [235.0, 235.0, 235.0], world_center: [117.5, 117.5, 117.5], ..Default::default() };
        let corners = probe_corners(&sapphire, TRAMMING_INSET, [-40.0, -10.0]);
        assert_eq!(corners, [[30.0, 30.0], [195.0, 30.0], [195.0, 205.0], [30.0, 205.0]]);
        // What the nozzle finds at Z0: the bed, less the mesh with it applied
        let low = CornerReading { at: [171.8, 30.0], bed: -0.3, mesh: Some(-0.28) };
        assert_eq!(low.left(false), -0.3);
        assert!((low.left(true) - -0.02).abs() < 1e-9 && low.left(true).abs() <= TRAMMING_TOLERANCE);
        assert_eq!(CornerReading { mesh: None, ..low }.left(true), -0.3);
        // Screws off the reach of the probe (the corners of the bed): measured as near as it gets,
        // 10 mm inside the bed
        let screws = [[5.0, 5.0], [215.0, 5.0], [215.0, 215.0], [5.0, 215.0]];
        assert_eq!(probe_points(&p3, &screws, [33.0, -4.0]), [[14.8, 10.0], [210.0, 10.0], [210.0, 195.0], [14.8, 195.0]]);
    }

    fn readings(at: &[[f64; 2]], bed: impl Fn(f64, f64) -> f64) -> Vec<CornerReading> {
        at.iter().map(|p| CornerReading { at: *p, bed: bed(p[0], p[1]), mesh: None }).collect()
    }

    #[test]
    fn the_screws_say_which_way_and_how_much() {
        let square = [[0.0, 0.0], [100.0, 0.0], [100.0, 100.0], [0.0, 100.0]];
        // A flat tilted bed: 0.20 mm up along X, 0.12 mm down along Y from +0.12
        let flat = readings(&square, |x, y| 0.12 + 0.002 * x - 0.0012 * y);
        let m3 = BedScrews::default();
        let plan = tramming_plan(&flat, &m3, &square).unwrap();
        // The middle two (front left 0.12, back right 0.20) alike: the one nearer the homing plane
        assert_eq!(plan.reference, 0);
        let changes: Vec<f64> = plan.screws.iter().map(|s| s.change).collect();
        for (c, expected) in changes.iter().zip([0.0, -0.20, -0.08, 0.12]) {
            assert!((c - expected).abs() < 1e-9, "{changes:?}");
        }
        // M3, a turn clockwise raises 0.5 mm: the front right 0.4 turn counter-clockwise, the back
        // right 0.16, the back left 0.24 clockwise
        assert!((plan.screws[1].turns - -0.4).abs() < 1e-9 && (plan.screws[3].turns - 0.24).abs() < 1e-9);
        assert!(plan.screws[0].level() && !plan.screws[2].level() && !plan.level());
        assert!(plan.twist < 1e-9);
        // The knobs the other way, an M4
        let m4 = BedScrews { pitch: 0.7, clockwise_raises: false, at: None };
        assert!((tramming_plan(&flat, &m4, &square).unwrap().screws[3].turns - -0.12 / 0.7).abs() < 1e-9);
        // Screws farther out than the probed points: the bed there (the plane, the same surface)
        let corners = [[-10.0, -10.0], [110.0, -10.0], [110.0, 110.0], [-10.0, 110.0]];
        let out = tramming_plan(&flat, &m3, &corners).unwrap();
        for s in &out.screws {
            assert!((s.height - (0.12 + 0.002 * s.at[0] - 0.0012 * s.at[1])).abs() < 1e-9, "{s:?}");
        }
        // Twisted (the bed of a P3Steel, from its mesh): the fourth 0.225 mm off the plane of the
        // other three, exact at the probed points
        let p3 = [[30.0, 30.0], [171.8, 30.0], [171.8, 169.0], [30.0, 169.0]];
        let heights = [0.114, 0.279, 0.167, -0.223];
        let twisted: Vec<CornerReading> = p3.iter().zip(heights).map(|(p, h)| CornerReading { at: *p, bed: h, mesh: None }).collect();
        let plan = tramming_plan(&twisted, &m3, &p3).unwrap();
        assert!((plan.twist - 0.225).abs() < 1e-9, "{plan:?}");
        for (s, h) in plan.screws.iter().zip(heights) {
            assert!((s.height - h).abs() < 1e-9);
        }
        // The reference: the front left (0.114, the change of the others at most 0.337)
        assert_eq!(plan.reference, 0);
        assert!((plan.screws[3].change - 0.337).abs() < 1e-9 && (plan.screws[3].turns - 0.674).abs() < 1e-9);
        // Alike within the rounding: the first one is the reference
        let even = readings(&square, |x, _| if x > 50.0 { 1e-12 } else { 0.1 });
        assert_eq!(tramming_plan(&even, &m3, &square).unwrap().reference, 1);
        // Three points: the plane through them; fewer, nothing to tell
        let three = tramming_plan(&flat[..3], &m3, &square).unwrap();
        assert!((three.screws[3].height - flat[3].bed).abs() < 1e-9);
        assert_eq!(tramming_plan(&flat[..2], &m3, &square), None);
        assert_eq!(tramming_plan(&flat, &BedScrews { pitch: 0.0, ..m3.clone() }, &square), None);
        // Positions: the tramming corners unless given
        let layout = GeometryLayout { world_size: [220.0, 220.0, 220.0], ..Default::default() };
        assert_eq!(m3.positions(&layout), tramming_corners(&layout, TRAMMING_INSET).to_vec());
        let given = BedScrews { at: Some(corners.to_vec()), ..m3.clone() };
        assert_eq!(given.positions(&layout), corners.to_vec());
    }

    #[test]
    fn the_paper_checks_the_mesh_at_the_corners() {
        assert_eq!(mesh_check(&[]), None);
        assert_eq!(mesh_check(&[0.02, -0.03, 0.0, 0.05]), Some(MeshCheck::Matches));
        // Alike everywhere: the Z offset
        assert!(matches!(mesh_check(&[0.12, 0.10, 0.14, 0.11]), Some(MeshCheck::ZOffset(m)) if (m - 0.1175).abs() < 1e-9));
        // The right corners loose (a knob lowered there after G29, or the probe and the nozzle
        // disagree along X)
        assert_eq!(mesh_check(&[0.01, -0.28, -0.17, 0.02]), Some(MeshCheck::Corners(vec![1, 2])));
    }

    #[test]
    fn the_knobs_turned_the_other_way() {
        let square = [[0.0, 0.0], [100.0, 0.0], [100.0, 100.0], [0.0, 100.0]];
        let m3 = BedScrews::default();
        let plan = |h: [f64; 4]| {
            let r: Vec<CornerReading> = square.iter().zip(h).map(|(p, h)| CornerReading { at: *p, bed: h, mesh: None }).collect();
            tramming_plan(&r, &m3, &square).unwrap()
        };
        // Asked: the front right 0.20 down, the back left 0.12 up (the back right, 0.08, too
        // little to tell)
        let before = plan([0.12, 0.32, 0.20, 0.0]);
        assert_eq!(turned_the_other_way(&before, &plan([0.12, 0.12, 0.12, 0.12])), Some(false));
        assert_eq!(turned_the_other_way(&before, &plan([0.12, 0.52, 0.20, -0.12])), Some(true));
        // The whole bed lower (the reference too): only the differences count
        assert_eq!(turned_the_other_way(&before, &plan([0.02, 0.42, 0.10, -0.22])), Some(true));
        assert_eq!(turned_the_other_way(&before, &before), None);
    }

    #[test]
    fn the_origin_moves_with_the_measured_corner() {
        let layout = GeometryLayout { world_size: [237.3, 241.0, 220.0], homing_point: [-17.3, -21.0, 0.0], world_center: [101.35, 99.5, 110.0], ..Default::default() };
        // The true corner is at X 2.5: the end-stop is 2.5 mm farther
        let l = shift_origin(&layout, 0, 2.5);
        assert!((l.homing_point[0] - -19.8).abs() < 1e-9);
        assert_eq!((l.world_size, l.world_center), (layout.world_size, layout.world_center));
        // Z touches at -0.4: the travel minimum is 0.4 above Z0
        let l = shift_origin(&layout, 2, -0.4);
        assert!((l.homing_point[2] - 0.4).abs() < 1e-9);
    }

    #[test]
    fn moves_and_points() {
        assert_eq!(jog('X', 10.0, 600.0), ["G91", "G1 X10 F600", "G90"]);
        assert_eq!(jog('Z', -0.05, 300.0)[1], "G1 Z-0.05 F300");
        let layout = GeometryLayout { world_size: [220.0, 220.0, 250.0], ..Default::default() };
        let m = middle_of_travel(&layout);
        assert!((m[0] - 110.0).abs() < 1e-9 && (m[2] - 125.0).abs() < 1e-9);
        assert_eq!(speed_square(&layout, 50.0)[0], [60.0, 60.0]);
        assert_eq!(tramming_corners(&layout, 30.0)[2], [190.0, 190.0]);
        // The end-stops off the bed (left, front): the corners of the bed, within the travel
        let shifted = GeometryLayout { homing_point: [-17.3, -21.0, 0.0], ..layout };
        let corners = tramming_corners(&shifted, 30.0);
        assert_eq!(corners[0], [30.0, 30.0]);
        assert!((corners[2][0] - 172.7).abs() < 1e-9 && corners[2][1] == 169.0, "{corners:?}");
        assert!((spread(&[0.11, 0.12, 0.10]).unwrap() - 0.02).abs() < 1e-9);
        assert_eq!(parse_probe_z(&["Bed X: 110.00 Y: 110.00 Z: 0.12"]), Some(0.12));
    }

    /// A board flashed with older limits (or whose EEPROM keeps them) against the configuration:
    /// what differs, beyond the rounding of `M503`
    #[test]
    fn the_limits_of_the_board_against_the_configuration() {
        let board = [Some(Dynamics::new(500.0, 3000.0, 40_000.0)), Some(Dynamics::new(500.0, 3000.0, 40_000.0)), Some(Dynamics::new(100.0, 500.0, 20_000.0)), None];
        let config = [Some(Dynamics::new(350.0, 3000.0, 40_000.0)), Some(Dynamics::new(350.0, 3000.004, 40_000.0)), Some(Dynamics::new(100.0, 500.0, 20_000.0)), Some(Dynamics::new(150.0, 3000.0, 200_000.0))];
        let m = limits_mismatch(&['X', 'Y', 'Z', 'E'], &board, &config);
        assert_eq!(
            m,
            [LimitMismatch { axis: 'X', i: 0, board: 500.0, config: 350.0 }, LimitMismatch { axis: 'Y', i: 0, board: 500.0, config: 350.0 }],
            "the rounding of the report and the axes the board did not report are left out"
        );
        assert!(limits_mismatch(&['X', 'Y', 'Z', 'E'], &config, &config).is_empty());
    }

    #[test]
    fn speed_profiles() {
        assert!(SpeedProfile::ALL.iter().all(|p| SpeedProfile::from_id(p.id()) == Some(*p)));
        assert_eq!(SpeedProfile::from_id("fast"), None);
        // Faster profiles: more speed, acceleration and jerk, on every axis
        for axis in ['X', 'y', 'Z'] {
            let [low, medium, high] = [SpeedProfile::Low, SpeedProfile::Medium, SpeedProfile::High].map(|p| p.preset(axis).unwrap());
            for i in 0..3 {
                assert!(low.get(i) < medium.get(i) && medium.get(i) < high.get(i), "{axis} {i}");
            }
        }
        assert!(SpeedProfile::High.preset('Z').unwrap().speed < SpeedProfile::Low.preset('X').unwrap().speed);
        assert_eq!(SpeedProfile::Board.preset('X'), None);
        assert_eq!(SpeedProfile::Config.preset('X'), None);
        assert_eq!(SpeedProfile::Custom.preset('X'), None);
        // The configuration's first: what the next build runs
        assert_eq!(SpeedProfile::default(), SpeedProfile::Config);
        assert_eq!(SpeedProfile::ALL[0], SpeedProfile::Config);
        assert_eq!(SpeedProfile::Medium.preset('E'), None);
        // Never above the maximum of the board; the acceleration and the jerk untouched
        let high = SpeedProfile::High.preset('X').unwrap();
        assert_eq!(high.capped(Some(150.0)), Dynamics::new(150.0, high.accel, high.jerk));
        assert_eq!(high.capped(Some(500.0)), high);
        assert_eq!(high.capped(None), high);
        assert_eq!(high.with(1, 3000.0).accel, 3000.0);
        assert!(high.is_valid() && !high.with(2, 0.0).is_valid() && !high.with(0, f64::NAN).is_valid());
        let axes = [('x', Dynamics::new(150.0, 3000.0, 40_000.0)), ('Z', Dynamics::new(10.5, 200.0, 2500.0))];
        assert_eq!(dynamics_command(0, &axes), "M203 X150 Z10.5");
        assert_eq!(dynamics_command(1, &axes), "M201 X3000 Z200");
        assert_eq!(dynamics_command(2, &axes), "M800 X40000 Z2500");
    }

    #[test]
    fn dynamics_and_retraction_of_the_report() {
        let report = crate::console::parse_report(&[
            "echo:  M203 X500.00 Y500.00 Z100.00 E300.00",
            "echo:  M201 X3000.00 Y3000.00 Z500.00 E3000.00",
            "echo:  M800 X40000.00 Y40000.00 Z20000.00 E200000.00",
            "echo:  M207 S0.80 F2100.00 Z0.00",
            "echo:  M208 S0.00 F1500.00",
            "echo:  M900 K0.50",
            "echo:  M92 X80.00 Y80.00 Z400.00 E415.00",
        ]);
        assert_eq!(Dynamics::of_report(&report, 'z'), Some(Dynamics::new(100.0, 500.0, 20_000.0)));
        assert_eq!(Dynamics::of_report(&report, 'A'), None);
        let e = Extrusion::default().with_report(&report);
        assert_eq!((e.retract_length, e.retract_speed, e.recover_speed, e.filament), (0.8, 35.0, 25.0, 1.75));
        assert_eq!((e.pressure_advance, e.steps_per_mm), (0.5, 415.0));
        assert_eq!(Extrusion::default().with_report(&Default::default()), Extrusion::default());
    }

    #[test]
    fn ideal_extruder_limits() {
        let e = Extrusion::default();
        assert!((e.max_ratio() - 0.266).abs() < 1e-3);
        // Medium: the retraction sets the speed (45 mm/s) and the acceleration (45² / 3 = 675)
        let medium = extruder_dynamics(SpeedProfile::Medium.preset('X').unwrap(), &e, None);
        assert_eq!(medium, Dynamics::new(45.0, 680.0, 10_200.0));
        // High: the extrusion of X and Y (0.266 × 200 mm/s...)
        let high = extruder_dynamics(SpeedProfile::High.preset('X').unwrap(), &e, None);
        assert_eq!(high, Dynamics::new(54.0, 1340.0, 33_300.0));
        // The largest line of a 0.8 mm nozzle takes more filament than the path is long
        let big = extruder_dynamics(SpeedProfile::Medium.preset('X').unwrap(), &Extrusion { nozzle: 0.8, ..e }, None);
        assert!(big.speed > 100.0 && big.accel > 2500.0 && big.jerk > 30_000.0);
        // Without firmware retraction, the extrusion alone (the recover speed still a floor)
        let none = extruder_dynamics(Dynamics::new(300.0, 3000.0, 40_000.0), &Extrusion { retract_length: 0.0, retract_speed: 0.0, recover_speed: 0.0, ..e }, None);
        assert_eq!(none, Dynamics::new(80.0, 800.0, 10_700.0));
        // The extruder never limits X and Y: its limits cover the largest line along them
        for xy in [SpeedProfile::Low, SpeedProfile::Medium, SpeedProfile::High].map(|p| p.preset('X').unwrap()) {
            let limits = extruder_dynamics(xy, &e, None);
            for i in 0..3 {
                assert!(limits.get(i) >= e.max_ratio() * xy.get(i));
            }
        }
        // The steps of the extruder change nothing without pressure advance
        let counted = Extrusion { steps_per_mm: 400.0, ..e };
        assert_eq!(extruder_dynamics(SpeedProfile::Medium.preset('X').unwrap(), &counted, Some(28_000.0)), medium);
        assert_eq!(counted.lead_speed(SpeedProfile::Medium.preset('X').unwrap()), 0.0);
    }

    /// With pressure advance the motor of the extruder runs at `v + K·a` and accelerates at
    /// `a + K·j`, as the firmware plans it (`motion::motor_constraints`)
    #[test]
    fn ideal_extruder_limits_with_pressure_advance() {
        let e = Extrusion { pressure_advance: 0.5, ..Extrusion::default() };
        let medium = SpeedProfile::Medium.preset('X').unwrap();
        // The largest line: 0.266 × (100 + 0.5 × 2500) = 359 mm/s and 0.266 × (2500 + 0.5 × 30000) =
        // 4656 mm/s². The retraction (3 mm at 45 mm/s, 675 mm/s² at a jerk of 10125 mm/s³) is not
        // advanced: it keeps its limits. The jerk as without
        assert!((e.lead_speed(medium) - e.max_ratio() * 1350.0).abs() < 1e-9);
        assert_eq!(extruder_dynamics(medium, &e, None), Dynamics::new(360.0, 4660.0, 10_200.0));
        // The speed capped at what its steps keep up with: 28000 steps/s at 400 steps/mm, 70 mm/s
        let counted = Extrusion { steps_per_mm: 400.0, ..e };
        assert_eq!(counted.top_speed(Some(28_000.0)), Some(70.0));
        assert_eq!(extruder_dynamics(medium, &counted, Some(28_000.0)), Dynamics::new(70.0, 4660.0, 10_200.0));
        // Not known (no steps per mm, no step rate): not capped
        assert_eq!(e.top_speed(Some(28_000.0)), None);
        assert_eq!(counted.top_speed(None), None);
        // A low factor (a direct drive): the largest line of a fast profile sets them
        let direct = Extrusion { pressure_advance: 0.05, ..Extrusion::default() };
        let high = SpeedProfile::High.preset('X').unwrap();
        let limits = extruder_dynamics(high, &direct, None);
        let ratio = direct.max_ratio();
        assert!(limits.speed >= ratio * (high.speed + 0.05 * high.accel) && limits.speed < ratio * (high.speed + 0.05 * high.accel) + 1.0);
        assert!(limits.accel >= ratio * (high.accel + 0.05 * high.jerk));
        // Without firmware retraction: the same lead
        let none = Extrusion { retract_length: 0.0, retract_speed: 0.0, recover_speed: 0.0, ..e };
        assert_eq!(none.lead_speed(medium), e.lead_speed(medium));
        // A long, fast retraction at a Bowden K: as without pressure advance (it was 45 + 0.5 × 675)
        let long = Extrusion { retract_length: 6.0, retract_speed: 60.0, ..e };
        let without = Extrusion { pressure_advance: 0.0, ..long };
        let slow = SpeedProfile::Low.preset('X').unwrap();
        assert_eq!(extruder_dynamics(slow, &long, None).jerk, extruder_dynamics(slow, &without, None).jerk);
        assert!(extruder_dynamics(slow, &long, None).speed <= (long.max_ratio() * (slow.speed + 0.5 * slow.accel)).max(60.0).ceil());
        // Never below the limits without it
        for xy in [SpeedProfile::Low, SpeedProfile::Medium, SpeedProfile::High].map(|p| p.preset('X').unwrap()) {
            let (with, without) = (extruder_dynamics(xy, &counted, Some(28_000.0)), extruder_dynamics(xy, &Extrusion::default(), None));
            for i in 0..3 {
                assert!(with.get(i) >= without.get(i));
            }
        }
    }

    #[test]
    fn the_speed_test_moves() {
        let layout = GeometryLayout { world_size: [220.0, 220.0, 250.0], ..Default::default() };
        assert_eq!(speed_test_z_stroke(&layout), Some(20.0));
        assert_eq!(speed_test_z_stroke(&GeometryLayout { world_size: [220.0, 220.0, 20.0], ..layout }), Some(5.0));
        assert_eq!(speed_test_z_stroke(&GeometryLayout { world_size: [220.0, 220.0, 12.0], ..layout }), None);
        let m = speed_test_moves(&layout, 50.0, [100.0, 50.0], Some((10.0, 20.0)));
        assert_eq!(m[..3], ["G90", "G1 Z10 F300", "G1 X110 Y110 F3000"]);
        // To the first corner (the lower speed, as the diagonals), then the sides: X at 100 mm/s,
        // Y at 50 mm/s
        assert_eq!(m[3..10], ["G1 X60 Y60 F3000", "G1 X160 Y60 F6000", "G1 X160 Y160 F3000", "G1 X60 Y160 F6000", "G1 X60 Y60 F3000", "G1 X160 Y160 F3000", "G1 X60 Y60 F3000"]);
        assert_eq!(m.iter().filter(|l| *l == "G1 X160 Y60 F6000").count(), 3);
        assert_eq!(m.iter().filter(|l| *l == "G1 Z30 F600").count(), 3);
        assert_eq!(m.iter().filter(|l| *l == "G1 Z10 F600").count(), 3);
        assert_eq!(m[m.len() - 2..], ["G1 X110 Y110 F3000", "M400"]);
        assert!(!speed_test_moves(&layout, 50.0, [100.0, 100.0], None).iter().any(|l| l.contains('Z') && l != "G1 Z10 F300"));
        // The homing parks the head at a corner: the nozzle back over the center, where the test
        // starts and ends (and where the mark goes)
        assert_eq!(speed_test_home(&layout), ["G28", "G90", "G1 Z10 F300", "G1 X110 Y110 F3000", "M400"]);
    }

    /// Back to the homing park: the start of the X/Y travel at the travel speed, Z raised before
    /// crossing the bed, lowered only over the corner
    #[test]
    fn back_to_the_homing_park() {
        let layout = GeometryLayout { world_size: [237.3, 241.0, 220.0], homing_point: [-17.3, -21.0, 0.0], ..Default::default() };
        // Low over the bed (after the paper test, a print): up first
        assert_eq!(to_homing_park(&layout, 10.0, Some(0.2), 150.0), ["G90", "G1 Z10 F300", "G0 X-17.3 Y-21 F9000", "M400"]);
        assert_eq!(to_homing_park(&layout, 10.0, None, 150.0)[1], "G1 Z10 F300");
        assert_eq!(to_homing_park(&layout, 10.0, Some(10.0), 150.0)[1], "G1 Z10 F300");
        // High: over the corner first, then down
        assert_eq!(to_homing_park(&layout, 10.0, Some(40.0), 133.3), ["G90", "G0 X-17.3 Y-21 F7998", "G1 Z10 F300", "M400"]);
        // The travel minimum at the bed's corner
        let layout = GeometryLayout { world_size: [220.0, 220.0, 250.0], ..Default::default() };
        assert_eq!(to_homing_park(&layout, 5.0, Some(1.0), PARK_TRAVEL_FALLBACK)[2], "G0 X0 Y0 F3000");
    }

    /// The sequences of the Verify page, byte for byte
    #[test]
    fn the_verify_sequences() {
        assert_eq!(nozzle_selected(), ["T0", "M400"]);
        assert_eq!(jog_wait('X', 10.0, JOG_FEED), ["G91", "G1 X10 F600", "G90", "M400"]);
        assert_eq!(jog_wait('Z', -0.05, JOG_FEED_Z), ["G91", "G1 Z-0.05 F300", "G90", "M400"]);
        assert_eq!(set_position([110.0, 107.5, 125.25], [true; 3]), "G92 X110 Y107.5 Z125.25");
        assert_eq!(set_position([110.0, 107.5, 125.25], [true, false, true]), "G92 X110 Z125.25");
        assert_eq!(hot_end_target(205.0), "M104 S205");
        assert_eq!(firmware_retraction(0.8, 35.0, 25.5), ["M207 S0.8 F2100", "M208 F1530"]);
        assert_eq!(e_steps_saved(415.27), ["M92 E415.27", "M500"]);
        assert_eq!(probe_at([110.0, 72.25]), "G30 X110 Y72.25");
        assert_eq!(over_point([117.5, 110.0], 1.0), ["G90", "G1 Z5 F300", "G1 X117.5 Y110 F3000", "G1 Z1 F300", "M400", "M211 S0"]);
        assert_eq!(
            to_tramming_corner([30.0, 190.0], 0.0, None),
            ["M211 S1", "G90", "G1 Z5 F300", "G1 X30 Y190 F3000", "G1 Z0 F300", "M400", "M211 S0"]
        );
        // Without a probe, at the Z where the paper dragged until the next build
        assert_eq!(to_tramming_corner([30.0, 190.0], -0.35, None)[4], "G1 Z-0.35 F300");
        assert_eq!(to_tramming_corner([30.0, 30.0], 0.0, Some(true))[..2], ["M211 S1", "M420 S1"]);
        assert_eq!(to_tramming_corner([30.0, 30.0], 0.0, Some(false))[..2], ["M211 S1", "M420 S0"]);
        assert_eq!(to_origin(), ["G90", "G1 Z5 F300", "G1 X0 Y0 F3000", "M400"]);
        assert_eq!(off_the_paper(), ["G1 Z5 F300", "M400", "M211 S1"]);
        assert_eq!(probe_offset_z_saved(-1.85), ["M851 Z-1.85", "M500"]);
        assert_eq!(fade_height(10.0), "M420 Z10");
        assert_eq!(fade_height(-2.0), "M420 Z0");
        assert_eq!(tool_offset(1, [17.0, -9.5, -2.0]), "M218 T1 X17 Y-9.5 Z-2");
        assert_eq!(autotune(-1, 60.0), "M303 E-1 S60 C8 U1");
        assert_eq!(autotune(0, 210.0), "M303 E0 S210 C8 U1");
        assert_eq!(probing_start(), ["M211 S1", "G90"]);
    }
}
