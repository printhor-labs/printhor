//! Calibration tests: short calibration prints (about five minutes of printing each, a few millimeters
//! tall) generated for the machine of the configuration, to stream to it over the console (or to
//! save as a `.gcode` file). Each one prints a row of results, each with a value of what it
//! calibrates (counted from the front left one, marked with a tab in front of it), and what the best
//! one says can be applied at once (`M900`, `M207`... then `M500`), to the configuration (the next
//! build) or to the slicer.
//!
//! In the order a new machine needs them:
//! - [TestKind::FirstLayer]: single-layer patches at Z offsets (the probe offset `M851 Z`, or the
//!   home offset `M206 Z` without a probe);
//! - [TestKind::Temperature]: a low tower, a segment per temperature (`M109 R`), with a bridged lid;
//! - [TestKind::Flow]: solid patches at flow percentages (`M221`, the slicer's extrusion multiplier);
//! - [TestKind::Ringing]: walls at some speeds, each with a bend that kicks the head sideways: the
//!   ripples after it give the resonance of X and Y ([ringing_outcome]: the input shaping, `M593`)
//!   without an accelerometer. Printed without shaping, on any firmware, with the feature or not;
//! - [TestKind::PressureAdvance]: chevrons at pressure advance factors (`M900 K`, synchronized with
//!   the motion: each line takes the factor in effect when it is planned), the head stopping at the
//!   tip of each (`G4 P0`);
//! - [TestKind::Retraction]: pairs of pillars, a firmware retraction (`M207`, `G10`/`G11`) per pair:
//!   the stringing between them;
//! - [TestKind::MaxFlow]: strips at increasing volumetric flows (mm³/s), the flow limit (`M200 L`)
//!   off;
//! - [TestKind::Bridging]: bridges between two supports at bridge flows, speeds or fans.
//!
//! Each test also prints a single result, its validation ([validation_plan]): the current value of
//! what it calibrates, the board's (`M503`) or the configuration's ([Source]), or the one of the
//! test settings when it is not a setting of the firmware ([current]).
//!
//! The test profile ([Profile]) says which features of the firmware the tests take into account:
//! the pressure advance, the volumetric extrusion, the firmware retraction and the input shaping.
//! On, a feature applies as the board has it (the volumetric E words with the filament of the
//! tests, `M200 S1 D`); off, the test turns it off for the print (`M900 K0`, `M593 F0`, `M200 S0`:
//! E words as filament lengths) or does without it (the retractions as E moves, as a slicer's).
//! The volumetric extrusion is taken only when the configuration turns it on at boot
//! (`VOLUMETRIC_DEFAULT_ON`, off by default as printhor's) or the profile takes it explicitly
//! ([Machine::takes]): else the E words are filament lengths, as most slicers write them. The print
//! sets the mode it uses (`M200 S`), whatever the board has, and its E words follow it.
//! The E words are relative (`M83`). What a test changes in the machine (`M900`, `M593`, `M207`,
//! `M221`, `M200`, `M205`, `M220`) is restored at the end, to the values the board reported (`M503`) before the
//! print or to the build defaults. Before a print the board's settings say whether its firmware has
//! the features the test needs or the profile takes ([check_board]): a test that would have no
//! effect is not printed.

use crate::console::Report;
use crate::extrusion::line_area;
use crate::gcode_writer::GcodeWriter;
use crate::settings::gcode_number;
use crate::spec::ResolvedSpec;
use crate::verify::Limits;
use serde::{Deserialize, Serialize};
use std::f64::consts::PI;

/// The margin of the results to the edges of the printable area (mm)
const MARGIN: f64 = 10.0;
/// The purge (PrusaSlicer's intro line): its distance to the front edge of the printable area
/// (mm), its two strokes (mm) and the filament each one extrudes (mm of 1.75 mm filament: E9 then
/// E12.5, as its MK3 start G-code), at its height (mm) and speed (mm/s, F1000)
const PRIME_Y: f64 = 4.0;
const PRIME_STROKES: [f64; 2] = [60.0, 40.0];
const PRIME_FILAMENT: [f64; 2] = [9.0, 12.5];
const PRIME_HEIGHT: f64 = 0.2;
const PRIME_SPEED: f64 = 1000.0 / 60.0;
/// The retraction at the end of a print (mm of filament: with a direct extruder, through a Bowden
/// tube), beyond the one of its travels, as the end G-code of the slicers: the filament out of the
/// melt zone while the hot-end cools down, so that the nozzle does not drip. A cancel retracts as
/// much; the purge of the next print gives it back (see [start])
const END_RETRACT: [f64; 2] = [2.0, 4.0];

/// The retraction at the end of a print (see [END_RETRACT])
fn end_retract_mm(c: &Common) -> f64 {
    END_RETRACT[c.bowden as usize]
}
/// Where the results start, from the front edge of the printable area (mm): the purge and the tab
/// of the first result in front of them
const RESULTS_Y: f64 = 14.0;
/// The tab that marks the first result (mm, a single layer in front of it)
const TAB: f64 = 3.0;
/// The retraction (and the travel lift) for a travel longer than this (mm)
const RETRACT_MIN_TRAVEL: f64 = 2.0;
/// The highest flow limit `M200 L` takes without `VOLUMETRIC_EXTRUDER_LIMIT_MAX` in the catalog
/// (Marlin's default)
const FLOW_LIMIT_MAX: f64 = 20.0;
/// The default flow limit of a build (mm³/s, at boot and `M502`; Marlin's
/// `DEFAULT_VOLUMETRIC_EXTRUDER_LIMIT`)
pub const FLOW_LIMIT_DEFAULT: &str = "DEFAULT_VOLUMETRIC_EXTRUDER_LIMIT";
/// The heating rates assumed for the time estimate (°C/s): the bed, the hot-end, and the hot-end
/// between the segments of the temperature tower (cooling, with the fan)
const BED_RATE: f64 = 0.4;
const HOT_END_RATE: f64 = 2.0;
/// The air of an enclosure (°C/s): slow
const CHAMBER_RATE: f64 = 0.05;
const SEGMENT_RATE: f64 = 0.5;

/// A calibration test
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum TestKind {
    FirstLayer,
    Temperature,
    Flow,
    Ringing,
    PressureAdvance,
    Retraction,
    MaxFlow,
    Bridging,
}

impl TestKind {
    pub const ALL: [TestKind; 8] = [
        TestKind::FirstLayer,
        TestKind::Temperature,
        TestKind::Flow,
        TestKind::Ringing,
        TestKind::PressureAdvance,
        TestKind::Retraction,
        TestKind::MaxFlow,
        TestKind::Bridging,
    ];

    /// The route segment and element id
    pub fn id(&self) -> &'static str {
        match self {
            TestKind::FirstLayer => "first-layer",
            TestKind::Temperature => "temperature",
            TestKind::Flow => "flow",
            TestKind::Ringing => "ringing",
            TestKind::PressureAdvance => "pressure-advance",
            TestKind::Retraction => "retraction",
            TestKind::MaxFlow => "max-flow",
            TestKind::Bridging => "bridging",
        }
    }

    pub fn from_id(id: &str) -> Option<TestKind> {
        TestKind::ALL.into_iter().find(|k| k.id() == id)
    }

    pub fn label(&self) -> String {
        match self {
            TestKind::FirstLayer => crate::t!("First layer"),
            TestKind::Temperature => crate::t!("Temperature"),
            TestKind::Flow => crate::t!("Flow"),
            TestKind::Ringing => crate::t!("Ringing (input shaping)"),
            TestKind::PressureAdvance => crate::t!("Pressure advance"),
            TestKind::Retraction => crate::t!("Retraction"),
            TestKind::MaxFlow => crate::t!("Maximum volumetric flow"),
            TestKind::Bridging => crate::t!("Bridging"),
        }
    }

    /// What it prints and what to look at
    pub fn description(&self) -> String {
        match self {
            TestKind::FirstLayer => crate::t!("Single-layer squares, each at a Z offset from the nominal first layer. The best one has flat, fused lines without gaps or ridges, and peels off in one piece: its offset corrects the Z of the bed (the probe offset M851 Z, or the home offset M206 Z without a probe)."),
            TestKind::Temperature => crate::t!("A low tower: a segment per temperature, from the bottom, each with a bridged lid. The best segment has a smooth glossy wall, a flat lid without sagging and no strings or blobs: its temperature is the one of the material in the slicer."),
            TestKind::Flow => crate::t!("Solid squares, each at a flow percentage (M221). Look at the top layer: the best one is smooth and closed, without gaps between the lines (too little) or ridges and a rough surface (too much). Its percentage is the extrusion multiplier of the slicer."),
            TestKind::Ringing => crate::t!("L-shaped walls, one inside the other, each at a speed and printed without input shaping. A slight bend in each side kicks the head sideways, and the straight wall after it shows the ripples of the frame ringing: the side along X those of Y, the side along Y those of X. Their spacing gives the frequency of the input shaping of each axis (M593), without an accelerometer. It prints on any firmware: one without input shaping (with-input-shaping) gets the result with the next build."),
            TestKind::PressureAdvance => crate::t!("Chevrons, each printed at a pressure advance factor (M900 K), the head stopping at the tip of each V (G4): a whole deceleration and acceleration, where the factor shows. Look at the tip and its sides: too low a factor bulges the tip and thins the line after it, too high a factor thins the line before the tip and leaves a gap at it. The sharpest, even chevron has the factor of the machine."),
            TestKind::Retraction => crate::t!("Pairs of pillars, each pair with a retraction: the firmware's (M207, G10/G11) or E moves as a slicer's, as the test profile says. The travel between them strings when the retraction is short. The first pair without strings (and without gaps where the pillar starts again) has the length (or speed) of the machine."),
            TestKind::MaxFlow => crate::t!("Strips extruded at increasing volumetric flows (mm³/s), with the flow limit (M200 L) off. Where the hot-end cannot melt the plastic fast enough the strip turns thin, rough or broken: the last good strip is the maximum flow, the limit for the firmware (M200 L) and the slicer's maximum volumetric speed."),
            TestKind::Bridging => crate::t!("Bridges between two supports, each with a bridge flow, speed or fan. The best one is straight and flat underneath, with the lines touching each other and not sagging: its value goes to the bridge settings of the slicer."),
        }
    }

    /// The feature of the firmware its calibration needs (the retraction test does without the
    /// firmware's: E moves)
    pub fn needs(&self) -> Option<Feature> {
        match self {
            TestKind::PressureAdvance => Some(Feature::PressureAdvance),
            _ => None,
        }
    }

    /// The feature of the firmware its validation needs: the maximum flow validates the flow limit
    /// (`M200 L`, applied in both extrusion modes), the ringing the shapers (its calibration prints
    /// without them, and without the feature)
    pub fn validation_needs(&self) -> Option<Feature> {
        match self {
            TestKind::MaxFlow => Some(Feature::Volumetric),
            // The walls again, with the shapers of the board
            TestKind::Ringing => Some(Feature::InputShaping),
            kind => kind.needs(),
        }
    }

    /// What it can vary (the first one by default)
    pub fn variables(&self) -> &'static [Variable] {
        match self {
            TestKind::FirstLayer => &[Variable::ZOffset],
            TestKind::Temperature => &[Variable::Temperature],
            TestKind::Flow => &[Variable::FlowPercent],
            TestKind::Ringing => &[Variable::WallSpeed],
            TestKind::PressureAdvance => &[Variable::PaK],
            TestKind::Retraction => &[Variable::RetractLength, Variable::RetractSpeed],
            TestKind::MaxFlow => &[Variable::VolumetricFlow],
            TestKind::Bridging => &[Variable::BridgeFlow, Variable::BridgeSpeed, Variable::BridgeFan],
        }
    }

    /// Whether [TestSetup::layers] applies: its height (or the support's, or each segment's)
    pub fn has_layers(&self) -> bool {
        !matches!(self, TestKind::FirstLayer)
    }

    /// What [TestSetup::speed] is, when it applies
    pub fn speed_label(&self) -> Option<String> {
        match self {
            TestKind::PressureAdvance => Some(crate::t!("Speed of the chevrons")),
            TestKind::Bridging => Some(crate::t!("Bridge speed")),
            TestKind::Ringing => Some(crate::t!("Sideways kick of the fastest wall")),
            _ => None,
        }
    }

    /// The valid values of [TestSetup::speed] (mm/s). The kick of the ringing is a change of speed
    /// without a ramp: as much as a motor takes without losing steps
    fn speed_range(&self) -> (f64, f64) {
        match self {
            TestKind::Ringing => (5.0, 40.0),
            _ => (5.0, 500.0),
        }
    }

    /// What [TestSetup::layers] counts
    pub fn layers_label(&self) -> String {
        match self {
            TestKind::Temperature => crate::t!("Layers per segment"),
            TestKind::Bridging => crate::t!("Layers of the supports"),
            TestKind::MaxFlow => crate::t!("Layers at the flow (over a base layer)"),
            _ => crate::t!("Layers"),
        }
    }

    /// Its default setup for the common settings (the material, the extruder)
    /// Whether the test can make a dry run ([TestSetup::dry_run]): the first layer, whose heights
    /// are what a pass over the bed checks
    pub fn can_dry_run(&self) -> bool {
        matches!(self, TestKind::FirstLayer)
    }

    pub fn default_setup(&self, common: &Common) -> TestSetup {
        let variable = self.variables()[0];
        let (layers, speed) = match self {
            TestKind::FirstLayer => (1, common.first_layer_speed),
            TestKind::Temperature => (7, common.speed),
            TestKind::Flow => (4, common.speed),
            TestKind::Ringing => (20, 20.0),
            TestKind::PressureAdvance => (6, 80.0),
            TestKind::Retraction => (20, common.speed),
            TestKind::MaxFlow => (4, common.speed),
            TestKind::Bridging => (8, 25.0),
        };
        TestSetup { kind: *self, variable, series: variable.default_series(common), layers, speed, held: None, dry_run: false }
    }
}

/// What a test varies from one result to the next
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Variable {
    /// mm from the nominal first layer
    ZOffset,
    /// °C of the hot-end
    Temperature,
    /// % of flow (`M221`)
    FlowPercent,
    /// mm/s of the walls of the ringing test
    WallSpeed,
    /// Pressure advance factor (s, `M900 K`)
    PaK,
    /// mm of filament (`M207 S`)
    RetractLength,
    /// mm/s of filament (`M207 F`)
    RetractSpeed,
    /// mm³/s
    VolumetricFlow,
    /// % of the bridge flow
    BridgeFlow,
    /// mm/s of the bridge lines
    BridgeSpeed,
    /// % of the layer fan over the bridge
    BridgeFan,
}

impl Variable {
    pub fn id(&self) -> &'static str {
        match self {
            Variable::ZOffset => "z-offset",
            Variable::Temperature => "temperature",
            Variable::FlowPercent => "flow",
            Variable::WallSpeed => "wall-speed",
            Variable::PaK => "k",
            Variable::RetractLength => "length",
            Variable::RetractSpeed => "speed",
            Variable::VolumetricFlow => "volumetric-flow",
            Variable::BridgeFlow => "bridge-flow",
            Variable::BridgeSpeed => "bridge-speed",
            Variable::BridgeFan => "bridge-fan",
        }
    }

    pub fn label(&self) -> String {
        match self {
            Variable::ZOffset => crate::t!("Z offset"),
            Variable::Temperature => crate::t!("Hot-end temperature"),
            Variable::FlowPercent => crate::t!("Flow"),
            Variable::WallSpeed => crate::t!("Wall speed"),
            Variable::PaK => crate::t!("Pressure advance factor (K)"),
            Variable::RetractLength => crate::t!("Retraction length"),
            Variable::RetractSpeed => crate::t!("Retraction speed"),
            Variable::VolumetricFlow => crate::t!("Volumetric flow"),
            Variable::BridgeFlow => crate::t!("Bridge flow"),
            Variable::BridgeSpeed => crate::t!("Bridge speed"),
            Variable::BridgeFan => crate::t!("Bridge fan"),
        }
    }

    pub fn unit(&self) -> &'static str {
        match self {
            Variable::ZOffset | Variable::RetractLength => "mm",
            Variable::Temperature => "\u{b0}C",
            Variable::FlowPercent | Variable::BridgeFlow | Variable::BridgeFan => "%",
            Variable::PaK => "s",
            Variable::WallSpeed | Variable::RetractSpeed | Variable::BridgeSpeed => "mm/s",
            Variable::VolumetricFlow => "mm\u{b3}/s",
        }
    }

    /// The valid values: the temperature up to what printhor accepts on the hot-end
    pub fn range(&self, limits: &Limits) -> (f64, f64) {
        match self {
            Variable::ZOffset => (-0.5, 0.5),
            Variable::Temperature => (150.0, limits.hot_end),
            Variable::FlowPercent => (50.0, 150.0),
            Variable::WallSpeed => (30.0, 300.0),
            Variable::PaK => (0.0, 2.0),
            Variable::RetractLength => (0.0, 10.0),
            Variable::RetractSpeed => (5.0, 150.0),
            Variable::VolumetricFlow => (1.0, 60.0),
            Variable::BridgeFlow => (50.0, 150.0),
            Variable::BridgeSpeed => (5.0, 100.0),
            Variable::BridgeFan => (0.0, 100.0),
        }
    }

    /// The default series for the common settings
    pub fn default_series(&self, common: &Common) -> Series {
        let (start, step, count) = match self {
            Variable::ZOffset => (-0.1, 0.05, 5),
            Variable::Temperature => (common.material.temperature_tower_start(), -5.0, 5),
            Variable::FlowPercent => (90.0, 5.0, 5),
            // Three speeds: the spacing of the ringing grows with them, the one of a belt does not
            Variable::WallSpeed => (60.0, 20.0, 3),
            Variable::PaK => match common.bowden {
                true => (0.0, 0.1, 11),
                false => (0.0, 0.01, 11),
            },
            Variable::RetractLength => match common.bowden {
                true => (2.0, 0.8, 6),
                false => (0.4, 0.4, 6),
            },
            Variable::RetractSpeed => (20.0, 10.0, 6),
            Variable::VolumetricFlow => (6.0, 2.0, 9),
            Variable::BridgeFlow => (70.0, 10.0, 5),
            Variable::BridgeSpeed => (10.0, 10.0, 5),
            Variable::BridgeFan => (20.0, 20.0, 5),
        };
        Series { start, step, count }
    }
}

/// The values of a test: `start`, `start + step`... (`count` of them)
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Series {
    pub start: f64,
    pub step: f64,
    pub count: usize,
}

impl Series {
    pub fn value(&self, i: usize) -> f64 {
        // No -0.0 nor 0.30000000000000004
        let v = self.start + self.step * i as f64;
        (v * 1e6).round() / 1e6 + 0.0
    }

    pub fn values(&self) -> Vec<f64> {
        (0..self.count).map(|i| self.value(i)).collect()
    }
}

/// The material, for its temperatures and fan
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Material {
    Pla,
    Petg,
    Abs,
}

impl Material {
    pub const ALL: [Material; 3] = [Material::Pla, Material::Petg, Material::Abs];

    pub fn label(&self) -> &'static str {
        match self {
            Material::Pla => "PLA",
            Material::Petg => "PETG",
            Material::Abs => "ABS",
        }
    }

    pub fn id(&self) -> &'static str {
        match self {
            Material::Pla => "pla",
            Material::Petg => "petg",
            Material::Abs => "abs",
        }
    }

    pub fn from_id(id: &str) -> Option<Material> {
        Material::ALL.into_iter().find(|m| m.id() == id)
    }

    /// Hot-end, bed (°C) and layer fan (%)
    fn settings(&self) -> (f64, f64, f64) {
        match self {
            Material::Pla => (210.0, 60.0, 100.0),
            Material::Petg => (240.0, 80.0, 40.0),
            Material::Abs => (250.0, 100.0, 0.0),
        }
    }

    /// The chamber (°C, 0: not heated), on a machine that has one
    fn chamber(&self) -> f64 {
        match self {
            Material::Pla | Material::Petg => 0.0,
            Material::Abs => 40.0,
        }
    }

    /// The hottest segment of the temperature tower (it goes down 5 °C per segment)
    fn temperature_tower_start(&self) -> f64 {
        match self {
            Material::Pla => 220.0,
            Material::Petg => 250.0,
            Material::Abs => 260.0,
        }
    }
}

/// A feature of the firmware the tests take into account or leave out ([Profile])
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Feature {
    PressureAdvance,
    Volumetric,
    FirmwareRetraction,
    InputShaping,
}

impl Feature {
    pub const ALL: [Feature; 4] = [Feature::PressureAdvance, Feature::Volumetric, Feature::FirmwareRetraction, Feature::InputShaping];

    /// The element id
    pub fn id(&self) -> &'static str {
        match self {
            Feature::PressureAdvance => "pressure-advance",
            Feature::Volumetric => "volumetric",
            Feature::FirmwareRetraction => "firmware-retraction",
            Feature::InputShaping => "input-shaping",
        }
    }

    /// The cargo feature of the firmware
    pub fn cargo(&self) -> &'static str {
        match self {
            Feature::PressureAdvance => "with-pressure-advance",
            Feature::Volumetric => "with-volumetric-extrusion",
            Feature::FirmwareRetraction => "with-firmware-retraction",
            Feature::InputShaping => "with-input-shaping",
        }
    }

    pub fn label(&self) -> String {
        match self {
            Feature::PressureAdvance => crate::t!("Pressure advance"),
            Feature::Volumetric => crate::t!("Volumetric extrusion"),
            Feature::FirmwareRetraction => crate::t!("Firmware retraction"),
            Feature::InputShaping => crate::t!("Input shaping"),
        }
    }

    /// What the tests do with it, on and off
    pub fn help(&self) -> String {
        match self {
            Feature::PressureAdvance => crate::t!("On: the board's factor (M900 K) applies. Off: K0 for the print, restored after it."),
            Feature::Volumetric => crate::t!("On: the E words are volumes (mm³), as a slicer's volumetric E, with the filament of the tests (M200 S1 D). Off: filament lengths (M200 S0), as most slicers write them. Until chosen here, as the configuration boots (VOLUMETRIC_DEFAULT_ON, off by default). The board's mode is restored after the print."),
            Feature::FirmwareRetraction => crate::t!("On: the retractions are the firmware's (G10/G11, the board's M207). Off: E moves with the retraction of the test settings, as a slicer's."),
            Feature::InputShaping => crate::t!("On: the board's shapers (M593) apply. Off: no shaping for the print (M593 F0), restored after it."),
        }
    }

    /// The command its settings are reported with (`M503`): a firmware without the feature does
    /// not report it
    pub fn code(&self) -> &'static str {
        match self {
            Feature::PressureAdvance => "M900",
            Feature::Volumetric => "M200",
            Feature::FirmwareRetraction => "M207",
            Feature::InputShaping => "M593",
        }
    }
}

/// The test profile: which features of the firmware the tests take into account, and the layer
/// fan. On, a feature applies as the board has it; off, the test turns it off for the print and
/// restores it after it, or does without it (the retractions as E moves, the E words as filament
/// lengths). Only the features of the build count ([Machine::uses], [Machine::uses_fan])
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(default)]
pub struct Profile {
    pub pressure_advance: bool,
    /// The volumetric extrusion: `None` until chosen, as the configuration boots
    /// (`VOLUMETRIC_DEFAULT_ON`, [Machine::takes]). Stored as `volumetric_e`: the `volumetric` of
    /// the profiles stored before was on by default, not a choice, and is not read
    #[serde(rename = "volumetric_e")]
    pub volumetric: Option<bool>,
    pub firmware_retraction: bool,
    pub input_shaping: bool,
    /// The layer fan (`with-fan-layer`): on, the fan of the test settings from the second layer and
    /// at full speed over the bridges, as a slicer's; off, the tests print without it (`M107`)
    pub layer_fan: bool,
}

/// Everything the build has, the volumetric extrusion as the configuration boots (a choice of
/// units, not a help: taken only explicitly)
impl Default for Profile {
    fn default() -> Self {
        Profile { pressure_advance: true, volumetric: None, firmware_retraction: true, input_shaping: true, layer_fan: true }
    }
}

impl Profile {
    /// Nothing: the plain extrusion of a slicer, without the firmware's help, nor the layer fan
    pub const NONE: Profile =
        Profile { pressure_advance: false, volumetric: Some(false), firmware_retraction: false, input_shaping: false, layer_fan: false };

    /// Whether the profile takes a feature: `None` when not chosen (the volumetric extrusion, as
    /// the configuration boots: [Machine::takes])
    pub fn get(&self, f: Feature) -> Option<bool> {
        match f {
            Feature::PressureAdvance => Some(self.pressure_advance),
            Feature::Volumetric => self.volumetric,
            Feature::FirmwareRetraction => Some(self.firmware_retraction),
            Feature::InputShaping => Some(self.input_shaping),
        }
    }

    pub fn set(&mut self, f: Feature, on: bool) {
        match f {
            Feature::PressureAdvance => self.pressure_advance = on,
            Feature::Volumetric => self.volumetric = Some(on),
            Feature::FirmwareRetraction => self.firmware_retraction = on,
            Feature::InputShaping => self.input_shaping = on,
        }
    }
}

/// How the print starts with the bed leveling (`with-mesh-leveling`)
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum MeshStart {
    /// The bed as it is
    Off,
    /// The stored mesh (`M420 S1`): it fails without one
    Stored,
    /// A new mesh (`G29`)
    Probe,
}

/// The settings every test shares: the material, the extruder, the line and the speeds
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Common {
    pub material: Material,
    /// Nozzle diameter (mm)
    pub nozzle: f64,
    /// Filament diameter (mm)
    pub filament: f64,
    /// A Bowden extruder (the defaults of the pressure advance and the retraction)
    pub bowden: bool,
    /// Hot-end and bed temperatures (°C)
    pub hot_end: f64,
    pub bed: f64,
    /// Layer height and line width (mm)
    pub layer: f64,
    pub width: f64,
    /// Print, first layer and travel speeds (mm/s)
    pub speed: f64,
    pub first_layer_speed: f64,
    pub travel: f64,
    /// Layer fan (%) from the second layer
    pub fan: f64,
    /// The retraction without the firmware's (mm, mm/s)
    pub retract: f64,
    pub retract_speed: f64,
    pub mesh: MeshStart,
    /// The extruder that prints (`T<n>`), on a build with more than one
    #[serde(default)]
    pub extruder: usize,
    /// The chamber temperature (°C, 0: not heated), on a build with a chamber
    #[serde(default)]
    pub chamber: f64,
    /// The features of the firmware the tests take into account
    #[serde(default)]
    pub profile: Profile,
}

impl Default for Common {
    fn default() -> Self {
        Common::for_material(Material::Pla)
    }
}

impl Common {
    /// A 0.4 mm nozzle, 1.75 mm filament, direct drive, 0.2 mm layers
    pub fn for_material(material: Material) -> Common {
        let (hot_end, bed, fan) = material.settings();
        Common {
            material,
            nozzle: 0.4,
            filament: 1.75,
            bowden: false,
            hot_end,
            bed,
            layer: 0.2,
            width: 0.45,
            speed: 40.0,
            first_layer_speed: 20.0,
            travel: 120.0,
            fan,
            retract: 1.0,
            retract_speed: 35.0,
            mesh: MeshStart::Off,
            extruder: 0,
            chamber: material.chamber(),
            profile: Profile::default(),
        }
    }

    /// The temperatures and the fan of another material (the rest kept)
    pub fn set_material(&mut self, material: Material) {
        let (hot_end, bed, fan) = material.settings();
        self.material = material;
        self.hot_end = hot_end;
        self.bed = bed;
        self.fan = fan;
        self.chamber = material.chamber();
    }

    /// What does not make sense, if anything: the temperatures up to what printhor accepts
    pub fn check(&self, limits: &Limits) -> Result<(), String> {
        let ok = |v: f64, lo: f64, hi: f64| v.is_finite() && v >= lo && v <= hi;
        self.check_lines()?;
        if !ok(self.hot_end, 150.0, limits.hot_end) || !ok(self.bed, 0.0, limits.bed) {
            return Err(crate::t!(
                "The temperatures are out of range (hot-end 150-{hot_end} °C, bed up to {bed} °C): printhor refuses targets above the max temperature of each heater (Heaters and thermistors) less 15 °C.",
                hot_end = gcode_number(limits.hot_end),
                bed = gcode_number(limits.bed)
            ));
        }
        if !ok(self.chamber, 0.0, limits.chamber) {
            return Err(crate::t!(
                "The chamber temperature is out of range (up to {chamber} °C): printhor refuses targets above its max temperature (Heaters and thermistors) less 15 °C.",
                chamber = gcode_number(limits.chamber)
            ));
        }
        if !ok(self.speed, 5.0, 500.0) || !ok(self.first_layer_speed, 5.0, 200.0) || !ok(self.travel, 10.0, 1000.0) {
            return Err(crate::t!("A speed is out of range."));
        }
        if !ok(self.fan, 0.0, 100.0) || !retraction_in_range(self.retract, self.retract_speed) {
            return Err(crate::t!("The fan (0-100%) or the retraction (0-10 mm, 5-150 mm/s) is out of range."));
        }
        Ok(())
    }
}

/// Whether a retraction (mm, mm/s) is one the test settings take: 0-10 mm at 5-150 mm/s
pub fn retraction_in_range(length: f64, speed: f64) -> bool {
    let ok = |v: f64, lo: f64, hi: f64| v.is_finite() && v >= lo && v <= hi;
    ok(length, 0.0, 10.0) && ok(speed, 5.0, 150.0)
}

impl Common {
    /// What does not make sense in the lines (the shape of what is printed), if anything
    pub(crate) fn check_lines(&self) -> Result<(), String> {
        crate::extrusion::check_line(self.nozzle, self.filament, self.layer, self.width)
    }
}

/// The settings of a test
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TestSetup {
    pub kind: TestKind,
    pub variable: Variable,
    pub series: Series,
    /// Its height in layers (see [TestKind::layers_label])
    pub layers: usize,
    /// See [TestKind::speed_label] (mm/s)
    pub speed: f64,
    /// The value held of the other variable of the retraction test: its speed (mm/s) while the
    /// length varies, its length (mm) while the speed varies. `None`: the machine's (the board's
    /// `M207`, or the retraction of the test settings)
    #[serde(default)]
    pub held: Option<f64>,
    /// Without heating nor extruding (see [TestKind::can_dry_run]): the nozzle passes over the bed
    /// along the paths of the results, at their heights, to check that it clears it
    #[serde(default)]
    pub dry_run: bool,
}

impl TestSetup {
    /// What does not make sense, if anything
    pub fn check(&self, limits: &Limits) -> Result<(), String> {
        if self.series.count < 2 || self.series.count > 15 {
            return Err(crate::t!("From 2 to 15 results."));
        }
        self.check_values(limits)
    }

    /// [Self::check] but the number of results
    fn check_values(&self, limits: &Limits) -> Result<(), String> {
        let (lo, hi) = self.variable.range(limits);
        if self.series.count < 1 {
            return Err(crate::t!("From 2 to 15 results."));
        }
        let out = self.series.values().iter().any(|v| !v.is_finite() || *v < lo - 1e-9 || *v > hi + 1e-9);
        // The temperature: up to what printhor accepts, from the max temperature of the build
        if out && self.variable == Variable::Temperature {
            return Err(crate::t!(
                "Every value must be between {lo} and {hi} °C: printhor refuses targets above the max temperature of the hot-end ({max} °C, Heaters and thermistors) less 15 °C.",
                lo = gcode_number(lo),
                hi = gcode_number(hi),
                max = gcode_number(limits.hot_end + crate::verify::TARGET_MARGIN)
            ));
        }
        if out {
            return Err(crate::t!(
                "Every value must be between {lo} and {hi} {unit}.",
                lo = gcode_number(lo),
                hi = gcode_number(hi),
                unit = self.variable.unit()
            ));
        }
        if self.kind.has_layers() && (self.layers < 1 || self.layers > 60) {
            return Err(crate::t!("From 1 to 60 layers."));
        }
        let (slowest, fastest) = self.kind.speed_range();
        if self.kind.speed_label().is_some() && !(slowest..=fastest).contains(&self.speed) {
            if self.kind == TestKind::Ringing {
                return Err(crate::t!("The kick must be between {lo} and {hi} mm/s.", lo = gcode_number(slowest), hi = gcode_number(fastest)));
            }
            return Err(crate::t!("A speed is out of range."));
        }
        let held = match self.variable {
            Variable::RetractLength => Some(Variable::RetractSpeed),
            Variable::RetractSpeed => Some(Variable::RetractLength),
            _ => None,
        };
        if let (Some(other), Some(v)) = (held, self.held) {
            let (lo, hi) = other.range(limits);
            if !v.is_finite() || v < lo - 1e-9 || v > hi + 1e-9 {
                return Err(crate::t!("The fan (0-100%) or the retraction (0-10 mm, 5-150 mm/s) is out of range."));
            }
        }
        Ok(())
    }
}

/// The machine of the configuration, as the tests need it
#[derive(Clone, Debug, PartialEq)]
pub struct Machine {
    /// The printable area the nozzle reaches (G-code coordinates): the bed within the travel, not
    /// the travel itself, which starts at the end-stops (often off the bed)
    pub min: [f64; 3],
    pub max: [f64; 3],
    /// The acceleration of X and Y (mm/s², the time estimate)
    pub accel: f64,
    pub hot_bed: bool,
    pub fan: bool,
    /// `with-chamber`: `M141`/`M191`
    pub chamber: bool,
    /// The extruders (`NUM_EXTRUDERS`): `T<n>` selects one when more than one
    pub extruders: usize,
    /// `with-volumetric-extrusion`: `M200` (the E words are volumes with `M200 S1`; at boot, only
    /// with `VOLUMETRIC_DEFAULT_ON`)
    pub volumetric: bool,
    /// `VOLUMETRIC_DEFAULT_ON`: the build boots with the volumetric extrusion on, and the tests take
    /// it unless the profile leaves it out ([Machine::takes])
    pub volumetric_default: bool,
    /// The highest flow limit `M200 L` takes (mm³/s, `VOLUMETRIC_EXTRUDER_LIMIT_MAX`)
    pub flow_limit_max: f64,
    /// The build has a default flow limit (`DEFAULT_VOLUMETRIC_EXTRUDER_LIMIT`, at boot and `M502`)
    pub flow_limit_default: bool,
    /// `with-firmware-retraction`: `G10`/`G11`, `M207`
    pub firmware_retraction: bool,
    /// `with-pressure-advance`: `M900`
    pub pressure_advance: bool,
    /// `with-input-shaping`: `M593`
    pub input_shaping: bool,
    /// `with-motion-chaining`: the moves go on through their corners (without it, every corner is
    /// a stop)
    pub chaining: bool,
    /// `with-mesh-leveling`: `G29`, `M420`
    pub mesh: bool,
    /// `with-probe`: the first layer test corrects `M851 Z`
    pub probe: bool,
    /// The highest temperatures the tests set: what printhor accepts
    pub limits: Limits,
}

impl Machine {
    pub fn of(r: &ResolvedSpec) -> Machine {
        let layout = r.geometry_layout();
        let accel = r.vector("DEFAULT_MAX_ACCEL_PS");
        let xy_accel = ["x", "y"].iter().filter_map(|a| accel.get(*a).copied()).fold(f64::INFINITY, f64::min);
        Machine {
            min: layout.reachable_min(),
            max: layout.reachable_max(),
            accel: if xy_accel.is_finite() && xy_accel > 0.0 { xy_accel } else { 1000.0 },
            hot_bed: r.has_feature("with-hot-bed"),
            fan: r.has_feature("with-fan-layer"),
            chamber: r.has_feature("with-chamber"),
            extruders: r.extruders(),
            volumetric: r.has_feature("with-volumetric-extrusion"),
            volumetric_default: r.has_feature("with-volumetric-extrusion") && r.flag("VOLUMETRIC_DEFAULT_ON"),
            flow_limit_max: r.scalar("VOLUMETRIC_EXTRUDER_LIMIT_MAX").unwrap_or(FLOW_LIMIT_MAX),
            flow_limit_default: r.params().iter().any(|p| p.name == FLOW_LIMIT_DEFAULT),
            firmware_retraction: r.has_feature("with-firmware-retraction"),
            pressure_advance: r.has_feature("with-pressure-advance"),
            input_shaping: r.has_feature("with-input-shaping"),
            chaining: r.has_feature("with-motion-chaining"),
            mesh: r.has_feature("with-mesh-leveling"),
            probe: r.has_feature("with-probe"),
            limits: Limits::of(r),
        }
    }

    /// Whether the build has a feature
    pub fn has(&self, f: Feature) -> bool {
        match f {
            Feature::PressureAdvance => self.pressure_advance,
            Feature::Volumetric => self.volumetric,
            Feature::FirmwareRetraction => self.firmware_retraction,
            Feature::InputShaping => self.input_shaping,
        }
    }

    /// Whether the profile takes a feature: its choice, else the volumetric extrusion as the build
    /// boots (`VOLUMETRIC_DEFAULT_ON`): taken only explicitly, by the profile or the configuration
    pub fn takes(&self, f: Feature, profile: &Profile) -> bool {
        profile.get(f).unwrap_or(f == Feature::Volumetric && self.volumetric_default)
    }

    /// Whether the tests use a feature: the build has it and the profile takes it
    pub fn uses(&self, f: Feature, profile: &Profile) -> bool {
        self.has(f) && self.takes(f, profile)
    }

    /// Whether the tests use the layer fan: the build has it and the profile takes it
    pub fn uses_fan(&self, profile: &Profile) -> bool {
        self.fan && profile.layer_fan
    }


    /// Why the calibration (the row of results) of a test cannot be printed, if it cannot: the
    /// build lacks the feature it calibrates, or the profile leaves it out
    pub fn unavailable(&self, kind: TestKind, profile: &Profile) -> Option<String> {
        self.lacks(kind.needs(), profile)
    }

    /// Why the validation (a single result) of a test cannot be printed, if it cannot
    pub fn validation_unavailable(&self, kind: TestKind, profile: &Profile) -> Option<String> {
        match kind.validation_needs() {
            // The flow limit applies in both extrusion modes: whatever the profile says
            Some(Feature::Volumetric) => (!self.volumetric).then(|| lacks_message(Feature::Volumetric)),
            needs => self.lacks(needs, profile),
        }
    }

    fn lacks(&self, needs: Option<Feature>, profile: &Profile) -> Option<String> {
        let f = needs?;
        match (self.has(f), self.takes(f, profile)) {
            (false, _) => Some(lacks_message(f)),
            (true, false) => Some(crate::t!("The test profile leaves {feature} out: take it in (Test profile) to print this test.", feature = f.label())),
            (true, true) => None,
        }
    }
}

fn lacks_message(f: Feature) -> String {
    crate::t!("This build lacks {feature}: add it in Tools & features, then build and flash again.", feature = f.cargo())
}

/// The input shaper of an axis (`M593 X F<Hz> D<damping> T<type>`): a frequency of 0 is off
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Shaper {
    pub frequency: f64,
    pub damping: f64,
    /// `T`: 0 ZV, 1 EI, 2 MZV, 3 ZVD
    pub kind: u8,
}

impl Shaper {
    pub fn is_on(&self) -> bool {
        self.frequency > 0.0
    }

    pub fn kind_label(&self) -> &'static str {
        match self.kind {
            0 => "ZV",
            1 => "EI",
            2 => "MZV",
            _ => "ZVD",
        }
    }
}

/// The settings a test changes in the machine, as they are (restored at the end), and the ones its
/// outcome and its validation are computed from: the board's, the configuration's (the build
/// defaults), or both (the board's where it reports them)
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Restore {
    /// `M900 K`
    pub pa_k: Option<f64>,
    /// `M207 S F Z` (mm, mm/s, mm)
    pub retract: Option<[f64; 3]>,
    /// `M200 S`
    pub volumetric: Option<bool>,
    /// `M200 D` (mm)
    pub filament: Option<f64>,
    /// `M200 L` (mm³/s, 0: none)
    pub flow_limit: Option<f64>,
    /// `M593 X` and `M593 Y`
    pub shapers: Option<[Shaper; 2]>,
    /// `M221 S` (%)
    pub flow: Option<f64>,
    /// `M851 Z`
    pub probe_z: Option<f64>,
    /// `M206 Z`
    pub home_z: Option<f64>,
    /// `M205 X`: the largest change of speed at a corner (mm/s)
    pub corner: Option<f64>,
    /// `M220 S` (%)
    pub feed_rate: Option<f64>,
    /// What limits a wall of X and Y: `M203` (mm/s), `M201` and `M204 P` (mm/s², 0: no limit of its
    /// own), `M800` (mm/s³)
    pub max_speed: Option<[f64; 2]>,
    pub max_accel: Option<[f64; 2]>,
    pub print_accel: Option<f64>,
    pub max_jerk: Option<[f64; 2]>,
}

impl Restore {
    /// The build defaults
    pub fn of(r: &ResolvedSpec) -> Restore {
        let retract = [
            r.scalar("DEFAULT_RETRACT_LENGTH_MM").unwrap_or(3.0),
            r.scalar("DEFAULT_RETRACT_SPEED_PS").unwrap_or(45.0),
            r.scalar("DEFAULT_RETRACT_Z_HOP_MM").unwrap_or(0.0),
        ];
        let volumetric = r.has_feature("with-volumetric-extrusion");
        let xy = |name: &str| {
            let v = r.vector(name);
            Some([v.get("x").copied()?, v.get("y").copied()?])
        };
        let shaper = |axis: &str| Shaper {
            frequency: r.scalar(&format!("DEFAULT_INPUT_SHAPING_FREQ_{axis}")).unwrap_or(40.01),
            damping: r.scalar(&format!("DEFAULT_INPUT_SHAPING_DAMPING_{axis}")).unwrap_or(0.15),
            kind: r.scalar("DEFAULT_INPUT_SHAPING_TYPE").filter(|t| (0.0..=3.0).contains(t)).map_or(3, |t| t.round() as u8),
        };
        Restore {
            pa_k: r.has_feature("with-pressure-advance").then(|| r.scalar("DEFAULT_PRESSURE_ADVANCE_K").unwrap_or(0.5)),
            retract: r.has_feature("with-firmware-retraction").then_some(retract),
            // Off at boot unless the build turns it on (Marlin's VOLUMETRIC_DEFAULT_ON)
            volumetric: volumetric.then(|| r.flag("VOLUMETRIC_DEFAULT_ON")),
            filament: volumetric.then(|| r.scalar("DEFAULT_FILAMENT_DIAMETER_MM").unwrap_or(1.75)),
            flow_limit: volumetric.then_some(0.0),
            shapers: r.has_feature("with-input-shaping").then(|| [shaper("X"), shaper("Y")]),
            flow: Some(100.0),
            probe_z: r.has_feature("with-probe").then(|| r.vector("DEFAULT_PROBE_OFFSET_FU").get("z").copied().unwrap_or(0.0)),
            home_z: Some(r.vector("DEFAULT_HOME_OFFSET_FU").get("z").copied().unwrap_or(0.0)),
            corner: r.scalar("DEFAULT_CORNER_SPEED_CHANGE_PS"),
            feed_rate: Some(100.0),
            max_speed: xy("DEFAULT_MAX_SPEED_PS"),
            max_accel: xy("DEFAULT_MAX_ACCEL_PS"),
            print_accel: None,
            max_jerk: xy("DEFAULT_MAX_JERK_PS"),
        }
    }

    /// The board's own settings, from its report of `M503`: `None` where it reports nothing (its
    /// firmware lacks the feature)
    pub fn board(report: &Report) -> Restore {
        Restore::default().with_report(report)
    }

    /// With the values a report of `M503` has
    pub fn with_report(self, report: &Report) -> Restore {
        let word = |code: &str, w: char| report.get(code).and_then(|words| words.get(&w).copied()).filter(|v| v.is_finite());
        let xy = |code: &str| Some([word(code, 'X')?, word(code, 'Y')?]);
        let retract = match (word("M207", 'S'), word("M207", 'F')) {
            (Some(s), Some(f)) => Some([s, f / 60.0, word("M207", 'Z').unwrap_or(0.0)]),
            _ => self.retract,
        };
        let shaper = |axis: &str| {
            let code = format!("M593 {axis}");
            Some(Shaper {
                frequency: word(&code, 'F')?,
                damping: word(&code, 'D').unwrap_or(0.0),
                kind: word(&code, 'T').filter(|t| (0.0..=3.0).contains(t)).map_or(0, |t| t.round() as u8),
            })
        };
        let shapers = match (shaper("X"), shaper("Y")) {
            (Some(x), Some(y)) => Some([x, y]),
            _ => self.shapers,
        };
        Restore {
            pa_k: word("M900", 'K').or(self.pa_k),
            retract,
            volumetric: word("M200", 'S').map(|s| s != 0.0).or(self.volumetric),
            filament: word("M200", 'D').or(self.filament),
            flow_limit: word("M200", 'L').or(self.flow_limit),
            shapers,
            flow: word("M221", 'S').or(self.flow),
            probe_z: word("M851", 'Z').or(self.probe_z),
            home_z: word("M206", 'Z').or(self.home_z),
            corner: word("M205", 'X').or(self.corner),
            feed_rate: word("M220", 'S').or(self.feed_rate),
            max_speed: xy("M203").or(self.max_speed),
            max_accel: xy("M201").or(self.max_accel),
            print_accel: word("M204", 'P').or(self.print_accel),
            max_jerk: xy("M800").or(self.max_jerk),
        }
    }

    /// Whether the settings have a feature (a board reports it when its firmware has it)
    pub fn has(&self, f: Feature) -> bool {
        match f {
            Feature::PressureAdvance => self.pa_k.is_some(),
            Feature::Volumetric => self.volumetric.is_some(),
            Feature::FirmwareRetraction => self.retract.is_some(),
            Feature::InputShaping => self.shapers.is_some(),
        }
    }

    /// The settings of a feature, as the command that sets them (`M900 K0.05`), `None` without
    /// them
    pub fn describe(&self, f: Feature) -> Option<String> {
        let n = |v: f64| gcode_number(v);
        match f {
            Feature::PressureAdvance => self.pa_k.map(|k| format!("M900 K{}", n(k))),
            Feature::Volumetric => self.volumetric.map(|on| {
                let mut text = format!("M200 S{}", on as u8);
                if let Some(d) = self.filament {
                    text.push_str(&format!(" D{}", n(d)));
                }
                if let Some(l) = self.flow_limit {
                    text.push_str(&format!(" L{}", n(l)));
                }
                text
            }),
            Feature::FirmwareRetraction => self.retract.map(|[s, f, z]| format!("M207 S{} F{} Z{}", n(s), n(f * 60.0), n(z))),
            Feature::InputShaping => self.shapers.map(|shapers| {
                ["X", "Y"]
                    .into_iter()
                    .zip(shapers)
                    .map(|(axis, s)| format!("M593 {axis} F{} D{} T{} ({})", n(s.frequency), n(s.damping), s.kind, s.kind_label()))
                    .collect::<Vec<_>>()
                    .join(" · ")
            }),
        }
    }
}

/// A result: its value and where it is (from the front left one)
#[derive(Clone, Debug, PartialEq)]
pub struct TestResult {
    pub index: usize,
    pub value: f64,
    pub min: [f64; 2],
    pub max: [f64; 2],
    /// The heights of a segment of a tower (from the bottom), `None`: the whole result
    pub z: Option<[f64; 2]>,
}

/// An object a test makes, to draw it (the 3D schematic): what it prints and what the laser burns,
/// in G-code coordinates (mm). `result`: the result it belongs to (from the front left one), `None`
/// for the purge, the marks and the sheet under the cuts
#[derive(Clone, Debug, PartialEq)]
pub enum Part {
    /// A printed block: from, to (X, Y, Z)
    Block { min: [f64; 3], max: [f64; 3], result: Option<usize> },
    /// A printed wall along the points (X, Y), from Z to Z
    Wall { points: Vec<[f64; 2]>, z: [f64; 2], result: Option<usize> },
    /// A line the laser burns through the points (X, Y, Z: on the surface it burns)
    Cut { points: Vec<[f64; 3]>, result: Option<usize> },
    /// The sheet of material the laser burns on, laid on the bed: from, to (X, Y, Z)
    Sheet { min: [f64; 3], max: [f64; 3] },
}

impl Part {
    /// The result it belongs to
    pub fn result(&self) -> Option<usize> {
        match self {
            Part::Block { result, .. } | Part::Wall { result, .. } | Part::Cut { result, .. } => *result,
            Part::Sheet { .. } => None,
        }
    }
}

/// A printed block of a result, from the bed up to `top`
fn block(lo: [f64; 2], hi: [f64; 2], z: [f64; 2], result: Option<usize>) -> Part {
    Part::Block { min: [lo[0], lo[1], z[0]], max: [hi[0], hi[1], z[1]], result }
}

/// A generated calibration test
#[derive(Clone, Debug, PartialEq)]
pub struct Plan {
    pub gcode: String,
    /// The commands (lines that are not comments)
    pub commands: usize,
    /// The printing time (s, the heating apart), estimated
    pub print_s: f64,
    /// The heating before the print and between the segments (s), estimated
    pub heat_s: f64,
    /// Filament used (mm)
    pub filament_mm: f64,
    /// The height of the print (mm)
    pub height: f64,
    pub results: Vec<TestResult>,
    /// The purge, the intro line (its bounding box: from, to)
    pub prime: [[f64; 2]; 2],
    /// What turns the heaters and the fan off: what the machine has (`off_commands`)
    pub off: Vec<String>,
    /// What a cancel does after the quick stop, before turning everything off: the probe stowed,
    /// Z raised and the bed presented (`park_commands`)
    pub park: Vec<String>,
    /// What it makes, to draw it
    pub parts: Vec<Part>,
}

impl Plan {
    /// The lines to send: no comments, no blank lines
    pub fn commands(&self) -> Vec<String> {
        command_lines(&self.gcode)
    }

    /// What a cancelled print sends: the motion stopped (`M410`: the queued moves dropped, the
    /// ongoing one cut), the probe stowed, Z raised and the head at X min, Y max (the bed
    /// presented), the heaters and the fan off, and what the test changed restored. Each command
    /// on its own: one refused (a move without homing, a cancel during the `G28`) stops none of
    /// the next ones
    pub fn cancel_commands(&self) -> Vec<String> {
        let restore = self.gcode.split_once("; restore\n").map(|(_, rest)| command_lines(rest)).unwrap_or_default();
        std::iter::once("M410".to_string()).chain(self.park.iter().cloned()).chain(self.off.iter().cloned()).chain(restore).collect()
    }
}

/// The cancel of a print after the quick stop: the end retraction (`retraction`, see
/// [Writer::end_retraction]; relative E: the cancel may catch the print before it set it; refused
/// with the hot-end cold), the probe stowed (a probing cut short leaves it deployed), Z raised 10 mm
/// (relative: where the cancel caught it; less near the top of the travel, above the highest point
/// of the print) and the head at X min, Y max, as at the end: the bed presented
pub(crate) fn park_commands(m: &Machine, c: &Common, top: f64, retraction: Option<String>) -> Vec<String> {
    let mut park = Vec::new();
    if let Some(retraction) = retraction {
        park.extend(["M83".to_string(), retraction]);
    }
    if m.probe {
        park.push("M402".to_string());
    }
    let lift = (m.max[2] - m.min[2] - top).clamp(0.0, 10.0);
    if lift > 0.0 {
        park.extend(["G91".to_string(), format!("G0 Z{} F600", gcode_number(lift)), "G90".to_string()]);
    }
    park.push(format!(
        "G0 X{} Y{} F{}",
        gcode_number(m.min[0] + MARGIN),
        gcode_number(m.max[1] - MARGIN),
        gcode_number(c.travel * 60.0)
    ));
    park
}

/// What turns the heaters and the fan of the test off, only what the build has (a command it
/// does not know would stop the stream): the hot-end that printed, the bed, the chamber when the
/// test heated it, the layer fan
pub(crate) fn off_commands(m: &Machine, c: &Common) -> Vec<String> {
    let mut off = vec![match m.extruders > 1 {
        true => format!("M104 T{} S0", c.extruder),
        false => "M104 S0".to_string(),
    }];
    if m.hot_bed {
        off.push("M140 S0".into());
    }
    if m.chamber && c.chamber > 0.0 {
        off.push("M141 S0".into());
    }
    if m.fan {
        off.push("M107".into());
    }
    off
}

/// The commands of a G-code text: no comments, no blank lines
pub fn command_lines(gcode: &str) -> Vec<String> {
    gcode
        .lines()
        .map(|l| l.split(';').next().unwrap_or_default().trim())
        .filter(|l| !l.is_empty())
        .map(str::to_string)
        .collect()
}

/// The file name of the G-code of a test
pub fn file_name(setup: &TestSetup) -> String {
    format!("printhor-test-{}-{}.gcode", setup.kind.id(), setup.variable.id())
}

/// The file name of the G-code of the validation of a test
pub fn validation_file_name(kind: TestKind) -> String {
    format!("printhor-validation-{}.gcode", kind.id())
}

/// Writes the G-code ([GcodeWriter]: the position, the feed rate and the time), keeping the
/// retraction, the filament, and what it makes
pub(crate) struct Writer<'a> {
    pub(crate) m: &'a Machine,
    pub(crate) c: &'a Common,
    pub(crate) out: GcodeWriter,
    retracted: bool,
    /// The retraction (mm of filament, mm/s): of the E moves without the firmware's, of the time
    /// estimate with it
    retraction: [f64; 2],
    /// The E word a recover gives back (the E moves)
    retracted_e: f64,
    pub(crate) heat_s: f64,
    pub(crate) filament: f64,
    pub(crate) top: f64,
    /// What it makes, to draw it
    pub(crate) parts: Vec<Part>,
    /// A dry run ([TestSetup::dry_run]): no heating, the lines without E, no retractions
    pub(crate) dry: bool,
    /// The end retraction done (see [Self::end_retract])
    end_retracted: bool,
}

impl std::ops::Deref for Writer<'_> {
    type Target = GcodeWriter;

    fn deref(&self) -> &GcodeWriter {
        &self.out
    }
}

impl std::ops::DerefMut for Writer<'_> {
    fn deref_mut(&mut self) -> &mut GcodeWriter {
        &mut self.out
    }
}

impl<'a> Writer<'a> {
    pub(crate) fn new(m: &'a Machine, c: &'a Common, retraction: [f64; 2]) -> Self {
        Writer {
            m,
            c,
            out: GcodeWriter::new([m.min[0], m.min[1], 10.0], m.accel),
            retracted: false,
            retraction,
            retracted_e: 0.0,
            heat_s: 0.0,
            filament: 0.0,
            top: 0.0,
            parts: Vec::new(),
            dry: false,
            end_retracted: false,
        }
    }

    /// Whether the print uses a feature ([Profile])
    pub(crate) fn uses(&self, f: Feature) -> bool {
        self.m.uses(f, &self.c.profile)
    }

    /// The E word of `filament` mm of filament: a volume (mm³) with the volumetric extrusion
    pub(crate) fn e_word(&self, filament: f64) -> f64 {
        match self.uses(Feature::Volumetric) {
            true => filament * PI * self.c.filament * self.c.filament / 4.0,
            false => filament,
        }
    }

    pub(crate) fn retract(&mut self) {
        if self.retracted || self.dry {
            return;
        }
        let [r, v] = self.retraction;
        match self.uses(Feature::FirmwareRetraction) {
            true => self.cmd("G10"),
            false => {
                // As a slicer's: an E move (a volume with the volumetric extrusion), given back as
                // it was by the recover
                let e = (self.e_word(r) * 1e4).round() / 1e4;
                self.retracted_e = e;
                if e > 0.0 {
                    self.cmd(format!("G1 E-{} F{}", gcode_number(e), gcode_number(v * 60.0)));
                    self.feed = v;
                }
            }
        }
        self.time_s += r / v.max(1.0);
        self.retracted = true;
    }

    pub(crate) fn unretract(&mut self) {
        if !self.retracted || self.dry {
            return;
        }
        let [r, v] = self.retraction;
        match self.uses(Feature::FirmwareRetraction) {
            true => self.cmd("G11"),
            false => {
                let e = self.retracted_e;
                if e > 0.0 {
                    self.cmd(format!("G1 E{} F{}", gcode_number(e), gcode_number(v * 60.0)));
                    self.feed = v;
                }
                self.retracted_e = 0.0;
            }
        }
        self.time_s += r / v.max(1.0);
        self.retracted = false;
    }

    /// The retraction at the end of a print, after the one of its travels (see [END_RETRACT]): an
    /// E move at the retraction speed (relative E, as the print sets it). `None` when nothing is
    /// extruded (a dry run)
    pub(crate) fn end_retraction(&self) -> Option<String> {
        if self.dry {
            return None;
        }
        let e = (self.e_word(end_retract_mm(self.c)) * 1e4).round() / 1e4;
        Some(format!("G1 E-{} F{}", gcode_number(e), gcode_number(self.retraction[1].max(1.0) * 60.0)))
    }

    /// The end retraction (see [Self::end_retraction]), once, after the retraction of the travels,
    /// while the hot-end is still hot: when the print extruded
    pub(crate) fn end_retract(&mut self) {
        if self.end_retracted || self.filament <= 0.0 {
            return;
        }
        self.retract();
        if let Some(retraction) = self.end_retraction() {
            self.cmd(retraction);
            let speed = self.retraction[1].max(1.0);
            self.feed = speed;
            self.time_s += end_retract_mm(self.c) / speed;
            self.end_retracted = true;
        }
    }

    /// To Z (mm), at the travel speed of Z
    pub(crate) fn z(&mut self, z: f64) {
        let z = z.clamp(0.0, self.m.max[2] - self.m.min[2]);
        self.out.move_z(z, 10.0);
    }

    /// A travel to X, Y: retracted when it is long
    pub(crate) fn travel(&mut self, x: f64, y: f64) {
        let d = self.distance(x, y);
        if d < 1e-6 {
            return;
        }
        if d > RETRACT_MIN_TRAVEL {
            self.retract();
        }
        let speed = self.c.travel;
        self.out.move_xy("G0", x, y, "", speed);
    }

    /// An extruded line to X, Y: `width` × `height` mm, at `speed` mm/s, `flow` times the
    /// nominal filament
    pub(crate) fn line(&mut self, x: f64, y: f64, width: f64, height: f64, speed: f64, flow: f64) {
        let d = self.distance(x, y);
        if d < 1e-6 {
            return;
        }
        self.top = self.top.max(self.pos[2]);
        // A dry run: the same move, at the same speed, without E
        if self.dry {
            self.out.move_xy("G1", x, y, "", speed);
            return;
        }
        self.unretract();
        let filament_area = PI * self.c.filament * self.c.filament / 4.0;
        let filament = d * line_area(width, height) * flow / filament_area;
        let e = self.e_word(filament);
        self.out.move_xy("G1", x, y, &format!(" E{}", gcode_number(e)), speed);
        self.filament += filament;
    }

    /// The layer fan (%), when the machine has it. Left out of the test profile, it is only turned
    /// off (`M107`)
    pub(crate) fn fan(&mut self, percent: f64) {
        if !self.m.fan || (percent > 0.0 && !self.m.uses_fan(&self.c.profile)) {
            return;
        }
        match percent > 0.0 {
            true => self.cmd(format!("M106 S{}", (percent.clamp(0.0, 100.0) * 2.55).round())),
            false => self.cmd("M107"),
        }
    }

    /// A closed rectangle, from its first corner
    pub(crate) fn rect(&mut self, lo: [f64; 2], hi: [f64; 2], width: f64, height: f64, speed: f64, flow: f64) {
        self.travel(lo[0], lo[1]);
        for [x, y] in [[hi[0], lo[1]], [hi[0], hi[1]], [lo[0], hi[1]], [lo[0], lo[1]]] {
            self.line(x, y, width, height, speed, flow);
        }
    }

    /// Concentric rectangles (the outline of the area: the line centers half a width inside),
    /// inwards until the area is full
    pub(crate) fn concentric(&mut self, lo: [f64; 2], hi: [f64; 2], width: f64, height: f64, speed: f64, flow: f64) {
        let mut k = 0.5;
        loop {
            let (a, b) = ([lo[0] + k * width, lo[1] + k * width], [hi[0] - k * width, hi[1] - k * width]);
            if b[0] - a[0] < width * 0.5 || b[1] - a[1] < width * 0.5 {
                // The middle: a last line along the longer side
                if b[0] - a[0] > -width * 0.5 && b[1] - a[1] > -width * 0.5 {
                    let (cx, cy) = ((a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0);
                    match b[0] - a[0] >= b[1] - a[1] {
                        true => {
                            self.travel(a[0].min(cx), cy);
                            self.line(b[0].max(cx), cy, width, height, speed, flow);
                        }
                        false => {
                            self.travel(cx, a[1].min(cy));
                            self.line(cx, b[1].max(cy), width, height, speed, flow);
                        }
                    }
                }
                break;
            }
            self.rect(a, b, width, height, speed, flow);
            k += 1.0;
        }
    }

    /// A solid area: its outline, then zig-zag lines (along X, or Y) inside it
    pub(crate) fn solid(&mut self, lo: [f64; 2], hi: [f64; 2], along_x: bool, width: f64, height: f64, speed: f64) {
        let flow = 1.0;
        self.rect([lo[0] + width / 2.0, lo[1] + width / 2.0], [hi[0] - width / 2.0, hi[1] - width / 2.0], width, height, speed, flow);
        let (a, b) = ([lo[0] + width * 1.5, lo[1] + width * 1.5], [hi[0] - width * 1.5, hi[1] - width * 1.5]);
        if b[0] < a[0] || b[1] < a[1] {
            return;
        }
        let (across, along) = if along_x { (1, 0) } else { (0, 1) };
        let n = ((b[across] - a[across]) / width).floor() as usize + 1;
        for i in 0..n {
            let t = a[across] + i as f64 * width;
            let (from, to) = if i % 2 == 0 { (a[along], b[along]) } else { (b[along], a[along]) };
            let mut p0 = [0.0; 2];
            let mut p1 = [0.0; 2];
            p0[across] = t;
            p1[across] = t;
            p0[along] = from;
            p1[along] = to;
            match i == 0 {
                true => self.travel(p0[0], p0[1]),
                false => self.line(p0[0], p0[1], width, height, speed, flow),
            }
            self.line(p1[0], p1[1], width, height, speed, flow);
        }
    }

    /// Up to the layer `i` (0: the first one) at Z `z`: the fan from the second one
    pub(crate) fn layer(&mut self, i: usize, z: f64) {
        self.comment(format!("layer {} Z{}", i + 1, gcode_number(z)));
        self.retract();
        self.z(z);
        if i == 1 {
            self.fan(self.c.fan);
        }
    }
}

/// Where the results go (their front left corners), centered on the printable area, in rows from the
/// front, left to right
pub(crate) fn grid(m: &Machine, n: usize, size: [f64; 2], gap: [f64; 2]) -> Result<Vec<[f64; 2]>, String> {
    let lo = [m.min[0] + MARGIN, m.min[1] + RESULTS_Y];
    let hi = [m.max[0] - MARGIN, m.max[1] - MARGIN];
    let (w, h) = (hi[0] - lo[0], hi[1] - lo[1]);
    let columns = (((w + gap[0]) / (size[0] + gap[0])).floor() as usize).min(n);
    if columns == 0 {
        return Err(crate::t!("The results do not fit on the bed: fewer, or smaller values."));
    }
    let rows = n.div_ceil(columns);
    let block = [columns as f64 * size[0] + (columns - 1) as f64 * gap[0], rows as f64 * size[1] + (rows - 1) as f64 * gap[1]];
    if block[1] > h + 1e-9 {
        return Err(crate::t!("The results do not fit on the bed: fewer, or smaller values."));
    }
    // Centered across, from the front along Y (close to the prime line)
    let x0 = lo[0] + (w - block[0]) / 2.0;
    let y0 = lo[1];
    Ok((0..n)
        .map(|i| {
            let (row, column) = (i / columns, i % columns);
            [x0 + column as f64 * (size[0] + gap[0]), y0 + row as f64 * (size[1] + gap[1])]
        })
        .collect())
}

/// Generates a calibration test for the machine: its row of results
pub fn plan(m: &Machine, c: &Common, setup: &TestSetup, restore: &Restore) -> Result<Plan, String> {
    setup.check(&m.limits)?;
    if let Some(why) = m.unavailable(setup.kind, &c.profile) {
        return Err(why);
    }
    generate(m, c, setup, restore, false, true)
}

/// What a calibration test makes, to draw it, even when it cannot be printed (the build lacks a
/// feature, a temperature out of range...): an error only when it cannot be laid out (settings
/// that make no sense, results that do not fit on the bed)
pub fn preview(m: &Machine, c: &Common, setup: &TestSetup, restore: &Restore) -> Result<Plan, String> {
    setup.check(&m.limits)?;
    generate(m, c, setup, restore, false, false)
}

/// Generates the validation of a test: a single result at the current value of what it
/// calibrates ([current])
pub fn validation_plan(m: &Machine, c: &Common, setup: &TestSetup, current: &Current, restore: &Restore) -> Result<Plan, String> {
    if let Some(why) = m.validation_unavailable(setup.kind, &c.profile) {
        return Err(why);
    }
    let setup = validation_setup(setup, current);
    setup.check_values(&m.limits)?;
    generate(m, c, &setup, restore, true, true)
}

/// What the validation of a test makes, to draw it, even when it cannot be printed (see [preview])
pub fn validation_preview(m: &Machine, c: &Common, setup: &TestSetup, current: &Current, restore: &Restore) -> Result<Plan, String> {
    let setup = validation_setup(setup, current);
    setup.check_values(&m.limits)?;
    generate(m, c, &setup, restore, true, false)
}

/// The setup of a validation: the test with a single result, the current value
pub fn validation_setup(setup: &TestSetup, current: &Current) -> TestSetup {
    TestSetup { series: Series { start: current.value, step: 0.0, count: 1 }, held: current.held, ..setup.clone() }
}

/// The test settings a print takes: the calibration of the ringing leaves the input shaping out
/// whatever the profile says (it would hide what it measures)
fn profiled(c: &Common, kind: TestKind, validation: bool) -> Common {
    let mut c = c.clone();
    if kind == TestKind::Ringing && !validation {
        c.profile.input_shaping = false;
    }
    c
}

/// Generates a test (`checked`: to print it; else only to draw it, whatever the machine and the
/// temperatures say)
fn generate(m: &Machine, c: &Common, setup: &TestSetup, restore: &Restore, validation: bool, checked: bool) -> Result<Plan, String> {
    let c = &profiled(c, setup.kind, validation);
    match checked {
        true => c.check(&m.limits)?,
        false => c.check_lines()?,
    }
    if checked && c.extruder >= m.extruders.max(1) {
        return Err(crate::t!("This build has no extruder T{n}.", n = c.extruder));
    }
    // The bridges at different fan speeds: all alike without the fan
    if checked && setup.variable == Variable::BridgeFan {
        match (m.fan, c.profile.layer_fan) {
            (false, _) => return Err(crate::t!("This build has no layer fan (with-fan-layer): vary the bridge flow or speed instead.")),
            (true, false) => return Err(crate::t!("The test profile leaves the layer fan out: take it in (Test profile) to vary the bridge fan.")),
            (true, true) => {}
        }
    }
    // The retraction of the E moves (the test settings), or the firmware's (the time estimate)
    let retracts = match m.uses(Feature::FirmwareRetraction, &c.profile) {
        true => restore.retract.map_or([c.retract, c.retract_speed], |[s, f, _]| [s, f]),
        false => [c.retract, c.retract_speed],
    };
    // Drawn only: a retraction of 0 mm/s would take forever in the time estimate
    let retracts = [retracts[0], retracts[1].max(1.0)];
    let mut w = Writer::new(m, c, retracts);
    w.dry = setup.dry_run && setup.kind.can_dry_run();
    let values = setup.series.values();
    let kind = setup.kind;
    let first_temp = match kind {
        TestKind::Temperature => values[0],
        _ => c.hot_end,
    };
    match validation {
        true => w.comment(format!("Printhor Studio validation: {} ({})", kind.label(), setup.variable.label())),
        false => w.comment(format!("Printhor Studio calibration test: {} ({})", kind.label(), setup.variable.label())),
    }
    let (mut taken, mut left): (Vec<String>, Vec<String>) = (Vec::new(), Vec::new());
    for f in Feature::ALL.into_iter().filter(|f| m.has(*f)) {
        match m.takes(f, &c.profile) {
            true => taken.push(f.label()),
            false => left.push(f.label()),
        }
    }
    if m.fan {
        match c.profile.layer_fan {
            true => taken.push(crate::t!("Layer fan")),
            false => left.push(crate::t!("Layer fan")),
        }
    }
    let labels = |labels: Vec<String>| match labels.is_empty() {
        true => "-".to_string(),
        false => labels.join(", "),
    };
    w.comment(format!("{}: {}; {}: {}", crate::t!("Taken into account"), labels(taken), crate::t!("Left out"), labels(left)));
    if w.dry {
        w.comment(crate::t!("Dry run: no heating, no extrusion. The nozzle passes over the bed at the heights of the results: it must not touch it."));
    }
    w.comment(format!(
        "{}: {} {}",
        setup.variable.label(),
        values.iter().map(|v| gcode_number(*v)).collect::<Vec<_>>().join(", "),
        setup.variable.unit()
    ));
    w.comment(format!(
        "{} {}/{} \u{b0}C, nozzle {} mm, layer {} mm, line {} mm",
        c.material.label(),
        gcode_number(first_temp),
        gcode_number(c.bed),
        gcode_number(c.nozzle),
        gcode_number(c.layer),
        gcode_number(c.width)
    ));
    let prime = start(&mut w, first_temp, kind == TestKind::MaxFlow);
    let results = match kind {
        TestKind::FirstLayer => first_layer(&mut w, &values)?,
        TestKind::Temperature => temperature(&mut w, setup, &values)?,
        TestKind::Flow => flow(&mut w, setup, &values)?,
        TestKind::Ringing => ringing(&mut w, setup, &values, restore, checked)?,
        TestKind::PressureAdvance => pressure_advance(&mut w, setup, &values)?,
        TestKind::Retraction => retraction(&mut w, setup, &values, restore)?,
        TestKind::MaxFlow => max_flow(&mut w, setup, &values)?,
        TestKind::Bridging => bridging(&mut w, setup, &values)?,
    };
    let height = w.top;
    let off = off_commands(m, c);
    let park = park_commands(m, c, height, w.end_retraction());
    end(&mut w, Some(kind), restore, &off);
    let heat_s = match w.dry {
        true => 0.0,
        false => w.heat_s + start_heat_s(m, c, first_temp),
    };
    Ok(Plan { gcode: w.out.gcode, commands: w.out.commands, print_s: w.out.time_s, heat_s, filament_mm: w.filament, height, results, prime, off, park, parts: w.parts })
}

/// The time the heaters take at the [start] (s): the bed, the chamber and the hot-end heat together
/// from the room temperature, each to its target from the start; the slowest one sets it
pub(crate) fn start_heat_s(m: &Machine, c: &Common, hot_end: f64) -> f64 {
    const ROOM: f64 = 25.0;
    let bed = if m.hot_bed { (c.bed - ROOM).max(0.0) / BED_RATE } else { 0.0 };
    let chamber = if m.chamber { (c.chamber - ROOM).max(0.0) / CHAMBER_RATE } else { 0.0 };
    bed.max(chamber).max((hot_end - ROOM).max(0.0) / HOT_END_RATE)
}

/// Sets the heaters to their targets, homes (and levels) while they heat, waits for them, and
/// purges the nozzle along the front edge (PrusaSlicer's intro line)
pub(crate) fn start(w: &mut Writer, hot_end: f64, max_flow: bool) -> [[f64; 2]; 2] {
    let (m, c) = (w.m, w.c);
    // A dry run heats nothing
    let heat_bed = !w.dry && m.hot_bed && c.bed > 0.0;
    let heat_chamber = !w.dry && m.chamber && c.chamber > 0.0;
    // Every target from the start, no preheat: the bed, the chamber and the hot-end heat together
    // while the machine homes and probes; the waits come after the homing
    if heat_bed {
        w.cmd(format!("M140 S{}", gcode_number(c.bed)));
    }
    if heat_chamber {
        w.cmd(format!("M141 S{}", gcode_number(c.chamber)));
    }
    // The extruder that prints: the hot-end the temperatures go to
    if m.extruders > 1 {
        w.cmd(format!("T{}", c.extruder));
    }
    if !w.dry {
        w.cmd(format!("M104 S{}", gcode_number(hot_end)));
    }
    w.cmd("G90");
    w.cmd("M83");
    if m.volumetric {
        match w.uses(Feature::Volumetric) {
            // The E words are volumes: the filament of the tests turns them into lengths
            true => w.cmd(format!("M200 S1 D{}", gcode_number(c.filament))),
            // The E words are filament lengths
            false => w.cmd("M200 S0"),
        }
        if max_flow {
            // No flow limit: the test finds it
            w.cmd("M200 L0");
        }
    }
    // What the profile leaves out, off for the print
    if m.pressure_advance && !w.uses(Feature::PressureAdvance) {
        w.cmd("M900 K0");
    }
    if m.input_shaping && !w.uses(Feature::InputShaping) {
        w.cmd("M593 F0");
    }
    w.cmd("M221 S100");
    w.cmd("G28");
    if heat_bed {
        w.cmd(format!("M190 S{}", gcode_number(c.bed)));
    }
    if heat_chamber {
        w.cmd(format!("M191 S{}", gcode_number(c.chamber)));
    }
    if m.mesh {
        match c.mesh {
            MeshStart::Probe => w.cmd("G29"),
            MeshStart::Stored => w.cmd("M420 S1"),
            MeshStart::Off => {}
        }
    }
    if !w.dry {
        w.cmd(format!("M109 S{}", gcode_number(hot_end)));
    }
    w.fan(0.0);
    // A retraction left by the last print given back
    if m.firmware_retraction && !w.dry {
        w.cmd("G11");
    }
    w.pos = [m.min[0], m.min[1], 10.0];
    w.feed = 0.0;
    // The purge, as PrusaSlicer's intro line: two strokes along the front edge, the same amount of
    // plastic whatever the filament, thick lines (the second one thicker) that bring the flow to a
    // steady pressure. Shorter on a narrow bed (the same amount: thicker, up to a limit). A dry run
    // passes along it too, without extruding (see [Writer::line])
    w.comment("purge (intro line)");
    let scale = ((m.max[0] - m.min[0] - 2.0 * MARGIN) / (PRIME_STROKES[0] + PRIME_STROKES[1])).min(1.0);
    let (x0, y) = (m.min[0] + MARGIN, m.min[1] + PRIME_Y);
    let mut x = x0;
    let mut widest: f64 = 0.0;
    w.z(2.0);
    w.travel(x0, y);
    w.z(PRIME_HEIGHT);
    for (k, (stroke, filament)) in PRIME_STROKES.into_iter().zip(PRIME_FILAMENT).enumerate() {
        let length = stroke * scale;
        // The first stroke also gives back the end retraction of the last print (a thicker line
        // after a print that did not retract so)
        let given_back = match k {
            0 => end_retract_mm(c) * PI * c.filament * c.filament / 4.0,
            _ => 0.0,
        };
        let volume = filament * PI * 1.75 * 1.75 / 4.0 + given_back;
        let width = line_width(volume / length, PRIME_HEIGHT).min(c.nozzle * 10.0);
        widest = widest.max(width);
        x += length;
        w.line(x, y, width, PRIME_HEIGHT, PRIME_SPEED, 1.0);
    }
    w.top = 0.0;
    let prime = [[x0, y - widest / 2.0], [x, y + widest / 2.0]];
    w.parts.push(block(prime[0], prime[1], [0.0, PRIME_HEIGHT], None));
    prime
}

/// The width of a line of `height` whose cross-section is `area` (the inverse of [line_area])
fn line_width(area: f64, height: f64) -> f64 {
    let round = PI * height * height / 4.0;
    match area > round {
        true => (area - round) / height + height,
        false => (4.0 * area / PI).sqrt(),
    }
}

/// Lifts, presents the bed, turns everything off (`off`) and restores what the test (`kind`: one
/// of the calibration tests, `None` for another print) changed
pub(crate) fn end(w: &mut Writer, kind: Option<TestKind>, restore: &Restore, off: &[String]) {
    let (m, c) = (w.m, w.c);
    w.comment("end");
    w.retract();
    // The filament out of the melt zone: it does not drip while the hot-end cools down
    w.end_retract();
    w.z((w.top + 10.0).min(m.max[2] - m.min[2]));
    let f = w.f(c.travel);
    w.cmd(format!("G0 X{} Y{}{f}", gcode_number(m.min[0] + MARGIN), gcode_number(m.max[1] - MARGIN)));
    for command in off {
        w.cmd(command);
    }
    w.cmd("M84");
    w.comment("restore");
    if m.pressure_advance
        && (kind == Some(TestKind::PressureAdvance) || !w.uses(Feature::PressureAdvance))
        && let Some(k) = restore.pa_k
    {
        w.cmd(format!("M900 K{}", gcode_number(k)));
    }
    if m.input_shaping
        && !w.uses(Feature::InputShaping)
        && let Some(shapers) = restore.shapers
    {
        for (axis, s) in shapers.iter().enumerate() {
            w.cmd(shaper_command(axis, s));
        }
    }
    if kind == Some(TestKind::Retraction)
        && w.uses(Feature::FirmwareRetraction)
        && let Some([s, f, z]) = restore.retract
    {
        w.cmd(format!("M207 S{} F{} Z{}", gcode_number(s), gcode_number(f * 60.0), gcode_number(z)));
    }
    if kind == Some(TestKind::Ringing) {
        if let Some(dv) = restore.corner {
            w.cmd(format!("M205 X{}", gcode_number(dv)));
        }
        w.cmd(format!("M220 S{}", gcode_number(restore.feed_rate.unwrap_or(100.0).round())));
    }
    w.cmd(format!("M221 S{}", gcode_number(restore.flow.unwrap_or(100.0).round())));
    if m.volumetric {
        let mut command = format!("M200 S{}", restore.volumetric.unwrap_or(false) as u8);
        if w.uses(Feature::Volumetric)
            && let Some(d) = restore.filament.filter(|d| *d > 0.0)
        {
            command.push_str(&format!(" D{}", gcode_number(d)));
        }
        if kind == Some(TestKind::MaxFlow) {
            command.push_str(&format!(" L{}", gcode_number(restore.flow_limit.unwrap_or(0.0))));
        }
        w.cmd(command);
    }
}

/// The tab that marks the first result: a small square in front of it, on the first layer
pub(crate) fn tab(w: &mut Writer, result: [f64; 2]) {
    let c = w.c;
    let lo = [result[0], result[1] - TAB - 2.0];
    let hi = [lo[0] + TAB, lo[1] + TAB];
    w.concentric(lo, hi, c.width, c.layer, c.first_layer_speed, 1.0);
    w.parts.push(block(lo, hi, [0.0, c.layer], None));
}

pub(crate) fn results(values: &[f64], corners: &[[f64; 2]], size: [f64; 2]) -> Vec<TestResult> {
    values
        .iter()
        .zip(corners)
        .enumerate()
        .map(|(index, (value, lo))| TestResult { index, value: *value, min: *lo, max: [lo[0] + size[0], lo[1] + size[1]], z: None })
        .collect()
}

fn first_layer(w: &mut Writer, values: &[f64]) -> Result<Vec<TestResult>, String> {
    let c = w.c;
    let size = [20.0, 20.0];
    let corners = grid(w.m, values.len(), size, [6.0, 6.0])?;
    w.layer(0, c.layer);
    tab(w, corners[0]);
    for (i, (lo, dz)) in corners.iter().zip(values).enumerate() {
        let z = (c.layer + dz).max(0.05);
        w.comment(format!("result {}: Z offset {}", i + 1, gcode_number(*dz)));
        w.retract();
        w.z(c.layer.max(z) + 0.4);
        w.travel(lo[0] + c.width / 2.0, lo[1] + c.width / 2.0);
        w.z(z);
        let hi = [lo[0] + size[0], lo[1] + size[1]];
        w.concentric(*lo, hi, c.width, z, c.first_layer_speed, 1.0);
        w.parts.push(block(*lo, hi, [0.0, z], Some(i)));
    }
    Ok(results(values, &corners, size))
}

fn temperature(w: &mut Writer, setup: &TestSetup, values: &[f64]) -> Result<Vec<TestResult>, String> {
    let c = w.c;
    let size = [30.0, 12.0];
    let corners = grid(w.m, 1, size, [0.0, 0.0])?;
    let lo = corners[0];
    let hi = [lo[0] + size[0], lo[1] + size[1]];
    let segment = setup.layers;
    let mut layer = 0;
    let mut previous = values[0];
    for (s, t) in values.iter().enumerate() {
        if s > 0 {
            w.comment(format!("segment {}: {} \u{b0}C", s + 1, gcode_number(*t)));
            // Waits beside the tower, not over it
            w.retract();
            w.travel(hi[0] + 5.0, lo[1]);
            w.cmd(format!("M109 R{}", gcode_number(*t)));
            w.heat_s += (t - previous).abs() / SEGMENT_RATE;
            previous = *t;
        } else {
            w.comment(format!("segment 1: {} \u{b0}C", gcode_number(*t)));
        }
        for k in 0..segment {
            let z = c.layer * (layer + 1) as f64;
            w.layer(layer, z);
            if layer == 0 {
                tab(w, lo);
            }
            let speed = if layer == 0 { c.first_layer_speed } else { c.speed };
            match layer == 0 {
                // The floor
                true => w.solid(lo, hi, true, c.width, c.layer, speed),
                false if k + 1 < segment => {
                    // Two walls
                    for p in 0..2 {
                        let inset = c.width * (0.5 + p as f64);
                        w.rect([lo[0] + inset, lo[1] + inset], [hi[0] - inset, hi[1] - inset], c.width, c.layer, speed, 1.0);
                    }
                }
                // The lid: bridged across the box, between its walls
                false => {
                    let inset = c.width * 0.5;
                    w.rect([lo[0] + inset, lo[1] + inset], [hi[0] - inset, hi[1] - inset], c.width, c.layer, speed, 1.0);
                    w.solid(lo, hi, false, c.width, c.layer, speed.min(25.0));
                }
            }
            layer += 1;
        }
    }
    // A result per segment, from the bottom
    let height = c.layer * segment as f64;
    for i in 0..values.len() {
        w.parts.push(block(lo, hi, [height * i as f64, height * (i + 1) as f64], Some(i)));
    }
    Ok(values
        .iter()
        .enumerate()
        .map(|(index, value)| TestResult { index, value: *value, min: lo, max: hi, z: Some([height * index as f64, height * (index + 1) as f64]) })
        .collect())
}

fn flow(w: &mut Writer, setup: &TestSetup, values: &[f64]) -> Result<Vec<TestResult>, String> {
    let c = w.c;
    let size = [15.0, 15.0];
    let corners = grid(w.m, values.len(), size, [5.0, 5.0])?;
    for layer in 0..setup.layers {
        w.layer(layer, c.layer * (layer + 1) as f64);
        if layer == 0 {
            tab(w, corners[0]);
        }
        let speed = if layer == 0 { c.first_layer_speed } else { c.speed };
        for (i, (lo, percent)) in corners.iter().zip(values).enumerate() {
            w.comment(format!("result {}: flow {}%", i + 1, gcode_number(*percent)));
            // Applied from the moves planned after it (printhor), whatever is queued
            w.cmd(format!("M221 S{}", gcode_number(percent.round())));
            w.solid(*lo, [lo[0] + size[0], lo[1] + size[1]], layer % 2 == 0, c.width, c.layer, speed);
        }
    }
    let top = c.layer * setup.layers as f64;
    for (i, lo) in corners.iter().enumerate() {
        w.parts.push(block(*lo, [lo[0] + size[0], lo[1] + size[1]], [0.0, top], Some(i)));
    }
    Ok(results(values, &corners, size))
}

/// The largest bend of a wall of the ringing test (degrees): more is a corner, which the motion
/// slows down for
const RINGING_MAX_BEND: f64 = 25.0;
/// The distance between the walls of the ringing test (mm)
const RINGING_GAP: f64 = 8.0;
/// How long a wall of the ringing test shows the ringing at its speed (s): six periods of the
/// slowest frame (20 Hz), where the ripples fade
const RINGING_TIME: f64 = 0.3;
const RINGING_STRAIGHT: f64 = 25.0;

/// The distance to reach `speed` from a stop (mm) at `accel` and `jerk` (a jerk-limited S-curve)
fn reach_mm(speed: f64, accel: f64, jerk: f64) -> f64 {
    let time = match speed >= accel * accel / jerk {
        true => speed / accel + accel / jerk,
        // The acceleration does not get to its limit
        false => 2.0 * (speed / jerk).sqrt(),
    };
    speed * time / 2.0
}

/// A path moved `d` to its left (mm), its corners mitered
fn offset_left(path: &[[f64; 2]], d: f64) -> Vec<[f64; 2]> {
    let normals: Vec<[f64; 2]> = path
        .windows(2)
        .map(|p| {
            let (x, y) = (p[1][0] - p[0][0], p[1][1] - p[0][1]);
            let l = x.hypot(y).max(1e-9);
            [-y / l, x / l]
        })
        .collect();
    (0..path.len())
        .map(|i| {
            let (a, b) = (normals[i.saturating_sub(1)], normals[i.min(normals.len() - 1)]);
            let k = d / (1.0 + a[0] * b[0] + a[1] * b[1]);
            [path[i][0] + k * (a[0] + b[0]), path[i][1] + k * (a[1] + b[1])]
        })
        .collect()
}

/// L-shaped walls, one inside the other (the first one outside, at the front right), each at its
/// speed. Each side runs up to the speed at a slight angle, bends once into its axis and goes on
/// straight. The bend changes the speed across the axis at once (no ramp: the junctions allow it,
/// `M205 X`), which makes the frame ring at its frequency, and the straight wall records it. An
/// acceleration would not: its jerk is limited. The angle is the one of the kick
/// ([TestSetup::speed]) at the fastest wall, the same for all of them (they stay parallel)
fn ringing(w: &mut Writer, setup: &TestSetup, values: &[f64], restore: &Restore, checked: bool) -> Result<Vec<TestResult>, String> {
    let c = w.c;
    let fastest = values.iter().copied().fold(0.0, f64::max);
    let kick = setup.speed;
    if checked {
        if !w.m.chaining {
            return Err(crate::t!("This build lacks with-motion-chaining: the head stops at every corner, and nothing makes the frame ring. Add it in Tools & features, then build and flash again."));
        }
        if let Some([x, y]) = restore.max_speed
            && fastest > x.min(y) + 1e-9
        {
            return Err(crate::t!("The fastest wall ({speed} mm/s) is over the max speed of X or Y ({max} mm/s, M203): the ripples would not be where the speed says. Take the speeds down.", speed = gcode_number(fastest), max = gcode_number(x.min(y))));
        }
        let flow = fastest * line_area(c.width, c.layer);
        if let Some(limit) = restore.flow_limit.filter(|l| w.m.volumetric && *l > 0.0 && flow > *l) {
            return Err(crate::t!("The fastest wall needs {flow} mm\u{b3}/s, over the flow limit of the board ({limit} mm\u{b3}/s, M200 L), which would slow it down. Take the speeds down.", flow = gcode_number((flow * 10.0).round() / 10.0), limit = gcode_number(limit)));
        }
    }
    // The kick is the change of the velocity at the bend: 2 v sin(angle / 2)
    let half = kick / (2.0 * fastest.max(1.0));
    let most = (RINGING_MAX_BEND / 2.0).to_radians().sin();
    if half > most {
        return Err(crate::t!("A kick of {kick} mm/s bends a wall of {speed} mm/s too much: up to {max} mm/s, or faster walls.", kick = gcode_number(kick), speed = gcode_number(fastest), max = gcode_number((2.0 * most * fastest).floor())));
    }
    let (sin, cos) = (2.0 * half.asin()).sin_cos();
    // The run up to the speed, and some more for the ringing of the start to fade; as much to brake
    let positive = |v: Option<f64>| v.filter(|v| *v > 0.0);
    let slowest = |v: Option<[f64; 2]>| positive(v.map(|[x, y]| x.min(y)));
    let accel = slowest(restore.max_accel).unwrap_or(w.m.accel).min(positive(restore.print_accel).unwrap_or(f64::INFINITY));
    let reach = reach_mm(fastest, accel, slowest(restore.max_jerk).unwrap_or(f64::INFINITY));
    let run = (reach + 0.1 * fastest).max(12.0);
    let straight = (RINGING_TIME * fastest).max(RINGING_STRAIGHT) + reach;
    let edge = c.width / 2.0;
    // The outside line of a wall: the side along X, the corner, the side along Y
    let outside = |lo: [f64; 2]| {
        let y = lo[1] + edge;
        let a = [lo[0] + edge, y + run * sin];
        let bend = [a[0] + run * cos, y];
        let corner = [bend[0] + straight, y];
        let bend_y = [corner[0] + run * sin, y + run * cos];
        [a, bend, corner, bend_y, [bend_y[0], bend_y[1] + straight]]
    };
    let end = outside([0.0, 0.0])[4];
    let size = [end[0] + edge, end[1] + edge];
    let spread = RINGING_GAP * (values.len() - 1) as f64;
    let lo = grid(w.m, 1, [size[0] + spread, size[1] + spread], [0.0, 0.0])?[0];
    let corners: Vec<[f64; 2]> = (0..values.len())
        .map(|i| {
            let d = RINGING_GAP * i as f64;
            [lo[0] + spread - d, lo[1] + d]
        })
        .collect();
    // The bends at their speed (a bit of margin for the rounding), no feed rate override
    w.cmd(format!("M205 X{}", gcode_number((kick * 11.0).ceil() / 10.0)));
    w.cmd("M220 S100");
    for layer in 0..setup.layers {
        w.layer(layer, c.layer * (layer + 1) as f64);
        if layer == 0 {
            tab(w, corners[0]);
        }
        for (i, (lo, v)) in corners.iter().zip(values).enumerate() {
            w.comment(format!("result {}: {} mm/s", i + 1, gcode_number(*v)));
            // From the inside, back and forth: the outside line, the one to look at, the last one
            // and always the same way. One more line on the bed
            for n in (0..if layer == 0 { 3 } else { 2 }).rev() {
                let mut path = offset_left(&outside(*lo), c.width * n as f64);
                if n % 2 == 1 {
                    path.reverse();
                }
                let speed = match (layer, n) {
                    (0, _) => c.first_layer_speed,
                    (_, 0) => *v,
                    _ => c.speed,
                };
                w.travel(path[0][0], path[0][1]);
                for [x, y] in &path[1..] {
                    w.line(*x, *y, c.width, c.layer, speed, 1.0);
                }
            }
        }
    }
    let top = c.layer * setup.layers as f64;
    for (i, lo) in corners.iter().enumerate() {
        w.parts.push(Part::Wall { points: offset_left(&outside(*lo), edge), z: [0.0, top], result: Some(i) });
    }
    Ok(results(values, &corners, size))
}

/// The ripples counted on a straight wall of the ringing test: `count` of them (from a crest to
/// another) in `mm`. 0: not measured
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Ripples {
    pub count: f64,
    pub mm: f64,
}

/// What is measured on the ringing test: the wall looked at (its speed, mm/s), the ripples of each
/// axis, and the type of the shaper (`M593 T`, `None`: the one the machine has)
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct RingingMeasure {
    pub speed: f64,
    /// The ringing of X (on the side along Y) and of Y (on the side along X)
    pub ripples: [Ripples; 2],
    pub kind: Option<u8>,
}

/// The frequencies a frame rings at (Hz): from what `M593` takes to a stiff, light one
pub const RINGING_FREQUENCIES: (f64, f64) = (20.0, 150.0);
/// The type of a shaper without one of the machine (`M593 T`: ZVD) and its damping, the defaults
/// of printhor
const SHAPER_KIND: u8 = 3;
const SHAPER_DAMPING: f64 = 0.15;

/// The resonance of an axis from the ripples on a wall printed at `speed` mm/s (Hz, to the tenth):
/// the ripples come at the damped frequency, `speed · count / mm`, the shaper takes the natural one.
/// `None`: not measured
pub fn ringing_frequency(speed: f64, ripples: Ripples, damping: f64) -> Result<Option<f64>, String> {
    if !(ripples.count > 0.0 && ripples.mm > 0.0 && speed > 0.0) {
        return Ok(None);
    }
    let f = speed * ripples.count / ripples.mm / (1.0 - damping * damping).max(0.01).sqrt();
    let f = (f * 10.0).round() / 10.0;
    let (lo, hi) = RINGING_FREQUENCIES;
    match (lo..=hi).contains(&f) {
        true => Ok(Some(f)),
        false => Err(crate::t!(
            "{count} ripples in {mm} mm at {speed} mm/s are {f} Hz: a frame rings between {lo} and {hi} Hz. Count and measure them again.",
            count = gcode_number(ripples.count),
            mm = gcode_number(ripples.mm),
            speed = gcode_number(speed),
            f = gcode_number(f),
            lo = gcode_number(lo),
            hi = gcode_number(hi)
        )),
    }
}

/// The shapers a measurement of the ringing asks for (X, Y; `None`: not measured): the frequency
/// measured, the damping of the machine (`restore`) and the type chosen, else the machine's
pub fn ringing_shapers(measure: &RingingMeasure, restore: &Restore) -> Result<[Option<Shaper>; 2], String> {
    let mut out = [None; 2];
    for (k, shaper) in out.iter_mut().enumerate() {
        let now = restore.shapers.map(|s| s[k]);
        let damping = now.map_or(SHAPER_DAMPING, |s| s.damping);
        let kind = measure.kind.or(now.map(|s| s.kind)).unwrap_or(SHAPER_KIND);
        *shaper = ringing_frequency(measure.speed, measure.ripples[k], damping)?.map(|frequency| Shaper { frequency, damping, kind });
    }
    Ok(out)
}

/// What the ringing test says (`None`: nothing measured yet): the shapers of the axes measured on
/// the board, when its firmware has the input shaping (`board`: its settings, when read; else as the
/// configuration), and in the configuration, which gets the feature if it lacks it
pub fn ringing_outcome(m: &Machine, measure: &RingingMeasure, restore: &Restore, board: Option<&Restore>) -> Result<Option<Outcome>, String> {
    let shapers = ringing_shapers(measure, restore)?;
    let measured: Vec<(usize, Shaper)> = shapers.into_iter().enumerate().filter_map(|(k, s)| Some((k, s?))).collect();
    let Some((_, first)) = measured.first().copied() else { return Ok(None) };
    let on_board = board.map_or(m.input_shaping, |b| b.has(Feature::InputShaping));
    let mut commands: Vec<String> = Vec::new();
    if on_board {
        commands.extend(measured.iter().map(|(k, s)| shaper_command(*k, s)));
        commands.push("M500".to_string());
    }
    let mut values: Vec<(&'static str, f64)> = Vec::new();
    for (k, s) in &measured {
        values.push((["DEFAULT_INPUT_SHAPING_FREQ_X", "DEFAULT_INPUT_SHAPING_FREQ_Y"][*k], s.frequency));
        values.push((["DEFAULT_INPUT_SHAPING_DAMPING_X", "DEFAULT_INPUT_SHAPING_DAMPING_Y"][*k], s.damping));
    }
    values.push(("DEFAULT_INPUT_SHAPING_TYPE", f64::from(first.kind)));
    let (config, slicer) = match (m.input_shaping, on_board) {
        (true, true) => (ConfigChange::Scalars(values), crate::t!("Nothing in the slicer: printhor applies it. Then print the validation: the ripples must be gone, or much fainter.")),
        (true, false) => (ConfigChange::Scalars(values), crate::t!("The firmware of the board has no input shaping yet: set it in the configuration, build and flash.")),
        (false, true) => (ConfigChange::Feature(Feature::InputShaping.cargo(), values), crate::t!("The board has input shaping, the configuration does not: add it there too, or the next build loses it.")),
        (false, false) if board.is_none() => (
            ConfigChange::Feature(Feature::InputShaping.cargo(), values),
            crate::t!("The configuration has no input shaping (with-input-shaping): add it with these values, then build and flash. If the firmware of the board has it already, read the board's settings (test profile) to apply this on it now. The measurement is kept here meanwhile."),
        ),
        (false, false) => (
            ConfigChange::Feature(Feature::InputShaping.cargo(), values),
            crate::t!("This firmware has no input shaping (with-input-shaping), so this cannot be applied on the board yet. Add it to the configuration with these values, then build and flash. The measurement is kept here meanwhile."),
        ),
    };
    Ok(Some(Outcome { commands, config: Some(config), slicer }))
}

/// The command that sets the shaper of an axis (0: X, 1: Y)
fn shaper_command(axis: usize, s: &Shaper) -> String {
    format!("M593 {} F{} D{} T{}", ["X", "Y"][axis], gcode_number(s.frequency), gcode_number(s.damping), s.kind)
}

/// The stop at the tip of each chevron of the pressure advance test
pub const PA_TIP_STOP: &str = "G4 P0";

fn pressure_advance(w: &mut Writer, setup: &TestSetup, values: &[f64]) -> Result<Vec<TestResult>, String> {
    let c = w.c;
    // A V of legs `a` mm (a right angle), three nested lines
    let a = 15.0;
    let lines = 3;
    let size = [a + (lines as f64 + 0.5) * c.width, 2.0 * a];
    let corners = grid(w.m, values.len(), size, [3.0, 4.0])?;
    for layer in 0..setup.layers {
        w.layer(layer, c.layer * (layer + 1) as f64);
        if layer == 0 {
            tab(w, corners[0]);
        }
        let speed = if layer == 0 { c.first_layer_speed } else { setup.speed };
        for (i, (lo, k)) in corners.iter().zip(values).enumerate() {
            w.comment(format!("result {}: K {}", i + 1, gcode_number(*k)));
            // Synchronized with the motion: the lines planned after it take it
            w.cmd(format!("M900 K{}", gcode_number(*k)));
            for n in 0..lines {
                let x = lo[0] + c.width * (0.5 + n as f64);
                w.travel(x, lo[1]);
                w.line(x + a, lo[1] + a, c.width, c.layer, speed, 1.0);
                // A stop at the tip, where the speed changes: a dwell is a chain boundary (the
                // moves around it are not chained), of no time (no ooze). The head decelerates to
                // a stop and accelerates from it: the whole change of pressure, where the factor
                // shows (a corner slows it only to its junction speed)
                w.cmd(PA_TIP_STOP);
                w.line(x, lo[1] + 2.0 * a, c.width, c.layer, speed, 1.0);
            }
        }
    }
    let top = c.layer * setup.layers as f64;
    for (i, lo) in corners.iter().enumerate() {
        let x = lo[0] + c.width * (0.5 + (lines / 2) as f64);
        w.parts.push(Part::Wall { points: vec![[x, lo[1]], [x + a, lo[1] + a], [x, lo[1] + 2.0 * a]], z: [0.0, top], result: Some(i) });
    }
    Ok(results(values, &corners, size))
}

fn retraction(w: &mut Writer, setup: &TestSetup, values: &[f64], restore: &Restore) -> Result<Vec<TestResult>, String> {
    let c = w.c;
    let pillar = 4.0;
    let span = 20.0;
    let size = [2.0 * pillar + span, pillar];
    let corners = grid(w.m, values.len(), size, [8.0, 8.0])?;
    let firmware = w.uses(Feature::FirmwareRetraction);
    // The one of the result held: the firmware's (the board's M207) or the test settings'
    let [length, speed] = match firmware {
        true => restore.retract.map_or([c.retract, c.retract_speed], |[s, f, _]| [s, f]),
        false => [c.retract, c.retract_speed],
    };
    for layer in 0..setup.layers {
        w.layer(layer, c.layer * (layer + 1) as f64);
        if layer == 0 {
            tab(w, corners[0]);
        }
        let print = if layer == 0 { c.first_layer_speed } else { c.speed };
        for (i, (lo, v)) in corners.iter().zip(values).enumerate() {
            let (s, f) = match setup.variable {
                Variable::RetractSpeed => (setup.held.unwrap_or(length), *v),
                _ => (*v, setup.held.unwrap_or(speed)),
            };
            w.comment(format!("result {}: {} {}", i + 1, setup.variable.label(), gcode_number(*v)));
            // The retraction of the travel between its pillars (the strings to look at): the
            // firmware's, whose recover gives back what its retraction took, whatever M207 says by
            // then; or the E moves, as a slicer's
            if firmware {
                w.cmd(format!("M207 S{} F{}", gcode_number(s), gcode_number(f * 60.0)));
            }
            w.retraction = [s, f];
            for x in [lo[0], lo[0] + pillar + span] {
                // Two walls: a pillar
                for p in 0..2 {
                    let inset = c.width * (0.5 + p as f64);
                    w.rect([x + inset, lo[1] + inset], [x + pillar - inset, lo[1] + pillar - inset], c.width, c.layer, print, 1.0);
                }
            }
        }
    }
    let top = c.layer * setup.layers as f64;
    for (i, lo) in corners.iter().enumerate() {
        for x in [lo[0], lo[0] + pillar + span] {
            w.parts.push(block([x, lo[1]], [x + pillar, lo[1] + pillar], [0.0, top], Some(i)));
        }
    }
    Ok(results(values, &corners, size))
}

fn max_flow(w: &mut Writer, setup: &TestSetup, values: &[f64]) -> Result<Vec<TestResult>, String> {
    let c = w.c;
    let width = c.nozzle * 1.5;
    let height = (c.nozzle * 0.75).min(0.3).max(c.layer);
    let lines = 3;
    let size = [50.0, width * lines as f64];
    let corners = grid(w.m, values.len(), size, [6.0, 5.0])?;
    // A base layer, then the layers at the flow
    for layer in 0..=setup.layers {
        let z = if layer == 0 { c.layer } else { c.layer + height * layer as f64 };
        w.layer(layer, z);
        if layer == 0 {
            tab(w, corners[0]);
        }
        for (i, (lo, q)) in corners.iter().zip(values).enumerate() {
            let (h, speed) = match layer {
                0 => (c.layer, c.first_layer_speed),
                _ => (height, q / line_area(width, height)),
            };
            if layer > 0 {
                w.comment(format!("result {}: {} mm3/s, {} mm/s", i + 1, gcode_number(*q), gcode_number(speed)));
            }
            w.travel(lo[0], lo[1] + width / 2.0);
            for n in 0..lines {
                let y = lo[1] + width * (0.5 + n as f64);
                if n > 0 {
                    w.line(w.pos[0], y, width, h, speed, 1.0);
                }
                let x = if n % 2 == 0 { lo[0] + size[0] } else { lo[0] };
                w.line(x, y, width, h, speed, 1.0);
            }
        }
    }
    let top = c.layer + height * setup.layers as f64;
    for (i, lo) in corners.iter().enumerate() {
        w.parts.push(block(*lo, [lo[0] + size[0], lo[1] + size[1]], [0.0, top], Some(i)));
    }
    Ok(results(values, &corners, size))
}

fn bridging(w: &mut Writer, setup: &TestSetup, values: &[f64]) -> Result<Vec<TestResult>, String> {
    let c = w.c;
    let support = [4.0, 6.0];
    let span = 25.0;
    let size = [2.0 * support[0] + span, support[1]];
    let corners = grid(w.m, values.len(), size, [6.0, 8.0])?;
    for layer in 0..setup.layers {
        w.layer(layer, c.layer * (layer + 1) as f64);
        if layer == 0 {
            tab(w, corners[0]);
        }
        let speed = if layer == 0 { c.first_layer_speed } else { c.speed };
        for lo in &corners {
            for x in [lo[0], lo[0] + support[0] + span] {
                w.solid([x, lo[1]], [x + support[0], lo[1] + support[1]], layer % 2 == 0, c.width, c.layer, speed);
            }
        }
    }
    // The bridges: lines along X from one support to the other
    let z = c.layer * (setup.layers + 1) as f64;
    w.layer(setup.layers, z);
    for (i, (lo, v)) in corners.iter().zip(values).enumerate() {
        let (flow, speed, fan) = match setup.variable {
            Variable::BridgeSpeed => (1.0, *v, 100.0),
            Variable::BridgeFan => (1.0, setup.speed, *v),
            _ => (v / 100.0, setup.speed, 100.0),
        };
        w.comment(format!("result {}: {} {}", i + 1, setup.variable.label(), gcode_number(*v)));
        w.fan(fan);
        let (x0, x1) = (lo[0] + 1.0, lo[0] + size[0] - 1.0);
        let n = ((support[1] - c.width) / c.width).floor() as usize + 1;
        for k in 0..n {
            let y = lo[1] + c.width * (0.5 + k as f64);
            let (from, to) = if k % 2 == 0 { (x0, x1) } else { (x1, x0) };
            match k == 0 {
                true => w.travel(from, y),
                false => w.line(from, y, c.width, c.layer, speed, flow),
            }
            w.line(to, y, c.width, c.layer, speed, flow);
        }
    }
    w.fan(c.fan);
    let top = c.layer * setup.layers as f64;
    for (i, lo) in corners.iter().enumerate() {
        for x in [lo[0], lo[0] + support[0] + span] {
            w.parts.push(block([x, lo[1]], [x + support[0], lo[1] + support[1]], [0.0, top], Some(i)));
        }
        w.parts.push(block([lo[0] + 1.0, lo[1]], [lo[0] + size[0] - 1.0, lo[1] + support[1]], [top, z], Some(i)));
    }
    Ok(results(values, &corners, size))
}

/// Where a validation takes the value it prints from, when it is a setting of the firmware
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Source {
    /// The board's settings (`M503`)
    Board,
    /// The configuration: the build defaults, the firmware of the next build
    Configuration,
}

impl Source {
    pub fn id(&self) -> &'static str {
        match self {
            Source::Board => "board",
            Source::Configuration => "configuration",
        }
    }

    pub fn from_id(id: &str) -> Option<Source> {
        [Source::Board, Source::Configuration].into_iter().find(|s| s.id() == id)
    }

    pub fn label(&self) -> String {
        match self {
            Source::Board => crate::t!("The board's (M503)"),
            Source::Configuration => crate::t!("The configuration's"),
        }
    }
}

/// The value a validation prints, and where it comes from
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Current {
    pub value: f64,
    /// The other variable of the retraction ([TestSetup::held])
    pub held: Option<f64>,
    /// `None`: the test settings (not a setting of the firmware)
    pub source: Option<Source>,
}

/// Where the value of the validation of a test can come from: the board, the configuration, both
/// (the first one by default), or neither (the test settings: the temperature of the material, the
/// retraction without the firmware's, the bridges)
pub fn sources(m: &Machine, c: &Common, setup: &TestSetup) -> &'static [Source] {
    const BOTH: &[Source] = &[Source::Board, Source::Configuration];
    match setup.variable {
        Variable::ZOffset | Variable::FlowPercent | Variable::PaK => BOTH,
        Variable::RetractLength | Variable::RetractSpeed if m.uses(Feature::FirmwareRetraction, &c.profile) => BOTH,
        // Not in the configuration: set on the board (`M200 L`, applied from the test's outcome)
        Variable::VolumetricFlow => &[Source::Board],
        _ => &[],
    }
}

/// The current value of what a test calibrates, the one its validation prints: from `source` when
/// it is a setting of the firmware ([sources]), the board's (`board`: [Restore::board], `None` when
/// not read) or the configuration's (`config`: [Restore::of]); else from the test settings. An
/// error when there is nothing to see in a single result (a factor or a length of 0) or the
/// setting is not known
pub fn current(m: &Machine, c: &Common, setup: &TestSetup, source: Source, config: &Restore, board: Option<&Restore>) -> Result<Current, String> {
    let sources = sources(m, c, setup);
    let source = match sources.contains(&source) {
        true => Some(source),
        false => sources.first().copied(),
    };
    let read_first = || crate::t!("Read the board's settings first (Test profile), or take the configuration's.");
    let board_or_read = || board.ok_or_else(read_first);
    // The settings of the source, `None`: the test settings
    let settings = || -> Result<Option<&Restore>, String> {
        match source {
            Some(Source::Board) => board_or_read().map(Some),
            Some(Source::Configuration) => Ok(Some(config)),
            None => Ok(None),
        }
    };
    let unknown = || crate::t!("The board does not report this setting: its firmware lacks the feature. Build and flash this configuration.");
    let (value, held) = match setup.variable {
        // The patch prints at the Z offset of the source over the board's: 0 for the board's own
        Variable::ZOffset => match source {
            Some(Source::Configuration) => {
                let board = board_or_read()?;
                let value = match m.probe {
                    // `outcome`: the probe offset becomes the board's plus the value
                    true => config.probe_z.ok_or_else(unknown)? - board.probe_z.ok_or_else(unknown)?,
                    // `outcome`: the home offset becomes the board's minus the value
                    false => board.home_z.ok_or_else(unknown)? - config.home_z.ok_or_else(unknown)?,
                };
                ((value * 1e4).round() / 1e4 + 0.0, None)
            }
            _ => (0.0, None),
        },
        Variable::Temperature => (c.hot_end, None),
        Variable::FlowPercent => (settings()?.and_then(|s| s.flow).unwrap_or(100.0), None),
        // The fastest wall: the strongest kick, the ripples farthest apart
        Variable::WallSpeed => (setup.series.values().into_iter().fold(setup.series.start, f64::max), None),
        Variable::PaK => (settings()?.and_then(|s| s.pa_k).ok_or_else(unknown)?, None),
        Variable::RetractLength | Variable::RetractSpeed => {
            let [s, f] = match settings()? {
                Some(r) => r.retract.map(|[s, f, _]| [s, f]).ok_or_else(unknown)?,
                None => [c.retract, c.retract_speed],
            };
            match setup.variable {
                Variable::RetractSpeed => (f, Some(s)),
                _ => (s, Some(f)),
            }
        }
        Variable::VolumetricFlow => (settings()?.and_then(|s| s.flow_limit).ok_or_else(unknown)?, None),
        Variable::BridgeFlow | Variable::BridgeFan => (100.0, None),
        Variable::BridgeSpeed => (setup.speed, None),
    };
    // Something to see in a single result
    let length = match setup.variable {
        Variable::RetractLength => Some(value),
        Variable::RetractSpeed => held,
        _ => None,
    };
    match setup.variable {
        Variable::WallSpeed if board.and_then(|b| b.shapers).is_some_and(|s| !s.iter().any(Shaper::is_on)) => {
            Err(crate::t!("Input shaping is off on the board (M593 F0): print the calibration, apply what it says, then validate it."))
        }
        Variable::PaK if value <= 0.0 => Err(crate::t!("Pressure advance is off (K0): a single result would show nothing. Calibrate it (Print the calibration), or take the other source.")),
        Variable::VolumetricFlow if value <= 0.0 => Err(crate::t!("The board has no flow limit (M200 L0): calibrate the maximum flow, apply the best result, then validate it.")),
        _ if length.is_some_and(|l| l <= 0.0) => Err(crate::t!("No retraction (0 mm): a single result would show nothing. Set a retraction length first.")),
        _ => Ok(Current { value, held, source }),
    }
}

/// The machine and the test settings of a print on the board, from its settings (`board`:
/// [Restore::board]): the features of the configuration the firmware of the board lacks are not
/// used (no command of theirs is sent: the board would refuse it, and the print would stop there);
/// the ones only the board has are left out, as the configuration lacks them: turned off for the
/// print and restored after it (its volumetric E words would be read as filament lengths)
pub fn on_board(m: &Machine, c: &Common, board: &Restore) -> (Machine, Common) {
    let (mut m, mut c) = (m.clone(), c.clone());
    for f in Feature::ALL {
        let (configured, on_board) = (m.has(f), board.has(f));
        if !configured && on_board {
            c.profile.set(f, false);
        }
        match f {
            Feature::PressureAdvance => m.pressure_advance = on_board,
            Feature::Volumetric => m.volumetric = on_board,
            Feature::FirmwareRetraction => m.firmware_retraction = on_board,
            Feature::InputShaping => m.input_shaping = on_board,
        }
    }
    (m, c)
}

/// What the board's firmware says about a print of a test (see [check_board])
#[derive(Clone, Debug, Default, PartialEq)]
pub struct BoardCheck {
    /// Why it is not printed: the firmware lacks a feature the test needs or the profile takes
    pub errors: Vec<String>,
    /// What does not print as the profile says (a feature off on the board), or differs from the
    /// configuration
    pub warnings: Vec<String>,
}

/// Checks the firmware of the board for a print of a test (its calibration, or its validation),
/// from its settings (`board`: [Restore::board]): it must have the features the test needs and
/// the profile takes, as the configuration (`m`) has them. What the profile takes but the board has
/// off (a factor of 0...), or the board has but the configuration lacks, is a warning
pub fn check_board(m: &Machine, c: &Common, kind: TestKind, validation: bool, board: &Restore) -> BoardCheck {
    let c = &profiled(c, kind, validation);
    let mut check = BoardCheck::default();
    let needs = match validation {
        true => kind.validation_needs(),
        false => kind.needs(),
    };
    for f in Feature::ALL {
        let taken = m.uses(f, &c.profile) || needs == Some(f);
        match (m.has(f), board.has(f)) {
            (true, false) if taken => check.errors.push(crate::t!(
                "The firmware of the board lacks {feature} (its M503 does not report {code}): build and flash this configuration, or leave it out of the test profile.",
                feature = f.label(),
                code = f.code()
            )),
            (false, true) => check.warnings.push(crate::t!(
                "The board has {feature} ({setting}), the configuration does not: the tests leave it out, as the configuration.",
                feature = f.label(),
                setting = board.describe(f).unwrap_or_default()
            )),
            _ => {}
        }
    }
    // Taken by the profile, but off on the board: the print goes without it
    let taken = |f: Feature| m.uses(f, &c.profile) && board.has(f) && needs != Some(f);
    if taken(Feature::PressureAdvance) && board.pa_k.is_some_and(|k| k <= 0.0) {
        check.warnings.push(crate::t!("Pressure advance is taken in the test profile, but the board has K0: the tests print without it."));
    }
    if taken(Feature::InputShaping) && board.shapers.is_some_and(|s| !s.iter().any(Shaper::is_on)) {
        check.warnings.push(crate::t!("Input shaping is taken in the test profile, but the board has it off (M593 F0): the tests print without it."));
    }
    if taken(Feature::FirmwareRetraction) && kind != TestKind::Retraction && board.retract.is_some_and(|[s, ..]| s <= 0.0) {
        check.warnings.push(crate::t!("Firmware retraction is taken in the test profile, but the board retracts 0 mm (M207 S0): the tests print without retractions."));
    }
    if taken(Feature::Volumetric)
        && let Some(d) = board.filament.filter(|d| (d - c.filament).abs() > 1e-3)
    {
        check.warnings.push(crate::t!(
            "The board has a filament of {board} mm (M200 D): the print sets the one of the tests, {tests} mm, and restores it after.",
            board = gcode_number(d),
            tests = gcode_number(c.filament)
        ));
    }
    // The mode the board has (kept with M500), against the one the configuration boots with: the
    // tests set theirs for the print, but a slicer's E words would not be read as the configuration
    // says
    if m.has(Feature::Volumetric)
        && let Some(on) = board.volumetric.filter(|on| *on != m.volumetric_default)
    {
        let d = board.filament.filter(|d| *d > 0.0).unwrap_or(c.filament);
        check.warnings.push(match on {
            true => crate::t!(
                "The board has the volumetric extrusion on (M200 S1), the configuration boots without it: it reads the E words of a slicer's G-code in filament lengths (most slicers) as volumes, {percent}% of the plastic with {filament} mm filament. The tests set the mode of the test profile for the print. Apply the settings of the configuration (M200 S0, saved with M500).",
                percent = gcode_number((100.0 / (std::f64::consts::PI * d * d / 4.0)).round()),
                filament = gcode_number(d)
            ),
            false => crate::t!(
                "The board has the volumetric extrusion off (M200 S0), the configuration boots with it on (VOLUMETRIC_DEFAULT_ON): it reads the volumetric E words of a slicer as filament lengths. The tests set the mode of the test profile for the print. Apply the settings of the configuration (M200 S1, saved with M500)."
            ),
        });
    }
    check
}

/// What the best result of a test changes in the configuration
#[derive(Clone, Debug, PartialEq)]
pub enum ConfigChange {
    /// A scalar parameter
    Scalar(&'static str, f64),
    /// One axis of a vector parameter
    Axis(&'static str, &'static str, f64),
    /// Several scalar parameters
    Scalars(Vec<(&'static str, f64)>),
    /// A feature of the firmware the build lacks, switched on, and its scalar parameters
    Feature(&'static str, Vec<(&'static str, f64)>),
}

/// What the best result says: the commands that apply it to the machine, the change of the
/// configuration (the next build), and what goes to the slicer
#[derive(Clone, Debug, PartialEq)]
pub struct Outcome {
    pub commands: Vec<String>,
    pub config: Option<ConfigChange>,
    pub slicer: String,
}

/// The outcome of the test for the value of its best result
pub fn outcome(m: &Machine, c: &Common, setup: &TestSetup, value: f64, restore: &Restore) -> Outcome {
    let v = gcode_number(value);
    let save = |mut commands: Vec<String>| {
        commands.push("M500".to_string());
        commands
    };
    match (setup.kind, setup.variable) {
        (TestKind::FirstLayer, _) => match m.probe {
            // The nozzle was `value` above where it should have been: the bed is there
            true => {
                let z = crate::verify::probe_z_after_paper(restore.probe_z.unwrap_or(0.0), value);
                Outcome {
                    commands: save(vec![format!("M851 Z{}", gcode_number(z))]),
                    config: Some(ConfigChange::Axis("DEFAULT_PROBE_OFFSET_FU", "z", z)),
                    slicer: crate::t!("Nothing in the slicer: the first layer height stays {layer} mm.", layer = gcode_number(c.layer)),
                }
            }
            // logical = native + offset: the bed at Z `value` goes to Z0
            false => {
                let z = restore.home_z.unwrap_or(0.0) - value;
                Outcome {
                    commands: save(vec![format!("M206 Z{}", gcode_number(z))]),
                    config: Some(ConfigChange::Axis("DEFAULT_HOME_OFFSET_FU", "z", z)),
                    slicer: crate::t!("Nothing in the slicer: the first layer height stays {layer} mm.", layer = gcode_number(c.layer)),
                }
            }
        },
        (TestKind::Temperature, _) => Outcome {
            commands: Vec::new(),
            config: None,
            slicer: crate::t!("Print {material} at {value} \u{b0}C: the nozzle temperature of the filament settings.", material = c.material.label(), value = v),
        },
        (TestKind::Flow, _) => Outcome {
            commands: vec![format!("M221 S{}", gcode_number(value.round()))],
            config: None,
            slicer: crate::t!("Extrusion multiplier {value} in the slicer (the M221 applied now lasts until the reset).", value = gcode_number(value / 100.0)),
        },
        // What it says is measured, not picked ([ringing_outcome])
        (TestKind::Ringing, _) => Outcome { commands: Vec::new(), config: None, slicer: crate::t!("Measure the ripples of this wall.") },
        (TestKind::PressureAdvance, _) => Outcome {
            commands: save(vec![format!("M900 K{v}")]),
            config: Some(ConfigChange::Scalar("DEFAULT_PRESSURE_ADVANCE_K", value)),
            slicer: crate::t!("Nothing in the slicer: printhor applies it (no M900 in the start G-code)."),
        },
        // Without the firmware retraction: the slicer's
        (TestKind::Retraction, Variable::RetractSpeed) if !m.uses(Feature::FirmwareRetraction, &c.profile) => Outcome {
            commands: Vec::new(),
            config: None,
            slicer: crate::t!("Retraction speed {value} mm/s in the slicer (its printer settings, without firmware retraction).", value = v),
        },
        (TestKind::Retraction, _) if !m.uses(Feature::FirmwareRetraction, &c.profile) => Outcome {
            commands: Vec::new(),
            config: None,
            slicer: crate::t!("Retraction length {value} mm in the slicer (its printer settings, without firmware retraction).", value = v),
        },
        (TestKind::Retraction, Variable::RetractSpeed) => Outcome {
            commands: save(vec![format!("M207 F{}", gcode_number(value * 60.0))]),
            config: Some(ConfigChange::Scalar("DEFAULT_RETRACT_SPEED_PS", value)),
            slicer: crate::t!("In the slicer: use firmware retraction (G10/G11), the retraction is printhor's."),
        },
        (TestKind::Retraction, _) => Outcome {
            commands: save(vec![format!("M207 S{v}")]),
            config: Some(ConfigChange::Scalar("DEFAULT_RETRACT_LENGTH_MM", value)),
            slicer: crate::t!("In the slicer: use firmware retraction (G10/G11), the retraction is printhor's."),
        },
        // The limit on the board (M200 L, stored) and in the configuration: the default of the
        // next builds (at boot and M502), which the settings script stores too
        (TestKind::MaxFlow, _) => {
            let slicer = crate::t!("Maximum volumetric speed {value} mm\u{b3}/s in the filament settings of the slicer.", value = gcode_number((value * 0.9 * 10.0).round() / 10.0));
            let default = m.flow_limit_default.then_some((FLOW_LIMIT_DEFAULT, value));
            match (m.volumetric, value <= m.flow_limit_max) {
                (false, _) => Outcome { commands: Vec::new(), config: None, slicer },
                (true, true) => Outcome {
                    commands: save(vec![format!("M200 L{v}")]),
                    config: default.map(|(name, value)| ConfigChange::Scalar(name, value)),
                    slicer,
                },
                // The firmware refuses an L above its maximum: the maximum raised in the
                // configuration (with the limit), the limit applied once the board runs that build
                (true, false) => Outcome {
                    commands: Vec::new(),
                    config: Some(ConfigChange::Scalars(
                        [("VOLUMETRIC_EXTRUDER_LIMIT_MAX", value.ceil())].into_iter().chain(default).collect(),
                    )),
                    slicer: format!(
                        "{slicer} {}",
                        crate::t!(
                            "The firmware takes M200 L up to {max} mm\u{b3}/s: raise that maximum in the configuration, build and flash, and apply the limit then.",
                            max = gcode_number(m.flow_limit_max)
                        )
                    ),
                },
            }
        }
        (TestKind::Bridging, Variable::BridgeSpeed) => Outcome {
            commands: Vec::new(),
            config: None,
            slicer: crate::t!("Bridges speed {value} mm/s in the slicer.", value = v),
        },
        (TestKind::Bridging, Variable::BridgeFan) => Outcome {
            commands: Vec::new(),
            config: None,
            slicer: crate::t!("Bridges fan speed {value}% in the filament cooling settings of the slicer.", value = v),
        },
        (TestKind::Bridging, _) => Outcome {
            commands: Vec::new(),
            config: None,
            slicer: crate::t!("Bridge flow ratio {value} in the slicer.", value = gcode_number(value / 100.0)),
        },
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn machine() -> Machine {
        Machine {
            min: [0.0, 0.0, 0.0],
            max: [220.0, 220.0, 220.0],
            accel: 1500.0,
            hot_bed: true,
            fan: true,
            chamber: false,
            extruders: 1,
            volumetric: true,
            // Booting with it on (VOLUMETRIC_DEFAULT_ON), as the board of restore(): the tests take
            // it unless the profile leaves it out (the default build: the next test)
            volumetric_default: true,
            flow_limit_max: 20.0,
            flow_limit_default: true,
            firmware_retraction: true,
            pressure_advance: true,
            input_shaping: true,
            chaining: true,
            mesh: false,
            probe: true,
            limits: Limits::DEFAULT,
        }
    }

    fn restore() -> Restore {
        Restore {
            pa_k: Some(0.05),
            retract: Some([0.8, 35.0, 0.0]),
            volumetric: Some(true),
            filament: Some(1.75),
            flow_limit: Some(12.0),
            shapers: Some([Shaper { frequency: 40.01, damping: 0.15, kind: 3 }, Shaper { frequency: 55.5, damping: 0.1, kind: 2 }]),
            flow: Some(100.0),
            probe_z: Some(-1.5),
            home_z: Some(0.0),
            corner: Some(7.0),
            feed_rate: Some(100.0),
            max_speed: Some([200.0, 200.0]),
            max_accel: Some([3000.0, 2500.0]),
            print_accel: Some(0.0),
            max_jerk: Some([40000.0, 40000.0]),
        }
    }

    /// The moves of a G-code: (X, Y, Z) after each command that moves
    fn positions(gcode: &str) -> Vec<[f64; 3]> {
        let mut p = [0.0, 0.0, 10.0];
        let mut out = Vec::new();
        for line in command_lines(gcode) {
            if !(line.starts_with("G0 ") || line.starts_with("G1 ")) {
                continue;
            }
            for word in line.split_whitespace().skip(1) {
                let (axis, v) = word.split_at(1);
                let v: f64 = v.parse().unwrap();
                match axis {
                    "X" => p[0] = v,
                    "Y" => p[1] = v,
                    "Z" => p[2] = v,
                    _ => {}
                }
            }
            out.push(p);
        }
        out
    }

    /// Every test, with its defaults: within the travel, about five minutes of printing, a few
    /// millimeters tall, its values in the G-code and what it changed restored
    #[test]
    fn every_test_fits_and_takes_about_five_minutes() {
        let m = machine();
        for material in Material::ALL {
            for bowden in [false, true] {
                let mut c = Common::for_material(material);
                c.bowden = bowden;
                for kind in TestKind::ALL {
                    for variable in kind.variables() {
                        let mut setup = kind.default_setup(&c);
                        setup.variable = *variable;
                        setup.series = variable.default_series(&c);
                        let p = plan(&m, &c, &setup, &restore()).unwrap_or_else(|e| panic!("{kind:?} {variable:?}: {e}"));
                        let minutes = p.print_s / 60.0;
                        assert!((1.5..=8.0).contains(&minutes), "{kind:?} {variable:?} {material:?}: {minutes:.1} min");
                        assert!(p.height <= 12.0, "{kind:?}: {} mm tall", p.height);
                        assert_eq!(p.results.len(), setup.series.count);
                        for [x, y, z] in positions(&p.gcode) {
                            assert!((0.0..=220.0).contains(&x) && (0.0..=220.0).contains(&y) && (0.0..=220.0).contains(&z), "{kind:?}: X{x} Y{y} Z{z}");
                        }
                        assert!(p.gcode.contains("G28") && p.gcode.contains("M104 S0") && p.gcode.contains("M140 S0"), "{kind:?}");
                        // E in volumes with the filament of the tests (the default profile), the
                        // volumetric extrusion back as it was
                        assert!(p.gcode.contains("M200 S1 D1.75\n") && (p.gcode.ends_with("M200 S1 D1.75\n") || p.gcode.ends_with("M200 S1 D1.75 L12\n")), "{kind:?}");
                        assert!(p.filament_mm > 0.0 && p.commands > 50);
                    }
                }
            }
        }
    }

    /// The end-stops off the bed (a P3Steel: 18.2 mm left of it, 21 mm in front): every test on the
    /// bed, not from the end-stops (it printed in front of the bed)
    #[test]
    fn the_tests_print_on_the_bed_with_the_end_stops_off_it() {
        let layout = crate::geometry::GeometryLayout { world_size: [220.0; 3], homing_point: [-18.2, -21.0, 0.0], ..Default::default() };
        let m = Machine { min: layout.reachable_min(), max: layout.reachable_max(), ..machine() };
        let c = Common::default();
        for kind in TestKind::ALL {
            let p = plan(&m, &c, &kind.default_setup(&c), &restore()).unwrap_or_else(|e| panic!("{kind:?}: {e}"));
            for [x, y, _] in positions(&p.gcode) {
                assert!((0.0..=201.8).contains(&x) && (0.0..=199.0).contains(&y), "{kind:?}: X{x} Y{y}");
            }
            for r in &p.results {
                assert!(r.min[1] >= RESULTS_Y && r.max[0] <= 201.8 - MARGIN + 1e-9, "{kind:?}: {r:?}");
            }
        }
    }

    /// Every test purges as PrusaSlicer's intro line: at Z0.2, along the front edge, 60 mm with 9 mm
    /// of 1.75 mm filament then 40 mm with 12.5 mm (the same plastic with another filament, the
    /// same volume in the E words of the volumetric extrusion). The first stroke also gives back the
    /// end retraction of the last print (2 mm of the filament: a direct extruder)
    #[test]
    fn every_test_purges_as_prusaslicer() {
        let m = machine();
        for volumetric in [false, true] {
            for filament in [1.75, 2.85] {
                let mut c = Common { filament, ..Common::default() };
                c.profile.volumetric = Some(volumetric);
                for kind in TestKind::ALL {
                    let p = plan(&m, &c, &kind.default_setup(&c), &restore()).unwrap();
                    let purge: Vec<&str> = p.gcode.lines().skip_while(|l| !l.contains("purge (intro line)")).filter(|l| l.starts_with("G1 X")).take(2).collect();
                    assert!(p.gcode.contains("G0 Z0.2"), "{kind:?}");
                    let words = |l: &str, k: char| l.split_whitespace().find_map(|w| w.strip_prefix(k)).and_then(|v| v.parse::<f64>().ok()).unwrap();
                    let scale = match volumetric {
                        true => PI * 1.75 * 1.75 / 4.0,
                        false => (1.75 / filament) * (1.75 / filament),
                    };
                    let given_back = match volumetric {
                        true => 2.0 * PI * filament * filament / 4.0,
                        false => 2.0,
                    };
                    for (line, (x, e)) in purge.iter().zip([(70.0, 9.0 * scale + given_back), (110.0, 12.5 * scale)]) {
                        assert!((words(line, 'X') - x).abs() < 1e-6 && words(line, 'Y') == 4.0, "{kind:?}: {line}");
                        assert!((words(line, 'E') - e).abs() < 0.01, "{kind:?} {filament} {volumetric}: {line}");
                    }
                    assert_eq!(p.prime[0][0], 10.0);
                    // The filament used, in mm whatever the E words
                    let lengths = (1.75 / filament) * (1.75 / filament);
                    assert!(p.filament_mm > (9.0 + 12.5) * lengths, "{kind:?} {filament} {volumetric}: {}", p.filament_mm);
                }
            }
        }
    }

    /// What a test makes, to draw it: the parts of each result where it is printed
    #[test]
    fn every_result_is_drawn() {
        let (m, c) = (machine(), Common::default());
        for kind in TestKind::ALL {
            let setup = kind.default_setup(&c);
            let Ok(p) = plan(&m, &c, &setup, &restore()) else { continue };
            // Each result has its parts, within its place on the bed and under the top of the print
            for r in &p.results {
                let parts: Vec<&Part> = p.parts.iter().filter(|q| q.result() == Some(r.index)).collect();
                assert!(!parts.is_empty(), "{kind:?}: result {}", r.index);
                for part in parts {
                    let (lo, hi) = match part {
                        Part::Block { min, max, .. } => ([min[0], min[1], min[2]], [max[0], max[1], max[2]]),
                        Part::Wall { points, z, .. } => (
                            [points.iter().map(|q| q[0]).fold(f64::INFINITY, f64::min), points.iter().map(|q| q[1]).fold(f64::INFINITY, f64::min), z[0]],
                            [points.iter().map(|q| q[0]).fold(f64::NEG_INFINITY, f64::max), points.iter().map(|q| q[1]).fold(f64::NEG_INFINITY, f64::max), z[1]],
                        ),
                        other => panic!("{kind:?}: {other:?}"),
                    };
                    assert!(lo[0] >= r.min[0] - 1e-9 && lo[1] >= r.min[1] - 1e-9 && hi[0] <= r.max[0] + 1e-9 && hi[1] <= r.max[1] + 1e-9, "{kind:?}: {part:?} {r:?}");
                    assert!(lo[2] >= -1e-9 && hi[2] <= p.height + 1e-9 && hi[2] > lo[2], "{kind:?}: {part:?} up to {}", p.height);
                }
            }
            // The purge and the tab of the first result
            assert_eq!(p.parts.iter().filter(|q| q.result().is_none()).count(), 2, "{kind:?}");
        }
        // The validation: its single result
        let setup = TestKind::Flow.default_setup(&c);
        let current = Current { value: 100.0, held: None, source: None };
        let p = validation_plan(&m, &c, &setup, &current, &restore()).unwrap();
        assert_eq!(p.parts.iter().filter(|q| q.result() == Some(0)).count(), 1);
        assert!(p.parts.iter().all(|q| q.result() != Some(1)));
    }

    #[test]
    fn each_result_gets_its_value() {
        let (m, c) = (machine(), Common::default());
        let setup = TestKind::PressureAdvance.default_setup(&c);
        let p = plan(&m, &c, &setup, &restore()).unwrap();
        for k in setup.series.values() {
            assert!(p.gcode.contains(&format!("M900 K{}\n", gcode_number(k))), "K{k}");
        }
        // A stop at the tip of every chevron (three lines each), between its two legs
        let lines: Vec<&str> = p.gcode.lines().collect();
        let stops: Vec<usize> = (0..lines.len()).filter(|i| lines[*i] == PA_TIP_STOP).collect();
        assert_eq!(stops.len(), 3 * setup.series.values().len() * setup.layers);
        assert!(stops.iter().all(|i| lines[i - 1].starts_with("G1 X") && lines[i + 1].starts_with("G1 X")), "{stops:?}");
        assert!(p.gcode.ends_with("M221 S100\nM200 S1 D1.75\n") && p.gcode.contains("M900 K0.05\nM221"), "{}", &p.gcode[p.gcode.len() - 200..]);
        // The cancel: the motion stopped, the probe stowed, Z raised, the bed presented (X min,
        // Y max), everything off and restored
        assert_eq!(
            p.cancel_commands(),
            ["M410", "M83", "G1 E-4.8106 F2100", "M402", "G91", "G0 Z10 F600", "G90", "G0 X10 Y210 F7200", "M104 S0", "M140 S0", "M107", "M900 K0.05", "M221 S100", "M200 S1 D1.75"]
        );
        // The retraction test: a firmware retraction per result, restored after
        let setup = TestKind::Retraction.default_setup(&c);
        let p = plan(&m, &c, &setup, &restore()).unwrap();
        assert!(p.gcode.contains("M207 S0.4 F2100\n") && p.gcode.contains("M207 S2.4 F2100\n"));
        assert!(p.gcode.contains("M207 S0.8 F2100 Z0\n"));
        // Every retraction recovered (the one at the start gives back what the last print left,
        // the one at the end is left)
        let commands = p.commands();
        assert_eq!(commands.iter().filter(|l| *l == "G10").count(), commands.iter().filter(|l| *l == "G11").count());
        // The flow limit off for the maximum flow, restored after
        let setup = TestKind::MaxFlow.default_setup(&c);
        let p = plan(&m, &c, &setup, &restore()).unwrap();
        assert!(p.gcode.contains("M200 L0\n") && p.gcode.ends_with("M200 S1 D1.75 L12\n"));
        // The temperature tower waits for each segment, heating or cooling
        let setup = TestKind::Temperature.default_setup(&c);
        let p = plan(&m, &c, &setup, &restore()).unwrap();
        assert!(p.gcode.contains("M109 S220\n") && p.gcode.contains("M109 R215\n") && p.gcode.contains("M109 R200\n"));
    }

    /// The cancel without a probe: no M402; near the top of the travel, Z raised what is left
    #[test]
    fn the_cancel_raises_z_within_the_travel() {
        let c = Common::default();
        let m = Machine { probe: false, ..machine() };
        let setup = TestKind::Flow.default_setup(&c);
        let p = plan(&m, &c, &setup, &restore()).unwrap();
        assert_eq!(&p.cancel_commands()[..7], ["M410", "M83", "G1 E-4.8106 F2100", "G91", "G0 Z10 F600", "G90", "G0 X10 Y210 F7200"]);
        let low = Machine { max: [220.0, 220.0, p.height + 4.0], ..m.clone() };
        let p = plan(&low, &c, &setup, &restore()).unwrap();
        let lift: f64 = p.cancel_commands()[4].strip_prefix("G0 Z").and_then(|r| r.split(' ').next()).unwrap().parse().unwrap();
        assert!((lift - 4.0).abs() < 1e-9, "{:?}", p.cancel_commands());
    }

    #[test]
    fn what_the_build_lacks_is_not_printed() {
        let c = Common::default();
        let mut m = machine();
        m.firmware_retraction = false;
        m.pressure_advance = false;
        // The retraction test does without the firmware's (E moves), not the pressure advance's
        assert!(plan(&m, &c, &TestKind::Retraction.default_setup(&c), &restore()).is_ok());
        assert!(plan(&m, &c, &TestKind::PressureAdvance.default_setup(&c), &restore()).is_err());
        // Without the firmware retraction, the retractions are E moves; without the volumetric
        // extrusion, no M200
        m.volumetric = false;
        let p = plan(&m, &c, &TestKind::Flow.default_setup(&c), &restore()).unwrap();
        assert!(!p.gcode.contains("G10") && p.gcode.contains("G1 E-1 F2100") && !p.gcode.contains("M200"));
        // Without a hot bed, a layer fan: nothing to turn off there (a command the build does not
        // know would stop the stream)
        m.hot_bed = false;
        m.fan = false;
        let p = plan(&m, &c, &TestKind::Flow.default_setup(&c), &restore()).unwrap();
        let commands = p.commands();
        assert!(!commands.iter().any(|l| l.starts_with("M140") || l.starts_with("M190") || l.starts_with("M106") || l.starts_with("M107")), "{commands:?}");
        assert!(commands.contains(&"M104 S0".to_string()));
        assert_eq!(p.cancel_commands(), ["M410", "M83", "G1 E-2 F2100", "M402", "G91", "G0 Z10 F600", "G90", "G0 X10 Y210 F7200", "M104 S0", "M221 S100"]);
        // Too many results for a small bed
        m.max = [100.0, 60.0, 100.0];
        let mut setup = TestKind::Flow.default_setup(&c);
        setup.series.count = 15;
        assert!(plan(&m, &c, &setup, &restore()).is_err());
    }

    /// The second extruder and the chamber: selected and heated (ABS), turned off at the end and
    /// on a cancel
    #[test]
    fn the_extruder_and_the_chamber() {
        let mut m = machine();
        m.extruders = 2;
        m.chamber = true;
        let mut c = Common::for_material(Material::Abs);
        c.extruder = 1;
        assert_eq!(c.chamber, 40.0);
        let setup = TestKind::Flow.default_setup(&c);
        let p = plan(&m, &c, &setup, &restore()).unwrap();
        let commands = p.commands();
        let at = |command: &str| commands.iter().position(|l| l == command).unwrap_or_else(|| panic!("{command}: {commands:?}"));
        assert!(at("M141 S40") < at("T1") && at("T1") < at("M104 S250") && at("M190 S100") < at("M191 S40") && at("M191 S40") < at("M109 S250"));
        // Every target from the start: the heaters heat together while the machine homes
        assert!(at("M140 S100") < at("G28") && at("M141 S40") < at("G28") && at("M104 S250") < at("G28") && at("G28") < at("M190 S100"));
        assert!(at("M104 T1 S0") > at("M109 S250") && at("M141 S0") > at("M191 S40"));
        assert_eq!(&p.cancel_commands()[8..12], ["M104 T1 S0", "M140 S0", "M141 S0", "M107"]);
        // The air takes longer than the bed
        let without = plan(&machine(), &Common { extruder: 0, ..c.clone() }, &setup, &restore()).unwrap();
        assert!(p.heat_s > without.heat_s + 60.0, "{} {}", p.heat_s, without.heat_s);
        // An extruder the build does not have, a chamber too hot
        c.extruder = 2;
        assert!(plan(&m, &c, &setup, &restore()).is_err());
        c.extruder = 0;
        c.chamber = 90.0;
        assert!(plan(&m, &c, &setup, &restore()).is_err());
        // PLA: the chamber not heated, nor turned off; one extruder: no T
        let c = Common::for_material(Material::Pla);
        let p = plan(&machine(), &c, &setup, &restore()).unwrap();
        assert!(!p.commands().iter().any(|l| l.starts_with("M141") || l.starts_with("M191") || l.starts_with('T')));
    }

    #[test]
    fn the_layer_fan_can_be_left_out() {
        let m = machine();
        let fan_lines = |p: &Plan| p.commands().iter().filter(|l| l.starts_with("M106") || l.starts_with("M107")).cloned().collect::<Vec<_>>();
        // Taken: the fan of the test settings from the second layer, full over the bridges
        let c = Common::default();
        let setup = TestKind::Bridging.default_setup(&c);
        let p = plan(&m, &c, &setup, &restore()).unwrap();
        let lines = fan_lines(&p);
        assert!(lines.contains(&"M106 S255".to_string()) && lines.contains(&format!("M106 S{}", (c.fan * 2.55).round())), "{lines:?}");
        assert!(p.gcode.contains("Layer fan") && !p.gcode.contains("Left out: Layer fan"), "{}", &p.gcode[..400]);
        // Left out: only turned off, in every test and its validation
        let off = Common { profile: Profile { layer_fan: false, ..Profile::default() }, ..c.clone() };
        for kind in TestKind::ALL {
            let setup = kind.default_setup(&off);
            let p = plan(&m, &off, &setup, &restore()).unwrap();
            assert!(fan_lines(&p).iter().all(|l| l == "M107"), "{kind:?}: {:?}", fan_lines(&p));
            assert!(p.gcode.lines().any(|l| l.contains("Left out:") && l.contains("Layer fan")), "{kind:?}");
        }
        let current = Current { value: 100.0, held: None, source: None };
        let v = validation_plan(&m, &off, &TestKind::Bridging.default_setup(&off), &current, &restore()).unwrap();
        assert!(fan_lines(&v).iter().all(|l| l == "M107"), "{:?}", fan_lines(&v));
        // The bridges at different fan speeds need the fan: in the profile, and in the build
        let mut fan_setup = TestKind::Bridging.default_setup(&c);
        fan_setup.variable = Variable::BridgeFan;
        fan_setup.series = Variable::BridgeFan.default_series(&c);
        assert!(plan(&m, &c, &fan_setup, &restore()).is_ok());
        let e = plan(&m, &off, &fan_setup, &restore()).unwrap_err();
        assert!(e.contains("leaves the layer fan out"), "{e}");
        let e = plan(&Machine { fan: false, ..m.clone() }, &c, &fan_setup, &restore()).unwrap_err();
        assert!(e.contains("with-fan-layer"), "{e}");
        // Without a fan in the build: no fan command at all, whatever the profile says
        let p = plan(&Machine { fan: false, ..m }, &c, &setup, &restore()).unwrap();
        assert!(fan_lines(&p).is_empty(), "{:?}", fan_lines(&p));
    }

    #[test]
    fn the_max_flow_limit_stays_within_what_the_firmware_takes() {
        let (m, c) = (machine(), Common::default());
        let setup = TestKind::MaxFlow.default_setup(&c);
        // Up to the maximum (20 mm³/s by default): applied and stored
        assert_eq!(outcome(&m, &c, &setup, 20.0, &restore()).commands, ["M200 L20", "M500"]);
        // ... and the default of the configuration (the next builds, the settings script)
        let o = outcome(&m, &c, &setup, 14.0, &restore());
        assert_eq!(
            (o.commands, o.config),
            (vec!["M200 L14".to_string(), "M500".to_string()], Some(ConfigChange::Scalar(FLOW_LIMIT_DEFAULT, 14.0)))
        );
        // A build without that default: the board only
        let o = outcome(&Machine { flow_limit_default: false, ..m.clone() }, &c, &setup, 14.0, &restore());
        assert_eq!(o.config, None);
        // Above it the firmware refuses the L (`?L value out of range`): nothing sent, the maximum
        // raised in the configuration instead, with the limit
        let o = outcome(&m, &c, &setup, 22.5, &restore());
        assert!(o.commands.is_empty(), "{:?}", o.commands);
        assert_eq!(
            o.config,
            Some(ConfigChange::Scalars(vec![("VOLUMETRIC_EXTRUDER_LIMIT_MAX", 23.0), (FLOW_LIMIT_DEFAULT, 22.5)]))
        );
        assert!(o.slicer.contains("20 mm\u{b3}/s"), "{}", o.slicer);
        // A build with that maximum takes it
        let raised = Machine { flow_limit_max: 23.0, ..m.clone() };
        assert_eq!(outcome(&raised, &c, &setup, 22.5, &restore()).commands, ["M200 L22.5", "M500"]);
        // Without volumetric extrusion, no M200 at all
        let o = outcome(&Machine { volumetric: false, ..m }, &c, &setup, 22.5, &restore());
        assert_eq!((o.commands.is_empty(), o.config), (true, None));
    }

    #[test]
    fn the_machine_reads_the_flow_limit_maximum_of_the_build() {
        let catalog = crate::test_support::real_catalog();
        let mut spec = crate::spec::BuildSpec::new("skr_pico_v1", "skr_pico_v1_fdm");
        let max = |spec: &crate::spec::BuildSpec| Machine::of(&spec.resolve(&catalog).expect("resolves")).flow_limit_max;
        // By default, the flow of the max speed of the extruder (300 mm/s) on 1.75 mm: 721.6
        assert_eq!(max(&spec), 722.0);
        spec.overrides.insert("DEFAULT_MAX_SPEED_PS".into(), crate::catalog::ParamValue::Vector([("e".to_string(), "35".to_string())].into()));
        assert_eq!(max(&spec), 85.0, "35 mm/s: 84.2 mm³/s");
        spec.overrides.insert("DEFAULT_FILAMENT_DIAMETER_MM".into(), crate::catalog::ParamValue::Scalar("2.85".into()));
        assert_eq!(max(&spec), 224.0, "35 mm/s on 2.85 mm: 223.3 mm³/s");
        spec.overrides.insert("VOLUMETRIC_EXTRUDER_LIMIT_MAX".into(), crate::catalog::ParamValue::Scalar("35".into()));
        assert_eq!(max(&spec), 35.0);
    }

    /// The tests set no temperature printhor would refuse: the max temperature of each heater in
    /// the build (a build-time parameter, the board's default) less 15 °C
    #[test]
    fn the_temperatures_follow_the_max_temperatures_of_the_build() {
        let catalog = crate::test_support::real_catalog();
        let mut spec = crate::spec::BuildSpec::new("skr_pico_v1", "skr_pico_v1_fdm");
        let machine = |spec: &crate::spec::BuildSpec| Machine::of(&spec.resolve(&catalog).expect("resolves"));
        assert_eq!(machine(&spec).limits, Limits { hot_end: 295.0, bed: 135.0, chamber: 65.0 });
        // The bed of the Sapphire Pro (MKS Robin Nano V1.2): 130 °C
        let mks = crate::spec::BuildSpec::new("mks_robin_nano_v1_2", "mks_robin_nano_v1_2_fdm");
        assert_eq!(machine(&mks).limits.bed, 115.0);
        // A temperature tower up to 290 °C: accepted up to 305 °C, refused below
        let c = Common::default();
        let mut setup = TestKind::Temperature.default_setup(&c);
        setup.series = Series { start: 290.0, step: -10.0, count: 5 };
        assert!(plan(&machine(&spec), &c, &setup, &restore()).is_ok());
        spec.overrides.insert("HOT_END_MAX_TEMP".into(), crate::catalog::ParamValue::Scalar("300".into()));
        let m = machine(&spec);
        assert_eq!(m.limits.hot_end, 285.0);
        let error = plan(&m, &c, &setup, &restore()).unwrap_err();
        assert!(error.contains("285") && error.contains("300"), "{error}");
        spec.overrides.insert("HOT_END_MAX_TEMP".into(), crate::catalog::ParamValue::Scalar("305".into()));
        assert!(plan(&machine(&spec), &c, &setup, &restore()).is_ok());
        // The settings of every test too: a hot-end of 260 °C on a hot-end of 265 °C (PTFE)
        spec.overrides.insert("HOT_END_MAX_TEMP".into(), crate::catalog::ParamValue::Scalar("265".into()));
        let hot = Common { hot_end: 260.0, ..Common::default() };
        let m = machine(&spec);
        assert!(plan(&m, &hot, &TestKind::Flow.default_setup(&hot), &restore()).is_err());
        assert!(plan(&m, &Common { hot_end: 250.0, ..hot.clone() }, &TestKind::Flow.default_setup(&hot), &restore()).is_ok());
        // The bed up to its own
        spec.overrides.insert("HOT_BED_MAX_TEMP".into(), crate::catalog::ParamValue::Scalar("100".into()));
        let m = machine(&spec);
        assert!(plan(&m, &Common { bed: 90.0, ..Common::default() }, &TestKind::Flow.default_setup(&c), &restore()).is_err());
        assert!(plan(&m, &Common { bed: 85.0, ..Common::default() }, &TestKind::Flow.default_setup(&c), &restore()).is_ok());
    }

    /// Every print that extrudes ends with the filament out of the melt zone, so that the nozzle
    /// does not drip while it cools down: after the retraction of its travels (the firmware's or an
    /// E move), 2 mm more (4 mm through a Bowden tube) at the retraction speed, before it goes away
    /// and turns the hot-end off, the last E move of the print; a cancel as well, right after the
    /// quick stop (relative E). Not in a dry run
    #[test]
    fn every_test_retracts_at_the_end() {
        let m = machine();
        for bowden in [false, true] {
            for firmware_retraction in [true, false] {
                let mut c = Common { bowden, ..Common::default() };
                c.profile.firmware_retraction = firmware_retraction;
                let e = (if bowden { 4.0 } else { 2.0 }) * PI * 1.75 * 1.75 / 4.0;
                let end = format!("G1 E-{} F{}", gcode_number((e * 1e4).round() / 1e4), gcode_number(c.retract_speed * 60.0));
                for kind in TestKind::ALL {
                    let what = format!("{kind:?} bowden {bowden} firmware retraction {firmware_retraction}");
                    let p = plan(&m, &c, &kind.default_setup(&c), &restore()).unwrap();
                    let (print, _) = split_restore(&p);
                    let at = print.iter().rposition(|l| *l == end).unwrap_or_else(|| panic!("{what}: {end} in {:?}", &print[print.len() - 12..]));
                    // After the retraction of the travels, the last E move, before the hot-end off
                    let before = &print[at - 1];
                    assert!(before == "G10" || before.starts_with("G1 E-"), "{what}: {before}");
                    assert!(!print[at + 1..].iter().any(|l| l.contains(" E")), "{what}: {:?}", &print[at..]);
                    assert!(at < print.iter().position(|l| l.starts_with("M104") && l.ends_with(" S0")).unwrap(), "{what}");
                    // A cancel, right after the quick stop
                    assert_eq!(&p.cancel_commands()[..3], ["M410".to_string(), "M83".to_string(), end.clone()], "{what}");
                }
                // Not in a dry run
                let setup = TestKind::FirstLayer.default_setup(&c);
                let p = plan(&m, &c, &TestSetup { dry_run: true, ..setup }, &restore()).unwrap();
                assert!(!p.gcode.contains("G1 E-") && !p.cancel_commands().iter().any(|l| l.contains(" E")), "{}", p.gcode);
            }
        }
    }

    /// The dry run of the first layer: nothing heated, nothing extruded, no retraction, along the
    /// same path at the same heights as the print (the purge and the results), with the homing and
    /// the bed leveling of the print; the calibration and the validation alike
    #[test]
    fn the_first_layer_dry_run_passes_over_the_bed_without_heating_or_extruding() {
        let mut m = machine();
        m.mesh = true;
        let c = Common { mesh: MeshStart::Stored, ..Common::default() };
        let setup = TestKind::FirstLayer.default_setup(&c);
        let dry = TestSetup { dry_run: true, ..setup.clone() };
        let current = Current { value: 0.0, held: None, source: Some(Source::Board) };
        for (wet, dry) in [
            (plan(&m, &c, &setup, &restore()).unwrap(), plan(&m, &c, &dry, &restore()).unwrap()),
            (validation_plan(&m, &c, &setup, &current, &restore()).unwrap(), validation_plan(&m, &c, &dry, &current, &restore()).unwrap()),
        ] {
            let commands = command_lines(&dry.gcode);
            let heats = |l: &String| ["M104 S", "M140 S", "M141 S"].iter().any(|p| l.starts_with(p) && !l.ends_with(" S0"));
            assert!(!commands.iter().any(heats), "{commands:?}");
            assert!(!commands.iter().any(|l| ["M109", "M190", "M191", "G10", "G11"].iter().any(|p| l.starts_with(p))), "{commands:?}");
            assert!(!commands.iter().any(|l| (l.starts_with("G0 ") || l.starts_with("G1 ")) && l.contains(" E")), "{commands:?}");
            assert!(commands.contains(&"G28".to_string()) && commands.contains(&"M420 S1".to_string()), "{commands:?}");
            assert_eq!((dry.heat_s, dry.filament_mm), (0.0, 0.0));
            // The same path: the moves without the E-only ones (the retractions of the print)
            let path = |gcode: &str| {
                let mut p = positions(gcode);
                p.dedup();
                p
            };
            assert_eq!(path(&dry.gcode), path(&wet.gcode));
            assert_eq!(dry.results.len(), wet.results.len());
            assert!(dry.gcode.contains("; Dry run"));
        }
        // The other tests print as they are: their dry run would check nothing
        for kind in TestKind::ALL.into_iter().filter(|k| *k != TestKind::FirstLayer) {
            assert!(!kind.can_dry_run());
            let setup = kind.default_setup(&c);
            let dry = TestSetup { dry_run: true, ..setup.clone() };
            assert_eq!(plan(&m, &c, &dry, &restore()).unwrap().gcode, plan(&m, &c, &setup, &restore()).unwrap().gcode, "{kind:?}");
        }
    }

    /// A printed line: its points and the feed rate of each of its moves (mm/s)
    type WallLine = (Vec<[f64; 2]>, Vec<f64>);

    /// The lines of a result of the ringing test on a layer
    fn wall_lines(p: &Plan, layer: usize, result: usize) -> Vec<WallLine> {
        let block = p.gcode.split("; layer ").nth(layer + 1).unwrap().split("; result ").nth(result + 1).unwrap();
        let (mut out, mut at, mut feed) = (Vec::<WallLine>::new(), [0.0; 2], 0.0);
        for line in command_lines(block) {
            let word = |k: char| line.split_whitespace().skip(1).find_map(|w| w.strip_prefix(k)).and_then(|v| v.parse::<f64>().ok());
            if line == "G10" || line == "G11" || (word('X').is_none() && word('Y').is_none()) {
                continue;
            }
            at = [word('X').unwrap_or(at[0]), word('Y').unwrap_or(at[1])];
            feed = word('F').map_or(feed, |f| f / 60.0);
            match line.starts_with("G0 ") {
                true => out.push((vec![at], Vec::new())),
                false => {
                    let line = out.last_mut().unwrap();
                    line.0.push(at);
                    line.1.push(feed);
                }
            }
        }
        out
    }

    /// The walls of the ringing test: each one at its speed along its whole outside line, each side
    /// with a single bend, whose change of velocity is the kick (at the fastest wall) and the
    /// corners allow; then straight along its axis, long enough; the walls apart from each other
    #[test]
    fn the_ringing_walls_kick_the_head_once() {
        let (m, c) = (machine(), Common::default());
        let setup = TestKind::Ringing.default_setup(&c);
        let p = plan(&m, &c, &setup, &restore()).unwrap();
        assert!(p.gcode.contains("M205 X22\nM220 S100\n"), "{}", &p.gcode[..1200]);
        let walls: Vec<_> = (0..3).map(|i| wall_lines(&p, 5, i)).collect();
        for (i, (v, lines)) in setup.series.values().iter().zip(&walls).enumerate() {
            assert_eq!(lines.len(), 2, "two lines");
            let (points, feeds) = &lines[1];
            assert_eq!(points.len(), 5);
            assert!(feeds.iter().all(|f| (f - v).abs() < 1e-6), "{v}: {feeds:?}");
            let direction = |k: usize| {
                let (x, y) = (points[k + 1][0] - points[k][0], points[k + 1][1] - points[k][1]);
                let l = x.hypot(y);
                ([x / l, y / l], l)
            };
            for (run, axis) in [(0, 0), (2, 1)] {
                let ((before, l0), (after, l1)) = (direction(run), direction(run + 1));
                assert!((after[axis] - 1.0).abs() < 1e-6 && after[1 - axis].abs() < 1e-3, "{after:?}");
                let kick = v * (after[0] - before[0]).hypot(after[1] - before[1]);
                assert!((kick - 20.0 * v / 100.0).abs() < 0.05, "{v} mm/s: {kick}");
                // Up to the speed before the bend; 0.3 s of it after it, the braking apart
                assert!(l0 >= reach_mm(*v, 2500.0, 40000.0) && l1 >= 30.0, "{l0} {l1}");
            }
            assert_eq!(p.results[i].value, *v);
        }
        // The outside lines, sampled: never closer than 4 mm to the next wall
        let sample = |points: &[[f64; 2]]| -> Vec<[f64; 2]> {
            points
                .windows(2)
                .flat_map(|s| (0..=40).map(|k| k as f64 / 40.0).map(|t| [0, 1].map(|a| s[0][a] + t * (s[1][a] - s[0][a]))).collect::<Vec<_>>())
                .collect()
        };
        for pair in walls.windows(2) {
            let (a, b) = (sample(&pair[0][1].0), sample(&pair[1][1].0));
            let closest = a.iter().flat_map(|p| b.iter().map(move |q| (p[0] - q[0]).hypot(p[1] - q[1]))).fold(f64::INFINITY, f64::min);
            assert!(closest > 4.0, "{closest}");
        }
    }

    /// The ringing test prints with the input shaping or without it: never shaped, whatever the
    /// profile and the firmware of the board say; its validation does need it
    #[test]
    fn the_ringing_prints_with_or_without_input_shaping() {
        let c = Common::default();
        let with = machine();
        let without = Machine { input_shaping: false, ..machine() };
        let setup = TestKind::Ringing.default_setup(&c);
        let unshaped = Restore { shapers: None, ..restore() };
        // The feature: off for the print, restored
        let p = plan(&with, &c, &setup, &restore()).unwrap();
        let (print, back) = split_restore(&p);
        assert!(print.contains(&"M593 F0".to_string()) && back.contains(&"M593 X F40.01 D0.15 T3".to_string()));
        // No feature: no M593 at all (the board would refuse it)
        assert_eq!(without.unavailable(TestKind::Ringing, &c.profile), None);
        assert!(!plan(&without, &c, &setup, &unshaped).unwrap().gcode.contains("M593"));
        // In the configuration, not on the board yet (nor the other way around): printed too
        assert!(check_board(&with, &c, TestKind::Ringing, false, &unshaped).errors.is_empty());
        let (m, c2) = on_board(&with, &c, &unshaped);
        assert!(!plan(&m, &c2, &setup, &unshaped).unwrap().gcode.contains("M593"));
        let (m, c2) = on_board(&without, &c, &restore());
        assert!(plan(&m, &c2, &setup, &restore()).unwrap().gcode.contains("M593 F0\n"));
        // The validation: one wall, the fastest, with the shapers of the board
        let cur = current(&with, &c, &setup, Source::Board, &restore(), Some(&restore())).unwrap();
        assert_eq!((cur.value, cur.source), (100.0, None));
        let p = validation_plan(&with, &c, &setup, &cur, &restore()).unwrap();
        assert!(p.results.len() == 1 && !p.gcode.contains("M593"));
        assert!(without.validation_unavailable(TestKind::Ringing, &c.profile).unwrap().contains("with-input-shaping"));
        assert!(!check_board(&with, &c, TestKind::Ringing, true, &unshaped).errors.is_empty());
        let off = Restore { shapers: Some([Shaper { frequency: 0.0, damping: 0.15, kind: 3 }; 2]), ..restore() };
        assert!(current(&with, &c, &setup, Source::Board, &restore(), Some(&off)).is_err());
    }

    /// What would put the ripples elsewhere is not printed: a speed the board does not reach, a
    /// flow limit that slows the wall down, corners that are stops, a bend that is a corner
    #[test]
    fn the_ringing_walls_keep_their_speed() {
        let (m, c) = (machine(), Common::default());
        let setup = TestKind::Ringing.default_setup(&c);
        let error = |m: &Machine, setup: &TestSetup, r: Restore| plan(m, &c, setup, &r).unwrap_err();
        assert!(error(&m, &setup, Restore { max_speed: Some([200.0, 90.0]), ..restore() }).contains("M203"));
        assert!(error(&m, &setup, Restore { flow_limit: Some(8.0), ..restore() }).contains("M200 L"));
        assert!(error(&Machine { chaining: false, ..m.clone() }, &setup, restore()).contains("with-motion-chaining"));
        assert!(error(&m, &TestSetup { speed: 41.0, ..setup.clone() }, restore()).contains("40"));
        let slow = TestSetup { series: Series { start: 40.0, step: 5.0, count: 2 }, ..setup.clone() };
        assert!(error(&m, &slow, restore()).contains("up to 19 mm/s"));
        // Drawn all the same
        assert!(preview(&Machine { chaining: false, ..m.clone() }, &c, &setup, &restore()).is_ok());
        // The print acceleration of the board (M204 P) makes the run up longer
        let length = |r: Restore| plan(&m, &c, &setup, &r).unwrap().results[0].max[0];
        assert!(length(Restore { print_accel: Some(500.0), ..restore() }) > length(restore()));
        // An S-curve: the time of the speed and of the jerk; short of the acceleration, the jerk's
        assert!((reach_mm(100.0, 1000.0, 40000.0) - 100.0 * (0.1 + 0.025) / 2.0).abs() < 1e-9);
        assert!((reach_mm(100.0, 2500.0, 40000.0) - 5.0).abs() < 1e-9);
    }

    /// The ripples to the shapers: the spacing at the speed of the wall gives the damped frequency
    #[test]
    fn the_ripples_give_the_shapers() {
        let ripples = |count: f64, mm: f64| Ripples { count, mm };
        // 5 ripples in 12.5 mm at 100 mm/s: 40 Hz, damped
        assert_eq!(ringing_frequency(100.0, ripples(5.0, 12.5), 0.0), Ok(Some(40.0)));
        assert_eq!(ringing_frequency(100.0, ripples(5.0, 12.5), 0.15), Ok(Some(40.5)));
        assert_eq!(ringing_frequency(100.0, Ripples::default(), 0.15), Ok(None));
        assert!(ringing_frequency(100.0, ripples(1.0, 12.5), 0.15).is_err());
        let m = machine();
        let measure = RingingMeasure { speed: 100.0, ripples: [ripples(5.0, 12.5), ripples(4.0, 8.0)], kind: None };
        // With the feature: on the board and in the configuration, the damping and the type kept
        let o = ringing_outcome(&m, &measure, &restore(), None).unwrap().unwrap();
        assert_eq!(o.commands, ["M593 X F40.5 D0.15 T3", "M593 Y F50.3 D0.1 T2", "M500"]);
        assert!(matches!(&o.config, Some(ConfigChange::Scalars(v)) if v.contains(&("DEFAULT_INPUT_SHAPING_FREQ_X", 40.5)) && v.contains(&("DEFAULT_INPUT_SHAPING_TYPE", 3.0))), "{o:?}");
        // One axis, another type
        let one = RingingMeasure { ripples: [Ripples::default(), ripples(4.0, 8.0)], kind: Some(2), ..measure };
        let o = ringing_outcome(&m, &one, &restore(), Some(&restore())).unwrap().unwrap();
        assert_eq!(o.commands, ["M593 Y F50.3 D0.1 T2", "M500"]);
        // Without it: nothing on the board, the feature and its values in the configuration
        let without = Machine { input_shaping: false, ..m.clone() };
        let unshaped = Restore { shapers: None, ..restore() };
        // (the board not read: it may have it)
        let unread = ringing_outcome(&without, &measure, &unshaped, None).unwrap().unwrap();
        assert!(unread.commands.is_empty() && unread.slicer.contains("read the board's settings"));
        let o = ringing_outcome(&without, &measure, &unshaped, Some(&unshaped)).unwrap().unwrap();
        assert!(o.commands.is_empty());
        let Some(ConfigChange::Feature("with-input-shaping", values)) = &o.config else { panic!("{o:?}") };
        assert!(values.contains(&("DEFAULT_INPUT_SHAPING_FREQ_Y", 50.6)), "{values:?}");
        // In the configuration, not flashed yet: not on the board
        assert!(ringing_outcome(&m, &measure, &restore(), Some(&unshaped)).unwrap().unwrap().commands.is_empty());
        assert_eq!(ringing_outcome(&m, &RingingMeasure::default(), &restore(), None), Ok(None));
        // Applied: the next build has the feature with the values
        let catalog = crate::test_support::real_catalog();
        let mut spec = crate::spec::BuildSpec::new("skr_mini_e3_v3", "skr_mini_e3_v3");
        spec.set_purpose(&catalog, crate::machine::Purpose::Fdm);
        spec.set_feature(&catalog, "with-input-shaping", false);
        assert!(!spec.resolve(&catalog).unwrap().has_feature("with-input-shaping"));
        spec.apply(&catalog, o.config.as_ref().unwrap());
        let r = spec.resolve(&catalog).unwrap();
        assert!(r.has_feature("with-input-shaping"));
        assert_eq!(Restore::of(&r).shapers.unwrap().map(|s| (s.frequency, s.kind)), [(40.5, 3), (50.6, 3)]);
    }

    /// The volumetric extrusion of a build at boot: off, unless `VOLUMETRIC_DEFAULT_ON`; none
    /// without the feature
    #[test]
    fn the_build_boots_with_the_volumetric_extrusion_off_unless_volumetric_default_on() {
        let catalog = crate::test_support::real_catalog();
        let mut spec = crate::spec::BuildSpec::new("skr_mini_e3_v3", "skr_mini_e3_v3");
        spec.set_purpose(&catalog, crate::machine::Purpose::Fdm);
        assert!(spec.resolve(&catalog).unwrap().has_feature("with-volumetric-extrusion"));
        let config = Restore::of(&spec.resolve(&catalog).unwrap());
        assert_eq!((config.volumetric, config.describe(Feature::Volumetric).as_deref()), (Some(false), Some("M200 S0 D1.75 L0")));
        assert!(!Machine::of(&spec.resolve(&catalog).unwrap()).volumetric_default);
        spec.overrides.insert("VOLUMETRIC_DEFAULT_ON".into(), crate::catalog::ParamValue::Scalar("true".into()));
        assert_eq!(Restore::of(&spec.resolve(&catalog).unwrap()).volumetric, Some(true));
        assert!(Machine::of(&spec.resolve(&catalog).unwrap()).volumetric_default);
        spec.set_feature(&catalog, "with-volumetric-extrusion", false);
        assert_eq!(Restore::of(&spec.resolve(&catalog).unwrap()).volumetric, None);
        assert!(!Machine::of(&spec.resolve(&catalog).unwrap()).volumetric_default);
    }

    /// The volumetric extrusion is taken only explicitly: by the test profile, or by the
    /// configuration that boots with it (`VOLUMETRIC_DEFAULT_ON`). Else the print sets `M200 S0`
    /// and its E words are filament lengths, whatever the board has; its mode is restored after
    #[test]
    fn the_volumetric_extrusion_is_taken_only_explicitly() {
        let m = Machine { volumetric_default: false, ..machine() };
        let board = Restore { volumetric: Some(true), ..restore() };
        let setup = TestKind::Flow.default_setup(&Common::default());
        let start = |p: &Plan| p.gcode.lines().filter(|l| l.starts_with("M200 S")).map(str::to_string).collect::<Vec<_>>();
        // As the configuration boots (off): lengths, the board's S1 back after the print
        let c = Common::default();
        assert_eq!(c.profile.volumetric, None);
        assert!(!m.uses(Feature::Volumetric, &c.profile) && machine().uses(Feature::Volumetric, &c.profile));
        let p = plan(&m, &c, &setup, &board).unwrap();
        assert_eq!(start(&p), ["M200 S0", "M200 S1"]);
        // The purge of a slicer (its second stroke, 12.5 mm of filament): lengths, not volumes
        let purge = |p: &Plan| {
            let line = p.gcode.lines().skip_while(|l| !l.contains("purge (intro line)")).filter(|l| l.starts_with("G1 X")).nth(1).unwrap_or_default();
            line.split_whitespace().find_map(|w| w.strip_prefix('E')).and_then(|e| e.parse::<f64>().ok()).unwrap_or_default()
        };
        assert_eq!(purge(&p), 12.5);
        // Taken explicitly: volumes with the filament of the tests, the board's mode back
        let on = Common { profile: Profile { volumetric: Some(true), ..Profile::default() }, ..Common::default() };
        let p = plan(&m, &on, &setup, &Restore { volumetric: Some(false), ..restore() }).unwrap();
        assert_eq!(start(&p), ["M200 S1 D1.75", "M200 S0 D1.75"]);
        assert!((purge(&p) - 12.5 * std::f64::consts::PI * 1.75 * 1.75 / 4.0).abs() < 1e-3, "{}", purge(&p));
        // Booting with it on: taken unless left out
        let m_on = Machine { volumetric_default: true, ..machine() };
        assert!(m_on.uses(Feature::Volumetric, &Profile::default()) && !m_on.uses(Feature::Volumetric, &Profile::NONE));
        let off = Common { profile: Profile { volumetric: Some(false), ..Profile::default() }, ..Common::default() };
        assert_eq!(start(&plan(&m_on, &off, &setup, &restore()).unwrap()), ["M200 S0", "M200 S1"]);
        // The profiles stored before were taken by default, not by a choice: read as not chosen
        let old: Profile = serde_json::from_str(r#"{"pressure_advance":true,"volumetric":true,"firmware_retraction":true,"input_shaping":false,"layer_fan":true}"#).unwrap();
        assert_eq!((old.volumetric, old.input_shaping), (None, false));
        let chosen = Profile { volumetric: Some(true), ..Profile::default() };
        assert_eq!(serde_json::from_str::<Profile>(&serde_json::to_string(&chosen).unwrap()).unwrap(), chosen);
    }

    /// A board whose volumetric extrusion differs from the one the configuration boots with (a mode
    /// kept with M500): the tests set theirs, a warning says how the board reads a slicer's E words
    #[test]
    fn the_board_check_warns_of_a_volumetric_mode_other_than_the_configuration() {
        let c = Common::default();
        let mode = |m: &Machine, on: Option<bool>| {
            let board = Restore { volumetric: on, ..restore() };
            check_board(m, &c, TestKind::Flow, false, &board).warnings.into_iter().filter(|w| w.contains("volumetric extrusion o")).collect::<Vec<_>>()
        };
        let m = Machine { volumetric_default: false, ..machine() };
        let kept_on = mode(&m, Some(true));
        assert!(kept_on.len() == 1 && kept_on[0].contains("42% of the plastic with 1.75 mm") && kept_on[0].contains("(M200 S0, saved with M500)"), "{kept_on:?}");
        assert!(mode(&m, Some(false)).is_empty() && mode(&m, None).is_empty());
        let kept_off = mode(&machine(), Some(false));
        assert!(kept_off.len() == 1 && kept_off[0].contains("(M200 S1, saved with M500)"), "{kept_off:?}");
        assert!(mode(&machine(), Some(true)).is_empty());
        // A build without it: nothing to compare
        assert!(mode(&Machine { volumetric: false, volumetric_default: false, ..machine() }, Some(true)).is_empty());
    }

    /// The ringing test prints on every printer of the catalog with its defaults, but where the
    /// head stops at every corner
    #[test]
    fn the_ringing_prints_on_every_printer() {
        let catalog = crate::test_support::real_catalog();
        let c = Common::default();
        let mut printed = Vec::new();
        for board in catalog.boards.iter().filter(|b| !b.board_features.is_empty()) {
            if !crate::machine::purpose_support(&catalog, board, crate::machine::Purpose::Fdm).is_supported() {
                continue;
            }
            let mut spec = crate::spec::BuildSpec::new(&board.id, &board.profiles[0].id);
            spec.set_purpose(&catalog, crate::machine::Purpose::Fdm);
            let r = spec.resolve(&catalog).unwrap();
            let (m, config) = (Machine::of(&r), Restore::of(&r));
            assert!(config.corner.is_some() && config.max_speed.is_some() && config.max_accel.is_some() && config.max_jerk.is_some(), "{}", board.id);
            let p = plan(&m, &c, &TestKind::Ringing.default_setup(&c), &config);
            assert_eq!(p.is_ok(), m.chaining, "{}: {:?}", board.id, p.err());
            if m.chaining {
                printed.push(board.id.as_str());
            }
        }
        assert!(printed.contains(&"skr_mini_e3_v3") && printed.contains(&"mks_robin_nano_v3_1") && printed.contains(&"skr_pico_v1"), "{printed:?}");
    }

    #[test]
    fn the_first_layer_corrects_the_bed_height() {
        let (mut m, c) = (machine(), Common::default());
        let setup = TestKind::FirstLayer.default_setup(&c);
        // Best 0.05 mm higher: the bed is 0.05 mm higher than the probe says
        let o = outcome(&m, &c, &setup, 0.05, &restore());
        assert_eq!(o.commands, vec!["M851 Z-1.45".to_string(), "M500".to_string()]);
        assert_eq!(o.config, Some(ConfigChange::Axis("DEFAULT_PROBE_OFFSET_FU", "z", -1.45)));
        // Without a probe, the home offset takes it
        m.probe = false;
        let o = outcome(&m, &c, &setup, 0.05, &restore());
        assert_eq!(o.commands, vec!["M206 Z-0.05".to_string(), "M500".to_string()]);
        // The patches are printed at their Z
        let p = plan(&m, &c, &setup, &restore()).unwrap();
        let at = |z: &str| p.gcode.lines().any(|l| l.strip_prefix("G0 Z").and_then(|r| r.split_whitespace().next()) == Some(z));
        assert!(at("0.1") && at("0.15") && at("0.3"), "{}", p.gcode);
    }

    #[test]
    fn restore_reads_the_report() {
        let report = crate::console::parse_report(&[
            "echo:  M207 S2.5 F1800.0 Z0.2",
            "echo:  M900 K0.04",
            "echo:  M200 S0 D1.75 L15.00",
            "echo:  M851 X0.0 Y0.0 Z-1.2",
        ]);
        let r = Restore::default().with_report(&report);
        assert_eq!(r.retract, Some([2.5, 30.0, 0.2]));
        assert_eq!((r.pa_k, r.volumetric, r.flow_limit, r.probe_z), (Some(0.04), Some(false), Some(15.0), Some(-1.2)));
        // The shaper of each axis (a line each), the filament, the flow; what is not reported is
        // not there
        let report = crate::console::parse_report(&[
            "echo:; Filament settings (Disabled):",
            "echo:  M200 S0 D2.85 L0.00",
            "echo:  M220 S100 ; M221 S95",
            "echo:; Input Shaping:",
            "echo:  M593 X F40.01 D0.15 T3",
            "echo:  M593 Y F55.50 D0.100 T2",
        ]);
        let r = Restore::board(&report);
        assert_eq!(r.shapers, Some([Shaper { frequency: 40.01, damping: 0.15, kind: 3 }, Shaper { frequency: 55.5, damping: 0.1, kind: 2 }]));
        assert_eq!((r.filament, r.flow, r.pa_k, r.retract), (Some(2.85), Some(95.0), None, None));
        assert!(r.has(Feature::Volumetric) && r.has(Feature::InputShaping) && !r.has(Feature::PressureAdvance) && !r.has(Feature::FirmwareRetraction));
        assert_eq!(r.describe(Feature::Volumetric).as_deref(), Some("M200 S0 D2.85 L0"));
        assert_eq!(r.describe(Feature::InputShaping).as_deref(), Some("M593 X F40.01 D0.15 T3 (ZVD) · M593 Y F55.5 D0.1 T2 (MZV)"));
        assert_eq!(r.describe(Feature::PressureAdvance), None);
    }

    /// The commands of a G-code before its `; restore` comment, and after it
    fn split_restore(p: &Plan) -> (Vec<String>, Vec<String>) {
        let (print, restore) = p.gcode.split_once("; restore\n").unwrap();
        (command_lines(print), command_lines(restore))
    }

    /// Checks the retractions of a print made of E moves: each one given back as it was before the
    /// next extruded line (the last one, at the end, left). The end retraction, the last E move of
    /// the print, is not one of them (see [Writer::end_retract])
    fn e_move_retractions(commands: &[String]) -> Vec<(f64, f64)> {
        let mut pending: Option<String> = None;
        let mut out = Vec::new();
        let end = commands.iter().rposition(|l| l.starts_with("G1 ") && l.contains(" E")).filter(|i| commands[*i].starts_with("G1 E-"));
        for (i, line) in commands.iter().enumerate() {
            let words: Vec<&str> = line.split_whitespace().collect();
            if words[0] != "G1" || Some(i) == end {
                continue;
            }
            let e = words.iter().find_map(|w| w.strip_prefix('E'));
            let xy = words.iter().any(|w| w.starts_with('X') || w.starts_with('Y'));
            match (e, xy) {
                (Some(e), false) if e.starts_with('-') => {
                    assert!(pending.is_none(), "retracted twice: {line}");
                    let f: f64 = words.iter().find_map(|w| w.strip_prefix('F')).unwrap().parse().unwrap();
                    out.push((e[1..].parse().unwrap(), f / 60.0));
                    pending = Some(e[1..].to_string());
                }
                (Some(e), false) => assert_eq!(pending.take().as_deref(), Some(e), "recovered what was not retracted: {line}"),
                (Some(_), true) => assert!(pending.is_none(), "extruded while retracted: {line}"),
                _ => {}
            }
        }
        out
    }

    /// Every profile (the 16 of them), every test and variable: printed within the bed, what the
    /// profile leaves out off for the print and restored after it, what it takes as the board has it
    #[test]
    fn every_profile_prints_every_test() {
        let m = machine();
        let r = restore();
        for bits in 0..32u8 {
            let profile = Profile {
                pressure_advance: bits & 1 != 0,
                volumetric: Some(bits & 2 != 0),
                firmware_retraction: bits & 4 != 0,
                input_shaping: bits & 8 != 0,
                layer_fan: bits & 16 != 0,
            };
            let c = Common { profile, ..Common::default() };
            for kind in TestKind::ALL {
                for variable in kind.variables() {
                    let mut setup = kind.default_setup(&c);
                    setup.variable = *variable;
                    setup.series = variable.default_series(&c);
                    let p = match plan(&m, &c, &setup, &r) {
                        Ok(p) => p,
                        Err(e) => {
                            // Only the pressure advance test needs its feature in the profile, and
                            // the bridges at different fan speeds the fan
                            assert!(
                                (kind == TestKind::PressureAdvance && !profile.pressure_advance)
                                    || (*variable == Variable::BridgeFan && !profile.layer_fan),
                                "{profile:?} {kind:?} {variable:?}: {e}"
                            );
                            continue;
                        }
                    };
                    let what = format!("{profile:?} {kind:?} {variable:?}");
                    let minutes = p.print_s / 60.0;
                    assert!((1.5..=8.0).contains(&minutes), "{what}: {minutes:.1} min");
                    for [x, y, z] in positions(&p.gcode) {
                        assert!((0.0..=220.0).contains(&x) && (0.0..=220.0).contains(&y) && (0.0..=220.0).contains(&z), "{what}: X{x} Y{y} Z{z}");
                    }
                    let (print, back) = split_restore(&p);
                    let has = |lines: &[String], l: &str| lines.iter().any(|x| x == l);
                    let before_homing: Vec<String> = print.iter().take_while(|l| *l != "G28").cloned().collect();
                    // The heaters set to their targets before the homing, the same the waits ask
                    // after it (no preheat)
                    let target = |lines: &[String], prefix: &str| lines.iter().find_map(|l| l.strip_prefix(prefix)).map(str::to_string);
                    assert_eq!(target(&before_homing, "M104 S"), target(&print, "M109 S"), "{what}");
                    assert_eq!(target(&before_homing, "M140 S"), target(&print, "M190 S"), "{what}");
                    // Pressure advance: K0 for the print when left out, the board's after it
                    assert_eq!(has(&before_homing, "M900 K0"), !profile.pressure_advance, "{what}");
                    assert_eq!(has(&back, "M900 K0.05"), !profile.pressure_advance || kind == TestKind::PressureAdvance, "{what}");
                    // Input shaping: off for the print when left out (always for the ringing it
                    // cancels), each axis back after it
                    let shaped = profile.input_shaping && kind != TestKind::Ringing;
                    assert_eq!(has(&print, "M593 F0"), !shaped, "{what}");
                    assert_eq!(has(&back, "M593 X F40.01 D0.15 T3") && has(&back, "M593 Y F55.5 D0.1 T2"), !shaped, "{what}");
                    // The corners and the feed rate, only changed by the ringing
                    assert_eq!(has(&back, "M205 X7") && has(&back, "M220 S100"), kind == TestKind::Ringing, "{what}");
                    assert_eq!(print.iter().any(|l| l.starts_with("M205") || l.starts_with("M220")), kind == TestKind::Ringing, "{what}");
                    // Volumetric E words with the filament of the tests, or filament lengths
                    let mode = if profile.volumetric == Some(true) { "M200 S1 D1.75" } else { "M200 S0" };
                    assert!(has(&print, mode), "{what}");
                    assert!(back.last().is_some_and(|l| l.starts_with("M200 S1")), "{what}: {back:?}");
                    // Retractions: the firmware's, or E moves recovered as they were
                    let retractions = e_move_retractions(&print);
                    match profile.firmware_retraction {
                        true => assert!(has(&print, "G10") && retractions.is_empty(), "{what}"),
                        false => assert!(!has(&print, "G10") && !retractions.is_empty() && !print.iter().any(|l| l.starts_with("M207")), "{what}"),
                    }
                    // The layer fan: never on when left out (only turned off); on over the bridges
                    let fan_on = print.iter().any(|l| l.starts_with("M106"));
                    assert!(has(&print, "M107"), "{what}");
                    match profile.layer_fan {
                        false => assert!(!fan_on, "{what}"),
                        true => assert_eq!(fan_on, kind != TestKind::FirstLayer, "{what}"),
                    }
                    // A cancel restores the same
                    assert!(back.iter().all(|l| p.cancel_commands().contains(l)), "{what}");
                }
            }
        }
    }

    /// The retraction test without the firmware retraction: each pair of pillars retracts with E
    /// moves of its length (a volume with the volumetric extrusion) or speed, and its outcome goes
    /// to the slicer
    #[test]
    fn the_retraction_test_without_firmware_retraction() {
        let m = machine();
        for (volumetric, firmware_built) in [(false, true), (true, true), (false, false)] {
            let mut m = m.clone();
            m.firmware_retraction = firmware_built;
            let mut c = Common::default();
            c.profile.firmware_retraction = false;
            c.profile.volumetric = Some(volumetric);
            let area = if volumetric { PI * 1.75 * 1.75 / 4.0 } else { 1.0 };
            let setup = TestKind::Retraction.default_setup(&c);
            let p = plan(&m, &c, &setup, &restore()).unwrap();
            let retractions = e_move_retractions(&p.commands());
            for length in setup.series.values() {
                let e = (length * area * 1e4).round() / 1e4;
                assert!(retractions.iter().any(|(r, f)| (r - e).abs() < 1e-9 && (f - c.retract_speed).abs() < 1e-9), "{volumetric} {length}: {retractions:?}");
            }
            assert!(!p.gcode.contains("M207") && !p.gcode.contains("G10"));
            let o = outcome(&m, &c, &setup, 1.2, &restore());
            assert!(o.commands.is_empty() && o.config.is_none() && o.slicer.contains("1.2 mm"), "{o:?}");
            // Its speed: the length held, the one of the test settings
            let mut setup = setup.clone();
            setup.variable = Variable::RetractSpeed;
            setup.series = Variable::RetractSpeed.default_series(&c);
            let p = plan(&m, &c, &setup, &restore()).unwrap();
            let retractions = e_move_retractions(&p.commands());
            for speed in setup.series.values() {
                assert!(retractions.iter().any(|(r, f)| (r - c.retract * area).abs() < 1e-3 && (f - speed).abs() < 1e-9), "{volumetric} {speed}: {retractions:?}");
            }
        }
        // With the firmware's: M207 per pair, its outcome to the board
        let c = Common::default();
        let setup = TestKind::Retraction.default_setup(&c);
        assert_eq!(outcome(&m, &c, &setup, 1.2, &restore()).commands, ["M207 S1.2", "M500"]);
    }

    /// A validation prints a single result at the current value: the board's, the configuration's
    /// or the test settings'; it restores the board's after it
    /// What a test prints is drawn even when it cannot be printed: a feature the build lacks, a
    /// temperature of the material out of what the build accepts
    #[test]
    fn the_preview_draws_what_cannot_be_printed() {
        let lacking = Machine { pressure_advance: false, volumetric: false, ..machine() };
        let c = Common::default();
        let current = Current { value: 0.05, held: None, source: None };
        for kind in TestKind::ALL {
            let setup = kind.default_setup(&c);
            let p = preview(&lacking, &c, &setup, &restore()).unwrap_or_else(|e| panic!("{kind:?}: {e}"));
            assert_eq!(p.results.len(), setup.series.count, "{kind:?}");
            let current = Current { value: setup.series.start, ..current };
            assert_eq!(validation_preview(&lacking, &c, &setup, &current, &restore()).unwrap().results.len(), 1, "{kind:?}");
        }
        let pa = TestKind::PressureAdvance.default_setup(&c);
        assert!(plan(&lacking, &c, &pa, &restore()).is_err());
        // Where it can be printed, the preview is the plan
        let flow = TestKind::Flow.default_setup(&c);
        assert_eq!(preview(&machine(), &c, &flow, &restore()).unwrap().parts, plan(&machine(), &c, &flow, &restore()).unwrap().parts);
        // A hot-end hotter than the build accepts: not printed, drawn
        let hot = Common { hot_end: 400.0, ..Common::default() };
        assert!(plan(&machine(), &hot, &flow, &restore()).is_err());
        assert!(preview(&machine(), &hot, &flow, &restore()).is_ok());
    }

    #[test]
    fn validations_print_one_result_at_the_current_value() {
        let m = machine();
        let c = Common::default();
        let board = Restore { pa_k: Some(0.04), retract: Some([0.6, 40.0, 0.0]), ..restore() };
        let config = restore();
        let validate = |kind: TestKind, source: Source, board: &Restore| -> Result<(Current, Plan), String> {
            let setup = kind.default_setup(&c);
            let current = current(&m, &c, &setup, source, &config, Some(board))?;
            let p = validation_plan(&m, &c, &setup, &current, board)?;
            assert_eq!(p.results.len(), 1, "{kind:?}");
            assert!(p.gcode.starts_with("; Printhor Studio validation"), "{kind:?}");
            Ok((current, p))
        };
        // Pressure advance: the board's K, or the configuration's for the print; the board's after
        let (cur, p) = validate(TestKind::PressureAdvance, Source::Board, &board).unwrap();
        assert_eq!((cur.value, cur.source), (0.04, Some(Source::Board)));
        assert!(p.gcode.contains("M900 K0.04\n") && p.gcode.ends_with("M900 K0.04\nM221 S100\nM200 S1 D1.75\n"), "{}", p.gcode);
        let (cur, p) = validate(TestKind::PressureAdvance, Source::Configuration, &board).unwrap();
        assert_eq!(cur.value, 0.05);
        assert!(p.gcode.contains("M900 K0.05\n") && split_restore(&p).1.contains(&"M900 K0.04".to_string()));
        // K0: nothing to see
        assert!(validate(TestKind::PressureAdvance, Source::Board, &Restore { pa_k: Some(0.0), ..board.clone() }).is_err());
        // The firmware retraction: the length and the speed of the source
        let (cur, p) = validate(TestKind::Retraction, Source::Board, &board).unwrap();
        assert_eq!((cur.value, cur.held), (0.6, Some(40.0)));
        assert!(p.gcode.contains("M207 S0.6 F2400\n") && p.gcode.contains("M207 S0.6 F2400 Z0\n"));
        let (_, p) = validate(TestKind::Retraction, Source::Configuration, &board).unwrap();
        assert!(p.gcode.contains("M207 S0.8 F2100\n") && p.gcode.contains("M207 S0.6 F2400 Z0\n"));
        // Without it: the test settings' E moves, whatever the source asked
        let c2 = Common { profile: Profile { firmware_retraction: false, ..Profile::default() }, ..c.clone() };
        let setup = TestKind::Retraction.default_setup(&c2);
        assert!(sources(&m, &c2, &setup).is_empty());
        let cur = current(&m, &c2, &setup, Source::Board, &config, None).unwrap();
        assert_eq!((cur.value, cur.held, cur.source), (1.0, Some(35.0), None));
        let p = validation_plan(&m, &c2, &setup, &cur, &board).unwrap();
        assert!(e_move_retractions(&p.commands()).iter().all(|(r, f)| (r - 2.4053).abs() < 1e-3 && *f == 35.0));
        // The maximum flow: the board's limit (not in the configuration), none is nothing to see
        let (cur, p) = validate(TestKind::MaxFlow, Source::Configuration, &board).unwrap();
        assert_eq!((cur.value, cur.source), (12.0, Some(Source::Board)));
        assert!(p.gcode.contains("result 1: 12 mm3/s") && p.gcode.ends_with("M200 S1 D1.75 L12\n"));
        assert!(validate(TestKind::MaxFlow, Source::Board, &Restore { flow_limit: Some(0.0), ..board.clone() }).is_err());
        // The first layer: the board's offset (0), or the configuration's over it
        let (cur, _) = validate(TestKind::FirstLayer, Source::Board, &board).unwrap();
        assert_eq!(cur.value, 0.0);
        let (cur, p) = validate(TestKind::FirstLayer, Source::Configuration, &Restore { probe_z: Some(-1.55), ..board.clone() }).unwrap();
        assert_eq!(cur.value, 0.05);
        assert!(p.gcode.contains("G0 Z0.25"), "{}", p.gcode);
        // The test settings: the temperature of the material, the bridges
        let (cur, p) = validate(TestKind::Temperature, Source::Board, &board).unwrap();
        assert_eq!((cur.value, cur.source), (210.0, None));
        assert!(p.gcode.contains("M109 S210\n") && !p.gcode.contains("M109 R"));
        let (cur, _) = validate(TestKind::Bridging, Source::Board, &board).unwrap();
        assert_eq!(cur.value, 100.0);
        // The board's flow (M221), 100% in the configuration
        let (cur, p) = validate(TestKind::Flow, Source::Board, &Restore { flow: Some(95.0), ..board.clone() }).unwrap();
        assert_eq!(cur.value, 95.0);
        assert!(p.gcode.contains("M221 S95\n") && p.gcode.contains("M221 S95\nM200"));
        // The board not read: its values are not known (but its own Z offset)
        let setup = TestKind::PressureAdvance.default_setup(&c);
        assert!(current(&m, &c, &setup, Source::Board, &config, None).is_err());
        assert!(current(&m, &c, &setup, Source::Configuration, &config, None).is_ok());
        assert!(current(&m, &c, &TestKind::FirstLayer.default_setup(&c), Source::Board, &config, None).is_ok());
        // What the build or the profile lacks
        let c3 = Common { profile: Profile { pressure_advance: false, ..Profile::default() }, ..c.clone() };
        let cur = Current { value: 0.05, held: None, source: Some(Source::Board) };
        assert!(validation_plan(&m, &c3, &TestKind::PressureAdvance.default_setup(&c3), &cur, &board).is_err());
        let m2 = Machine { volumetric: false, ..m.clone() };
        assert!(validation_plan(&m2, &c, &TestKind::MaxFlow.default_setup(&c), &Current { value: 12.0, ..cur }, &board).is_err());
    }

    /// The board must have what the test needs and the profile takes; what it lacks and the
    /// profile leaves out is not sent
    #[test]
    fn the_board_must_have_what_the_test_takes() {
        let m = machine();
        let c = Common::default();
        let mut board = restore();
        assert_eq!(check_board(&m, &c, TestKind::Flow, false, &board), BoardCheck::default());
        // A firmware without pressure advance: the profile takes it
        board.pa_k = None;
        let check = check_board(&m, &c, TestKind::Flow, false, &board);
        assert!(check.errors.len() == 1 && check.errors[0].contains("M900"), "{check:?}");
        // Left out: no M900 at all (the board would refuse it)
        let c2 = Common { profile: Profile { pressure_advance: false, ..Profile::default() }, ..c.clone() };
        assert!(check_board(&m, &c2, TestKind::Flow, false, &board).errors.is_empty());
        let (m2, c2) = on_board(&m, &c2, &board);
        let p = plan(&m2, &c2, &TestKind::Flow.default_setup(&c2), &board).unwrap();
        assert!(!p.gcode.contains("M900"));
        // The maximum flow validates M200 L: a firmware without volumetric extrusion cannot, its
        // calibration can (E words as filament lengths)
        let board = Restore { volumetric: None, filament: None, flow_limit: None, ..restore() };
        let c3 = Common { profile: Profile { volumetric: Some(false), ..Profile::default() }, ..c.clone() };
        assert!(check_board(&m, &c3, TestKind::MaxFlow, false, &board).errors.is_empty());
        assert!(!check_board(&m, &c3, TestKind::MaxFlow, true, &board).errors.is_empty());
        // Off on the board: warnings
        let board = Restore { pa_k: Some(0.0), shapers: Some([Shaper { frequency: 0.0, damping: 0.1, kind: 0 }; 2]), filament: Some(2.85), ..restore() };
        let check = check_board(&m, &c, TestKind::Flow, false, &board);
        assert!(check.errors.is_empty() && check.warnings.len() == 3, "{check:?}");
        assert!(check_board(&m, &c, TestKind::PressureAdvance, false, &board).warnings.len() == 2);
        // On the board, not in the configuration: a warning, left out of the print as the
        // configuration lacks it (turned off and restored)
        let m4 = Machine { input_shaping: false, volumetric: false, ..m.clone() };
        let check = check_board(&m4, &c, TestKind::Flow, false, &restore());
        assert!(check.errors.is_empty() && check.warnings.len() == 2 && check.warnings[1].contains("M593 X F40.01"), "{check:?}");
        let (m5, c5) = on_board(&m4, &c, &restore());
        assert!(m5.input_shaping && m5.volumetric && !c5.profile.input_shaping && c5.profile.volumetric == Some(false) && c5.profile.pressure_advance);
        let p = plan(&m5, &c5, &TestKind::MaxFlow.default_setup(&c5), &restore()).unwrap();
        let (print, back) = split_restore(&p);
        // The board's volumetric E words off (the E words are filament lengths), its flow limit off
        assert!(["M200 S0", "M200 L0", "M593 F0"].iter().all(|l| print.contains(&l.to_string())), "{print:?}");
        assert!(back.contains(&"M200 S1 L12".to_string()) && back.contains(&"M593 Y F55.5 D0.1 T2".to_string()), "{back:?}");
    }
}
