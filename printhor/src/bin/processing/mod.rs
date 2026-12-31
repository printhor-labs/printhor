//! GCode input parsing and processing
mod gcode_multiplexed_io;
mod gcode_parser;
mod gcode_processor;
#[cfg(feature = "grbl-compat")]
pub(crate) mod grbl;
pub mod halt;
#[cfg(feature = "with-eeprom")]
pub mod settings_store;
#[cfg(feature = "dialect-rs274ngc")]
pub mod rs274;
#[cfg(feature = "with-cutter-comp")]
mod cutter_comp;
#[cfg(feature = "with-gcode-params")]
pub mod params;
#[cfg(all(feature = "with-gcode-params", any(feature = "with-print-job", test)))]
pub mod flow;
#[cfg(all(feature = "dialect-rs274ngc", feature = "with-homing", feature = "with-z-axis"))]
pub(crate) mod probing;

pub use gcode_parser::{GCodeLineParser, GCodeLineParserError, ParseFailure};
pub use gcode_processor::GCodeProcessor;
pub use halt::HaltReason;
/// The extruder selected by `T<n>` (the simulator telemetry reports it)
#[cfg(all(feature = "wasm", feature = "with-e-axis", any(feature = "with-hot-end", multi_extruder)))]
pub use gcode_processor::active_extruder;
pub(crate) use gcode_processor::EchoWords;
pub use gcode_processor::LineBuf;
#[cfg(feature = "grbl-compat")]
pub(crate) use gcode_processor::FIXED3_LEN;
#[cfg(feature = "grbl-compat")]
pub use grbl::GrblCmd;
#[cfg(laser_spindle_tool)]
pub use gcode_processor::{LASER_SPINDLE_TOOL, laser_spindle_selected};
#[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))]
pub(crate) use gcode_processor::M105_CAPACITY;
#[cfg(feature = "with-fan-extra-1")]
pub use gcode_processor::{fan_extra1_power, FAN_EXTRA1_AUTO_POWER, FAN_EXTRA1_MANUAL_POWER};
/// Whether a heater is on: the machine in use (see the idle release of the stepper task)
#[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))]
pub use gcode_processor::HEATERS_ON;
/// The drivers wait it after the power on at boot (see `task_trinamic`)
#[cfg(all(feature = "with-ps-on", feature = "with-ps-on-default-on", feature = "with-motion", feature = "with-trinamic"))]
pub(crate) use gcode_processor::PSU_POWERUP_DELAY_MS;

pub use gcode_multiplexed_io::{GCodeMultiplexedInputStream, InputEvent};
#[cfg(feature = "dialect-rs274ngc")]
pub use gcode_multiplexed_io::TURN;
#[cfg(any(
    feature = "with-serial-usb",
    feature = "with-serial-port-1",
    host_port_2,
    feature = "with-print-job"
))]
pub use gcode_multiplexed_io::GCodeInputStream;
use printhor_hwa_common::math::{Real, TVector};
#[allow(unused_imports)] // Unused when no axis is enabled
use printhor_hwa_common::CoordSel;
use printhor_hwa_common::EventStatus;
use strum::{AsRefStr, VariantNames};

#[cfg_attr(feature = "with-defmt", derive(defmt::Format))]
#[cfg_attr(feature = "native", derive(Debug))]
#[allow(unused)]
pub enum CodeExecutionSuccess {
    /// Immediately executed
    OK,
    /// Immediately executed and reported
    CONSUMED,
    /// Queued but assumed it will be executed not too long, so practically same as OK
    QUEUED,
    /// Executed but it will take time to get a final response. EventStatus contains the needed flags to wait for
    DEFERRED(EventStatus),
}

#[cfg_attr(feature = "with-defmt", derive(defmt::Format))]
#[derive(PartialEq, Debug)]
pub enum CodeExecutionFailure {
    /// Cannot perform because there is the same or something else running
    BUSY,
    /// Generic internal error
    ERR,
    /// Cannot perform because requires homing before
    HomingRequired,
    /// Cannot perform because requires homing before
    PowerRequired,
    /// Specific internal error: Numerical computation issue (division by 0, sqrt(x<0) or any other kind of ambiguity)
    NumericalError,
    /// The GCode is considered, but not yet implemented
    NotYetImplemented,
    /// Refused: the start-up failed and the firmware cannot recover from it (see
    /// `hwa::raise_init_failure`)
    InitFailure,
    /// Refused: the machine is halted (alarm mode, see [halt]). The refusal already said so (with
    /// the reason of the halt): no failure report follows it, only the answer
    Halted,
    /// Refused with a GRBL error code (`grbl-compat`, see `processing::grbl::error`)
    #[cfg(feature = "grbl-compat")]
    Grbl(u8),
}

pub type CodeExecutionResult = Result<CodeExecutionSuccess, CodeExecutionFailure>;

#[derive(Clone, Debug)]
#[cfg_attr(test, derive(PartialEq))]
pub struct S {
    pub s: Option<Real>,
}

impl S {
    pub const fn new() -> Self {
        Self { s: None }
    }
}

impl Default for S {
    fn default() -> Self {
        Self::new()
    }
}

#[derive(Clone, Debug)]
#[cfg_attr(test, derive(PartialEq))]
pub struct SJ {
    pub s: Option<Real>,
    /// The jerk of every motion axis (the extruder excluded)
    pub j: Option<Real>,
    /// The jerk per axis (`E X Y Z...`), applied after `J`. The `J` word is always the jerk of every
    /// motion axis (the J axis included), so `J` first and then the other axes leaves each axis at
    /// its own value
    pub axes: EXYZ,
}

impl SJ {
    pub const fn new() -> Self {
        Self { s: None, j: None, axes: EXYZ::new() }
    }
}

impl Default for SJ {
    fn default() -> Self {
        Self::new()
    }
}

#[derive(Clone, Debug)]
#[cfg_attr(test, derive(PartialEq))]
pub struct N {
    pub n: Option<Real>,
}

impl N {
    pub const fn new() -> Self {
        Self { n: None }
    }
}

impl Default for N {
    fn default() -> Self {
        Self::new()
    }
}

/// The words of `M114`: `H` (printhor), then the axes homed. Only when asked: hosts and displays
/// poll `M114` and show every `echo:` line they do not know (a BTT TFT pops each one up)
#[derive(Clone, Debug)]
#[cfg_attr(test, derive(PartialEq))]
pub struct H {
    /// `H`: the axes homed after the position (`echo:Homed axes: X Y Z`, or `none`)
    pub h: bool,
}

impl H {
    pub const fn new() -> Self {
        Self { h: false }
    }
}

impl Default for H {
    fn default() -> Self {
        Self::new()
    }
}

/// Declares a simple GCode argument holder made of optional [Real] words.
macro_rules! gcode_args {
    ($(#[$meta:meta])* $name:ident { $($field:ident),+ $(,)? }) => {
        $(#[$meta])*
        #[derive(Clone, Debug, Default)]
        #[cfg_attr(test, derive(PartialEq))]
        pub struct $name {
            $(pub $field: Option<Real>,)+
        }

        impl $name {
            pub const fn new() -> Self {
                Self { $($field: None,)+ }
            }
        }
    };
}

gcode_args!(
    /// `S` and `P` words. Used by G4 (S=seconds, P=milliseconds) and M302 (S=min temp, P=allow
    /// cold extrusion)
    SP { s, p }
);

gcode_args!(
    /// M106 words: `S`=power [0-255], `P`=fan index, `D`=dynamic power of the layer fan (`D1` on:
    /// `S` is then its minimum, rising with the speed; `D0` off. It persists until changed, see
    /// `hwa::controllers::adaptive_fan_thousandths`)
    SPD { s, p, d }
);

gcode_args!(
    /// M220 feed rate percentage: `S`=percentage, `B`=back up the current one, `R`=restore the
    /// backed up one (`B` and `R` are flags: any value, or none, sets them)
    SBR { s, b, r }
);

gcode_args!(
    /// M221 flow percentage: `S`=percentage, `T`=extruder index
    ST { s, t }
);

gcode_args!(
    /// `S` and `R` words. Used by M109/M190 (S=wait while heating, R=wait heating and cooling)
    SR { s, r }
);

gcode_args!(
    /// M109 with more than one extruder: [SR] and `T`=extruder (the active one without it)
    SRT { s, r, t }
);

gcode_args!(
    /// M301 with more than one extruder: [PID] and `E`=extruder (0 without it)
    EPID { e, p, i, d }
);

cfg_if::cfg_if! {
    if #[cfg(multi_extruder)] {
        /// The words of M104: `S`, and `T` (the extruder) with more than one
        pub type HotEndS = ST;
        /// The words of M109: `S` and `R`, and `T` (the extruder) with more than one
        pub type HotEndSR = SRT;
        /// The words of M301: the PID constants, and `E` (the extruder) with more than one
        pub type HotEndPID = EPID;
    }
    else {
        /// The words of M104: `S`, and `T` (the extruder) with more than one
        pub type HotEndS = S;
        /// The words of M109: `S` and `R`, and `T` (the extruder) with more than one
        pub type HotEndSR = SR;
        /// The words of M301: the PID constants, and `E` (the extruder) with more than one
        pub type HotEndPID = PID;
    }
}

gcode_args!(
    /// `P` and `R` words. Used by M73 (P=progress percentage, R=remaining minutes)
    PR { p, r }
);

gcode_args!(
    /// PID constants (M301 hot-end, M304 hot-bed)
    PID { p, i, d }
);

gcode_args!(
    /// M303 PID autotune: `E`=heater index (-1 = bed, -2 = chamber), `S`=target temperature, `C`=cycles,
    /// `U`=use (apply) the result (a flag: `U` alone is `U1`)
    ESC { e, s, c, u }
);

gcode_args!(
    /// M204 acceleration: `S`=print and travel, `P`=print, `R`=retract (extruder-only moves),
    /// `T`=travel (all in world units/s²)
    SPRT { s, p, r, t }
);

gcode_args!(
    /// M207/M208 firmware retraction: `S`=length, `F`=feed rate (world units/min), `Z`=z-hop
    SFZ { s, f, z }
);

gcode_args!(
    /// M420 bed leveling: `S`=apply the mesh (1) or not (0), `V`=report the mesh (a flag, also with
    /// a value), `Z`=fade height (world units, 0: no fade)
    SVZ { s, v, z }
);

gcode_args!(
    /// M200 volumetric extrusion: `D`=filament diameter (`D0` disables), `S`=enable (1) or
    /// disable (0), `L`=volumetric flow limit (world units³/s, 0 = unlimited), `T`=extruder index
    DSLT { d, s, l, t }
);

#[cfg(feature = "with-pressure-advance")]
gcode_args!(
    /// M900 pressure advance: `K`=factor (seconds, 0 disables it), `T`=extruder index
    KT { k, t }
);

#[cfg(feature = "with-pressure-advance")]
gcode_args!(
    /// M572 pressure advance (RepRapFirmware, Prusa): `S`=factor (seconds, 0 disables it),
    /// `D`=extruder index
    DS { d, s }
);

#[cfg(feature = "with-input-shaping")]
gcode_args!(
    /// M593 input shaping: `F`=frequency (Hz, 0 disables it), `D`=damping ratio, `T`=type (0 ZV,
    /// 1 EI, 2 MZV, 3 ZVD); `X`, `Y`: the axes set (flags: none means both)
    DFTXY { d, f, t, x, y }
);

#[cfg(laser_spindle_tool)]
gcode_args!(
    /// M218 tool offset: `T`=tool (the laser/spindle, its index by default), `X`, `Y`, `Z`=its tip
    /// relative to the probe, or to the nozzle tip without a probe (world units)
    TXYZ { t, x, y, z }
);

/// Arc move (G2/G3) in the selected plane (G17 XY, G18 ZX, G19 YZ).
///
/// `I`, `J` and `K` are the center offsets along X, Y and Z relative to the start point (those of
/// the axes of the plane: I/J, K/I or J/K). `R` is the radius (alternative form). The coordinate of
/// the axis normal to the plane, when given, makes it a helix
#[cfg(all(feature = "with-arcs", feature = "with-motion"))]
#[derive(Clone, Debug)]
#[cfg_attr(test, derive(PartialEq))]
pub struct ARC {
    pub coords: EFSXYZ,
    pub i: Option<Real>,
    pub j: Option<Real>,
    pub k: Option<Real>,
    pub r: Option<Real>,
}

#[cfg(all(feature = "with-arcs", feature = "with-motion"))]
impl ARC {
    pub const fn new() -> Self {
        Self {
            coords: EFSXYZ::new(),
            i: None,
            j: None,
            k: None,
            r: None,
        }
    }
}

#[cfg(all(feature = "with-arcs", feature = "with-motion"))]
impl Default for ARC {
    fn default() -> Self {
        Self::new()
    }
}

/// Cubic Bézier spline move (G5) in the XY plane (only with G17, as LinuxCNC).
///
/// `I`/`J`: offset of the first control point relative to the start point. `P`/`Q`: offset of the
/// second control point relative to the end point.
#[cfg(all(feature = "with-beziers", feature = "with-motion"))]
#[derive(Clone, Debug)]
#[cfg_attr(test, derive(PartialEq))]
pub struct BEZIER {
    pub coords: EFSXYZ,
    pub i: Option<Real>,
    pub j: Option<Real>,
    pub p: Option<Real>,
    pub q: Option<Real>,
}

#[cfg(all(feature = "with-beziers", feature = "with-motion"))]
impl BEZIER {
    pub const fn new() -> Self {
        Self {
            coords: EFSXYZ::new(),
            i: None,
            j: None,
            p: None,
            q: None,
        }
    }
}

#[cfg(all(feature = "with-beziers", feature = "with-motion"))]
impl Default for BEZIER {
    fn default() -> Self {
        Self::new()
    }
}

#[derive(Clone, Debug)]
#[cfg_attr(test, derive(PartialEq))]
pub struct EXYZ {
    #[cfg(feature = "with-e-axis")]
    pub e: Option<Real>,
    //
    #[cfg(feature = "with-x-axis")]
    pub x: Option<Real>,
    #[cfg(feature = "with-y-axis")]
    pub y: Option<Real>,
    #[cfg(feature = "with-z-axis")]
    pub z: Option<Real>,
    //
    #[cfg(feature = "with-a-axis")]
    pub a: Option<Real>,
    #[cfg(feature = "with-b-axis")]
    pub b: Option<Real>,
    #[cfg(feature = "with-c-axis")]
    pub c: Option<Real>,
    //
    #[cfg(feature = "with-i-axis")]
    pub i: Option<Real>,
    #[cfg(feature = "with-j-axis")]
    pub j: Option<Real>,
    #[cfg(feature = "with-k-axis")]
    pub k: Option<Real>,
    //
    #[cfg(feature = "with-u-axis")]
    pub u: Option<Real>,
    #[cfg(feature = "with-v-axis")]
    pub v: Option<Real>,
    #[cfg(feature = "with-w-axis")]
    pub w: Option<Real>,
}

impl EXYZ {
    pub const fn new() -> Self {
        Self {
            #[cfg(feature = "with-e-axis")]
            e: None,
            //
            #[cfg(feature = "with-x-axis")]
            x: None,
            #[cfg(feature = "with-y-axis")]
            y: None,
            #[cfg(feature = "with-z-axis")]
            z: None,
            //
            #[cfg(feature = "with-a-axis")]
            a: None,
            #[cfg(feature = "with-b-axis")]
            b: None,
            #[cfg(feature = "with-c-axis")]
            c: None,
            //
            #[cfg(feature = "with-i-axis")]
            i: None,
            #[cfg(feature = "with-j-axis")]
            j: None,
            #[cfg(feature = "with-k-axis")]
            k: None,
            //
            #[cfg(feature = "with-u-axis")]
            u: None,
            #[cfg(feature = "with-v-axis")]
            v: None,
            #[cfg(feature = "with-w-axis")]
            w: None,
        }
    }
}

impl Default for EXYZ {
    fn default() -> Self {
        Self::new()
    }
}

/// The words of `G28`: the axes to home (flags, see [EXYZ]) and `O`, as Marlin's: home only when
/// the position is not known (an axis the homing finds is not homed), else nothing moves
#[derive(Clone, Debug)]
#[cfg_attr(test, derive(PartialEq))]
pub struct OEXYZ {
    /// `O`: nothing to do when every axis the homing finds is homed already
    pub o: bool,
    /// The axes given: none means all of them
    pub axes: EXYZ,
}

impl OEXYZ {
    pub const fn new() -> Self {
        Self { o: false, axes: EXYZ::new() }
    }
}

impl Default for OEXYZ {
    fn default() -> Self {
        Self::new()
    }
}

impl From<&EXYZ> for TVector<Real> {
    fn from(val: &EXYZ) -> Self {
        val.clone().into()
    }
}

impl From<EXYZ> for TVector<Real> {
    #[allow(unused_variables)] // Unused when no axis is enabled
    fn from(val: EXYZ) -> Self {
        TVector::from_coords(
            #[cfg(feature = "with-e-axis")]
            val.e,
            #[cfg(feature = "with-x-axis")]
            val.x,
            #[cfg(feature = "with-y-axis")]
            val.y,
            #[cfg(feature = "with-z-axis")]
            val.z,
            //
            #[cfg(feature = "with-a-axis")]
            val.a,
            #[cfg(feature = "with-b-axis")]
            val.b,
            #[cfg(feature = "with-c-axis")]
            val.c,
            //
            #[cfg(feature = "with-i-axis")]
            val.i,
            #[cfg(feature = "with-j-axis")]
            val.j,
            #[cfg(feature = "with-k-axis")]
            val.k,
            //
            #[cfg(feature = "with-u-axis")]
            val.u,
            #[cfg(feature = "with-v-axis")]
            val.v,
            #[cfg(feature = "with-w-axis")]
            val.w,
        )
    }
}

impl From<TVector<Real>> for EXYZ {
    fn from(_v: TVector<Real>) -> Self {
        Self {
            #[cfg(feature = "with-e-axis")]
            e: _v.get_coord(CoordSel::E),
            #[cfg(feature = "with-x-axis")]
            x: _v.get_coord(CoordSel::X),
            #[cfg(feature = "with-y-axis")]
            y: _v.get_coord(CoordSel::Y),
            #[cfg(feature = "with-z-axis")]
            z: _v.get_coord(CoordSel::Z),
            //
            #[cfg(feature = "with-a-axis")]
            a: _v.get_coord(CoordSel::A),
            #[cfg(feature = "with-b-axis")]
            b: _v.get_coord(CoordSel::B),
            #[cfg(feature = "with-c-axis")]
            c: _v.get_coord(CoordSel::C),
            //
            #[cfg(feature = "with-i-axis")]
            i: _v.get_coord(CoordSel::I),
            #[cfg(feature = "with-j-axis")]
            j: _v.get_coord(CoordSel::J),
            #[cfg(feature = "with-k-axis")]
            k: _v.get_coord(CoordSel::K),
            //
            #[cfg(feature = "with-u-axis")]
            u: _v.get_coord(CoordSel::U),
            #[cfg(feature = "with-v-axis")]
            v: _v.get_coord(CoordSel::V),
            #[cfg(feature = "with-w-axis")]
            w: _v.get_coord(CoordSel::W),
        }
    }
}

#[cfg(feature = "with-defmt")]
impl defmt::Format for EXYZ {
    fn format(&self, fmt: defmt::Formatter) {
        defmt::write!(fmt, "X_Y_Z_E")
    }
}

#[derive(Clone, Debug)]
#[cfg_attr(test, derive(PartialEq))]
pub struct FXYZ {
    pub f: Option<Real>,
    //
    #[cfg(feature = "with-x-axis")]
    pub x: Option<Real>,
    #[cfg(feature = "with-y-axis")]
    pub y: Option<Real>,
    #[cfg(feature = "with-z-axis")]
    pub z: Option<Real>,
    #[cfg(feature = "with-a-axis")]
    //
    pub a: Option<Real>,
    #[cfg(feature = "with-b-axis")]
    pub b: Option<Real>,
    #[cfg(feature = "with-c-axis")]
    pub c: Option<Real>,
    //
    #[cfg(feature = "with-i-axis")]
    pub i: Option<Real>,
    #[cfg(feature = "with-j-axis")]
    pub j: Option<Real>,
    #[cfg(feature = "with-k-axis")]
    pub k: Option<Real>,
    //
    #[cfg(feature = "with-u-axis")]
    pub u: Option<Real>,
    #[cfg(feature = "with-v-axis")]
    pub v: Option<Real>,
    #[cfg(feature = "with-w-axis")]
    pub w: Option<Real>,
}

impl FXYZ {
    pub const fn new() -> Self {
        Self {
            f: None,
            //
            #[cfg(feature = "with-x-axis")]
            x: None,
            #[cfg(feature = "with-y-axis")]
            y: None,
            #[cfg(feature = "with-z-axis")]
            z: None,
            //
            #[cfg(feature = "with-a-axis")]
            a: None,
            #[cfg(feature = "with-b-axis")]
            b: None,
            #[cfg(feature = "with-c-axis")]
            c: None,
            //
            #[cfg(feature = "with-i-axis")]
            i: None,
            #[cfg(feature = "with-j-axis")]
            j: None,
            #[cfg(feature = "with-k-axis")]
            k: None,
            //
            #[cfg(feature = "with-u-axis")]
            u: None,
            #[cfg(feature = "with-v-axis")]
            v: None,
            #[cfg(feature = "with-w-axis")]
            w: None,
        }
    }
}

impl Default for FXYZ {
    fn default() -> Self {
        Self::new()
    }
}

impl From<&FXYZ> for TVector<Real> {
    fn from(val: &FXYZ) -> Self {
        val.clone().into()
    }
}

impl From<FXYZ> for TVector<Real> {
    #[allow(unused_variables)] // Unused when no axis is enabled
    fn from(val: FXYZ) -> Self {
        TVector::from_coords(
            #[cfg(feature = "with-e-axis")]
            None,
            //
            #[cfg(feature = "with-x-axis")]
            val.x,
            #[cfg(feature = "with-y-axis")]
            val.y,
            #[cfg(feature = "with-z-axis")]
            val.z,
            //
            #[cfg(feature = "with-a-axis")]
            val.a,
            #[cfg(feature = "with-b-axis")]
            val.b,
            #[cfg(feature = "with-c-axis")]
            val.c,
            //
            #[cfg(feature = "with-i-axis")]
            val.i,
            #[cfg(feature = "with-j-axis")]
            val.j,
            #[cfg(feature = "with-k-axis")]
            val.k,
            //
            #[cfg(feature = "with-u-axis")]
            val.u,
            #[cfg(feature = "with-v-axis")]
            val.v,
            #[cfg(feature = "with-w-axis")]
            val.w,
        )
    }
}

impl From<TVector<Real>> for FXYZ {
    fn from(_v: TVector<Real>) -> Self {
        Self {
            f: None,
            #[cfg(feature = "with-x-axis")]
            x: _v.get_coord(CoordSel::X),
            #[cfg(feature = "with-y-axis")]
            y: _v.get_coord(CoordSel::Y),
            #[cfg(feature = "with-z-axis")]
            z: _v.get_coord(CoordSel::Z),
            //
            #[cfg(feature = "with-a-axis")]
            a: _v.get_coord(CoordSel::A),
            #[cfg(feature = "with-b-axis")]
            b: _v.get_coord(CoordSel::B),
            #[cfg(feature = "with-c-axis")]
            c: _v.get_coord(CoordSel::C),
            //
            #[cfg(feature = "with-i-axis")]
            i: _v.get_coord(CoordSel::I),
            #[cfg(feature = "with-j-axis")]
            j: _v.get_coord(CoordSel::J),
            #[cfg(feature = "with-k-axis")]
            k: _v.get_coord(CoordSel::K),
            //
            #[cfg(feature = "with-u-axis")]
            u: _v.get_coord(CoordSel::U),
            #[cfg(feature = "with-v-axis")]
            v: _v.get_coord(CoordSel::V),
            #[cfg(feature = "with-w-axis")]
            w: _v.get_coord(CoordSel::W),
        }
    }
}

#[cfg(feature = "with-defmt")]
impl defmt::Format for FXYZ {
    fn format(&self, fmt: defmt::Formatter) {
        defmt::write!(fmt, "X_Y_Z_F")
    }
}

#[derive(Clone, Default, Debug)]
#[cfg_attr(test, derive(PartialEq))]
pub struct EFSXYZ {
    pub f: Option<Real>,
    pub s: Option<Real>,
    #[cfg(feature = "with-e-axis")]
    pub e: Option<Real>,
    //
    #[cfg(feature = "with-x-axis")]
    pub x: Option<Real>,
    #[cfg(feature = "with-y-axis")]
    pub y: Option<Real>,
    #[cfg(feature = "with-z-axis")]
    pub z: Option<Real>,
    //
    #[cfg(feature = "with-a-axis")]
    pub a: Option<Real>,
    #[cfg(feature = "with-b-axis")]
    pub b: Option<Real>,
    #[cfg(feature = "with-c-axis")]
    pub c: Option<Real>,
    //
    #[cfg(feature = "with-i-axis")]
    pub i: Option<Real>,
    #[cfg(feature = "with-j-axis")]
    pub j: Option<Real>,
    #[cfg(feature = "with-k-axis")]
    pub k: Option<Real>,
    //
    #[cfg(feature = "with-u-axis")]
    pub u: Option<Real>,
    #[cfg(feature = "with-v-axis")]
    pub v: Option<Real>,
    #[cfg(feature = "with-w-axis")]
    pub w: Option<Real>,
}

impl EFSXYZ {
    pub const fn new() -> Self {
        Self {
            #[cfg(feature = "with-e-axis")]
            e: None,
            f: None,
            s: None,
            //
            #[cfg(feature = "with-x-axis")]
            x: None,
            #[cfg(feature = "with-y-axis")]
            y: None,
            #[cfg(feature = "with-z-axis")]
            z: None,
            //
            #[cfg(feature = "with-a-axis")]
            a: None,
            #[cfg(feature = "with-b-axis")]
            b: None,
            #[cfg(feature = "with-c-axis")]
            c: None,
            //
            #[cfg(feature = "with-i-axis")]
            i: None,
            #[cfg(feature = "with-j-axis")]
            j: None,
            #[cfg(feature = "with-k-axis")]
            k: None,
            //
            #[cfg(feature = "with-u-axis")]
            u: None,
            #[cfg(feature = "with-v-axis")]
            v: None,
            #[cfg(feature = "with-w-axis")]
            w: None,
        }
    }

    pub fn as_vector(&self) -> TVector<Real> {
        TVector::from_coords(
            #[cfg(feature = "with-e-axis")]
            self.e,
            //
            #[cfg(feature = "with-x-axis")]
            self.x,
            #[cfg(feature = "with-y-axis")]
            self.y,
            #[cfg(feature = "with-z-axis")]
            self.z,
            //
            #[cfg(feature = "with-a-axis")]
            self.a,
            #[cfg(feature = "with-b-axis")]
            self.b,
            #[cfg(feature = "with-c-axis")]
            self.c,
            //
            #[cfg(feature = "with-i-axis")]
            self.i,
            #[cfg(feature = "with-j-axis")]
            self.j,
            #[cfg(feature = "with-k-axis")]
            self.k,
            //
            #[cfg(feature = "with-u-axis")]
            self.u,
            #[cfg(feature = "with-v-axis")]
            self.v,
            #[cfg(feature = "with-w-axis")]
            self.w,
        )
    }
}

#[cfg(feature = "with-defmt")]
impl defmt::Format for EFSXYZ {
    fn format(&self, fmt: defmt::Formatter) {
        defmt::write!(fmt, "XYZEFS")
    }
}

#[derive(Debug, Clone)]
#[cfg_attr(test, derive(PartialEq))]
pub struct GCodeCmd {
    /// The gcode sequential number as coming from parser
    pub order_num: u32,
    /// The line number tagged in the gcode by NXX word (if any)
    pub line_tag: Option<u32>,
    /// The gcode variant.
    /// See [GCodeValue]
    pub value: GCodeValue,
}

impl GCodeCmd {
    pub const fn new(num: u32, line: Option<u32>, value: GCodeValue) -> Self {
        Self {
            order_num: num,
            line_tag: line,
            value,
        }
    }
}

impl core::fmt::Display for GCodeCmd {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        core::write!(
            f,
            "{{ gcode: {}, order_num: {}, line_tag: ",
            self.value.as_ref(),
            self.order_num
        )?;
        match &self.line_tag {
            None => {
                core::write!(f, "None }}")
            }
            Some(ln) => {
                core::write!(f, "{} }}", ln)
            }
        }
    }
}

/// Whether the jobs are read in the dialect of the CNC machines (see `processing::rs274`): they are not
/// to go on without a line of it
#[cfg(feature = "with-print-job")]
pub fn cnc_dialect() -> bool {
    #[cfg(feature = "dialect-rs274ngc")]
    return rs274::enabled(crate::hwa::CommChannel::Internal);
    #[cfg(not(feature = "dialect-rs274ngc"))]
    false
}

impl GCodeCmd {
    /// Whether it ends the program (`M2`, `M30`): what a print job asks
    #[cfg(feature = "with-print-job")]
    pub fn ends_program(&self) -> bool {
        match &self.value {
            #[cfg(all(feature = "with-sd-card", feature = "with-print-job"))]
            GCodeValue::M2 => true,
            #[cfg(feature = "dialect-rs274ngc")]
            GCodeValue::Block(block) => block.ends_program(),
            _ => false,
        }
    }
}

/// The GCode Variants
//noinspection SpellCheckingInspection
#[derive(Clone, VariantNames, AsRefStr, Default, Debug)]
#[cfg_attr(test, derive(PartialEq))]
pub enum GCodeValue {
    /// No Operation
    #[default]
    Nop,

    /// `GRBL` compat status (named as the host sends it: not a G-code, `G` does not list it)
    #[cfg(feature = "grbl-compat")]
    #[strum(serialize = "?")]
    Status,

    /// A `GRBL` real-time command but the status query (`!`, `~`, Ctrl-X, the extended set from
    /// `0x80`): a byte out of the lines, acted on at once and never answered (see
    /// `GCodeProcessor::grbl_real_time`). Named `^`: not a G-code, `G` does not list it
    #[cfg(feature = "grbl-compat")]
    #[strum(serialize = "^")]
    RealTime(u8),

    /// A line of the RS274NGC dialect (see `processing::rs274`): several codes, executed as a whole.
    /// Not a G-code of its own: `G` does not list it
    #[cfg(feature = "dialect-rs274ngc")]
    #[strum(serialize = "block")]
    Block(rs274::Block),

    /// `GRBL` system command (named as the host sends it: not a G-code, `G` does not list it)
    #[cfg(feature = "grbl-compat")]
    #[strum(serialize = "$")]
    GRBLCmd(GrblCmd),

    /// List supported G-Codes
    G,

    /// Rapid move
    #[cfg(feature = "with-motion")]
    G0(FXYZ),

    /// Linear move
    #[cfg(feature = "with-motion")]
    G1(EFSXYZ),

    /// Clockwise arc move. The arcs and the splines (G2, G3, G5) need the motion, as G0/G1: without
    /// it they are not implemented, whatever `with-arcs`/`with-beziers` say
    #[cfg(all(feature = "with-arcs", feature = "with-motion"))]
    G2(ARC),

    /// Counter-clockwise arc move
    #[cfg(all(feature = "with-arcs", feature = "with-motion"))]
    G3(ARC),

    /// Cubic Bézier spline move
    #[cfg(all(feature = "with-beziers", feature = "with-motion"))]
    G5(BEZIER),

    /// Dwell (S=seconds, P=milliseconds)
    #[cfg(feature = "with-motion")]
    G4(SP),

    /// Firmware retract (see M207)
    #[cfg(feature = "with-motion")]
    G10,

    /// Firmware recover (see M208)
    #[cfg(feature = "with-motion")]
    G11,

    /// Plane of the arcs: XY (the default)
    #[cfg(feature = "with-motion")]
    G17,

    /// Plane of the arcs: ZX
    #[cfg(feature = "with-motion")]
    G18,

    /// Plane of the arcs: YZ
    #[cfg(feature = "with-motion")]
    G19,

    #[cfg(feature = "with-motion")]
    G21, // Settings

    #[cfg(feature = "with-motion")]
    /// Move to Origin (Home)
    G28(OEXYZ),

    /// Detailed Z-Probe
    #[cfg(feature = "with-motion")]
    G29,

    /// Set Z probe head offset
    #[cfg(feature = "with-motion")]
    #[strum(serialize = "G29.1")]
    G29_1,

    /// Set Z probe head offset calculated from tool head position
    #[cfg(feature = "with-motion")]
    #[strum(serialize = "G29.2")]
    G29_2,

    /// Single Z-Probe at the current position, or at `X Y` (where the probe goes)
    #[cfg(all(feature = "with-probe", feature = "with-z-axis"))]
    G30(FXYZ),

    /// Dock Sled
    #[cfg(feature = "with-probe")]
    G31,

    /// Undock Sled
    #[cfg(feature = "with-probe")]
    G32,

    /// Cancel canned cycle (there are none)
    G80,

    /// Set to Absolute Positioning
    #[cfg(feature = "with-motion")]
    G90,

    /// Set to Relative Positioning
    #[cfg(feature = "with-motion")]
    G91,

    /// Set position
    #[cfg(feature = "with-motion")]
    G92(EXYZ),

    #[cfg(feature = "with-motion")]
    G94, // Feed rate

    /// List supported M-Codes
    M,

    /// Program End
    #[cfg(all(feature = "with-sd-card", feature = "with-print-job"))]
    M2,

    /// Spindle On, Clockwise (S=power [0-255], full power by default)
    ///
    /// In Laser Mode: Laser on at constant power, off during the rapids (`G0`). Queued with the
    /// motion (see `MotionPlanner::schedule_tool_action`)
    M3(S),

    /// Spindle On, Counter-Clockwise (S=power [0-255], full power by default)
    ///
    /// In Laser Mode: Laser on in dynamic power mode: along the motion, the power is scaled by the
    /// speed relative to the programmed `F` (constant energy per unit of length), and the laser is
    /// off while stopped and during the rapids (`G0`). Queued with the motion
    M4(S),

    /// In CNC Mode: Spindle Off
    ///
    /// In Laser Mode: Laser off. Queued with the motion
    M5,

    /// Mist coolant on. Queued with the motion
    M7,

    /// Flood coolant on. Queued with the motion
    M8,

    /// Coolant off (mist and flood). Queued with the motion
    M9,

    /// Disable steppers: parsed as `M84` (its alias), listed by `M`
    #[cfg(feature = "with-motion")]
    M18,

    /// List SD: (`F"<dir>"` the directory, `L` with the long names). The files of the
    /// subdirectories are listed too, with their path
    #[cfg(feature = "with-sd-card")]
    M20(Option<alloc::string::String>, bool),

    #[cfg(feature = "with-sd-card")]
    M21,

    /// Release SD card
    #[cfg(feature = "with-sd-card")]
    M22,

    /// Select SD file
    #[cfg(all(feature = "with-sd-card", feature = "with-print-job"))]
    M23(Option<alloc::string::String>),

    /// Start/resume SD print
    #[cfg(all(feature = "with-sd-card", feature = "with-print-job"))]
    M24,

    /// Pause SD print
    #[cfg(all(feature = "with-sd-card", feature = "with-print-job"))]
    M25,

    /// Report SD print status. `S`=auto-report interval in seconds (0 = off)
    #[cfg(all(feature = "with-sd-card", feature = "with-print-job"))]
    M27(S),

    /// Start writing to an SD file: the next lines of the channel are written to it until M29
    #[cfg(feature = "with-sd-card")]
    M28(Option<alloc::string::String>),

    /// Stop writing to an SD file (only meaningful while writing: see M28)
    #[cfg(feature = "with-sd-card")]
    M29,

    /// The long path of a file or directory (named by its short or long names)
    #[cfg(feature = "with-sd-card")]
    M33(Option<alloc::string::String>),

    M37(S), // Simulation mode (Dry run mode)

    /// Set Print Progress: `P`=percentage, `R`=remaining minutes. Without words: report
    M73(PR),

    /// Soft reset
    M79,

    /// ATX Power ON
    #[cfg(feature = "with-ps-on")]
    M80,

    /// ATX Power OFF
    #[cfg(feature = "with-ps-on")]
    M81,

    /// Set extruder to absolute mode
    #[cfg(feature = "with-motion")]
    M82,

    /// Set extruder to relative mode
    #[cfg(feature = "with-motion")]
    M83,

    /// Disable steppers
    #[cfg(feature = "with-motion")]
    M84,

    /// Set axis steps per world unit
    #[cfg(feature = "with-motion")]
    M92(EXYZ),

    /// Show memory usage
    M100,

    /// Set HotEnd Temperature (`T`: the extruder, with more than one)
    #[cfg(feature = "with-hot-end")]
    M104(HotEndS),

    /// Get HotEnd and/or HotBed Temperature
    M105,

    /// Fan On (S=power [0-255], P=fan index: 0 the layer fan, 1 the extra fan, D=dynamic power of
    /// the layer fan, 1 on and 0 off). Queued with the motion
    #[cfg(any(feature = "with-fan-layer", feature = "with-fan-extra-1"))]
    M106(SPD),

    /// Fan Off (the layer fan). Queued with the motion
    #[cfg(any(feature = "with-fan-layer", feature = "with-fan-extra-1"))]
    M107,

    /// Break and continue: ends the waits for the heaters (`M109`, `M190`, `M191`), answered
    /// at once with the heaters still on (sent by the BTT TFTs while they cancel a print)
    M108,

    /// Wait for hotEnd temp (`T`: the extruder, with more than one)
    #[cfg(feature = "with-hot-end")]
    M109(HotEndSR),

    M110(N), // Settings

    /// Full emergency stop
    M112,

    /// Get current position (`H`, printhor: then the axes homed)
    #[cfg(feature = "with-motion")]
    M114(H),

    /// Get Firmware Version and Capabilities
    M115,

    /// Display message
    M117(Option<alloc::string::String>),

    /// Echo message on host
    M118(Option<alloc::string::String>),

    /// Get Endstop Status
    M119,

    /// Report the micro-step counter (MSCNT, 0-1023) of each Trinamic driver: compared before and
    /// after a motion back to the same place, it tells whether every step reached the driver
    #[cfg(all(feature = "with-motion", feature = "with-trinamic"))]
    M122,

    /// Set servo/probe angle (P=servo index, only 0 supported, S=angle in degrees).
    /// With a BLTouch: S10 deploy, S90 stow, S120 self-test, S160 alarm release
    #[cfg(feature = "with-probe")]
    M280(SP),

    /// Deploy probe
    #[cfg(feature = "with-probe")]
    M401,

    /// Stow probe
    #[cfg(feature = "with-probe")]
    M402,

    /// Set hot-bed temperature
    #[cfg(feature = "with-hot-bed")]
    M140(S),

    /// Wait for hotbed temperature
    #[cfg(feature = "with-hot-bed")]
    M190(SR),

    /// Set the chamber temperature
    #[cfg(feature = "with-chamber")]
    M141(S),

    /// Wait for the chamber temperature
    #[cfg(feature = "with-chamber")]
    M191(SR),

    /// Set the chamber PID constants
    #[cfg(feature = "with-chamber")]
    M309(PID),

    /// Volumetric extrusion (filament diameter, enable, flow limit)
    #[cfg(all(feature = "with-motion", feature = "with-volumetric-extrusion"))]
    M200(DSLT),

    /// Set max acceleration per axis (world units/s²)
    #[cfg(feature = "with-motion")]
    M201(EXYZ),

    /// Set max feed rate per axis (world units/s)
    #[cfg(feature = "with-motion")]
    M203(EXYZ),

    /// Set starting acceleration (world units/s²)
    #[cfg(feature = "with-motion")]
    M204(SPRT),

    /// Set Advanced Settings: `X` (or `Y`) is, as in Marlin, the largest instantaneous speed change
    /// (world units/s), applied at the corners between moves (see
    /// `HwiContract::DEFAULT_CORNER_SPEED_CHANGE_PS`; `0` disables it). The jerk of the S-curve
    /// profile (world units/s³) is set with `M800` (per axis, or `J` on every motion axis). `Z` is the
    /// one of the Z axis alone, with `with-z-antialiasing`. Other words are ignored
    M205(EXYZ),

    /// Set Home Offsets: shifts the coordinate system so that, after homing, the logical
    /// position is the homing point plus the offset (`logical = native + offset`, as Marlin)
    #[cfg(feature = "with-motion")]
    M206(EXYZ),

    /// Set firmware retraction (S=length, F=feed rate, Z=z-hop)
    #[cfg(feature = "with-firmware-retraction")]
    M207(SFZ),

    /// Set firmware recover (S=extra length, F=feed rate)
    #[cfg(feature = "with-firmware-retraction")]
    M208(SFZ),

    /// Software endstops: `S1`/`S0` enables/disables clipping the moves to the travel of the
    /// axes. Always reports the state and the bounds (Marlin format)
    M211(S),

    /// Feed rate percentage: set (`S`), back up (`B`), restore (`R`) or report it
    M220(SBR),

    /// Flow percentage of the extruder (`T`): set (`S`) or report it
    M221(ST),

    /// Set hot-end PID constants (`E`: the extruder, with more than one)
    #[cfg(feature = "with-hot-end")]
    M301(HotEndPID),

    /// Cold extrusion (S=min temperature, P1=allow cold extrusion)
    #[cfg(all(feature = "with-hot-end", feature = "with-e-axis"))]
    M302(SP),

    /// PID autotune
    #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))]
    M303(ESC),

    /// Set hot-bed PID constants
    #[cfg(feature = "with-hot-bed")]
    M304(PID),

    /// Wait for moves and finish
    #[cfg(feature = "with-motion")]
    M400,

    /// Select the extruder (`T<n>`, 0 to `NUM_EXTRUDERS` - 1): its E motor extrudes from now on,
    /// once the queued moves end. With one extruder, `T0` only
    #[cfg(feature = "with-e-axis")]
    T(u8),

    /// Quick stop: discard the queued moves
    #[cfg(feature = "with-motion")]
    M410,

    /// Store the settings in the EEPROM
    #[cfg(feature = "with-eeprom")]
    M500,

    /// Restore the settings from the EEPROM
    #[cfg(feature = "with-eeprom")]
    M501,

    /// Restore Default Settings
    M502,

    /// Report Current Settings
    M503(S),

    /// Motion execution metrics (feature `motion-metrics`). `S0` resets them. Also the S-curve jerk
    /// (world units/s³): `J` sets it on every motion axis, the axis words (`E X Y Z...`) on each one
    /// (after `J`). Without `S` nor jerk words it reports the metrics
    #[cfg(feature = "with-motion")]
    M800(SJ),

    /// On-target benchmarks of the motion hot paths (feature `mcu-bench`)
    #[cfg(feature = "with-motion")]
    M801,

    /// Thermistor readings (diagnostic): per heater, the resistance the ADC measures (Ohms), the
    /// temperature it gives, and the model (nominal resistance at 25 °C, beta, pull-up). An open
    /// thermistor reads a huge resistance, a short one close to 0
    #[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))]
    M802,

    /// The dialect of the G-code (`dialect-rs274ngc`): `S1` RS274NGC (CNC), `S0` RepRap. It applies to
    /// the next lines of the channel that sends it (the jobs and the other hosts keep the one of the
    /// machine), until a soft reset. Without `S` it reports the one in use. With `P1` it is the one of the
    /// machine that changes, and it is stored
    #[cfg(feature = "dialect-rs274ngc")]
    M803(SP),

    /// `G38.<mode>` of the RS274NGC dialect, resolved: to an absolute target (see `processing::probing`).
    /// Not listed by `G`: it is a step of a block
    #[cfg(all(feature = "dialect-rs274ngc", feature = "with-homing", feature = "with-z-axis"))]
    #[strum(serialize = "probe")]
    G38(FXYZ, u8),

    /// Abort SD printing
    #[cfg(feature = "with-sd-card")]
    M524,

    /// Pressure advance as RepRapFirmware and Prusa (`S` seconds, as `M900 K`; accepted, without
    /// effect: see the `with-pressure-advance` feature)
    #[cfg(all(feature = "with-motion", not(feature = "with-pressure-advance")))]
    M572,

    /// Pressure advance as RepRapFirmware and Prusa: set (`S`, seconds, the `K` of `M900`) or
    /// report it
    #[cfg(all(feature = "with-motion", feature = "with-pressure-advance"))]
    M572(DS),

    /// Set (`X Y Z`) or report the probe offset (the probe position relative to the nozzle)
    #[cfg(feature = "with-motion")]
    M851(EXYZ),

    /// Set (`X Y Z`) or report the laser/spindle tool offset: its tip relative to the nozzle tip
    /// (`T`, optional, its tool index), on an FDM machine with a laser or a spindle
    #[cfg(laser_spindle_tool)]
    M218(TXYZ),

    /// Report the status of position encoder modules.
    #[cfg(feature = "with-motion")]
    #[strum(serialize = "M862.1")]
    M862_1,

    /// Perform steps-per-mm calibration for position encoder modules.
    #[cfg(feature = "with-motion")]
    #[strum(serialize = "M862.3")]
    M862_3,

    /// Bed leveling: apply the mesh or not (`S`), its fade height (`Z`), report it (`V`)
    #[cfg(feature = "with-mesh-leveling")]
    M420(SVZ),

    /// Set Lineal Advance Factor (accepted, without effect: see the `with-pressure-advance`
    /// feature)
    #[cfg(all(feature = "with-motion", not(feature = "with-pressure-advance")))]
    M900,

    /// Pressure advance (Marlin's linear advance) factor: set (`K`) or report it
    #[cfg(all(feature = "with-motion", feature = "with-pressure-advance"))]
    M900(KT),

    /// Input shaping: set (`F`, `D`, `T` of the axes `X`/`Y`, both by default) or report it
    #[cfg(all(feature = "with-motion", feature = "with-input-shaping"))]
    M593(DFTXY),

    /// Set motor current (accepted, without effect: the drivers of the board are not configurable,
    /// see the `with-trinamic` feature)
    #[cfg(all(feature = "with-motion", not(feature = "with-trinamic")))]
    M907,

    /// Set (`X Y Z E`, mA RMS, as Prusa's firmware) or report the run current of the Trinamic
    /// drivers
    #[cfg(all(feature = "with-motion", feature = "with-trinamic"))]
    M907(EXYZ),

    /// Clear the alarm state after a fault (thermal or emergency stop)
    M999,
}

#[cfg(feature = "with-defmt")]
impl defmt::Format for GCodeCmd {
    fn format(&self, fmt: defmt::Formatter) {
        let gcode_name: &str = self.value.as_ref();
        defmt::write!(fmt, "{}", gcode_name)
    }
}
