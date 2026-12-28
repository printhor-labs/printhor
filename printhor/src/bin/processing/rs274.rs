//! The RS274NGC dialect (`dialect-rs274ngc`): the G-code of the CNC machines, as GRBL and LinuxCNC
//! read it.
//!
//! A line is a [Block]: words, and at most one code of each modal group. It is checked as a whole
//! before anything of it runs ([Interpreter::check]), and it is executed in the order of RS274NGC
//! whatever the order of its words ([Interpreter::next]).
//!
//! This layer owns the semantics of the language: units, distance modes, work offsets, tool length,
//! feed modes and canned cycles. What it gives are canonical commands ([Step]): moves with absolute
//! targets in the machine frame, in millimeters, which the planner runs as any other. So the
//! planner knows nothing of offsets nor units.
//!
//! It is a generator: a step at a time, computed when it is asked for from the position planned so
//! far. No heap, no buffer of commands (a peck drilling cycle takes the same memory as a move), and
//! a motion aborted halfway leaves no stale position here.
use crate::hwa;
use crate::processing::{EFSXYZ, FXYZ, GCodeValue, SP};
use hwa::controllers::Plane;
use hwa::math::{self, CoordSel, Real, TVector};
use core::sync::atomic::{AtomicBool, AtomicU8, Ordering};

/// The error codes of GRBL 1.1 (`error:<code>`)
pub mod error {
    /// A word without its value
    pub const BAD_NUMBER: u8 = 2;
    /// A code this firmware does not support
    pub const UNSUPPORTED: u8 = 20;
    /// Two codes of the same modal group
    pub const MODAL_GROUP: u8 = 21;
    /// A cutting move without a feed rate
    pub const UNDEFINED_FEED: u8 = 22;
    /// A value that must be an integer
    pub const NOT_INTEGER: u8 = 23;
    /// Two codes that take the axis words
    pub const AXIS_CONFLICT: u8 = 24;
    /// A word repeated
    pub const REPEATED_WORD: u8 = 25;
    /// A code without the axis words it needs
    pub const NO_AXIS_WORDS: u8 = 26;
    /// A code without a word it needs
    pub const MISSING_WORD: u8 = 28;
    /// A work coordinate system that does not exist
    pub const INVALID_WCS: u8 = 29;
    /// `G53` without `G0` or `G1`
    pub const G53_MOTION: u8 = 30;
    /// Axis words with no motion mode to use them (`G80`)
    pub const UNUSED_AXIS_WORDS: u8 = 31;
    /// An arc whose end is not on its circle, or a cycle that goes the wrong way
    pub const INVALID_TARGET: u8 = 33;
    /// An arc whose radius can not be computed
    pub const ARC_RADIUS: u8 = 34;
    /// An arc without its center (`I`, `J`, `K`) nor its radius (`R`)
    pub const ARC_OFFSETS: u8 = 35;
    /// Words that no code uses
    pub const UNUSED_WORDS: u8 = 36;
    /// A target beyond the travel of an axis (the soft limits)
    pub const TRAVEL_EXCEEDED: u8 = 15;
    /// A tool that is not in the tool table
    pub const INVALID_TOOL: u8 = 38;
    /// A negative value
    pub const NEGATIVE: u8 = 4;
}

/// Whether the machine works in this dialect: the hosts and the jobs, unless a host asks for the other
/// one for its own port (`M803 S0`)
#[const_env::env_item("DIALECT_RS274NGC")]
const DIALECT_RS274NGC: bool = true;

/// Not in the tests, most of them written in the RepRap one, nor in the plotting tools, whose jobs are
static ENABLED: AtomicBool = AtomicBool::new(
    DIALECT_RS274NGC && !cfg!(any(test, feature = "s-plot-bin", feature = "laser-plot-bin", feature = "milling-plot-bin")),
);

/// The dialect a channel asked for: 0 none (the one of the machine), 1 RepRap, 2 this one
static ASKED: [AtomicU8; <hwa::CommChannel as strum::EnumCount>::COUNT] =
    [const { AtomicU8::new(0) }; <hwa::CommChannel as strum::EnumCount>::COUNT];

/// The state of the machine: one for every channel, as its position. Not held while a move waits
static INTERPRETER: embassy_sync::mutex::Mutex<embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex, Interpreter> =
    embassy_sync::mutex::Mutex::new(Interpreter::new());

/// Whether the lines of a channel are read in this dialect
pub fn enabled(channel: hwa::CommChannel) -> bool {
    match ASKED.get(channel as usize).map_or(0, |asked| asked.load(Ordering::Acquire)) {
        0 => ENABLED.load(Ordering::Acquire),
        asked => asked == 2,
    }
}

/// Changes the dialect of the next lines of a channel: the one it asks for, or the one of the machine
/// (`None`)
pub fn ask(channel: hwa::CommChannel, dialect: Option<bool>) {
    if let Some(asked) = ASKED.get(channel as usize) {
        asked.store(dialect.map_or(0, |on| 1 + on as u8), Ordering::Release);
    }
}

/// Changes the dialect of the machine
#[cfg(test)]
pub fn set_enabled(on: bool) {
    ENABLED.store(on, Ordering::Release);
}

/// The interpreter of the machine. Never kept across an await
pub async fn state() -> embassy_sync::mutex::MutexGuard<'static, embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex, Interpreter> {
    INTERPRETER.lock().await
}

/// The work coordinate systems: G54 to G59, G59.1 to G59.3
pub const WCS_COUNT: usize = 9;

/// The tools of the tool table (numbered from 1)
#[const_env::env_item("CNC_TOOLS")]
pub const CNC_TOOLS: usize = 16;

/// The spindle speed at full power (GRBL's `$30`)
#[const_env::env_item("SPINDLE_MAX_RPM")]
pub const SPINDLE_MAX_RPM: f32 = 1000.0;

/// The `M3`/`M4` output drives a laser (GRBL's `$32`): off during the rapids, `M4` dynamic
#[const_env::env_item("LASER_MODE")]
pub const LASER_MODE: bool = true;

/// The hard limits at the first start (GRBL's `$21`, see `tasks::task_limits`)
#[const_env::env_item("HARD_LIMITS")]
pub const HARD_LIMITS: bool = false;

/// GRBL's `$21`, out of the interpreter: read at every tick of its task
static HARD_LIMITS_ON: AtomicBool = AtomicBool::new(HARD_LIMITS);

/// Whether the hard limits are on
pub fn hard_limits() -> bool {
    HARD_LIMITS_ON.load(Ordering::Relaxed)
}

pub fn set_hard_limits(on: bool) {
    HARD_LIMITS_ON.store(on, Ordering::Relaxed);
}

/// How far G73 backs off to break the chip, and where G83 ends the rapid back into the hole (mm)
const PECK_CLEARANCE: (i64, u32) = (254, 3);

/// The modal groups of the G codes
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u8)]
enum Group {
    NonModal,
    Motion,
    Plane,
    Distance,
    ArcDistance,
    FeedMode,
    Units,
    CutterComp,
    ToolLength,
    CycleReturn,
    Wcs,
    Path,
}
const GROUPS: usize = 12;

/// The modal group of a G code (in tenths: `G38.2` is 382), if the dialect has it
fn group_of(g: u16) -> Option<Group> {
    Some(match g {
        40 | 100 | 280 | 281 | 300 | 301 | 920 | 921 | 922 | 923 => Group::NonModal,
        0 | 10 | 800 | 810 | 820 | 730 | 830 | 850 | 860 | 890 => Group::Motion,
        #[cfg(feature = "with-arcs")]
        20 | 30 => Group::Motion,
        #[cfg(all(feature = "with-homing", feature = "with-z-axis"))]
        382..=385 => Group::Motion,
        170 | 180 | 190 => Group::Plane,
        900 | 910 => Group::Distance,
        901 | 911 => Group::ArcDistance,
        930 | 940 => Group::FeedMode,
        200 | 210 => Group::Units,
        400 => Group::CutterComp,
        430 | 431 | 490 => Group::ToolLength,
        980 | 990 => Group::CycleReturn,
        540 | 550 | 560 | 570 | 580 | 590 | 591 | 592 | 593 => Group::Wcs,
        610 | 640 => Group::Path,
        _ => return None,
    })
}

/// The words a block keeps, apart from `G`, `M`, `N` and `O`
const WORDS: usize = 22;

/// The slot of the word `ch` (lowercase)
const fn slot(ch: char) -> Option<usize> {
    let k = match ch {
        'a'..='f' => ch as usize - 'a' as usize,
        'h'..='l' => ch as usize - 'h' as usize + 6,
        'p'..='z' => ch as usize - 'p' as usize + 11,
        _ => return None,
    };
    Some(k)
}

/// What a block says of a word or a code given to it
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Push {
    /// Taken (or refused with an error the block keeps, see [Block::error])
    Taken,
    /// A command that is not of this dialect (`M104`, `$`...): it stands alone in its line
    Foreign,
}

/// The words of a line and its codes, at most one of each modal group
#[derive(Clone, Debug)]
#[cfg_attr(test, derive(PartialEq))]
pub struct Block {
    words: [Real; WORDS],
    present: u32,
    /// The code of each group in tenths plus one (0: none)
    g: [u16; GROUPS],
    g53: bool,
    /// `M0`, `M1`, `M2` or `M30`, plus one
    stop: u8,
    /// `M3`, `M4` or `M5`
    spindle: u8,
    /// Bit 0 `M7`, bit 1 `M8`, bit 2 `M9`
    coolant: u8,
    tool_change: bool,
    /// The first error found reading the words (0: none)
    error: u8,
}

impl Default for Block {
    fn default() -> Self {
        Self::new()
    }
}

impl Block {
    pub const fn new() -> Self {
        Self {
            words: [math::ZERO; WORDS],
            present: 0,
            g: [0; GROUPS],
            g53: false,
            stop: 0,
            spindle: 0,
            coolant: 0,
            tool_change: false,
            error: 0,
        }
    }

    /// Whether nothing was given to it
    pub fn is_empty(&self) -> bool {
        self.present == 0
            && self.g.iter().all(|g| *g == 0)
            && !self.g53
            && self.stop == 0
            && self.spindle == 0
            && self.coolant == 0
            && !self.tool_change
            && self.error == 0
    }

    /// Whether it ends the program (`M2`, `M30`)
    pub fn ends_program(&self) -> bool {
        matches!(self.stop, 3 | 31)
    }

    fn fail(&mut self, code: u8) {
        if self.error == 0 {
            self.error = code;
        }
    }

    /// Refused: another command that can not share its line
    pub fn refuse_foreign(&mut self) {
        self.fail(error::UNSUPPORTED);
    }

    /// The next word of the line (`ch` lowercase, its value as mantissa and decimals)
    pub fn push(&mut self, ch: char, value: Option<(i32, u8)>) -> Push {
        match ch {
            'g' => match value.and_then(tenths) {
                Some(530) if self.g53 => self.fail(error::MODAL_GROUP),
                Some(530) => self.g53 = true,
                Some(g) => match group_of(g) {
                    Some(group) => {
                        let slot = &mut self.g[group as usize];
                        match *slot {
                            0 => *slot = g + 1,
                            _ => self.fail(error::MODAL_GROUP),
                        }
                    }
                    // The bed leveling: the only G codes out of the dialect that mean the same in it
                    None if matches!(g, 290..=292) => return Push::Foreign,
                    // Any other one does not know the frames (`G5`), or is not known
                    None => self.fail(error::UNSUPPORTED),
                },
                None => self.fail(error::BAD_NUMBER),
            },
            'm' => match value.and_then(tenths) {
                Some(m @ (0 | 10 | 20 | 300)) => match self.stop {
                    0 => self.stop = (m / 10) as u8 + 1,
                    _ => self.fail(error::MODAL_GROUP),
                },
                Some(m @ (30 | 40 | 50)) => match self.spindle {
                    0 => self.spindle = (m / 10) as u8,
                    _ => self.fail(error::MODAL_GROUP),
                },
                Some(60) if self.tool_change => self.fail(error::MODAL_GROUP),
                Some(60) => self.tool_change = true,
                Some(m @ (70 | 80 | 90)) => {
                    let bit = 1 << (m / 10 - 7);
                    // M7 and M8 together are both coolants. M9 excludes them
                    match self.coolant & bit != 0 || (self.coolant != 0 && (m == 90 || self.coolant & 4 != 0)) {
                        true => self.fail(error::MODAL_GROUP),
                        false => self.coolant |= bit,
                    }
                }
                _ => return Push::Foreign,
            },
            // The number of the program (`O1000`): nothing to do
            'o' if value.is_some() => {}
            _ => match (slot(ch), value) {
                (None, _) => return Push::Foreign,
                (Some(_), None) => self.fail(error::BAD_NUMBER),
                (Some(k), Some(value)) => {
                    if self.present & (1 << k) != 0 {
                        self.fail(error::REPEATED_WORD);
                    } else {
                        self.present |= 1 << k;
                        self.words[k] = crate::helpers::to_fixed(value);
                    }
                }
            },
        }
        Push::Taken
    }

    fn word(&self, ch: char) -> Option<Real> {
        slot(ch).filter(|k| self.present & (1 << k) != 0).and_then(|k| self.words.get(k).copied())
    }

    fn has(&self, ch: char) -> bool {
        self.word(ch).is_some()
    }

    fn code(&self, group: Group) -> Option<u16> {
        self.g[group as usize].checked_sub(1)
    }

    /// The value of a word that is a count or an index
    fn integer(&self, ch: char) -> Result<Option<u16>, u8> {
        match self.word(ch) {
            None => Ok(None),
            Some(v) => match v.to_i32() {
                Some(n) if (v - Real::from_lit(n as i64, 0)).is_negligible() => {
                    u16::try_from(n).map(Some).map_err(|_| error::NEGATIVE)
                }
                _ => Err(error::NOT_INTEGER),
            },
        }
    }

    /// The coordinates given, as they are written
    fn axes(&self) -> TVector<Real> {
        let mut v = TVector::new();
        for (ch, axis) in AXES {
            if let Some(value) = self.word(*ch) {
                v.set_coord(*axis, Some(value));
            }
        }
        v
    }

    fn has_axes(&self) -> bool {
        self.present & AXES_MASK != 0
    }
}

/// A code as tenths (`G38.2`: 382, also written `G038.20`)
fn tenths((mantissa, scale): (i32, u8)) -> Option<u16> {
    let (mut m, mut s) = (mantissa, scale);
    while s > 1 {
        if m % 10 != 0 {
            return None;
        }
        m /= 10;
        s -= 1;
    }
    let m = if s == 0 { m.checked_mul(10)? } else { m };
    // Marlin's and printhor's codes go up to 9999
    u16::try_from(m).ok()
}

/// The axis words of the machine
const AXES: &[(char, CoordSel)] = &[
    #[cfg(feature = "with-x-axis")]
    ('x', CoordSel::X),
    #[cfg(feature = "with-y-axis")]
    ('y', CoordSel::Y),
    #[cfg(feature = "with-z-axis")]
    ('z', CoordSel::Z),
    #[cfg(feature = "with-a-axis")]
    ('a', CoordSel::A),
    #[cfg(feature = "with-b-axis")]
    ('b', CoordSel::B),
    #[cfg(feature = "with-c-axis")]
    ('c', CoordSel::C),
    #[cfg(feature = "with-u-axis")]
    ('u', CoordSel::U),
    #[cfg(feature = "with-v-axis")]
    ('v', CoordSel::V),
    #[cfg(feature = "with-w-axis")]
    ('w', CoordSel::W),
];

const fn mask(letters: &[char]) -> u32 {
    let (mut m, mut k) = (0, 0);
    while k < letters.len() {
        if let Some(s) = slot(letters[k]) {
            m |= 1 << s;
        }
        k += 1;
    }
    m
}

const AXES_MASK: u32 = {
    let (mut m, mut k) = (0, 0);
    while k < AXES.len() {
        m |= mask(&[AXES[k].0]);
        k += 1;
    }
    m
};

/// A tool of the tool table
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Tool {
    pub length: Real,
    pub radius: Real,
}

/// A canonical command: what a block does, a step at a time
#[derive(Clone, Debug)]
#[cfg_attr(test, derive(PartialEq))]
pub enum Step {
    /// A command of the planner: absolute, in the machine frame, in millimeters
    Run(GCodeValue),
    /// The spindle (or the laser): `3`, `4` or `5` (`M3`, `M4`, `M5`) and its power (0 to 255)
    Spindle(u8, Real),
    /// The motion ends, and the program waits for the cycle start (`M0`, `M1`, `M6`)
    Pause(Pause),
    /// The program ends (`M2`, `M30`): its modal state is already the initial one
    End,
}

/// Why the program waits
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Pause {
    /// `M0`, `M1`
    Program,
    /// `M6`: the tool to put
    Tool(u16),
}

/// What the interpreter asks of the machine
#[derive(Clone, Copy)]
pub struct Machine {
    /// The position planned so far (machine frame), when it is known
    pub position: Option<TVector<Real>>,
    /// The feed rate of the rapids (mm/min): each axis is limited by its own maximum
    pub rapid: Real,
}

/// Why a block is refused
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Refusal {
    /// A GRBL error code (see [error])
    Error(u8),
    /// The position is unknown: the machine must be homed
    Homing,
}

impl From<u8> for Refusal {
    fn from(code: u8) -> Self {
        Refusal::Error(code)
    }
}

/// The modal state and the frames
#[derive(Clone)]
pub struct Interpreter {
    /// The motion mode, in tenths (`G80`: none)
    motion: u16,
    plane: Plane,
    absolute: bool,
    arc_absolute: bool,
    inches: bool,
    inverse_time: bool,
    exact_stop: bool,
    /// `G99`: the cycles return to R, not to the initial level
    return_to_r: bool,
    wcs: u8,
    /// The modal feed rate (mm/min)
    feed: Option<Real>,
    /// `3`, `4` or `5` (`M3`, `M4`, `M5`)
    spindle: u8,
    /// The programmed spindle speed (rpm)
    speed: Real,
    /// Bit 0 the mist, bit 1 the flood
    coolant: u8,
    /// The tool selected by `T`, and the one in the spindle
    selected_tool: u16,
    tool: u16,
    offsets: [TVector<Real>; WCS_COUNT],
    g92: TVector<Real>,
    g92_applied: bool,
    tool_length: TVector<Real>,
    g28: TVector<Real>,
    g30: TVector<Real>,
    tools: [Tool; CNC_TOOLS],
    /// The words of the canned cycle in effect, kept for the next holes: `R`, the bottom, `Q`, `P`
    cycle: Cycle,
    /// The speed at full power (`$30`), `None` the one of the build ([SPINDLE_MAX_RPM])
    max_rpm: Option<Real>,
    pub min_rpm: Real,
    pub laser_mode: bool,
    /// `M1` stops
    pub optional_stop: bool,
    /// Where the last probing (`G38.2`...) ended (machine frame), and whether it found the contact
    probed: TVector<Real>,
    probe_found: bool,
    /// What the persistent part of the state changed (offsets, stored positions, tools)
    pub dirty: bool,
}

/// The sticky words of a canned cycle (machine frame, millimeters)
#[derive(Clone, Copy, PartialEq, Debug)]
struct Cycle {
    /// The level where the series of holes began
    initial: Real,
    retract: Real,
    bottom: Real,
    peck: Real,
    dwell_s: Real,
}

impl Cycle {
    const NONE: Self = Self {
        initial: math::ZERO,
        retract: math::ZERO,
        bottom: math::ZERO,
        peck: math::ZERO,
        dwell_s: math::ZERO,
    };
}

/// A block being executed (see [Interpreter::next])
pub struct Execution {
    stage: Stage,
    /// The step within the stage
    step: u8,
    repeats: u16,
    /// The depth a peck reached
    depth: Real,
    stop_after: bool,
}

impl Execution {
    pub const fn new() -> Self {
        Self {
            stage: Stage::Modes,
            step: 0,
            repeats: 0,
            depth: math::ZERO,
            stop_after: false,
        }
    }

    fn go(&mut self, stage: Stage) {
        self.stage = stage;
        self.step = 0;
    }
}

/// The order of execution of a block (RS274NGC)
#[derive(Clone, Copy, PartialEq, Eq)]
enum Stage {
    Modes,
    Spindle,
    ToolChange,
    SpindleOn,
    Mist,
    Flood,
    Dwell,
    PlaneSelect,
    Frames,
    NonModal,
    Motion,
    Stop,
    StopSpindle,
    StopCoolant,
    End,
    Done,
}

impl Default for Interpreter {
    fn default() -> Self {
        Self::new()
    }
}

fn is_cycle(motion: u16) -> bool {
    matches!(motion, 730 | 810 | 820 | 830 | 850 | 860 | 890)
}

fn is_probing(motion: u16) -> bool {
    matches!(motion, 382..=385)
}

fn is_arc(motion: u16) -> bool {
    matches!(motion, 20 | 30)
}

/// The non-modal codes that take the axis words
fn takes_axes(non_modal: u16) -> bool {
    matches!(non_modal, 100 | 280 | 300 | 920)
}

impl Interpreter {
    pub const fn new() -> Self {
        const NO_TOOL: Tool = Tool { length: math::ZERO, radius: math::ZERO };
        const ORIGIN: TVector<Real> = TVector::new_with_coord(CoordSel::motion_relevant_axis(), Some(math::ZERO));
        Self {
            motion: 0,
            plane: Plane::XY,
            absolute: true,
            arc_absolute: false,
            inches: false,
            inverse_time: false,
            exact_stop: false,
            return_to_r: false,
            wcs: 0,
            feed: None,
            spindle: 5,
            speed: math::ZERO,
            coolant: 0,
            selected_tool: 0,
            tool: 0,
            offsets: [ORIGIN; WCS_COUNT],
            g92: ORIGIN,
            g92_applied: false,
            tool_length: ORIGIN,
            g28: ORIGIN,
            g30: ORIGIN,
            tools: [NO_TOOL; CNC_TOOLS],
            cycle: Cycle::NONE,
            max_rpm: None,
            min_rpm: math::ZERO,
            laser_mode: LASER_MODE,
            optional_stop: true,
            probed: ORIGIN,
            probe_found: false,
            dirty: false,
        }
    }

    /// The modal state as at the start (a soft reset): the offsets, the tools and the settings are kept
    pub fn restart(&mut self) {
        self.reset_modes();
        self.motion = 0;
        self.inches = false;
        self.feed = None;
        self.speed = math::ZERO;
    }

    /// The modal state after the end of a program (`M2`, `M30`): the offsets, the tools, the feed rate
    /// and the units are kept, as GRBL
    pub fn reset_modes(&mut self) {
        self.motion = 10;
        self.plane = Plane::XY;
        self.absolute = true;
        self.arc_absolute = false;
        self.inverse_time = false;
        self.exact_stop = false;
        self.return_to_r = false;
        self.wcs = 0;
        self.spindle = 5;
        self.coolant = 0;
    }

    /// The laser/spindle and the coolant were turned off out of the program (a stop)
    pub fn tools_off(&mut self) {
        self.spindle = 5;
        self.coolant = 0;
    }

    /// A probing ended at `position` (machine frame)
    #[cfg(all(feature = "with-homing", feature = "with-z-axis"))]
    pub fn set_probed(&mut self, position: &TVector<Real>, found: bool) {
        self.probed.assign_if_set(CoordSel::motion_relevant_axis(), position);
        self.probe_found = found;
    }

    /// Where the last probing ended, and whether it found the contact
    pub fn probed(&self) -> (TVector<Real>, bool) {
        (self.probed, self.probe_found)
    }

    // ---- What the reports read

    pub fn is_absolute(&self) -> bool {
        self.absolute
    }

    /// The modal feed rate (mm/min)
    pub fn feed(&self) -> Option<Real> {
        self.feed
    }

    /// The programmed spindle speed (rpm), and the state of the spindle (`3`, `4` or `5`)
    pub fn spindle(&self) -> (u8, Real) {
        (self.spindle, self.speed)
    }

    pub fn offset(&self, wcs: usize) -> TVector<Real> {
        self.offsets.get(wcs).copied().unwrap_or(TVector::new())
    }

    pub fn stored_positions(&self) -> (TVector<Real>, TVector<Real>) {
        (self.g28, self.g30)
    }

    /// `G92`, when applied
    pub fn g92(&self) -> TVector<Real> {
        match self.g92_applied {
            true => self.g92,
            false => TVector::new_with_coord(CoordSel::motion_relevant_axis(), Some(math::ZERO)),
        }
    }

    pub fn tool_length(&self) -> TVector<Real> {
        self.tool_length
    }

    /// The offset of the program coordinates in the machine frame (GRBL's `WCO`)
    pub fn work_offset(&self) -> TVector<Real> {
        self.offset(self.wcs as usize) + self.g92() + self.tool_length
    }

    /// The modal codes, as `$G` writes them, up to the tool
    pub fn write_modes(&self, w: &mut impl core::fmt::Write) -> core::fmt::Result {
        let g = |w: &mut dyn core::fmt::Write, tenths: u16| match tenths % 10 {
            0 => write!(w, "G{} ", tenths / 10),
            d => write!(w, "G{}.{} ", tenths / 10, d),
        };
        g(w, self.motion)?;
        g(w, WCS_CODES[(self.wcs as usize).min(WCS_COUNT - 1)])?;
        g(w, match self.plane {
            Plane::XY => 170,
            Plane::ZX => 180,
            Plane::YZ => 190,
        })?;
        g(w, if self.inches { 200 } else { 210 })?;
        g(w, if self.absolute { 900 } else { 910 })?;
        g(w, if self.inverse_time { 930 } else { 940 })?;
        write!(w, "M{} ", self.spindle)?;
        w.write_str(match self.coolant {
            0 => "M9 ",
            1 => "M7 ",
            2 => "M8 ",
            _ => "M7 M8 ",
        })?;
        write!(w, "T{}", self.tool)
    }

    /// The persistent part, value by value in a fixed order: the offsets, the stored positions and
    /// the tool table. `f` reads or replaces each one
    pub fn persistent(&mut self, mut f: impl FnMut(&mut Real)) {
        let vectors = self.offsets.iter_mut().chain([&mut self.g28, &mut self.g30]);
        for v in vectors {
            for (_, axis) in AXES {
                let mut value = v.get_coord(*axis).unwrap_or(math::ZERO);
                f(&mut value);
                v.set_coord(*axis, Some(value));
            }
        }
        for tool in self.tools.iter_mut() {
            f(&mut tool.length);
            f(&mut tool.radius);
        }
        let mut max_rpm = self.max_rpm();
        f(&mut max_rpm);
        self.max_rpm = Some(max_rpm);
        f(&mut self.min_rpm);
        let mut laser = if self.laser_mode { math::ONE } else { math::ZERO };
        f(&mut laser);
        self.laser_mode = !laser.is_zero();
        let mut limits = if hard_limits() { math::ONE } else { math::ZERO };
        f(&mut limits);
        set_hard_limits(!limits.is_zero());
    }

    /// The values [Self::persistent] gives
    pub const PERSISTENT: usize = (WCS_COUNT + 2) * AXES.len() + 2 * CNC_TOOLS + 4;

    /// A jog (`$J=`) as the planner takes it: in millimeters, its target (`G90`) in the machine frame
    pub fn resolve_jog(&self, jog: &crate::processing::grbl::Jog) -> crate::processing::grbl::Jog {
        let inches = jog.inches.unwrap_or(self.inches);
        let relative = jog.relative.unwrap_or(!self.absolute);
        let scale = if inches { Real::from_lit(254, 1) } else { math::ONE };
        let offset = match relative || jog.machine {
            true => TVector::new(),
            false => self.work_offset(),
        };
        let given = jog.coords.as_vector();
        let mut target = TVector::new();
        for (_, axis) in AXES {
            if let Some(v) = given.get_coord(*axis) {
                let v = if ROTARY.contains(*axis) { v } else { v * scale };
                target.set_coord(*axis, Some(v + offset.get_coord(*axis).unwrap_or(math::ZERO)));
            }
        }
        let mut coords = efsxyz(&target);
        coords.f = jog.coords.f.map(|f| f * scale);
        crate::processing::grbl::Jog {
            coords,
            relative: Some(relative),
            inches: Some(false),
            ..jog.clone()
        }
    }

    // ---- Checks

    /// The motion mode a block runs with: its own, or the modal one when axis words are left for it
    fn motion_of(&self, b: &Block) -> Option<u16> {
        match (b.code(Group::Motion), b.code(Group::NonModal)) {
            (Some(m), _) => Some(m),
            (None, Some(n)) if takes_axes(n) => None,
            // Its axis words are the tool length, not a move
            (None, _) if b.code(Group::ToolLength) == Some(431) => None,
            (None, _) if b.has_axes() || (is_arc(self.motion) && b.present & mask(&['i', 'j', 'k', 'r']) != 0) => {
                Some(self.motion)
            }
            _ => None,
        }
    }

    /// Checks a block as a whole. Nothing of a block refused runs
    pub fn check(&self, b: &Block) -> Result<(), u8> {
        if b.error != 0 {
            return Err(b.error);
        }
        let non_modal = b.code(Group::NonModal);
        let motion = self.motion_of(b);
        let axes_taken = non_modal.is_some_and(takes_axes) || (b.code(Group::ToolLength) == Some(431));
        // The words some code of the block uses
        let mut used = mask(&['f', 's', 't']);
        if axes_taken {
            used |= AXES_MASK;
            // `G80` alone takes no axis words
            if b.code(Group::Motion).is_some_and(|m| m != 800) {
                return Err(error::AXIS_CONFLICT);
            }
        }
        match non_modal {
            Some(40) => {
                used |= mask(&['p']);
                let p = b.word('p').ok_or(error::MISSING_WORD)?;
                if p < math::ZERO {
                    return Err(error::NEGATIVE);
                }
            }
            Some(100) => {
                used |= mask(&['l', 'p']);
                let (l, p) = (b.integer('l')?, b.integer('p')?.ok_or(error::MISSING_WORD)?);
                match l {
                    Some(2 | 20) => {
                        if usize::from(p) > WCS_COUNT {
                            return Err(error::INVALID_WCS);
                        }
                        if !b.has_axes() {
                            return Err(error::NO_AXIS_WORDS);
                        }
                    }
                    Some(1 | 10) => {
                        used |= mask(&['r']);
                        if p == 0 || usize::from(p) > CNC_TOOLS {
                            return Err(error::INVALID_TOOL);
                        }
                        if b.axes().not_nan_coords().difference(tool_axis()) != CoordSel::empty() {
                            return Err(error::UNSUPPORTED);
                        }
                        if !b.has_axes() && !b.has('r') {
                            return Err(error::NO_AXIS_WORDS);
                        }
                    }
                    Some(_) => return Err(error::UNSUPPORTED),
                    None => return Err(error::MISSING_WORD),
                }
            }
            Some(920) if !b.has_axes() => return Err(error::NO_AXIS_WORDS),
            _ => {}
        }
        match b.code(Group::ToolLength) {
            Some(430) => {
                used |= mask(&['h']);
                let h = b.integer('h')?.unwrap_or(self.tool_after(b)?);
                if usize::from(h) > CNC_TOOLS {
                    return Err(error::INVALID_TOOL);
                }
            }
            Some(431) if !b.has_axes() => return Err(error::NO_AXIS_WORDS),
            _ => {}
        }
        b.integer('t')?;
        if b.word('s').is_some_and(|s| s < math::ZERO) || b.word('f').is_some_and(|f| f < math::ZERO) {
            return Err(error::NEGATIVE);
        }
        if b.g53 && !matches!(motion, Some(0 | 10)) {
            return Err(error::G53_MOTION);
        }
        if let Some(m) = motion {
            if m != 800 {
                used |= AXES_MASK;
            }
            let inverse_time = b.code(Group::FeedMode).map_or(self.inverse_time, |g| g == 930);
            let moves = b.has_axes() || is_arc(m);
            if m != 0 && m != 800 && moves {
                let given = b.word('f').is_some_and(|f| f.is_defined_positive());
                let modal = self.feed.is_some_and(|f| f.is_defined_positive())
                    && b.word('f').is_none()
                    && b.code(Group::FeedMode).is_none_or(|g| (g == 930) == self.inverse_time);
                if !(given || (modal && !inverse_time)) {
                    return Err(error::UNDEFINED_FEED);
                }
            }
            if is_arc(m) {
                used |= mask(&['i', 'j', 'k', 'r']);
                let plane = self.plane_after(b);
                let (first, second) = plane.offsets(b.word('i'), b.word('j'), b.word('k'));
                let center = first.is_some() || second.is_some();
                match (center, b.has('r')) {
                    (true, true) => return Err(error::UNUSED_WORDS),
                    (false, false) => return Err(error::ARC_OFFSETS),
                    _ => {}
                }
                // The offset along the axis normal to the plane means nothing
                let normal = match plane {
                    Plane::XY => 'k',
                    Plane::ZX => 'j',
                    Plane::YZ => 'i',
                };
                if b.has(normal) {
                    return Err(error::UNUSED_WORDS);
                }
            }
            if is_probing(m) {
                if !b.has_axes() {
                    return Err(error::NO_AXIS_WORDS);
                }
                if inverse_time {
                    return Err(error::UNSUPPORTED);
                }
            }
            if is_cycle(m) {
                used |= mask(&['r', 'l', 'p', 'q']);
                if inverse_time {
                    return Err(error::UNSUPPORTED);
                }
                b.integer('l')?;
                let fresh = self.motion != m;
                let (_, _, normal) = self.plane_after(b).axes();
                if normal.is_empty() {
                    return Err(error::UNSUPPORTED);
                }
                if !b.has_axes() {
                    return Err(error::NO_AXIS_WORDS);
                }
                if fresh && (!b.has('r') || b.axes().get_coord(normal).is_none()) {
                    return Err(error::MISSING_WORD);
                }
                if matches!(m, 730 | 830) {
                    match b.word('q') {
                        Some(q) if !q.is_defined_positive() => return Err(error::NEGATIVE),
                        None if fresh => return Err(error::MISSING_WORD),
                        _ => {}
                    }
                }
                if b.word('p').is_some_and(|p| p < math::ZERO) {
                    return Err(error::NEGATIVE);
                }
                if matches!(m, 820 | 890) && fresh && !b.has('p') {
                    return Err(error::MISSING_WORD);
                }
            }
        }
        if b.has_axes() && used & AXES_MASK == 0 {
            return Err(error::UNUSED_AXIS_WORDS);
        }
        match b.present & !used {
            0 => Ok(()),
            _ => Err(error::UNUSED_WORDS),
        }
    }

    fn plane_after(&self, b: &Block) -> Plane {
        match b.code(Group::Plane) {
            Some(170) => Plane::XY,
            Some(180) => Plane::ZX,
            Some(190) => Plane::YZ,
            _ => self.plane,
        }
    }

    /// The tool in the spindle when the length offset of the block applies
    fn tool_after(&self, b: &Block) -> Result<u16, u8> {
        Ok(match b.tool_change {
            true => b.integer('t')?.unwrap_or(self.selected_tool),
            false => self.tool,
        })
    }

    // ---- Execution

    fn scale(&self, v: Real) -> Real {
        match self.inches {
            true => v * Real::from_lit(254, 1),
            false => v,
        }
    }

    /// A coordinate of the block in millimeters (the rotary axes are degrees in any unit)
    fn coordinate(&self, axis: CoordSel, v: Real) -> Real {
        match ROTARY.contains(axis) {
            true => v,
            false => self.scale(v),
        }
    }

    /// The target of the axes given, in the machine frame
    fn target(&self, b: &Block, position: Option<&TVector<Real>>) -> Result<TVector<Real>, Refusal> {
        let mut target = TVector::new();
        let offset = self.work_offset();
        for (ch, axis) in AXES {
            if let Some(v) = b.word(*ch) {
                let v = self.coordinate(*axis, v);
                let from = match (b.g53, self.absolute) {
                    (true, _) => math::ZERO,
                    (false, true) => offset.get_coord(*axis).unwrap_or(math::ZERO),
                    (false, false) => position
                        .ok_or(Refusal::Homing)?
                        .get_coord(*axis)
                        .unwrap_or(math::ZERO),
                };
                target.set_coord(*axis, Some(from + v));
            }
        }
        Ok(target)
    }

    /// The spindle speed at full power (GRBL's `$30`)
    pub fn max_rpm(&self) -> Real {
        self.max_rpm.unwrap_or(Real::from_f32(SPINDLE_MAX_RPM))
    }

    pub fn set_max_rpm(&mut self, rpm: Real) {
        self.max_rpm = Some(rpm);
    }

    /// The power of the spindle (0 to 255) at the programmed speed
    fn power(&self) -> Real {
        let max = self.max_rpm();
        if self.spindle == 5 || self.speed.is_zero() || !max.is_defined_positive() {
            return math::ZERO;
        }
        let speed = match self.speed < self.min_rpm {
            true => self.min_rpm,
            false => self.speed.min(max),
        };
        speed * Real::from_lit(255, 0) / max
    }

    fn cut(&self, target: TVector<Real>, feed: Real) -> Step {
        let mut words = efsxyz(&target);
        words.f = Some(feed);
        Step::Run(GCodeValue::G1(words))
    }

    fn rapid(target: TVector<Real>, m: &Machine) -> Step {
        let mut words = FXYZ::from(target);
        words.f = Some(m.rapid);
        Step::Run(GCodeValue::G0(words))
    }

    fn dwell(seconds: Real) -> Step {
        Step::Run(GCodeValue::G4(SP { s: None, p: Some(seconds * Real::from_lit(1000, 0)) }))
    }

    /// The next step of the block `b` (already checked, see [Self::check]), or `None` once done
    pub fn next(&mut self, b: &Block, run: &mut Execution, m: &Machine) -> Result<Option<Step>, Refusal> {
        loop {
            match run.stage {
                Stage::Modes => {
                    if let Some(g) = b.code(Group::Units) {
                        self.inches = g == 200;
                    }
                    if let Some(g) = b.code(Group::FeedMode) {
                        let inverse = g == 930;
                        if inverse != self.inverse_time {
                            // The feed rate of a mode means nothing in the other
                            self.feed = None;
                        }
                        self.inverse_time = inverse;
                    }
                    if let (Some(f), false) = (b.word('f'), self.inverse_time) {
                        self.feed = Some(self.scale(f));
                    }
                    if let Ok(Some(t)) = b.integer('t') {
                        self.selected_tool = t;
                    }
                    run.go(Stage::Spindle);
                }
                Stage::Spindle => {
                    run.go(Stage::ToolChange);
                    if let Some(s) = b.word('s') {
                        let changed = s != self.speed;
                        self.speed = s;
                        // Unless the spindle command of the block tells it
                        if changed && self.spindle != 5 && b.spindle == 0 {
                            return Ok(Some(Step::Spindle(self.spindle, self.power())));
                        }
                    }
                }
                Stage::ToolChange => {
                    if !b.tool_change || self.tool == self.selected_tool {
                        run.go(Stage::SpindleOn);
                        continue;
                    }
                    run.step += 1;
                    if run.step == 1 {
                        // Nobody changes the tool of a turning spindle
                        if self.spindle != 5 {
                            self.spindle = 5;
                            return Ok(Some(Step::Spindle(5, math::ZERO)));
                        }
                        continue;
                    }
                    self.tool = self.selected_tool;
                    run.go(Stage::SpindleOn);
                    return Ok(Some(Step::Pause(Pause::Tool(self.tool))));
                }
                Stage::SpindleOn => {
                    run.go(Stage::Mist);
                    if b.spindle != 0 {
                        self.spindle = b.spindle;
                        return Ok(Some(Step::Spindle(self.spindle, self.power())));
                    }
                }
                Stage::Mist => {
                    run.go(Stage::Flood);
                    if b.coolant & 4 != 0 {
                        self.coolant = 0;
                        return Ok(Some(Step::Run(GCodeValue::M9)));
                    }
                    if b.coolant & 1 != 0 {
                        self.coolant |= 1;
                        return Ok(Some(Step::Run(GCodeValue::M7)));
                    }
                }
                Stage::Flood => {
                    run.go(Stage::Dwell);
                    if b.coolant & 2 != 0 {
                        self.coolant |= 2;
                        return Ok(Some(Step::Run(GCodeValue::M8)));
                    }
                }
                Stage::Dwell => {
                    run.go(Stage::PlaneSelect);
                    if b.code(Group::NonModal) == Some(40) {
                        return Ok(Some(Self::dwell(b.word('p').unwrap_or(math::ZERO))));
                    }
                }
                Stage::PlaneSelect => {
                    run.go(Stage::Frames);
                    let plane = self.plane_after(b);
                    if plane != self.plane {
                        self.plane = plane;
                        return Ok(Some(Step::Run(match plane {
                            Plane::XY => GCodeValue::G17,
                            Plane::ZX => GCodeValue::G18,
                            Plane::YZ => GCodeValue::G19,
                        })));
                    }
                }
                Stage::Frames => {
                    self.frames(b);
                    run.go(Stage::NonModal);
                }
                Stage::NonModal => {
                    if let Some(step) = self.non_modal(b, run, m)? {
                        return Ok(Some(step));
                    }
                    run.go(Stage::Motion);
                }
                Stage::Motion => {
                    if let Some(step) = self.motion(b, run, m)? {
                        run.stop_after |= self.exact_stop && self.motion != 0;
                        return Ok(Some(step));
                    }
                    run.go(Stage::Stop);
                    if run.stop_after {
                        // `G61`: the motion comes to rest at the end of the move
                        return Ok(Some(Self::dwell(math::ZERO)));
                    }
                }
                Stage::Stop => {
                    let stop = b.stop;
                    run.go(if b.ends_program() { Stage::StopSpindle } else { Stage::Done });
                    if stop == 1 || (stop == 2 && self.optional_stop) {
                        return Ok(Some(Step::Pause(Pause::Program)));
                    }
                }
                Stage::StopSpindle => {
                    run.go(Stage::StopCoolant);
                    // Always: another host may have turned it on
                    self.spindle = 5;
                    return Ok(Some(Step::Spindle(5, math::ZERO)));
                }
                Stage::StopCoolant => {
                    run.go(Stage::End);
                    if self.coolant != 0 {
                        self.coolant = 0;
                        return Ok(Some(Step::Run(GCodeValue::M9)));
                    }
                }
                Stage::End => {
                    run.go(Stage::Done);
                    // The planner keeps the plane too: the initial one goes to it first
                    if self.plane != Plane::XY {
                        self.plane = Plane::XY;
                        run.go(Stage::End);
                        return Ok(Some(Step::Run(GCodeValue::G17)));
                    }
                    self.reset_modes();
                    return Ok(Some(Step::End));
                }
                Stage::Done => return Ok(None),
            }
        }
    }

    /// The modes and the offsets that come before the motion
    fn frames(&mut self, b: &Block) {
        match b.code(Group::ToolLength) {
            Some(490) => {
                self.tool_length = TVector::new_with_coord(CoordSel::motion_relevant_axis(), Some(math::ZERO));
            }
            Some(430) => {
                let h = b.integer('h').ok().flatten().unwrap_or(self.tool);
                let length = usize::from(h)
                    .checked_sub(1)
                    .and_then(|k| self.tools.get(k))
                    .map_or(math::ZERO, |t| t.length);
                self.tool_length = TVector::new_with_coord(CoordSel::motion_relevant_axis(), Some(math::ZERO));
                self.tool_length.set_coord(tool_axis(), Some(length));
            }
            Some(431) => {
                for (ch, axis) in AXES {
                    if let Some(v) = b.word(*ch) {
                        let v = self.coordinate(*axis, v);
                        self.tool_length.set_coord(*axis, Some(v));
                    }
                }
            }
            _ => {}
        }
        if let Some(g) = b.code(Group::Wcs)
            && let Some(k) = WCS_CODES.iter().position(|c| *c == g)
        {
            self.wcs = k as u8;
        }
        if let Some(g) = b.code(Group::Path) {
            self.exact_stop = g == 610;
        }
        if let Some(g) = b.code(Group::Distance) {
            self.absolute = g == 900;
        }
        if let Some(g) = b.code(Group::ArcDistance) {
            self.arc_absolute = g == 901;
        }
        if let Some(g) = b.code(Group::CycleReturn) {
            self.return_to_r = g == 990;
        }
    }

    fn non_modal(&mut self, b: &Block, run: &mut Execution, m: &Machine) -> Result<Option<Step>, Refusal> {
        let Some(code) = b.code(Group::NonModal) else {
            return Ok(None);
        };
        match code {
            280 | 300 => {
                run.step += 1;
                let stored = if code == 280 { self.g28 } else { self.g30 };
                match run.step {
                    // Through the point given, if any
                    1 if b.has_axes() => Ok(Some(Self::rapid(self.target(b, m.position.as_ref())?, m))),
                    1 | 2 => {
                        run.step = 2;
                        let axes = match b.has_axes() {
                            true => b.axes().not_nan_coords(),
                            false => CoordSel::motion_relevant_axis(),
                        };
                        Ok(Some(Self::rapid(stored.selecting(axes), m)))
                    }
                    _ => Ok(None),
                }
            }
            281 | 301 => {
                let position = m.position.ok_or(Refusal::Homing)?;
                match code {
                    281 => self.g28 = position,
                    _ => self.g30 = position,
                }
                self.dirty = true;
                Ok(None)
            }
            100 => self.set_data(b, m).map(|_| None),
            920 => {
                let position = m.position.ok_or(Refusal::Homing)?;
                let before = self.offset(self.wcs as usize) + self.tool_length;
                // The axes not given keep the offset in effect
                let mut g92 = self.g92();
                for (ch, axis) in AXES {
                    if let Some(v) = b.word(*ch) {
                        let at = |v: &TVector<Real>| v.get_coord(*axis).unwrap_or(math::ZERO);
                        g92.set_coord(*axis, Some(at(&position) - at(&before) - self.coordinate(*axis, v)));
                    }
                }
                self.g92 = g92;
                self.g92_applied = true;
                Ok(None)
            }
            921 => {
                self.g92 = TVector::new_with_coord(CoordSel::motion_relevant_axis(), Some(math::ZERO));
                self.g92_applied = false;
                Ok(None)
            }
            922 => {
                self.g92_applied = false;
                Ok(None)
            }
            923 => {
                self.g92_applied = true;
                Ok(None)
            }
            _ => Ok(None),
        }
    }

    /// `G10`: a work offset (`L2`, or `L20` from the position), or a tool (`L1`, or `L10` from the
    /// position)
    fn set_data(&mut self, b: &Block, m: &Machine) -> Result<(), Refusal> {
        let l = b.integer('l')?.unwrap_or(0);
        let p = usize::from(b.integer('p')?.unwrap_or(0));
        let from_position = l >= 10;
        let position = match from_position {
            true => m.position.ok_or(Refusal::Homing)?,
            false => TVector::new(),
        };
        let at = |v: &TVector<Real>, axis: CoordSel| v.get_coord(axis).unwrap_or(math::ZERO);
        if matches!(l, 1 | 10) {
            let radius = b.word('r').map(|r| self.scale(r));
            let axis = tool_axis();
            let length = b.axes().get_coord(axis).map(|v| {
                let v = self.scale(v);
                match from_position {
                    // The length with which the position reads the value given
                    true => at(&position, axis) - at(&self.offset(self.wcs as usize), axis) - at(&self.g92(), axis) - v,
                    false => v,
                }
            });
            if let Some(tool) = p.checked_sub(1).and_then(|k| self.tools.get_mut(k)) {
                tool.length = length.unwrap_or(tool.length);
                tool.radius = radius.unwrap_or(tool.radius);
            }
        } else {
            let k = p.checked_sub(1).unwrap_or(self.wcs as usize);
            let other = self.g92() + self.tool_length;
            let mut offset = self.offset(k);
            for (ch, axis) in AXES {
                if let Some(v) = b.word(*ch) {
                    let v = self.coordinate(*axis, v);
                    offset.set_coord(*axis, Some(match from_position {
                        true => at(&position, *axis) - at(&other, *axis) - v,
                        false => v,
                    }));
                }
            }
            if let Some(slot) = self.offsets.get_mut(k) {
                *slot = offset;
            }
        }
        self.dirty = true;
        Ok(())
    }

    fn motion(&mut self, b: &Block, run: &mut Execution, m: &Machine) -> Result<Option<Step>, Refusal> {
        let Some(code) = self.motion_of(b) else {
            return Ok(None);
        };
        if is_cycle(code) {
            return self.canned_cycle(code, b, run, m);
        }
        let first = run.step == 0;
        run.step = 1;
        self.motion = code;
        if !first || code == 800 || !(b.has_axes() || is_arc(code)) {
            return Ok(None);
        }
        let target = self.target(b, m.position.as_ref())?;
        match code {
            0 => Ok(Some(Self::rapid(target, m))),
            #[cfg(all(feature = "with-homing", feature = "with-z-axis"))]
            382..=385 => {
                let position = m.position.ok_or(Refusal::Homing)?;
                let path = (target - position).selecting(target.not_nan_coords());
                if !path.norm2().is_some_and(|d| d.is_defined_positive()) {
                    return Err(error::INVALID_TARGET.into());
                }
                let mut words = FXYZ::from(target);
                words.f = self.feed;
                Ok(Some(Step::Run(GCodeValue::G38(words, (code % 10) as u8))))
            }
            #[cfg(feature = "with-arcs")]
            20 | 30 => self.arc(b, target, m).map(Some),
            _ => {
                let feed = match self.inverse_time {
                    false => self.feed.unwrap_or(math::ZERO),
                    // The move takes 1/F minutes
                    true => {
                        let position = m.position.ok_or(Refusal::Homing)?;
                        let path = (target - position).selecting(target.not_nan_coords());
                        path.norm2().unwrap_or(math::ZERO) * b.word('f').unwrap_or(math::ZERO)
                    }
                };
                // Nowhere to go
                if self.inverse_time && !feed.is_defined_positive() {
                    return Ok(None);
                }
                Ok(Some(self.cut(target, feed)))
            }
        }
    }

    #[cfg(feature = "with-arcs")]
    fn arc(&self, b: &Block, target: TVector<Real>, m: &Machine) -> Result<Step, Refusal> {
        let position = m.position.ok_or(Refusal::Homing)?;
        let offset = self.work_offset();
        let at = |v: &TVector<Real>, axis: CoordSel| v.get_coord(axis).unwrap_or(math::ZERO);
        let (first, second, normal) = self.plane.axes();
        // The center from the start point
        let center = |ch: char, axis: CoordSel| {
            b.word(ch).map(|v| match self.arc_absolute {
                true => self.scale(v) + at(&offset, axis) - at(&position, axis),
                false => self.scale(v),
            })
        };
        let coord = |ch: char| AXES.iter().find(|(c, _)| *c == ch).map_or(CoordSel::empty(), |(_, a)| *a);
        let (i, j, k) = (center('i', coord('x')), center('j', coord('y')), center('k', coord('z')));
        let r = b.word('r').map(|r| self.scale(r));
        let end = |axis: CoordSel| target.get_coord(axis).unwrap_or(at(&position, axis));
        let (dx, dy) = (end(first) - at(&position, first), end(second) - at(&position, second));
        let geometry = hwa::controllers::motion_control::ArcGeometry::new(
            (at(&position, first), at(&position, second)),
            (end(first), end(second)),
            self.plane.offsets(i, j, k),
            r,
            self.motion == 20,
        )
        .map_err(|_| if r.is_some() { error::ARC_RADIUS } else { error::INVALID_TARGET })?;
        match r {
            // A radius shorter than half the way
            Some(r) => {
                let chord = (dx * dx + dy * dy).sqrt().unwrap_or(math::ZERO);
                if chord * math::HALF > r.abs() + Real::from_lit(5, 3) {
                    return Err(error::ARC_RADIUS.into());
                }
            }
            // Both ends at the same distance of the center, as GRBL checks it
            None => {
                let (ex, ey) = (end(first) - geometry.center.0, end(second) - geometry.center.1);
                let end_radius = (ex * ex + ey * ey).sqrt().unwrap_or(math::ZERO);
                let miss = (end_radius - geometry.radius).abs();
                if miss > Real::from_lit(5, 3)
                    && (miss > Real::from_lit(5, 1) || miss > geometry.radius * Real::from_lit(1, 3))
                {
                    return Err(error::INVALID_TARGET.into());
                }
            }
        }
        let feed = match self.inverse_time {
            false => self.feed.unwrap_or(math::ZERO),
            true => {
                let (length, rise) = (geometry.length(), end(normal) - at(&position, normal));
                let path = (length * length + rise * rise).sqrt().unwrap_or(length);
                path * b.word('f').unwrap_or(math::ZERO)
            }
        };
        let mut coords = efsxyz(&target);
        coords.f = Some(feed);
        let arc = crate::processing::ARC { coords, i, j, k, r };
        Ok(Step::Run(match self.motion {
            20 => GCodeValue::G2(arc),
            _ => GCodeValue::G3(arc),
        }))
    }

    /// The drilling and boring cycles: `G73`, `G81`, `G82`, `G83`, `G85`, `G86`, `G89`, along the axis
    /// normal to the plane
    fn canned_cycle(&mut self, code: u16, b: &Block, run: &mut Execution, m: &Machine) -> Result<Option<Step>, Refusal> {
        /// The steps of a hole. The pecks go back from `PECKED` to `PECK`
        const START: u8 = 0;
        const CLEAR: u8 = 1;
        const TRAVEL: u8 = 2;
        const APPROACH: u8 = 3;
        const PECK: u8 = 4;
        const PECKED: u8 = 5;
        const BACK: u8 = 6;
        const DWELL: u8 = 7;
        const SPINDLE_OFF: u8 = 8;
        const OUT: u8 = 9;
        const SPINDLE_ON: u8 = 10;
        const NEXT: u8 = 11;
        let position = m.position.ok_or(Refusal::Homing)?;
        let (_, _, normal) = self.plane.axes();
        let along = |v: Real| TVector::new().with_coord(normal, Some(v));
        let level = position.get_coord(normal).unwrap_or(math::ZERO);
        let clearance = Real::from_lit(PECK_CLEARANCE.0, PECK_CLEARANCE.1);
        loop {
            match run.step {
                START => {
                    if !is_cycle(self.motion) {
                        self.cycle = Cycle { initial: level, ..Cycle::NONE };
                    }
                    self.motion = code;
                    let offset = self.work_offset().get_coord(normal).unwrap_or(math::ZERO);
                    let c = &mut self.cycle;
                    let scale = if self.inches { Real::from_lit(254, 1) } else { math::ONE };
                    // Relative: R from the initial level, the bottom from R
                    if let Some(r) = b.word('r') {
                        let from = if self.absolute { offset } else { c.initial };
                        c.retract = from + r * scale;
                    }
                    if let Some(z) = b.axes().get_coord(normal) {
                        let from = if self.absolute { offset } else { c.retract };
                        c.bottom = from + z * scale;
                    }
                    if let Some(q) = b.word('q') {
                        c.peck = q * scale;
                    }
                    if let Some(p) = b.word('p') {
                        c.dwell_s = p;
                    }
                    if c.bottom > c.retract {
                        return Err(error::INVALID_TARGET.into());
                    }
                    run.repeats = b.integer('l')?.unwrap_or(1);
                    if run.repeats == 0 {
                        return Ok(None);
                    }
                    run.step = CLEAR;
                }
                CLEAR => {
                    run.step = TRAVEL;
                    if level < self.cycle.retract {
                        return Ok(Some(Self::rapid(along(self.cycle.retract), m)));
                    }
                }
                TRAVEL => {
                    run.step = APPROACH;
                    let mut plane = self.target(b, Some(&position))?;
                    plane.set_coord(normal, None);
                    if !plane.not_nan_coords().is_empty() {
                        return Ok(Some(Self::rapid(plane, m)));
                    }
                }
                APPROACH => {
                    run.step = PECK;
                    run.depth = self.cycle.retract;
                    if level != self.cycle.retract {
                        return Ok(Some(Self::rapid(along(self.cycle.retract), m)));
                    }
                }
                PECK => {
                    run.step = PECKED;
                    run.depth = match code {
                        730 | 830 if self.cycle.peck.is_defined_positive() => {
                            (run.depth - self.cycle.peck).max(self.cycle.bottom)
                        }
                        _ => self.cycle.bottom,
                    };
                    return Ok(Some(self.cut(along(run.depth), self.feed.unwrap_or(math::ZERO))));
                }
                PECKED => {
                    if run.depth <= self.cycle.bottom {
                        run.step = DWELL;
                        continue;
                    }
                    if code == 730 {
                        // Breaks the chip, and goes on
                        run.step = PECK;
                        return Ok(Some(Self::rapid(along((run.depth + clearance).min(self.cycle.retract)), m)));
                    }
                    // Out of the hole to clear the chips, and back
                    run.step = BACK;
                    return Ok(Some(Self::rapid(along(self.cycle.retract), m)));
                }
                BACK => {
                    run.step = PECK;
                    return Ok(Some(Self::rapid(along((run.depth + clearance).min(self.cycle.retract)), m)));
                }
                DWELL => {
                    run.step = SPINDLE_OFF;
                    if matches!(code, 820 | 860 | 890) && self.cycle.dwell_s.is_defined_positive() {
                        return Ok(Some(Self::dwell(self.cycle.dwell_s)));
                    }
                }
                SPINDLE_OFF => {
                    run.step = OUT;
                    if code == 860 && self.spindle != 5 {
                        return Ok(Some(Step::Spindle(5, math::ZERO)));
                    }
                }
                OUT => {
                    run.step = SPINDLE_ON;
                    let up = match self.return_to_r {
                        true => self.cycle.retract,
                        false => self.cycle.initial.max(self.cycle.retract),
                    };
                    // `G85`, `G89`: out at the feed rate up to R
                    if matches!(code, 850 | 890) && level < self.cycle.retract {
                        if up > self.cycle.retract {
                            run.step = OUT;
                        }
                        return Ok(Some(self.cut(along(self.cycle.retract), self.feed.unwrap_or(math::ZERO))));
                    }
                    return Ok(Some(Self::rapid(along(up), m)));
                }
                SPINDLE_ON => {
                    run.step = NEXT;
                    if code == 860 && self.spindle != 5 {
                        return Ok(Some(Step::Spindle(self.spindle, self.power())));
                    }
                }
                _ => {
                    run.repeats -= 1;
                    if run.repeats == 0 {
                        return Ok(None);
                    }
                    run.step = CLEAR;
                }
            }
        }
    }
}

const WCS_CODES: [u16; WCS_COUNT] = [540, 550, 560, 570, 580, 590, 591, 592, 593];

/// The axes in degrees
const ROTARY: CoordSel = {
    let axes = CoordSel::empty();
    #[cfg(feature = "with-a-axis")]
    let axes = axes.union(CoordSel::A);
    #[cfg(feature = "with-b-axis")]
    let axes = axes.union(CoordSel::B);
    #[cfg(feature = "with-c-axis")]
    let axes = axes.union(CoordSel::C);
    axes
};

/// The axis of the tool length
const fn tool_axis() -> CoordSel {
    #[cfg(feature = "with-z-axis")]
    return CoordSel::Z;
    #[cfg(not(feature = "with-z-axis"))]
    CoordSel::empty()
}

fn efsxyz(v: &TVector<Real>) -> EFSXYZ {
    let _ = v;
    EFSXYZ {
        f: None,
        s: None,
        #[cfg(feature = "with-e-axis")]
        e: None,
        #[cfg(feature = "with-x-axis")]
        x: v.x,
        #[cfg(feature = "with-y-axis")]
        y: v.y,
        #[cfg(feature = "with-z-axis")]
        z: v.z,
        #[cfg(feature = "with-a-axis")]
        a: v.a,
        #[cfg(feature = "with-b-axis")]
        b: v.b,
        #[cfg(feature = "with-c-axis")]
        c: v.c,
        #[cfg(feature = "with-i-axis")]
        i: v.i,
        #[cfg(feature = "with-j-axis")]
        j: v.j,
        #[cfg(feature = "with-k-axis")]
        k: v.k,
        #[cfg(feature = "with-u-axis")]
        u: v.u,
        #[cfg(feature = "with-v-axis")]
        v: v.v,
        #[cfg(feature = "with-w-axis")]
        w: v.w,
    }
}

#[cfg(all(
    test,
    feature = "with-x-axis",
    feature = "with-y-axis",
    feature = "with-z-axis",
    not(feature = "with-e-axis")
))]
#[path = "rs274_tests.rs"]
mod tests;
