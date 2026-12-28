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
use crate::processing::grbl::StartupLine;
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
    /// An input or an output that the machine has not, or a value out of its range (grblHAL's)
    pub const OUT_OF_RANGE: u8 = 39;
    /// A negative value
    pub const NEGATIVE: u8 = 4;
    /// Something that can not be done with the cutter compensation on. These ones are of printhor
    pub const COMP_ACTIVE: u8 = 90;
    /// The tool does not fit in the contour: an arc, or a move between two inner corners, too small for it
    pub const COMP_RADIUS: u8 = 91;
    /// The first move of the compensation is not a line longer than the radius of the tool
    pub const COMP_ENTRY: u8 = 92;
    /// Too many commands without a move of the plane, with the compensation on
    pub const COMP_TOO_LONG: u8 = 93;
    /// A tapping cycle (`G84`, `G74`) with the spindle stopped, or turning the other way round. Also a back
    /// boring one (`G87`) with it stopped
    pub const TAP_SPINDLE: u8 = 94;
    /// A program can not begin at that line (`$L`): the line is not in it, it is in a contour with the cutter
    /// compensation, or what is before it needs a probing or another tool
    pub const NOT_FROM_HERE: u8 = 95;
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
static INTERPRETER: SharedInterpreter = SharedInterpreter::new(Interpreter::new());

pub type SharedInterpreter = embassy_sync::mutex::Mutex<embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex, Interpreter>;
pub type InterpreterGuard =
    embassy_sync::mutex::MutexGuard<'static, embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex, Interpreter>;

/// The block delete switch: whether the lines that begin with `/` are skipped (`$B` toggles it)
pub static BLOCK_DELETE: AtomicBool = AtomicBool::new(true);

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

/// Changes the dialect of the machine to the one stored (`M803 S<n> P1`), or to that of the build
fn set_machine_dialect(dialect: Option<bool>) {
    ENABLED.store(dialect.unwrap_or(DIALECT_RS274NGC), Ordering::Release);
}

/// Changes the dialect of the machine
#[cfg(test)]
pub fn set_enabled(on: bool) {
    ENABLED.store(on, Ordering::Release);
}

/// The interpreter of the machine. Never kept across an await
pub async fn state() -> InterpreterGuard {
    INTERPRETER.lock().await
}

/// The work coordinate systems with a code of their own: G54 to G59, G59.1 to G59.3
pub const WCS_NAMED: usize = WCS_CODES.len();

/// The additional ones: `G54.1 P1` and so on
#[const_env::env_item("CNC_WCS_EXTRA")]
pub const CNC_WCS_EXTRA: usize = 8;
const _: () = assert!(CNC_WCS_EXTRA <= 99, "CNC_WCS_EXTRA: 99 at most");

/// All of them, numbered from 1 in `G10 L2 P`: the additional ones follow G59.3
pub const WCS_COUNT: usize = WCS_NAMED + CNC_WCS_EXTRA;

/// Whether the work coordinate systems can be rotated (`G10 L2 R`): around Z
const TURNS: bool = cfg!(all(feature = "with-x-axis", feature = "with-y-axis"));

#[cfg(feature = "with-gcode-params")]
const PARAMS_STORED: usize = super::params::CNC_PARAMS_STORED;
#[cfg(not(feature = "with-gcode-params"))]
const PARAMS_STORED: usize = 0;

/// The tools of the tool table (numbered from 1)
#[const_env::env_item("CNC_TOOLS")]
pub const CNC_TOOLS: usize = 16;

/// What `M6` does (grblHAL's `$341`), without a macro of its own
const CHANGE_BY_HAND: u8 = 0;
/// It takes the tool over the tool setter, that is at the origin of G59.3, and measures it
const CHANGE_MEASURED: u8 = 3;
const CHANGE_IGNORED: u8 = 4;

/// Whether there is an input to measure the tools with
const TOOL_SETTER: bool = cfg!(all(feature = "with-homing", feature = "with-z-axis"));

/// The system of the tool setter: G59.3
const SETTER_WCS: usize = WCS_NAMED - 1;

/// How far from the top of the travel the tools are changed (its switch may be there), and how much the
/// tool comes back between its two contacts (mm)
#[cfg(all(feature = "with-homing", feature = "with-z-axis"))]
const CHANGE_CLEARANCE: i64 = 5;
#[cfg(all(feature = "with-homing", feature = "with-z-axis"))]
const SETTER_PULL_OFF: i64 = 2;

/// The change of the tools (grblHAL's `$341` to `$344`)
#[derive(Clone, Copy)]
struct ToolChange {
    mode: u8,
    /// How far down the tool setter is searched (mm), and the feed rates of its second and first contacts
    /// (mm/min). `None`: [ToolChange::WORDS]
    words: [Option<Real>; 3],
}

impl ToolChange {
    const DEFAULT: Self = Self {
        mode: CHANGE_BY_HAND,
        words: [None; 3],
    };
    const WORDS: [i64; 3] = [50, 25, 200];
    const DISTANCE: usize = 0;
    #[cfg(all(feature = "with-homing", feature = "with-z-axis"))]
    const SLOW: usize = 1;
    #[cfg(all(feature = "with-homing", feature = "with-z-axis"))]
    const FAST: usize = 2;

    fn word(&self, k: usize) -> Real {
        let given = self.words.get(k).copied().flatten();
        given.unwrap_or_else(|| Real::from_lit(Self::WORDS.get(k).copied().unwrap_or(0), 0))
    }
}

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
        40 | 100 | 280 | 281 | 300 | 301 | 520 | 920 | 921 | 922 | 923 => Group::NonModal,
        0 | 10 | 800 | 810 | 820 | 730 | 740 | 830 | 840 | 850 | 860 | 870 | 880 | 890 => Group::Motion,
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
        #[cfg(feature = "with-cutter-comp")]
        410 | 411 | 420 | 421 => Group::CutterComp,
        430 | 431 | 432 | 490 => Group::ToolLength,
        980 | 990 => Group::CycleReturn,
        540 | 550 | 560 | 570 | 580 | 590 | 591 | 592 | 593 => Group::Wcs,
        541 if CNC_WCS_EXTRA > 0 => Group::Wcs,
        610 | 611 | 640 => Group::Path,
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
    pub spindle: u8,
    /// Bit 0 `M7`, bit 1 `M8`, bit 2 `M9`
    coolant: u8,
    /// `M62` to `M68`: an output, or a wait for an input (0: none)
    io: u8,
    tool_change: bool,
    /// The tool is put already, without any change of it: the one of `Q` (`M61`), or the one selected (at
    /// the end of the `M6` macro)
    tool_put: ToolPut,
    /// `M98`, `G65` or `M100` to `M199`: a call to a subroutine. `M99`: its end
    #[cfg(feature = "with-gcode-params")]
    jump: u8,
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
            io: 0,
            tool_change: false,
            tool_put: ToolPut::No,
            #[cfg(feature = "with-gcode-params")]
            jump: 0,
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
            && self.io == 0
            && !self.tool_change
            && self.tool_put == ToolPut::No
            && !self.jumps()
            && self.error == 0
    }

    fn jumps(&self) -> bool {
        #[cfg(feature = "with-gcode-params")]
        return self.jump != 0;
        #[cfg(not(feature = "with-gcode-params"))]
        false
    }

    /// The call to a subroutine, or the end of one, when it is one of them
    #[cfg(feature = "with-gcode-params")]
    pub fn jump(&self) -> Option<Result<Jump, u8>> {
        if self.jump == 0 || self.error != 0 {
            return None;
        }
        // Alone in its line
        let alone = self.g.iter().all(|g| *g == 0)
            && !self.g53
            && self.stop == 0
            && self.spindle == 0
            && self.coolant == 0
            && self.io == 0
            && !self.tool_change
            && self.tool_put == ToolPut::No;
        let words = match self.jump {
            98 => mask(&['p', 'l']),
            99 => 0,
            _ => u32::MAX,
        };
        if !alone || self.present & !words != 0 {
            return Some(Err(error::UNUSED_WORDS));
        }
        Some(match self.jump {
            98 | 65 => self.integer('p').and_then(|p| {
                let number = p.ok_or(error::MISSING_WORD)?;
                let times = self.integer('l')?.unwrap_or(1);
                Ok(Jump::Call { number, times, arguments: self.jump == 65 })
            }),
            99 => Ok(Jump::Return),
            code => Ok(Jump::User(code)),
        })
    }

    /// The arguments of `G65` or `M100` to `M199`: the parameter of each word, as Fanuc's (`A` is `#1`, `B`
    /// `#2`...). `P` and `L`, that `G65` uses, are `#16` and `#12` in the others
    #[cfg(feature = "with-gcode-params")]
    pub fn arguments(&self) -> impl Iterator<Item = (u16, Real)> + '_ {
        const LETTERS: [(char, u16); 21] = [
            ('a', 1), ('b', 2), ('c', 3), ('d', 7), ('e', 8), ('f', 9), ('h', 11), ('i', 4), ('j', 5), ('k', 6),
            ('q', 17), ('r', 18), ('s', 19), ('t', 20), ('u', 21), ('v', 22), ('w', 23), ('x', 24), ('y', 25),
            ('z', 26), ('p', 16),
        ];
        let own = self.jump == 65;
        LETTERS
            .into_iter()
            .chain([('l', 12)])
            .filter(move |(ch, _)| !own || !matches!(ch, 'p' | 'l'))
            .filter_map(|(ch, n)| self.word(ch).map(|value| (n, value)))
    }

    /// `M98` and `M6` give none
    #[cfg(all(feature = "with-gcode-params", feature = "with-print-job"))]
    pub fn has_arguments(&self) -> bool {
        !matches!(self.jump, 0 | 98)
    }

    /// The rest of a block with `M6` once its macro did the change
    #[cfg(feature = "with-gcode-params")]
    pub fn changed(mut self) -> Self {
        self.tool_change = false;
        self.tool_put = ToolPut::Selected;
        self
    }

    /// Whether it ends the program (`M2`, `M30`)
    pub fn ends_program(&self) -> bool {
        matches!(self.stop, 3 | 31)
    }

    /// Whether nothing of it was refused while it was read
    #[cfg(feature = "with-gcode-params")]
    pub fn is_right(&self) -> bool {
        self.error == 0
    }

    pub fn fail(&mut self, code: u8) {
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
                    #[cfg(feature = "with-gcode-params")]
                    None if g == 650 => match self.jump {
                        0 => self.jump = 65,
                        _ => self.fail(error::MODAL_GROUP),
                    },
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
                Some(610) => self.tool_put = ToolPut::Given,
                Some(m @ (70 | 80 | 90)) => {
                    let bit = 1 << (m / 10 - 7);
                    // M7 and M8 together are both coolants. M9 excludes them
                    match self.coolant & bit != 0 || (self.coolant != 0 && (m == 90 || self.coolant & 4 != 0)) {
                        true => self.fail(error::MODAL_GROUP),
                        false => self.coolant |= bit,
                    }
                }
                Some(m @ 620..=680) if m % 10 == 0 => match self.io {
                    0 => self.io = (m / 10) as u8,
                    _ => self.fail(error::MODAL_GROUP),
                },
                #[cfg(feature = "with-gcode-params")]
                Some(m) if m == 980 || m == 990 || is_user_code(m) => match self.jump {
                    0 => self.jump = (m / 10) as u8,
                    _ => self.fail(error::MODAL_GROUP),
                },
                _ => return Push::Foreign,
            },
            // The number of the program (`O1000`): nothing to do
            'o' if value.is_some() => {}
            _ => match (slot(ch), value) {
                (None, _) => return Push::Foreign,
                (Some(_), None) => self.fail(error::BAD_NUMBER),
                (Some(k), Some(value)) => self.keep(k, crate::helpers::to_fixed(value)),
            },
        }
        Push::Taken
    }

    fn keep(&mut self, k: usize, value: Real) {
        if self.present & (1 << k) != 0 {
            self.fail(error::REPEATED_WORD);
        } else if let Some(word) = self.words.get_mut(k) {
            self.present |= 1 << k;
            *word = value;
        }
    }

    /// The next word of the line, with a value evaluated: the one of a code as if it was written
    #[cfg(feature = "with-gcode-params")]
    pub fn push_value(&mut self, ch: char, value: Real) -> Push {
        match slot(ch) {
            Some(k) => {
                self.keep(k, value);
                Push::Taken
            }
            None => self.push(ch, literal(value)),
        }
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

    /// The `P` of the motion: with `G54.1`, it is the one of the work coordinate system
    fn motion_p(&self) -> Option<Real> {
        self.word('p').filter(|_| self.code(Group::Wcs) != Some(541))
    }

    /// The control input it waits for (`M66`), from 0
    pub fn waits_for(&self) -> Option<u8> {
        match self.io {
            66 => self.integer('p').ok().flatten().map(|p| p.min(255) as u8),
            _ => None,
        }
    }

    /// Whether its axis words are the length of the tool (`G43.1`, `G43.2`), not a move
    fn gives_length(&self) -> bool {
        match self.code(Group::ToolLength) {
            Some(431) => true,
            Some(432) => !self.has('h'),
            _ => false,
        }
    }

    fn has_axes(&self) -> bool {
        self.present & AXES_MASK != 0
    }
}

/// See [Block::jump]
#[cfg(feature = "with-gcode-params")]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Jump {
    /// `M98 P<number> L<times>`, or `G65` with its arguments
    Call { number: u16, times: u16, arguments: bool },
    /// `M100` to `M199`
    User(u8),
    /// `M99`
    Return,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum ToolPut {
    No,
    /// `M61 Q<tool>`
    Given,
    #[cfg(feature = "with-gcode-params")]
    Selected,
}

/// Whether an M code (in tenths) is of the user: `M100` to `M199`, but those this firmware has
#[cfg(feature = "with-gcode-params")]
fn is_user_code(m: u16) -> bool {
    m % 10 == 0
        && matches!(m / 10, 100..=199)
        && super::gcode_parser::init_current('m', Some((i32::from(m / 10), 0))).is_none()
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

/// A value as it would be written: its mantissa and its decimals (up to 4), if it fits
#[cfg(feature = "with-gcode-params")]
pub fn literal(value: Real) -> Option<(i32, u8)> {
    [(10_000, 4), (100, 2), (1, 0)]
        .into_iter()
        .filter(|(scale, _)| value.abs() < Real::from_lit(i64::from(i32::MAX) / scale, 0))
        .find_map(|(scale, decimals)| (value * Real::from_lit(scale, 0)).round().to_i32().map(|v| (v, decimals)))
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
    /// The motion ends, and the tapping begins or ends: until then neither the overrides nor the feed hold
    /// touch it, the feed rate goes with the speed of the spindle
    Tapping(bool),
    /// The tool is under the part from here on, or it is out of it once the motion ends: Z is not to be raised
    Under(bool),
    /// An auxiliary output (`0` that of the layer fan, `1` that of the extra one) at a power (percent):
    /// between the moves before and after it, or at once
    Output { output: u8, percent: u8, now: bool },
    /// The motion ends, and the program waits for an input (`M66`, see [Wait])
    Wait(Wait),
    /// The motion ends, and the program waits for the cycle start (`M0`, `M1`, `M6`)
    Pause(Pause),
    /// The program ends (`M2`, `M30`): its modal state is already the initial one
    End,
}

/// `M66`: a control input, and how it is waited for
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Wait {
    pub input: u8,
    pub until: Until,
    pub timeout_s: Real,
}

/// The `L` of `M66`
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Until {
    /// It is only read
    Now,
    Rise,
    Fall,
    On,
    Off,
}

/// Whether the machine has an auxiliary output
fn has_output(output: u16) -> bool {
    match output {
        0 => cfg!(feature = "with-fan-layer"),
        1 => cfg!(feature = "with-fan-extra-1"),
        _ => false,
    }
}

/// Why the program waits
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Pause {
    /// `M0`, `M1`
    Program,
    /// `M6`: the tool to put
    Tool(u16),
    /// `G87`: the tool is turned by hand until its edge points away from the shift
    Orient,
    /// `$L`: the tool is over the line where the program begins
    Approach,
}

/// What the interpreter asks of the machine
#[derive(Clone, Copy)]
pub struct Machine {
    /// The position planned so far (machine frame), when it is known
    pub position: Option<TVector<Real>>,
    /// The feed rate of the rapids (mm/min): each axis is limited by its own maximum
    pub rapid: Real,
    /// The travel of the axis of the tool (machine frame), when it is known
    pub travel: Option<(Real, Real)>,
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
    /// How much each system is turned around its origin (degrees, counter-clockwise in XY)
    turns: [Real; WCS_COUNT],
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
    tool_change: ToolChange,
    /// The dialect of the machine, when it is not that of the build (`M803 S<n> P1`)
    pub dialect: Option<bool>,
    /// `M1` stops
    pub optional_stop: bool,
    /// Where the last probing (`G38.2`...) ended (machine frame), and whether it found the contact
    probed: TVector<Real>,
    probe_found: bool,
    /// What the persistent part of the state changed (offsets, stored positions, tools)
    pub dirty: bool,
    /// The startup lines (`$N0`, `$N1`)
    pub startup: [StartupLine; 2],
    /// The text of `$I` (`$I=`)
    pub info: StartupLine,
    /// Only checking the blocks
    check: Option<Check>,
    #[cfg(feature = "with-cutter-comp")]
    comp: super::cutter_comp::CutterComp,
    #[cfg(feature = "with-cutter-comp")]
    comp_stops: u32,
    /// The parameters of the programs (`#1`, `#<name>`)
    #[cfg(feature = "with-gcode-params")]
    pub params: super::params::Params,
    /// What the last `M66` read (`#5399`): 1 or 0, -1 without its input in time
    #[cfg(feature = "with-gcode-params")]
    waited: Real,
    /// Where the last command left the machine (machine frame), when it is known
    #[cfg(feature = "with-gcode-params")]
    pub position: Option<TVector<Real>>,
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
    /// `G87`: the shift of the tool in X and Y, and how high it bores
    shift: (Real, Real),
    top: Real,
}

impl Cycle {
    const NONE: Self = Self {
        initial: math::ZERO,
        retract: math::ZERO,
        bottom: math::ZERO,
        peck: math::ZERO,
        dwell_s: math::ZERO,
        shift: (math::ZERO, math::ZERO),
        top: math::ZERO,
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
    /// Where the tool change began (X, Y)
    #[cfg(all(feature = "with-homing", feature = "with-z-axis"))]
    from: (Real, Real),
    stop_after: bool,
    approach: Option<Approach>,
}

impl Execution {
    pub const fn new() -> Self {
        Self {
            stage: Stage::Modes,
            step: 0,
            repeats: 0,
            depth: math::ZERO,
            #[cfg(all(feature = "with-homing", feature = "with-z-axis"))]
            from: (math::ZERO, math::ZERO),
            stop_after: false,
            approach: None,
        }
    }

    /// Not a block: the approach to the line where a program begins (`$L`)
    #[cfg(feature = "with-print-job")]
    pub const fn approaching(approach: Approach) -> Self {
        Self { approach: Some(approach), ..Self::new() }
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
    Io,
    ToolChange,
    SpindleOn,
    Mist,
    Flood,
    Dwell,
    PlaneSelect,
    #[cfg(feature = "with-cutter-comp")]
    CutterComp,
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
    matches!(motion, 730 | 740 | 810 | 820 | 830 | 840 | 850 | 860 | 870 | 880 | 890)
}

/// Tapping: right-hand threads (`G84`) and left-hand ones (`G74`)
fn is_tapping(motion: u16) -> bool {
    matches!(motion, 740 | 840)
}

fn is_probing(motion: u16) -> bool {
    matches!(motion, 382..=385)
}

fn is_arc(motion: u16) -> bool {
    matches!(motion, 20 | 30)
}

/// The non-modal codes that take the axis words
fn takes_axes(non_modal: u16) -> bool {
    matches!(non_modal, 100 | 280 | 300 | 520 | 920)
}
const NO_TOOL: Tool = Tool { length: math::ZERO, radius: math::ZERO };
const ORIGIN: TVector<Real> = TVector::new_with_coord(CoordSel::motion_relevant_axis(), Some(math::ZERO));

/// The check mode (`$C`): where the machine would be, and what comes back at its end
#[derive(Clone)]
struct Check {
    position: TVector<Real>,
    g92: TVector<Real>,
    g92_applied: bool,
    tool_length: TVector<Real>,
    selected_tool: u16,
    tool: u16,
    #[cfg(feature = "with-gcode-params")]
    stored: super::params::Stored,
    /// The program is read up to a line to begin at it (`$L`): then the state is kept
    scan: bool,
    outputs: [Option<u8>; 2],
}

/// What the program does before the line where it begins (`$L`), done at once
#[derive(Clone, Copy)]
pub struct Approach {
    position: TVector<Real>,
    outputs: [Option<u8>; 2],
}

impl Interpreter {
    pub const fn new() -> Self {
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
            turns: [math::ZERO; WCS_COUNT],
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
            tool_change: ToolChange::DEFAULT,
            dialect: None,
            optional_stop: true,
            probed: ORIGIN,
            probe_found: false,
            dirty: false,
            startup: [StartupLine::EMPTY; 2],
            info: StartupLine::EMPTY,
            check: None,
            #[cfg(feature = "with-cutter-comp")]
            comp: super::cutter_comp::CutterComp::new(),
            #[cfg(feature = "with-cutter-comp")]
            comp_stops: 0,
            #[cfg(feature = "with-gcode-params")]
            params: super::params::Params::new(),
            #[cfg(feature = "with-gcode-params")]
            waited: math::ZERO,
            #[cfg(feature = "with-gcode-params")]
            position: None,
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
        #[cfg(feature = "with-cutter-comp")]
        self.comp.clear();
    }

    /// The motions aborted so far. With one since the last block, the last move the cutter compensation
    /// kept is not done: it ends
    #[cfg(feature = "with-cutter-comp")]
    pub fn stops(&mut self, count: u32) {
        if core::mem::replace(&mut self.comp_stops, count) != count {
            self.comp.lose();
        }
    }

    /// Another program begins: whatever the last one left in the middle is not of it
    #[cfg(all(feature = "with-cutter-comp", feature = "with-print-job"))]
    pub fn forget_contour(&mut self) {
        if self.comp.is_lost() {
            self.comp.clear();
        }
    }

    /// Where the program is, when it is not where the machine is: with the cutter compensation
    #[cfg(feature = "with-cutter-comp")]
    pub fn programmed(&self, position: Option<&TVector<Real>>) -> Option<TVector<Real>> {
        self.comp.programmed(position)
    }

    /// The check mode (`$C`) begins, from `position` (the origin when it is not known). Until its end no
    /// stored offset, position or tool changes: `G10`, `G28.1` and `G30.1` do nothing
    pub fn check_begin(&mut self, position: Option<TVector<Real>>) {
        self.check = Some(Check {
            position: position.unwrap_or(ORIGIN),
            g92: self.g92,
            g92_applied: self.g92_applied,
            tool_length: self.tool_length,
            selected_tool: self.selected_tool,
            tool: self.tool,
            #[cfg(feature = "with-gcode-params")]
            stored: self.params.stored,
            scan: false,
            outputs: [None; 2],
        });
    }

    /// The program is read from its beginning up to a line (`$L`), without moving: as [Self::check_begin], but
    /// the offsets and the parameters change as when it runs
    #[cfg(feature = "with-print-job")]
    pub fn scan_begin(&mut self, position: Option<TVector<Real>>) {
        self.check_begin(position);
        if let Some(check) = &mut self.check {
            check.scan = true;
        }
    }

    pub fn scanning(&self) -> bool {
        self.check.as_ref().is_some_and(|c| c.scan)
    }

    /// An output of the program read, not switched
    pub fn scan_output(&mut self, output: u8, percent: u8) {
        if let Some(slot) = self.check.as_mut().and_then(|c| c.outputs.get_mut(usize::from(output))) {
            *slot = Some(percent);
        }
    }

    /// The line was reached: the state of the program is that of the machine from here on, once the
    /// approach is done. The tool that is missing, or `None` when it can not begin here
    #[cfg(feature = "with-print-job")]
    pub fn scan_end(&mut self) -> Result<Approach, Option<u16>> {
        let check = self.check.as_ref().ok_or(None)?;
        if self.tool != check.tool {
            return Err(Some(self.tool));
        }
        #[cfg(feature = "with-cutter-comp")]
        if self.comp.is_on() {
            return Err(None);
        }
        let approach = Approach { position: check.position, outputs: check.outputs };
        self.check = None;
        Ok(approach)
    }

    /// Up, over the place, a pause to look at it, and down at the feed rate with the spindle and the coolant
    /// on. A laser is turned on once it is down
    fn approach_step(&self, approach: &Approach, run: &mut Execution, m: &Machine) -> Option<Step> {
        /// Without a feed rate in the program (mm/min)
        const FEED: i64 = 100;
        let axis = tool_axis();
        loop {
            let step = run.step;
            run.step += 1;
            let output = |k: usize| approach.outputs[k].map(|percent| Step::Output { output: k as u8, percent, now: true });
            let down = || {
                let target = TVector::new_with_coord(axis, approach.position.get_coord(axis));
                let feed = self.feed.filter(|f| f.is_defined_positive()).unwrap_or(Real::from_lit(FEED, 0));
                (!axis.is_empty()).then(|| self.cut(target, feed))
            };
            let next = match step {
                0 => output(0),
                1 => output(1),
                2 => m.travel.map(|(_, top)| Self::rapid(TVector::new_with_coord(axis, Some(top)), m)),
                3 => {
                    let mut over = approach.position;
                    over.set_coord(axis, None);
                    Some(Self::rapid(over, m))
                }
                4 => Some(Step::Pause(Pause::Approach)),
                5 if self.laser_mode => down(),
                6 if self.spindle != 5 => Some(Step::Spindle(self.spindle, self.power())),
                7 if self.coolant & 1 != 0 => Some(Step::Run(GCodeValue::M7)),
                8 if self.coolant & 2 != 0 => Some(Step::Run(GCodeValue::M8)),
                9 if !self.laser_mode => down(),
                5..=9 => None,
                _ => return None,
            };
            if next.is_some() {
                return next;
            }
        }
    }

    /// The check mode ends, if it was on: the frames as before it
    pub fn check_end(&mut self) {
        if let Some(check) = self.check.take() {
            self.g92 = check.g92;
            self.g92_applied = check.g92_applied;
            self.tool_length = check.tool_length;
            self.selected_tool = check.selected_tool;
            self.tool = check.tool;
            #[cfg(feature = "with-gcode-params")]
            {
                self.params.stored = check.stored;
            }
        }
    }

    /// Where the machine would be in the check mode
    pub fn checked_position(&self) -> Option<TVector<Real>> {
        self.check.as_ref().map(|c| c.position)
    }

    /// A move checked
    pub fn check_moved(&mut self, target: &TVector<Real>) {
        if let Some(check) = &mut self.check {
            check.position.assign_if_set(CoordSel::motion_relevant_axis(), target);
        }
    }

    /// Back to the defaults (`$RST=`): the settings, the offsets with the stored positions, and the rest
    /// (the tools and the startup lines)
    pub fn restore(&mut self, settings: bool, offsets: bool, rest: bool) {
        if settings {
            self.max_rpm = None;
            self.min_rpm = math::ZERO;
            self.laser_mode = LASER_MODE;
            hwa::controllers::set_spindle_mode(!LASER_MODE);
            set_hard_limits(HARD_LIMITS);
            crate::processing::grbl::set_report_options(None);
            self.tool_change = ToolChange::DEFAULT;
            if self.dialect.take().is_some() {
                set_machine_dialect(None);
            }
        }
        if offsets {
            self.offsets = [ORIGIN; WCS_COUNT];
            self.turns = [math::ZERO; WCS_COUNT];
            self.g28 = ORIGIN;
            self.g30 = ORIGIN;
        }
        if rest {
            self.tools = [NO_TOOL; CNC_TOOLS];
            self.startup = [StartupLine::EMPTY; 2];
            self.info = StartupLine::EMPTY;
            #[cfg(feature = "with-gcode-params")]
            {
                self.params.stored = super::params::NONE_STORED;
            }
        }
        self.dirty = true;
    }

    /// The dialect of the machine: that of the jobs, and of the hosts that do not ask for the other one
    pub fn set_dialect(&mut self, on: bool) {
        self.dialect = Some(on);
        self.dirty = true;
        set_machine_dialect(self.dialect);
    }

    /// Whether the parameters that are stored changed. Not those of a program only checked
    #[cfg(feature = "with-gcode-params")]
    pub fn parameters_changed(&mut self) {
        if self.check.is_none() {
            self.dirty |= core::mem::take(&mut self.params.changed);
        }
    }

    /// The settings of the tool change (grblHAL's `$341` to `$344`)
    pub fn change_setting(&self, key: u16) -> Option<Real> {
        Some(match key {
            341 => Real::from_lit(self.tool_change.mode.into(), 0),
            342..=344 => self.tool_change.word(ToolChange::DISTANCE + usize::from(key - 342)),
            _ => return None,
        })
    }

    pub fn set_change_setting(&mut self, key: u16, value: Real) -> Result<(), u8> {
        if key == 341 {
            self.tool_change.mode = match value.to_i32() {
                Some(0) => CHANGE_BY_HAND,
                Some(3) if TOOL_SETTER => CHANGE_MEASURED,
                Some(4) => CHANGE_IGNORED,
                _ => return Err(error::UNSUPPORTED),
            };
        } else {
            if !value.is_defined_positive() {
                return Err(error::NEGATIVE);
            }
            let slot = usize::from(key).checked_sub(342).and_then(|k| self.tool_change.words.get_mut(k));
            *slot.ok_or(error::UNSUPPORTED)? = Some(value);
        }
        self.dirty = true;
        Ok(())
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

    /// The end of a wait for an input (`M66`)
    #[cfg(feature = "with-gcode-params")]
    pub fn set_waited(&mut self, input: Option<bool>) {
        self.waited = input.map_or(-math::ONE, |on| if on { math::ONE } else { math::ZERO });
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

    /// The offset of the program coordinates in the machine frame, but for the rotation
    fn work_offset(&self) -> TVector<Real> {
        self.offset(self.wcs as usize) + self.g92() + self.tool_length
    }

    /// The offset of the program coordinates in the machine frame (GRBL's `WCO`), when the machine is at
    /// `position`: with a rotation it is not the same everywhere, and the hosts only know how to subtract it
    pub fn offset_at(&self, position: &TVector<Real>) -> TVector<Real> {
        match self.turn(self.wcs.into()).is_zero() {
            true => self.work_offset(),
            false => *position - self.to_program(position),
        }
    }

    /// How much a work coordinate system is turned (degrees)
    pub fn turn(&self, wcs: usize) -> Real {
        self.turns.get(wcs).copied().unwrap_or(math::ZERO)
    }

    /// A position of the machine as the program writes it (in millimeters). `G92` is within the rotation,
    /// and the tool length out of it, as in LinuxCNC
    fn to_program(&self, position: &TVector<Real>) -> TVector<Real> {
        let k = self.wcs.into();
        turned(*position - self.offset(k) - self.tool_length, -self.turn(k)) - self.g92()
    }

    /// Where the X and Y of the program are in a system that is turned. `relative`: from `position`, that is
    /// also where the one not given stays. `None`: nothing is turned, or neither is given
    fn place(
        &self,
        (x, y): (Option<Real>, Option<Real>),
        relative: bool,
        position: Option<&TVector<Real>>,
    ) -> Result<Option<(Real, Real)>, Refusal> {
        let k = self.wcs.into();
        if self.turn(k).is_zero() || (x.is_none() && y.is_none()) {
            return Ok(None);
        }
        let (given, base) = if relative {
            ((x.unwrap_or(math::ZERO), y.unwrap_or(math::ZERO)), *position.ok_or(Refusal::Homing)?)
        } else {
            let given = match (x, y) {
                (Some(x), Some(y)) => (x, y),
                _ => {
                    let here = xy(&self.to_program(position.ok_or(Refusal::Homing)?));
                    (x.unwrap_or(here.0), y.unwrap_or(here.1))
                }
            };
            let g92 = xy(&self.g92());
            ((given.0 + g92.0, given.1 + g92.1), self.offset(k) + self.tool_length)
        };
        let (dx, dy) = turned_xy(given, self.turn(k));
        let base = xy(&base);
        Ok(Some((base.0 + dx, base.1 + dy)))
    }

    /// What a block does before the macro of its `M6`: it selects the tool, and stops the spindle. `None`
    /// without any change of the tool to do (or with something to refuse)
    #[cfg(all(feature = "with-gcode-params", any(feature = "with-print-job", test)))]
    pub fn before_change(&self, b: &Block) -> Option<Block> {
        if !b.tool_change || self.scanning() || self.tool_change.mode == CHANGE_IGNORED || self.check(b).is_err() {
            return None;
        }
        let tool = b.word('t');
        if tool.map_or(Some(self.selected_tool), |t| t.to_i32().and_then(|t| u16::try_from(t).ok())) == Some(self.tool) {
            return None;
        }
        let mut first = Block::new();
        if let (Some(k), Some(tool)) = (slot('t'), tool) {
            first.keep(k, tool);
        }
        first.spindle = if self.spindle == 5 { 0 } else { 5 };
        Some(first)
    }

    /// The system parameters (`#5021` to `#5602`, see LinuxCNC): zero those this machine has not. The
    /// probe and the current position in the units and the frame of the program, the rest in millimeters
    #[cfg(feature = "with-gcode-params")]
    pub fn system_parameter(&self, n: u16) -> Real {
        let flag = |on: bool| if on { math::ONE } else { math::ZERO };
        let count = |n: u16| Real::from_lit(n.into(), 0);
        let axis = |first: u16| usize::from(n - first);
        match n {
            5021..=5029 => match &self.position {
                Some(position) => self.in_units(position, axis(5021)),
                None => math::ZERO,
            },
            5061..=5069 => self.in_program(&self.probed, axis(5061)),
            5070 => flag(self.probe_found),
            5161..=5169 => coord(&self.g28, axis(5161)),
            5181..=5189 => coord(&self.g30, axis(5181)),
            5210 => flag(self.g92_applied),
            5211..=5219 => coord(&self.g92, axis(5211)),
            5220 => count(u16::from(self.wcs) + 1),
            5221..=5390 if (n - 5221) % 20 < 10 => {
                let (wcs, k) = (usize::from((n - 5221) / 20), usize::from((n - 5221) % 20));
                if k == 9 { self.turn(wcs) } else { coord(&self.offset(wcs), k) }
            }
            5399 => self.waited,
            5400 => count(self.tool),
            // Of the tool in the spindle, whatever length is in effect
            5401..=5410 => match self.tools.get(usize::from(self.tool).wrapping_sub(1)) {
                Some(tool) if n == 5410 => tool.radius + tool.radius,
                Some(tool) => coord(&TVector::new_with_coord(tool_axis(), Some(tool.length)), axis(5401)),
                None => math::ZERO,
            },
            5420..=5428 => match &self.position {
                Some(position) => self.in_program(position, axis(5420)),
                None => math::ZERO,
            },
            _ => math::ZERO,
        }
    }

    /// A coordinate of a position of the machine, as the program would write it
    #[cfg(feature = "with-gcode-params")]
    fn in_program(&self, position: &TVector<Real>, axis: usize) -> Real {
        self.in_units(&self.to_program(position), axis)
    }

    /// A coordinate in the units of the program
    #[cfg(feature = "with-gcode-params")]
    fn in_units(&self, position: &TVector<Real>, axis: usize) -> Real {
        let v = coord(position, axis);
        // The rotary ones are in degrees
        if self.inches && !(3..6).contains(&axis) { v / Real::from_lit(254, 1) } else { v }
    }

    /// The named parameters the machine gives (`#<_x>`, `#<_feed>`...)
    #[cfg(feature = "with-gcode-params")]
    pub fn predefined(&self, key: super::params::Key, level: u8) -> Option<Real> {
        use super::params::Key;
        let flag = |on: bool| if on { math::ONE } else { math::ZERO };
        let count = |n: u16| Real::from_lit(n.into(), 0);
        let units = if self.inches { Real::from_lit(254, 1) } else { math::ONE };
        let absolute = |axis: usize| self.position.map_or(math::ZERO, |p| self.in_units(&p, axis));
        macro_rules! named {
            ($($name:literal => $value:expr,)*) => {
                $(if key == const { Key::name($name) } { return Some($value); })*
            };
        }
        named! {
            b"_x" => self.system_parameter(5420),
            b"_y" => self.system_parameter(5421),
            b"_z" => self.system_parameter(5422),
            b"_a" => self.system_parameter(5423),
            b"_b" => self.system_parameter(5424),
            b"_c" => self.system_parameter(5425),
            b"_u" => self.system_parameter(5426),
            b"_v" => self.system_parameter(5427),
            b"_w" => self.system_parameter(5428),
            b"_abs_x" => absolute(0),
            b"_abs_y" => absolute(1),
            b"_abs_z" => absolute(2),
            b"_abs_a" => absolute(3),
            b"_abs_b" => absolute(4),
            b"_abs_c" => absolute(5),
            b"_metric" => flag(!self.inches),
            b"_imperial" => flag(self.inches),
            b"_absolute" => flag(self.absolute),
            b"_incremental" => flag(!self.absolute),
            b"_inverse_time" => flag(self.inverse_time),
            b"_units_per_minute" => flag(!self.inverse_time),
            b"_units_per_rev" => math::ZERO,
            b"_plane" => count(match self.plane {
                Plane::XY => 170,
                Plane::ZX => 180,
                Plane::YZ => 190,
            }),
            b"_coord_system" => count(self.wcs_code().0),
            b"_motion_mode" => count(self.motion),
            b"_feed" => self.feed.unwrap_or(math::ZERO) / units,
            b"_rpm" => self.speed,
            b"_spindle_on" => flag(self.spindle != 5),
            b"_spindle_cw" => flag(self.spindle == 3),
            b"_mist" => flag(self.coolant & 1 != 0),
            b"_flood" => flag(self.coolant & 2 != 0),
            b"_current_tool" => count(self.tool),
            b"_selected_tool" => count(self.selected_tool),
            b"_call_level" => count(level.into()),
            // Before any subroutine gives one
            b"_value" => math::ZERO,
            b"_value_returned" => math::ZERO,
        }
        None
    }

    /// The code of the work coordinate system in effect, and its `P` with `G54.1` (0: none)
    fn wcs_code(&self) -> (u16, usize) {
        let k = usize::from(self.wcs);
        match WCS_CODES.get(k) {
            Some(code) => (*code, 0),
            None => (541, k + 1 - WCS_NAMED),
        }
    }

    /// The modal codes, as `$G` writes them, up to the tool
    pub fn write_modes(&self, w: &mut impl core::fmt::Write) -> core::fmt::Result {
        let g = |w: &mut dyn core::fmt::Write, tenths: u16| match tenths % 10 {
            0 => write!(w, "G{} ", tenths / 10),
            d => write!(w, "G{}.{} ", tenths / 10, d),
        };
        g(w, self.motion)?;
        let (code, additional) = self.wcs_code();
        g(w, code)?;
        if additional > 0 {
            write!(w, "P{} ", additional)?;
        }
        g(w, match self.plane {
            Plane::XY => 170,
            Plane::ZX => 180,
            Plane::YZ => 190,
        })?;
        g(w, if self.inches { 200 } else { 210 })?;
        g(w, if self.absolute { 900 } else { 910 })?;
        g(w, if self.inverse_time { 930 } else { 940 })?;
        // As GRBL, not said when it is off
        #[cfg(feature = "with-cutter-comp")]
        if self.comp.is_on() {
            g(w, self.comp.code())?;
        }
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
        if TURNS {
            self.turns.iter_mut().for_each(&mut f);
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
        let mut report = Real::from_lit(crate::processing::grbl::report_options().into(), 0);
        f(&mut report);
        crate::processing::grbl::set_report_options(report.to_i32().and_then(|v| u8::try_from(v).ok()));
        let mut mode = Real::from_lit(self.tool_change.mode.into(), 0);
        f(&mut mode);
        self.tool_change.mode = mode.to_i32().and_then(|v| u8::try_from(v).ok()).unwrap_or(CHANGE_BY_HAND);
        for k in 0..ToolChange::WORDS.len() {
            let mut word = self.tool_change.word(k);
            f(&mut word);
            if let Some(slot) = self.tool_change.words.get_mut(k) {
                *slot = Some(word);
            }
        }
        // 0: that of the build
        let mut dialect = Real::from_lit(self.dialect.map_or(0, |on| 1 + on as i64), 0);
        f(&mut dialect);
        self.dialect = match dialect.to_i32() {
            Some(1) => Some(false),
            Some(2) => Some(true),
            _ => None,
        };
        if self.dialect.is_some() {
            set_machine_dialect(self.dialect);
        }
        #[cfg(feature = "with-gcode-params")]
        self.params.stored.iter_mut().for_each(&mut f);
    }

    /// The values [Self::persistent] gives
    pub const PERSISTENT: usize = (WCS_COUNT + 2) * AXES.len() + TURNS as usize * WCS_COUNT + 2 * CNC_TOOLS + 10
        + PARAMS_STORED;

    /// A jog (`$J=`) as the planner takes it: in millimeters, its target (`G90`) in the machine frame.
    /// `position`: the one planned so far
    pub fn resolve_jog(
        &self,
        jog: &crate::processing::grbl::Jog,
        position: Option<&TVector<Real>>,
    ) -> Result<crate::processing::grbl::Jog, Refusal> {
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
        if !jog.machine {
            let words = [AXIS_X, AXIS_Y].map(|a| given.get_coord(a).map(|v| v * scale));
            // A relative one stays so: from the origin
            let from = if relative { Some(&ORIGIN) } else { position };
            set_xy(&mut target, self.place((words[0], words[1]), relative, from)?);
        }
        let mut coords = efsxyz(&target);
        coords.f = jog.coords.f.map(|f| f * scale);
        Ok(crate::processing::grbl::Jog {
            coords,
            relative: Some(relative),
            inches: Some(false),
            ..jog.clone()
        })
    }

    // ---- Checks

    /// The motion mode a block runs with: its own, or the modal one when axis words are left for it
    fn motion_of(&self, b: &Block) -> Option<u16> {
        match (b.code(Group::Motion), b.code(Group::NonModal)) {
            (Some(m), _) => Some(m),
            (None, Some(n)) if takes_axes(n) => None,
            // Its axis words are the tool length, not a move
            (None, _) if b.gives_length() => None,
            (None, _) if b.has_axes() || (is_arc(self.motion) && b.present & mask(&['i', 'j', 'k', 'r']) != 0) => {
                Some(self.motion)
            }
            _ => None,
        }
    }

    /// Whether it taps a hole: what needs a spindle that turns both ways
    pub fn taps(&self, b: &Block) -> bool {
        self.motion_of(b).is_some_and(is_tapping)
    }

    /// Whether the work coordinate system in which the motion of a block runs is turned
    fn is_turned(&self, b: &Block) -> bool {
        !self.turn(self.wcs_after(b).into()).is_zero()
    }

    fn wcs_after(&self, b: &Block) -> u8 {
        let k = match b.code(Group::Wcs) {
            Some(541) => b.integer('p').ok().flatten().map(|p| WCS_NAMED + usize::from(p) - 1),
            Some(g) => WCS_CODES.iter().position(|c| *c == g),
            None => None,
        };
        k.map_or(self.wcs, |k| k as u8)
    }

    /// Checks a block as a whole. Nothing of a block refused runs
    pub fn check(&self, b: &Block) -> Result<(), u8> {
        if b.error != 0 {
            return Err(b.error);
        }
        // Those of a program are followed before they get here
        #[cfg(feature = "with-gcode-params")]
        if b.jumps() {
            return Err(super::params::error::NOT_IN_A_PROGRAM);
        }
        if b.tool_put == ToolPut::Given {
            if b.tool_change {
                return Err(error::MODAL_GROUP);
            }
            let q = b.integer('q')?.ok_or(error::MISSING_WORD)?;
            if usize::from(q) > CNC_TOOLS {
                return Err(error::INVALID_TOOL);
            }
        }
        // Nobody said where the tool setter is
        if b.tool_change && self.tool_change.mode == CHANGE_MEASURED {
            let setter = self.offset(SETTER_WCS);
            if AXES.iter().all(|(_, axis)| setter.get_coord(*axis).is_none_or(|v| v.is_zero())) {
                return Err(error::INVALID_WCS);
            }
        }
        let non_modal = b.code(Group::NonModal);
        let motion = self.motion_of(b);
        let axes_taken = non_modal.is_some_and(takes_axes) || b.gives_length();
        // The words some code of the block uses
        let mut used = mask(&['f', 's', 't']);
        if axes_taken {
            used |= AXES_MASK;
            // `G80` alone takes no axis words
            if b.code(Group::Motion).is_some_and(|m| m != 800) {
                return Err(error::AXIS_CONFLICT);
            }
        }
        if b.code(Group::Wcs) == Some(541) {
            used |= mask(&['p']);
            let p = b.integer('p')?.ok_or(error::MISSING_WORD)?;
            if p == 0 || usize::from(p) > CNC_WCS_EXTRA {
                return Err(error::INVALID_WCS);
            }
            // Whose is that `P`?
            if matches!(non_modal, Some(40 | 100))
                || b.code(Group::Motion).is_some_and(|m| matches!(m, 740 | 820 | 840 | 860 | 880 | 890))
            {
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
                    Some(l @ (2 | 20)) => {
                        if usize::from(p) > WCS_COUNT {
                            return Err(error::INVALID_WCS);
                        }
                        let turns = TURNS && l == 2;
                        if turns {
                            used |= mask(&['r']);
                        }
                        if !b.has_axes() && !(turns && b.has('r')) {
                            return Err(error::NO_AXIS_WORDS);
                        }
                    }
                    Some(1 | 10 | 11) => {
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
            Some(520 | 920) if !b.has_axes() => return Err(error::NO_AXIS_WORDS),
            _ => {}
        }
        if b.tool_put == ToolPut::Given {
            used |= mask(&['q']);
        }
        #[cfg(feature = "with-cutter-comp")]
        self.check_comp(b, motion, &mut used)?;
        match b.code(Group::ToolLength) {
            Some(430) => {
                used |= mask(&['h']);
                let h = b.integer('h')?.unwrap_or(self.tool_after(b)?);
                if usize::from(h) > CNC_TOOLS {
                    return Err(error::INVALID_TOOL);
                }
            }
            Some(431) if !b.has_axes() => return Err(error::NO_AXIS_WORDS),
            Some(432) => {
                used |= mask(&['h']);
                match b.integer('h')? {
                    Some(_) if b.has_axes() => return Err(error::AXIS_CONFLICT),
                    Some(h) if usize::from(h) > CNC_TOOLS => return Err(error::INVALID_TOOL),
                    None if !b.has_axes() => return Err(error::MISSING_WORD),
                    _ => {}
                }
            }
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
                // The offset along the axis normal to the plane means nothing (FreeCAD writes it, zero)
                let normal = match plane {
                    Plane::XY => 'k',
                    Plane::ZX => 'j',
                    Plane::YZ => 'i',
                };
                if b.word(normal).is_some_and(|v| !v.is_zero()) {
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
            // Around Z: the other planes are not planes of the machine any more
            if (is_arc(m) || is_cycle(m)) && self.plane_after(b) != Plane::XY && self.is_turned(b) {
                return Err(error::UNSUPPORTED);
            }
            if is_cycle(m) {
                used |= mask(&['r', 'l', 'p', 'q']);
                if m == 870 {
                    used |= mask(&['i', 'j', 'k']);
                }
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
                if b.motion_p().is_some_and(|p| p < math::ZERO) {
                    return Err(error::NEGATIVE);
                }
                if is_tapping(m) {
                    // In one go: a hole pecked is another cycle
                    if b.has('q') {
                        return Err(error::UNSUPPORTED);
                    }
                    let spindle = match (b.spindle, b.tool_change) {
                        (0, true) => 5,
                        (0, false) => self.spindle,
                        (given, _) => given,
                    };
                    let turns = b.word('s').unwrap_or(self.speed).is_defined_positive();
                    if !turns || spindle != if m == 840 { 3 } else { 4 } {
                        return Err(error::TAP_SPINDLE);
                    }
                }
                // The tool goes down out of the center of the hole, and up again at its center
                if m == 870 {
                    if !TURNS || self.plane_after(b) != Plane::XY || b.has('p') || b.has('q') {
                        return Err(error::UNSUPPORTED);
                    }
                    let shifted = |ch: char| b.word(ch).is_some_and(|v| !v.is_zero());
                    if fresh && (!b.has('k') || !(shifted('i') || shifted('j'))) {
                        return Err(error::MISSING_WORD);
                    }
                    let on = if b.spindle == 0 { self.spindle != 5 && !b.tool_change } else { b.spindle != 5 };
                    if !on || !b.word('s').unwrap_or(self.speed).is_defined_positive() {
                        return Err(error::TAP_SPINDLE);
                    }
                }
                if matches!(m, 820 | 890) && fresh && !b.has('p') {
                    return Err(error::MISSING_WORD);
                }
            }
        }
        if b.io != 0 {
            // Its words are only its own
            let others = non_modal.is_some_and(|g| matches!(g, 40 | 100))
                || b.code(Group::Wcs) == Some(541)
                || b.code(Group::CutterComp).is_some_and(|g| g != 400)
                || b.code(Group::Path) == Some(640)
                || b.tool_put == ToolPut::Given
                || motion.is_some_and(is_cycle);
            if others {
                return Err(error::AXIS_CONFLICT);
            }
            used |= Self::check_io(b)?;
        }
        // The tolerances of `G64`: the corners never leave the path, whatever they allow
        if b.code(Group::Path) == Some(640) {
            used |= mask(&['p', 'q']);
        }
        if b.has_axes() && used & AXES_MASK == 0 {
            return Err(error::UNUSED_AXIS_WORDS);
        }
        match b.present & !used {
            0 => Ok(()),
            _ => Err(error::UNUSED_WORDS),
        }
    }

    /// The words of `M62` to `M68`
    fn check_io(b: &Block) -> Result<u32, u8> {
        match b.io {
            62..=65 => match b.integer('p')? {
                Some(p) if has_output(p) => Ok(mask(&['p'])),
                Some(_) => Err(error::OUT_OF_RANGE),
                None => Err(error::MISSING_WORD),
            },
            66 => {
                // No machine has analog inputs
                if b.has('e') {
                    return Err(error::OUT_OF_RANGE);
                }
                b.integer('p')?.ok_or(error::MISSING_WORD)?;
                match b.integer('l')?.unwrap_or(0) {
                    0 => {}
                    1..=4 if b.word('q').is_none_or(|q| !q.is_defined_positive()) => return Err(error::MISSING_WORD),
                    1..=4 => {}
                    _ => return Err(error::OUT_OF_RANGE),
                }
                Ok(mask(&['p', 'l', 'q']))
            }
            _ => {
                let output = b.integer('e')?.ok_or(error::MISSING_WORD)?;
                let q = b.word('q').ok_or(error::MISSING_WORD)?;
                if !has_output(output) || q < math::ZERO || q > Real::from_lit(100, 0) {
                    return Err(error::OUT_OF_RANGE);
                }
                Ok(mask(&['e', 'q']))
            }
        }
    }

    /// What `M62` to `M68` do
    fn io(b: &Block) -> Result<Step, Refusal> {
        let p = b.integer('p')?.unwrap_or(0).min(255) as u8;
        let q = b.word('q').unwrap_or(math::ZERO);
        Ok(match b.io {
            66 => Step::Wait(Wait {
                input: p,
                until: match b.integer('l')? {
                    Some(1) => Until::Rise,
                    Some(2) => Until::Fall,
                    Some(3) => Until::On,
                    Some(4) => Until::Off,
                    _ => Until::Now,
                },
                timeout_s: q,
            }),
            67 | 68 => Step::Output {
                output: b.integer('e')?.unwrap_or(0).min(255) as u8,
                percent: q.round().int().clamp(0, 100) as u8,
                now: b.io == 68,
            },
            m => Step::Output { output: p, percent: if m % 2 == 0 { 100 } else { 0 }, now: m >= 64 },
        })
    }

    /// The cutter compensation, and what can not be done with it on
    #[cfg(feature = "with-cutter-comp")]
    fn check_comp(&self, b: &Block, motion: Option<u16>, used: &mut u32) -> Result<(), u8> {
        let code = b.code(Group::CutterComp);
        match code {
            Some(410 | 420) => {
                *used |= mask(&['d']);
                if b.integer('d')?.is_some_and(|d| usize::from(d) > CNC_TOOLS) {
                    return Err(error::INVALID_TOOL);
                }
            }
            // The orientation is that of the tools of a lathe
            Some(411 | 421) => {
                *used |= mask(&['d', 'l']);
                if !b.has('d') {
                    return Err(error::MISSING_WORD);
                }
                if b.integer('l')?.unwrap_or(0) != 0 {
                    return Err(error::UNSUPPORTED);
                }
            }
            _ => {}
        }
        let (on, begins) = (self.comp.is_on(), code.is_some_and(|c| c != 400));
        if begins
            && (self.plane_after(b).axes().2.is_empty() || (self.plane_after(b) != Plane::XY && self.is_turned(b)))
        {
            return Err(error::UNSUPPORTED);
        }
        let stays = begins || (on && code != Some(400));
        // It would wait before the move kept
        if stays && b.io == 66 {
            return Err(error::COMP_ACTIVE);
        }
        if (on && (begins || b.tool_change || b.tool_put != ToolPut::No || self.plane_after(b) != self.plane))
            || (stays
                && (b.code(Group::NonModal).is_some_and(|g| g != 40)
                    || b.code(Group::Wcs).is_some_and(|_| on)
                    || b.code(Group::ToolLength).is_some_and(|_| on)
                    || b.g53
                    || motion.is_some_and(|m| is_cycle(m) || is_probing(m))))
        {
            return Err(error::COMP_ACTIVE);
        }
        Ok(())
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
        if !b.g53 {
            let words = ['x', 'y'].map(|ch| b.word(ch).map(|v| self.scale(v)));
            set_xy(&mut target, self.place((words[0], words[1]), !self.absolute, position)?);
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
    #[cfg(not(feature = "with-cutter-comp"))]
    pub fn next(&mut self, b: &Block, run: &mut Execution, m: &Machine) -> Result<Option<Step>, Refusal> {
        if let Some(approach) = run.approach {
            return Ok(self.approach_step(&approach, run, m));
        }
        self.programmed_step(b, run, m)
    }

    /// The next step of the block `b` (already checked, see [Self::check]), or `None` once done. With the
    /// cutter compensation, of the blocks before it too: its last move waits for the next one
    #[cfg(feature = "with-cutter-comp")]
    pub fn next(&mut self, b: &Block, run: &mut Execution, m: &Machine) -> Result<Option<Step>, Refusal> {
        if let Some(approach) = run.approach {
            return Ok(self.approach_step(&approach, run, m));
        }
        let step = self.compensated_step(b, run, m);
        if step.is_err() {
            self.comp.lose();
        }
        step
    }

    #[cfg(feature = "with-cutter-comp")]
    fn compensated_step(&mut self, b: &Block, run: &mut Execution, m: &Machine) -> Result<Option<Step>, Refusal> {
        if self.comp.is_lost() {
            if b.code(Group::CutterComp).is_none() && !b.ends_program() {
                return match b.has_axes() || b.code(Group::NonModal).is_some_and(|g| matches!(g, 280 | 300)) {
                    true => Err(error::COMP_ACTIVE.into()),
                    false => self.programmed_step(b, run, m),
                };
            }
            self.comp.clear();
        }
        if self.comp.is_on() && !self.comp.is_followed(m.position.as_ref()) {
            // Moved by something else (a jog, a stop): the contour is lost
            return Err(error::COMP_ACTIVE.into());
        }
        if !self.comp.is_on() && self.comp.programmed(m.position.as_ref()).is_none() {
            // Nothing left of the last one either
            self.comp.clear();
        }
        loop {
            if let Some(step) = self.comp.give() {
                return Ok(Some(step));
            }
            let was_on = self.comp.is_on();
            let at = Machine { position: self.comp.programmed(m.position.as_ref()).or(m.position), ..*m };
            let Some(step) = self.programmed_step(b, run, &at)? else {
                return Ok(None);
            };
            if !self.comp.is_on() {
                if matches!(step, Step::Run(GCodeValue::Nop)) {
                    continue;
                }
                return Ok(Some(self.comp.leave(step)?));
            }
            // It has just begun, or it ends: nothing to do for the machine
            if matches!(step, Step::Run(GCodeValue::Nop)) || !was_on {
                continue;
            }
            if let Some(step) = self.comp.take(step, self.inverse_time)? {
                return Ok(Some(step));
            }
        }
    }

    /// The next step of the block, as it is programmed
    fn programmed_step(&mut self, b: &Block, run: &mut Execution, m: &Machine) -> Result<Option<Step>, Refusal> {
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
                    run.go(Stage::Io);
                    if let Some(s) = b.word('s') {
                        let changed = s != self.speed;
                        self.speed = s;
                        // Unless the spindle command of the block tells it
                        if changed && self.spindle != 5 && b.spindle == 0 {
                            return Ok(Some(Step::Spindle(self.spindle, self.power())));
                        }
                    }
                }
                Stage::Io => {
                    run.go(Stage::ToolChange);
                    if b.io != 0 {
                        return Ok(Some(Self::io(b)?));
                    }
                }
                Stage::ToolChange => {
                    match b.tool_put {
                        ToolPut::No => {}
                        #[cfg(feature = "with-gcode-params")]
                        ToolPut::Selected => self.tool = self.selected_tool,
                        ToolPut::Given => {
                            self.tool = b.integer('q')?.unwrap_or(0);
                            self.selected_tool = self.tool;
                        }
                    }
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
                    #[cfg(all(feature = "with-homing", feature = "with-z-axis"))]
                    if self.tool_change.mode == CHANGE_MEASURED && !self.scanning() {
                        if let Some(step) = self.measured_change(run, m)? {
                            return Ok(Some(step));
                        }
                        self.tool = self.selected_tool;
                        continue;
                    }
                    self.tool = self.selected_tool;
                    run.go(Stage::SpindleOn);
                    if self.tool_change.mode == CHANGE_IGNORED {
                        continue;
                    }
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
                    #[cfg(not(feature = "with-cutter-comp"))]
                    run.go(Stage::Frames);
                    #[cfg(feature = "with-cutter-comp")]
                    run.go(Stage::CutterComp);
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
                #[cfg(feature = "with-cutter-comp")]
                Stage::CutterComp => {
                    run.go(Stage::Frames);
                    match b.code(Group::CutterComp) {
                        Some(400) if self.comp.is_on() => self.comp.finish()?,
                        Some(code @ (410 | 411 | 420 | 421)) => {
                            let position = m.position.ok_or(Refusal::Homing)?;
                            let radius = match (code % 10, b.word('d')) {
                                (1, Some(d)) => self.scale(d) / math::TWO,
                                _ => usize::from(b.integer('d')?.unwrap_or(self.tool))
                                    .checked_sub(1)
                                    .and_then(|k| self.tools.get(k))
                                    .map_or(math::ZERO, |t| t.radius),
                            };
                            self.comp.begin(code < 420, radius, self.plane, &position);
                        }
                        _ => continue,
                    }
                    // What was kept goes first
                    return Ok(Some(Step::Run(GCodeValue::Nop)));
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
                        run.stop_after |= self.exact_stop;
                        return Ok(Some(step));
                    }
                    run.go(Stage::Stop);
                    if run.stop_after {
                        // `G61`, `G61.1`: the motion comes to rest at the end of the move
                        return Ok(Some(Self::dwell(math::ZERO)));
                    }
                }
                Stage::Stop => {
                    let stop = b.stop;
                    // The end of the program is that of the contour
                    #[cfg(feature = "with-cutter-comp")]
                    if b.ends_program() && self.comp.is_on() {
                        self.comp.finish()?;
                        return Ok(Some(Step::Run(GCodeValue::Nop)));
                    }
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

    /// A step of a tool change with a tool setter, from the second one on: the tool is changed over it, and
    /// its length is how far from the origin of G59.3 it touches (as `G10 L11`). It comes back in X and Y,
    /// and Z stays at the top
    #[cfg(all(feature = "with-homing", feature = "with-z-axis"))]
    fn measured_change(&mut self, run: &mut Execution, m: &Machine) -> Result<Option<Step>, Refusal> {
        let axis = tool_axis();
        let position = m.position.ok_or(Refusal::Homing)?;
        let (low, high) = m.travel.ok_or(Refusal::Homing)?;
        let top = (high - Real::from_lit(CHANGE_CLEARANCE, 0)).max(low);
        let at = position.get_coord(axis).ok_or(Refusal::Homing)?;
        let to = |v: Real| TVector::new_with_coord(axis, Some(v.max(low).min(top)));
        let over = |xy: (Real, Real)| {
            let mut target = TVector::new();
            set_xy(&mut target, Some(xy));
            target
        };
        let probe = |v: Real, feed: Real| {
            let mut words = FXYZ::from(to(v));
            words.f = Some(feed);
            Step::Run(GCodeValue::G38(words, 2))
        };
        let pull_off = Real::from_lit(SETTER_PULL_OFF, 0);
        Ok(Some(match run.step {
            2 => {
                run.from = xy(&position);
                Self::rapid(to(top), m)
            }
            3 => Self::rapid(over(xy(&self.offset(SETTER_WCS))), m),
            4 => {
                if self.selected_tool == 0 {
                    // No tool to measure
                    run.step = 8;
                }
                Step::Pause(Pause::Tool(self.selected_tool))
            }
            5 => probe(top - self.tool_change.word(ToolChange::DISTANCE), self.tool_change.word(ToolChange::FAST)),
            6 => Self::rapid(to(at + pull_off), m),
            7 => probe(at - pull_off - pull_off, self.tool_change.word(ToolChange::SLOW)),
            8 => {
                // In the check mode nothing was touched
                if self.check.is_none() {
                    let length = at - self.offset(SETTER_WCS).get_coord(axis).unwrap_or(math::ZERO);
                    self.tool_length = ORIGIN;
                    self.tool_length.set_coord(axis, Some(length));
                    let tool = usize::from(self.selected_tool).checked_sub(1);
                    if let Some(tool) = tool.and_then(|k| self.tools.get_mut(k)) {
                        tool.length = length;
                        self.dirty = true;
                    }
                }
                Self::rapid(to(top), m)
            }
            9 => Self::rapid(over(run.from), m),
            _ => return Ok(None),
        }))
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
            // Added to the one in effect
            Some(432) => {
                let mut more = TVector::new();
                if b.has_axes() {
                    for (ch, axis) in AXES {
                        more.set_coord(*axis, b.word(*ch).map(|v| self.coordinate(*axis, v)));
                    }
                } else {
                    let h = b.integer('h').ok().flatten().unwrap_or(0);
                    let tool = usize::from(h).checked_sub(1).and_then(|k| self.tools.get(k));
                    more.set_coord(tool_axis(), tool.map(|t| t.length));
                }
                for (_, axis) in AXES {
                    if let (Some(v), Some(d)) = (self.tool_length.get_coord(*axis), more.get_coord(*axis)) {
                        self.tool_length.set_coord(*axis, Some(v + d));
                    }
                }
            }
            _ => {}
        }
        self.wcs = self.wcs_after(b);
        if let Some(g) = b.code(Group::Path) {
            self.exact_stop = g != 640;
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
            281 | 301 | 100 if self.check.is_some() && !self.scanning() => Ok(None),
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
                // The axes not given keep the offset in effect
                let mut g92 = self.g92();
                let without = self.to_program(&position) + g92;
                for (ch, axis) in AXES {
                    if let Some(v) = b.word(*ch) {
                        let at = without.get_coord(*axis).unwrap_or(math::ZERO);
                        g92.set_coord(*axis, Some(at - self.coordinate(*axis, v)));
                    }
                }
                self.g92 = g92;
                self.g92_applied = true;
                Ok(None)
            }
            // A shift of the origin: that of `G92`, given and not measured
            520 => {
                let mut g92 = self.g92();
                for (ch, axis) in AXES {
                    if let Some(v) = b.word(*ch) {
                        g92.set_coord(*axis, Some(self.coordinate(*axis, v)));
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

    /// `G10`: a work offset and its rotation (`L2`, or `L20` from the position), or a tool (`L1`, or from the position:
    /// `L10` in the system in use, `L11` in G59.3, that of the tool setter)
    fn set_data(&mut self, b: &Block, m: &Machine) -> Result<(), Refusal> {
        let l = b.integer('l')?.unwrap_or(0);
        let p = usize::from(b.integer('p')?.unwrap_or(0));
        let from_position = l >= 10;
        let position = match from_position {
            true => m.position.ok_or(Refusal::Homing)?,
            false => TVector::new(),
        };
        let at = |v: &TVector<Real>, axis: CoordSel| v.get_coord(axis).unwrap_or(math::ZERO);
        if matches!(l, 1 | 10 | 11) {
            let radius = b.word('r').map(|r| self.scale(r));
            let axis = tool_axis();
            let length = b.axes().get_coord(axis).map(|v| {
                let v = self.scale(v);
                match from_position {
                    true if l == 11 => at(&position, axis) - at(&self.offset(SETTER_WCS), axis) - v,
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
            let turn = match b.word('r') {
                Some(r) => r,
                None => self.turn(k),
            };
            // Turned, the position in the other axis stays the same: both offsets change
            let turned_offset = match from_position && !turn.is_zero() && (b.has('x') || b.has('y')) {
                false => None,
                true => {
                    let (at, g92) = (xy(&(position - self.tool_length)), xy(&self.g92()));
                    let from = xy(&offset);
                    let here = turned_xy((at.0 - from.0, at.1 - from.1), -turn);
                    let word = |ch: char, here: Real, g92: Real| b.word(ch).map_or(here, |v| self.scale(v) + g92);
                    let (dx, dy) = turned_xy((word('x', here.0, g92.0), word('y', here.1, g92.1)), turn);
                    Some((at.0 - dx, at.1 - dy))
                }
            };
            for (ch, axis) in AXES {
                if let Some(v) = b.word(*ch) {
                    let v = self.coordinate(*axis, v);
                    offset.set_coord(*axis, Some(match from_position {
                        true => at(&position, *axis) - at(&other, *axis) - v,
                        false => v,
                    }));
                }
            }
            set_xy(&mut offset, turned_offset);
            if let (Some(slot), Some(slot_turn)) = (self.offsets.get_mut(k), self.turns.get_mut(k)) {
                *slot = offset;
                *slot_turn = turn;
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
        // Turned, both are needed. (An offset along the normal axis is zero, and has nothing to turn)
        let words = ['i', 'j'].map(|ch| b.word(ch).map(|v| self.scale(v)));
        let (i, j) = match self.place((words[0], words[1]), !self.arc_absolute, Some(&position))? {
            Some((x, y)) => {
                let from = xy(&position);
                (Some(x - from.0), Some(y - from.1))
            }
            None => (i, j),
        };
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

    /// The drilling, boring and tapping cycles: `G73`, `G74`, `G81` to `G86`, `G89`, along the axis normal
    /// to the plane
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
        // The tapping goes from `TAP` to `PECK` and, at the bottom, on to `TAP_DWELL`. The spindle turns
        // while it changes its direction, and the feed rate does not follow it: a floating tap holder
        const TAP: u8 = 12;
        const TAP_DWELL: u8 = 13;
        const TAP_REVERSE: u8 = 14;
        const TAP_OUT: u8 = 15;
        const TAP_RESTORE: u8 = 16;
        const TAP_END: u8 = 17;
        // `G88`
        const BY_HAND: u8 = 18;
        // `G87`, from here on (see `back_boring`)
        const BORE: u8 = 19;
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
                    if let Some(p) = b.motion_p() {
                        c.dwell_s = p;
                    }
                    if code == 870 {
                        // I and J, always from the center of the hole, as the program sees them
                        if b.has('i') || b.has('j') {
                            let word = |ch: char| b.word(ch).unwrap_or(math::ZERO) * scale;
                            c.shift = turned_xy((word('i'), word('j')), self.turns.get(usize::from(self.wcs)).copied().unwrap_or(math::ZERO));
                        }
                        if let Some(k) = b.word('k') {
                            c.top = k * scale + if self.absolute { offset } else { c.bottom };
                        }
                        if c.top <= c.bottom || c.top > c.retract {
                            return Err(error::INVALID_TARGET.into());
                        }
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
                    run.step = match code {
                        740 | 840 => TAP,
                        870 => BORE,
                        _ => PECK,
                    };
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
                TAP => {
                    run.step = PECK;
                    return Ok(Some(Step::Tapping(true)));
                }
                DWELL if is_tapping(code) => {
                    run.step = TAP_DWELL;
                    return Ok(Some(Step::Spindle(5, math::ZERO)));
                }
                TAP_DWELL => {
                    run.step = TAP_REVERSE;
                    if self.cycle.dwell_s.is_defined_positive() {
                        return Ok(Some(Self::dwell(self.cycle.dwell_s)));
                    }
                }
                TAP_REVERSE => {
                    run.step = TAP_OUT;
                    return Ok(Some(Step::Spindle(if code == 840 { 4 } else { 3 }, self.power())));
                }
                TAP_OUT => {
                    run.step = TAP_RESTORE;
                    let up = match self.return_to_r {
                        true => self.cycle.retract,
                        false => self.cycle.initial.max(self.cycle.retract),
                    };
                    return Ok(Some(self.cut(along(up), self.feed.unwrap_or(math::ZERO))));
                }
                TAP_RESTORE => {
                    run.step = TAP_END;
                    return Ok(Some(Step::Spindle(self.spindle, self.power())));
                }
                TAP_END => {
                    run.step = NEXT;
                    return Ok(Some(Step::Tapping(false)));
                }
                DWELL => {
                    run.step = SPINDLE_OFF;
                    if matches!(code, 820 | 860 | 880 | 890) && self.cycle.dwell_s.is_defined_positive() {
                        return Ok(Some(Self::dwell(self.cycle.dwell_s)));
                    }
                }
                SPINDLE_OFF => {
                    run.step = if code == 880 { BY_HAND } else { OUT };
                    if matches!(code, 860 | 880) && self.spindle != 5 {
                        return Ok(Some(Step::Spindle(5, math::ZERO)));
                    }
                }
                BY_HAND => {
                    run.step = OUT;
                    return Ok(Some(Step::Pause(Pause::Program)));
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
                    if matches!(code, 860 | 880) && self.spindle != 5 {
                        return Ok(Some(Step::Spindle(self.spindle, self.power())));
                    }
                }
                BORE.. => {
                    let step = run.step - BORE;
                    run.step += 1;
                    if let Some(step) = self.back_boring(step, &position, m) {
                        return Ok(Some(step));
                    }
                    run.step = NEXT;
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

impl Interpreter {
    /// A step of a back boring (`G87`), from R over the hole: the tool goes down with its edge clear of the
    /// hole, and bores upwards from under the part. No spindle here stops at an angle: it is turned by hand
    fn back_boring(&self, step: u8, position: &TVector<Real>, m: &Machine) -> Option<Step> {
        let c = &self.cycle;
        let (_, _, normal) = self.plane.axes();
        let along = |v: Real| TVector::new().with_coord(normal, Some(v));
        let shifted = |way: Real| {
            let (at, mut target) = (xy(position), TVector::new());
            set_xy(&mut target, Some((at.0 + c.shift.0 * way, at.1 + c.shift.1 * way)));
            Self::rapid(target, m)
        };
        let feed = self.feed.unwrap_or(math::ZERO);
        let up = match self.return_to_r {
            true => c.retract,
            false => c.initial.max(c.retract),
        };
        Some(match step {
            0 | 9 => Step::Spindle(5, math::ZERO),
            1 | 10 => Step::Pause(Pause::Orient),
            2 => Step::Under(true),
            3 | 11 => shifted(math::ONE),
            4 => Self::rapid(along(c.bottom), m),
            5 | 13 => shifted(-math::ONE),
            6 | 14 => Step::Spindle(self.spindle, self.power()),
            7 => self.cut(along(c.top), feed),
            8 => self.cut(along(c.bottom), feed),
            12 => Self::rapid(along(up), m),
            15 => Step::Under(false),
            _ => return None,
        })
    }
}

const WCS_CODES: [u16; 9] = [540, 550, 560, 570, 580, 590, 591, 592, 593];

/// The axes of the rotation (none, in a machine without them)
const AXIS_X: CoordSel = {
    #[cfg(feature = "with-x-axis")]
    let axis = CoordSel::X;
    #[cfg(not(feature = "with-x-axis"))]
    let axis = CoordSel::empty();
    axis
};
const AXIS_Y: CoordSel = {
    #[cfg(feature = "with-y-axis")]
    let axis = CoordSel::Y;
    #[cfg(not(feature = "with-y-axis"))]
    let axis = CoordSel::empty();
    axis
};

fn xy(v: &TVector<Real>) -> (Real, Real) {
    let at = |axis: CoordSel| v.get_coord(axis).unwrap_or(math::ZERO);
    (at(AXIS_X), at(AXIS_Y))
}

fn set_xy(v: &mut TVector<Real>, at: Option<(Real, Real)>) {
    if let (true, Some((x, y))) = (TURNS, at) {
        v.set_coord(AXIS_X, Some(x));
        v.set_coord(AXIS_Y, Some(y));
    }
}

/// A vector of the plane XY turned counter-clockwise
fn turned_xy((x, y): (Real, Real), degrees: Real) -> (Real, Real) {
    if degrees.is_zero() {
        return (x, y);
    }
    let (sin, cos) = sin_cos(degrees);
    (x * cos - y * sin, x * sin + y * cos)
}

fn turned(mut v: TVector<Real>, degrees: Real) -> TVector<Real> {
    if !degrees.is_zero() {
        let at = turned_xy(xy(&v), degrees);
        set_xy(&mut v, Some(at));
    }
    v
}

/// The sine and the cosine of an angle in degrees, by their series around the closest quarter of turn: exact
/// at the quarters, and with the digits of each precision (the ones of the planner are faster than that)
fn sin_cos(degrees: Real) -> (Real, Real) {
    let quarters = (degrees / Real::from_lit(90, 0)).round();
    let x = (degrees - quarters * Real::from_lit(90, 0)) * math::PI / Real::from_lit(180, 0);
    let square = x * x;
    let series = |first: Real, from: i64| {
        let (mut term, mut sum) = (first, first);
        let mut k = from;
        while k < 16 {
            term = -(term * square) / Real::from_lit(k * (k + 1), 0);
            sum = sum + term;
            k += 2;
        }
        sum
    };
    let (sin, cos) = (series(x, 2), series(math::ONE, 1));
    match quarters.to_i64().unwrap_or(0).rem_euclid(4) {
        0 => (sin, cos),
        1 => (cos, -sin),
        2 => (-sin, -cos),
        _ => (-cos, sin),
    }
}

/// The coordinate of an axis by its number (X, Y, Z, A, B, C, U, V, W), zero without it
#[cfg(feature = "with-gcode-params")]
fn coord(v: &TVector<Real>, axis: usize) -> Real {
    let letter = b"xyzabcuvw".get(axis).map(|b| char::from(*b));
    AXES.iter()
        .find(|(ch, _)| Some(*ch) == letter)
        .and_then(|(_, axis)| v.get_coord(*axis))
        .unwrap_or(math::ZERO)
}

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
pub const fn tool_axis() -> CoordSel {
    #[cfg(feature = "with-z-axis")]
    return CoordSel::Z;
    #[cfg(not(feature = "with-z-axis"))]
    CoordSel::empty()
}

pub(super) fn efsxyz(v: &TVector<Real>) -> EFSXYZ {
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

#[cfg(all(
    test,
    feature = "with-x-axis",
    feature = "with-y-axis",
    feature = "with-z-axis",
    not(feature = "with-e-axis")
))]
#[path = "rs274_programs_tests.rs"]
mod programs_tests;

#[cfg(all(
    feature = "with-gcode-params",
    test,
    feature = "with-x-axis",
    feature = "with-y-axis",
    feature = "with-z-axis",
    not(feature = "with-e-axis")
))]
#[path = "params_tests.rs"]
mod params_tests;

#[cfg(all(
    test,
    feature = "with-cutter-comp",
    feature = "with-x-axis",
    feature = "with-y-axis",
    feature = "with-z-axis",
    not(feature = "with-e-axis")
))]
#[path = "cutter_comp_tests.rs"]
mod cutter_comp_tests;
