//! GRBL host compatibility (`grbl-compat`): the system commands (`$`), the status report (`?`) and
//! the replies of the GRBL 1.1 protocol that the GRBL hosts (Universal G-code Sender, CNCjs...)
//! rely on: the settings they read and write (`$$`, `$<n>=<value>`), the homing (`$H`), the unlock
//! (`$X`), the jog (`$J=`), the parser state (`$G`) and the offsets (`$#`).
//!
//! printhor has no settings of its own in GRBL terms: `$$` lists the ones it has an equivalent of,
//! with their live values. A write changes them as the Marlin command does (`$100`: `M92`, `$110`:
//! `M203`, `$120`: `M201`, `$20`: `M211`), or the travel (`$130`: the size of the machine, which no
//! Marlin command sets), and `M500` stores them (but `$20`, as `M211`). The ones fixed by the build
//! (the directions, the homing...) accept their own value only (`$21=0`, not `$21=1`).
//!
//! Without `marlin-compat` (`cfg(grbl_replies)`), a failed command is answered as GRBL does: an
//! `error:<code>` line alone, with no `ok` after it (a GRBL host takes either for the answer of
//! the line). See [error_code].
use crate::hwa;
use crate::processing::{
    CodeExecutionFailure, CodeExecutionResult, CodeExecutionSuccess, EFSXYZ, GCodeCmd, GCodeProcessor, GCodeValue, LineBuf,
};
#[allow(unused_imports)]
use hwa::HwiContract;
#[allow(unused_imports)]
use hwa::math::{self, Real};
#[allow(unused_imports)]
use hwa::{CommChannel, CoordSel, EventFlags};
use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU16, Ordering};

/// A GRBL system command (`$...`), as the parser builds it word by word (see
/// [GrblCmd::from_value] and [GrblCmd::update])
#[derive(Clone, Debug)]
#[cfg_attr(test, derive(PartialEq))]
pub enum GrblCmd {
    /// `$`: the help
    Help,
    /// `$I`: the build info
    Info,
    /// `$$`: the settings
    Settings,
    /// `$<n>=<value>`: changes a setting (`None`: `$<n>` without a value, not a GRBL command)
    Set(u16, Option<Real>),
    /// `$G`: the parser state
    ParserState,
    /// `$#`: the coordinate offsets
    Offsets,
    /// `$H`: the homing cycle (as `G28`)
    Home,
    /// `$X`: the alarm unlock (as `M999`)
    Unlock,
    /// `$J=<move>`: a jog
    #[cfg(feature = "with-motion")]
    Jog(Jog),
    /// `$C`: enters or leaves the check mode
    #[cfg(feature = "dialect-rs274ngc")]
    Check,
    /// `$B`, `$O`: toggles the block delete or the optional stop (see `toggle_switch`)
    #[cfg(feature = "dialect-rs274ngc")]
    Switch(char),
    /// `$N`: the startup lines
    #[cfg(feature = "dialect-rs274ngc")]
    StartupLines,
    /// `$N<n>=<line>`: changes a startup line (`None` until the `=`)
    #[cfg(feature = "dialect-rs274ngc")]
    SetStartupLine(u8, Option<StartupLine>),
    /// `$I=<text>`: the text of `$I` (the name of the machine)
    #[cfg(feature = "dialect-rs274ngc")]
    SetInfo(StartupLine),
    /// `$SLP`, as many letters read
    #[cfg(feature = "dialect-rs274ngc")]
    Sleep(u8),
    /// `$RST=`, as many letters read, then what goes back to its defaults (`$`, `#` or `*`)
    #[cfg(feature = "dialect-rs274ngc")]
    Restore(u8, Option<char>),
    /// `$L=<n>`: the job selected begins at the line `n` of its file (`None` until the number). 0: at the first
    #[cfg(feature = "dialect-rs274ngc")]
    StartLine(Option<u32>),
    /// Any other: `error:3`
    Unsupported,
}

/// A startup line (`$N0`, `$N1`): the text of its words, without spaces. Run at the start, after a soft
/// reset and after `$H`
#[cfg(feature = "dialect-rs274ngc")]
#[derive(Clone, Debug, PartialEq)]
pub struct StartupLine {
    text: [u8; Self::CAPACITY],
    /// Beyond the capacity: a line too long
    len: u8,
}

#[cfg(feature = "dialect-rs274ngc")]
impl StartupLine {
    pub const CAPACITY: usize = 40;
    pub const EMPTY: Self = Self { text: [0; Self::CAPACITY], len: 0 };

    fn put(&mut self, byte: u8) {
        if let Some(slot) = self.text.get_mut(usize::from(self.len)) {
            *slot = byte;
        }
        self.len = self.len.saturating_add(1);
    }

    /// The next word of the line: its value as mantissa and decimals
    fn push(&mut self, ch: char, value: Option<(i32, u8)>) {
        self.put(ch.to_ascii_uppercase() as u8);
        self.push_value(value);
    }

    fn push_value(&mut self, value: Option<(i32, u8)>) {
        let Some((mantissa, scale)) = value else {
            return;
        };
        if mantissa < 0 {
            self.put(b'-');
        }
        // The digits, at least one before the point
        let (mut digits, mut n) = ([b'0'; 16], 0);
        let mut rest = mantissa.unsigned_abs();
        while (rest > 0 || n <= usize::from(scale)) && n < digits.len() {
            digits[n] = b'0' + (rest % 10) as u8;
            rest /= 10;
            n += 1;
        }
        for k in (0..n).rev() {
            self.put(digits[k]);
            if k > 0 && k == usize::from(scale) {
                self.put(b'.');
            }
        }
    }

    pub fn too_long(&self) -> bool {
        usize::from(self.len) > Self::CAPACITY
    }

    /// The text after the `=` of `$I=`, which may begin with a number
    fn beginning(value: Option<(i32, u8)>) -> Self {
        let mut line = Self::EMPTY;
        line.push_value(value);
        line
    }

    pub fn as_str(&self) -> &str {
        self.text.get(..usize::from(self.len)).and_then(|t| core::str::from_utf8(t).ok()).unwrap_or("")
    }

    /// The line as it is stored (padded with zeros)
    #[cfg(feature = "with-eeprom")]
    pub fn bytes(&self) -> &[u8; Self::CAPACITY] {
        &self.text
    }

    #[cfg(feature = "with-eeprom")]
    pub fn from_bytes(bytes: &[u8]) -> Self {
        let mut line = Self::EMPTY;
        bytes.iter().take(Self::CAPACITY).take_while(|b| **b != 0).for_each(|b| line.put(*b));
        line
    }

    /// The block to run. `None`: something that is not of the dialect
    pub fn block(&self) -> Option<crate::processing::rs274::Block> {
        use crate::processing::rs274::{Block, Push};
        let mut block = Block::new();
        let mut bytes = self.as_str().bytes().peekable();
        while let Some(letter) = bytes.next() {
            let negative = bytes.next_if_eq(&b'-').is_some();
            let (mut mantissa, mut scale, mut digits) = (0i32, None, 0);
            while let Some(b) = bytes.next_if(|b| b.is_ascii_digit() || *b == b'.') {
                if b == b'.' {
                    scale = Some(0u8);
                    continue;
                }
                digits += 1;
                mantissa = mantissa.checked_mul(10)?.checked_add(i32::from(b - b'0'))?;
                scale = scale.map(|s| s + 1);
            }
            let value = (digits > 0).then_some((if negative { -mantissa } else { mantissa }, scale.unwrap_or(0)));
            if block.push(letter.to_ascii_lowercase() as char, value) == Push::Foreign {
                return None;
            }
        }
        Some(block)
    }
}

/// The modes of the machine that a `$` command enters: the check mode (`$C`) and the sleep (`$SLP`)
#[cfg(feature = "dialect-rs274ngc")]
static CHECKING: AtomicBool = AtomicBool::new(false);
#[cfg(feature = "dialect-rs274ngc")]
static SLEEPING: AtomicBool = AtomicBool::new(false);

/// Whether the blocks are only checked (`$C`)
#[cfg(feature = "dialect-rs274ngc")]
pub(crate) fn checking() -> bool {
    CHECKING.load(Ordering::Acquire)
}

/// The startup lines are due (see `tasks::task_control`, which runs them)
#[cfg(feature = "dialect-rs274ngc")]
pub(crate) static STARTUP: embassy_sync::signal::Signal<
    embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex,
    (),
> = embassy_sync::signal::Signal::new();

/// What the reports give (`$10`): bit 0 the position in the machine frame (`MPos`, else `WPos`), bit 1 the
/// room of the buffers (`Bf`). Bit 7: in inches (`$13`)
#[cfg(feature = "dialect-rs274ngc")]
static REPORT: AtomicU8 = AtomicU8::new(REPORT_DEFAULT);
#[cfg(feature = "dialect-rs274ngc")]
const REPORT_DEFAULT: u8 = 1;
#[cfg(feature = "dialect-rs274ngc")]
const REPORT_INCHES: u8 = 0x80;

/// `$10` and `$13` in a byte (see [REPORT]): stored with the offsets
#[cfg(feature = "dialect-rs274ngc")]
pub(crate) fn report_options() -> u8 {
    REPORT.load(Ordering::Relaxed)
}

#[cfg(feature = "dialect-rs274ngc")]
pub(crate) fn set_report_options(options: Option<u8>) {
    REPORT.store(options.unwrap_or(REPORT_DEFAULT) & (REPORT_INCHES | 0b11), Ordering::Relaxed);
}

/// A length (mm) or a feed rate in the unit of the reports (`$13`)
fn reported(v: f32) -> f32 {
    #[cfg(feature = "dialect-rs274ngc")]
    if report_options() & REPORT_INCHES != 0 {
        return v / 25.4;
    }
    v
}

/// The greeting of GRBL, at the end of a soft reset
#[cfg(grbl_replies)]
pub(crate) const GREETING: &str = "\r\nGrbl 1.1h ['$' for help]\r\n";

/// `$`
const HELP: &str = if cfg!(feature = "dialect-rs274ngc") {
    "[HLP:$$ $# $G $I $I=text $N $x=val $Nx=line $J=line $SLP $C $X $H ~ ! ? ctrl-x]\n"
} else {
    "[HLP:$$ $# $G $I $x=val $J=line $X $H ~ ! ? ctrl-x]\n"
};

/// The receive buffer that the reports give (`[OPT:`, `Bf`): GRBL's, every port has it at least. `Bf`
/// gives it whole: a report is written when its `?` is read, and every byte before it was taken out
const RX_BUFFER: u32 = 128;
/// `[OPT:`: the spindle speed (`V`), the mist (`M`) and the safety door (`+`)
const OPTIONS: &[&str] = &[
    "[OPT:",
    if cfg!(feature = "with-laser-or-spindle") { "V" } else { "" },
    if cfg!(feature = "with-coolant") { "M" } else { "" },
    if cfg!(feature = "dialect-rs274ngc") { "+" } else { "" },
    ",",
];

/// A jog (`$J=G91 X10 F600`): a linear move at its own feed rate, in its own distance mode and
/// units, that changes neither the modal ones nor the modal feed rate
#[cfg(feature = "with-motion")]
#[derive(Clone, Debug)]
#[cfg_attr(test, derive(PartialEq))]
pub struct Jog {
    /// The target (`G90`) or the displacement (`G91`) of the axes given, and the feed rate `F`
    /// (units per minute, required)
    pub coords: EFSXYZ,
    /// `G91` (`Some(true)`), `G90` (`Some(false)`), or the modal distance mode (`None`)
    pub relative: Option<bool>,
    /// `G20` (`Some(true)`): the coordinates and the feed rate are in inches. `G21` millimeters, or
    /// the modal units (`None`)
    pub inches: Option<bool>,
    /// `G53`: the target is in the machine frame, without the work offsets
    pub machine: bool,
    /// The `=` was read: the words of the move follow it
    pub assigned: bool,
    /// A word a jog does not take (`S`, `M3`...), or none before `=`: `error:16`
    pub invalid: bool,
}

#[cfg(feature = "with-motion")]
impl Jog {
    const fn new() -> Self {
        Self {
            coords: EFSXYZ::new(),
            relative: None,
            inches: None,
            machine: false,
            assigned: false,
            invalid: false,
        }
    }

    /// The next word of the jog. `set_coord`: updates `coords` with a coordinate or `F` word
    fn update(&mut self, ch: char, frx: Option<(i32, u8)>, set_coord: impl FnOnce(&mut EFSXYZ)) {
        match (ch, frx) {
            ('=', None) if !self.assigned => self.assigned = true,
            _ if !self.assigned => self.invalid = true,
            ('g', Some((90, 0))) => self.relative = Some(false),
            ('g', Some((91, 0))) => self.relative = Some(true),
            ('g', Some((20, 0))) => self.inches = Some(true),
            ('g', Some((21, 0))) => self.inches = Some(false),
            ('g', Some((53, 0))) => self.machine = true,
            ('f' | 'x' | 'y' | 'z' | 'a' | 'b' | 'c' | 'i' | 'j' | 'k' | 'u' | 'v' | 'w', Some(_)) => {
                set_coord(&mut self.coords)
            }
            _ => self.invalid = true,
        }
    }

    /// Why the jog is refused (a GRBL error code), if it is
    pub(crate) fn refusal(&self) -> Option<u8> {
        if self.invalid || !self.assigned {
            Some(error::INVALID_JOG)
        } else if !self.coords.f.is_some_and(|f| f.is_defined_positive()) {
            Some(error::UNDEFINED_FEED_RATE)
        } else {
            None
        }
    }
}

impl GrblCmd {
    /// Whether it is a jog (refused while halted, see `GCodeProcessor::allowed_while_halted`)
    pub(crate) fn is_jog(&self) -> bool {
        #[cfg(feature = "with-motion")]
        return matches!(self, GrblCmd::Jog(_));
        #[cfg(not(feature = "with-motion"))]
        false
    }

    /// Whether it changes something or moves: not in the check mode nor asleep
    #[cfg(feature = "dialect-rs274ngc")]
    fn acts(&self) -> bool {
        !matches!(
            self,
            GrblCmd::Help
                | GrblCmd::Info
                | GrblCmd::Settings
                | GrblCmd::ParserState
                | GrblCmd::Offsets
                | GrblCmd::Unlock
                | GrblCmd::Check
                | GrblCmd::Switch(_)
                | GrblCmd::StartupLines
                | GrblCmd::Unsupported
        )
    }

    /// The command of a `$` word: `$<n>` a setting, `$` alone the help until the next word
    /// says otherwise
    pub(crate) fn from_value(frx: Option<(i32, u8)>) -> Self {
        match frx {
            None => GrblCmd::Help,
            Some((n, 0)) => u16::try_from(n).map_or(GrblCmd::Unsupported, |n| GrblCmd::Set(n, None)),
            Some(_) => GrblCmd::Unsupported,
        }
    }

    /// The next word of the line (`ch` lowercase, as the parser gives it). `set_coord`: updates
    /// the coordinates of a jog with a coordinate or `F` word
    #[allow(unused_variables)]
    pub(crate) fn update(&mut self, ch: char, frx: Option<(i32, u8)>, set_coord: impl FnOnce(&mut EFSXYZ)) {
        match self {
            GrblCmd::Help => {
                *self = match (ch, frx) {
                    ('$', None) => GrblCmd::Settings,
                    ('i', None) => GrblCmd::Info,
                    ('g', None) => GrblCmd::ParserState,
                    ('#', None) => GrblCmd::Offsets,
                    ('h', None) => GrblCmd::Home,
                    ('x', None) => GrblCmd::Unlock,
                    #[cfg(feature = "with-motion")]
                    ('j', None) => GrblCmd::Jog(Jog::new()),
                    #[cfg(feature = "dialect-rs274ngc")]
                    ('c', None) => GrblCmd::Check,
                    #[cfg(feature = "dialect-rs274ngc")]
                    ('b' | 'o', None) => GrblCmd::Switch(ch),
                    #[cfg(feature = "dialect-rs274ngc")]
                    ('n', None) => GrblCmd::StartupLines,
                    #[cfg(feature = "dialect-rs274ngc")]
                    ('n', Some((n @ 0..=1, 0))) => GrblCmd::SetStartupLine(n as u8, None),
                    #[cfg(feature = "dialect-rs274ngc")]
                    ('s', None) => GrblCmd::Sleep(1),
                    #[cfg(feature = "dialect-rs274ngc")]
                    ('l', None) => GrblCmd::StartLine(None),
                    #[cfg(feature = "dialect-rs274ngc")]
                    ('r', None) => GrblCmd::Restore(1, None),
                    _ => GrblCmd::Unsupported,
                }
            }
            #[cfg(feature = "dialect-rs274ngc")]
            GrblCmd::StartLine(line @ None) if ch == '=' && matches!(frx, Some((0.., 0))) => {
                *line = frx.map(|(n, _)| n.unsigned_abs());
            }
            #[cfg(feature = "dialect-rs274ngc")]
            GrblCmd::Info if ch == '=' => *self = GrblCmd::SetInfo(StartupLine::beginning(frx)),
            #[cfg(feature = "dialect-rs274ngc")]
            GrblCmd::SetInfo(text) => text.push(ch, frx),
            GrblCmd::Set(_, value @ None) if ch == '=' && frx.is_some() => {
                *value = frx.map(crate::helpers::to_fixed);
            }
            #[cfg(feature = "with-motion")]
            GrblCmd::Jog(jog) => jog.update(ch, frx, set_coord),
            #[cfg(feature = "dialect-rs274ngc")]
            GrblCmd::SetStartupLine(_, line) => match line {
                Some(line) => line.push(ch, frx),
                None if (ch, frx) == ('=', None) => *line = Some(StartupLine::EMPTY),
                None => *self = GrblCmd::Unsupported,
            },
            #[cfg(feature = "dialect-rs274ngc")]
            GrblCmd::Sleep(n) if frx.is_none() && matches!((*n, ch), (1, 'l') | (2, 'p')) => *n += 1,
            #[cfg(feature = "dialect-rs274ngc")]
            GrblCmd::Restore(n, None) if frx.is_none() => match (*n, ch) {
                (1, 's') | (2, 't') | (3, '=') => *n += 1,
                (4, '$' | '#' | '*') => *self = GrblCmd::Restore(4, Some(ch)),
                _ => *self = GrblCmd::Unsupported,
            },
            _ => *self = GrblCmd::Unsupported,
        }
    }
}

/// The GRBL error codes of the replies (`error:<code>`)
pub(crate) mod error {
    /// A line that could not be parsed ("Expected command letter")
    #[cfg(grbl_replies)]
    pub const EXPECTED_COMMAND_LETTER: u8 = 1;
    /// An unsupported `$` command, or a setting fixed by the build written with another value
    pub const UNSUPPORTED_COMMAND: u8 = 3;
    /// A negative (or zero) value for a setting that must be positive
    #[cfg(feature = "with-motion")]
    pub const NEGATIVE_VALUE: u8 = 4;
    /// `$H` without the homing (`with-homing`)
    pub const HOMING_DISABLED: u8 = 5;
    /// A startup line too long
    #[cfg(feature = "dialect-rs274ngc")]
    pub const LINE_TOO_LONG: u8 = 14;
    /// Busy: something else runs (a homing, a probing), or not in the check mode
    #[cfg(any(grbl_replies, feature = "dialect-rs274ngc"))]
    pub const NOT_IDLE: u8 = 8;
    /// Locked: halted (alarm), asleep, or the position unknown (homing required)
    #[cfg(any(grbl_replies, feature = "dialect-rs274ngc"))]
    pub const LOCKED: u8 = 9;
    /// A jog with a word it does not take
    #[cfg(feature = "with-motion")]
    pub const INVALID_JOG: u8 = 16;
    /// An unsupported or invalid G-code (and the failures without a code of their own)
    #[cfg(any(grbl_replies, feature = "dialect-rs274ngc"))]
    pub const UNSUPPORTED_GCODE: u8 = 20;
    /// A jog without its feed rate
    #[cfg(feature = "with-motion")]
    pub const UNDEFINED_FEED_RATE: u8 = 22;
}

/// The GRBL error code of a failure (see [error]), the answer of a failed command with the GRBL
/// replies (`cfg(grbl_replies)`)
#[cfg(any(grbl_replies, feature = "dialect-rs274ngc"))]
pub(crate) fn error_code(failure: &CodeExecutionFailure) -> u8 {
    match failure {
        CodeExecutionFailure::Grbl(code) => *code,
        CodeExecutionFailure::BUSY => error::NOT_IDLE,
        CodeExecutionFailure::HomingRequired
        | CodeExecutionFailure::PowerRequired
        | CodeExecutionFailure::InitFailure
        | CodeExecutionFailure::Halted => error::LOCKED,
        CodeExecutionFailure::ERR | CodeExecutionFailure::NumericalError | CodeExecutionFailure::NotYetImplemented => {
            error::UNSUPPORTED_GCODE
        }
    }
}

/// The GRBL equivalent of `$H` (`G28` of every axis) and `$X` (`M999`), executed instead of it.
/// `None` for any other command
pub(crate) fn equivalent(gc: &GCodeCmd) -> Option<GCodeCmd> {
    let value = match &gc.value {
        #[cfg(all(feature = "with-motion", feature = "with-homing"))]
        GCodeValue::GRBLCmd(GrblCmd::Home) => GCodeValue::G28(crate::processing::OEXYZ::new()),
        GCodeValue::GRBLCmd(GrblCmd::Unlock) => GCodeValue::M999,
        _ => return None,
    };
    Some(GCodeCmd::new(gc.order_num, gc.line_tag, value))
}

/// The last jog is running: the status report says `Jog` instead of `Run`. Cleared by the next
/// move that is not a jog, and once idle (see [note])
static JOGGING: AtomicBool = AtomicBool::new(false);
/// The laser/spindle of the parser state (`$G`): `5` (`M5`), `3` (`M3`) or `4` (`M4`)
static CUTTER: AtomicU8 = AtomicU8::new(5);
/// The `S` of the last `M3`/`M4`: the speed the status report gives while it is on (without `S`,
/// at full power: `S255`)
static SPINDLE_SPEED: AtomicU16 = AtomicU16::new(0);
/// Whether the move running, or about to be planned, is a jog
#[cfg(feature = "with-motion")]
pub(crate) fn jogging() -> bool {
    JOGGING.load(Ordering::Relaxed)
}

/// The laser/spindle and the coolants as they are now, turned off (the safety door). The spindle a stop
/// override (`0x9E`) had turned off counts as on: it comes back with the cycle start
#[cfg(feature = "dialect-rs274ngc")]
pub(crate) fn suspend_tools() -> hwa::controllers::ToolActions {
    use hwa::controllers::{CutterState, Switch, ToolActions};
    let stopped = stopped_spindle();
    let driver = &hwa::controllers::motion_control::STEP_DRIVER;
    let applied = driver.applied_tools();
    let on = |switch: Option<Switch>| switch.filter(|s| s.is_on());
    let saved = ToolActions {
        cutter: stopped.or(applied.cutter.filter(CutterState::is_on)),
        coolant_mist: on(applied.coolant_mist),
        coolant_flood: on(applied.coolant_flood),
        ..ToolActions::NONE
    };
    driver.apply_tools_now(&ToolActions {
        cutter: Some(CutterState::Off),
        coolant_mist: Some(Switch::Off),
        coolant_flood: Some(Switch::Off),
        ..ToolActions::NONE
    });
    saved
}

/// The coolants of the parser state: bit 0 the mist (`M7`), bit 1 the flood (`M8`)
static COOLANT: AtomicU8 = AtomicU8::new(0);

/// Notes what the status report (`?`) and the parser state (`$G`) give of a command about to run:
/// whether a move is a jog, the laser/spindle (`M3`, `M4`, `M5`) and the coolants (`M7`, `M8`, `M9`)
pub(crate) fn note(value: &GCodeValue) {
    let (cutter, s) = match value {
        #[cfg(feature = "with-motion")]
        GCodeValue::GRBLCmd(GrblCmd::Jog(_)) => return JOGGING.store(true, Ordering::Relaxed),
        #[cfg(feature = "with-motion")]
        GCodeValue::G0(_) | GCodeValue::G1(_) => return JOGGING.store(false, Ordering::Relaxed),
        #[cfg(feature = "with-arcs")]
        GCodeValue::G2(_) | GCodeValue::G3(_) => return JOGGING.store(false, Ordering::Relaxed),
        #[cfg(feature = "with-beziers")]
        GCodeValue::G5(_) => return JOGGING.store(false, Ordering::Relaxed),
        GCodeValue::M3(p) => (3, p.s),
        GCodeValue::M4(p) => (4, p.s),
        GCodeValue::M5 => (5, None),
        GCodeValue::M7 => return COOLANT.store(COOLANT.load(Ordering::Relaxed) | 0b01, Ordering::Relaxed),
        GCodeValue::M8 => return COOLANT.store(COOLANT.load(Ordering::Relaxed) | 0b10, Ordering::Relaxed),
        GCodeValue::M9 => return COOLANT.store(0, Ordering::Relaxed),
        _ => return,
    };
    CUTTER.store(cutter, Ordering::Relaxed);
    // The new state of the laser/spindle is the one a job resumes with, not the one the spindle
    // stop override saved
    #[cfg(feature = "with-motion")]
    SPINDLE_STOPPED.store(0, Ordering::Relaxed);
    if cutter != 5 {
        let s = s.and_then(|v| v.to_i32()).unwrap_or(255).clamp(0, u16::MAX as i32);
        SPINDLE_SPEED.store(s as u16, Ordering::Relaxed);
    }
}

/// The laser/spindle and the coolants turned off out of the motion queue, their queued changes
/// discarded (emergency stop, quick stop: see `GCodeProcessor::cutter_off_now`): `M5` and `M9`, as
/// the parser state of GRBL after an alarm
pub(crate) fn tools_off() {
    CUTTER.store(5, Ordering::Relaxed);
    COOLANT.store(0, Ordering::Relaxed);
    #[cfg(feature = "with-motion")]
    SPINDLE_STOPPED.store(0, Ordering::Relaxed);
}

/// The laser/spindle the spindle stop override (`0x9E` in a hold) turned off: its state, back with
/// the next override, the cycle start (`~`) or once the job resumes (see [job_spindle]). `0` when
/// not stopped, else
/// the kind (`2`: `M3`, `3`: `M4`) in the highest four bits and the power (thousandths) in the others
#[cfg(feature = "with-motion")]
static SPINDLE_STOPPED: AtomicU16 = AtomicU16::new(0);

/// The laser/spindle the spindle stop override turned off, no longer waiting to come back
#[cfg(feature = "with-motion")]
fn stopped_spindle() -> Option<hwa::controllers::CutterState> {
    use hwa::controllers::CutterState;
    // No swap on the Cortex-M0+: its callers run on one executor, without an await in between
    let saved = SPINDLE_STOPPED.load(Ordering::Relaxed);
    SPINDLE_STOPPED.store(0, Ordering::Relaxed);
    let power = saved & 0xFFF;
    match saved >> 12 {
        2 => Some(CutterState::Clockwise(power)),
        3 => Some(CutterState::CounterClockwise(power)),
        _ => None,
    }
}

/// The laser/spindle the spindle stop override turned off, back on (none: nothing to do)
#[cfg(feature = "with-motion")]
fn restart_spindle() -> bool {
    let Some(cutter) = stopped_spindle() else {
        return false;
    };
    hwa::controllers::motion_control::STEP_DRIVER.apply_tools_now(&hwa::controllers::ToolActions {
        cutter: Some(cutter),
        ..hwa::controllers::ToolActions::NONE
    });
    true
}

/// The feed hold (see `motion::feed_hold`): `None` without one, else whether it is complete (the
/// motion stands still in it, or nothing moves)
fn feed_hold(moving: bool) -> Option<bool> {
    #[cfg(feature = "with-motion")]
    if crate::motion::feed_hold::requested() {
        return Some(!moving || crate::motion::feed_hold::held());
    }
    let _ = moving;
    None
}

/// A paused job resumes (`M24`, `resumed`), or ends (see `tasks::task_print_job`): the
/// laser/spindle the spindle stop override turned off is back on, as GRBL does when the cycle
/// restarts, or left off
#[cfg(all(feature = "with-motion", feature = "with-print-job"))]
pub(crate) fn job_spindle(resumed: bool) {
    if resumed {
        restart_spindle();
    } else {
        SPINDLE_STOPPED.store(0, Ordering::Relaxed);
    }
}

/// The axes GRBL numbers (`$100` X, `$101` Y... `$105` C) that the machine has, with their number
#[cfg(feature = "with-motion")]
const AXES: &[(CoordSel, u16)] = &[
    #[cfg(feature = "with-x-axis")]
    (CoordSel::X, 0),
    #[cfg(feature = "with-y-axis")]
    (CoordSel::Y, 1),
    #[cfg(feature = "with-z-axis")]
    (CoordSel::Z, 2),
    #[cfg(feature = "with-a-axis")]
    (CoordSel::A, 3),
    #[cfg(feature = "with-b-axis")]
    (CoordSel::B, 4),
    #[cfg(feature = "with-c-axis")]
    (CoordSel::C, 5),
];

/// The GRBL mask of a set of axes: bit 0 X, bit 1 Y, bit 2 Z...
#[cfg(feature = "with-motion")]
#[allow(dead_code)]
const fn axes_mask(axes: CoordSel) -> i32 {
    let mut mask = 0;
    let mut k = 0;
    while k < AXES.len() {
        if axes.contains(AXES[k].0) {
            mask |= 1 << AXES[k].1;
        }
        k += 1;
    }
    mask
}

/// The settings `$$` lists, in their order (those without an equivalent are skipped, see
/// [GCodeProcessor::grbl_setting])
const SETTINGS: &[u16] = &[
    1, 3, 5, 6, 10, 12, 13, 20, 21, 22, 23, 24, 25, 26, 27, 30, 31, 32, //
    100, 101, 102, 103, 104, 105, //
    110, 111, 112, 113, 114, 115, //
    120, 121, 122, 123, 124, 125, //
    130, 131, 132, 133, 134, 135, //
    341, 342, 343, 344,
];

/// The value of a setting
#[derive(Clone, Copy)]
enum Setting {
    /// A flag or a mask (written as an integer)
    Integer(i32),
    /// A quantity (written with three decimals)
    #[cfg(any(feature = "with-motion", feature = "with-laser-or-spindle"))]
    Number(Real),
}

impl Setting {
    /// Whether `value` is this value (as written: to the thousandth)
    fn is(self, value: Real) -> bool {
        let thousandths = |v: Real| {
            let scaled = v.to_f64() as f32 * 1000.0;
            (if scaled < 0.0 { scaled - 0.5 } else { scaled + 0.5 }) as i32
        };
        match self {
            Setting::Integer(i) => thousandths(value) == i.saturating_mul(1000),
            #[cfg(any(feature = "with-motion", feature = "with-laser-or-spindle"))]
            Setting::Number(n) => thousandths(value) == thousandths(n),
        }
    }
}

/// The offsets (`$#`): printhor has no coordinate systems (`G54`...), no tool length offset and no
/// stored positions: all of them zero (the positions it reports are the ones the G-code uses)
const OFFSETS: &str = "[G54:0.000,0.000,0.000]\n[G55:0.000,0.000,0.000]\n[G56:0.000,0.000,0.000]\n\
[G57:0.000,0.000,0.000]\n[G58:0.000,0.000,0.000]\n[G59:0.000,0.000,0.000]\n[G28:0.000,0.000,0.000]\n\
[G30:0.000,0.000,0.000]\n[G92:0.000,0.000,0.000]\n[TLO:0.000]\n[PRB:0.000,0.000,0.000:0]\n";

/// `$<n>=<value>`: the longest line of `$$` (`$135=-999999.999`)
const SETTING_LINE_CAPACITY: usize = 6 + crate::processing::FIXED3_LEN + 1;
/// The status report: `<Alarm|MPos:` + 3 coordinates + `|FS:` + 2 integers + `|Pn:XYZ>` + `\n`
/// (and `DHRSE`) + `|Ov:` + 3 percentages + `|A:SFM`
const STATUS_CAPACITY: usize = 12 + 3 * (crate::processing::FIXED3_LEN + 1) + 4 + 2 * 11 + 1 + 8 + 2 + 15 + 6
    + if cfg!(feature = "dialect-rs274ngc") { 5 + 3 * (crate::processing::FIXED3_LEN + 1) + 4 + 4 + 2 * 11 + 4 + 10 } else { 0 };
/// The parser state of the RS274NGC dialect: `[GC:G38.2 G59.3 G17 G20 G90 G94 M3 M7 M8 T65535 F<n> S<n>]`
#[cfg(feature = "dialect-rs274ngc")]
const CNC_STATE_CAPACITY: usize = 96;
/// `[G59.1:<x>,<y>,<z>]`
#[cfg(feature = "dialect-rs274ngc")]
pub(crate) const OFFSET_LINE_CAPACITY: usize = 12 + 3 * (crate::processing::FIXED3_LEN + 1) + 2;

/// The coordinate of an axis as GRBL numbers it (0 X, 1 Y, 2 Z), 0 without it
#[cfg(feature = "dialect-rs274ngc")]
fn coordinate(v: &hwa::math::TVector<Real>, axis: u16) -> f32 {
    AXES.iter()
        .find(|(_, n)| *n == axis)
        .and_then(|(coord, _)| v.get_coord(*coord))
        .map_or(0.0, |v| v.to_f64() as f32)
}

/// `<x>,<y>,<z>`
#[cfg(feature = "dialect-rs274ngc")]
fn push_xyz<const N: usize>(line: &mut LineBuf<N>, v: &hwa::math::TVector<Real>) {
    for axis in 0..3 {
        if axis > 0 {
            line.push_str(",");
        }
        line.push_fixed3(reported(coordinate(v, axis)));
    }
}
/// The parser state: `[GC:G0 G54 G17 G21 G90 G94 M5 M7 M8 T0 F<n> S<n>]` + `\n`
const PARSER_STATE_CAPACITY: usize = 36 + 2 * (2 + 11) + 2;

impl GCodeProcessor {
    /// Executes a GRBL system command but the jog (planned as a move, see
    /// [crate::hwa::controllers::MotionPlanner::plan]), the homing and the unlock (see [equivalent])
    pub(crate) async fn execute_grbl(&self, channel: CommChannel, cmd: &GrblCmd) -> CodeExecutionResult {
        match cmd {
            GrblCmd::Help => {
                self.write(channel, HELP).await;
                Ok(CodeExecutionSuccess::OK)
            }
            GrblCmd::Info => {
                for piece in [
                    "[VER:1.1 ",
                    hwa::Contract::FIRMWARE_NAME,
                    " v",
                    hwa::Contract::FIRMWARE_VERSION,
                    ":",
                ] {
                    self.write(channel, piece).await;
                }
                #[cfg(feature = "dialect-rs274ngc")]
                {
                    let info = crate::processing::rs274::state().await.info.clone();
                    self.write(channel, info.as_str()).await;
                }
                self.write(channel, "]\n").await;
                for piece in OPTIONS {
                    self.write(channel, piece).await;
                }
                let blocks = <hwa::Contract as HwiContract>::SEGMENT_QUEUE_SIZE;
                let buffers = LineBuf::<24>::from_fmt(format_args!("{},{}]\n", blocks, RX_BUFFER));
                self.write(channel, buffers.as_str()).await;
                for piece in [
                    "[MSG: Machine: ",
                    hwa::Contract::MACHINE_BOARD,
                    " ",
                    hwa::Contract::MACHINE_TYPE,
                    "]\n",
                ] {
                    self.write(channel, piece).await;
                }
                Ok(CodeExecutionSuccess::OK)
            }
            GrblCmd::Settings => {
                for &key in SETTINGS {
                    #[allow(unused_mut)]
                    let mut setting = self.grbl_setting(key);
                    #[cfg(feature = "dialect-rs274ngc")]
                    if setting.is_some() && matches!(key, 30..=32) && crate::processing::rs274::enabled(channel) {
                        let state = crate::processing::rs274::state().await;
                        setting = Some(match key {
                            30 => Setting::Number(state.max_rpm()),
                            31 => Setting::Number(state.min_rpm),
                            _ => Setting::Integer(state.laser_mode as i32),
                        });
                    }
                    #[cfg(feature = "dialect-rs274ngc")]
                    if crate::processing::rs274::enabled(channel)
                        && let Some(value) = crate::processing::rs274::state().await.change_setting(key)
                    {
                        setting = Some(match value.to_i32() {
                            Some(mode) if key == 341 => Setting::Integer(mode),
                            _ => Setting::Number(value),
                        });
                    }
                    if let Some(value) = setting {
                        let mut line = LineBuf::<SETTING_LINE_CAPACITY>::new();
                        line.push_str("$");
                        line.push_u32(key as u32);
                        line.push_str("=");
                        match value {
                            Setting::Integer(i) => line.push_i32(i),
                            #[cfg(any(feature = "with-motion", feature = "with-laser-or-spindle"))]
                            Setting::Number(n) => line.push_fixed3(n.to_f64() as f32),
                        }
                        line.push_str("\n");
                        self.write(channel, line.as_str()).await;
                    }
                }
                Ok(CodeExecutionSuccess::OK)
            }
            #[cfg(all(feature = "dialect-rs274ngc", feature = "with-homing"))]
            GrblCmd::Set(21, Some(value)) => {
                crate::processing::rs274::set_hard_limits(!value.is_zero());
                crate::processing::rs274::state().await.dirty = true;
                self.store_offsets().await;
                Ok(CodeExecutionSuccess::OK)
            }
            // The spindle of the dialect: its speeds and whether it is a laser
            #[cfg(feature = "dialect-rs274ngc")]
            GrblCmd::Set(key @ 30..=32, Some(value)) if cfg!(feature = "with-laser-or-spindle") => {
                if *value < math::ZERO {
                    return Err(CodeExecutionFailure::Grbl(error::NEGATIVE_VALUE));
                }
                // Not under a move that relies on the mode
                self.wait_for_motion_idle().await;
                // Nor under a cutter that is on: another mode would drive it another way
                #[cfg(feature = "with-motion")]
                if *key == 32
                    && hwa::controllers::motion_control::STEP_DRIVER.applied_tools().cutter.is_some_and(|c| c.is_on())
                {
                    return Err(CodeExecutionFailure::Grbl(error::NOT_IDLE));
                }
                let mut state = crate::processing::rs274::state().await;
                match key {
                    30 => state.set_max_rpm(*value),
                    31 => state.min_rpm = *value,
                    _ => {
                        state.laser_mode = !value.is_zero();
                        hwa::controllers::set_spindle_mode(!state.laser_mode);
                    }
                }
                state.dirty = true;
                drop(state);
                self.store_offsets().await;
                Ok(CodeExecutionSuccess::OK)
            }
            // The change of the tools
            #[cfg(feature = "dialect-rs274ngc")]
            GrblCmd::Set(key @ 341..=344, Some(value)) => {
                crate::processing::rs274::state()
                    .await
                    .set_change_setting(*key, *value)
                    .map_err(CodeExecutionFailure::Grbl)?;
                self.store_offsets().await;
                Ok(CodeExecutionSuccess::OK)
            }
            #[cfg(feature = "dialect-rs274ngc")]
            GrblCmd::Set(key @ (10 | 13), Some(value)) => {
                let before = report_options();
                let options = match (key, value.to_i32()) {
                    (13, Some(0)) => before & !REPORT_INCHES,
                    (13, Some(1)) => before | REPORT_INCHES,
                    (10, Some(mask @ 0..=3)) => (before & REPORT_INCHES) | mask as u8,
                    _ => return Err(CodeExecutionFailure::Grbl(error::UNSUPPORTED_COMMAND)),
                };
                set_report_options(Some(options));
                crate::processing::rs274::state().await.dirty = true;
                self.store_offsets().await;
                Ok(CodeExecutionSuccess::OK)
            }
            #[cfg(feature = "dialect-rs274ngc")]
            GrblCmd::StartupLines => {
                for n in 0..2 {
                    let line = crate::processing::rs274::state().await.startup[n].clone();
                    let line = LineBuf::<{ StartupLine::CAPACITY + 5 }>::from_fmt(format_args!("$N{}={}\n", n, line.as_str()));
                    self.write(channel, line.as_str()).await;
                }
                Ok(CodeExecutionSuccess::OK)
            }
            GrblCmd::Set(key, Some(value)) => self.set_grbl_setting(*key, *value).map(|_| CodeExecutionSuccess::OK),
            #[cfg(feature = "dialect-rs274ngc")]
            GrblCmd::ParserState if crate::processing::rs274::enabled(channel) => {
                use core::fmt::Write;
                let mut line = LineBuf::<CNC_STATE_CAPACITY>::new();
                {
                    let state = crate::processing::rs274::state().await;
                    line.push_str("[GC:");
                    let _ = state.write_modes(&mut line);
                    let feed = state.feed().unwrap_or(math::ZERO);
                    let _ = write!(line, " F{} S{}]\n", feed.round().int(), state.spindle().1.round().int());
                }
                self.write(channel, line.as_str()).await;
                Ok(CodeExecutionSuccess::OK)
            }
            GrblCmd::ParserState => {
                self.write(channel, self.grbl_parser_state().as_str()).await;
                Ok(CodeExecutionSuccess::OK)
            }
            #[cfg(feature = "dialect-rs274ngc")]
            GrblCmd::Offsets if crate::processing::rs274::enabled(channel) => {
                use crate::processing::rs274::{WCS_COUNT, WCS_NAMED, state};
                const NAMED: [&str; WCS_NAMED] = ["G54", "G55", "G56", "G57", "G58", "G59", "G59.1", "G59.2", "G59.3"];
                for k in 0..WCS_COUNT + 4 {
                    let (v, turn) = {
                        let state = state().await;
                        match k.checked_sub(WCS_COUNT) {
                            None => (state.offset(k), state.turn(k)),
                            Some(0) => (state.stored_positions().0, math::ZERO),
                            Some(1) => (state.stored_positions().1, math::ZERO),
                            Some(2) => (state.g92(), math::ZERO),
                            Some(_) => (state.tool_length(), math::ZERO),
                        }
                    };
                    let mut name = LineBuf::<12>::new();
                    match (NAMED.get(k), k.checked_sub(WCS_COUNT)) {
                        (Some(named), _) => name.push_str(named),
                        (None, Some(k)) => name.push_str(["G28", "G30", "G92", "TLO"].get(k).copied().unwrap_or("")),
                        // The additional ones, only those in use
                        (None, None) if turn.is_zero() && (0..9).all(|n| coordinate(&v, n) == 0.0) => continue,
                        (None, None) => {
                            name.push_str("G54.1 P");
                            name.push_u32((k + 1 - WCS_NAMED) as u32);
                        }
                    }
                    let mut line = LineBuf::<OFFSET_LINE_CAPACITY>::new();
                    line.push_str("[");
                    line.push_str(name.as_str());
                    line.push_str(":");
                    match k == WCS_COUNT + 3 {
                        true => line.push_fixed3(reported(coordinate(&v, 2))),
                        false => push_xyz(&mut line, &v),
                    }
                    line.push_str("]\n");
                    self.write(channel, line.as_str()).await;
                    if !turn.is_zero() {
                        // GRBL has nothing for it: a message
                        let mut line = LineBuf::<OFFSET_LINE_CAPACITY>::new();
                        line.push_str("[MSG:");
                        line.push_str(name.as_str());
                        line.push_str(" turned ");
                        line.push_fixed3(turn.to_f64() as f32);
                        line.push_str(" degrees]\n");
                        self.write(channel, line.as_str()).await;
                    }
                }
                let line = self.probed_line().await;
                self.write(channel, line.as_str()).await;
                Ok(CodeExecutionSuccess::OK)
            }
            GrblCmd::Offsets => {
                self.write(channel, OFFSETS).await;
                Ok(CodeExecutionSuccess::OK)
            }
            GrblCmd::Home => Err(CodeExecutionFailure::Grbl(error::HOMING_DISABLED)),
            _ => Err(CodeExecutionFailure::Grbl(error::UNSUPPORTED_COMMAND)),
        }
    }

    /// `[PRB:<x>,<y>,<z>:<found>]`: where the last probing ended
    #[cfg(feature = "dialect-rs274ngc")]
    pub(crate) async fn probed_line(&self) -> LineBuf<OFFSET_LINE_CAPACITY> {
        let (at, found) = crate::processing::rs274::state().await.probed();
        let mut line = LineBuf::<OFFSET_LINE_CAPACITY>::new();
        line.push_str("[PRB:");
        push_xyz(&mut line, &at);
        line.push_str(if found { ":1]\n" } else { ":0]\n" });
        line
    }

    /// The value of a setting, `None` when printhor has no equivalent of it (not listed by `$$`)
    fn grbl_setting(&self, key: u16) -> Option<Setting> {
        let flag = |on: bool| Some(Setting::Integer(on as i32));
        match key {
            // How long the motors stay on at rest (ms)
            #[cfg(feature = "with-motion")]
            1 => Some(Setting::Integer(
                i32::try_from(crate::tasks::task_stepper::STEPPER_INACTIVITY_TIMEOUT.as_millis()).unwrap_or(i32::MAX),
            )),
            // The DIR signals inverted (`INVERT_<axis>_DIR`)
            #[cfg(feature = "with-motion")]
            3 => Some(Setting::Integer(axes_mask(<hwa::Contract as HwiContract>::STEPPER_DIR_INVERTED))),
            // The end-stop signals inverted (`<axis>_ENDSTOP_INVERTED`): `1` all, `0` none, as
            // GRBL, and the mask of the inverted ones when only some are (as grblHAL)
            #[cfg(all(feature = "with-motion", feature = "with-endstops"))]
            5 => {
                const INVERTED: i32 = axes_mask(<hwa::Contract as HwiContract>::ENDSTOP_INVERTED);
                const ALL: i32 = axes_mask(CoordSel::all());
                Some(Setting::Integer(if INVERTED == ALL && ALL != 0 { 1 } else { INVERTED }))
            }
            // The probe input inverted: the one of the Z end-stop
            #[cfg(all(feature = "dialect-rs274ngc", feature = "with-homing", feature = "with-z-axis"))]
            6 => flag(<hwa::Contract as HwiContract>::ENDSTOP_INVERTED.contains(CoordSel::Z)),
            // How far an arc goes from its curve (mm, `ARC_CHORD_TOLERANCE_STEPS`)
            #[cfg(feature = "with-arcs")]
            12 => Some(Setting::Number(self.motion_planner.chord_tolerance())),
            // The reports: the machine position, in millimeters
            #[cfg(feature = "dialect-rs274ngc")]
            10 => Some(Setting::Integer((report_options() & !REPORT_INCHES).into())),
            #[cfg(feature = "dialect-rs274ngc")]
            13 => flag(report_options() & REPORT_INCHES != 0),
            #[cfg(not(feature = "dialect-rs274ngc"))]
            10 => flag(true),
            #[cfg(not(feature = "dialect-rs274ngc"))]
            13 => flag(false),
            // The soft limits (`M211`)
            #[cfg(feature = "with-motion")]
            20 => flag(self.motion_planner.motion_status().soft_endstops()),
            // The hard limits (see `tasks::task_limits`): of the CNC dialect
            #[cfg(all(feature = "dialect-rs274ngc", feature = "with-homing"))]
            21 => flag(crate::processing::rs274::hard_limits()),
            #[cfg(not(all(feature = "dialect-rs274ngc", feature = "with-homing")))]
            21 => flag(false),
            22 => flag(cfg!(feature = "with-homing")),
            // The axes homed towards their minimum (GRBL homes towards the maximum by default)
            #[cfg(all(feature = "with-motion", feature = "with-homing"))]
            23 => {
                const TO_MIN: i32 = axes_mask(CoordSel::all()) & !axes_mask(<hwa::Contract as HwiContract>::HOMING_TO_MAX);
                Some(Setting::Integer(TO_MIN))
            }
            // The speeds of the homing (mm/min), of the first axis: the slow approach and the fast one
            #[cfg(all(feature = "with-motion", feature = "with-homing"))]
            24 | 25 => {
                let axis = AXES.first()?.0;
                let spm = self.motion_planner.motion_config().get_steps_per_space_unit_as_vector();
                Some(Setting::Number(hwa::drivers::motion_driver::homing_speed(axis, &spm, key == 25) * Real::from_lit(60, 0)))
            }
            // Its end-stops are read at every step, without a debounce, and the axes stay at them
            #[cfg(all(feature = "with-motion", feature = "with-homing"))]
            26 | 27 => Some(Setting::Integer(0)),
            // The `S` of `M3`/`M4` goes from 0 to 255 (as Marlin), the laser mode of GRBL is how
            // printhor drives the laser/spindle (off during the rapids, `M4` dynamic)
            #[cfg(feature = "with-laser-or-spindle")]
            30 => Some(Setting::Number(Real::from_lit(255, 0))),
            #[cfg(feature = "with-laser-or-spindle")]
            31 => Some(Setting::Number(math::ZERO)),
            32 => flag(cfg!(feature = "with-laser-or-spindle")),
            #[cfg(feature = "with-motion")]
            100..=135 => {
                let index = key % 10;
                let axis = AXES.iter().find(|(_, n)| *n == index)?.0;
                let cfg = self.motion_planner.motion_config();
                let value = match key / 10 {
                    // Steps per unit (`M92`)
                    10 => cfg.get_steps_per_space_unit_as_vector(),
                    // Max rate (`M203`, per minute)
                    11 => cfg.get_max_speed() * Real::from_lit(60, 0),
                    // Max acceleration (`M201`)
                    12 => cfg.get_max_accel(),
                    // Max travel: the size of the machine
                    _ => cfg.get_machine_bounds(),
                };
                Some(Setting::Number(value.get_coord(axis).unwrap_or(math::ZERO)))
            }
            _ => None,
        }
    }

    /// Changes a setting (`$<key>=<value>`). The ones fixed by the build accept their own value
    fn set_grbl_setting(&self, key: u16, value: Real) -> Result<(), CodeExecutionFailure> {
        let current = self.grbl_setting(key).ok_or(CodeExecutionFailure::Grbl(error::UNSUPPORTED_COMMAND))?;
        #[cfg(feature = "with-motion")]
        match key {
            20 => {
                self.motion_planner.motion_status().set_soft_endstops(!value.is_zero());
                return Ok(());
            }
            100..=135 => {
                if !value.is_defined_positive() {
                    return Err(CodeExecutionFailure::Grbl(error::NEGATIVE_VALUE));
                }
                let axis = AXES
                    .iter()
                    .find(|(_, n)| *n == key % 10)
                    .ok_or(CodeExecutionFailure::Grbl(error::UNSUPPORTED_COMMAND))?
                    .0;
                let cfg = self.motion_planner.motion_config();
                let mut v = hwa::math::TVector::<Real>::new();
                match key / 10 {
                    10 => {
                        v.set_coord(axis, Some(value));
                        cfg.update_steps_per_space_unit(&v);
                    }
                    11 => {
                        v.set_coord(axis, Some(value / Real::from_lit(60, 0)));
                        cfg.update_max_speed(&v);
                    }
                    12 => {
                        v.set_coord(axis, Some(value));
                        cfg.update_max_accel(&v);
                    }
                    _ => {
                        let before = cfg.get_machine_bounds();
                        cfg.set_world_size(before.with_coord(axis, Some(value)));
                        self.travel_changed(&before);
                    }
                }
                return Ok(());
            }
            _ => {}
        }
        match current.is(value) {
            true => Ok(()),
            false => Err(CodeExecutionFailure::Grbl(error::UNSUPPORTED_COMMAND)),
        }
    }

    /// After a change of the travel, the size of the machine, from `before` (`$130`..., `M501`,
    /// see `settings_store`, and `M502`): the soft end-stops follow it at once, but an axis homed
    /// towards its maximum whose travel changed is homed again before any move, as its position
    /// after the homing is the end of its travel (see `MotionConfig::get_native_endstop_position`)
    #[cfg(feature = "with-motion")]
    pub(crate) fn travel_changed(&self, before: &hwa::math::TVector<Real>) {
        let travel = self.motion_planner.motion_config().get_machine_bounds();
        let status = self.motion_planner.motion_status();
        let homed = status.homed_axes();
        let stale = homed
            .intersection(hwa::controllers::HomingPlan::homed_to_max())
            .iter()
            .filter(|coord| before.get_coord(*coord) != travel.get_coord(*coord))
            .fold(CoordSel::empty(), |axes, coord| axes.union(coord));
        if !stale.is_empty() {
            status.set_homed_axes(homed.difference(stale));
            status.set_position_unknown();
        }
    }

    /// The parser state (`$G`): printhor has a single coordinate system and works in millimeters
    fn grbl_parser_state(&self) -> LineBuf<PARSER_STATE_CAPACITY> {
        let mut line = LineBuf::<PARSER_STATE_CAPACITY>::new();
        line.push_str("[GC:G0 G54 ");
        #[cfg(feature = "with-motion")]
        {
            let status = self.motion_planner.motion_status();
            line.push_str(match status.get_plane() {
                hwa::controllers::Plane::XY => "G17",
                hwa::controllers::Plane::ZX => "G18",
                hwa::controllers::Plane::YZ => "G19",
            });
            line.push_str(match status.is_absolute_positioning() {
                true => " G21 G90",
                false => " G21 G91",
            });
        }
        #[cfg(not(feature = "with-motion"))]
        line.push_str("G17 G21 G90");
        line.push_str(match CUTTER.load(Ordering::Relaxed) {
            3 => " G94 M3",
            4 => " G94 M4",
            _ => " G94 M5",
        });
        line.push_str(match COOLANT.load(Ordering::Relaxed) {
            0b01 => " M7",
            0b10 => " M8",
            0b11 => " M7 M8",
            _ => " M9",
        });
        line.push_str(" T0 F");
        line.push_u32(self.grbl_feed_rate());
        line.push_str(" S");
        line.push_u32(SPINDLE_SPEED.load(Ordering::Relaxed) as u32);
        line.push_str("]\n");
        line
    }

    /// The modal feed rate (units per minute)
    fn grbl_feed_rate(&self) -> u32 {
        #[cfg(feature = "with-motion")]
        if let Some(f) = self.motion_planner.motion_status().get_feed_rate() {
            return (f * Real::from_lit(60, 0)).round().to_i32().unwrap_or(0).max(0) as u32;
        }
        0
    }

    /// A GRBL real-time command but the status query (`?`), at once and never answered:
    ///
    /// - `!` (feed hold): the motion slows down to a standstill along its path and waits there
    ///   (see `motion::feed_hold`), the queued commands with it; idle, the next move does not
    ///   start. The status report gives `Hold:1` while it slows down, `Hold:0` once still. Ignored
    ///   in an alarm and a homing
    /// - `~` (cycle start): out of the feed hold, the motion goes on from where it stood (the
    ///   laser/spindle the spindle stop turned off back on first). Ignored without a hold
    /// - `0x9E` (spindle stop): only in a hold (the feed hold, or a paused job), as GRBL: the
    ///   laser/spindle off, back as it was with the next one, the cycle start or once the job
    ///   resumes. Ignored in any other state
    /// - `0xA0` (flood) and `0xA1` (mist): the coolant toggled at once, idle, running or in a hold,
    ///   as GRBL (the parser state, `$G`, follows). Ignored in an alarm, a homing or a jog
    /// - `0x18` (soft reset, Ctrl-X): the motion stops and its queue is discarded, the laser/spindle and
    ///   the coolant off, the modes as at the start, and the greeting of GRBL. The position is kept (the
    ///   steps done are counted, unlike GRBL's alarm). With a job printing it halts (the alarm), so
    ///   that the job ends too
    /// - `0x85` (jog cancel): a jog slows down to a standstill, and the ones queued are discarded
    /// - `0x90` to `0x9D`: the feed, rapid and laser/spindle overrides (see `motion::overrides`)
    /// - `0x84` (safety door): with the RS274NGC dialect, see `tasks::task_door`
    /// - `0x88` (optional stop): with the RS274NGC dialect, whether `M1` stops, as grblHAL
    /// - the others: ignored, so that they do not break the line they fall in
    pub(crate) async fn grbl_real_time(&self, channel: CommChannel, byte: u8) {
        if byte == 0x18 {
            self.soft_reset().await;
            #[cfg(feature = "dialect-rs274ngc")]
            crate::processing::rs274::ask(channel, None);
            #[cfg(grbl_replies)]
            self.write(channel, GREETING).await;
            let _ = channel;
            return;
        }
        #[cfg(feature = "dialect-rs274ngc")]
        if byte == 0x88 {
            self.toggle_switch(channel, 'o').await;
            return;
        }
        #[cfg(feature = "with-motion")]
        {
            use hwa::controllers::{CutterState, Switch, ToolActions};
            let driver = &hwa::controllers::motion_control::STEP_DRIVER;
            let flags = self.event_bus.get_status().await;
            let feed_hold = crate::motion::feed_hold::requested();
            if crate::motion::overrides::real_time(byte) {
                driver.power_override_changed();
                return;
            }
            // With the door open only what it lets: its own cycle start
            #[cfg(feature = "dialect-rs274ngc")]
            {
                use crate::tasks::task_door;
                if byte == 0x84 {
                    task_door::request();
                    return;
                }
                if task_door::state().is_some() {
                    if byte == b'~' {
                        task_door::cycle_start();
                    }
                    return;
                }
            }
            match byte {
                b'!' if !flags.intersects(EventFlags::SYS_ALARM | EventFlags::HOMING) => {
                    crate::motion::feed_hold::request(true);
                    return;
                }
                b'~' if feed_hold => {
                    restart_spindle();
                    crate::motion::feed_hold::request(false);
                    return;
                }
                0x9E if feed_hold || flags.contains(EventFlags::JOB_PAUSED) => {
                    if restart_spindle() {
                        return;
                    }
                    let power = match driver.applied_tools().cutter {
                        Some(CutterState::Clockwise(power)) => (2 << 12) | power,
                        Some(CutterState::CounterClockwise(power)) => (3 << 12) | power,
                        _ => return,
                    };
                    SPINDLE_STOPPED.store(power, Ordering::Relaxed);
                    driver.apply_tools_now(&ToolActions {
                        cutter: Some(CutterState::Off),
                        ..ToolActions::NONE
                    });
                    return;
                }
                0x85 => {
                    let moving = flags.contains(EventFlags::MOVING) || !flags.contains(EventFlags::MOV_QUEUE_EMPTY);
                    if moving && jogging() && !flags.contains(EventFlags::SYS_ALARM) {
                        self.cancel_jog().await;
                    }
                    return;
                }
                0xA0 | 0xA1 => {
                    let moving = flags.contains(EventFlags::MOVING) || !flags.contains(EventFlags::MOV_QUEUE_EMPTY);
                    if flags.intersects(EventFlags::SYS_ALARM | EventFlags::HOMING)
                        || (moving && JOGGING.load(Ordering::Relaxed))
                    {
                        return;
                    }
                    // Toggled from the parser state, as GRBL does
                    let flood = byte == 0xA0;
                    let bit = if flood { 0b10 } else { 0b01 };
                    let coolant = COOLANT.load(Ordering::Relaxed) ^ bit;
                    COOLANT.store(coolant, Ordering::Relaxed);
                    let switch = Some(Switch::from_bool(coolant & bit != 0));
                    driver.apply_tools_now(&if flood {
                        ToolActions { coolant_flood: switch, ..ToolActions::NONE }
                    } else {
                        ToolActions { coolant_mist: switch, ..ToolActions::NONE }
                    });
                    return;
                }
                _ => {}
            }
        }
        hwa::debug!("[GRBL] Real-time command {} ignored", byte);
    }

    /// The switches of a control panel, as grblHAL's: `b` the block delete (whether the lines that
    /// begin with `/` are skipped), `o` the optional stop (whether `M1` stops). Both on at the start
    #[cfg(feature = "dialect-rs274ngc")]
    async fn toggle_switch(&self, channel: CommChannel, which: char) {
        use crate::processing::rs274;
        let msg = if which == 'b' {
            let on = !rs274::BLOCK_DELETE.load(Ordering::Acquire);
            rs274::BLOCK_DELETE.store(on, Ordering::Release);
            if on { "[MSG:Block delete on]\n" } else { "[MSG:Block delete off]\n" }
        } else {
            let mut state = rs274::state().await;
            state.optional_stop = !state.optional_stop;
            if state.optional_stop { "[MSG:Optional stop on]\n" } else { "[MSG:Optional stop off]\n" }
        };
        self.write(channel, msg).await;
    }

    /// The soft reset (Ctrl-X, see [Self::grbl_real_time]), but its greeting
    pub(crate) async fn soft_reset(&self) {
        #[cfg(feature = "with-motion")]
        {
            let flags = self.event_bus.get_status().await;
            if flags.intersects(EventFlags::JOB_PRINTING | EventFlags::HOMING) {
                self.emergency_stop(crate::processing::HaltReason::EmergencyStop).await;
            } else if !flags.contains(EventFlags::SYS_ALARM) {
                self.quick_stop().await;
            }
            self.motion_planner.motion_status().set_absolute_positioning(true);
            self.motion_planner.motion_status().set_plane(hwa::controllers::Plane::XY);
            crate::motion::overrides::reset();
        }
        #[cfg(feature = "dialect-rs274ngc")]
        {
            SLEEPING.store(false, Ordering::Release);
            CHECKING.store(false, Ordering::Release);
            let mut state = crate::processing::rs274::state().await;
            state.check_end();
            state.restart();
            drop(state);
            STARTUP.signal(());
        }
    }

    /// Why a command is refused by the check mode or the sleep, if it is (a GRBL error code)
    #[cfg(feature = "dialect-rs274ngc")]
    pub(crate) fn grbl_refusal(&self, value: &GCodeValue) -> Option<u8> {
        let harmless = match value {
            GCodeValue::GRBLCmd(cmd) => !cmd.acts(),
            _ => Self::allowed_while_halted(value),
        };
        if SLEEPING.load(Ordering::Acquire) && !(harmless && !matches!(value, GCodeValue::GRBLCmd(GrblCmd::Check))) {
            return Some(error::LOCKED);
        }
        (checking() && !harmless && !matches!(value, GCodeValue::Block(_))).then_some(error::NOT_IDLE)
    }

    /// The `$` commands that change the state of the whole machine: `$C`, `$N<n>=`, `$SLP` and `$RST=`, only
    /// while nothing runs. `None`: any other command
    #[cfg(feature = "dialect-rs274ngc")]
    #[inline(never)]
    pub(crate) async fn execute_grbl_mode(&mut self, channel: CommChannel, gc: &GCodeCmd) -> Option<CodeExecutionResult> {
        use crate::processing::rs274;
        let GCodeValue::GRBLCmd(cmd) = &gc.value else {
            return None;
        };
        if let GrblCmd::Switch(which) = cmd {
            self.toggle_switch(channel, *which).await;
            return Some(Ok(CodeExecutionSuccess::OK));
        }
        let in_alarm = match cmd {
            GrblCmd::Check | GrblCmd::SetStartupLine(_, Some(_)) | GrblCmd::SetInfo(_) => false,
            GrblCmd::Sleep(3) | GrblCmd::Restore(_, Some(_)) => true,
            _ => return None,
        };
        let flags = self.event_bus.get_status().await;
        if flags.intersects(EventFlags::MOVING | EventFlags::HOMING | EventFlags::JOB_PRINTING | EventFlags::JOB_PAUSED)
            || !flags.contains(EventFlags::MOV_QUEUE_EMPTY)
            || (flags.contains(EventFlags::SYS_ALARM) && !in_alarm)
        {
            return Some(Err(CodeExecutionFailure::Grbl(error::NOT_IDLE)));
        }
        let run = |value| GCodeCmd::new(gc.order_num, gc.line_tag, value);
        match cmd {
            GrblCmd::Check if checking() => {
                self.soft_reset().await;
                self.write(channel, "[MSG:Disabled]\n").await;
            }
            GrblCmd::Check => {
                let position = self.motion_planner.motion_status().get_last_planned_position();
                rs274::state().await.check_begin(position.is_set.then_some(position.world_pos));
                CHECKING.store(true, Ordering::Release);
                self.write(channel, "[MSG:Enabled]\n").await;
            }
            GrblCmd::SetStartupLine(n, Some(line)) => {
                if line.too_long() {
                    return Some(Err(CodeExecutionFailure::Grbl(error::LINE_TOO_LONG)));
                }
                let mut state = rs274::state().await;
                let checked = line.block().ok_or(rs274::error::UNSUPPORTED).and_then(|b| state.check(&b));
                if let Err(code) = checked {
                    return Some(Err(CodeExecutionFailure::Grbl(code)));
                }
                if let Some(slot) = state.startup.get_mut(usize::from(*n)) {
                    *slot = line.clone();
                }
                state.dirty = true;
                drop(state);
                self.store_offsets().await;
            }
            GrblCmd::SetInfo(text) => {
                if text.too_long() {
                    return Some(Err(CodeExecutionFailure::Grbl(error::LINE_TOO_LONG)));
                }
                {
                    let mut state = rs274::state().await;
                    state.info = text.clone();
                    state.dirty = true;
                }
                self.store_offsets().await;
            }
            GrblCmd::Sleep(_) => {
                self.write(channel, "[MSG:Sleeping]\n").await;
                self.cutter_off_now().await;
                self.shutdown_heaters().await;
                if let Err(e) = self.dispatch(channel, &run(GCodeValue::M84), true).await {
                    return Some(Err(e));
                }
                SLEEPING.store(true, Ordering::Release);
            }
            GrblCmd::Restore(_, Some(what)) => {
                if *what != '#' {
                    let restored = self.dispatch(channel, &run(GCodeValue::M502), true).await;
                    #[cfg(feature = "with-eeprom")]
                    let restored = match restored {
                        Ok(_) => self.dispatch(channel, &run(GCodeValue::M500), true).await,
                        Err(e) => Err(e),
                    };
                    if let Err(e) = restored {
                        return Some(Err(e));
                    }
                }
                rs274::state().await.restore(*what != '#', *what != '$', *what == '*');
                self.store_offsets().await;
                self.write(channel, "[MSG:Restoring defaults]\n").await;
            }
            _ => {}
        }
        Some(Ok(CodeExecutionSuccess::OK))
    }

    /// Runs the startup lines, each one answered as GRBL does (`>G54G20:ok`)
    #[cfg(feature = "dialect-rs274ngc")]
    #[inline(never)]
    pub(crate) async fn run_startup_lines(&mut self) {
        for n in 0..2 {
            let line = crate::processing::rs274::state().await.startup[n].clone();
            if line.as_str().is_empty() || self.event_bus.has_flags(EventFlags::SYS_ALARM).await {
                continue;
            }
            let result = match line.block() {
                Some(block) => {
                    let gc = GCodeCmd::new(0, None, GCodeValue::Block(block));
                    self.execute(CommChannel::Sink, &gc, true).await
                }
                None => Err(CodeExecutionFailure::ERR),
            };
            let mut answer = LineBuf::<{ StartupLine::CAPACITY + 12 }>::new();
            answer.push_str(">");
            answer.push_str(line.as_str());
            match result {
                Ok(_) => answer.push_str(":ok\n"),
                Err(e) => {
                    let code = error_code(&e);
                    answer.push_str(":error:");
                    answer.push_u32(code.into());
                    answer.push_str("\n");
                }
            }
            self.write_all(answer.as_str()).await;
        }
    }

    /// A jog slows down along its path to a standstill, then the rest is discarded
    #[cfg(feature = "with-motion")]
    pub(crate) async fn cancel_jog(&self) {
        crate::motion::feed_hold::request(true);
        let _ = embassy_time::with_timeout(embassy_time::Duration::from_secs(2), async {
            while feed_hold(self.event_bus.has_flags(EventFlags::MOVING).await) == Some(false) {
                embassy_time::Timer::after_millis(5).await;
            }
        })
        .await;
        self.stop_motion(false).await;
    }

    /// Answers the status query (`?`), without `ok`: the state (`Alarm`, `Home`, `Door:<n>`, `Hold:1` while the
    /// feed hold slows the motion down, `Hold:0` once it stands still or with a paused job, `Jog` or
    /// `Run` while it moves, `Idle`), the position of the motion axes X, Y and
    /// Z (`MPos`, the one the G-code uses: printhor has no work offsets), the modal feed rate and
    /// the speed of the laser/spindle (`FS`), the inputs active (`Pn`: the end-stops and the control
    /// ones, see `tasks::task_inputs`), the overrides (`Ov`) and what is on (`A`: `S`/`C` the laser/spindle, `F`, `M` the coolants)
    pub(crate) async fn grbl_status(&self, channel: CommChannel) {
        let flags = self.event_bus.get_status().await;
        let moving = flags.contains(EventFlags::MOVING) || !flags.contains(EventFlags::MOV_QUEUE_EMPTY);
        let state = if flags.contains(EventFlags::SYS_ALARM) {
            "<Alarm"
        } else if flags.contains(EventFlags::HOMING) {
            "<Home"
        } else if let Some(still) = feed_hold(moving) {
            match still {
                true => "<Hold:0",
                false => "<Hold:1",
            }
        } else if flags.contains(EventFlags::JOB_PAUSED) {
            "<Hold:0"
        } else if moving && JOGGING.load(Ordering::Relaxed) {
            "<Jog"
        } else if moving {
            "<Run"
        } else {
            JOGGING.store(false, Ordering::Relaxed);
            "<Idle"
        };
        #[cfg(feature = "dialect-rs274ngc")]
        let door = crate::tasks::task_door::state();
        #[cfg(feature = "dialect-rs274ngc")]
        let state = match door {
            Some(door) if !flags.contains(EventFlags::SYS_ALARM) => door.report(),
            _ => state,
        };
        #[cfg(feature = "dialect-rs274ngc")]
        let state = match state {
            "<Idle" if SLEEPING.load(Ordering::Acquire) => "<Sleep",
            "<Idle" if checking() => "<Check",
            _ => state,
        };
        // The work position instead of the machine one (`$10`)
        #[cfg(feature = "dialect-rs274ngc")]
        let wpos = report_options() & 1 == 0;
        #[cfg(not(feature = "dialect-rs274ngc"))]
        let wpos = false;
        let mut line = LineBuf::<STATUS_CAPACITY>::new();
        line.push_str(state);
        line.push_str(if wpos { "|WPos:" } else { "|MPos:" });
        #[cfg(feature = "with-motion")]
        let position = self.motion_planner.motion_status().get_live_position().world_pos;
        #[cfg(feature = "dialect-rs274ngc")]
        let work_offset = match crate::processing::rs274::enabled(channel) {
            true => Some(crate::processing::rs274::state().await.offset_at(&position)),
            false => None,
        };
        #[allow(unused_variables)]
        for (k, axis) in [0u16, 1, 2].into_iter().enumerate() {
            #[cfg(feature = "with-motion")]
            let value = AXES
                .iter()
                .find(|(_, n)| *n == axis)
                .and_then(|(coord, _)| position.get_coord(*coord))
                .unwrap_or(math::ZERO);
            #[cfg(not(feature = "with-motion"))]
            let value = math::ZERO;
            #[cfg(feature = "dialect-rs274ngc")]
            let value = match (&work_offset, wpos) {
                (Some(offset), true) => {
                    value - AXES.iter().find(|(_, n)| *n == axis).and_then(|(c, _)| offset.get_coord(*c)).unwrap_or(math::ZERO)
                }
                _ => value,
            };
            if k > 0 {
                line.push_str(",");
            }
            line.push_fixed3(reported(value.to_f64() as f32));
        }
        #[cfg(feature = "dialect-rs274ngc")]
        if report_options() & 0b10 != 0 {
            let used = u32::from(self.motion_planner.num_queued().await);
            line.push_str("|Bf:");
            line.push_u32(u32::from(<hwa::Contract as HwiContract>::SEGMENT_QUEUE_SIZE).saturating_sub(used));
            line.push_str(",");
            line.push_u32(RX_BUFFER);
        }
        #[cfg(feature = "dialect-rs274ngc")]
        match self.motion_planner.line_executing().await {
            0 => {}
            n => {
                line.push_str("|Ln:");
                line.push_u32(n);
            }
        }
        #[allow(unused_mut)]
        let mut feed_speed = (self.grbl_feed_rate(), match CUTTER.load(Ordering::Relaxed) {
            5 => 0,
            _ => SPINDLE_SPEED.load(Ordering::Relaxed) as u32,
        });
        #[cfg(feature = "with-spindle-vfd")]
        let mut highest = 0;
        #[cfg(feature = "dialect-rs274ngc")]
        if work_offset.is_some() {
            let state = crate::processing::rs274::state().await;
            let integer = |v: Real| v.round().to_i32().unwrap_or(0).max(0) as u32;
            let (spindle, speed) = state.spindle();
            feed_speed = (integer(state.feed().unwrap_or(math::ZERO)), if spindle == 5 { 0 } else { integer(speed) });
            #[cfg(feature = "with-spindle-vfd")]
            {
                highest = integer(state.max_rpm());
            }
        }
        feed_speed.0 = reported(feed_speed.0 as f32) as u32;
        #[cfg(feature = "with-motion")]
        let overrides = crate::motion::overrides::get();
        #[cfg(feature = "with-motion")]
        {
            feed_speed.1 = feed_speed.1.saturating_mul(overrides.2.into()) / 100;
        }
        // The one the inverter measures
        #[cfg(feature = "with-spindle-vfd")]
        if hwa::controllers::spindle_mode() && highest > 0 {
            feed_speed.1 = u32::from(crate::tasks::task_vfd::output()) * highest / 1000;
        }
        line.push_str("|FS:");
        line.push_u32(feed_speed.0);
        line.push_str(",");
        line.push_u32(feed_speed.1);
        // In every report: the hosts keep the last one, and a report lost costs nothing
        #[cfg(feature = "dialect-rs274ngc")]
        if let Some(offset) = work_offset {
            line.push_str("|WCO:");
            push_xyz(&mut line, &offset);
        }
        #[cfg(any(all(feature = "with-motion", feature = "with-endstops"), feature = "dialect-rs274ngc"))]
        {
            let mut pins = LineBuf::<8>::new();
            #[cfg(feature = "with-endstops")]
            for (coord, axis) in AXES.iter().filter(|(_, n)| *n < 3) {
                if self.motion_planner.step_actuator().end_stop_triggered(*coord) {
                    pins.push_str(["X", "Y", "Z"].get(*axis as usize).copied().unwrap_or(""));
                }
            }
            #[cfg(feature = "dialect-rs274ngc")]
            crate::tasks::task_inputs::letters().for_each(|letter| pins.push_str(letter));
            if !pins.as_str().is_empty() {
                line.push_str("|Pn:");
                line.push_str(pins.as_str());
            }
        }
        // In every report too. A host takes a report with `Ov` but no `A` as everything off
        #[cfg(feature = "with-motion")]
        {
            for (k, percent) in [overrides.0, overrides.1, overrides.2].into_iter().enumerate() {
                line.push_str(if k == 0 { "|Ov:" } else { "," });
                line.push_u32(percent.into());
            }
            let tools = hwa::controllers::motion_control::STEP_DRIVER.applied_tools();
            let is_on = |s: Option<hwa::controllers::Switch>| s.is_some_and(|s| s.is_on());
            let on = [
                (tools.cutter.is_some_and(|c| c.is_on()), if CUTTER.load(Ordering::Relaxed) == 4 { "C" } else { "S" }),
                (is_on(tools.coolant_flood), "F"),
                (is_on(tools.coolant_mist), "M"),
            ];
            if on.iter().any(|(on, _)| *on) {
                line.push_str("|A:");
                for (_, letter) in on.iter().filter(|(on, _)| *on) {
                    line.push_str(letter);
                }
            }
        }
        line.push_str(">\n");
        self.write(channel, line.as_str()).await;
    }
}

/// The replies in the order of the commands (`cfg(grbl_replies)`): a GRBL host pairs each `ok` or
/// `error:<code>` with its oldest command not answered yet. The answer of a deferred
/// command (a dwell, a homing, a heating, a move waiting for a slot of the full queue: written by
/// `task_defer` once done) would otherwise come after the answers of the lines run meanwhile.
///
/// The lines go on being read and run as with the Marlin protocol (a stop, a status report, act at
/// once): only their answers wait, held here in order behind the deferred answers due before them,
/// and go out once those are written. The other lines (the status reports, the `[MSG:...]` and
/// the data of a command) are written at once, and so is the data of an answer held (the ` T:...`
/// of the `ok T:...` of `M105`, as Marlin's auto-reports). Beyond [CAPACITY] answers held, the
/// command that writes one waits for the deferred answers.
///
/// The deferred commands are counted when the control task sees their result (`deferred`), and
/// their answers when `task_defer` writes them (`answer_deferred`): an answer counted first (the
/// command was done before its result was seen) is the answer of the deferred command being
/// reported. A halted machine (the alarm) may never answer them (a heating wait): `release` lets
/// the answers held go out. The answers it gave up may come all the same, late (the moves stopped
/// complete theirs): written, but not counted again. Counted twice, every deferred command after
/// them would be taken as already answered, and nothing held behind it
#[cfg(grbl_replies)]
pub(crate) mod replies {
    use crate::hwa;
    use crate::processing::{GCodeMultiplexedInputStream, GCodeProcessor, LineBuf};
    use core::cell::RefCell;
    use embassy_sync::blocking_mutex::Mutex;
    use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
    use embassy_sync::signal::Signal;
    use hwa::CommChannel;

    /// The answers held at most per channel (a GRBL host keeps at most 127 bytes in flight: a few
    /// lines)
    const CAPACITY: usize = 16;

    /// An answer held: written once `after` deferred answers were written
    #[derive(Clone, Copy)]
    struct Held {
        after: u8,
        /// 0: `ok`, otherwise `error:<code>`
        code: u8,
    }

    struct Replies {
        /// The deferred commands reported and their answers written so far (wrapping)
        deferred: u8,
        answered: u8,
        /// The order number of the last deferred command reported
        last_deferred: u32,
        /// The order number of the last deferred command whose answer was given up (`release`)
        released: Option<u32>,
        /// A task is writing the answers held (one at a time, so they keep their order)
        flushing: bool,
        held: [Held; CAPACITY],
        head: usize,
        len: usize,
    }

    impl Replies {
        const fn new() -> Self {
            Self {
                deferred: 0,
                answered: 0,
                last_deferred: 0,
                released: None,
                flushing: false,
                held: [Held { after: 0, code: 0 }; CAPACITY],
                head: 0,
                len: 0,
            }
        }

        /// Whether a deferred answer is due
        fn pending(&self) -> bool {
            self.deferred.wrapping_sub(self.answered) as i8 > 0
        }

        /// The command `order_num` was deferred
        fn defer(&mut self, order_num: u32) {
            self.deferred = match self.answered.wrapping_sub(self.deferred) as i8 > 0 {
                // Already answered (done before its result was seen)
                true => self.answered,
                false => self.deferred.wrapping_add(1),
            };
            self.last_deferred = order_num;
        }

        /// The answer of the deferred command `order_num` is written: counted, unless it was given
        /// up (the commands of a channel are numbered in order)
        fn answer(&mut self, order_num: u32) {
            let late = self.released.is_some_and(|last| last.wrapping_sub(order_num) as i32 >= 0);
            if !late {
                self.answered = self.answered.wrapping_add(1);
            }
        }

        /// Gives up the deferred answers due
        fn give_up(&mut self) {
            if self.pending() {
                self.answered = self.deferred;
                self.released = Some(self.last_deferred);
            }
        }

        /// The first answer held, when it can be written. Otherwise, the writing ends
        fn next_ready(&mut self) -> Option<u8> {
            match self.held.get(self.head) {
                Some(held) if self.len > 0 && self.answered.wrapping_sub(held.after) as i8 >= 0 => {
                    let code = held.code;
                    self.head = (self.head + 1) % CAPACITY;
                    self.len -= 1;
                    Some(code)
                }
                _ => {
                    self.flushing = false;
                    None
                }
            }
        }
    }

    static REPLIES: Mutex<CriticalSectionRawMutex, RefCell<[Replies; CommChannel::count()]>> =
        Mutex::new(RefCell::new([const { Replies::new() }; CommChannel::count()]));
    /// Signaled when the answers held of a channel were written
    static FLUSHED: Signal<CriticalSectionRawMutex, ()> = Signal::new();

    /// Runs `f` on the replies of a host channel (`None` for the others: not ordered)
    fn with<R>(channel: CommChannel, f: impl FnOnce(&mut Replies) -> R) -> Option<R> {
        if GCodeMultiplexedInputStream::channel_bit(channel) == 0 {
            return None;
        }
        REPLIES.lock(|replies| replies.borrow_mut().get_mut(CommChannel::index_of(channel)).map(f))
    }

    /// Waits for the answers held to be written (several tasks may wait: the period covers a
    /// signal taken by another one)
    async fn flushed() {
        let _ = embassy_time::with_timeout(embassy_time::Duration::from_millis(10), FLUSHED.wait()).await;
    }

    /// The answer of a command in `msg`: its code (0 for `ok`, the code of `error:<code>`) and its
    /// data (what follows the `ok` of `ok T:...\n`, the end of the line otherwise). `None` for any
    /// other line
    fn answer(msg: &str) -> Option<(u8, &str)> {
        if let Some(data) = msg.strip_prefix("ok") {
            return Some((0, data));
        }
        let code = msg.strip_prefix("error:")?.strip_suffix('\n')?.parse::<u8>().ok()?;
        (code > 0).then_some((code, "\n"))
    }

    /// What of `msg` is written now: all of it, but an answer held while a deferred answer is due
    /// before it (see the module doc), of which only its data, if any. Waits when it can not be
    /// held
    pub(crate) async fn may_write(channel: CommChannel, msg: &str) -> Option<&str> {
        let Some((code, data)) = answer(msg) else {
            return Some(msg);
        };
        loop {
            let held = with(channel, |r| {
                if !(r.pending() || r.flushing || r.len > 0) {
                    return Some(false);
                }
                let at = (r.head + r.len) % CAPACITY;
                match r.len < CAPACITY {
                    true => *r.held.get_mut(at)? = Held { after: r.deferred, code },
                    false => return None,
                }
                r.len += 1;
                Some(true)
            });
            match held {
                None | Some(Some(false)) => return Some(msg),
                Some(Some(true)) => return (data.len() > 1).then_some(data),
                Some(None) => flushed().await,
            }
        }
    }

    /// The command `order_num` of `channel` was deferred: its answer comes later (`answer_deferred`)
    pub(crate) fn deferred(channel: CommChannel, order_num: u32) {
        with(channel, |r| r.defer(order_num));
    }

    /// Writes the answer (`msg`) of the deferred command `order_num`, then the answers held that it
    /// lets go (by the defer task: the motion or the heaters only)
    #[cfg(any(feature = "with-motion", feature = "with-hot-end", feature = "with-hot-bed"))]
    pub(crate) async fn answer_deferred(processor: &GCodeProcessor, channel: CommChannel, order_num: u32, msg: &str) {
        // After the answers held due before it: those being written by another task
        while with(channel, |r| {
            if r.flushing {
                return false;
            }
            r.answer(order_num);
            r.flushing = true;
            true
        }) == Some(false)
        {
            flushed().await;
        }
        processor.write_unordered(channel, msg).await;
        flush(processor, channel).await;
    }

    /// The machine is halted: the deferred answers due may never come (a heating wait), so the
    /// answers held go out
    pub(crate) async fn release(processor: &GCodeProcessor) {
        for channel in [
            #[cfg(feature = "with-serial-usb")]
            CommChannel::SerialUsb,
            #[cfg(feature = "with-serial-port-1")]
            CommChannel::SerialPort1,
            #[cfg(host_port_2)]
            CommChannel::SerialPort2,
        ] {
            // Written here unless another task is writing them (it goes on with these)
            let writes = with(channel, |r| {
                r.give_up();
                let writes = !r.flushing && r.len > 0;
                r.flushing |= writes;
                writes
            });
            if writes == Some(true) {
                flush(processor, channel).await;
            }
        }
    }

    /// Writes the answers held that can be (the writing marked as running by the caller)
    async fn flush(processor: &GCodeProcessor, channel: CommChannel) {
        while let Some(Some(code)) = with(channel, Replies::next_ready) {
            let mut line = LineBuf::<9>::new();
            match code {
                0 => line.push_str("ok\n"),
                code => {
                    line.push_str("error:");
                    line.push_u32(code as u32);
                    line.push_str("\n");
                }
            }
            processor.write_unordered(channel, line.as_str()).await;
        }
        FLUSHED.signal(());
    }

    #[cfg(test)]
    mod tests {
        use super::*;

        /// A deferred command (a dwell, a move waiting for a slot) holds the answers of the next
        /// lines until it is answered, whether its answer or its result is seen first
        fn holds_the_next_answers(r: &mut Replies, order_num: u32) {
            r.defer(order_num);
            assert!(r.pending(), "the command {} holds nothing", order_num);
            r.answer(order_num);
            assert!(!r.pending(), "the command {} was answered", order_num);
            // Done before its result was seen
            r.answer(order_num + 1);
            r.defer(order_num + 1);
            assert!(!r.pending(), "the command {} was answered before", order_num + 1);
        }

        /// M112 gives up the answer of a move waiting for a slot, which the stop completes all the
        /// same, once given up: the deferred commands after it hold the answers as before
        #[test]
        fn a_late_answer_given_up_is_not_counted_twice() {
            let mut r = Replies::new();
            holds_the_next_answers(&mut r, 1);
            r.defer(10);
            r.defer(12);
            r.give_up();
            assert!(!r.pending());
            r.answer(10);
            r.answer(12);
            holds_the_next_answers(&mut r, 20);
            holds_the_next_answers(&mut r, 30);
        }

        /// The answer given up never comes (a heating wait)
        #[test]
        fn an_answer_given_up_that_never_comes_is_not_awaited() {
            let mut r = Replies::new();
            r.defer(10);
            r.give_up();
            holds_the_next_answers(&mut r, 20);
        }

        /// Nothing due: nothing given up (the answer came before the halt)
        #[test]
        fn nothing_is_given_up_once_answered() {
            let mut r = Replies::new();
            r.defer(10);
            r.answer(10);
            r.give_up();
            assert_eq!(r.released, None);
            holds_the_next_answers(&mut r, 20);
        }
    }
}
