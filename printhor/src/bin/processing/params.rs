//! The parameters (`#1`, `#<name>`) and the expressions (`[#1 * 2]`) of RS274NGC, as LinuxCNC. Without
//! heap: the parameters are in a pool of fixed size ([CNC_PARAMS]), and an expression is evaluated from
//! its text, that the parser gives without spaces nor comments and in lowercase.
use super::rs274::Interpreter;
use crate::hwa;
use hwa::math;
use hwa::math::Real;

/// The parameters with a value at the same time: numbered and named, of the program and of every
/// subroutine called
#[const_env::env_item("CNC_PARAMS")]
pub const CNC_PARAMS: usize = 96;

/// Those from `#500` on that the EEPROM keeps
#[const_env::env_item("CNC_PARAMS_STORED")]
pub const CNC_PARAMS_STORED: usize = 16;
const _: () = assert!(CNC_PARAMS_STORED <= 500, "CNC_PARAMS_STORED: 500 at most");

/// The first parameter stored: as FANUC, whose `#500` to `#999` survive a power off
const FIRST_STORED: usize = 500;

/// The values of the parameters stored
pub type Stored = [Real; CNC_PARAMS_STORED];
pub const NONE_STORED: Stored = [math::ZERO; CNC_PARAMS_STORED];

/// The error codes of the expressions and the flow control: those of grblHAL
pub mod error {
    /// A function or an operator that does not exist
    pub const UNKNOWN_OPERATION: u8 = 71;
    pub const DIVISION_BY_ZERO: u8 = 72;
    /// An argument out of the domain of its function (`SQRT[-1]`)
    pub const OUT_OF_RANGE: u8 = 73;
    /// A parameter that does not exist, or that can not be written
    pub const INVALID_PARAMETER: u8 = 74;
    /// Not an expression
    pub const SYNTAX: u8 = 75;
    /// A result that can not be represented
    pub const INVALID_RESULT: u8 = 76;
    /// Flow control out of a program in the SD card: the lines of a host can not be gone back to
    pub const NOT_IN_A_PROGRAM: u8 = 80;
    /// A block of the flow control without its beginning or its end, or a subroutine that is missing
    pub const FLOW: u8 = 81;
    /// Too many blocks or calls within others
    pub const TOO_DEEP: u8 = 82;
    /// No room for another parameter
    pub const OUT_OF_MEMORY: u8 = 83;
}

/// The last numbered parameter local to each call (`#1` to `#30`)
const LAST_LOCAL: u16 = 30;
/// From here on they are the state of the machine: only read
const FIRST_SYSTEM: u16 = 5021;
const LAST: u16 = 5602;

/// How far two values are the same one (`EQ`), and a value from an integer: LinuxCNC's
fn same(a: Real, b: Real) -> bool {
    (a - b).abs() < Real::from_lit(1, 4)
}

/// A parameter: its number, or the hash of its name
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Key(u64);

const NAMED: u64 = 1 << 63;
const GLOBAL: u64 = 1 << 62;

impl Key {
    pub const fn number(n: u16) -> Self {
        Self(n as u64)
    }

    /// FNV-1a of 62 bits: two names of a program with the same one are not a real chance
    pub const fn name(name: &[u8]) -> Self {
        let mut hash = 0xcbf2_9ce4_8422_2325u64;
        let mut k = 0;
        while k < name.len() {
            hash = (hash ^ name[k] as u64).wrapping_mul(0x100_0000_01b3);
            k += 1;
        }
        let global = !name.is_empty() && name[0] == b'_';
        Self(hash & (GLOBAL - 1) | NAMED | if global { GLOBAL } else { 0 })
    }

    const fn is_local(&self) -> bool {
        match self.0 & NAMED {
            0 => self.0 <= LAST_LOCAL as u64,
            _ => self.0 & GLOBAL == 0,
        }
    }

    /// Its place among those stored
    fn stored(&self) -> Option<usize> {
        match self.0 & NAMED {
            0 => (self.0 as usize).checked_sub(FIRST_STORED).filter(|k| *k < CNC_PARAMS_STORED),
            _ => None,
        }
    }

    const fn is_system(&self) -> bool {
        self.0 & NAMED == 0 && self.0 >= FIRST_SYSTEM as u64
    }

    /// Its level when set from a call of level `level`
    const fn level(&self, level: u8) -> u8 {
        if self.is_local() { level } else { 0 }
    }
}

#[derive(Clone, Copy)]
struct Entry {
    key: Key,
    value: Real,
    /// The level of its call, [FREE], or [PENDING] and the channel of a line not ended
    level: u8,
}

const FREE: u8 = u8::MAX;
const PENDING: u8 = 0x80;
const FREE_ENTRY: Entry = Entry { key: Key(0), value: math::ZERO, level: FREE };

/// The parameters with a value. The numbered ones without it are zero
#[derive(Clone)]
pub struct Params {
    entries: [Entry; CNC_PARAMS],
    pub stored: Stored,
    /// Whether some of those stored changed since they were written
    pub changed: bool,
}

impl Params {
    pub const fn new() -> Self {
        Self { entries: [FREE_ENTRY; CNC_PARAMS], stored: NONE_STORED, changed: false }
    }

    fn find(&self, key: Key, level: u8) -> Option<usize> {
        self.entries.iter().position(|e| e.level == level && e.key == key)
    }

    pub fn get(&self, key: Key, level: u8) -> Option<Real> {
        if let Some(value) = key.stored().and_then(|k| self.stored.get(k)) {
            return Some(*value);
        }
        self.find(key, key.level(level)).and_then(|k| self.entries.get(k)).map(|e| e.value)
    }

    fn put(&mut self, key: Key, value: Real, level: u8) -> Result<(), u8> {
        let place = self.find(key, level).or_else(|| self.entries.iter().position(|e| e.level == FREE));
        match place.and_then(|k| self.entries.get_mut(k)) {
            Some(entry) => {
                *entry = Entry { key, value, level };
                Ok(())
            }
            None => Err(error::OUT_OF_MEMORY),
        }
    }

    pub fn set(&mut self, key: Key, value: Real, level: u8) -> Result<(), u8> {
        if let Some(slot) = key.stored().and_then(|k| self.stored.get_mut(k)) {
            self.changed |= *slot != value;
            *slot = value;
            return Ok(());
        }
        match key.is_system() {
            true => Err(error::INVALID_PARAMETER),
            false => self.put(key, value, key.level(level)),
        }
    }

    /// An assignment of a line being read by `channel`: it has its value after the whole line
    pub fn set_later(&mut self, key: Key, value: Real, channel: hwa::CommChannel) -> Result<(), u8> {
        match key.is_system() {
            true => Err(error::INVALID_PARAMETER),
            false => self.put(key, value, PENDING | channel as u8),
        }
    }

    /// The line of `channel` ended: its assignments take effect, or are dropped when it is refused
    pub fn line_ends(&mut self, channel: hwa::CommChannel, level: u8, taken: bool) {
        for k in 0..CNC_PARAMS {
            let Some(entry) = self.entries.get_mut(k) else { break };
            if entry.level != PENDING | channel as u8 {
                continue;
            }
            let Entry { key, value, .. } = *entry;
            // The entry it frees is there for it
            *entry = FREE_ENTRY;
            if taken {
                let _ = self.set(key, value, level);
            }
        }
    }

    /// The calls from `level` on ended: their locals are gone
    pub fn drop_from(&mut self, level: u8) {
        for entry in self.entries.iter_mut().filter(|e| e.level >= level && e.level < PENDING) {
            *entry = FREE_ENTRY;
        }
    }

    /// Another program begins: without the locals of the previous one
    pub fn program_begins(&mut self) {
        self.drop_from(1);
        for entry in self.entries.iter_mut().filter(|e| e.key.0 & NAMED != 0 && e.key.is_local()) {
            *entry = FREE_ENTRY;
        }
    }

    #[cfg(test)]
    pub fn used(&self) -> usize {
        self.entries.iter().filter(|e| e.level != FREE).count()
    }
}

/// What the parameters of an expression are read from
#[derive(Clone, Copy)]
pub struct Scope<'a> {
    pub machine: &'a Interpreter,
    /// The level of the call: 0, the program and the hosts
    pub level: u8,
}

/// The value of the text of an expression
pub fn value(text: &[u8], scope: Scope) -> Result<Real, u8> {
    let mut reader = Reader::new(text, scope);
    let value = reader.primary()?;
    reader.end()?;
    Ok(value)
}

/// The first value of a text, and where the rest of it begins: an argument of a call
pub fn first_value(text: &[u8], scope: Scope) -> Result<(Real, usize), u8> {
    let mut reader = Reader::new(text, scope);
    let value = reader.primary()?;
    Ok((value, reader.at))
}

/// The line for the user of a message (`MSG, text`). In `DEBUG,` and `PRINT,` the parameters are replaced by
/// their values, as LinuxCNC: with 4 decimals, or as `%d`, `%f` or `%.2f` say from there on
pub fn message(text: &[u8], scope: Scope) -> crate::processing::LineBuf<128> {
    let mut line = crate::processing::LineBuf::new();
    line.push_str("[MSG:");
    let text = text.trim_ascii_start();
    let comma = text.iter().position(|b| *b == b',').map_or(text.len(), |at| at + 1);
    let expands = !text.get(..3).is_some_and(|kind| kind.eq_ignore_ascii_case(b"msg"));
    let mut rest = text.get(comma..).unwrap_or(&[]).trim_ascii();
    let mut decimals = 4;
    while let Some(first) = rest.first() {
        let mut taken = 1;
        match first {
            b'%' if expands => match rest {
                [_, b'd', ..] => (decimals, taken) = (0, 2),
                [_, b'f', ..] => (decimals, taken) = (6, 2),
                [_, b'.', n @ b'0'..=b'9', b'f', ..] => (decimals, taken) = ((n - b'0').min(6), 4),
                _ => line.push_str("%"),
            },
            b'#' if expands => {
                // As the lexer gives them: in lowercase, and a name without its spaces
                let name = if rest.get(1) == Some(&b'<') { rest.iter().position(|b| *b == b'>') } else { None };
                let source = name.map_or(rest, |end| rest.get(..=end).unwrap_or(rest));
                let mut lower = heapless::Vec::<u8, 48>::new();
                for b in source.iter().filter(|b| name.is_none() || **b != b' ') {
                    if lower.push(b.to_ascii_lowercase()).is_err() {
                        break;
                    }
                }
                match first_value(&lower, Scope { machine: scope.machine, level: scope.level }) {
                    Ok((value, len)) => {
                        push_decimal(&mut line, value, decimals);
                        taken = name.map_or(len, |end| end + 1);
                    }
                    Err(_) => line.push_str("#"),
                }
            }
            // Those of the message itself, not of a line of the protocol
            b' '..=b'~' => {
                if let Ok(s) = core::str::from_utf8(core::slice::from_ref(first)) {
                    line.push_str(s);
                }
            }
            _ => {}
        }
        rest = rest.get(taken.max(1)..).unwrap_or(&[]);
    }
    line.push_str("]\n");
    line
}

/// With fewer decimals when they do not fit
fn push_decimal(line: &mut crate::processing::LineBuf<128>, value: Real, decimals: u8) {
    for decimals in (0..=decimals).rev() {
        let scale = 10i32.pow(decimals.into());
        if value.abs() >= Real::from_lit((i32::MAX / scale).into(), 0) {
            continue;
        }
        let Some(scaled) = (value * Real::from_lit(scale.into(), 0)).round().to_i32() else {
            continue;
        };
        if scaled < 0 {
            line.push_str("-");
        }
        let (whole, mut part) = (scaled.unsigned_abs() / scale.unsigned_abs(), scaled.unsigned_abs() % scale.unsigned_abs());
        line.push_u32(whole);
        if decimals > 0 {
            line.push_str(".");
            let mut unit = scale.unsigned_abs() / 10;
            while unit > 0 {
                line.push_u32(part / unit);
                part %= unit;
                unit /= 10;
            }
        }
        return;
    }
}

/// The parameter and the value of an assignment (`1=[#2+3]`, without its first `#`)
pub fn assignment(text: &[u8], scope: Scope) -> Result<(Key, Real), u8> {
    let mut reader = Reader::new(text, scope);
    let key = reader.key()?;
    reader.expect(b'=')?;
    let value = reader.primary()?;
    reader.end()?;
    Ok((key, value))
}

/// The number of a parameter, a label or a count, when it is one
pub fn index(value: Real) -> Option<i32> {
    let rounded = value.round();
    rounded.to_i32().filter(|_| same(rounded, value))
}

fn numbered(number: Real) -> Result<Key, u8> {
    match index(number).and_then(|n| u16::try_from(n).ok()) {
        Some(n @ 1..=LAST) => Ok(Key::number(n)),
        _ => Err(error::INVALID_PARAMETER),
    }
}

/// The nested calls of the evaluation: they bound its stack
const MAX_DEPTH: u8 = 32;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Operator {
    Power,
    Multiply,
    Divide,
    Modulus,
    Add,
    Subtract,
    Equal,
    NotEqual,
    Greater,
    GreaterEqual,
    Less,
    LessEqual,
    And,
    Or,
    Xor,
}

impl Operator {
    /// What binds first is higher
    const fn precedence(self) -> u8 {
        match self {
            Self::Power => 5,
            Self::Multiply | Self::Divide | Self::Modulus => 4,
            Self::Add | Self::Subtract => 3,
            Self::Equal | Self::NotEqual | Self::Greater | Self::GreaterEqual | Self::Less | Self::LessEqual => 2,
            Self::And | Self::Or | Self::Xor => 1,
        }
    }

    fn apply(self, a: Real, b: Real) -> Result<Real, u8> {
        let logical = |v: bool| Ok(if v { math::ONE } else { math::ZERO });
        match self {
            Self::Add => arithmetic::add(a, b),
            Self::Subtract => arithmetic::add(a, -b),
            Self::Multiply => arithmetic::multiply(a, b),
            Self::Divide => arithmetic::divide(a, b),
            // Never negative, as LinuxCNC
            Self::Modulus => {
                let b = b.abs();
                let r = arithmetic::add(a, -arithmetic::multiply(arithmetic::divide(a, b)?.floor(), b)?)?;
                Ok(if r < math::ZERO || r >= b { math::ZERO } else { r })
            }
            Self::Power => arithmetic::power(a, b),
            Self::Equal => logical(same(a, b)),
            Self::NotEqual => logical(!same(a, b)),
            Self::Greater => logical(a > b),
            Self::GreaterEqual => logical(a >= b),
            Self::Less => logical(a < b),
            Self::LessEqual => logical(a <= b),
            Self::And => logical(!a.is_zero() && !b.is_zero()),
            Self::Or => logical(!a.is_zero() || !b.is_zero()),
            Self::Xor => logical(a.is_zero() != b.is_zero()),
        }
    }
}

/// The operators as they are written, before any other one they begin with
const OPERATORS: [(&[u8], Operator); 15] = [
    (b"**", Operator::Power),
    (b"*", Operator::Multiply),
    (b"/", Operator::Divide),
    (b"mod", Operator::Modulus),
    (b"+", Operator::Add),
    (b"-", Operator::Subtract),
    (b"eq", Operator::Equal),
    (b"ne", Operator::NotEqual),
    (b"gt", Operator::Greater),
    (b"ge", Operator::GreaterEqual),
    (b"lt", Operator::Less),
    (b"le", Operator::LessEqual),
    (b"and", Operator::And),
    (b"or", Operator::Or),
    (b"xor", Operator::Xor),
];

struct Reader<'a> {
    text: &'a [u8],
    at: usize,
    depth: u8,
    scope: Scope<'a>,
}

impl<'a> Reader<'a> {
    fn new(text: &'a [u8], scope: Scope<'a>) -> Self {
        Self { text, at: 0, depth: 0, scope }
    }

    fn rest(&self) -> &'a [u8] {
        self.text.get(self.at..).unwrap_or(&[])
    }

    fn peek(&self) -> Option<u8> {
        self.rest().first().copied()
    }

    fn take(&mut self, what: &[u8]) -> bool {
        let taken = self.rest().starts_with(what);
        if taken {
            self.at += what.len();
        }
        taken
    }

    fn expect(&mut self, b: u8) -> Result<(), u8> {
        if self.take(&[b]) { Ok(()) } else { Err(error::SYNTAX) }
    }

    fn end(&self) -> Result<(), u8> {
        if self.rest().is_empty() { Ok(()) } else { Err(error::SYNTAX) }
    }

    /// A value out of the operators: a number, a parameter, a function or `[...]`
    fn primary(&mut self) -> Result<Real, u8> {
        self.depth += 1;
        if self.depth > MAX_DEPTH {
            return Err(error::TOO_DEEP);
        }
        let value = match self.peek() {
            Some(b'0'..=b'9' | b'.') => self.number(),
            Some(b'[') => self.brackets(),
            Some(b'#') => {
                self.at += 1;
                self.key().and_then(|key| self.parameter(key))
            }
            Some(b'-') => {
                self.at += 1;
                self.primary().map(|v| -v)
            }
            Some(b'+') => {
                self.at += 1;
                self.primary()
            }
            Some(b'a'..=b'z') => self.function(),
            _ => Err(error::SYNTAX),
        };
        self.depth -= 1;
        value
    }

    fn brackets(&mut self) -> Result<Real, u8> {
        self.expect(b'[')?;
        let value = self.expression(0)?;
        self.expect(b']')?;
        Ok(value)
    }

    /// The operators that bind more than `above`, from left to right
    fn expression(&mut self, above: u8) -> Result<Real, u8> {
        self.depth += 1;
        if self.depth > MAX_DEPTH {
            return Err(error::TOO_DEEP);
        }
        let mut value = self.primary()?;
        while let Some((name, operator)) = OPERATORS.iter().find(|(name, _)| self.rest().starts_with(name)) {
            if operator.precedence() <= above {
                break;
            }
            self.at += name.len();
            let right = self.expression(operator.precedence())?;
            value = operator.apply(value, right)?;
        }
        self.depth -= 1;
        Ok(value)
    }

    fn number(&mut self) -> Result<Real, u8> {
        // The digits a value can have in its widest type. The next decimals are dropped
        const DIGITS: u32 = 15;
        let (mut mantissa, mut scale, mut digits, mut any, mut point) = (0i64, 0u32, 0u32, false, false);
        while let Some(b) = self.peek() {
            match b {
                b'.' if !point => point = true,
                b'0'..=b'9' => {
                    any = true;
                    if digits < DIGITS && scale < DIGITS {
                        mantissa = mantissa * 10 + i64::from(b - b'0');
                        digits += u32::from(mantissa != 0);
                        scale += u32::from(point);
                    } else if !point {
                        return Err(error::INVALID_RESULT);
                    }
                }
                _ => break,
            }
            self.at += 1;
        }
        if any { Ok(Real::from_lit(mantissa, scale)) } else { Err(error::SYNTAX) }
    }

    /// The parameter after a `#`: `1`, `<name>`, `#1` (the one whose number is in `#1`), `[#1+1]`
    fn key(&mut self) -> Result<Key, u8> {
        if self.take(b"<") {
            let name = self.rest();
            let len = name.iter().position(|b| *b == b'>').filter(|len| *len > 0).ok_or(error::SYNTAX)?;
            self.at += len + 1;
            return Ok(Key::name(name.get(..len).unwrap_or(&[])));
        }
        numbered(self.primary()?)
    }

    fn parameter(&self, key: Key) -> Result<Real, u8> {
        let Scope { machine, level } = self.scope;
        if key.is_system() {
            return Ok(machine.system_parameter(key.0 as u16));
        }
        if let Some(value) = machine.params.get(key, level) {
            return Ok(value);
        }
        match key.0 & NAMED {
            0 => Ok(math::ZERO),
            _ => machine.predefined(key, level).ok_or(error::INVALID_PARAMETER),
        }
    }

    fn function(&mut self) -> Result<Real, u8> {
        let name = self.rest();
        let name = name.get(..name.iter().position(|b| !b.is_ascii_lowercase()).unwrap_or(name.len())).unwrap_or(&[]);
        self.at += name.len();
        // Whether a parameter exists: its argument is not a value
        if name == b"exists" {
            self.expect(b'[')?;
            self.expect(b'#')?;
            let exists = match self.peek() {
                Some(b'<') => {
                    let key = self.key()?;
                    self.parameter(key).is_ok()
                }
                _ => numbered(self.primary()?).is_ok(),
            };
            self.expect(b']')?;
            return Ok(if exists { math::ONE } else { math::ZERO });
        }
        let known: [&[u8]; 13] =
            [b"sin", b"cos", b"tan", b"asin", b"acos", b"atan", b"sqrt", b"abs", b"round", b"fix", b"fup", b"ln", b"exp"];
        if !known.contains(&name) {
            return Err(error::UNKNOWN_OPERATION);
        }
        let v = self.brackets()?;
        let radians = |v: Real| arithmetic::multiply(v, math::PI).and_then(|v| arithmetic::divide(v, Real::from_lit(180, 0)));
        let degrees = |v: Real| v * Real::from_lit(180, 0) / math::PI;
        // The angle in a turn: far from it, the precision (or the range) of the type is not enough
        let angle = |v: Real| Operator::Modulus.apply(v, Real::from_lit(360, 0)).and_then(radians);
        match name {
            b"sin" => Ok(functions::sin(angle(v)?)),
            b"cos" => Ok(functions::cos(angle(v)?)),
            b"tan" => {
                let a = angle(v)?;
                arithmetic::divide(functions::sin(a), functions::cos(a))
            }
            b"asin" | b"acos" => {
                if v.abs() > math::ONE {
                    return Err(error::OUT_OF_RANGE);
                }
                // Not the `acos` of the type: that of the f64 is off by up to 0.1 degrees
                let other = ((math::ONE - v) * (math::ONE + v)).sqrt().unwrap_or(math::ZERO);
                Ok(degrees(if name == b"acos" { functions::atan2(other, v) } else { functions::atan2(v, other) }))
            }
            b"atan" => {
                self.expect(b'/')?;
                let x = self.brackets()?;
                Ok(degrees(functions::atan2(v, x)))
            }
            b"sqrt" => v.sqrt().filter(|_| v >= math::ZERO).ok_or(error::OUT_OF_RANGE),
            b"abs" => Ok(v.abs()),
            b"round" => Ok(v.round()),
            b"fix" => Ok(v.floor()),
            b"fup" => Ok(v.ceil()),
            b"ln" if v <= math::ZERO => Err(error::OUT_OF_RANGE),
            b"ln" => Ok(functions::ln(v)),
            _ => arithmetic::exponential(v),
        }
    }
}

/// The operations that can fail, in each type of [Real]: the 128-bit one panics when it overflows, the
/// floating point ones give an infinite, the 64-bit one saturates
mod arithmetic {
    use super::error::{DIVISION_BY_ZERO, INVALID_RESULT, OUT_OF_RANGE};
    use super::{Real, index, math};

    /// In the range every type has. No infinite (nor NaN) is within it, no coordinate, speed nor count
    /// reaches it
    fn finite(v: Real) -> Result<Real, u8> {
        if v.abs() < Real::from_lit(2_147_483_647, 0) { Ok(v) } else { Err(INVALID_RESULT) }
    }

    pub fn add(a: Real, b: Real) -> Result<Real, u8> {
        #[cfg(feature = "fixed-point-128-impl")]
        let sum = Real::from_fixed(a.inner().checked_add(b.inner()).ok_or(INVALID_RESULT)?);
        #[cfg(not(feature = "fixed-point-128-impl"))]
        let sum = a + b;
        finite(sum)
    }

    pub fn multiply(a: Real, b: Real) -> Result<Real, u8> {
        #[cfg(feature = "fixed-point-128-impl")]
        let product = Real::from_fixed(a.inner().checked_mul(b.inner()).ok_or(INVALID_RESULT)?);
        #[cfg(not(feature = "fixed-point-128-impl"))]
        let product = a * b;
        finite(product)
    }

    pub fn divide(a: Real, b: Real) -> Result<Real, u8> {
        if b.is_zero() {
            return Err(DIVISION_BY_ZERO);
        }
        #[cfg(feature = "fixed-point-128-impl")]
        let quotient = Real::from_fixed(a.inner().checked_div(b.inner()).ok_or(INVALID_RESULT)?);
        #[cfg(not(feature = "fixed-point-128-impl"))]
        let quotient = a / b;
        finite(quotient)
    }

    pub fn exponential(v: Real) -> Result<Real, u8> {
        // e^21 is the last one in the range of the 64-bit type
        if v > Real::from_lit(21, 0) {
            return Err(INVALID_RESULT);
        }
        // Nothing left of it, in any type
        if v < Real::from_lit(-30, 0) {
            return Ok(math::ZERO);
        }
        Ok(super::functions::exp(v))
    }

    pub fn power(a: Real, b: Real) -> Result<Real, u8> {
        // The powers by a small integer are exact, also those of a negative number
        if let Some(n) = index(b).filter(|n| n.unsigned_abs() <= 64) {
            let mut r = math::ONE;
            for _ in 0..n.unsigned_abs() {
                r = multiply(r, a)?;
            }
            return if n < 0 { divide(math::ONE, r) } else { Ok(r) };
        }
        if a.is_zero() && b > math::ZERO {
            return Ok(math::ZERO);
        }
        if a <= math::ZERO {
            return Err(OUT_OF_RANGE);
        }
        exponential(multiply(super::functions::ln(a), b)?)
    }
}

/// The functions of the type, whose precision is that of its values
#[cfg(any(not(feature = "float-point-f64-impl"), feature = "fixed-point-128-impl"))]
mod functions {
    use super::Real;

    pub fn sin(v: Real) -> Real {
        v.sin()
    }

    pub fn cos(v: Real) -> Real {
        v.cos()
    }

    pub fn atan2(y: Real, x: Real) -> Real {
        y.atan2(x)
    }

    pub fn exp(v: Real) -> Real {
        v.exp()
    }

    pub fn ln(v: Real) -> Real {
        v.ln()
    }
}

/// Those of the f64 are fast approximations (0.1 degrees off): good for a planner, not for the
/// coordinates of a program. By their series, and the inverse ones by Newton from the approximation
#[cfg(all(feature = "float-point-f64-impl", not(feature = "fixed-point-128-impl")))]
mod functions {
    use super::{Real, math};

    fn count(n: i64) -> Real {
        Real::from_lit(n, 0)
    }

    pub fn sin(v: Real) -> Real {
        // Within a quarter of turn
        let turns = (v / math::PI).round();
        let x = v - turns * math::PI;
        let odd = turns.to_i64().is_some_and(|t| t % 2 != 0);
        let (mut term, mut sum) = (x, x);
        for k in 1..11 {
            term = -term * x * x / count(2 * k * (2 * k + 1));
            sum = sum + term;
        }
        if odd { -sum } else { sum }
    }

    pub fn cos(v: Real) -> Real {
        sin(v + math::PI / count(2))
    }

    pub fn atan2(y: Real, x: Real) -> Real {
        let Some(r) = (x * x + y * y).sqrt().filter(|r| !r.is_zero()) else {
            return math::ZERO;
        };
        let mut angle = y.atan2(x);
        for _ in 0..2 {
            angle = angle + (y * cos(angle) - x * sin(angle)) / r;
        }
        angle
    }

    pub fn exp(v: Real) -> Real {
        const HALVES: u32 = 6;
        let x = v / count(1 << HALVES);
        let (mut term, mut sum) = (math::ONE, math::ONE);
        for k in 1..14 {
            term = term * x / count(k);
            sum = sum + term;
        }
        for _ in 0..HALVES {
            sum = sum * sum;
        }
        sum
    }

    pub fn ln(v: Real) -> Real {
        let mut y = v.ln();
        for _ in 0..4 {
            y = y + v * exp(-y) - math::ONE;
        }
        y
    }
}
