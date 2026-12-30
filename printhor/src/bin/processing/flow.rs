//! The flow control of the programs in the SD card: the O-codes of LinuxCNC (`o100 sub`, `call`, `if`,
//! `while`, `do`, `repeat`...) and the subroutines of Fanuc (`M98 P100`, `M99`). A block is not kept, its
//! place in the file is: a loop goes back to it, and what does not run is read over. The lines of a host
//! can not be gone back to: there they are refused (`error:80`).
use super::gcode_parser::{GCodeLineParser, GCodeLineParserError};
use super::params::{self, Key, error};
use super::rs274::{Block, Jump};
use super::{GCodeCmd, GCodeValue};
use crate::hwa;
use hwa::CommChannel;
use hwa::math::Real;

/// The blocks and the calls within one another
#[const_env::env_item("CNC_FLOW_DEPTH")]
pub const CNC_FLOW_DEPTH: usize = 16;

/// The subroutines whose place is remembered: the next ones are looked for at each call
const KNOWN_SUBROUTINES: usize = 8;

/// The arguments of a call (`#1` to `#30`)
const ARGUMENTS: u16 = 30;

/// The folder of the card with the subroutines that are not in the program, a file each: `o<name> call`
/// (`name.ngc`), `M98 P100` or `G65 P100` (`100.ngc`), `M100` (`m100.ngc`) and the change of tool (`m6.ngc`)
pub const MACROS: &str = "macros/";

/// The files of the calls within one another
const FILES: usize = 4;

/// `100.ngc`. A longer name is not found
pub type FileName = heapless::String<32>;

/// The label of the macro of `M6`
pub const M6: Key = Key::name(b"m6");

/// An input whose position can be read and changed
#[allow(async_fn_in_trait)]
pub trait Rewind {
    /// The bytes read so far
    fn position(&self) -> u32;
    fn rewind(&mut self, position: u32);
    /// Goes on with a file of [MACROS] (`None`: the program again), to be rewound then. Whether it could:
    /// otherwise it stays in the one it was
    async fn select(&mut self, file: Option<&str>) -> bool;
    /// Whether all of its file was read (its end is not an error of the card)
    fn is_whole(&self) -> bool;
}

/// The beginning of a line of the program
#[derive(Clone, Copy, Default)]
struct Place {
    offset: u32,
    mark: async_gcode::LineMark,
    /// 0: the program. Otherwise, the one of `Flow::files`, plus one
    file: u8,
}

/// After a call of a host: nowhere to go back to
const NOWHERE: u8 = u8::MAX;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Kind {
    If,
    /// From its `while`, evaluated again
    While,
    /// From the line after its `do`
    Do,
    /// From the line after its `repeat`, the times left with this one
    Repeat(u32),
    /// Back to the line after its call, the times left with this one
    Call(u32),
}

#[derive(Clone, Copy)]
struct Frame {
    label: Key,
    kind: Kind,
    place: Place,
    /// Where a call begins, for its next times
    body: Place,
    /// Each of its times sees the same arguments
    keeps: bool,
}

/// The macro of `M6`
#[derive(Clone, Copy, PartialEq, Eq)]
enum Change {
    No,
    /// Its block selected the tool: now the macro
    Due,
    Running,
    /// The rest of the block
    Done,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Word {
    /// Only the label: the number of a program, or the beginning of a subroutine of `M98`
    Label,
    Sub,
    EndSub,
    Call,
    Return,
    If,
    ElseIf,
    Else,
    EndIf,
    While,
    EndWhile,
    Do,
    Repeat,
    EndRepeat,
    Break,
    Continue,
}

const WORDS: [(&[u8], Word); 15] = [
    (b"sub", Word::Sub),
    (b"endsub", Word::EndSub),
    (b"call", Word::Call),
    (b"return", Word::Return),
    (b"if", Word::If),
    (b"elseif", Word::ElseIf),
    (b"else", Word::Else),
    (b"endif", Word::EndIf),
    (b"while", Word::While),
    (b"endwhile", Word::EndWhile),
    (b"do", Word::Do),
    (b"repeat", Word::Repeat),
    (b"endrepeat", Word::EndRepeat),
    (b"break", Word::Break),
    (b"continue", Word::Continue),
];

/// A flow control line: its label, its word and where its arguments begin
#[derive(Clone, Copy)]
struct Line {
    label: Key,
    word: Word,
    arguments: usize,
}

/// Where a program is within its blocks
pub struct Flow {
    frames: heapless::Vec<Frame, CNC_FLOW_DEPTH>,
    /// With the file they were called from
    subroutines: heapless::Vec<(Key, u8, Place), KNOWN_SUBROUTINES>,
    files: heapless::Vec<FileName, FILES>,
    /// The file it is in, as [Place::file]
    file: u8,
    change: Change,
    /// The block of the `M6` whose macro runs
    pending: Option<Block>,
    /// The call of a host ended
    ended: bool,
}

impl Flow {
    pub const fn new() -> Self {
        Self {
            frames: heapless::Vec::new(),
            subroutines: heapless::Vec::new(),
            files: heapless::Vec::new(),
            file: 0,
            change: Change::No,
            pending: None,
            ended: false,
        }
    }

    /// Whether the macro of a host ended before its file
    pub fn ended(&self) -> bool {
        self.ended
    }

    /// The macro file it is in, if any
    pub fn file(&self) -> Option<&str> {
        usize::from(self.file).checked_sub(1).and_then(|k| self.files.get(k)).map(|name| name.as_str())
    }

    /// Whether it is in the program itself, and out of every subroutine
    #[cfg(feature = "with-print-job")]
    pub fn in_the_program(&self) -> (bool, bool) {
        (self.file == 0, !self.frames.iter().any(|f| matches!(f.kind, Kind::Call(_))))
    }

    /// Another program begins
    pub async fn begin<S>(&mut self, parser: &mut GCodeLineParser<S>)
    where
        S: async_gcode::ByteStream<Item = Result<u8, async_gcode::Error>> + Rewind,
    {
        self.clear();
        parser.interpreter().await.params.program_begins();
        parser.level = 0;
    }

    fn clear(&mut self) {
        self.frames.clear();
        self.subroutines.clear();
        self.files.clear();
        self.file = 0;
        self.change = Change::No;
        self.pending = None;
        self.ended = false;
    }

    /// A macro called by a host, that is the program: its arguments are already the parameters of the
    /// first level
    pub async fn begin_call<S>(&mut self, parser: &mut GCodeLineParser<S>, label: Key, times: u32) -> Result<(), u8>
    where
        S: async_gcode::ByteStream<Item = Result<u8, async_gcode::Error>> + Rewind,
    {
        self.clear();
        parser.level = 1;
        let body = self.body(parser, label).await?;
        let place = Place { file: NOWHERE, ..Place::default() };
        let _ = self.frames.push(Frame { label, kind: Kind::Call(times), place, body, keeps: true });
        self.go(parser, body).await
    }

    fn place<S>(&self, parser: &mut GCodeLineParser<S>) -> Place
    where
        S: async_gcode::ByteStream<Item = Result<u8, async_gcode::Error>> + Rewind,
    {
        Place { mark: parser.mark(), offset: parser.stream_mut().position(), file: self.file }
    }

    async fn go<S>(&mut self, parser: &mut GCodeLineParser<S>, place: Place) -> Result<(), u8>
    where
        S: async_gcode::ByteStream<Item = Result<u8, async_gcode::Error>> + Rewind,
    {
        if place.file != self.file {
            let name = usize::from(place.file).checked_sub(1).and_then(|k| self.files.get(k));
            if !parser.stream_mut().select(name.map(|name| name.as_str())).await {
                return Err(error::FLOW);
            }
            self.file = place.file;
        }
        parser.stream_mut().rewind(place.offset);
        parser.rewind(place.mark);
        Ok(())
    }

    /// The beginning of a file of [MACROS], if it is there. The input stays where it is
    async fn file_place<S>(&mut self, parser: &mut GCodeLineParser<S>, name: &str) -> Result<Option<Place>, u8>
    where
        S: async_gcode::ByteStream<Item = Result<u8, async_gcode::Error>> + Rewind,
    {
        let mut index = self.files.iter().position(|known| known.as_str() == name);
        if index.is_none() {
            let here = self.place(parser);
            if !parser.stream_mut().select(Some(name)).await {
                return Ok(None);
            }
            let name = FileName::try_from(name).map_err(|_| error::FLOW)?;
            let slot = match self.files.push(name.clone()) {
                Ok(()) => self.files.len() - 1,
                // In place of one that no call is in
                Err(_) => {
                    let used = |k: usize| {
                        let k = k as u8 + 1;
                        self.file == k || self.frames.iter().any(|f| f.place.file == k || f.body.file == k)
                    };
                    let slot = (0..FILES).find(|k| !used(*k)).ok_or(error::TOO_DEEP)?;
                    self.subroutines.retain(|(_, from, body)| usize::from(*from) != slot + 1 && usize::from(body.file) != slot + 1);
                    if let Some(file) = self.files.get_mut(slot) {
                        *file = name;
                    }
                    slot
                }
            };
            // Back to where it was
            self.file = NOWHERE;
            self.go(parser, here).await?;
            index = Some(slot);
        }
        Ok(index.map(|k| Place { file: k as u8 + 1, ..Place::default() }))
    }

    /// Where a subroutine begins in the file it is in: after its first line, or its first one
    async fn body<S>(&mut self, parser: &mut GCodeLineParser<S>, label: Key) -> Result<Place, u8>
    where
        S: async_gcode::ByteStream<Item = Result<u8, async_gcode::Error>> + Rewind,
    {
        let first = Place { file: self.file, ..Place::default() };
        self.go(parser, first).await?;
        Ok(match find(parser, label, &[Word::Sub, Word::Label]).await {
            Ok(_) => self.place(parser),
            Err(_) => first,
        })
    }

    /// The macro of an `M6`, when there is one: what its block does before it
    async fn change_tool<S>(&mut self, parser: &mut GCodeLineParser<S>, block: &Block) -> Option<Block>
    where
        S: async_gcode::ByteStream<Item = Result<u8, async_gcode::Error>> + Rewind,
    {
        // Within the macro, `M6` is the one of the firmware
        if self.change != Change::No {
            return None;
        }
        let first = parser.interpreter().await.before_change(block)?;
        self.file_place(parser, "m6.ngc").await.ok().flatten()?;
        self.pending = Some(block.clone().changed());
        self.change = Change::Due;
        Some(first)
    }

    /// The next command of the program, its flow control followed. A line of it is given as an empty
    /// block, for the job to see whether it goes on
    pub async fn next<S>(
        &mut self,
        parser: &mut GCodeLineParser<S>,
        channel: CommChannel,
    ) -> Result<GCodeCmd, GCodeLineParserError>
    where
        S: async_gcode::ByteStream<Item = Result<u8, async_gcode::Error>> + Rewind,
    {
        let here = self.place(parser);
        if self.change == Change::Done {
            self.change = Change::No;
            if let Some(block) = self.pending.take() {
                return Ok(GCodeCmd::new(parser.get_line(), None, GCodeValue::Block(block)));
            }
        }
        if self.change == Change::Due {
            self.change = Change::Running;
            let level = parser.level + 1;
            return match self.call(parser, M6, "m6.ngc", 1, &[], level, true).await {
                Ok(()) => Ok(GCodeCmd::new(parser.get_line(), None, GCodeValue::Block(Block::new()))),
                Err(code) => Err(GCodeLineParserError::Flow(here.mark.line, code)),
            };
        }
        let followed = match parser.next_gcode(channel).await {
            // The end of a macro file is that of its call
            Err(GCodeLineParserError::EOF)
                if self.frames.last().is_some_and(|f| matches!(f.kind, Kind::Call(_)) && f.body.file == self.file && f.place.file != self.file) =>
            {
                if !parser.stream_mut().is_whole() {
                    return Err(GCodeLineParserError::FatalError);
                }
                self.end_call(parser, None).await
            }
            Err(GCodeLineParserError::Flow(..)) if parser.in_flow_line => self.follow(parser, here).await,
            // The line of the block without its end
            Err(GCodeLineParserError::EOF) if let Some(open) = self.frames.last() => {
                let after = u32::from(!matches!(open.kind, Kind::If | Kind::While));
                return Err(GCodeLineParserError::Flow(open.place.mark.line.saturating_sub(after), error::FLOW));
            }
            Ok(gc) => match &gc.value {
                GCodeValue::Block(block) => match block.jump() {
                    Some(jump) => self.jump(parser, jump, block).await,
                    None => {
                        return Ok(match self.change_tool(parser, block).await {
                            Some(first) => GCodeCmd::new(gc.order_num, None, GCodeValue::Block(first)),
                            None => gc,
                        });
                    }
                },
                _ => return Ok(gc),
            },
            other => return other,
        };
        // A loop without moves waits for nothing: the other tasks run too
        embassy_futures::yield_now().await;
        parser.drop_message();
        match followed {
            Ok(()) if self.ended => Err(GCodeLineParserError::EOF),
            Ok(()) => Ok(GCodeCmd::new(parser.get_line(), None, GCodeValue::Block(Block::new()))),
            Err(code) => Err(GCodeLineParserError::Flow(here.mark.line, code)),
        }
    }

    async fn follow<S>(&mut self, parser: &mut GCodeLineParser<S>, here: Place) -> Result<(), u8>
    where
        S: async_gcode::ByteStream<Item = Result<u8, async_gcode::Error>> + Rewind,
    {
        let line = read_line(parser).await?;
        let label = line.label;
        if !matches!(line.word, Word::Call | Word::Return | Word::EndSub | Word::If | Word::ElseIf | Word::While | Word::Repeat)
            && parser.expression().len() > line.arguments
        {
            return Err(error::FLOW);
        }
        match line.word {
            Word::Label => Ok(()),
            // Not called: it is not for now
            Word::Sub => {
                let body = self.place(parser);
                self.know(label, body);
                find(parser, label, &[Word::EndSub]).await.map(|_| ())
            }
            Word::Call => {
                let mut name = FileName::new();
                let text = parser.expression();
                // `<name>`, or a number
                let text = match text.strip_prefix(b"<") {
                    Some(name) => name.split(|b| *b == b'>').next().unwrap_or(&[]),
                    None => text.get(..text.iter().position(|b| !b.is_ascii_digit()).unwrap_or(0)).unwrap_or(&[]),
                };
                // One that does not fit, or `o#1 call`, is not a file
                let whole = core::str::from_utf8(text).is_ok_and(|t| !t.is_empty() && name.push_str(t).is_ok())
                    && name.push_str(".ngc").is_ok();
                if !whole {
                    name.clear();
                }
                let level = self.arguments(parser, line.arguments).await?;
                self.call(parser, label, &name, 1, &[Word::Sub], level, false).await
            }
            Word::Return | Word::EndSub => {
                // A `return` ends the call it is in, whatever its label
                if !self.frames.iter().rev().find(|f| matches!(f.kind, Kind::Call(_)))
                    .is_some_and(|f| line.word == Word::Return || f.label == label)
                {
                    return Err(error::FLOW);
                }
                let value = match parser.expression().len() > line.arguments {
                    true => Some(condition(parser, line).await?),
                    false => None,
                };
                self.end_call(parser, value).await
            }
            Word::If => {
                let mut runs = !condition(parser, line).await?.is_zero();
                while !runs {
                    let next = find(parser, label, &[Word::ElseIf, Word::Else, Word::EndIf]).await?;
                    match next.word {
                        Word::ElseIf => runs = !condition(parser, next).await?.is_zero(),
                        Word::Else => runs = true,
                        _ => return Ok(()),
                    }
                }
                self.push(label, Kind::If, here)
            }
            // The branch that ran ends here
            Word::ElseIf | Word::Else => {
                self.pop(label, Kind::If)?;
                find(parser, label, &[Word::EndIf]).await.map(|_| ())
            }
            Word::EndIf => self.pop(label, Kind::If).map(|_| ()),
            Word::While => {
                let runs = !condition(parser, line).await?.is_zero();
                match self.top(label, Kind::Do) {
                    Some(block) if runs => {
                        self.go(parser, block.place).await
                    }
                    Some(_) => self.pop(label, Kind::Do).map(|_| ()),
                    None if runs => self.push(label, Kind::While, here),
                    None => find(parser, label, &[Word::EndWhile]).await.map(|_| ()),
                }
            }
            Word::EndWhile => {
                let block = self.pop(label, Kind::While)?;
                self.go(parser, block.place).await
            }
            Word::Do => {
                let body = self.place(parser);
                self.push(label, Kind::Do, body)
            },
            Word::Repeat => {
                let times = condition(parser, line).await?.round().to_i32().unwrap_or(0);
                match u32::try_from(times) {
                    Ok(times @ 1..) => {
                        let body = self.place(parser);
                        self.push(label, Kind::Repeat(times), body)
                    }
                    _ => find(parser, label, &[Word::EndRepeat]).await.map(|_| ()),
                }
            }
            Word::EndRepeat => self.end_repeat(parser, label).await,
            Word::Break => {
                match self.unwind(label)?.kind {
                    Kind::While => find(parser, label, &[Word::EndWhile]).await?,
                    Kind::Do => find(parser, label, &[Word::While]).await?,
                    _ => find(parser, label, &[Word::EndRepeat]).await?,
                };
                self.frames.pop();
                Ok(())
            }
            Word::Continue => {
                let block = self.unwind(label)?;
                match block.kind {
                    Kind::While => {
                        self.frames.pop();
                        self.go(parser, block.place).await?;
                    }
                    Kind::Do => {
                        let end = find(parser, label, &[Word::While]).await?;
                        if condition(parser, end).await?.is_zero() {
                            self.frames.pop();
                        } else {
                            self.go(parser, block.place).await?;
                        }
                    }
                    _ => {
                        find(parser, label, &[Word::EndRepeat]).await?;
                        return self.end_repeat(parser, label).await;
                    }
                }
                Ok(())
            }
        }
    }

    /// `M98`, `G65`, `M100` to `M199` or `M99`
    async fn jump<S>(&mut self, parser: &mut GCodeLineParser<S>, jump: Result<Jump, u8>, block: &Block) -> Result<(), u8>
    where
        S: async_gcode::ByteStream<Item = Result<u8, async_gcode::Error>> + Rewind,
    {
        // Without arguments, it sees no parameter of its caller either, as any other call
        let level = parser.level + 1;
        let jump = jump?;
        match jump {
            Jump::Return => {}
            Jump::Call { arguments: false, .. } => parser.interpreter().await.params.drop_from(level),
            _ => pass_arguments(&mut *parser.interpreter().await, block, level)?,
        }
        let mut name = FileName::new();
        match jump {
            Jump::Call { times: 0, .. } => Ok(()),
            Jump::Call { number, times, arguments } => {
                let _ = core::fmt::write(&mut name, format_args!("{number}.ngc"));
                let begins = &[Word::Sub, Word::Label];
                self.call(parser, Key::number(number), &name, times.into(), begins, level, arguments).await
            }
            Jump::User(code) => {
                let _ = core::fmt::write(&mut name, format_args!("m{code}.ngc"));
                self.call(parser, user_label(code), &name, 1, &[], level, true).await
            }
            Jump::Return if self.frames.iter().any(|f| matches!(f.kind, Kind::Call(_))) => self.end_call(parser, None).await,
            // At the end of a program: it begins again, until it is stopped
            Jump::Return => {
                self.frames.clear();
                self.go(parser, Place::default()).await
            }
        }
    }

    /// The arguments of a call, already as the first parameters of its level
    async fn arguments<S>(&self, parser: &mut GCodeLineParser<S>, mut at: usize) -> Result<u8, u8>
    where
        S: async_gcode::ByteStream<Item = Result<u8, async_gcode::Error>>,
    {
        let (caller, level) = (parser.level, parser.level + 1);
        let mut machine = parser.interpreter().await;
        // Those of a call that failed
        machine.params.drop_from(level);
        let mut n = 1;
        while let Some(rest) = parser.expression().get(at..).filter(|rest| !rest.is_empty()) {
            if n > ARGUMENTS || !rest.starts_with(b"[") {
                return Err(error::FLOW);
            }
            let (value, len) = params::first_value(rest, params::Scope { machine: &machine, level: caller })?;
            machine.params.set(Key::number(n), value, level)?;
            at += len;
            n += 1;
        }
        Ok(level)
    }

    /// The subroutine `label` that begins with one of `begins` in this file (without any, it is not looked
    /// for), or the macro file `name`
    #[allow(clippy::too_many_arguments)]
    async fn call<S>(
        &mut self,
        parser: &mut GCodeLineParser<S>,
        label: Key,
        name: &str,
        times: u32,
        begins: &[Word],
        level: u8,
        keeps: bool,
    ) -> Result<(), u8>
    where
        S: async_gcode::ByteStream<Item = Result<u8, async_gcode::Error>> + Rewind,
    {
        let back = self.place(parser);
        let known = self.subroutines.iter().find(|(known, from, _)| *known == label && *from == self.file);
        let body = match known.map(|(_, _, body)| *body) {
            Some(body) => body,
            None => {
                let first = Place { file: self.file, ..Place::default() };
                self.go(parser, first).await?;
                let body = if !begins.is_empty() && find(parser, label, begins).await.is_ok() {
                    self.place(parser)
                } else {
                    let missing = if begins.is_empty() { super::rs274::error::UNSUPPORTED } else { error::FLOW };
                    let file = if name.is_empty() { None } else { self.file_place(parser, name).await? };
                    self.go(parser, file.ok_or(missing)?).await?;
                    self.body(parser, label).await?
                };
                if self.subroutines.is_full() {
                    self.subroutines.remove(0);
                }
                let _ = self.subroutines.push((label, back.file, body));
                body
            }
        };
        let frame = Frame { label, kind: Kind::Call(times), place: back, body, keeps };
        self.frames.push(frame).map_err(|_| error::TOO_DEEP)?;
        parser.level = level;
        self.go(parser, body).await
    }

    /// The end of the last call, with what is within it
    async fn end_call<S>(&mut self, parser: &mut GCodeLineParser<S>, value: Option<Real>) -> Result<(), u8>
    where
        S: async_gcode::ByteStream<Item = Result<u8, async_gcode::Error>> + Rewind,
    {
        let frame = loop {
            let frame = self.frames.pop().ok_or(error::FLOW)?;
            if let Kind::Call(times) = frame.kind {
                break Frame { kind: Kind::Call(times.saturating_sub(1)), ..frame };
            }
        };
        let level = parser.level;
        {
            let mut machine = parser.interpreter().await;
            if !frame.keeps || frame.kind == Kind::Call(0) {
                machine.params.drop_from(level);
            }
            let returned = if value.is_some() { hwa::math::ONE } else { hwa::math::ZERO };
            machine.params.set(const { Key::name(b"_value") }, value.unwrap_or(hwa::math::ZERO), 0)?;
            machine.params.set(const { Key::name(b"_value_returned") }, returned, 0)?;
        }
        if frame.kind != Kind::Call(0) && self.frames.push(frame).is_ok() {
            return self.go(parser, frame.body).await;
        }
        parser.level = level.saturating_sub(1);
        if frame.place.file == NOWHERE {
            self.ended = true;
            return Ok(());
        }
        if self.change == Change::Running && frame.label == M6 {
            self.change = Change::Done;
        }
        self.go(parser, frame.place).await
    }

    async fn end_repeat<S>(&mut self, parser: &mut GCodeLineParser<S>, label: Key) -> Result<(), u8>
    where
        S: async_gcode::ByteStream<Item = Result<u8, async_gcode::Error>> + Rewind,
    {
        let Some(Frame { label: last, kind: Kind::Repeat(times), place, .. }) = self.frames.last_mut() else {
            return Err(error::FLOW);
        };
        if *last != label {
            return Err(error::FLOW);
        }
        *times -= 1;
        let (more, place) = (*times > 0, *place);
        if more {
            return self.go(parser, place).await;
        }
        self.frames.pop();
        Ok(())
    }

    fn know(&mut self, label: Key, body: Place) {
        if !self.subroutines.iter().any(|(known, from, _)| *known == label && *from == self.file) {
            let _ = self.subroutines.push((label, self.file, body));
        }
    }

    fn push(&mut self, label: Key, kind: Kind, place: Place) -> Result<(), u8> {
        self.frames.push(Frame { label, kind, place, body: Place::default(), keeps: false }).map_err(|_| error::TOO_DEEP)
    }

    fn top(&self, label: Key, kind: Kind) -> Option<Frame> {
        self.frames.last().filter(|f| f.label == label && f.kind == kind).copied()
    }

    fn pop(&mut self, label: Key, kind: Kind) -> Result<Frame, u8> {
        let frame = self.top(label, kind).ok_or(error::FLOW)?;
        self.frames.pop();
        Ok(frame)
    }

    /// The loop `label` of this call, once out of the blocks within it
    fn unwind(&mut self, label: Key) -> Result<Frame, u8> {
        while let Some(frame) = self.frames.last() {
            match frame.kind {
                Kind::Call(_) => break,
                Kind::If => {}
                _ if frame.label == label => return Ok(*frame),
                _ => {}
            }
            self.frames.pop();
        }
        Err(error::FLOW)
    }
}

/// The label of the macro of `M100` to `M199`
pub fn user_label(code: u8) -> Key {
    let digit = |unit: u8| b'0' + code / unit % 10;
    Key::name(&[b'm', digit(100), digit(10), digit(1)])
}

/// The arguments of a block (`G65`, `M100`...), as the first parameters of a level
pub fn pass_arguments(machine: &mut super::rs274::Interpreter, block: &Block, level: u8) -> Result<(), u8> {
    machine.params.drop_from(level);
    block.arguments().try_for_each(|(n, value)| machine.params.set(Key::number(n), value, level))
}

/// The next line of `label` with one of `words`: what is before it does not run
async fn find<S>(parser: &mut GCodeLineParser<S>, label: Key, words: &[Word]) -> Result<Line, u8>
where
    S: async_gcode::ByteStream<Item = Result<u8, async_gcode::Error>>,
{
    let mut lines = 0u8;
    loop {
        if parser.next_flow_line().await.ok_or(error::FLOW)?
            && let Ok(line) = read_line(parser).await
            && line.label == label
            && words.contains(&line.word)
        {
            return Ok(line);
        }
        lines = lines.wrapping_add(1);
        if lines.is_multiple_of(64) {
            embassy_futures::yield_now().await;
        }
    }
}

/// The flow control line the parser has just read
async fn read_line<S>(parser: &mut GCodeLineParser<S>) -> Result<Line, u8>
where
    S: async_gcode::ByteStream<Item = Result<u8, async_gcode::Error>>,
{
    let text = parser.expression();
    let after = |label: Key, at: usize| {
        let rest = text.get(at..).unwrap_or(&[]);
        let letters = rest.get(..rest.iter().position(|b| !b.is_ascii_lowercase()).unwrap_or(rest.len())).unwrap_or(&[]);
        let word = match letters.is_empty() {
            true => Word::Label,
            false => WORDS.iter().find(|(name, _)| *name == letters).map(|(_, word)| *word).ok_or(error::FLOW)?,
        };
        Ok(Line { label, word, arguments: at + letters.len() })
    };
    if text.first() == Some(&b'<') {
        let end = text.iter().position(|b| *b == b'>').ok_or(error::FLOW)?;
        return after(Key::name(text.get(1..end).unwrap_or(&[])), end + 1);
    }
    let machine = parser.interpreter().await;
    let (number, len) = params::first_value(text, params::Scope { machine: &machine, level: parser.level })?;
    let number = params::index(number).and_then(|n| u16::try_from(n).ok()).ok_or(error::FLOW)?;
    after(Key::number(number), len)
}

/// The value of a flow control line, the only one
async fn condition<S>(parser: &mut GCodeLineParser<S>, line: Line) -> Result<Real, u8>
where
    S: async_gcode::ByteStream<Item = Result<u8, async_gcode::Error>>,
{
    let text = parser.expression().get(line.arguments..).unwrap_or(&[]);
    if !text.starts_with(b"[") {
        return Err(error::FLOW);
    }
    let machine = parser.interpreter().await;
    params::value(text, params::Scope { machine: &machine, level: parser.level })
}
