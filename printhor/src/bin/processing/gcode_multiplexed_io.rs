//! Input Multiplexer
//!
//! This feature is a bit inefficient and could be improved leveraging macros
//! because currently useless polls are performed in disabled channels
use crate::{hwa, processing};

use embassy_futures::select::Either3;

/// Longest line stored while writing a file (M28): Marlin's `MAX_CMD_SIZE`
#[cfg(feature = "with-sd-card")]
pub const RAW_LINE_SIZE: usize = 96;

/// What a channel delivered
pub enum InputEvent {
    /// A G-code to execute
    GCode(Result<processing::GCodeCmd, processing::GCodeLineParserError>),
    /// A line to store (the channel is writing a file, see [GCodeMultiplexedInputStream::start_capture]):
    /// the range of its content in [GCodeMultiplexedInputStream::raw_line]
    #[cfg(feature = "with-sd-card")]
    Raw(Result<core::ops::Range<usize>, processing::GCodeLineParserError>),
}

/// Reads the next G-code of a channel, or its next raw line when it is given the raw buffer
#[cfg(any(
    feature = "with-serial-usb",
    feature = "with-serial-port-1",
    host_port_2
))]
async fn next_of<S>(
    parser: &mut processing::GCodeLineParser<S>,
    channel: hwa::CommChannel,
    #[cfg(feature = "with-sd-card")] raw: Option<&mut [u8]>,
) -> InputEvent
where
    S: async_gcode::ByteStream<Item = Result<u8, async_gcode::Error>>,
{
    #[cfg(feature = "with-sd-card")]
    if let Some(buf) = raw {
        return InputEvent::Raw(parser.next_raw_line(buf).await);
    }
    InputEvent::GCode(parser.next_gcode(channel).await)
}

/// The next command of a host channel, or, while a line of it waits for its turn (`held`), only the real-time
/// commands of its host (see [ReadAhead::real_time])
#[cfg(any(
    feature = "with-serial-usb",
    feature = "with-serial-port-1",
    host_port_2
))]
async fn next_or_real_time(
    held: bool,
    busy: bool,
    parser: &mut processing::GCodeLineParser<GCodeInputStream>,
    channel: hwa::CommChannel,
    #[cfg(feature = "with-sd-card")] raw: Option<&mut [u8]>,
) -> InputEvent {
    #[cfg(feature = "dialect-rs274ngc")]
    {
        #[cfg(feature = "with-sd-card")]
        let storing = raw.is_some();
        #[cfg(not(feature = "with-sd-card"))]
        let storing = false;
        // A line whose values depend on what runs (`#1=#5063` after a `G38.2`) is not read before it ends
        let waits = cfg!(feature = "with-gcode-params") && busy && !held;
        if (held || waits) && !storing && processing::rs274::enabled(channel) {
            use embassy_futures::select::{Either, select};
            let turn = async {
                match waits {
                    true => TURN.wait().await,
                    false => core::future::pending().await,
                }
            };
            if let Either::First(Some(byte)) = select(parser.stream_mut().real_time(waits), turn).await {
                let value = match byte {
                    b'?' => processing::GCodeValue::Status,
                    byte => processing::GCodeValue::RealTime(byte),
                };
                return InputEvent::GCode(Ok(processing::GCodeCmd::new(parser.get_line(), None, value)));
            }
        }
        let _ = busy;
    }
    #[cfg(not(feature = "dialect-rs274ngc"))]
    let _ = busy;
    let next = next_of(parser, channel,
        #[cfg(feature = "with-sd-card")]
        raw,
    );
    unless_held(held, next).await
}

/// The command that ran ended: the lines that waited for it to be read are read
#[cfg(feature = "dialect-rs274ngc")]
pub static TURN: embassy_sync::signal::Signal<embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex, ()> =
    embassy_sync::signal::Signal::new();

/// `future`, or never when `held`
#[cfg(any(
    feature = "with-serial-usb",
    feature = "with-serial-port-1",
    host_port_2
))]
async fn unless_held<F: core::future::Future>(held: bool, future: F) -> F::Output {
    match held {
        true => core::future::pending().await,
        false => future.await,
    }
}

/// The bytes read ahead of a host channel (see [ReadAhead]): the buffer `$I` reports. Longer than any
/// line of a host (Marlin's `MAX_CMD_SIZE` is 96)
#[cfg(any(
    feature = "with-serial-usb",
    feature = "with-serial-port-1",
    host_port_2
))]
const READ_AHEAD: usize = 128;

/// The input of a host channel, read ahead of its parser: a line is only given to it once it is whole.
/// The parser then never waits in the middle of one, where dropping it (another channel delivered
/// first, see [GCodeMultiplexedInputStream::next_gcode_except]) lost the words already read: a line of
/// more than 64 bytes comes in two USB packets, and its second half was read as a line of its own.
///
/// The hosts of GRBL send as many lines as its buffer takes ([READ_AHEAD], what `$I` reports), without
/// waiting for the `ok` of each one: a real-time command comes behind them, and it can not wait for them
/// (a `~` may be what the command that runs waits for)
#[cfg(any(
    feature = "with-serial-usb",
    feature = "with-serial-port-1",
    host_port_2
))]
pub struct ReadAhead<S> {
    stream: S,
    ahead: [u8; READ_AHEAD],
    /// The first byte read ahead, and how many
    first: u8,
    len: u8,
    /// How many of them the parser can have: whole lines
    ready: u8,
    /// The comment the last byte read ahead is in, by the byte that opened it (`(` or `;`), or 0
    #[cfg(feature = "dialect-rs274ngc")]
    comment: u8,
}

#[cfg(any(
    feature = "with-serial-usb",
    feature = "with-serial-port-1",
    host_port_2
))]
impl<S> ReadAhead<S>
where
    S: async_gcode::ByteStream<Item = Result<u8, async_gcode::Error>>,
{
    pub const fn new(stream: S) -> Self {
        Self {
            stream,
            ahead: [0; READ_AHEAD],
            first: 0,
            len: 0,
            ready: 0,
            #[cfg(feature = "dialect-rs274ngc")]
            comment: 0,
        }
    }

    /// The next byte of a whole line. It can be dropped at any time: nothing read is lost
    async fn next(&mut self) -> Option<Result<u8, async_gcode::Error>> {
        while self.ready == 0 {
            // A line that does not fit: given as it comes
            if usize::from(self.len) >= READ_AHEAD {
                self.ready = self.len;
                break;
            }
            // Without a byte (disconnected, or an empty USB packet) the line may still go on
            let byte = match self.stream.next().await? {
                Ok(byte) => byte,
                Err(e) => return Some(Err(e)),
            };
            // The real-time commands between two lines have no end of line
            let alone = self.len == 0 && matches!(byte, b'?' | b'!' | b'~' | 0x18 | 0x80..);
            self.push(byte);
            if alone {
                self.ready = self.len;
            }
        }
        let byte = self.ahead.get(usize::from(self.first)).copied().unwrap_or(b'\n');
        self.first = (self.first + 1) % READ_AHEAD as u8;
        self.len = self.len.saturating_sub(1);
        self.ready = self.ready.saturating_sub(1);
        Some(Ok(byte))
    }

    /// Keeps a byte read (there is room for it)
    fn push(&mut self, byte: u8) {
        let last = (usize::from(self.first) + usize::from(self.len)) % READ_AHEAD;
        if let Some(slot) = self.ahead.get_mut(last) {
            *slot = byte;
            self.len += 1;
        }
        if matches!(byte, b'\r' | b'\n') {
            self.ready = self.len;
        }
    }

    /// Whether the last line read is not whole yet
    const fn is_halfway(&self) -> bool {
        self.len > self.ready
    }

    /// Drops the line that is not whole yet
    fn forget_halfway(&mut self) {
        self.len = self.ready;
    }

    /// Whether the first line read ahead is whole and does not depend on any parameter
    #[cfg(feature = "dialect-rs274ngc")]
    fn has_plain_line(&self) -> bool {
        for k in 0..usize::from(self.len) {
            match self.ahead.get((usize::from(self.first) + k) % READ_AHEAD) {
                // Also a message with their values
                Some(b'#' | b'[' | b'(') => return false,
                // The end of the line before it, `\r\n`
                Some(b'\n') if k == 0 => {}
                Some(b'\r' | b'\n') => return true,
                _ => {}
            }
        }
        false
    }

    /// The next real-time command (or `?`): what comes before it waits for the parser. Only between
    /// two lines of the parser. With the buffer full it reads no further, never ends. A soft reset
    /// drops the lines waiting, as GRBL. It can be dropped at any time: nothing read is lost. With `plain`
    /// it also ends, without any, when there is a line to read that does not depend on what runs
    #[cfg(feature = "dialect-rs274ngc")]
    async fn real_time(&mut self, plain: bool) -> Option<u8> {
        if self.len == 0 {
            self.comment = 0;
        }
        if plain && self.has_plain_line() {
            return None;
        }
        while usize::from(self.len) < READ_AHEAD {
            let Some(Ok(byte)) = self.stream.next().await else {
                // Disconnected: whoever reads the next line finds it out
                break;
            };
            match (self.comment, byte) {
                (_, 0x18) => {
                    self.len = 0;
                    self.ready = 0;
                    return Some(byte);
                }
                // Not those of a comment, neither the text in UTF-8
                (0, b'?' | b'!' | b'~' | 0x80..) => return Some(byte),
                (0, b'(' | b';') => self.comment = byte,
                (_, b'\r' | b'\n') | (b'(', b')') => self.comment = 0,
                _ => {}
            }
            self.push(byte);
            if plain && matches!(byte, b'\r' | b'\n') && self.has_plain_line() {
                return None;
            }
        }
        core::future::pending().await
    }
}

/// The input stream of every G-code parser: the host channels and the print job (an SD card file).
///
/// All of them share this type so that the G-code parser (~6 KB of flash per stream type) is
/// instantiated once instead of once per stream type. The cost is a `match` per byte and every
/// parser holds the largest stream: with a print job, its stream (the 512 bytes block buffer),
/// ~0.9 KB more of RAM per host channel parser.
#[cfg(any(
    feature = "with-serial-usb",
    feature = "with-serial-port-1",
    host_port_2,
    feature = "with-print-job"
))]
pub enum GCodeInputStream {
    #[cfg(feature = "with-serial-usb")]
    SerialUsb(ReadAhead<hwa::types::SerialUsbInputStream>),
    #[cfg(feature = "with-serial-port-1")]
    SerialPort1(ReadAhead<hwa::types::SerialPort1InputStream>),
    #[cfg(host_port_2)]
    SerialPort2(ReadAhead<hwa::types::SerialPort2InputStream>),
    /// The file of the print job
    #[cfg(feature = "with-print-job")]
    PrintJob(hwa::types::PrintJobStream),
}

#[cfg(any(
    feature = "with-serial-usb",
    feature = "with-serial-port-1",
    host_port_2,
    feature = "with-print-job"
))]
impl async_gcode::ByteStream for GCodeInputStream {
    type Item = Result<u8, async_gcode::Error>;

    async fn next(&mut self) -> Option<Self::Item> {
        match self {
            #[cfg(feature = "with-serial-usb")]
            Self::SerialUsb(s) => s.next().await,
            #[cfg(feature = "with-serial-port-1")]
            Self::SerialPort1(s) => s.next().await,
            #[cfg(host_port_2)]
            Self::SerialPort2(s) => s.next().await,
            #[cfg(feature = "with-print-job")]
            Self::PrintJob(s) => s.next().await,
        }
    }

    async fn recovery_check(&mut self) {
        match self {
            #[cfg(feature = "with-serial-usb")]
            Self::SerialUsb(s) => {
                s.forget_halfway();
                s.stream.recovery_check().await
            }
            #[cfg(feature = "with-serial-port-1")]
            Self::SerialPort1(s) => {
                s.forget_halfway();
                s.stream.recovery_check().await
            }
            #[cfg(host_port_2)]
            Self::SerialPort2(s) => {
                s.forget_halfway();
                s.stream.recovery_check().await
            }
            #[cfg(feature = "with-print-job")]
            Self::PrintJob(s) => s.recovery_check().await,
        }
    }
}

#[cfg(any(feature = "with-serial-usb", feature = "with-serial-port-1", host_port_2))]
impl GCodeInputStream {
    /// Whether a line of a host is not whole yet
    const fn is_halfway(&self) -> bool {
        match self {
            #[cfg(feature = "with-serial-usb")]
            Self::SerialUsb(s) => s.is_halfway(),
            #[cfg(feature = "with-serial-port-1")]
            Self::SerialPort1(s) => s.is_halfway(),
            #[cfg(host_port_2)]
            Self::SerialPort2(s) => s.is_halfway(),
            #[cfg(feature = "with-print-job")]
            Self::PrintJob(_) => false,
        }
    }
}

#[cfg(all(
    feature = "dialect-rs274ngc",
    any(feature = "with-serial-usb", feature = "with-serial-port-1", host_port_2)
))]
impl GCodeInputStream {
    /// The next real-time command of a host (see [ReadAhead::real_time])
    async fn real_time(&mut self, plain: bool) -> Option<u8> {
        match self {
            #[cfg(feature = "with-serial-usb")]
            Self::SerialUsb(s) => s.real_time(plain).await,
            #[cfg(feature = "with-serial-port-1")]
            Self::SerialPort1(s) => s.real_time(plain).await,
            #[cfg(host_port_2)]
            Self::SerialPort2(s) => s.real_time(plain).await,
            #[cfg(feature = "with-print-job")]
            Self::PrintJob(_) => core::future::pending().await,
        }
    }
}

/// Only the program of the SD card can be gone back in
#[cfg(all(feature = "with-gcode-params", feature = "with-print-job"))]
impl processing::flow::Rewind for GCodeInputStream {
    fn position(&self) -> u32 {
        #[allow(irrefutable_let_patterns)]
        if let Self::PrintJob(s) = self { s.position() } else { 0 }
    }

    fn rewind(&mut self, position: u32) {
        #[allow(irrefutable_let_patterns)]
        if let Self::PrintJob(s) = self {
            s.rewind(position);
        }
    }

    async fn select(&mut self, file: Option<&str>) -> bool {
        #[allow(irrefutable_let_patterns)]
        let Self::PrintJob(s) = self else {
            return false;
        };
        let Some(name) = file else {
            return s.select(None).await;
        };
        let path = processing::LineBuf::<48>::from_fmt(format_args!("{}{}", processing::flow::MACROS, name));
        s.select(Some(path.as_str())).await
    }

    fn is_whole(&self) -> bool {
        #[allow(irrefutable_let_patterns)]
        if let Self::PrintJob(s) = self { s.is_whole() } else { true }
    }
}

// Utility to accept a common gcode stream from multiple sources
pub struct GCodeMultiplexedInputStream {
    /// The channel whose lines are stored instead of executed (M28), if any
    #[cfg(feature = "with-sd-card")]
    capture: Option<hwa::CommChannel>,
    /// The last raw line of the capturing channel
    #[cfg(feature = "with-sd-card")]
    raw: [u8; RAW_LINE_SIZE],
    #[cfg(feature = "with-serial-usb")]
    serial_usb_line_parser: processing::GCodeLineParser<GCodeInputStream>,
    #[cfg(feature = "with-serial-port-1")]
    serial_port1_line_parser: processing::GCodeLineParser<GCodeInputStream>,
    #[cfg(host_port_2)]
    serial_port2_line_parser: processing::GCodeLineParser<GCodeInputStream>,
}

impl GCodeMultiplexedInputStream {
    pub fn new(
        #[cfg(feature = "with-serial-usb")] serial_usb_rx_stream: hwa::types::SerialUsbInputStream,
        #[cfg(feature = "with-serial-port-1")]
        serial_port1_rx_stream: hwa::types::SerialPort1InputStream,
        #[cfg(host_port_2)]
        serial_port2_rx_stream: hwa::types::SerialPort2InputStream,
    ) -> Self {
        Self {
            #[cfg(feature = "with-sd-card")]
            capture: None,
            #[cfg(feature = "with-sd-card")]
            raw: [0; RAW_LINE_SIZE],
            #[cfg(feature = "with-serial-usb")]
            serial_usb_line_parser: processing::GCodeLineParser::new(GCodeInputStream::SerialUsb(ReadAhead::new(serial_usb_rx_stream)))
                .with_line_number_check(),
            #[cfg(feature = "with-serial-port-1")]
            serial_port1_line_parser: processing::GCodeLineParser::new(GCodeInputStream::SerialPort1(ReadAhead::new(serial_port1_rx_stream)))
                .with_line_number_check(),
            #[cfg(host_port_2)]
            serial_port2_line_parser: processing::GCodeLineParser::new(GCodeInputStream::SerialPort2(ReadAhead::new(serial_port2_rx_stream)))
                .with_line_number_check(),
        }
    }

    /// The lines of `channel` are delivered raw ([InputEvent::Raw]) until [Self::stop_capture]
    #[cfg(feature = "with-sd-card")]
    pub fn start_capture(&mut self, channel: hwa::CommChannel) {
        self.capture = Some(channel);
    }

    #[cfg(feature = "with-sd-card")]
    pub fn stop_capture(&mut self) {
        self.capture = None;
    }

    /// The content of the last raw line ([InputEvent::Raw])
    #[cfg(feature = "with-sd-card")]
    pub fn raw_line(&self, range: core::ops::Range<usize>) -> &[u8] {
        self.raw.get(range).unwrap_or(&[])
    }

    pub async fn next_gcode(&mut self) -> (InputEvent, hwa::CommChannel) {
        self.next_gcode_except(0, 0).await
    }

    /// The bit of a host channel in the mask of [Self::next_gcode_except] (other channels: none)
    pub const fn channel_bit(channel: hwa::CommChannel) -> u8 {
        match channel {
            #[cfg(feature = "with-serial-usb")]
            hwa::CommChannel::SerialUsb => 1,
            #[cfg(feature = "with-serial-port-1")]
            hwa::CommChannel::SerialPort1 => 2,
            #[cfg(host_port_2)]
            hwa::CommChannel::SerialPort2 => 4,
            _ => 0,
        }
    }

    /// The message of the last line of a channel (see [processing::GCodeLineParser::take_message])
    #[cfg(feature = "with-gcode-params")]
    pub async fn take_message(&mut self, channel: hwa::CommChannel) -> Option<processing::LineBuf<128>> {
        match channel {
            #[cfg(feature = "with-serial-usb")]
            hwa::CommChannel::SerialUsb => self.serial_usb_line_parser.take_message().await,
            #[cfg(feature = "with-serial-port-1")]
            hwa::CommChannel::SerialPort1 => self.serial_port1_line_parser.take_message().await,
            #[cfg(host_port_2)]
            hwa::CommChannel::SerialPort2 => self.serial_port2_line_parser.take_message().await,
            _ => None,
        }
    }

    /// The next G-code of the channels not `held` (their bits, see [Self::channel_bit]): of those, only
    /// the real-time commands, with the CNC dialect. While a command of a channel runs (`busy`, its bit), its
    /// lines that depend on it are not read yet, until [TURN]
    pub async fn next_gcode_except(&mut self, held: u8, busy: u8) -> (InputEvent, hwa::CommChannel) {
        let _ = (held, busy);
        // The raw buffer goes to the capturing channel only
        #[cfg(feature = "with-sd-card")]
        let (capture, mut raw) = (self.capture, Some(&mut self.raw[..]));
        #[cfg(feature = "with-sd-card")]
        #[allow(unused_mut, unused_variables)]
        let mut raw_for = move |channel: hwa::CommChannel| {
            if capture == Some(channel) { raw.take() } else { None }
        };
        cfg_if::cfg_if! {
            if #[cfg(feature="with-serial-usb")] {
                let held_f1 = held & Self::channel_bit(hwa::CommChannel::SerialUsb) != 0;
                let f1 = next_or_real_time(held_f1, busy & Self::channel_bit(hwa::CommChannel::SerialUsb) != 0, &mut self.serial_usb_line_parser, hwa::CommChannel::SerialUsb,
                    #[cfg(feature = "with-sd-card")] raw_for(hwa::CommChannel::SerialUsb));
            }
            else {
                let f1 = core::future::pending::<InputEvent>();
            }
        }
        cfg_if::cfg_if! {
            if #[cfg(feature="with-serial-port-1")] {
                let held_f2 = held & Self::channel_bit(hwa::CommChannel::SerialPort1) != 0;
                let f2 = next_or_real_time(held_f2, busy & Self::channel_bit(hwa::CommChannel::SerialPort1) != 0, &mut self.serial_port1_line_parser, hwa::CommChannel::SerialPort1,
                    #[cfg(feature = "with-sd-card")] raw_for(hwa::CommChannel::SerialPort1));
            }
            else {
                let f2 = core::future::pending::<InputEvent>();
            }
        }
        cfg_if::cfg_if! {
            if #[cfg(host_port_2)] {
                let held_f3 = held & Self::channel_bit(hwa::CommChannel::SerialPort2) != 0;
                let f3 = next_or_real_time(held_f3, busy & Self::channel_bit(hwa::CommChannel::SerialPort2) != 0, &mut self.serial_port2_line_parser, hwa::CommChannel::SerialPort2,
                    #[cfg(feature = "with-sd-card")] raw_for(hwa::CommChannel::SerialPort2));
            }
            else {
                let f3 = core::future::pending::<InputEvent>();
            }
        }

        match embassy_futures::select::select3(f1, f2, f3).await {
            Either3::First(_result) => {
                cfg_if::cfg_if! {
                    if #[cfg(feature="with-serial-usb")] {
                        (_result, hwa::CommChannel::SerialUsb)
                    }
                    else {
                        hwa::error!("Unexpectedly got nothing");
                        (InputEvent::GCode(Err(processing::GCodeLineParserError::EOF)), hwa::CommChannel::Internal)
                    }
                }
            }
            Either3::Second(_result) => {
                cfg_if::cfg_if! {
                    if #[cfg(feature="with-serial-port-1")] {
                        (_result, hwa::CommChannel::SerialPort1)
                    }
                    else {
                        hwa::error!("Unexpectedly got nothing");
                        (InputEvent::GCode(Err(processing::GCodeLineParserError::EOF)), hwa::CommChannel::Internal)
                    }
                }
            }
            Either3::Third(_result) => {
                cfg_if::cfg_if! {
                    if #[cfg(host_port_2)] {
                        (_result, hwa::CommChannel::SerialPort2)
                    }
                    else {
                        hwa::error!("Unexpectedly got nothing");
                        (InputEvent::GCode(Err(processing::GCodeLineParserError::EOF)), hwa::CommChannel::Internal)
                    }
                }
            }
        }
    }

    pub fn get_state(&mut self, channel: hwa::CommChannel) -> async_gcode::AsyncParserState {
        /// The state of a parser, that does not know yet of a line that is not whole
        #[cfg(any(feature = "with-serial-usb", feature = "with-serial-port-1", host_port_2))]
        fn state(parser: &mut processing::GCodeLineParser<GCodeInputStream>) -> async_gcode::AsyncParserState {
            match parser.stream_mut().is_halfway() {
                true => async_gcode::AsyncParserState::Segment,
                false => parser.get_state(),
            }
        }
        match channel {
            #[cfg(feature = "with-serial-usb")]
            hwa::CommChannel::SerialUsb => state(&mut self.serial_usb_line_parser),
            #[cfg(feature = "with-serial-port-1")]
            hwa::CommChannel::SerialPort1 => state(&mut self.serial_port1_line_parser),
            #[cfg(host_port_2)]
            hwa::CommChannel::SerialPort2 => state(&mut self.serial_port2_line_parser),
            _ => async_gcode::AsyncParserState::ErrorRecovery,
        }
    }

    #[cfg(feature = "trace-commands")]
    pub fn get_line(&self, channel: hwa::CommChannel) -> u32 {
        match channel {
            #[cfg(feature = "with-serial-usb")]
            hwa::CommChannel::SerialUsb => self.serial_usb_line_parser.get_line(),
            #[cfg(feature = "with-serial-port-1")]
            hwa::CommChannel::SerialPort1 => self.serial_port1_line_parser.get_line(),
            #[cfg(host_port_2)]
            hwa::CommChannel::SerialPort2 => self.serial_port2_line_parser.get_line(),
            _ => 0,
        }
    }

    pub fn get_gcode_line(&self, channel: hwa::CommChannel) -> Option<u32> {
        match channel {
            #[cfg(feature = "with-serial-usb")]
            hwa::CommChannel::SerialUsb => self.serial_usb_line_parser.gcode_line(),
            #[cfg(feature = "with-serial-port-1")]
            hwa::CommChannel::SerialPort1 => self.serial_port1_line_parser.gcode_line(),
            #[cfg(host_port_2)]
            hwa::CommChannel::SerialPort2 => self.serial_port2_line_parser.gcode_line(),
            _ => None,
        }
    }

    pub async fn reset(&mut self, comm_channel: hwa::CommChannel) {
        match comm_channel {
            #[cfg(feature = "with-serial-usb")]
            hwa::CommChannel::SerialUsb => self.serial_usb_line_parser.reset().await,
            #[cfg(feature = "with-serial-port-1")]
            hwa::CommChannel::SerialPort1 => self.serial_port1_line_parser.reset().await,
            #[cfg(host_port_2)]
            hwa::CommChannel::SerialPort2 => self.serial_port2_line_parser.reset().await,
            _ => {}
        }
    }
}

#[cfg(all(feature = "native", feature = "with-serial-usb", test))]
mod tests {
    use super::*;
    use async_gcode::ByteStream;
    use embassy_futures::poll_once;
    use processing::{GCodeLineParser, GCodeLineParserError, GCodeValue};
    use core::task::Poll;
    use std::collections::VecDeque;

    /// The packets of a host, that come one by one: nothing between them
    struct Packets {
        packets: VecDeque<Vec<u8>>,
        current: VecDeque<u8>,
    }

    impl ByteStream for Packets {
        type Item = Result<u8, async_gcode::Error>;

        async fn next(&mut self) -> Option<Self::Item> {
            if let Some(byte) = self.current.pop_front() {
                return Some(Ok(byte));
            }
            // The next one comes after the reader was dropped
            self.current = self.packets.pop_front().unwrap_or_default().into();
            core::future::pending().await
        }

        async fn recovery_check(&mut self) {}
    }

    impl ByteStream for ReadAhead<Packets> {
        type Item = Result<u8, async_gcode::Error>;

        async fn next(&mut self) -> Option<Self::Item> {
            ReadAhead::next(self).await
        }

        async fn recovery_check(&mut self) {
            self.forget_halfway();
        }
    }

    fn parser(packets: &[&[u8]]) -> GCodeLineParser<ReadAhead<Packets>> {
        let packets = packets.iter().map(|packet| packet.to_vec()).collect();
        GCodeLineParser::new(ReadAhead::new(Packets { packets, current: VecDeque::new() })).with_line_number_check()
    }

    /// What is read, dropping the reader each time it has to wait, as when another channel delivers first
    fn read(parser: &mut GCodeLineParser<ReadAhead<Packets>>, polls: usize) -> Vec<Result<processing::GCodeCmd, GCodeLineParserError>> {
        (0..polls)
            .filter_map(|_| match poll_once(parser.next_gcode(hwa::CommChannel::SerialUsb)) {
                Poll::Ready(read) => Some(read),
                Poll::Pending => None,
            })
            .collect()
    }

    /// `N<n> <code>*<checksum>`
    fn numbered(n: u32, code: &str) -> Vec<u8> {
        let line = std::format!("N{n} {code}");
        let sum = line.bytes().fold(0, |sum, byte| sum ^ byte);
        std::format!("{line}*{sum}\n").into_bytes()
    }

    /// A print of a host failed with `ParserError` while a display asked for the temperatures: a line of
    /// more than 64 bytes comes in two USB packets, and the line of the display between them dropped its
    /// first half. Wherever it is cut, the line is read once, whole
    #[cfg(feature = "with-motion")]
    #[test]
    fn a_line_in_two_packets_is_not_lost_when_another_channel_delivers_first() {
        let line = [numbered(19, "G1 X82.2301 Y99.1012 F1200.25"), numbered(20, "G1 X1")].concat();
        for cut in 1..line.len() {
            let (first, second) = line.split_at(cut);
            let mut parser = parser(&[first, second]);
            let commands = read(&mut parser, 6);
            let numbers: Vec<_> = commands.iter().map(|cmd| cmd.as_ref().ok().and_then(|cmd| cmd.line_tag)).collect();
            assert_eq!(numbers, [Some(19), Some(20)], "cut at {cut}: {commands:?}");
            let Ok(GCodeValue::G1(to)) = commands[0].as_ref().map(|cmd| &cmd.value) else {
                panic!("cut at {cut}: {commands:?}");
            };
            assert!(to.x.is_some() && to.f.is_some(), "cut at {cut}");
        }
    }

    /// The next byte, if it does not have to wait
    fn next(stream: &mut ReadAhead<Packets>) -> Option<u8> {
        match poll_once(ReadAhead::next(stream)) {
            Poll::Ready(byte) => byte?.ok(),
            Poll::Pending => None,
        }
    }

    /// The bytes that are not part of a line do not wait for an end of line
    #[test]
    fn a_status_query_does_not_wait_for_the_end_of_a_line() {
        let mut stream = ReadAhead::new(Packets { packets: VecDeque::new(), current: b"?G1".to_vec().into() });
        assert_eq!(next(&mut stream), Some(b'?'));
        assert_eq!(next(&mut stream), None);
        assert!(stream.is_halfway());
    }

    /// A line cut short is forgotten with the reset of a silent channel, and one longer than the buffer
    /// is read as it comes
    #[test]
    fn a_line_cut_short_is_forgotten_and_a_long_one_is_read() {
        let mut short = ReadAhead::new(Packets { packets: VecDeque::new(), current: b"M105\nG1 X1".to_vec().into() });
        for byte in b"M105\n" {
            assert_eq!(next(&mut short), Some(*byte));
        }
        assert_eq!(next(&mut short), None);
        assert!(short.is_halfway());
        short.forget_halfway();
        short.stream.current = b"M114\n".to_vec().into();
        assert_eq!(next(&mut short), Some(b'M'));

        let line: Vec<u8> = core::iter::repeat_n(b'A', 3 * READ_AHEAD + 7).chain([b'\n']).collect();
        let mut long = ReadAhead::new(Packets { packets: VecDeque::new(), current: line.clone().into() });
        for byte in line {
            assert_eq!(next(&mut long), Some(byte));
        }
    }
}
