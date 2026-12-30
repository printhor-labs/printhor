//! An inverter (VFD) at the other end of the second serial port, with the registers of Delta: `2000H` the
//! command, `2001H` the frequency and `2103H` the output frequency, in hundredths of Hz.
use embassy_sync::pipe::Pipe;
use printhor_hwa_common as hwa;
use std::sync::Mutex;
use std::time::Instant;

/// How fast it changes its frequency (Hz/s)
const RAMP: f64 = 1000.0;

static REPLIES: Pipe<hwa::AsyncCsMutexType, 64> = Pipe::new();

struct Drive {
    /// Hz
    set: f64,
    /// 1 forward, -1 reverse, 0 stopped
    run: i8,
    /// Hz, negative in reverse
    output: f64,
    at: Option<Instant>,
    mute: bool,
    tripped: bool,
}

static DRIVE: Mutex<Drive> =
    Mutex::new(Drive { set: 0.0, run: 0, output: 0.0, at: None, mute: false, tripped: false });

fn with<R>(f: impl FnOnce(&mut Drive) -> R) -> R {
    let mut drive = DRIVE.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
    let now = Instant::now();
    let dt = drive.at.replace(now).map_or(0.0, |at| (now - at).as_secs_f64());
    let target = if drive.tripped { 0.0 } else { drive.set * f64::from(drive.run) };
    let step = (target - drive.output).clamp(-RAMP * dt, RAMP * dt);
    drive.output += step;
    f(&mut drive)
}

/// The output frequency (Hz, negative in reverse)
pub fn output() -> f64 {
    with(|d| d.output)
}

/// It does not answer any more (its cable)
pub fn set_mute(mute: bool) {
    with(|d| d.mute = mute);
}

/// It cut its output by itself (an overload)
pub fn set_tripped(tripped: bool) {
    with(|d| d.tripped = tripped);
}

fn crc(bytes: &[u8]) -> [u8; 2] {
    let mut crc = 0xffffu16;
    for b in bytes {
        crc ^= u16::from(*b);
        for _ in 0..8 {
            crc = if crc & 1 != 0 { crc >> 1 ^ 0xa001 } else { crc >> 1 };
        }
    }
    crc.to_le_bytes()
}

fn answer(request: &[u8]) -> Option<Vec<u8>> {
    let [1, function, r1, r0, v1, v0, c0, c1] = *request else {
        return None;
    };
    let value = u16::from_be_bytes([v1, v0]);
    if crc(&request[..6]) != [c0, c1] || with(|d| d.mute) {
        return None;
    }
    let mut reply = match (function, u16::from_be_bytes([r1, r0])) {
        (6, 0x2000) => {
            with(|d| {
                d.run = match value {
                    0x12 => 1,
                    0x22 => -1,
                    _ => 0,
                }
            });
            request[..6].to_vec()
        }
        (6, 0x2001) => {
            with(|d| d.set = f64::from(value) / 100.0);
            request[..6].to_vec()
        }
        (3, 0x2103) if value == 1 => {
            let hz = with(|d| (d.output.abs() * 100.0).round() as u16).to_be_bytes();
            vec![1, 3, 2, hz[0], hz[1]]
        }
        // Illegal data address
        _ => vec![1, function | 0x80, 2],
    };
    let check = crc(&reply);
    reply.extend(check);
    Some(reply)
}

pub struct MockedVfd;

impl MockedVfd {
    pub fn new() -> Self {
        Self
    }

    pub fn split(&self) -> (MockedVfdTx, ()) {
        (MockedVfdTx, ())
    }
}

pub struct MockedVfdTx;

impl MockedVfdTx {
    pub async fn wrapped_write(&mut self, request: &[u8]) {
        if let Some(reply) = answer(request) {
            REPLIES.write_all(&reply).await;
        }
    }

    pub async fn wrapped_flush(&mut self) {}
}

pub struct MockedVfdRx;

impl MockedVfdRx {
    pub fn new(_: ()) -> Self {
        Self
    }
}

impl async_gcode::ByteStream for MockedVfdRx {
    type Item = Result<u8, async_gcode::Error>;

    async fn next(&mut self) -> Option<Self::Item> {
        let mut byte = [0];
        REPLIES.read(&mut byte).await;
        Some(Ok(byte[0]))
    }

    async fn recovery_check(&mut self) {}
}
