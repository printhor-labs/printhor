//! The inverter (VFD) of a spindle, over RS-485 in the second serial port: Modbus RTU, whose registers are
//! build parameters (by default those of the Delta ones), or the protocol of the Huanyang ones.
//!
//! The task makes the inverter follow the spindle of the tool actions applied (`M3`, `M4`, `M5` at their
//! place in the motion, the overrides, the safety door, a stop, a halt), and reads its output frequency: the
//! commands wait for it (see [at_speed]). The machine halts when the inverter does not answer with the
//! spindle on, or when the spindle loses its speed.
//!
//! The RS-485 transceiver has to turn its direction by itself, and not to give back what is sent.
use crate::hwa;
use crate::processing::{GCodeProcessor, HaltReason};
use core::sync::atomic::{AtomicI16, AtomicU16, Ordering};
use embassy_time::{Duration, Instant, Timer};
use hwa::EventFlags;
use hwa::traits::GCodeByteStream;

/// 0: Modbus RTU, 1: the protocol of Huanyang
#[const_env::env_item("VFD_PROTOCOL")]
const VFD_PROTOCOL: u8 = 0;
#[const_env::env_item("VFD_ADDRESS")]
const VFD_ADDRESS: u8 = 1;
/// The frequency (Hz) of the highest speed of the spindle (`$30`)
#[const_env::env_item("VFD_MAX_HZ")]
const VFD_MAX_HZ: u32 = 400;
/// The unit of its frequencies: 100, hundredths of Hz, or 10, tenths
#[const_env::env_item("VFD_UNITS_PER_HZ")]
const VFD_UNITS_PER_HZ: u32 = 100;
/// The registers of a Modbus one: the command (`2000H`), the frequency (`2001H`) and the output frequency (`2103H`)
#[const_env::env_item("VFD_COMMAND_REGISTER")]
const VFD_COMMAND_REGISTER: u16 = 8192;
#[const_env::env_item("VFD_FREQUENCY_REGISTER")]
const VFD_FREQUENCY_REGISTER: u16 = 8193;
#[const_env::env_item("VFD_OUTPUT_REGISTER")]
const VFD_OUTPUT_REGISTER: u16 = 8451;
/// What the command register takes to run forward (`12H`), in reverse (`22H`), and to stop
#[const_env::env_item("VFD_RUN_FORWARD")]
const VFD_RUN_FORWARD: u16 = 18;
#[const_env::env_item("VFD_RUN_REVERSE")]
const VFD_RUN_REVERSE: u16 = 34;
#[const_env::env_item("VFD_STOP")]
const VFD_STOP: u16 = 1;
/// How long the spindle may take to its speed (ms): its ramp in the inverter, and some more
#[const_env::env_item("VFD_SPEED_TIMEOUT_MS")]
const VFD_SPEED_TIMEOUT_MS: u32 = 15000;

/// The scenarios do not wait as long
pub const SPEED_TIMEOUT_MS: u32 = if cfg!(any(test, feature = "integration-test")) { 2500 } else { VFD_SPEED_TIMEOUT_MS };

const _: () = {
    assert!(VFD_PROTOCOL <= 1, "VFD_PROTOCOL: 0 (Modbus RTU) or 1 (Huanyang)");
    assert!(VFD_MAX_HZ > 0 && VFD_UNITS_PER_HZ > 0, "VFD_MAX_HZ, VFD_UNITS_PER_HZ: more than 0");
    assert!(VFD_MAX_HZ * VFD_UNITS_PER_HZ <= u16::MAX as u32, "VFD_MAX_HZ * VFD_UNITS_PER_HZ: 65535 at most");
    assert!(
        cfg!(any(feature = "native", feature = "wasm"))
            || <hwa::Contract as hwa::HwiContract>::SERIAL_PORT2_BAUD_RATE <= 38400,
        "SERIAL_PORT2_BAUD_RATE: set the one of the inverter (9600 usually, 38400 at most)"
    );
};

/// Between two frames: the inverter answers and gets ready
const GAP: Duration = Duration::from_millis(30);
const REPLY_TIMEOUT: Duration = Duration::from_millis(200);
/// The frames without an answer in a row that are a fault
const MISSES: u8 = 5;
/// How long the spindle may be off its speed, once it reached it
const LOST: Duration = Duration::from_millis(1000);

/// The speeds, in thousandths of the highest one, negative counter-clockwise. The one reached:
static REACHED: AtomicI16 = AtomicI16::new(NONE);
const NONE: i16 = i16::MIN;
/// The one measured, without its sign
static OUTPUT: AtomicU16 = AtomicU16::new(0);

/// The speed the spindle has to have now
fn asked() -> i16 {
    match hwa::controllers::motion_control::STEP_DRIVER.applied_tools().cutter {
        // A laser: the spindle does not turn
        Some(cutter) if hwa::controllers::spindle_mode() => {
            let speed = cutter.steady_power() as i16;
            if cutter.is_reversed() { -speed } else { speed }
        }
        _ => 0,
    }
}

/// Whether the spindle turns as it has to (also stopped)
pub fn at_speed() -> bool {
    REACHED.load(Ordering::Acquire) == asked()
}

/// The speed of the spindle (thousandths of the highest one)
pub fn output() -> u16 {
    OUTPUT.load(Ordering::Relaxed)
}

/// What the inverter is asked
#[derive(Clone, Copy, Debug, PartialEq)]
enum Request {
    /// In its unit
    Frequency(u16),
    /// Its sign: forward, reverse or stopped
    Run(i16),
    /// The output frequency
    Read,
}

type Frame = heapless::Vec<u8, 8>;

fn crc(bytes: &[u8]) -> [u8; 2] {
    let mut crc = 0xffffu16;
    for byte in bytes {
        crc ^= u16::from(*byte);
        for _ in 0..8 {
            crc = if crc & 1 != 0 { (crc >> 1) ^ 0xa001 } else { crc >> 1 };
        }
    }
    crc.to_le_bytes()
}

/// The frame of a request, and the length of its answer
fn frame(huanyang: bool, request: Request) -> (Frame, usize) {
    let mut frame = Frame::new();
    // It always fits
    let mut put = |bytes: &[u8]| {
        let _ = frame.extend_from_slice(bytes);
    };
    put(&[VFD_ADDRESS]);
    let answer = if huanyang {
        match request {
            Request::Frequency(value) => {
                put(&[5, 2]);
                put(&value.to_be_bytes());
                7
            }
            Request::Run(way) => {
                put(&[3, 1, match way {
                    0 => 0x08,
                    1.. => 0x01,
                    _ => 0x11,
                }]);
                6
            }
            Request::Read => {
                put(&[4, 1, 1]);
                8
            }
        }
    } else {
        let (function, register, value) = match request {
            Request::Frequency(value) => (6, VFD_FREQUENCY_REGISTER, value),
            Request::Run(0) => (6, VFD_COMMAND_REGISTER, VFD_STOP),
            Request::Run(1..) => (6, VFD_COMMAND_REGISTER, VFD_RUN_FORWARD),
            Request::Run(_) => (6, VFD_COMMAND_REGISTER, VFD_RUN_REVERSE),
            Request::Read => (3, VFD_OUTPUT_REGISTER, 1),
        };
        put(&[function]);
        put(&register.to_be_bytes());
        put(&value.to_be_bytes());
        if request == Request::Read { 7 } else { 8 }
    };
    let check = crc(&frame);
    let _ = frame.extend_from_slice(&check);
    (frame, answer)
}

/// The value of an answer (0 the ones without it). `None`: it is not the answer of `request`
fn value(huanyang: bool, request: Request, answer: &[u8]) -> Option<u16> {
    let (sent, length) = frame(huanyang, request);
    let (body, check) = answer.split_last_chunk::<2>()?;
    if answer.len() != length || *check != crc(body) || body.get(..2) != sent.get(..2) {
        return None;
    }
    match request {
        // What was written comes back
        Request::Frequency(_) => (body == sent.get(..body.len())?).then_some(0),
        Request::Run(_) => (huanyang || body == sent.get(..body.len())?).then_some(0),
        Request::Read if huanyang && body.get(3) != Some(&1) => None,
        Request::Read => body.last_chunk::<2>().map(|v| u16::from_be_bytes(*v)),
    }
}

/// The frequency of a speed (thousandths), in the unit of the inverter
fn frequency(speed: u16) -> u16 {
    (u32::from(speed) * (VFD_MAX_HZ * VFD_UNITS_PER_HZ) / 1000).min(u16::MAX.into()) as u16
}

fn speed(frequency: u16) -> u16 {
    ((u32::from(frequency) * 1000 + VFD_MAX_HZ * VFD_UNITS_PER_HZ / 2) / (VFD_MAX_HZ * VFD_UNITS_PER_HZ)).min(u16::MAX.into()) as u16
}

/// Whether the output is the speed asked, but for the resolution and the regulation of the inverter: 2 % of
/// the highest one, or a quarter of a lower one
fn is_near(output: u16, asked: u16) -> bool {
    output.abs_diff(asked) <= (asked / 4).clamp(1, 20)
}

struct Drive {
    tx: hwa::types::SerialPort2TxController,
    rx: hwa::types::SerialPort2InputStream,
}

impl Drive {
    async fn ask(&mut self, request: Request) -> Option<u16> {
        const HUANYANG: bool = VFD_PROTOCOL == 1;
        let (sent, length) = frame(HUANYANG, request);
        // What is left of a late answer
        while let Ok(Some(_)) = embassy_time::with_timeout(Duration::from_micros(100), self.rx.next()).await {}
        {
            #[allow(unused)]
            use hwa::AsyncWrapperWriter;
            let mut tx = self.tx.lock().await;
            let _ = tx.wrapped_write(&sent).await;
            tx.wrapped_flush().await;
        }
        let mut answer = Frame::new();
        let _ = embassy_time::with_timeout(REPLY_TIMEOUT, async {
            while answer.len() < length && let Some(Ok(byte)) = self.rx.next().await {
                let _ = answer.push(byte);
            }
        })
        .await;
        let answered = value(HUANYANG, request, &answer);
        Timer::after(GAP).await;
        answered
    }

    /// It turns at that speed from now on. Whether it took it
    async fn turn(&mut self, asked: i16) -> bool {
        (asked == 0 || self.ask(Request::Frequency(frequency(asked.unsigned_abs()))).await.is_some())
            && self.ask(Request::Run(asked)).await.is_some()
    }
}

#[embassy_executor::task(pool_size = 1)]
pub async fn task_vfd(
    processor: GCodeProcessor,
    tx: hwa::types::SerialPort2TxController,
    rx: hwa::types::SerialPort2InputStream,
) -> ! {
    let mut drive = Drive { tx, rx };
    // What the inverter does, once it took it. It begins stopped, whatever it did before
    let mut taken = None;
    let mut misses = 0u8;
    // Since when it is off its speed
    let mut lost: Option<Instant> = None;
    loop {
        Timer::after(Duration::from_millis(5)).await;
        let asked = asked();
        let answered = if taken == Some(asked) {
            let output = drive.ask(Request::Read).await;
            if let Some(output) = output {
                let output = speed(output);
                OUTPUT.store(output, Ordering::Relaxed);
                if is_near(output, asked.unsigned_abs()) {
                    REACHED.store(asked, Ordering::Release);
                    lost = None;
                } else {
                    lost.get_or_insert(Instant::now());
                }
            }
            output.is_some()
        } else {
            REACHED.store(NONE, Ordering::Release);
            lost = Some(Instant::now());
            let took = drive.turn(asked).await;
            taken = took.then_some(asked);
            took
        };
        if answered {
            if misses >= MISSES {
                processor.write_all("[MSG:The spindle drive answers]\n").await;
            }
            misses = 0;
        } else {
            misses = misses.saturating_add(1);
            // It may have been off meanwhile
            if misses == MISSES {
                taken = None;
                REACHED.store(NONE, Ordering::Release);
                processor.write_all("[MSG:The spindle drive does not answer]\n").await;
            }
        }
        // On its way to it, its ramp takes longer
        let allowed = match REACHED.load(Ordering::Acquire) == asked {
            true => LOST,
            false => Duration::from_millis(SPEED_TIMEOUT_MS.into()),
        };
        let fault = match lost {
            _ if misses >= MISSES => Some(HaltReason::SpindleDrive),
            Some(since) if since.elapsed() > allowed => Some(HaltReason::SpindleSpeed),
            _ => None,
        };
        if let Some(fault) = fault
            && asked != 0
            && !processor.event_bus.has_flags(EventFlags::SYS_ALARM).await
        {
            lost = None;
            processor.emergency_stop(fault).await;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_frames_of_modbus() {
        // From the log of an inverter in the forum of LinuxCNC
        assert_eq!(crc(&[0x01, 0x03, 0x20, 0x0b, 0x00, 0x01]), [0xfe, 0x08]);
        assert_eq!(crc(&[0x01, 0x06, 0x20, 0x01, 0x01, 0xf4]), [0xd3, 0xdd]);
        let bytes = |request| frame(false, request).0;
        assert_eq!(bytes(Request::Run(500))[..6], [1, 6, 0x20, 0, 0, 0x12]);
        assert_eq!(bytes(Request::Run(-500))[..6], [1, 6, 0x20, 0, 0, 0x22]);
        assert_eq!(bytes(Request::Run(0))[..6], [1, 6, 0x20, 0, 0, 1]);
        assert_eq!(bytes(Request::Frequency(frequency(500)))[..6], [1, 6, 0x20, 1, 0x4e, 0x20]);
        assert_eq!(bytes(Request::Read)[..6], [1, 3, 0x21, 3, 0, 1]);
        // The answers
        let answer = |body: &[u8]| [body, crc(body).as_slice()].concat();
        let run = bytes(Request::Run(1));
        assert_eq!(value(false, Request::Run(1), &run), Some(0));
        assert_eq!(value(false, Request::Run(-1), &run), None, "of another request");
        assert_eq!(value(false, Request::Read, &answer(&[1, 3, 2, 0x4e, 0x20])), Some(20000));
        assert_eq!(value(false, Request::Read, &answer(&[2, 3, 2, 0x4e, 0x20])), None, "of another one");
        assert_eq!(value(false, Request::Read, &answer(&[1, 0x83, 2])), None, "an exception");
        assert_eq!(value(false, Request::Read, &[1, 3, 2, 0x4e, 0x20, 0, 0]), None, "a wrong check");
        assert_eq!(value(false, Request::Read, &[]), None);
    }

    #[test]
    fn the_frames_of_huanyang() {
        let bytes = |request| frame(true, request).0;
        assert_eq!(bytes(Request::Run(0)), [1, 3, 1, 8, 0xf1, 0x8e]);
        assert_eq!(bytes(Request::Run(10))[..4], [1, 3, 1, 1]);
        assert_eq!(bytes(Request::Run(-10))[..4], [1, 3, 1, 0x11]);
        assert_eq!(bytes(Request::Frequency(40000))[..5], [1, 5, 2, 0x9c, 0x40]);
        assert_eq!(bytes(Request::Read)[..4], [1, 4, 1, 1]);
        let answer = |body: &[u8]| [body, crc(body).as_slice()].concat();
        assert_eq!(value(true, Request::Run(1), &answer(&[1, 3, 1, 9])), Some(0), "with its state");
        assert_eq!(value(true, Request::Frequency(40000), &answer(&[1, 5, 2, 0x9c, 0x40])), Some(0));
        assert_eq!(value(true, Request::Read, &answer(&[1, 4, 3, 1, 0x9c, 0x40])), Some(40000));
        assert_eq!(value(true, Request::Read, &answer(&[1, 4, 3, 2, 0x9c, 0x40])), None, "the current");
    }

    #[test]
    fn the_speeds() {
        for thousandths in [0, 1, 250, 999, 1000] {
            assert_eq!(speed(frequency(thousandths)), thousandths);
        }
        assert!(is_near(0, 0) && is_near(981, 1000) && !is_near(970, 1000));
        assert!(!is_near(0, 10), "a low speed is not a standstill");
    }
}
