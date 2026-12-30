//! The serial ports of the board, connected to its host (see [crate::host]): what the firmware
//! writes is handed over at once (`serial_out`), what a host sends (`printhor_serial_in`) waits in
//! the port until the firmware reads it.
//!
//! Port [crate::host::PORT_USB] is the USB serial port of the machine: the hosts of Printhor Studio
//! and, through the relay of the Studio helper, Pronterface or Universal G-code Sender. Ports 1 and
//! 2 are the UARTs.
//!
//! The traffic counters and the input of the host are there in any build (the telemetry and the
//! exports of the module use them); the ports themselves only with their features.
#![cfg_attr(not(any(feature = "with-serial-usb", feature = "with-serial-port-1", feature = "with-serial-port-2")), allow(dead_code))]
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use std::collections::VecDeque;
use std::sync::Mutex;

/// The ports: USB, 1 and 2
const NUM_PORTS: usize = 3;

/// The bytes a port holds unread at most: the bytes past it are dropped (and counted). A host
/// waits for the `ok` of a line before it sends many more
const MAX_PENDING: usize = 1 << 20;

/// The traffic of a port
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct PortStats {
    /// Bytes and lines the hosts sent
    pub rx_bytes: u64,
    pub rx_lines: u64,
    /// Bytes and lines the firmware wrote
    pub tx_bytes: u64,
    pub tx_lines: u64,
    /// Bytes sent and not read yet by the firmware
    pub pending: usize,
    /// Bytes dropped (sent beyond [MAX_PENDING])
    pub dropped: u64,
}

struct Port {
    pending: VecDeque<u8>,
    stats: PortStats,
}

impl Port {
    const fn new() -> Self {
        Self {
            pending: VecDeque::new(),
            stats: PortStats {
                rx_bytes: 0,
                rx_lines: 0,
                tx_bytes: 0,
                tx_lines: 0,
                pending: 0,
                dropped: 0,
            },
        }
    }
}

static PORTS: Mutex<[Port; NUM_PORTS]> = Mutex::new([Port::new(), Port::new(), Port::new()]);

/// A byte arrived at the port (its reader waits for it)
static ARRIVED: [Signal<CriticalSectionRawMutex, ()>; NUM_PORTS] = [Signal::new(), Signal::new(), Signal::new()];

fn ports() -> std::sync::MutexGuard<'static, [Port; NUM_PORTS]> {
    PORTS.lock().unwrap_or_else(std::sync::PoisonError::into_inner)
}

/// Bytes a host sent to `port`: how many were taken (0 when the port does not exist)
pub fn host_serial_in(port: u32, bytes: &[u8]) -> usize {
    let Some(index) = usize::try_from(port).ok().filter(|i| *i < NUM_PORTS) else {
        return 0;
    };
    let taken = {
        let mut ports = ports();
        let p = &mut ports[index];
        let taken = bytes.len().min(MAX_PENDING.saturating_sub(p.pending.len()));
        p.pending.extend(&bytes[..taken]);
        p.stats.rx_bytes += taken as u64;
        p.stats.rx_lines += bytes[..taken].iter().filter(|b| **b == b'\n').count() as u64;
        p.stats.dropped += (bytes.len() - taken) as u64;
        taken
    };
    ARRIVED[index].signal(());
    taken
}

/// The traffic of every port (USB, 1, 2)
pub fn port_stats() -> [PortStats; NUM_PORTS] {
    let ports = ports();
    core::array::from_fn(|i| PortStats {
        pending: ports[i].pending.len(),
        ..ports[i].stats
    })
}

/// A serial port of the board
pub struct HostSerial {
    port: u32,
}

impl HostSerial {
    pub(crate) const fn new(port: u32) -> Self {
        Self { port }
    }

    pub(crate) fn split(&self) -> (HostSerialTx, HostSerialRx) {
        (HostSerialTx { port: self.port }, HostSerialRx { port: self.port })
    }
}

/// What the firmware writes to a port
pub struct HostSerialTx {
    port: u32,
}

impl HostSerialTx {
    /// A USB packet
    pub async fn write_packet(&mut self, b: &[u8]) {
        self.wrapped_write(b).await;
    }

    pub async fn wrapped_flush(&mut self) {}

    pub async fn wrapped_write(&mut self, b: &[u8]) {
        if let Some(p) = ports().get_mut(self.port as usize) {
            p.stats.tx_bytes += b.len() as u64;
            p.stats.tx_lines += b.iter().filter(|c| **c == b'\n').count() as u64;
        }
        crate::host::serial_out(self.port, b);
    }
}

/// What the firmware reads from a port
pub struct HostSerialRx {
    port: u32,
}

impl HostSerialRx {
    /// The bytes waiting in the port (as many as fit), once there is one at least
    pub async fn read(&mut self, buffer: &mut [u8]) -> usize {
        let index = self.port as usize;
        loop {
            let read = match ports().get_mut(index) {
                Some(p) => {
                    let n = buffer.len().min(p.pending.len());
                    for (slot, byte) in buffer.iter_mut().zip(p.pending.drain(..n)) {
                        *slot = byte;
                    }
                    n
                }
                // Not a port: nothing ever arrives
                None => return core::future::pending().await,
            };
            if read > 0 {
                return read;
            }
            ARRIVED[index].wait().await;
        }
    }
}

/// The G-code byte stream of a port
pub struct HostSerialRxInputStream<const BUF_SIZE: usize> {
    pub receiver: HostSerialRx,
    buffer: [u8; BUF_SIZE],
    bytes_read: usize,
    current_byte_index: usize,
}

impl<const BUF_SIZE: usize> HostSerialRxInputStream<BUF_SIZE> {
    pub fn new(receiver: HostSerialRx) -> Self {
        Self {
            receiver,
            buffer: [0; BUF_SIZE],
            bytes_read: 0,
            current_byte_index: 0,
        }
    }
}

impl<const BUF_SIZE: usize> async_gcode::ByteStream for HostSerialRxInputStream<BUF_SIZE> {
    type Item = Result<u8, async_gcode::Error>;

    async fn next(&mut self) -> Option<Self::Item> {
        if self.current_byte_index >= self.bytes_read {
            self.bytes_read = self.receiver.read(&mut self.buffer).await;
            self.current_byte_index = 0;
        }
        let byte = *self.buffer.get(self.current_byte_index)?;
        self.current_byte_index += 1;
        Some(Ok(byte))
    }

    async fn recovery_check(&mut self) {}
}
