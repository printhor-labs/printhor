//! The SD card as a USB disk of the host (`with-sd-card-usb`), next to the serial port. The board gives the
//! sectors ([HostBlocks]) and the USB, and runs [run].
//!
//! Two file systems at once on a card would corrupt it: once the host has written, only the host writes,
//! until it ejects the disk or the USB is connected again. Printhor reads meanwhile, and opens the volume
//! again after each change. The host sees no card while printhor writes a file, and reads it anew after
use core::cell::Cell;
use embassy_sync::blocking_mutex::raw::{CriticalSectionRawMutex, NoopRawMutex};
use embassy_sync::mutex::Mutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Timer};
use embassy_usb::driver::Driver;
pub use printhor_labs_usb_msc::{BLOCK, Control, Disk, Fault, MassStorage};

/// What both sides know of each other
pub mod share {
    use core::sync::atomic::{AtomicBool, Ordering};

    /// The host has written, and has not ejected the disk
    static HOST_WRITES: AtomicBool = AtomicBool::new(false);
    /// The host wrote since the volume was opened
    static STALE: AtomicBool = AtomicBool::new(false);
    /// Printhor has a file open to write
    static OWN_WRITES: AtomicBool = AtomicBool::new(false);
    /// The host has to read the card anew
    static CHANGED: AtomicBool = AtomicBool::new(false);
    /// The machine works: see [set_busy]
    static BUSY: AtomicBool = AtomicBool::new(false);

    /// Not atomic as a whole (the Cortex-M0+ cannot): each flag is taken by a single task
    fn take(flag: &AtomicBool) -> bool {
        let set = flag.load(Ordering::Acquire);
        if set {
            flag.store(false, Ordering::Release);
        }
        set
    }
    pub fn host_writes() -> bool {
        HOST_WRITES.load(Ordering::Acquire)
    }
    pub fn take_stale() -> bool {
        take(&STALE)
    }
    pub fn set_own_writes(writing: bool) {
        if OWN_WRITES.load(Ordering::Acquire) && !writing {
            CHANGED.store(true, Ordering::Release);
        }
        OWN_WRITES.store(writing, Ordering::Release);
    }
    /// The card may be another one (a failed access)
    pub fn card_changed() {
        CHANGED.store(true, Ordering::Release);
    }
    /// With the machine in a job or in motion the host gets the card slowly: the CPU is for the motion
    pub fn set_busy(busy: bool) {
        BUSY.store(busy, Ordering::Release);
    }

    pub(super) fn own_writes() -> bool {
        OWN_WRITES.load(Ordering::Acquire)
    }
    pub(super) fn host_wrote() {
        HOST_WRITES.store(true, Ordering::Release);
        STALE.store(true, Ordering::Release);
    }
    pub(super) fn host_finished() {
        HOST_WRITES.store(false, Ordering::Release);
    }
    pub(super) fn take_changed() -> bool {
        take(&CHANGED)
    }
    pub fn is_busy() -> bool {
        BUSY.load(Ordering::Acquire)
    }
}

/// A buffer of sectors. Aligned: a Cortex-M0+ copies byte by byte between buffers that are not
#[repr(C, align(4))]
pub struct Sectors<const BYTES: usize>([u8; BYTES]);
impl<const BYTES: usize> Sectors<BYTES> {
    pub const ZEROED: Self = Self([0; BYTES]);
    pub const fn bytes(&mut self) -> &mut [u8] {
        &mut self.0
    }
}

/// The sectors of the card, for the host. Each call waits its turn with those of printhor
pub trait HostBlocks {
    /// How many, if there is a card
    fn blocks(&self) -> impl Future<Output = Option<u32>>;
    fn read(&self, first: u32, data: &mut [u8]) -> impl Future<Output = Result<(), ()>>;
    /// Without keeping the CPU while the card programs them (up to 250 ms)
    fn write(&self, first: u32, data: &[u8]) -> impl Future<Output = Result<(), ()>>;
}

/// The USB went idle: the cable is out, or the host sleeps
static SUSPENDED: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// Notes when the USB goes idle: for the `handler` of the USB builder
pub struct Suspension;
impl embassy_usb::Handler for Suspension {
    fn suspended(&mut self, suspended: bool) {
        if suspended {
            SUSPENDED.signal(());
        }
    }
}

/// Sectors read before the host asks for them
struct Ahead {
    data: &'static mut [u8],
    first: u32,
    sectors: u32,
    /// Of [UsbCard::epoch]: what was read in another one is not valid
    epoch: u32,
}
impl Ahead {
    /// Copies what it has from `first` on: how many sectors
    fn copy(&self, epoch: u32, first: u32, data: &mut [u8]) -> u32 {
        match first.checked_sub(self.first) {
            Some(skip) if self.epoch == epoch && skip < self.sectors => {
                let n = (self.sectors - skip).min((data.len() / BLOCK) as u32);
                let (from, len) = (skip as usize * BLOCK, n as usize * BLOCK);
                data[..len].copy_from_slice(&self.data[from..from + len]);
                n
            }
            _ => 0,
        }
    }
}

pub struct UsbCard<B> {
    blocks: B,
    /// Locked during each access to the card
    ahead: Mutex<NoopRawMutex, Ahead>,
    /// The sector to read ahead from
    wanted: Signal<NoopRawMutex, u32>,
    /// Where the last read ended
    next: Cell<u32>,
    /// Another one each time the card may have other data
    epoch: Cell<u32>,
    /// What the boot loader of the board installs, in the root directory
    firmware_files: &'static [&'static str],
    ejected: Cell<bool>,
    /// The host wrote since the last request of an update
    written: Cell<bool>,
}

impl<B: HostBlocks> UsbCard<B> {
    pub const fn new(blocks: B, firmware_files: &'static [&'static str]) -> Self {
        Self {
            blocks,
            ahead: Mutex::new(Ahead { data: &mut [], first: 0, sectors: 0, epoch: 0 }),
            wanted: Signal::new(),
            next: Cell::new(0),
            epoch: Cell::new(0),
            firmware_files,
            ejected: Cell::new(false),
            written: Cell::new(false),
        }
    }
    /// Reads the next sectors into `buffer` (whole sectors) while the USB sends the last ones: for the
    /// boards whose card and USB work at once
    pub fn with_read_ahead(mut self, buffer: &'static mut [u8]) -> Self {
        self.ahead.get_mut().data = buffer;
        self
    }
    fn forget_ahead(&self) {
        self.epoch.set(self.epoch.get().wrapping_add(1));
    }
    async fn read_ahead(&self) -> ! {
        loop {
            let first = self.wanted.wait().await;
            let mut ahead = self.ahead.lock().await;
            let left = self.blocks.blocks().await.unwrap_or(0).saturating_sub(first);
            let sectors = left.min((ahead.data.len() / BLOCK) as u32);
            (ahead.first, ahead.sectors, ahead.epoch) = (first, 0, self.epoch.get());
            // An error is for the host only if it asks for them
            if sectors > 0 && self.blocks.read(first, &mut ahead.data[..sectors as usize * BLOCK]).await.is_ok() {
                ahead.sectors = sectors;
            }
        }
    }
    /// The sectors, those read ahead first. Once the host reads in order, the next ones are read ahead
    async fn read_in_order(&self, first: u32, data: &mut [u8]) -> Result<(), ()> {
        let ahead = self.ahead.lock().await;
        // Not started yet: this read goes first
        self.wanted.reset();
        let had = ahead.copy(self.epoch.get(), first, data);
        let rest = &mut data[had as usize * BLOCK..];
        let missing = (rest.len() / BLOCK) as u32;
        if missing > 0 {
            self.blocks.read(first + had, rest).await?;
        }
        let end = first + had + missing;
        let in_order = self.next.replace(end) == first;
        let all_used = missing > 0 || end == ahead.first + ahead.sectors;
        if in_order && all_used && !ahead.data.is_empty() && !share::is_busy() {
            self.wanted.signal(end);
        }
        Ok(())
    }
    /// The first partition. 0 without a partition table
    async fn first_partition(&self) -> Result<u32, Fault> {
        let mut mbr = [0; BLOCK];
        self.blocks.read(0, &mut mbr).await.map_err(|_| Fault::Medium)?;
        Ok(match mbr[510..] == [0x55, 0xAA] && !matches!(mbr[450], 0 | 0xEE) {
            true => u32::from_le_bytes([mbr[454], mbr[455], mbr[456], mbr[457]]),
            false => 0,
        })
    }
    /// The host has finished: the card may have a new firmware
    fn update(&self) {
        if self.written.replace(false) {
            crate::sd_card::request_update(self.firmware_files);
        }
    }
    /// After an access, with the machine at work: four times as long for the rest
    async fn pace(since: Instant) {
        if share::is_busy() {
            Timer::after((since.elapsed() * 4).max(Duration::from_millis(1))).await;
        }
    }
}

impl<B: HostBlocks> Disk for UsbCard<B> {
    const NAME: &'static [u8; 24] = b"PRINTHORSD card         ";

    async fn sectors(&self) -> Option<u32> {
        if self.ejected.get() || share::own_writes() {
            self.forget_ahead();
            return None;
        }
        self.blocks.blocks().await
    }
    fn eject(&self) {
        self.ejected.set(true);
        share::host_finished();
        self.update();
    }
    fn take_changed(&self) -> bool {
        let changed = share::take_changed();
        if changed {
            self.forget_ahead();
        }
        changed
    }
    fn connected(&self) {
        self.forget_ahead();
        self.ejected.set(false);
        share::host_finished();
        share::take_changed();
    }
    async fn read(&self, first: u32, data: &mut [u8]) -> Result<(), Fault> {
        let start = Instant::now();
        let result = self.read_in_order(first, data).await.map_err(|_| Fault::Medium);
        Self::pace(start).await;
        result
    }
    async fn write(&self, first: u32, data: &[u8]) -> Result<(), Fault> {
        let _card = self.ahead.lock().await;
        self.wanted.reset();
        self.forget_ahead();
        // What some boards keep before the first partition, as their firmware, is not for the host. A
        // write past the 16 MB is not checked: no partition starts so far
        if first < 1 << 15 && first < self.first_partition().await? {
            return Err(Fault::WriteProtected);
        }
        if share::own_writes() {
            return Err(Fault::Medium);
        }
        share::host_wrote();
        self.written.set(true);
        let start = Instant::now();
        let result = self.blocks.write(first, data).await.map_err(|_| Fault::Medium);
        Self::pace(start).await;
        result
    }
}

/// Serves the disk. The USB idle after the host wrote (the cable out, with the board powered apart, or the
/// host asleep) counts as the end of its work
pub async fn run<'d, D: Driver<'d>, const PACKET: usize>(
    mut storage: MassStorage<'d, D, PACKET>,
    card: UsbCard<impl HostBlocks>,
) -> ! {
    let unplugged = async {
        loop {
            SUSPENDED.wait().await;
            card.update();
        }
    };
    use embassy_futures::select::{Either3, select3};
    match select3(storage.run(&card), card.read_ahead(), unplugged).await {
        Either3::First(never) | Either3::Second(never) | Either3::Third(never) => never,
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use std::boxed::Box;
    use std::cell::RefCell;
    use std::vec::Vec;

    struct Ram(RefCell<Vec<u8>>);
    impl HostBlocks for &Ram {
        async fn blocks(&self) -> Option<u32> {
            Some((self.0.borrow().len() / BLOCK) as u32)
        }
        async fn read(&self, first: u32, data: &mut [u8]) -> Result<(), ()> {
            let at = first as usize * BLOCK;
            data.copy_from_slice(self.0.borrow().get(at..at + data.len()).ok_or(())?);
            Ok(())
        }
        async fn write(&self, first: u32, data: &[u8]) -> Result<(), ()> {
            let at = first as usize * BLOCK;
            self.0.borrow_mut().get_mut(at..at + data.len()).ok_or(())?.copy_from_slice(data);
            Ok(())
        }
    }

    /// The tests use what is shared, which is static: one at a time
    static ONE_AT_A_TIME: std::sync::Mutex<()> = std::sync::Mutex::new(());

    /// The next sectors are read ahead once the host reads in order, and never given when old
    #[futures_test::test]
    async fn the_next_sectors_are_read_ahead() {
        let _one = ONE_AT_A_TIME.lock().unwrap_or_else(|e| e.into_inner());
        let ram = Ram(RefCell::new((0..64 * BLOCK).map(|i| (i / BLOCK) as u8).collect()));
        let card = UsbCard::new(&ram, &[]).with_read_ahead(Box::leak(Box::new([0; 4 * BLOCK])));
        card.connected();
        let ahead = async { card.read_ahead().await };
        let mut ahead = core::pin::pin!(ahead);
        macro_rules! let_it_read { () => { assert!(embassy_futures::poll_once(ahead.as_mut()).is_pending()) } }
        macro_rules! read { ($first:expr, $sectors:expr) => {{
            let mut data = std::vec![0xEE; $sectors * BLOCK];
            assert_eq!(card.read($first, &mut data).await, Ok(()));
            data.chunks(BLOCK).map(|sector| {
                assert!(sector.iter().all(|byte| *byte == sector[0]));
                sector[0]
            }).collect::<Vec<u8>>()
        }}}
        // Out of order: nothing ahead
        assert_eq!(read!(20, 4), [20, 21, 22, 23]);
        let_it_read!();
        assert_eq!(card.ahead.lock().await.sectors, 0);
        // In order: the next ones, also taken in parts and with more behind them
        assert_eq!(read!(24, 4), [24, 25, 26, 27]);
        let_it_read!();
        ram.0.borrow_mut()[28 * BLOCK..32 * BLOCK].fill(0xAA);
        assert_eq!(read!(28, 1), [28], "read ahead");
        let_it_read!();
        assert_eq!(read!(29, 4), [29, 30, 31, 32]);
        // Not started: read by the host
        assert_eq!(read!(33, 2), [33, 34]);
        let_it_read!();

        // The host writes them, or the card is another one: read again
        assert_eq!(card.write(35, &[0xBB; BLOCK]).await, Ok(()));
        assert_eq!(read!(35, 2), [0xBB, 36]);
        let_it_read!();
        ram.0.borrow_mut()[37 * BLOCK..38 * BLOCK].fill(0xCC);
        share::card_changed();
        assert!(card.take_changed());
        assert_eq!(read!(37, 1), [0xCC]);
        let_it_read!();
        // Printhor writes a file
        ram.0.borrow_mut()[38 * BLOCK..39 * BLOCK].fill(0xDD);
        share::set_own_writes(true);
        assert_eq!(card.sectors().await, None);
        share::set_own_writes(false);
        assert_eq!(read!(38, 1), [0xDD]);

        // Not past the end of the card
        assert_eq!(read!(58, 2), [58, 59]);
        assert_eq!(read!(60, 2), [60, 61]);
        let_it_read!();
        assert_eq!(read!(62, 2), [62, 63]);
        let_it_read!();
        assert_eq!(card.ahead.lock().await.sectors, 0);
        card.eject();
        card.connected();
    }

    #[futures_test::test]
    async fn the_card_has_a_single_writer() {
        let _one = ONE_AT_A_TIME.lock().unwrap_or_else(|e| e.into_inner());
        let ram = Ram(RefCell::new(std::vec![0; 64 * BLOCK]));
        {
            let mut data = ram.0.borrow_mut();
            data[450] = 0x0C;
            data[454] = 32;
            data[510..512].copy_from_slice(&[0x55, 0xAA]);
        }
        let card = UsbCard::new(&ram, &["FIRMWARE.BIN"]);
        let sector = [7; BLOCK];
        card.connected();
        assert_eq!(card.sectors().await, Some(64));

        // What is before the partition stays
        assert_eq!(card.write(0, &sector).await, Err(Fault::WriteProtected));
        assert_eq!(card.write(31, &sector).await, Err(Fault::WriteProtected));
        assert!(!share::host_writes() && !share::take_stale());

        // The host writes: printhor does not, and opens the volume again
        assert_eq!(card.write(32, &sector).await, Ok(()));
        assert!(share::host_writes() && share::take_stale() && !share::take_stale());
        let mut read = [0; BLOCK];
        assert_eq!(card.read(32, &mut read).await, Ok(()));
        assert_eq!(read, sector);

        // Ejected: no medium until the USB is connected again, and the firmware is looked for, once
        card.eject();
        assert!(!share::host_writes());
        assert_eq!(card.sectors().await, None);
        assert_eq!(crate::sd_card::take_update_request(), Some(&["FIRMWARE.BIN"][..]));
        card.eject();
        assert_eq!(crate::sd_card::take_update_request(), None);
        card.connected();
        assert_eq!(card.sectors().await, Some(64));

        // Printhor writes: no medium meanwhile, another one after
        share::set_own_writes(true);
        assert_eq!(card.sectors().await, None);
        assert_eq!(card.write(40, &sector).await, Err(Fault::Medium));
        share::set_own_writes(false);
        assert_eq!(card.sectors().await, Some(64));
        assert!(card.take_changed() && !card.take_changed());
    }
}
