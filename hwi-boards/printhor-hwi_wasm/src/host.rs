//! The host of the board: the JavaScript that runs the WebAssembly module (a Web Worker of
//! Printhor Studio, see `printhor-studio/crates/studio-web/js/sim-worker.js`).
//!
//! A plain WebAssembly interface, no `wasm-bindgen`: the module is the output of `cargo build`,
//! loaded with `WebAssembly.instantiate` and these imports (module `printhor`):
//!
//! | Import | What the host does |
//! |---|---|
//! | `now_us() -> f64` | A monotonic clock in µs (`performance.now() * 1000`) |
//! | `pend()` | The executor has work: call `printhor_poll` soon (a microtask or a 0 ms timeout), never from within a call into the module |
//! | `set_alarm(at_us: f64)` | Call `printhor_alarm` once the clock reaches `at_us` (a negative value cancels it) |
//! | `serial_out(port: u32, ptr, len)` | Bytes the firmware wrote to a serial port ([PORT_USB], [PORT_1], [PORT_2]) |
//! | `log(level: u32, ptr, len)` | A log line (1: error, 2: warn, 3: info, 4: debug, 5: trace) |
//! | `telemetry(ptr, len)` | The state of the firmware and of the board, a JSON object (see `printhor_telemetry`) |
//! | `eeprom_store(ptr, len)` | The EEPROM content after a write, for the host to keep it (the next run loads it) |
//! | `reset(stop: u32)` | The firmware restarts the board (`stop` 0) or stops it (1): the host instantiates the module again, or drops it |
//!
//! And the exports, `printhor_*` (plus `memory`): `printhor_start` (once), `printhor_poll`,
//! `printhor_alarm`, `printhor_alloc`/`printhor_free` (room for the bytes the host passes),
//! `printhor_serial_in`, `printhor_eeprom_load` (before `printhor_start`), `printhor_telemetry`
//! and `printhor_set_log_level`.
//!
//! The module runs on a single thread, the one of its host: the critical sections have nothing to
//! exclude (see [SingleThread]), the step ticker is a task that catches up with the clock (see
//! [crate::board::ticker]).
//!
//! On any other target (the tests of the crate) the imports are stubs: a clock from the process
//! start, the serial output and telemetry kept for the tests.

use core::cell::RefCell;
use core::sync::atomic::{AtomicPtr, Ordering};
use core::task::Waker;
use critical_section::Mutex;
use embassy_time_queue_utils::Queue;

/// The simulated USB serial port: the hosts of the machine (Printhor Studio, and Pronterface or
/// Universal G-code Sender through the relay of the Studio helper)
pub const PORT_USB: u32 = 0;
/// Serial port 1: the console of Printhor Studio's simulator panel
pub const PORT_1: u32 = 1;
/// Serial port 2 (a sink: nothing connected)
pub const PORT_2: u32 = 2;

//#region "Imports"

#[cfg(target_arch = "wasm32")]
mod js {
    #[link(wasm_import_module = "printhor")]
    unsafe extern "C" {
        pub fn now_us() -> f64;
        pub fn pend();
        pub fn set_alarm(at_us: f64);
        pub fn serial_out(port: u32, ptr: *const u8, len: usize);
        pub fn log(level: u32, ptr: *const u8, len: usize);
        pub fn telemetry(ptr: *const u8, len: usize);
        #[cfg(feature = "with-eeprom")]
        pub fn eeprom_store(ptr: *const u8, len: usize);
        pub fn reset(stop: u32);
    }
}

/// The host of the tests: a clock from the process start, what the module hands over is kept
#[cfg(not(target_arch = "wasm32"))]
pub(crate) mod js {
    use std::sync::Mutex;
    use std::time::Instant;

    static ZERO: Mutex<Option<Instant>> = Mutex::new(None);
    /// What the firmware wrote to each serial port
    pub(crate) static SERIAL: Mutex<[Vec<u8>; 3]> = Mutex::new([Vec::new(), Vec::new(), Vec::new()]);
    /// The last telemetry
    pub(crate) static TELEMETRY: Mutex<String> = Mutex::new(String::new());

    pub unsafe fn now_us() -> f64 {
        let mut zero = ZERO.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        zero.get_or_insert_with(Instant::now).elapsed().as_micros() as f64
    }
    pub unsafe fn pend() {}
    pub unsafe fn set_alarm(_at_us: f64) {}
    pub unsafe fn serial_out(port: u32, ptr: *const u8, len: usize) {
        let bytes = unsafe { core::slice::from_raw_parts(ptr, len) };
        if let Some(out) = SERIAL.lock().unwrap_or_else(std::sync::PoisonError::into_inner).get_mut(port as usize) {
            out.extend_from_slice(bytes);
        }
    }
    pub unsafe fn log(_level: u32, ptr: *const u8, len: usize) {
        let bytes = unsafe { core::slice::from_raw_parts(ptr, len) };
        println!("{}", String::from_utf8_lossy(bytes));
    }
    pub unsafe fn telemetry(ptr: *const u8, len: usize) {
        let bytes = unsafe { core::slice::from_raw_parts(ptr, len) };
        *TELEMETRY.lock().unwrap_or_else(std::sync::PoisonError::into_inner) = String::from_utf8_lossy(bytes).into_owned();
    }
    #[cfg(feature = "with-eeprom")]
    pub unsafe fn eeprom_store(_ptr: *const u8, _len: usize) {}
    pub unsafe fn reset(_stop: u32) {}
}

/// The clock of the host, in µs
pub fn now_us() -> u64 {
    // SAFETY: an import without arguments (a stub on the host)
    let now = unsafe { js::now_us() };
    if now.is_finite() && now > 0.0 { now as u64 } else { 0 }
}

/// Hands bytes the firmware wrote to a serial port over to the host
pub(crate) fn serial_out(port: u32, bytes: &[u8]) {
    if !bytes.is_empty() {
        // SAFETY: the host copies the bytes before returning
        unsafe { js::serial_out(port, bytes.as_ptr(), bytes.len()) }
    }
}

/// Hands the telemetry over to the host
pub(crate) fn telemetry_out(json: &str) {
    // SAFETY: the host copies the bytes before returning
    unsafe { js::telemetry(json.as_ptr(), json.len()) }
}

/// Hands the EEPROM content over to the host (after a write)
#[cfg(feature = "with-eeprom")]
pub(crate) fn eeprom_store(content: &[u8]) {
    // SAFETY: the host copies the bytes before returning
    unsafe { js::eeprom_store(content.as_ptr(), content.len()) }
}

/// Asks the host to restart the board (`stop` false) or to stop it
pub(crate) fn reset(stop: bool) {
    // SAFETY: an import with a plain argument
    unsafe { js::reset(stop as u32) }
}

//#endregion

//#region "Single thread"

/// The critical sections of a module that runs on one thread, without interrupts: nothing to
/// exclude (the host never calls into the module while it runs)
#[cfg(target_arch = "wasm32")]
struct SingleThread;
#[cfg(target_arch = "wasm32")]
critical_section::set_impl!(SingleThread);
#[cfg(target_arch = "wasm32")]
// SAFETY: one thread and no interrupts: a critical section is the whole program
unsafe impl critical_section::Impl for SingleThread {
    unsafe fn acquire() -> critical_section::RawRestoreState {
        // SAFETY: the restore state of this crate is `()` (no `restore-state-*` feature), or an
        // integer: all of them are valid zeroed
        unsafe { core::mem::zeroed() }
    }
    unsafe fn release(_token: critical_section::RawRestoreState) {}
}

/// The tests of the crate run on threads: a lock that a thread can take again
#[cfg(not(target_arch = "wasm32"))]
struct HostLock;
#[cfg(not(target_arch = "wasm32"))]
critical_section::set_impl!(HostLock);
#[cfg(not(target_arch = "wasm32"))]
mod host_lock {
    use std::sync::{Condvar, Mutex};
    use std::thread::ThreadId;

    /// The thread holding the lock and how many times it took it
    pub(super) static OWNER: Mutex<Option<(ThreadId, usize)>> = Mutex::new(None);
    pub(super) static FREED: Condvar = Condvar::new();
}
#[cfg(not(target_arch = "wasm32"))]
// SAFETY: a reentrant lock, released as many times as taken
unsafe impl critical_section::Impl for HostLock {
    unsafe fn acquire() -> critical_section::RawRestoreState {
        let me = std::thread::current().id();
        let mut owner = host_lock::OWNER.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        loop {
            match owner.as_mut() {
                None => {
                    *owner = Some((me, 1));
                    break;
                }
                Some((thread, depth)) if *thread == me => {
                    *depth += 1;
                    break;
                }
                Some(_) => owner = host_lock::FREED.wait(owner).unwrap_or_else(std::sync::PoisonError::into_inner),
            }
        }
        // SAFETY: as on wasm32, `()` or an integer
        unsafe { core::mem::zeroed() }
    }
    unsafe fn release(_token: critical_section::RawRestoreState) {
        let mut owner = host_lock::OWNER.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        if let Some((_, depth)) = owner.as_mut() {
            *depth -= 1;
            if *depth == 0 {
                *owner = None;
                host_lock::FREED.notify_one();
            }
        }
    }
}

//#endregion

//#region "Time driver"

/// The time driver of embassy on the clock of the host: the timers wait in a queue, and the host
/// calls `printhor_alarm` at the first expiration
struct HostTimeDriver {
    queue: Mutex<RefCell<Queue>>,
}

embassy_time_driver::time_driver_impl!(static DRIVER: HostTimeDriver = HostTimeDriver {
    queue: Mutex::new(RefCell::new(Queue::new())),
});

impl HostTimeDriver {
    /// Wakes the expired timers and sets the alarm of the host to the next expiration
    fn rearm(&self, queue: &mut Queue) {
        let next = queue.next_expiration(now_us());
        let at = if next == u64::MAX { -1.0 } else { next as f64 };
        // SAFETY: an import with a plain argument
        unsafe { js::set_alarm(at) }
    }
}

impl embassy_time_driver::Driver for HostTimeDriver {
    fn now(&self) -> u64 {
        now_us()
    }

    fn schedule_wake(&self, at: u64, waker: &Waker) {
        critical_section::with(|cs| {
            let mut queue = self.queue.borrow_ref_mut(cs);
            if queue.schedule_wake(at, waker) {
                self.rearm(&mut queue);
            }
        })
    }
}

/// The alarm of the host went off: the expired timers wake their tasks
#[unsafe(no_mangle)]
pub extern "C" fn printhor_alarm() {
    critical_section::with(|cs| DRIVER.rearm(&mut DRIVER.queue.borrow_ref_mut(cs)));
}

//#endregion

//#region "Executor"

/// The executor of the firmware, polled by the host (see `pend`): set once, never freed
static EXECUTOR: AtomicPtr<embassy_executor::raw::Executor> = AtomicPtr::new(core::ptr::null_mut());

/// The executor, once started
fn executor() -> Option<&'static embassy_executor::raw::Executor> {
    let ptr = EXECUTOR.load(Ordering::Acquire);
    // SAFETY: null, or the executor leaked by [start] (never freed)
    unsafe { ptr.as_ref() }
}

/// A task woke: the host polls the executor soon
#[unsafe(export_name = "__pender")]
fn __pender(_context: *mut ()) {
    // SAFETY: an import without arguments
    unsafe { js::pend() }
}

/// Creates the executor of the firmware and spawns its first tasks with `init` (the firmware's
/// `printhor_start`). Only the first call does it
pub fn start(init: impl FnOnce(embassy_executor::Spawner)) {
    if executor().is_some() {
        return;
    }
    let executor: &'static mut embassy_executor::raw::Executor =
        Box::leak(Box::new(embassy_executor::raw::Executor::new(core::ptr::null_mut())));
    EXECUTOR.store(executor, Ordering::Release);
    if let Some(executor) = self::executor() {
        init(executor.spawner());
    }
}

/// The spawner of the executor, once started (the step ticker spawns its task with it)
#[cfg(feature = "with-motion")]
pub(crate) fn spawner() -> Option<embassy_executor::Spawner> {
    executor().map(|executor| executor.spawner())
}

/// Runs the tasks that woke (the host calls it after `pend`)
#[unsafe(no_mangle)]
pub extern "C" fn printhor_poll() {
    if let Some(executor) = executor() {
        // SAFETY: the host never calls it from within a call into the module (it is not reentrant)
        unsafe { executor.poll() }
    }
}

//#endregion

//#region "Memory for the host"

/// Room for `len` bytes the host is about to pass (a serial input, the EEPROM): freed with
/// [printhor_free]
#[unsafe(no_mangle)]
pub extern "C" fn printhor_alloc(len: usize) -> *mut u8 {
    let mut room = std::vec![0u8; len.max(1)].into_boxed_slice();
    let ptr = room.as_mut_ptr();
    core::mem::forget(room);
    ptr
}

/// Frees the room of [printhor_alloc]
///
/// # Safety
/// `ptr` and `len` must be those of a call to [printhor_alloc], freed once
#[unsafe(no_mangle)]
pub unsafe extern "C" fn printhor_free(ptr: *mut u8, len: usize) {
    if !ptr.is_null() {
        // SAFETY: the box made by printhor_alloc (see its contract)
        drop(unsafe { Box::from_raw(core::ptr::slice_from_raw_parts_mut(ptr, len.max(1))) });
    }
}

/// The bytes at `ptr` (the host wrote them there)
///
/// # Safety
/// `ptr` must point to `len` readable bytes (or be null with `len` 0)
unsafe fn host_bytes<'a>(ptr: *const u8, len: usize) -> &'a [u8] {
    if ptr.is_null() || len == 0 {
        &[]
    } else {
        // SAFETY: see the contract
        unsafe { core::slice::from_raw_parts(ptr, len) }
    }
}

//#endregion

//#region "Serial input, EEPROM, telemetry, log"

/// Bytes a host sent to a serial port ([PORT_USB], [PORT_1] or [PORT_2]): the firmware reads them
/// in order. Returns how many were taken (all of them, but when the port does not exist: 0)
///
/// # Safety
/// `ptr` must point to `len` readable bytes (the room of [printhor_alloc])
#[unsafe(no_mangle)]
pub unsafe extern "C" fn printhor_serial_in(port: u32, ptr: *const u8, len: usize) -> usize {
    // SAFETY: see the contract
    crate::board::mocked_peripherals::host_serial_in(port, unsafe { host_bytes(ptr, len) })
}

/// The EEPROM content kept by the host from a previous run: before [printhor_start]
///
/// # Safety
/// `ptr` must point to `len` readable bytes (the room of [printhor_alloc])
#[unsafe(no_mangle)]
pub unsafe extern "C" fn printhor_eeprom_load(ptr: *const u8, len: usize) {
    // SAFETY: see the contract
    crate::board::mocked_peripherals::eeprom_load(unsafe { host_bytes(ptr, len) });
}

/// The state of the firmware and of the board, handed over with `telemetry` (see
/// [crate::telemetry])
#[unsafe(no_mangle)]
pub extern "C" fn printhor_telemetry() {
    telemetry_out(&crate::telemetry::snapshot());
}

/// The most verbose log level handed over (1: error ... 5: trace; 0: none)
#[unsafe(no_mangle)]
pub extern "C" fn printhor_set_log_level(level: u32) {
    #[cfg(feature = "with-log")]
    log::set_max_level(match level {
        0 => log::LevelFilter::Off,
        1 => log::LevelFilter::Error,
        2 => log::LevelFilter::Warn,
        3 => log::LevelFilter::Info,
        4 => log::LevelFilter::Debug,
        _ => log::LevelFilter::Trace,
    });
    #[cfg(not(feature = "with-log"))]
    let _ = level;
}

/// The logger of the firmware: every line to the host
#[cfg(feature = "with-log")]
struct HostLogger;

#[cfg(feature = "with-log")]
impl log::Log for HostLogger {
    fn enabled(&self, metadata: &log::Metadata) -> bool {
        metadata.level() <= log::max_level()
    }

    fn log(&self, record: &log::Record) {
        if self.enabled(record.metadata()) {
            let line = std::format!("{}", record.args());
            // SAFETY: the host copies the bytes before returning
            unsafe { js::log(record.level() as u32, line.as_ptr(), line.len()) }
        }
    }

    fn flush(&self) {}
}

/// Installs the logger (info and above, until the host asks for another level), and a panic hook
/// that hands the panic over to the host as an error line (the module traps right after it)
pub(crate) fn init_logger() {
    std::panic::set_hook(Box::new(|info| {
        let line = std::format!("panicked: {info}");
        // SAFETY: the host copies the bytes before returning
        unsafe { js::log(1, line.as_ptr(), line.len()) }
    }));
    #[cfg(feature = "with-log")]
    {
        static LOGGER: HostLogger = HostLogger;
        if log::set_logger(&LOGGER).is_ok() {
            log::set_max_level(log::LevelFilter::Info);
        }
    }
}

//#endregion
