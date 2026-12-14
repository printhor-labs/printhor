use std::marker::PhantomData;

/// The watchdog: the host is the watchdog of a module in a browser (a module that stops answering
/// is dropped with its worker), so it only counts the pets, for the telemetry
pub struct MockedWatchdog<'a, T> {
    _timeout: u32,
    p: PhantomData<&'a T>,
}

/// The pets of the watchdog since the start
static PETS: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

/// How many times the firmware pet the watchdog
pub fn watchdog_pets() -> u32 {
    PETS.load(core::sync::atomic::Ordering::Relaxed)
}

impl<'a, T> MockedWatchdog<'a, T> {
    pub(crate) const fn new(timeout: u32) -> Self {
        Self {
            _timeout: timeout,
            p: PhantomData,
        }
    }

    pub fn unleash(&mut self) {}

    pub fn pet(&mut self) {
        PETS.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
    }
}
