//! The digital pins of the board: their levels in one table, that the simulation and the telemetry
//! read (see [crate::telemetry::PIN_NAMES])

use std::sync::Mutex;

/// The pins of the board (the numbers of the board setup)
pub const NUM_PINS: usize = 100usize;

/// The level of every pin
pub(crate) struct PinState {
    digital: [bool; NUM_PINS],
    /// The pins the firmware took (a [MockedIOPin] was made for it)
    used: [bool; NUM_PINS],
}

impl PinState {
    const fn new() -> Self {
        Self {
            digital: [false; NUM_PINS],
            used: [false; NUM_PINS],
        }
    }

    fn set(&mut self, id: u8, state: bool) {
        if let Some(level) = self.digital.get_mut(id as usize) {
            *level = state;
        }
    }

    fn get(&self, id: u8) -> bool {
        self.digital.get(id as usize).copied().unwrap_or(false)
    }
}

/// The pins of the board: one thread (see [crate::host]), never contended
static PINS: Mutex<PinState> = Mutex::new(PinState::new());

fn pins() -> std::sync::MutexGuard<'static, PinState> {
    PINS.lock().unwrap_or_else(std::sync::PoisonError::into_inner)
}

/// The pins of the X, Y and Z end-stops (the numbers of the board setup)
#[cfg(all(feature = "with-motion", feature = "with-endstops"))]
pub const END_STOP_PINS: [u8; 3] = [8, 9, 10];

/// Sets the end-stop pins as the simulated head leaves them (high: pressed), as a switch does on
/// a board, whether the firmware reads them or not: the firmware sets them too when it reads them
/// (homing), the telemetry before every snapshot
#[cfg(all(feature = "with-motion", feature = "with-endstops"))]
pub fn sync_end_stop_pins() {
    use crate::simulation::{Axis, end_stop_active};
    let levels = [Axis::X, Axis::Y, Axis::Z].map(end_stop_active);
    let mut pins = pins();
    for (pin, level) in END_STOP_PINS.into_iter().zip(levels) {
        pins.set(pin, level);
    }
}

/// The level of every pin the firmware took: `(pin, level)`
pub fn pin_levels() -> Vec<(u8, bool)> {
    let pins = pins();
    (0..NUM_PINS as u8).filter(|id| pins.used[*id as usize]).map(|id| (id, pins.get(id))).collect()
}

/// A digital pin of the board
pub struct MockedIOPin {
    id: u8,
}

#[allow(unused)]
impl MockedIOPin {
    pub(crate) fn new(id: u8) -> Self {
        if let Some(used) = pins().used.get_mut(id as usize) {
            *used = true;
        }
        Self { id }
    }

    /// The pin number
    pub fn id(&self) -> u8 {
        self.id
    }

    pub fn set_high(&mut self) {
        pins().set(self.id, true)
    }

    pub fn set_low(&mut self) {
        pins().set(self.id, false)
    }

    pub fn toggle(&mut self) {
        let mut pins = pins();
        let level = pins.get(self.id);
        pins.set(self.id, !level)
    }

    pub fn is_low(&self) -> bool {
        !pins().get(self.id)
    }

    pub fn is_high(&self) -> bool {
        pins().get(self.id)
    }
}
