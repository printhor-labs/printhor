//! The peripherals of the board, simulated: they feed the physical model ([crate::simulation]) and
//! what the firmware reads back comes from it

#[cfg(any(feature = "with-hot-bed", feature = "with-hot-end", feature = "with-chamber"))]
mod mocked_adc;
#[cfg(any(feature = "with-hot-bed", feature = "with-hot-end", feature = "with-chamber"))]
pub use mocked_adc::*;

mod host_serial;
pub use host_serial::*;

mod mocked_pin;
pub use mocked_pin::*;

mod mocked_pwm;
#[allow(unused)]
pub use mocked_pwm::*;

mod mocked_eeprom;
#[allow(unused)]
pub use mocked_eeprom::*;

mod mocked_wdt;
pub use mocked_wdt::*;
