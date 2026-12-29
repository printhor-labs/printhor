#![no_std]
#![doc = include_str!("../README.md")]
// The printhor icon in the sidebar and the browser tab of the documentation (rustdoc, docs.rs)
#![doc(
    html_logo_url = "https://raw.githubusercontent.com/printhor-labs/printhor/main/doc/logo/printhor-icon.svg",
    html_favicon_url = "https://raw.githubusercontent.com/printhor-labs/printhor/main/doc/logo/printhor-icon.svg"
)]
extern crate alloc;
// `async-gcode` serves the input streams of the serial ports: without any of them it is not used,
// which cargo would report as an unused dependency
#[cfg(not(any(feature = "with-serial-usb", feature = "with-serial-port-1", feature = "with-serial-port-2")))]
use async_gcode as _;

cfg_if::cfg_if! {
    if #[cfg(feature = "odyssey_stm32mp135d")] {
        mod board_stm32mp135d;
        pub use board_stm32mp135d::Contract;
        /// The main executor (see the `main` of the firmware)
        pub use embassy_stm32mp13::executor::Executor;
    }
}
