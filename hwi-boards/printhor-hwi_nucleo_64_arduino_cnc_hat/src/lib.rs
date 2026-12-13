#![no_std]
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
    if #[cfg(feature="nucleo64-f410rb")] {
        mod board_stm32f4;
        pub use board_stm32f4::Contract;
    }
    else if #[cfg(feature="nucleo64-l476rg")] {
        mod board_stm32l4;
        pub use board_stm32l4::Contract;
    }
}
