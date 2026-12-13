#![no_std]
// The printhor icon in the sidebar and the browser tab of the documentation (rustdoc, docs.rs)
#![doc(
    html_logo_url = "https://raw.githubusercontent.com/printhor-labs/printhor/main/doc/logo/printhor-icon.svg",
    html_favicon_url = "https://raw.githubusercontent.com/printhor-labs/printhor/main/doc/logo/printhor-icon.svg"
)]
#![allow(stable_features)]
mod board;
pub use board::Contract;