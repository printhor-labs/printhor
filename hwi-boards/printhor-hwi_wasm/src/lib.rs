#![allow(stable_features)]
// The printhor icon in the sidebar and the browser tab of the documentation (rustdoc, docs.rs)
#![doc(
    html_logo_url = "https://raw.githubusercontent.com/printhor-labs/printhor/main/doc/logo/printhor-icon.svg",
    html_favicon_url = "https://raw.githubusercontent.com/printhor-labs/printhor/main/doc/logo/printhor-icon.svg"
)]
//! A simulated board that runs the firmware in a web browser: the firmware built for
//! `wasm32-unknown-unknown` with the `wasm` board feature is a WebAssembly module that Printhor
//! Studio runs in a Web Worker, and shows in its simulator panel.
//!
//! - [host]: the interface with the JavaScript that runs the module (its imports and exports), the
//!   executor and the time driver of embassy on the event loop of the browser
//! - [simulation]: the machine the firmware drives (the model of the native simulator, at the pace
//!   of a real machine)
//! - [telemetry]: the state of the board and of the firmware, for the panel
//!
//! The serial ports go to the host: the USB one is shared by the console of Printhor Studio and
//! the hosts that connect to the relay of the Studio helper (Pronterface, Universal G-code Sender,
//! by WebSocket, TCP or a pseudo-terminal).

// `async-gcode` serves the input streams of the serial ports, `embedded-hal` the PWM of the outputs
#[cfg(not(any(feature = "with-serial-usb", feature = "with-serial-port-1", feature = "with-serial-port-2")))]
use async_gcode as _;

// What the browser board does not simulate yet (Printhor Studio does not offer it on this board)
#[cfg(feature = "with-sd-card")]
compile_error!("with-sd-card: the browser simulator has no SD card yet");
#[cfg(feature = "with-print-job")]
compile_error!("with-print-job: the browser simulator has no SD card yet (print jobs are streamed by a host)");
#[cfg(feature = "with-spi")]
compile_error!("with-spi: the browser simulator has no SPI bus");
#[cfg(feature = "with-i2c")]
compile_error!("with-i2c: the browser simulator has no I2C bus");
#[cfg(feature = "with-trinamic")]
compile_error!("with-trinamic: the browser simulator has no Trinamic drivers yet");
#[cfg(feature = "with-motion-core")]
compile_error!("with-motion-core: the browser runs the firmware on a single thread");
#[cfg(feature = "with-motion-broadcast")]
compile_error!("with-motion-broadcast: the browser simulator has no servos over I2C");
#[cfg(feature = "with-motion-delta-kinematics")]
compile_error!("with-motion-delta-kinematics: the delta kinematics is not implemented yet");
#[cfg(feature = "with-motion-anthropomorphic-kinematics")]
compile_error!("with-motion-anthropomorphic-kinematics: the browser simulator is a cartesian or Core-XY machine");

mod board;
pub use board::Contract;

pub mod host;
pub mod simulation;
pub mod telemetry;
