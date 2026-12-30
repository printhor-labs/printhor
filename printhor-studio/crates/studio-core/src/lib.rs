//! Printhor Studio core: the model and the logic shared by the web app (wasm32) and the native tools.
//!
//! - [catalog]: what a printhor checkout offers to configure (boards, features, parameters)
//! - [cfg](mod@cfg): `cfg(...)` expressions of the sources, evaluated against a feature selection
//! - [console]: the serial console of a running printhor (replies, `M115`, `M503` checks)
//! - [features]: cargo feature resolution across the firmware and the board crates
//! - [spec]: the build specification (the saved configuration) and the build it describes
//! - [geometry]: the machine geometry as edited (operating area, margins, G-code origin)
//! - [machine]: the purpose and the kinematics of the machine, and its geometry (schematic)
//! - [layout]: the parameter panels of the UI and the order of their inputs
//! - [extrusion]: the extrusion per motor step of an FDM printer (E steps per step of an axis)
//! - [run_current]: the run current of a stepper motor for the load, speed and acceleration of its axis
//! - [validate]: checks before building (features, values, motion timing)
//! - [verify]: the guided tests and calibrations against a running printhor
//! - [mcu]: the MCU bench (motion metrics and micro-benchmarks) against the limits of the machine
//! - [settings]: the runtime settings script (G-code + `M500`)
//! - [format]: numbers as text (parameters, G-code, UI figures)
//! - [image]: ELF → BIN / UF2, size report
//! - [import]: the configuration of another firmware (Klipper's `printer.cfg`, Marlin's
//!   `Configuration.h`), and its pins checked against the board
//! - [footprint]: measured flash/RAM of builds, and the estimate of a configuration
//! - [helper]: the protocol of the local build helper
//! - [flash]: the flashing assistant steps
//! - [prebuilt]: the firmwares published by the repository, and the configuration that builds them
//! - [sim]: the browser simulator (the state its module publishes, the lines of its serial ports)
//! - [i18n]: the languages of the studio (English, Spanish): [t!], [n!], [i18n::tr]
//!
//! No browser or OS dependencies: everything here runs and is tested natively.

pub mod catalog;
pub mod cfg;
pub mod console;
pub mod extrusion;
pub mod features;
pub mod flash;
pub mod footprint;
pub mod format;
mod gcode_writer;
pub mod geometry;
pub mod helper;
pub mod i18n;
pub mod image;
pub mod import;
pub mod laser_tests;
pub mod layout;
pub mod machine;
pub mod mcu;
pub mod prebuilt;
pub mod print_cut;
pub mod print_tests;
pub mod run_current;
pub mod sd_job;
pub mod settings;
pub mod sim;
pub mod spec;
pub mod thermistor;
pub mod validate;
pub mod verify;

#[cfg(test)]
pub(crate) mod test_support;

pub use catalog::Catalog;
pub use spec::BuildSpec;
