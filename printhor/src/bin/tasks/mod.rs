//! Module providing concurrent tasks for system, I/O, motion, actuators and sensors

pub mod task_control;
#[cfg(any(
    feature = "with-motion",
    feature = "with-hot-end",
    feature = "with-hot-bed"
))]
pub mod task_defer;

#[cfg(all(feature = "with-motion", feature = "with-motion-broadcast"))]
pub mod task_motion_broadcast;

#[cfg(any(test, feature = "integration-test"))]
pub mod task_integration;
#[cfg(all(feature = "dialect-rs274ngc", feature = "with-homing"))]
pub mod task_limits;
#[cfg(feature = "with-spindle-vfd")]
pub mod task_vfd;
#[cfg(feature = "dialect-rs274ngc")]
pub mod task_door;
#[cfg(feature = "dialect-rs274ngc")]
pub mod task_inputs;
#[cfg(feature = "with-motion-core")]
pub mod task_motion_core;
#[cfg(feature = "with-print-job")]
pub mod task_print_job;
#[cfg(any(test, feature = "with-sd-card-usb"))]
#[cfg_attr(not(feature = "with-sd-card-usb"), allow(unused))]
pub mod task_card_update;
#[cfg(feature = "with-motion")]
pub mod task_stepper;
#[cfg(any(feature = "with-hot-end", feature = "with-hot-bed", feature = "with-chamber"))]
pub mod task_temperature;
#[cfg(all(feature = "with-motion", feature = "with-trinamic"))]
pub mod task_trinamic;
/// The state of the firmware for the simulator panel of the browser board
#[cfg(feature = "wasm")]
pub mod task_sim_telemetry;
