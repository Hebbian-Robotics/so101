//! The SO-101's Feetech STS3215 servos, driven through rustypot (the library
//! `LeRobot`'s motor bus also uses).
//!
//! The checks before torque goes on are the preflight; torque goes on holding
//! the present pose. An STS3215 has no communication watchdog: with torque on it
//! keeps tracking its last goal until power is lost or torque is turned off, so
//! the arm holds if the executor dies.
//!
//! [`FeetechBus`] takes a serial transport supplied by its caller. Joint signs, offsets, limits and
//! the gripper's endpoints are per arm; the caller supplies them from the
//! profile and the arm's `LeRobot` calibration file.

mod bus;
mod environment;
#[cfg(feature = "os-serial-ports")]
mod serial;
mod servos;
#[cfg(test)]
#[allow(
    clippy::unwrap_used,
    clippy::expect_used,
    clippy::panic,
    reason = "Test assertions fail immediately on unexpected outcomes"
)]
mod tests;
mod units;

pub use bus::{BusTiming, FeetechBus, ServoBus, StateBlock};
pub use rustypot::SerialTransport;
#[cfg(feature = "os-serial-ports")]
pub use serial::SerialBus;
#[cfg(feature = "local-arm-discovery-and-commissioning")]
pub(crate) use serial::{BAUD_RATE, open_serial};
pub use servos::Servos;
pub use units::{radians_to_steps, steps_to_radians};
