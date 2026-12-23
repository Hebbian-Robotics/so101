//! Opening an SO-101 bus through an operating system serial port.

use anyhow::Context;
#[cfg(feature = "local-arm-discovery-and-commissioning")]
use anyhow::anyhow;
use rustypot::bus::Bus;
use std::time::Duration;

use super::bus::{FeetechBus, motor_definitions};

pub(crate) const BAUD_RATE: u32 = 1_000_000;
/// Longer than a USB serial adapter's 16 ms latency timer, as `LeRobot` uses.
/// A whole state reply is about 1 ms on the wire at 1 Mbaud (six motors, 16
/// bytes each at 10 us a byte), so only the adapter's latency timer keeps this
/// from being shorter. Shorten it only from the `BusTiming` histogram of the
/// adapter in use.
const TIMEOUT: Duration = Duration::from_millis(50);
/// An open serial port owned by rustypot's bus.
pub(crate) fn open_serial(
    path: &str,
    timeout: Duration,
) -> anyhow::Result<Box<dyn serialport::SerialPort>> {
    anyhow::ensure!(!path.trim().is_empty(), "The Feetech port is empty");
    serialport::new(path, BAUD_RATE)
        .timeout(timeout)
        .open()
        .with_context(|| format!("Cannot open the Feetech bus {path}"))
}

/// The Feetech bus used with an operating system serial port.
pub type SerialBus = FeetechBus;

impl FeetechBus {
    /// Open the bus by its configured system serial device path.
    ///
    /// # Errors
    /// The port cannot be opened.
    pub fn open(path: &str, motor_ids: &[u8]) -> anyhow::Result<Self> {
        let device_path = path.to_owned();
        Self::connect(path, motor_ids, move |ids| {
            let serial = open_serial(&device_path, TIMEOUT)?;
            Ok(Bus::new(serial, motor_definitions(ids)))
        })
    }
}

#[cfg(feature = "local-arm-discovery-and-commissioning")]
impl FeetechBus {
    pub(crate) fn set_timeout(&mut self, timeout: Duration) -> anyhow::Result<()> {
        self.connected_bus()?
            .set_timeout(timeout)
            .map_err(|error| anyhow!("Setting Feetech bus timeout: {error}"))
    }

    pub(crate) fn reset_parameters_keep_id(&mut self, id: u8) -> anyhow::Result<()> {
        self.connected_bus()?
            .reset_parameters_keep_id(id)
            .map_err(|error| anyhow!("Motor {id}, restoring parameters: {error}"))
    }

    pub(crate) fn write_acknowledged(
        &mut self,
        id: u8,
        register: &str,
        value: i64,
    ) -> anyhow::Result<()> {
        self.connected_bus()?
            .write_register(id, register, value)
            .map_err(|error| anyhow!("Motor {id}, writing {register}: {error}"))
    }
}

/// Port conditions identifiable when opening a system serial bus.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SerialPortFailure {
    /// The port may be held exclusively by another process or disconnected.
    PossiblyBusy,
    /// The device was not found or did not respond in time.
    Unavailable,
}

/// Classify a port error through any added context. Other failures remain unclassified.
#[must_use]
pub fn serial_port_failure(error: &anyhow::Error) -> Option<SerialPortFailure> {
    use std::io::ErrorKind;
    let kind = if let Some(serial_error) = error.downcast_ref::<serialport::Error>() {
        match serial_error.kind() {
            // serialport also reports failures to acquire exclusivity as NoDevice.
            serialport::ErrorKind::NoDevice => return Some(SerialPortFailure::PossiblyBusy),
            serialport::ErrorKind::Io(ErrorKind::NotFound | ErrorKind::TimedOut) => {
                return Some(SerialPortFailure::Unavailable);
            }
            serialport::ErrorKind::Io(kind) => kind,
            serialport::ErrorKind::InvalidInput | serialport::ErrorKind::Unknown => return None,
        }
    } else {
        error.downcast_ref::<std::io::Error>()?.kind()
    };
    matches!(kind, ErrorKind::WouldBlock | ErrorKind::ResourceBusy)
        .then_some(SerialPortFailure::PossiblyBusy)
}
