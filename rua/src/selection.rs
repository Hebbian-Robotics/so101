//! Choose a registered SO-101 arm and bind an assigned serial to a local device.

use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use anyhow::{Context, bail};
use hebbian_rua_controller::config::ControllerConfigInput;
use hebbian_rua_controller::hardware::profile::DeviceSource;
use hebbian_so101::calibration::lerobot_calibration_root;
use hebbian_so101::config::FeetechConfig;
use hebbian_so101::discovery::{
    self, ControllerMatch, ControllerSerial, RegisteredController, UsbController,
};
use hebbian_so101::registry::{CalibrationInstallation, install_calibration};
use hebbian_so101::settings::FeetechSettings;
use hebbian_so101::setup::default_arm_config_directory;

use crate::config::settings;
use crate::registration::CONTROL_GROUP_NAME;

fn registry_directory(directory: Option<&Path>) -> anyhow::Result<PathBuf> {
    directory.map_or_else(default_arm_config_directory, |path| Ok(path.to_owned()))
}

pub fn discover(directory: Option<&Path>) -> anyhow::Result<Vec<ControllerMatch>> {
    discovery::discover(&registry_directory(directory)?)
}

pub fn select_connected(
    inventory: &[ControllerMatch],
    serial: Option<&str>,
) -> anyhow::Result<RegisteredController> {
    let requested = serial.map(ControllerSerial::parse).transpose()?;
    discovery::select_controller(inventory, requested.as_ref())
}

pub fn select_remote(
    directory: Option<&Path>,
    serial: &str,
) -> anyhow::Result<RegisteredController> {
    let serial = ControllerSerial::parse(serial)?;
    Ok(RegisteredController {
        directory: registry_directory(directory)?
            .join("arms")
            .join(serial.as_str()),
        controller: UsbController {
            serial,
            // The assigned controller resolves the serial to its local device at startup.
            port: "remote".to_owned(),
        },
    })
}

fn install_registered_calibration(
    registered: &RegisteredController,
    settings: &FeetechSettings,
    root: &Path,
) -> anyhow::Result<Option<PathBuf>> {
    match install_calibration(
        &registered.directory.join("calibration.json"),
        settings,
        CONTROL_GROUP_NAME,
        root,
    )? {
        CalibrationInstallation::Installed(path) => Ok(Some(path)),
        CalibrationInstallation::Unchanged(_) => Ok(None),
        CalibrationInstallation::Conflict(path) => bail!(
            "Local calibration {} differs from the registry. Reconcile the arm's calibration before using automatic selection; existing data was preserved",
            path.display()
        ),
    }
}

/// Return the new file's path if local calibration was installed.
pub fn install_local_calibration(
    registered: &RegisteredController,
    settings: &FeetechSettings,
) -> anyhow::Result<Option<PathBuf>> {
    install_registered_calibration(registered, settings, &lerobot_calibration_root())
}

/// Keep limits and motor settings tied to one private snapshot for this assignment.
pub fn snapshot_calibration(
    registered: &RegisteredController,
    settings: &FeetechSettings,
) -> anyhow::Result<tempfile::TempDir> {
    let root = tempfile::tempdir()?;
    install_registered_calibration(registered, settings, root.path())?;
    Ok(root)
}

const USB_REFERENCE: &str = "usb-serial:";

/// Defer port selection until this control group's controller process starts.
pub fn assign_usb(input: &mut ControllerConfigInput, serial: &str) -> anyhow::Result<()> {
    let mut bus = settings(input)?;
    let serial = ControllerSerial::parse(serial)?;
    bus.port = format!("{USB_REFERENCE}{}", serial.as_str());
    let backend = input.backend.as_mut().context("Missing Feetech backend")?;
    backend.settings = serde_json::to_value(bus)?;
    Ok(())
}

pub(crate) fn bind_usb(
    bus: &mut FeetechConfig,
    source: DeviceSource<'_>,
) -> anyhow::Result<Option<String>> {
    let (serial, shutdown) = match source {
        DeviceSource::Configured => {
            let Some(serial) = bus.port.strip_prefix(USB_REFERENCE) else {
                return Ok(None);
            };
            (serial, None)
        }
        DeviceSource::Assigned { serial, shutdown } => (
            serial.context("The server must assign a USB adapter serial for this arm")?,
            shutdown,
        ),
    };
    let controller = assigned_controller(&ControllerSerial::parse(serial)?, shutdown)?;
    bus.port = controller.port;
    Ok(Some(controller.serial.as_str().to_owned()))
}

fn assigned_controller(
    expected: &ControllerSerial,
    wait_for_usb: Option<&AtomicBool>,
) -> anyhow::Result<UsbController> {
    let directory = default_arm_config_directory()?;
    // WHY: Poll locally before refetching the assignment so missing adapters
    // don't make idle controllers continually download model and policy files.
    let deadline = Instant::now() + Duration::from_mins(1);
    let mut reported_wait = false;
    loop {
        let candidates = discovery::discover(&directory)?;
        let selection = select_usb_controller(expected, &candidates).cloned();
        if let Err(error) = &selection
            && error.is::<MissingUsbAdapter>()
            && wait_for_usb.is_some_and(|shutdown| !shutdown.load(Ordering::Acquire))
            && Instant::now() < deadline
        {
            if !reported_wait {
                eprintln!("Waiting for USB adapter {}", expected.as_str());
                reported_wait = true;
            }
            std::thread::sleep(Duration::from_secs(1));
        } else {
            return selection;
        }
    }
}

#[derive(Debug)]
pub struct MissingUsbAdapter(ControllerSerial);

impl std::fmt::Display for MissingUsbAdapter {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            formatter,
            "USB adapter {} is not connected",
            self.0.as_str()
        )
    }
}

impl std::error::Error for MissingUsbAdapter {}

fn select_usb_controller<'a>(
    expected: &ControllerSerial,
    candidates: &'a [ControllerMatch],
) -> anyhow::Result<&'a UsbController> {
    let mut selected_controller = None;
    let ambiguous = || {
        anyhow::anyhow!(
            "USB adapter serial {} identifies multiple ports",
            expected.as_str()
        )
    };
    for candidate in candidates {
        let controller = match candidate {
            ControllerMatch::Registered { controller, .. }
            | ControllerMatch::Unregistered { controller }
                if &controller.serial == expected =>
            {
                controller
            }
            ControllerMatch::AmbiguousSerial { serial, .. } if serial == expected => {
                return Err(ambiguous());
            }
            _ => continue,
        };
        if selected_controller.replace(controller).is_some() {
            return Err(ambiguous());
        }
    }
    selected_controller.ok_or_else(|| MissingUsbAdapter(expected.clone()).into())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn selects_only_a_unique_port_for_the_assigned_usb_serial() -> anyhow::Result<()> {
        let expected = ControllerSerial::parse("ARM_A")?;
        let candidate = |serial: ControllerSerial, port: &str| ControllerMatch::Unregistered {
            controller: UsbController {
                serial,
                port: port.into(),
            },
        };
        let mut candidates = vec![candidate(ControllerSerial::parse("ARM_B")?, "/dev/other")];
        assert!(
            select_usb_controller(&expected, &candidates)
                .unwrap_err()
                .is::<MissingUsbAdapter>()
        );
        candidates.push(candidate(expected.clone(), "/dev/matched"));
        assert_eq!(
            select_usb_controller(&expected, &candidates)?.port,
            "/dev/matched"
        );
        candidates.push(candidate(expected.clone(), "/dev/duplicate"));
        assert!(
            !select_usb_controller(&expected, &candidates)
                .unwrap_err()
                .is::<MissingUsbAdapter>()
        );
        let ambiguous = ControllerMatch::AmbiguousSerial {
            serial: expected.clone(),
            ports: vec!["/dev/matched".into(), "/dev/duplicate".into()],
        };
        assert!(
            !select_usb_controller(&expected, &[ambiguous])
                .unwrap_err()
                .is::<MissingUsbAdapter>()
        );
        Ok(())
    }
}
