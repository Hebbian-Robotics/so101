//! Choose a registered SO-101 arm and bind an assigned serial to a local device.

use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use anyhow::{Context, bail, ensure};
use hebbian_rua_controller::config::ControllerConfigInput;
use hebbian_so101::calibration::lerobot_calibration_root;
use hebbian_so101::discovery::{
    self, ControllerMatch, ControllerSerial, RegisteredController, UsbController,
};
use hebbian_so101::registry::{CalibrationInstallation, install_calibration};
use hebbian_so101::settings::FeetechSettings;
use hebbian_so101::setup::default_arm_config_directory;

use crate::config::{FEETECH_BACKEND_NAME, resolve_port};
use crate::registration::CONTROL_GROUP_NAME;

fn registry_directory(directory: Option<&Path>) -> anyhow::Result<PathBuf> {
    directory.map_or_else(default_arm_config_directory, |path| Ok(path.to_owned()))
}

pub fn discover(directory: Option<&Path>) -> anyhow::Result<Vec<ControllerMatch>> {
    discovery::discover(&registry_directory(directory)?)
}

pub fn select_connected(
    directory: Option<&Path>,
    serial: Option<&str>,
) -> anyhow::Result<RegisteredController> {
    let matches = discover(directory)?;
    let requested = serial.map(ControllerSerial::parse).transpose()?;
    discovery::select_controller(&matches, requested.as_ref())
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
    resolve_port(input, |_| {
        let serial = ControllerSerial::parse(serial)?;
        Ok(format!("{USB_REFERENCE}{}", serial.as_str()))
    })
}

/// Resolve deferred references while preserving explicit serial ports and other backends.
pub fn resolve_configured_usb(input: &mut ControllerConfigInput) -> anyhow::Result<()> {
    if input
        .backend
        .as_ref()
        .is_some_and(|backend| backend.name == FEETECH_BACKEND_NAME)
    {
        resolve_port(input, |port| match port.strip_prefix(USB_REFERENCE) {
            Some(serial) => assigned_port(serial, None),
            None => Ok(port.to_owned()),
        })?;
    }
    Ok(())
}

/// Bind downloaded hardware settings to the assigned serial on this controller.
pub fn resolve_assigned_usb(
    input: &mut ControllerConfigInput,
    expected: Option<&str>,
    wait_for_usb: Option<&AtomicBool>,
) -> anyhow::Result<()> {
    if let Some(backend) = &input.backend {
        ensure!(
            backend.name == FEETECH_BACKEND_NAME,
            "Automatic setup supports Feetech hardware; supply --control-group for this backend"
        );
        resolve_port(input, |_| {
            let expected =
                expected.context("The server must assign a USB adapter serial for this arm")?;
            assigned_port(expected, wait_for_usb)
        })?;
    }
    Ok(())
}

fn assigned_port(expected: &str, wait_for_usb: Option<&AtomicBool>) -> anyhow::Result<String> {
    let expected = ControllerSerial::parse(expected)?;
    let directory = default_arm_config_directory()?;
    // WHY: Poll locally before refetching the assignment so missing adapters
    // don't make idle controllers continually download model and policy files.
    let deadline = Instant::now() + Duration::from_mins(1);
    let mut reported_wait = false;
    loop {
        let candidates = discovery::discover(&directory)?;
        let selection = select_usb_port(&expected, &candidates).map(str::to_owned);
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

fn select_usb_port<'a>(
    expected: &ControllerSerial,
    candidates: &'a [ControllerMatch],
) -> anyhow::Result<&'a str> {
    let mut selected_port = None;
    let ambiguous = || {
        anyhow::anyhow!(
            "USB adapter serial {} identifies multiple ports",
            expected.as_str()
        )
    };
    for candidate in candidates {
        let port = match candidate {
            ControllerMatch::Registered { controller, .. }
            | ControllerMatch::Unregistered { controller }
                if &controller.serial == expected =>
            {
                controller.port.as_str()
            }
            ControllerMatch::AmbiguousSerial { serial, .. } if serial == expected => {
                return Err(ambiguous());
            }
            _ => continue,
        };
        if selected_port.replace(port).is_some() {
            return Err(ambiguous());
        }
    }
    selected_port.ok_or_else(|| MissingUsbAdapter(expected.clone()).into())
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
            select_usb_port(&expected, &candidates)
                .unwrap_err()
                .is::<MissingUsbAdapter>()
        );
        candidates.push(candidate(expected.clone(), "/dev/matched"));
        assert_eq!(select_usb_port(&expected, &candidates)?, "/dev/matched");
        candidates.push(candidate(expected.clone(), "/dev/duplicate"));
        assert!(
            !select_usb_port(&expected, &candidates)
                .unwrap_err()
                .is::<MissingUsbAdapter>()
        );
        let ambiguous = ControllerMatch::AmbiguousSerial {
            serial: expected.clone(),
            ports: vec!["/dev/matched".into(), "/dev/duplicate".into()],
        };
        assert!(
            !select_usb_port(&expected, &[ambiguous])
                .unwrap_err()
                .is::<MissingUsbAdapter>()
        );
        Ok(())
    }
}
