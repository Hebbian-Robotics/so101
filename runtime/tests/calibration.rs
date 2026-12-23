#![cfg(feature = "local-arm-discovery-and-commissioning")]

use std::collections::BTreeMap;
use std::path::PathBuf;

use anyhow::{Context, Result};
use hebbian_so101::calibration::{calibrated_joint_limits, load_calibration};
use hebbian_so101::config::load_arm_config;
use hebbian_so101::registry::{CalibrationInstallation, install_calibration};
use hebbian_so101::settings::{FeetechSettings, Sign};
use hebbian_so101::setup::ArmSetup;
use serde_json::json;
use uuid::Uuid;

struct Files(PathBuf);

impl Files {
    fn new() -> Result<Self> {
        let path =
            std::env::temp_dir().join(format!("so101-calibration-contract-{}", Uuid::new_v4()));
        std::fs::create_dir(&path)?;
        Ok(Self(path))
    }
}

impl Drop for Files {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn settings() -> FeetechSettings {
    FeetechSettings {
        ports: BTreeMap::from([("arm".to_owned(), "/dev/so101-arm".to_owned())]),
        calibration_ids: BTreeMap::from([("arm".to_owned(), "so101_arm".to_owned())]),
        motor_ids: vec![1, 2, 3, 4, 5],
        passive_motor_ids: vec![],
        gripper_motor_id: Some(6),
        gripper_sign: Sign::Positive,
        gripper_offset_radians: 0.0,
        max_temperature_celsius: 65.0,
        min_voltage_volts: 10.5,
        max_voltage_volts: 13.0,
        joint_signs: vec![
            Sign::Positive,
            Sign::Negative,
            Sign::Positive,
            Sign::Positive,
            Sign::Positive,
        ],
        joint_offsets_radians: vec![0.0; 5],
    }
}

fn calibration_entries() -> serde_json::Value {
    let motor = |id: u8| {
        json!({
            "id": id,
            "drive_mode": 0,
            "homing_offset": 0,
            "range_min": 500,
            "range_max": 3500,
        })
    };
    json!({
        "shoulder_pan": motor(1),
        "shoulder_lift": motor(2),
        "elbow_flex": motor(3),
        "wrist_flex": motor(4),
        "wrist_roll": motor(5),
        "gripper": motor(6),
    })
}

fn expect_error<T>(result: Result<T>, message: &str) -> Result<anyhow::Error> {
    if let Err(error) = result {
        Ok(error)
    } else {
        anyhow::bail!("{message}")
    }
}

fn write_calibration(
    root: &std::path::Path,
    id: &str,
    entries: &serde_json::Value,
) -> Result<PathBuf> {
    let path = root.join("robots/so_follower").join(format!("{id}.json"));
    std::fs::create_dir_all(path.parent().context("Calibration path has no parent")?)?;
    std::fs::write(&path, serde_json::to_vec_pretty(entries)?)?;
    Ok(path)
}

#[test]
fn registry_installation_never_replaces_differing_local_calibration() -> Result<()> {
    let root = Files::new()?;
    let source = root.0.join("registry-calibration.json");
    let entries = calibration_entries();
    std::fs::write(&source, serde_json::to_vec_pretty(&entries)?)?;
    let settings = settings();

    let installed = install_calibration(&source, &settings, "arm", &root.0)?;
    let CalibrationInstallation::Installed(destination) = installed else {
        anyhow::bail!("First registry calibration was not installed");
    };
    assert_eq!(std::fs::read(&destination)?, std::fs::read(&source)?);
    assert_eq!(
        install_calibration(&source, &settings, "arm", &root.0)?,
        CalibrationInstallation::Unchanged(destination.clone())
    );

    let mut differing = entries.clone();
    differing["gripper"]["range_max"] = json!(3400);
    std::fs::write(&destination, serde_json::to_vec_pretty(&differing)?)?;
    let local = std::fs::read(&destination)?;
    assert_eq!(
        install_calibration(&source, &settings, "arm", &root.0)?,
        CalibrationInstallation::Conflict(destination.clone())
    );
    assert_eq!(std::fs::read(&destination)?, local);
    Ok(())
}

#[test]
fn calibration_ids_stay_inside_the_lerobot_calibration_directory() -> Result<()> {
    let root = Files::new()?;
    for calibration_id in [
        "../escape",
        "nested/escape",
        "nested\\escape",
        "/escape",
        "",
    ] {
        let mut settings = settings();
        settings
            .calibration_ids
            .insert("arm".to_owned(), calibration_id.to_owned());
        let error = expect_error(
            load_calibration(&settings, "arm", &root.0),
            &format!("Accepted calibration id {calibration_id:?}"),
        )?;
        assert!(error.to_string().contains("single file name"), "{error:#}");
    }
    assert!(!root.0.join("escape.json").exists());
    Ok(())
}

#[test]
fn runtime_config_and_joint_limits_round_trip_the_calibration_mapping() -> Result<()> {
    let root = Files::new()?;
    let settings = settings();
    write_calibration(&root.0, "so101_arm", &calibration_entries())?;

    let config = load_arm_config(Some(0.5), &settings, "arm", &root.0)?;
    assert_eq!(config.port, "/dev/so101-arm");
    assert_eq!(
        config
            .joints
            .iter()
            .map(|motor| motor.id)
            .collect::<Vec<_>>(),
        [1, 2, 3, 4, 5]
    );
    assert_eq!(config.joints[1].sign, -1);
    assert_eq!(config.joints[1].expected_gains.p, 32);
    assert_eq!(config.joints[2].expected_gains.p, 32);
    assert_eq!(
        config.gripper.as_ref().map(|gripper| gripper.motor.id),
        Some(6)
    );
    config.validate()?;

    let limits = calibrated_joint_limits(&settings, "arm", &root.0)?;
    assert_eq!(limits.len(), 5);
    for (lower, upper) in limits {
        assert!(lower < upper, "reversed calibrated joint limits");
    }
    Ok(())
}

#[test]
fn setup_files_reject_the_wrong_arm_and_unusable_model_values() -> Result<()> {
    let root = Files::new()?;
    let path = root.0.join("setup.toml");
    std::fs::write(&path, "serial = \"board\"\n")?;
    ArmSetup::load(&path, "board")?;
    let error = expect_error(
        ArmSetup::load(&path, "other"),
        "Accepted the wrong setup serial",
    )?;
    assert!(
        error.to_string().contains("Setup serial does not match"),
        "{error:#}"
    );

    for (contents, fragment) in [
        (
            "serial = \"board\"\n[alignment]\njoint_offsets_radians = [nan, 0.0, 0.0, 0.0, 0.0]\n",
            "Setup offsets must be finite",
        ),
        (
            "serial = \"board\"\n[gripper]\nclosed_position_radians = 1.0\nopen_position_radians = 1.0\n",
            "Invalid gripper endpoints",
        ),
    ] {
        std::fs::write(&path, contents)?;
        let error = expect_error(ArmSetup::load(&path, "board"), "Accepted an unusable setup")?;
        assert!(error.to_string().contains(fragment), "{error:#}");
    }

    std::fs::write(&path, "serial = \"board\"\n")?;
    std::fs::write(root.0.join(".calibration-pending"), "backup")?;
    let error = expect_error(
        ArmSetup::load(&path, "board"),
        "Accepted an interrupted calibration",
    )?;
    assert!(
        error
            .to_string()
            .contains("calibration save did not finish"),
        "{error:#}"
    );
    Ok(())
}
