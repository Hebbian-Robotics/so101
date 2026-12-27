//! Resolve an arm registry entry into SO-101 profile settings.

use anyhow::Context;
use hebbian_so101::discovery::{RegisteredController, UsbController};
use hebbian_so101::settings::FeetechSettings;
use hebbian_so101::setup::{ArmSetup, GripperEndpoints, ModelVariant};
use std::collections::BTreeMap;
use std::path::Path;

pub const CONTROL_GROUP_NAME: &str = "arm";
pub const BASE_PROFILE: &str = "so101";

// Allow bounded serial fault cleanup before the guard takes over.
pub const GUARD_HEARTBEAT_TIMEOUT_SECONDS: f64 = 3.0;

#[derive(Default, serde::Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct ControlGroupMotionOverrides {
    pub motion: MotionOverrides,
    pub trajectory: TrajectoryOverrides,
}

#[derive(Default, serde::Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct MotionOverrides {
    pub default_joint_speed: Option<f64>,
    pub max_joint_speed: Option<f64>,
}

#[derive(Default, serde::Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct TrajectoryOverrides {
    pub acceleration_limit: Option<f64>,
    pub jerk_limit: Option<f64>,
}

fn read_optional_settings<T: serde::de::DeserializeOwned + Default>(
    path: &Path,
) -> anyhow::Result<T> {
    match std::fs::read_to_string(path) {
        Ok(content) => {
            toml::from_str(&content).with_context(|| format!("Cannot parse {}", path.display()))
        }
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => Ok(T::default()),
        Err(error) => Err(error).with_context(|| format!("Cannot read {}", path.display())),
    }
}

#[derive(serde::Deserialize)]
#[serde(deny_unknown_fields)]
struct PowerSettings {
    supply: ServoSupply,
}

#[derive(serde::Deserialize)]
enum ServoSupply {
    #[serde(rename = "5V")]
    FiveVolts,
    #[serde(rename = "12V")]
    TwelveVolts,
}

fn registered_cameras(
    control_group_directory: &Path,
    model_variant: ModelVariant,
) -> anyhow::Result<BTreeMap<String, String>> {
    let model = match model_variant {
        ModelVariant::Stock => "stock",
        ModelVariant::SoftGripperCamera => "soft-gripper-camera",
    };
    let mut cameras = BTreeMap::new();
    if let Some(registry) = control_group_directory.parent().and_then(Path::parent) {
        let mut defaults: BTreeMap<String, BTreeMap<String, String>> =
            read_optional_settings(&registry.join("camera-defaults.toml"))?;
        cameras.extend(defaults.remove(model).unwrap_or_default());
    }
    let overrides: BTreeMap<String, String> =
        read_optional_settings(&control_group_directory.join("cameras.toml"))?;
    cameras.extend(overrides);
    cameras.retain(|_, identity| identity != "none");
    Ok(cameras)
}

pub struct RegisteredArm<'a> {
    controller: &'a UsbController,
    setup: ArmSetup,
    power: Option<PowerSettings>,
    pub cameras: BTreeMap<String, String>,
    pub overrides: ControlGroupMotionOverrides,
}

impl<'a> RegisteredArm<'a> {
    pub fn load(registered: &'a RegisteredController) -> anyhow::Result<Self> {
        let setup_path = registered.directory.join("setup.toml");
        let setup = ArmSetup::load(&setup_path, registered.controller.serial.as_str())
            .with_context(|| {
                format!(
                    "Cannot load {}; run SO-101 setup for this arm",
                    setup_path.display()
                )
            })?;
        setup
            .motor_ids
            .load_named_calibration(&registered.directory.join("calibration.json"))?;
        Ok(Self {
            controller: &registered.controller,
            power: read_optional_settings(&registered.directory.join("power.toml"))?,
            cameras: registered_cameras(&registered.directory, setup.model_variant)?,
            overrides: read_optional_settings(&registered.directory.join("motion.toml"))?,
            setup,
        })
    }

    #[must_use]
    pub fn profile_name(&self) -> String {
        format!("{BASE_PROFILE}-{}", self.setup.serial)
    }

    #[must_use]
    pub fn profile_fragments(&self) -> &'static [&'static str] {
        match self.setup.model_variant {
            ModelVariant::Stock => &[],
            ModelVariant::SoftGripperCamera => &["so101-soft-gripper-camera-assembly"],
        }
    }

    #[must_use]
    pub fn gripper(&self) -> &GripperEndpoints {
        &self.setup.gripper
    }

    pub fn configure_bus(&self, settings: &mut FeetechSettings) {
        if let Some(PowerSettings {
            supply: ServoSupply::FiveVolts,
        }) = self.power
        {
            // ROBOT-SAFETY: Only apply the 5 V ±10% window by explicit selection.
            // A 12 V arm with its servo supply off can also report USB voltage.
            settings.min_voltage_volts = 4.5;
            settings.max_voltage_volts = 5.5;
        }
        let control_group_name = CONTROL_GROUP_NAME.to_owned();
        settings.ports = [(control_group_name.clone(), self.controller.port.clone())].into();
        settings.calibration_ids = [(control_group_name, (&self.controller.serial).into())].into();
        let (joint_motor_ids, gripper_motor_id) = self.setup.motor_ids.motor_ids_in_joint_order();
        settings.motor_ids = joint_motor_ids.into();
        settings.gripper_motor_id = Some(gripper_motor_id);
        settings.joint_signs = self.setup.alignment.joint_signs.into();
        settings.joint_offsets_radians = self.setup.alignment.joint_offsets_radians.into();
        settings.gripper_sign = self.setup.alignment.gripper_sign;
        settings.gripper_offset_radians = self.setup.alignment.gripper_offset_radians;
    }
}
