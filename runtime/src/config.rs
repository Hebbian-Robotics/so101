//! Per-arm hardware configuration, independent of station policy.

use crate::calibration::validate_encoder_calibration;
#[cfg(feature = "local-arm-discovery-and-commissioning")]
use crate::calibration::{LerobotMotorCalibration, load_calibration};
#[cfg(feature = "local-arm-discovery-and-commissioning")]
use crate::servo_registers::{self, RETURN_DELAY_TIME};
#[cfg(feature = "local-arm-discovery-and-commissioning")]
use crate::settings::FeetechSettings;
use crate::settings::Sign;
#[cfg(feature = "local-arm-discovery-and-commissioning")]
use crate::setup::So101Joint;
#[cfg(feature = "local-arm-discovery-and-commissioning")]
use anyhow::Context;
use serde::{Deserialize, Serialize};
#[cfg(feature = "local-arm-discovery-and-commissioning")]
use std::path::Path;

/// One motor's entry from the arm's `LeRobot` calibration file.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct MotorCalibration {
    pub homing_offset: i64,
    pub range_min: i64,
    pub range_max: i64,
}

/// The share of torque a gripper may use, finite and within `(0, 1]`.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "f64", into = "f64")]
pub struct GripperForceFraction(f64);

impl GripperForceFraction {
    #[must_use]
    pub fn as_f64(self) -> f64 {
        self.0
    }
}

impl TryFrom<f64> for GripperForceFraction {
    type Error = String;

    fn try_from(value: f64) -> Result<Self, Self::Error> {
        if value.is_finite() && value > 0.0 && value <= 1.0 {
            Ok(Self(value))
        } else {
            Err("Gripper force fraction must be finite and in (0, 1]".to_owned())
        }
    }
}

impl From<GripperForceFraction> for f64 {
    fn from(force: GripperForceFraction) -> Self {
        force.0
    }
}

#[cfg(feature = "schema")]
impl schemars::JsonSchema for GripperForceFraction {
    fn inline_schema() -> bool {
        true
    }

    fn schema_name() -> std::borrow::Cow<'static, str> {
        "GripperForceFraction".into()
    }

    fn json_schema(_generator: &mut schemars::SchemaGenerator) -> schemars::Schema {
        schemars::json_schema!({
            "type": "number",
            "exclusiveMinimum": 0.0,
            "maximum": 1.0,
        })
    }
}

/// Position-loop gains the servo must already hold: P, I, D.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct Gains {
    pub p: u8,
    pub i: u8,
    pub d: u8,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct FeetechMotor {
    pub id: u8,
    /// Joint angle = sign * (steps - 2047) * 2 pi / resolution + offset.
    pub sign: Sign,
    pub offset_radians: f64,
    pub calibration: MotorCalibration,
    pub expected_gains: Gains,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct FeetechGripper {
    pub motor: FeetechMotor,
    /// Share of the servo's torque the jaw may use, held while gripping.
    pub force_fraction: GripperForceFraction,
}

/// The SO-101's Feetech bus: where it is and what its servos must look like
/// before torque goes on. The station reads the profile and the `LeRobot`
/// calibration file once and writes the result here.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
pub struct FeetechConfig {
    /// OS device path used by the native serial opener. A supplied bus does not use it.
    pub port: String,
    /// The arm's joints in order.
    pub joints: Vec<FeetechMotor>,
    pub gripper: Option<FeetechGripper>,
    /// Motors on the bus that stay torque-free.
    pub passive_motor_ids: Vec<u8>,
    /// `Return_Delay_Time` every driven servo must already hold; unset skips the
    /// check. Checked in preflight, never written. Each unit adds 2 us per motor
    /// to every bus read; `LeRobot` sets 0, the factory value is 250.
    #[serde(default)]
    pub expected_return_delay_time: Option<u8>,
    pub max_temperature_celsius: f64,
    pub min_voltage_volts: f64,
    pub max_voltage_volts: f64,
}

#[cfg(feature = "local-arm-discovery-and-commissioning")]
fn feetech_motor(
    calibration: &std::collections::BTreeMap<u8, LerobotMotorCalibration>,
    joint: So101Joint,
    motor_id: u8,
    sign: Sign,
    offset_radians: f64,
) -> FeetechMotor {
    let entry = &calibration[&motor_id];
    let gains = servo_registers::position_gains(joint);
    FeetechMotor {
        id: motor_id,
        sign,
        offset_radians,
        calibration: MotorCalibration {
            homing_offset: entry.homing_offset,
            range_min: entry.range_min,
            range_max: entry.range_max,
        },
        expected_gains: Gains {
            p: gains.proportional,
            i: gains.integral,
            d: gains.derivative,
        },
    }
}

/// Build one arm's runtime config from per-arm wiring and its calibration file.
///
/// # Errors
/// Wiring, alignment or calibration is invalid, or the arm has no configured port.
#[cfg(feature = "local-arm-discovery-and-commissioning")]
pub fn load_arm_config(
    gripper_force_fraction: Option<f64>,
    settings: &FeetechSettings,
    arm: &str,
    calibration_root: &Path,
) -> anyhow::Result<FeetechConfig> {
    let gripper_force_fraction = gripper_force_fraction
        .map(GripperForceFraction::try_from)
        .transpose()
        .map_err(anyhow::Error::msg)?;
    settings.validate_profile_mapping(
        &settings.ports.keys().cloned().collect::<Vec<_>>(),
        settings.motor_ids.len(),
        gripper_force_fraction.is_some(),
    )?;
    anyhow::ensure!(
        settings.motor_ids.len() == crate::SO101_JOINT_NAMES.len(),
        "An SO-101 has {} joint motors",
        crate::SO101_JOINT_NAMES.len()
    );
    let calibration = load_calibration(settings, arm, calibration_root)?;
    let joints = So101Joint::ALL
        .into_iter()
        .zip(&settings.motor_ids)
        .zip(&settings.joint_signs)
        .zip(&settings.joint_offsets_radians)
        .map(|(((joint, motor_id), sign), offset)| {
            feetech_motor(&calibration, joint, *motor_id, *sign, *offset)
        })
        .collect();
    let gripper = match (settings.gripper_motor_id, gripper_force_fraction) {
        (Some(motor_id), Some(force_fraction)) => Some(FeetechGripper {
            motor: feetech_motor(
                &calibration,
                So101Joint::Gripper,
                motor_id,
                settings.gripper_sign,
                settings.gripper_offset_radians,
            ),
            force_fraction,
        }),
        _ => None,
    };
    let config = FeetechConfig {
        port: settings
            .ports
            .get(arm)
            .with_context(|| format!("No port for arm {arm}"))?
            .clone(),
        joints,
        gripper,
        passive_motor_ids: settings.passive_motor_ids.clone(),
        expected_return_delay_time: Some(RETURN_DELAY_TIME),
        max_temperature_celsius: settings.max_temperature_celsius,
        min_voltage_volts: settings.min_voltage_volts,
        max_voltage_volts: settings.max_voltage_volts,
    };
    config.validate()?;
    Ok(config)
}

impl FeetechConfig {
    /// Validate a native serial arm configuration, including its device path.
    ///
    /// # Errors
    /// A range or supply interval cannot describe a usable motor mapping.
    pub fn validate(&self) -> anyhow::Result<()> {
        anyhow::ensure!(!self.port.trim().is_empty(), "The Feetech port is empty");
        self.validate_motor_configuration()
    }

    fn validate_motor_configuration(&self) -> anyhow::Result<()> {
        anyhow::ensure!(!self.joints.is_empty(), "The arm has no joint motors");
        anyhow::ensure!(
            [
                self.min_voltage_volts,
                self.max_voltage_volts,
                self.max_temperature_celsius
            ]
            .iter()
            .all(|value| value.is_finite() && *value > 0.0),
            "Feetech temperature and voltage limits must be positive and finite"
        );
        anyhow::ensure!(
            self.min_voltage_volts < self.max_voltage_volts,
            "The Feetech voltage range is empty"
        );
        let mut motor_ids = std::collections::BTreeSet::new();
        for motor_id in self
            .joints
            .iter()
            .map(|motor| motor.id)
            .chain(self.gripper.iter().map(|gripper| gripper.motor.id))
            .chain(self.passive_motor_ids.iter().copied())
        {
            anyhow::ensure!(
                motor_id < 254 && motor_ids.insert(motor_id),
                "Motor ID {motor_id} is reserved or repeated"
            );
        }
        for motor in self
            .joints
            .iter()
            .chain(self.gripper.iter().map(|gripper| &gripper.motor))
        {
            let calibration = &motor.calibration;
            validate_encoder_calibration(
                motor.id,
                calibration.homing_offset,
                calibration.range_min,
                calibration.range_max,
            )?;
            anyhow::ensure!(
                motor.offset_radians.is_finite(),
                "Motor {} offset must be finite",
                motor.id
            );
        }
        Ok(())
    }
}

pub(crate) struct ValidatedFeetechConfig(FeetechConfig);

impl TryFrom<FeetechConfig> for ValidatedFeetechConfig {
    type Error = anyhow::Error;

    fn try_from(config: FeetechConfig) -> anyhow::Result<Self> {
        config.validate_motor_configuration()?;
        Ok(Self(config))
    }
}

impl std::ops::Deref for ValidatedFeetechConfig {
    type Target = FeetechConfig;

    fn deref(&self) -> &Self::Target {
        &self.0
    }
}
