use std::path::Path;
use std::sync::Mutex;
use std::time::Instant;

use anyhow::{Context, ensure};
use nalgebra::Isometry3;
use ort::session::Session;
use ort::value::Tensor;

// CONSTRAINT: The checkpoint's input and output vectors use this exact order.
pub const JOINT_NAMES: [&str; 5] = [
    "shoulder_pan",
    "shoulder_lift",
    "elbow_flex",
    "wrist_flex",
    "wrist_roll",
];
pub const JOINT_COUNT: usize = JOINT_NAMES.len();
type ObservationFrame = [[f64; JOINT_COUNT]; 3];
const HISTORY_FRAMES: usize = 10;
const GOAL_SIZE: usize = 21;

/// The controller must check and apply the same limits used during training.
#[derive(Debug)]
pub struct TrainingLeadLaw {
    pub static_radians: f64,
    pub following_seconds: f64,
    pub max_joint_speed: f64,
    pub load_limited_radians: [f64; JOINT_COUNT],
}

fn parse_lead_law(
    static_radians: &str,
    following_seconds: &str,
    max_joint_speed: &str,
    load_limited_radians: &str,
) -> anyhow::Result<TrainingLeadLaw> {
    let number = |name: &str, metadata: &str| -> anyhow::Result<f64> {
        let value: f64 = metadata
            .parse()
            .with_context(|| format!("Invalid `{name}` metadata"))?;
        ensure!(
            value.is_finite() && value >= 0.0,
            "The policy's `{name}` must be finite and not negative"
        );
        Ok(value)
    };
    let load_limited_radians =
        parse_joint_vector("target_lead_load_limited_radians", load_limited_radians)?;
    ensure!(
        load_limited_radians.iter().all(|limit| *limit > 0.0),
        "The policy's `target_lead_load_limited_radians` must be positive"
    );
    Ok(TrainingLeadLaw {
        static_radians: number("target_lead_static_radians", static_radians)?,
        following_seconds: number("target_lead_following_seconds", following_seconds)?,
        max_joint_speed: number("target_lead_max_joint_speed", max_joint_speed)?,
        load_limited_radians,
    })
}

// CONSTRAINT: Per-joint vectors in the model's metadata, as JSON arrays of five numbers.
fn parse_joint_vector(name: &str, metadata: &str) -> anyhow::Result<[f64; JOINT_COUNT]> {
    let values: [f64; JOINT_COUNT] =
        serde_json::from_str(metadata).with_context(|| format!("Invalid `{name}` metadata"))?;
    ensure!(
        values.iter().all(|value| value.is_finite()),
        "The policy's `{name}` must be finite"
    );
    Ok(values)
}

// CONSTRAINT: The trained model's action metadata defines the target mapping: the default pose
// plus a per-joint scale times the action. The controller applies the lead law.
// WHY: An absolute target lets a constant action hold the arm still as it settles.
struct ActionMapping {
    offset: [f64; JOINT_COUNT],
    scale: [f64; JOINT_COUNT],
}

impl ActionMapping {
    fn parse(offset: &str, scale: &str) -> anyhow::Result<Self> {
        let scale = parse_joint_vector("action_scale_radians", scale)?;
        ensure!(
            scale.iter().all(|value| *value > 0.0),
            "The policy's action scale must be positive"
        );
        Ok(Self {
            offset: parse_joint_vector("action_offset_radians", offset)?,
            scale,
        })
    }

    fn desired_position(&self, joint: usize, action: f64) -> f64 {
        self.offset[joint] + self.scale[joint] * action
    }
}

// CONSTRAINT: Timing is part of this trained controller's action and history contract.
pub const CONTROL_FREQUENCY_HERTZ: f64 = 50.0;
const METHOD: &str = "supermimic_official_so101_pose_v1";
const ACTION_MODE: &str = "default_pose_offset";

struct HardwareBinding {
    hardware: String,
    robot_urdf_sha256: String,
}

impl HardwareBinding {
    // CONSTRAINT: The policy's goals are poses of the robot tool frame of the URDF it was trained on;
    // refuse an arm configured with another URDF.
    fn require_urdf(
        &self,
        control_group_urdf: &Path,
        control_group_urdf_sha256: &str,
    ) -> anyhow::Result<()> {
        ensure!(
            self.robot_urdf_sha256 == control_group_urdf_sha256,
            "The policy model is released for {} (URDF sha256 {}), but the arm is configured with {} (sha256 {control_group_urdf_sha256})",
            self.hardware,
            self.robot_urdf_sha256,
            control_group_urdf.display()
        );
        Ok(())
    }
}

fn sha256_hex(bytes: &[u8]) -> String {
    use sha2::{Digest, Sha256};
    use std::fmt::Write;
    Sha256::digest(bytes)
        .iter()
        .fold(String::with_capacity(64), |mut hex, byte| {
            let _ = write!(hex, "{byte:02x}");
            hex
        })
}

// CONSTRAINT: ONNX Runtime allows one environment per process, and a process holds more
// than one policy (each arm's control loop, and its ghost's rehearsal).
fn runtime_environment() -> anyhow::Result<ort::environment::Environment> {
    static ENVIRONMENT: Mutex<Option<ort::environment::Environment>> = Mutex::new(None);
    let mut shared = ENVIRONMENT
        .lock()
        .map_err(|_| anyhow::anyhow!("The policy runtime environment lock is poisoned"))?;
    if let Some(environment) = shared.as_ref() {
        return Ok(environment.clone());
    }
    let library_path = std::env::var_os("ORT_DYLIB_PATH")
        .filter(|value| !value.is_empty())
        .map_or_else(
            || {
                format!(
                    "{}onnxruntime{}",
                    std::env::consts::DLL_PREFIX,
                    std::env::consts::DLL_SUFFIX
                )
                .into()
            },
            std::path::PathBuf::from,
        );
    let environment = ort::init_from(&library_path)
        .with_context(|| {
            format!(
                "Cannot load ONNX Runtime from {}; set ORT_DYLIB_PATH to a compatible library",
                library_path.display()
            )
        })?
        .build()
        .context("Cannot start ONNX Runtime")?;
    *shared = Some(environment.clone());
    Ok(environment)
}

/// Raw inference output. Apply the trained lead law and joint limits before use.
pub struct Prediction {
    pub action: [f64; JOINT_COUNT],
    pub desired_position: [f64; JOINT_COUNT],
}

pub struct Model {
    training_lead_law: TrainingLeadLaw,
    session: Session,
    action_mapping: ActionMapping,
    observation_joint_offset: [f64; JOINT_COUNT],
    previous_action: [f64; JOINT_COUNT],
    history: Option<[ObservationFrame; HISTORY_FRAMES]>,
    inference_seconds: f64,
}

impl Model {
    pub fn load(onnx_path: &Path, control_group_urdf: &Path) -> anyhow::Result<Self> {
        let environment = runtime_environment()?;
        // WHY: This compact 50 Hz MLP runs faster and in full float32 on CPU MLAS without
        // platform auto-selection splitting it across mixed-precision accelerator partitions.
        let session = Session::builder(&environment)
            .and_then(|builder| {
                builder
                    .with_auto_device(ort::session::builder::AutoDevicePolicy::PreferCPU)
                    .map_err(ort::Error::from)
            })
            .and_then(|mut builder| builder.commit_from_file(onnx_path))
            .with_context(|| format!("Cannot load the policy model {}", onnx_path.display()))?;
        let (training_lead_law, action_mapping, observation_joint_offset) =
            Self::check_metadata(&session)?;
        if let Some(binding) = Self::hardware_binding(&session)? {
            let control_group_urdf_bytes =
                std::fs::read(control_group_urdf).with_context(|| {
                    format!("Cannot read the URDF {}", control_group_urdf.display())
                })?;
            binding.require_urdf(control_group_urdf, &sha256_hex(&control_group_urdf_bytes))?;
        }
        Ok(Self {
            training_lead_law,
            session,
            action_mapping,
            observation_joint_offset,
            previous_action: [0.0; JOINT_COUNT],
            history: None,
            inference_seconds: 0.0,
        })
    }

    fn check_metadata(
        session: &Session,
    ) -> anyhow::Result<(TrainingLeadLaw, ActionMapping, [f64; JOINT_COUNT])> {
        let metadata = session
            .metadata()
            .context("The policy model has no metadata")?;
        let custom = |key: &str| -> anyhow::Result<String> {
            metadata
                .custom(key)
                .with_context(|| format!("The policy model has no `{key}` metadata"))
        };
        ensure!(
            custom("method")? == METHOD,
            "Unsupported SO-101 policy observation contract"
        );
        let action_mode = custom("action_mode")?;
        ensure!(
            action_mode == ACTION_MODE,
            "Unsupported SO-101 policy action mode `{action_mode}`"
        );
        let lead_law = parse_lead_law(
            &custom("target_lead_static_radians")?,
            &custom("target_lead_following_seconds")?,
            &custom("target_lead_max_joint_speed")?,
            &custom("target_lead_load_limited_radians")?,
        )?;
        let action_mapping = ActionMapping::parse(
            &custom("action_offset_radians")?,
            &custom("action_scale_radians")?,
        )?;
        let offset = parse_joint_vector(
            "observation_joint_offset",
            &custom("observation_joint_offset")?,
        )?;
        Ok((lead_law, action_mapping, offset))
    }

    fn hardware_binding(session: &Session) -> anyhow::Result<Option<HardwareBinding>> {
        let metadata = session
            .metadata()
            .context("The policy model has no metadata")?;
        let Some(hardware) = metadata.custom("hardware") else {
            return Ok(None);
        };
        let custom = |key: &str| -> anyhow::Result<String> {
            metadata.custom(key).with_context(|| {
                format!("The policy model names hardware {hardware} but has no `{key}` metadata")
            })
        };
        Ok(Some(HardwareBinding {
            // CONSTRAINT: The released checkpoint format calls this field station_urdf_sha256.
            robot_urdf_sha256: custom("station_urdf_sha256")?,
            hardware,
        }))
    }

    #[must_use]
    pub fn training_lead_law(&self) -> &TrainingLeadLaw {
        &self.training_lead_law
    }

    pub fn reset(&mut self) {
        self.previous_action = [0.0; JOINT_COUNT];
        self.history = None;
    }

    pub fn take_inference_seconds(&mut self) -> f64 {
        std::mem::take(&mut self.inference_seconds)
    }

    pub fn predict(
        &mut self,
        positions: &[f64; JOINT_COUNT],
        velocities: &[f64; JOINT_COUNT],
        tool: &Isometry3<f64>,
        target: &Isometry3<f64>,
    ) -> anyhow::Result<Prediction> {
        ensure!(
            positions
                .iter()
                .chain(velocities)
                .all(|value| value.is_finite())
                && tool
                    .translation
                    .vector
                    .iter()
                    .all(|value| value.is_finite())
                && target
                    .translation
                    .vector
                    .iter()
                    .all(|value| value.is_finite()),
            "Policy inputs must be finite"
        );

        let relative_positions =
            std::array::from_fn(|joint| positions[joint] - self.observation_joint_offset[joint]);
        let frame = [relative_positions, *velocities, self.previous_action];
        // Commit the frame and action together only when inference succeeds.
        let history = match self.history {
            None => [frame; HISTORY_FRAMES],
            Some(mut history) => {
                history.rotate_left(1);
                history[HISTORY_FRAMES - 1] = frame;
                history
            }
        };
        let mut goal = [0.0; GOAL_SIZE];
        goal[..3].copy_from_slice(tool.translation.vector.as_slice());
        goal[3..6].copy_from_slice(target.translation.vector.as_slice());
        // CONSTRAINT: The first two columns of each rotation matrix, row by row.
        for (rotation_features, rotation) in goal[9..]
            .as_chunks_mut::<6>()
            .0
            .iter_mut()
            .zip([tool.rotation, target.rotation])
        {
            let matrix = rotation.to_rotation_matrix();
            for (row, columns) in rotation_features
                .as_chunks_mut::<2>()
                .0
                .iter_mut()
                .enumerate()
            {
                *columns = [matrix[(row, 0)], matrix[(row, 1)]];
            }
        }
        let action = self.run_network(&goal, history.as_flattened().as_flattened())?;
        self.history = Some(history);
        self.previous_action = action;
        Ok(Prediction {
            action,
            desired_position: std::array::from_fn(|joint| {
                self.action_mapping.desired_position(joint, action[joint])
            }),
        })
    }

    fn run_network(&mut self, goal: &[f64], history: &[f64]) -> anyhow::Result<[f64; JOINT_COUNT]> {
        let to_tensor = |name: &str, features: &[f64]| -> anyhow::Result<_> {
            let features = policy_float32_features(name, features)?;
            Ok(Tensor::from_array(([1, features.len()], features))?)
        };
        let began = Instant::now();
        let goal = to_tensor("goal", goal)?;
        let history = to_tensor("history", history)?;
        let inference = self
            .session
            .run(ort::inputs!["goal" => goal, "history" => history]);
        self.inference_seconds = began.elapsed().as_secs_f64();
        let outputs = inference?;
        let (_, values) = outputs
            .get("action")
            .context("The policy has no action output")?
            .try_extract_tensor::<f32>()?;
        ensure!(
            values.len() == JOINT_COUNT,
            "The policy returned {} values",
            values.len()
        );
        let mut action = [0.0; JOINT_COUNT];
        for (slot, value) in action.iter_mut().zip(values) {
            ensure!(
                value.is_finite(),
                "The SO-101 policy produced a non-finite action"
            );
            *slot = f64::from(*value);
        }
        Ok(action)
    }
}

fn policy_float32_features(name: &str, features: &[f64]) -> anyhow::Result<Vec<f32>> {
    let mut input = Vec::with_capacity(features.len());
    for (index, feature) in features.iter().enumerate() {
        #[allow(
            clippy::cast_possible_truncation,
            reason = "The policy model expects float32 tensors; rounding is expected."
        )]
        let narrowed = *feature as f32;
        ensure!(
            narrowed.is_finite(),
            "Policy input {name}[{index}] is not finite in float32"
        );
        input.push(narrowed);
    }
    Ok(input)
}

// CONSTRAINT: The model was trained for one SO-101 at 50 Hz in its original base frame.
pub fn validate_profile(
    control_group_count: usize,
    joint_names: &[String],
    has_base_poses: bool,
) -> anyhow::Result<()> {
    ensure!(
        control_group_count == 1 && joint_names == JOINT_NAMES && !has_base_poses,
        "Policy so101_pose_v1 requires one SO-101 arm with its {JOINT_COUNT} joints and an untransformed base"
    );
    Ok(())
}

pub fn validate_control_group(
    joint_count: usize,
    frequency_hertz: f64,
    driven_joints: &[String],
    has_base_pose: bool,
) -> anyhow::Result<()> {
    ensure!(
        joint_count == JOINT_COUNT,
        "Policy so101_pose_v1 drives {JOINT_COUNT} joints, but the arm has {joint_count}"
    );
    ensure!(
        (frequency_hertz - CONTROL_FREQUENCY_HERTZ).abs() < 1e-9,
        "Policy so101_pose_v1 requires a {CONTROL_FREQUENCY_HERTZ} Hz control rate, but the arm runs at {frequency_hertz} Hz"
    );
    let joint_names = driven_joints.get(..JOINT_COUNT).unwrap_or_default();
    let expected_names = JOINT_NAMES;
    let matching_joint_order = joint_names
        .first()
        .and_then(|name| name.strip_suffix(expected_names[0]))
        .is_some_and(|prefix| {
            (prefix.is_empty() || prefix.ends_with('_'))
                && joint_names
                    .iter()
                    .zip(expected_names)
                    .all(|(name, expected)| name.strip_prefix(prefix) == Some(expected))
        });
    ensure!(
        matching_joint_order && !has_base_pose,
        "Policy so101_pose_v1 requires the SO-101 joint order and an untransformed base"
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::{
        ActionMapping, HardwareBinding, parse_lead_law, policy_float32_features, sha256_hex,
        validate_profile,
    };
    use std::path::Path;

    const CONTROLLER_LOAD_LIMITS: &str = "[0.4, 0.4, 0.25, 0.4, 0.4]";

    #[test]
    fn a_constant_action_selects_an_absolute_position() {
        let mapping =
            ActionMapping::parse("[0.1, 0, 0, 0, 0]", "[0.4, 0.4, 0.4, 0.4, 0.4]").unwrap();
        assert!((mapping.desired_position(0, 1.0) - 0.5).abs() < 1e-12);
    }

    #[test]
    fn malformed_model_metadata_is_refused() {
        parse_lead_law("0.1", "0.11", "2.5", CONTROLLER_LOAD_LIMITS).unwrap();
        for invalid in ["", "not-a-number", "NaN", "inf", "-0.12"] {
            assert!(
                parse_lead_law(invalid, "0.11", "2.5", CONTROLLER_LOAD_LIMITS).is_err(),
                "accepted {invalid}"
            );
        }
        for invalid in [
            "[0.4, 0.4, 0.4, 0.4]",
            "[0.4, 0.4, 0.4, 0.4, 0]",
            "[0.4, 0.4, 0.4, 0.4, NaN]",
        ] {
            assert!(
                parse_lead_law("0.1", "0.11", "2.5", invalid).is_err(),
                "accepted {invalid}"
            );
        }
        for (offset, scale) in [
            ("[0, 0, 0, 0]", "[1, 1, 1, 1, 1]"),
            ("[0, 0, 0, 0, 0]", "[1, 1, 1, 1, 0]"),
            ("[0, 0, 0, 0, NaN]", "[1, 1, 1, 1, 1]"),
        ] {
            assert!(
                ActionMapping::parse(offset, scale).is_err(),
                "accepted {offset} {scale}"
            );
        }
    }

    #[test]
    fn policy_refuses_finite_features_that_overflow_float32() {
        for (name, feature) in [("goal", f64::MAX), ("history", -f64::MAX)] {
            let error = policy_float32_features(name, &[0.25, feature]).unwrap_err();
            assert_eq!(
                error.to_string(),
                format!("Policy input {name}[1] is not finite in float32")
            );
        }
    }

    #[test]
    fn a_hardware_bound_model_refuses_an_arm_configured_with_another_urdf() {
        let binding = HardwareBinding {
            hardware: "so101-soft-gripper-camera".into(),
            robot_urdf_sha256: sha256_hex(b"<robot name=\"soft\"/>"),
        };
        let control_group_urdf = Path::new("robot.urdf");
        binding
            .require_urdf(control_group_urdf, &sha256_hex(b"<robot name=\"soft\"/>"))
            .unwrap();
        assert!(
            binding
                .require_urdf(control_group_urdf, &sha256_hex(b"<robot name=\"stock\"/>"))
                .is_err()
        );
    }

    #[test]
    fn the_so101_policy_refuses_another_profile_layout_or_base_frame() {
        let so101_joints: Vec<String> =
            super::JOINT_NAMES.iter().map(ToString::to_string).collect();
        validate_profile(1, &so101_joints, false).unwrap();
        assert!(validate_profile(2, &so101_joints, false).is_err());
        assert!(validate_profile(1, &so101_joints, true).is_err());
        assert!(validate_profile(1, &so101_joints[..4], false).is_err());
    }
}
