use std::path::PathBuf;

use hebbian_rua_controller::kinematics::pose_from_xyzw;
use hebbian_rua_controller::policy::so101::{JOINT_COUNT, Policy};
use hebbian_rua_controller::robot::Robot;
use serde::{Deserialize, Serialize};

#[derive(Deserialize)]
struct PolicyReplayStep {
    reset: bool,
    positions: [f64; JOINT_COUNT],
    velocities: [f64; JOINT_COUNT],
    target_position: [f64; 3],
    target_quaternion: [f64; 4],
}

#[derive(Deserialize)]
pub struct PolicyReplay {
    urdf: PathBuf,
    motion_joints: Vec<String>,
    tool_link: String,
    onnx: PathBuf,
    steps: Vec<PolicyReplayStep>,
}

#[derive(Serialize)]
pub struct ReplayOutput {
    action: [f64; JOINT_COUNT],
    joint_target: [f64; JOINT_COUNT],
}

pub fn replay_policy(replay: &PolicyReplay) -> anyhow::Result<Vec<ReplayOutput>> {
    let robot = Robot::load(&replay.urdf, &replay.motion_joints)?;
    let mut network = Policy::load(&replay.onnx, &replay.urdf)?;
    replay
        .steps
        .iter()
        .map(|step| {
            if step.reset {
                network.reset();
            }
            let tool = robot.link_pose(&replay.tool_link, &step.positions)?;
            let target = pose_from_xyzw(step.target_position, step.target_quaternion)?;
            let output = network.step(&step.positions, &step.velocities, &tool, &target)?;
            Ok(ReplayOutput {
                action: output.action,
                joint_target: output.joint_target,
            })
        })
        .collect()
}
