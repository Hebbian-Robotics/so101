#![cfg(feature = "local-arm-discovery-and-commissioning")]

use std::cell::RefCell;
use std::collections::BTreeMap;
use std::path::PathBuf;
use std::rc::Rc;

use anyhow::{Context, Result};
use hebbian_so101::commissioning::{ARM_IDS, ArmFiles, Session, SetupBus, Stage};
use hebbian_so101::discovery::ControllerSerial;
use hebbian_so101::setup::{ArmSetup, ModelVariant, MotorIds};
use serde_json::json;
use uuid::Uuid;

struct Files(PathBuf);

impl Files {
    fn new() -> Result<Self> {
        let path = std::env::temp_dir().join(format!("so101-commissioning-{}", Uuid::new_v4()));
        std::fs::create_dir(&path)?;
        Ok(Self(path))
    }

    fn arm(&self) -> Result<ArmFiles> {
        Ok(ArmFiles::new(
            self.0.join("arms/board"),
            &self.0.join("lerobot"),
            ControllerSerial::parse("board")?,
            ModelVariant::SoftGripperCamera,
        ))
    }
}

impl Drop for Files {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

type Registers = BTreeMap<&'static str, [i64; 6]>;

#[derive(Clone)]
struct MemoryBus {
    registers: Rc<RefCell<Registers>>,
    refused_write: Option<&'static str>,
}

impl MemoryBus {
    fn new() -> Self {
        let registers = BTreeMap::from([
            ("id", ARM_IDS.map(i64::from)),
            ("torque_enable", [0; 6]),
            ("present_position", [3800; 6]),
            ("homing_offset", [0; 6]),
            ("min_position_limit", [0; 6]),
            ("max_position_limit", [4095; 6]),
            ("operating_mode", [0; 6]),
            ("p_coefficient", [0; 6]),
            ("i_coefficient", [0; 6]),
            ("d_coefficient", [0; 6]),
            ("return_delay_time", [0; 6]),
            ("maximum_acceleration", [0; 6]),
            ("max_torque_limit", [1000; 6]),
            ("protection_current", [0; 6]),
            ("lock", [1; 6]),
        ]);
        Self {
            registers: Rc::new(RefCell::new(registers)),
            refused_write: None,
        }
    }

    fn registers(&self) -> Registers {
        self.registers.borrow().clone()
    }

    fn set(&self, register: &'static str, values: [i64; 6]) {
        self.registers.borrow_mut().insert(register, values);
    }
}

impl SetupBus for MemoryBus {
    fn read(&mut self, ids: &[u8], register: &str) -> Result<Vec<i64>> {
        let registers = self.registers.borrow();
        let values = registers
            .get(register)
            .with_context(|| format!("Unknown register {register}"))?;
        Ok(ids.iter().map(|&id| values[usize::from(id - 1)]).collect())
    }

    fn write(&mut self, id: u8, register: &str, value: i64) -> Result<()> {
        anyhow::ensure!(
            self.refused_write != Some(register),
            "Servo refused {register}"
        );
        let mut registers = self.registers.borrow_mut();
        let index = usize::from(id - 1);
        if register == "homing_offset" {
            let previous = registers["homing_offset"][index];
            registers
                .get_mut("present_position")
                .context("Missing encoder")?[index] =
                (registers["present_position"][index] + previous - value).rem_euclid(4096);
        }
        registers
            .get_mut(register)
            .with_context(|| format!("Unknown register {register}"))?[index] = value;
        Ok(())
    }
}

#[test]
fn calibration_mapping_requires_every_motor_and_valid_ranges() -> Result<()> {
    let root = Files::new()?;
    let path = root.0.join("calibration.json");
    let motor = |id: u8| {
        json!({
            "id": id, "drive_mode": 0, "homing_offset": 0,
            "range_min": 500, "range_max": 3500,
        })
    };
    let mut entries = json!({
        "shoulder_pan": motor(1), "shoulder_lift": motor(2), "elbow_flex": motor(3),
        "wrist_flex": motor(4), "wrist_roll": motor(5), "gripper": motor(6),
    });
    let mapping = MotorIds::default();
    std::fs::write(&path, serde_json::to_vec(&entries)?)?;
    mapping.load_named_calibration(&path)?;

    entries["gripper"]["range_max"] = json!(4096);
    std::fs::write(&path, serde_json::to_vec(&entries)?)?;
    assert!(mapping.load_named_calibration(&path).is_err());
    entries
        .as_object_mut()
        .context("Expected calibration entries")?
        .remove("gripper");
    std::fs::write(&path, serde_json::to_vec(&entries)?)?;
    assert!(mapping.load_named_calibration(&path).is_err());
    Ok(())
}

fn verify_return_to_saved_review(session: &mut Session<MemoryBus>, bus: &MemoryBus) -> Result<()> {
    assert_eq!(session.stage(), Stage::Review);
    session.restart()?;
    assert_eq!(session.stage(), Stage::Reference);
    assert!(session.view().can_reopen_saved_review);
    let saved_limits = bus.registers()["min_position_limit"];
    let mut changed_limits = saved_limits;
    changed_limits[0] = (changed_limits[0] + 1).rem_euclid(4096);
    bus.set("min_position_limit", changed_limits);
    assert!(session.reopen_saved_review().is_err());
    assert_eq!(session.stage(), Stage::Reference);
    bus.set("min_position_limit", saved_limits);
    session.reopen_saved_review()?;
    assert_eq!(session.stage(), Stage::Review);
    Ok(())
}

#[test]
fn calibration_keeps_physical_sweeps_when_remapped_and_saves_runtime_files() -> Result<()> {
    let root = Files::new()?;
    let files = root.arm()?;
    let bus = MemoryBus::new();
    let mut session = Session::connect(bus.clone(), files.clone())?;
    assert_eq!(session.stage(), Stage::Reference);
    assert!(!session.view().can_reopen_saved_review);
    let initial = bus.registers();
    session.start_sweep(None)?;
    assert!(
        session.finish_sweep().is_err(),
        "A stationary arm must not produce a draft"
    );
    bus.set("present_position", [4000; 6]);
    session.sample()?;
    let mapping = MotorIds::from_joint_order([6, 5, 4, 3, 2, 1])?;
    session.remap(mapping)?;
    for positions in [
        [100, 200, 250, 150, 200, 100],
        [550, 800, 750, 800, 800, 850],
        [800, 1700, 1600, 1700, 1800, 1700],
        [820, 2600, 1610, 1730, 1850, 1770],
    ] {
        bus.set("present_position", positions);
        session.sample()?;
    }
    session.finish_sweep()?;
    assert_eq!(session.stage(), Stage::Review);
    let draft = session.view();
    assert_eq!(draft.joints[0].range_max - draft.joints[0].range_min, 2066);
    assert_eq!(draft.joints[5].range_max - draft.joints[5].range_min, 1116);
    for register in [
        "homing_offset",
        "min_position_limit",
        "max_position_limit",
        "lock",
    ] {
        assert_eq!(
            bus.registers()[register],
            initial[register],
            "{register} changed during capture"
        );
    }
    assert!(!files.calibration_path().exists());

    session.save()?;
    assert_eq!(session.stage(), Stage::Saved);
    let saved = ArmSetup::load(&files.directory().join("setup.toml"), "board")?;
    let entries = saved
        .motor_ids
        .load_named_calibration(&files.calibration_path())?;
    assert_eq!(saved.motor_ids.ordered(), [6, 5, 4, 3, 2, 1]);
    assert_eq!(entries["shoulder_pan"].id, 6);
    assert_eq!(entries["gripper"].id, 1);
    assert!(
        root.0
            .join("lerobot/robots/so_follower/so101_board.json")
            .is_file()
    );
    assert_eq!(bus.registers()["p_coefficient"], [16, 16, 16, 32, 32, 16]);

    let mut reopened = Session::connect(bus.clone(), files.clone())?;
    verify_return_to_saved_review(&mut reopened, &bus)?;
    assert!(reopened.view().can_recalibrate_joint);
    reopened.start_sweep(Some(0))?;
    let mut positions = bus.registers()["present_position"];
    positions[5] = (positions[5] - 1600).rem_euclid(4096);
    bus.set("present_position", positions);
    reopened.finish_sweep()?;
    assert!(reopened.edit(1, Some(0.02)).is_err());
    reopened.edit(0, Some(0.02))?;
    std::fs::write(
        files.directory().join("servo-overrides.toml"),
        "maximum_acceleration = 100\n",
    )?;
    let before = bus.registers();
    reopened.save()?;
    let after = bus.registers();
    assert_eq!(after["p_coefficient"], before["p_coefficient"]);
    assert_eq!(after["maximum_acceleration"], [254; 6]);
    assert_eq!(after["homing_offset"][..5], before["homing_offset"][..5]);
    assert_eq!(after["lock"], before["lock"]);

    let mut interrupted_bus = bus.clone();
    interrupted_bus.refused_write = Some("p_coefficient");
    bus.set("p_coefficient", [0; 6]);
    let mut interrupted = Session::connect(interrupted_bus, files.clone())?;
    let failure = interrupted
        .save()
        .err()
        .context("Accepted an incomplete write")?;
    assert!(format!("{failure:#}").contains("Servo refused p_coefficient"));
    assert!(ArmSetup::load(&files.directory().join("setup.toml"), "board").is_err());
    let recovery = Session::connect(bus, files)?;
    assert_eq!(recovery.stage(), Stage::Reference);
    assert!(
        recovery
            .view()
            .message
            .contains("previous save did not finish")
    );
    Ok(())
}

#[test]
fn full_save_applies_only_requested_overrides_to_the_mapped_motors() -> Result<()> {
    for (overrides, acceleration, torque, current) in [
        (None, 254, 500, 250),
        (Some("maximum_acceleration = 100"), 100, 500, 250),
        (
            Some("gripper_max_torque_limit = 450\ngripper_protection_current = 310"),
            254,
            450,
            310,
        ),
    ] {
        let root = Files::new()?;
        let bus = MemoryBus::new();
        let mut session = review_with_overrides(&root, &bus, overrides)?;
        session.save()?;
        let override_path = session.files.directory().join("servo-overrides.toml");
        assert_eq!(override_path.try_exists()?, overrides.is_some());
        let registers = bus.registers();
        assert_eq!(registers["maximum_acceleration"], [acceleration; 6]);
        assert_eq!(
            registers["max_torque_limit"],
            [torque, 1000, 1000, 1000, 1000, 1000]
        );
        assert_eq!(registers["protection_current"], [current, 0, 0, 0, 0, 0]);
    }
    Ok(())
}

#[test]
fn invalid_overrides_stop_a_full_save_before_registers_or_calibration_change() -> Result<()> {
    for overrides in ["gripper_protection_current = 311", "p_coefficient = 8"] {
        let root = Files::new()?;
        let bus = MemoryBus::new();
        let mut session = review_with_overrides(&root, &bus, Some(overrides))?;
        let before = bus.registers();
        let error = session
            .save()
            .err()
            .with_context(|| format!("Accepted {overrides}"))?;
        assert!(
            error.to_string().contains("servo-overrides.toml"),
            "{error:#}"
        );
        assert_eq!(bus.registers(), before);
        assert!(!session.files.calibration_path().exists());
        assert!(!session.files.directory().join("setup.toml").exists());
    }
    Ok(())
}

fn review_with_overrides(
    root: &Files,
    bus: &MemoryBus,
    overrides: Option<&str>,
) -> Result<Session<MemoryBus>> {
    let files = root.arm()?;
    if let Some(overrides) = overrides {
        std::fs::create_dir_all(files.directory())?;
        std::fs::write(files.directory().join("servo-overrides.toml"), overrides)?;
    }
    let mut session = Session::connect(bus.clone(), files)?;
    session.start_sweep(None)?;
    session.remap(MotorIds::from_joint_order([6, 5, 4, 3, 2, 1])?)?;
    bus.set("present_position", [2300; 6]);
    session.sample()?;
    bus.set("present_position", [800; 6]);
    session.finish_sweep()?;
    Ok(session)
}

#[test]
fn unsafe_torque_or_a_changed_reconnected_arm_cannot_continue_calibration() -> Result<()> {
    let root = Files::new()?;
    let files = root.arm()?;
    let bus = MemoryBus::new();
    bus.set("torque_enable", [0, 0, 0, 0, 0, 1]);
    assert!(Session::connect(bus.clone(), files.clone()).is_err());
    bus.set("torque_enable", [0; 6]);
    let mut draft = Session::connect(bus.clone(), files)?;
    draft.start_sweep(None)?;
    draft.pause();
    bus.set("homing_offset", [1, 0, 0, 0, 0, 0]);
    assert!(draft.reconnect(bus.clone()).is_err());
    assert!(!draft.has_bus());
    bus.set("homing_offset", [0; 6]);
    draft.reconnect(bus)?;
    assert_eq!(draft.stage(), Stage::Sweep);
    Ok(())
}
