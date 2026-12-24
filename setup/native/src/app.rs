use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use anyhow::{Context, Result, bail, ensure};
use hebbian_so101::calibration::STS3215_RESOLUTION;
use hebbian_so101::commissioning::{
    ARM_IDS, ArmFiles, HOME_GRIPPER, HOME_JOINTS, MOTOR_NAMES, Session, SessionView, SetupBus,
    Stage, program_motor_id, restore_servos,
};
use hebbian_so101::discovery::{ControllerMatch, ControllerSerial, UsbController, discover};
use hebbian_so101::driver::SerialBus;
use hebbian_so101::setup::{ModelVariant, MotorIds};
use hebbian_so101::telemetry::CommunicationFailure;
use serde::{Deserialize, Serialize};
use serialport::SerialPortType;

pub(crate) fn calibration_error_message(error: &anyhow::Error) -> String {
    let mut message = format!("{error:#}");
    if error.downcast_ref::<CommunicationFailure>().is_some() {
        message.push_str(
            ". Check that the servo board is connected to the servo chain and the servos have power.",
        );
    }
    message
}

#[derive(Deserialize, Serialize)]
#[serde(tag = "action", rename_all = "snake_case", deny_unknown_fields)]
pub enum Action {
    Connect {
        serial: String,
    },
    Begin {
        serial: String,
        skip_reset: bool,
    },
    Disconnect,
    ResetServos,
    SkipServoReset,
    Restart,
    Reopen,
    StartSweep {
        joint_index: Option<usize>,
    },
    FinishSweep,
    MapMotorIds {
        motor_ids: MotorIds,
    },
    CheckMotorOrder,
    ApplyDetectedMotorOrder,
    ReverseJoint {
        index: usize,
    },
    AdjustJoint {
        index: usize,
        delta_radians: f64,
    },
    Save {
        model_verified: bool,
        review_revision: u64,
    },
}

#[derive(Deserialize, Serialize)]
pub struct ProgramMotor {
    pub port: String,
    pub motor_id: u8,
    pub isolated_motor: bool,
}

#[derive(Serialize)]
pub struct ControllerChoice {
    #[serde(flatten)]
    controller: UsbController,
    registered: bool,
}

#[derive(Serialize)]
pub struct View {
    #[serde(flatten)]
    session: SessionView,
    serial: String,
    controllers: Vec<ControllerChoice>,
    model_variant: ModelVariant,
    motor_ids: MotorIds,
    offer_servo_reset: bool,
    servo_reset_incomplete: bool,
    checking_motor_order: bool,
    detected_base_motor: Option<u8>,
    review_revision: Option<u64>,
    home_joints_radians: [f64; 5],
    home_gripper_radians: f64,
}

#[derive(Debug, Serialize)]
pub struct ProgrammingPort {
    port: String,
    description: String,
}

#[derive(Default)]
enum ResetDecision {
    #[default]
    Pending,
    Decided,
}

#[derive(Clone, Copy, Default)]
enum MotorOrderCheck {
    #[default]
    Idle,
    AwaitingMovement([i64; 6]),
    Detected(MotorOrder),
}

#[derive(Clone, Copy)]
enum MotorOrder {
    Ascending,
    Descending,
}

impl MotorOrder {
    fn wiring(self) -> [u8; 6] {
        match self {
            Self::Ascending => ARM_IDS,
            Self::Descending => [6, 5, 4, 3, 2, 1],
        }
    }
}

impl MotorOrderCheck {
    fn observe(self, positions: [i64; 6], motor_ids: MotorIds) -> Option<Self> {
        let Self::AwaitingMovement(before) = self else {
            return Some(Self::AwaitingMovement(positions));
        };
        let mut moved = motor_ids
            .ordered()
            .into_iter()
            .zip(before.into_iter().zip(positions))
            .filter_map(|(motor_id, (previous, current))| {
                let distance = (previous - current).abs();
                (distance.min(STS3215_RESOLUTION - distance) >= 16).then_some(motor_id)
            });
        match (moved.next(), moved.next()) {
            (Some(1), None) => Some(Self::Detected(MotorOrder::Ascending)),
            (Some(6), None) => Some(Self::Detected(MotorOrder::Descending)),
            _ => None,
        }
    }

    fn detected_order(self) -> Option<MotorOrder> {
        match self {
            Self::Detected(order) => Some(order),
            Self::Idle | Self::AwaitingMovement(_) => None,
        }
    }
}

type DiscoverControllers = Box<dyn Fn(&Path) -> Result<Vec<ControllerMatch>> + Send>;
type OpenBus<B> = Box<dyn Fn(&str, &[u8]) -> Result<B> + Send>;

pub struct Application<B: SetupBus = SerialBus> {
    config: PathBuf,
    calibration_root: PathBuf,
    model: ModelVariant,
    auto_connect: bool,
    session: Option<Session<B>>,
    revision: u64,
    reset: ResetDecision,
    motor_order: MotorOrderCheck,
    retry_at: Option<Instant>,
    notice: String,
    discover_controllers: DiscoverControllers,
    open_bus: OpenBus<B>,
}

impl Application<SerialBus> {
    pub fn new(
        config: PathBuf,
        root: PathBuf,
        model: ModelVariant,
        auto_connect: bool,
    ) -> Result<Self> {
        Self::with_io(
            config,
            root,
            model,
            auto_connect,
            Box::new(discover),
            Box::new(SerialBus::open),
        )
    }
}

impl<B: SetupBus> Application<B> {
    fn with_io(
        config: PathBuf,
        root: PathBuf,
        model: ModelVariant,
        auto_connect: bool,
        discover_controllers: DiscoverControllers,
        open_bus: OpenBus<B>,
    ) -> Result<Self> {
        std::fs::create_dir_all(config.join("arms"))?;
        Ok(Self {
            config,
            calibration_root: root,
            model,
            auto_connect,
            session: None,
            revision: uuid::Uuid::new_v4().as_u64_pair().1 & ((1 << 52) - 1),
            reset: ResetDecision::Pending,
            motor_order: MotorOrderCheck::Idle,
            retry_at: None,
            notice: String::new(),
            discover_controllers,
            open_bus,
        })
    }

    pub fn controllers(&self) -> Result<Vec<ControllerChoice>> {
        let mut choices: BTreeMap<_, Vec<_>> = BTreeMap::new();
        for item in (self.discover_controllers)(&self.config)? {
            let controller = match item {
                ControllerMatch::Registered { controller, .. }
                | ControllerMatch::Unregistered { controller } => controller,
                ControllerMatch::MissingSerial { .. }
                | ControllerMatch::InvalidSerial { .. }
                | ControllerMatch::AmbiguousSerial { .. } => continue,
            };
            choices
                .entry(controller.serial.clone())
                .or_default()
                .push(controller);
        }
        Ok(choices
            .into_values()
            .filter_map(|mut ports| {
                if ports.len() != 1 {
                    return None;
                }
                let controller = ports.pop()?;
                let registered = self
                    .config
                    .join("arms")
                    .join(controller.serial.as_str())
                    .join("setup.toml")
                    .is_file();
                Some(ControllerChoice {
                    controller,
                    registered,
                })
            })
            .collect())
    }

    fn controller(&self, serial: &str) -> Result<UsbController> {
        let serial = ControllerSerial::parse(serial)?;
        self.controllers()?
            .into_iter()
            .find_map(|entry| (entry.controller.serial == serial).then_some(entry.controller))
            .with_context(|| format!("USB controller {} is absent or ambiguous", serial.as_str()))
    }

    fn open_session(&self, serial: &str) -> Result<Session<B>> {
        let controller = self.controller(serial)?;
        let arm_directory = self.config.join("arms").join(controller.serial.as_str());
        let files = ArmFiles::new(
            arm_directory,
            &self.calibration_root,
            controller.serial,
            self.model,
        );
        Session::connect((self.open_bus)(&controller.port, &ARM_IDS)?, files)
    }

    fn connect(&mut self, serial: &str) -> Result<()> {
        ensure!(self.session.is_none(), "Disconnect the current arm first");
        self.session = Some(self.open_session(serial)?);
        self.reset = ResetDecision::Pending;
        self.motor_order = MotorOrderCheck::Idle;
        self.retry_at = None;
        Ok(())
    }

    pub fn poll(&mut self) {
        if self.retry_at.is_some_and(|time| Instant::now() < time) {
            return;
        }
        if let Err(error) = self.poll_arm() {
            self.notice = calibration_error_message(&error);
            self.retry_at = Some(Instant::now() + Duration::from_secs(1));
        }
    }

    fn poll_arm(&mut self) -> Result<()> {
        let Some(session) = self.session.as_ref() else {
            if self.auto_connect {
                let controllers = self.controllers()?;
                if let [choice] = controllers.as_slice() {
                    self.connect(choice.controller.serial.as_str())?;
                }
            }
            self.notice.clear();
            return Ok(());
        };
        if matches!(session.stage(), Stage::Saved | Stage::Error) {
            return Ok(());
        }
        if !session.has_bus() {
            let controller = self
                .controller(&session.setup.serial)
                .context("Calibration paused. Waiting for the original controller")?;
            self.session
                .as_mut()
                .context("No arm")?
                .reconnect((self.open_bus)(&controller.port, &ARM_IDS)?)?;
            self.revision += 1;
        }
        let session = self.session.as_mut().context("No arm")?;
        if let Err(error) = session.sample() {
            if error.downcast_ref::<CommunicationFailure>().is_some() {
                session.pause();
                self.motor_order = MotorOrderCheck::Idle;
                self.revision += 1;
                return Err(error).context("Calibration paused. Reconnecting to the same board");
            }
            return Err(error);
        }
        self.notice.clear();
        self.retry_at = None;
        Ok(())
    }

    fn reset_selected(&mut self, serial: &str, motor_id: Option<u8>) -> Result<Vec<PathBuf>> {
        let controller = self.controller(serial)?;
        let directory = self
            .config
            .join("arms")
            .join(controller.serial.as_str())
            .join("backups")
            .join("servo-restore");
        let mut ids = self
            .session
            .as_ref()
            .map_or(ARM_IDS, |session| session.setup.motor_ids.ordered());
        let count = if let Some(motor) = motor_id {
            ensure!(ARM_IDS.contains(&motor), "Motor ID must be 1–6");
            ids[0] = motor;
            1
        } else {
            ids.len()
        };
        self.auto_connect = false;
        let mut session = self.session.take();
        if let Some(session) = &mut session {
            session.pause();
        }
        let result = restore_servos(&controller.port, &ids[..count], &directory);
        if session.is_some() {
            match self.open_session(serial) {
                Ok(mut reopened) => {
                    reopened.restart()?;
                    self.session = Some(reopened);
                }
                Err(error) if result.is_ok() => {
                    return Err(error).context("Reset finished, but the arm could not be reopened");
                }
                Err(_) => {}
            }
        }
        if result.is_ok() {
            self.reset = ResetDecision::Decided;
        }
        self.motor_order = MotorOrderCheck::Idle;
        self.revision += 1;
        result
    }

    pub fn standalone_reset(
        &mut self,
        serial: &str,
        motor: Option<u8>,
        confirmed: bool,
    ) -> Result<Vec<PathBuf>> {
        ensure!(
            confirmed,
            "Support and disable the arm, then pass --confirm"
        );
        ensure!(
            self.session
                .as_ref()
                .is_none_or(|session| session.setup.serial == serial && motor.is_none()),
            "Disconnect the current calibration session first"
        );
        self.reset_selected(serial, motor)
    }

    pub fn act(&mut self, action: Action) -> Result<View> {
        match action {
            Action::Connect { serial } => self.connect(&serial)?,
            Action::Begin { serial, skip_reset } => {
                if self
                    .session
                    .as_ref()
                    .is_none_or(|session| session.setup.serial != serial)
                {
                    self.connect(&serial)?;
                }
                if skip_reset
                    && self
                        .session
                        .as_ref()
                        .is_some_and(|session| session.stage() == Stage::Reference)
                    && matches!(self.reset, ResetDecision::Pending)
                {
                    self.act_on_session(&Action::SkipServoReset)?;
                }
            }
            Action::Disconnect => {
                self.session = None;
                self.motor_order = MotorOrderCheck::Idle;
                self.auto_connect = false;
                self.retry_at = None;
            }
            Action::Reopen => {
                let session = self.session.as_mut().context("Connect an arm first")?;
                if session.stage() == Stage::Saved {
                    let serial = session.setup.serial.clone();
                    self.session = Some(self.open_session(&serial)?);
                } else {
                    session.reopen_saved_review()?;
                }
            }
            Action::ResetServos => {
                let session = self.session.as_ref().context("Connect an arm first")?;
                ensure!(
                    session.stage() == Stage::Reference
                        && matches!(self.reset, ResetDecision::Pending),
                    "Choose reset before beginning a full sweep"
                );
                let serial = session.setup.serial.clone();
                self.reset_selected(&serial, None)?;
            }
            action => self.act_on_session(&action)?,
        }
        self.revision += 1;
        self.notice.clear();
        self.view()
    }

    fn act_on_session(&mut self, action: &Action) -> Result<()> {
        let session = self.session.as_mut().context("Connect an arm first")?;
        ensure!(
            session.has_bus(),
            "Reconnect the arm before changing calibration"
        );
        match action {
            Action::Restart => {
                session.restart()?;
                self.reset = ResetDecision::Pending;
                self.motor_order = MotorOrderCheck::Idle;
                Ok(())
            }
            Action::SkipServoReset => {
                ensure!(
                    session.stage() == Stage::Reference
                        && matches!(self.reset, ResetDecision::Pending),
                    "Choose reset before beginning a full sweep"
                );
                ensure!(
                    !session.files.reset_incomplete()?,
                    "An incomplete reset must be retried first"
                );
                self.reset = ResetDecision::Decided;
                Ok(())
            }
            Action::StartSweep { joint_index } => {
                ensure!(
                    joint_index.is_some() || matches!(self.reset, ResetDecision::Decided),
                    "Choose whether to reset servos first"
                );
                session.start_sweep(*joint_index)
            }
            Action::FinishSweep => {
                session.finish_sweep()?;
                self.motor_order = MotorOrderCheck::Idle;
                Ok(())
            }
            Action::MapMotorIds { motor_ids } => {
                session.remap(*motor_ids)?;
                self.motor_order = MotorOrderCheck::Idle;
                Ok(())
            }
            Action::CheckMotorOrder => {
                ensure!(
                    session.is_full_sweep(),
                    "Check motor order during a full sweep"
                );
                session.sample()?;
                self.motor_order = std::mem::take(&mut self.motor_order)
                    .observe(session.positions(), session.setup.motor_ids)
                    .context("Motor order is unclear. Try again and move only the base.")?;
                Ok(())
            }
            Action::ApplyDetectedMotorOrder => {
                let order = self
                    .motor_order
                    .detected_order()
                    .context("Check which motor moves the base first")?;
                session.remap(MotorIds::from_joint_order(order.wiring())?)?;
                self.motor_order = MotorOrderCheck::Idle;
                Ok(())
            }
            Action::ReverseJoint { index } => session.edit(*index, None),
            Action::AdjustJoint {
                index,
                delta_radians,
            } => session.edit(*index, Some(*delta_radians)),
            Action::Save {
                model_verified,
                review_revision,
            } => {
                ensure!(
                    *model_verified,
                    "Review and confirm live calibration before saving"
                );
                ensure!(
                    *review_revision == self.revision,
                    "Calibration changed. Review the current draft before saving."
                );
                session.save()
            }
            Action::Connect { .. }
            | Action::Begin { .. }
            | Action::Disconnect
            | Action::ResetServos
            | Action::Reopen => {
                bail!("Invalid session action")
            }
        }
    }

    pub fn view(&self) -> Result<View> {
        let controllers = if self.session.is_some() {
            Vec::new()
        } else {
            self.controllers()?
        };
        let mut view = self
            .session
            .as_ref()
            .map_or_else(SessionView::default, Session::view);
        if !self.notice.is_empty() {
            view.message.clone_from(&self.notice);
            if self.session.is_some() {
                view.stage = Stage::Error;
            }
        } else if self.session.is_none() {
            view.message = if controllers.is_empty() {
                "No USB controller detected."
            } else {
                "Select a USB controller."
            }
            .into();
        }
        let serial = self
            .session
            .as_ref()
            .map_or_default(|session| session.setup.serial.clone());
        Ok(View {
            review_revision: (view.stage == Stage::Review).then_some(self.revision),
            offer_servo_reset: view.stage == Stage::Reference
                && matches!(self.reset, ResetDecision::Pending),
            servo_reset_incomplete: self
                .session
                .as_ref()
                .map(|session| session.files.reset_incomplete())
                .transpose()?
                .unwrap_or_default(),
            checking_motor_order: matches!(self.motor_order, MotorOrderCheck::AwaitingMovement(_)),
            detected_base_motor: self
                .motor_order
                .detected_order()
                .map(|order| order.wiring()[0]),
            model_variant: self
                .session
                .as_ref()
                .map_or(self.model, |session| session.setup.model_variant),
            motor_ids: self
                .session
                .as_ref()
                .map_or_else(MotorIds::default, |session| session.setup.motor_ids),
            home_joints_radians: HOME_JOINTS,
            home_gripper_radians: HOME_GRIPPER,
            session: view,
            serial,
            controllers,
        })
    }

    pub fn program(&mut self, request: &ProgramMotor) -> Result<u8> {
        ensure!(
            request.isolated_motor,
            "Confirm the adapter is connected to one isolated servo"
        );
        ensure!(
            self.session.is_none(),
            "Disconnect calibration before programming a motor"
        );
        ensure!(
            programming_ports()?
                .iter()
                .any(|port| port.port == request.port),
            "The selected USB adapter is unavailable"
        );
        self.auto_connect = false;
        program_motor_id(&request.port, request.motor_id)
    }
}

pub fn programming_ports() -> Result<Vec<ProgrammingPort>> {
    let mut ports: Vec<_> = serialport::available_ports()?
        .into_iter()
        .filter_map(|port| {
            let SerialPortType::UsbPort(usb) = port.port_type else {
                return None;
            };
            let description = usb
                .product
                .or(usb.manufacturer)
                .unwrap_or_else(|| "USB serial adapter".into());
            Some(ProgrammingPort {
                port: port.port_name,
                description,
            })
        })
        .collect();
    ports.sort_by(|first, second| first.port.cmp(&second.port));
    Ok(ports)
}

pub fn follower_motors() -> impl Serialize {
    ARM_IDS
        .into_iter()
        .zip(MOTOR_NAMES)
        .map(|(id, joint)| serde_json::json!({ "id": id, "joint": joint }))
        .collect::<Vec<_>>()
}

#[cfg(test)]
mod tests {
    use super::*;

    type Registers = BTreeMap<&'static str, [i64; 6]>;
    type SharedRegisters = std::sync::Arc<std::sync::Mutex<Registers>>;
    type TestApplicationParts = (Application<SharedBus>, SharedRegisters, tempfile::TempDir);
    type ReviewApplicationParts = (Application<SharedBus>, tempfile::TempDir, u64);

    fn expect_error<T>(result: Result<T>, message: &str) -> Result<anyhow::Error> {
        if let Err(error) = result {
            Ok(error)
        } else {
            bail!("{message}")
        }
    }

    struct SharedBus {
        registers: SharedRegisters,
    }

    impl SharedBus {
        fn new(registers: SharedRegisters) -> Self {
            Self { registers }
        }
    }

    impl SetupBus for SharedBus {
        fn read(&mut self, ids: &[u8], register: &str) -> Result<Vec<i64>> {
            let registers = self
                .registers
                .lock()
                .map_err(|_| anyhow::anyhow!("Test bus lock failed"))?;
            let values = registers
                .get(register)
                .with_context(|| format!("Unknown register {register}"))?;
            Ok(ids.iter().map(|&id| values[usize::from(id - 1)]).collect())
        }

        fn write(&mut self, id: u8, register: &str, value: i64) -> Result<()> {
            let mut registers = self
                .registers
                .lock()
                .map_err(|_| anyhow::anyhow!("Test bus lock failed"))?;
            registers
                .get_mut(register)
                .with_context(|| format!("Unknown register {register}"))?[usize::from(id - 1)] =
                value;
            Ok(())
        }
    }

    fn initial_registers() -> Registers {
        BTreeMap::from([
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
        ])
    }

    fn discover_board(_: &Path) -> Result<Vec<ControllerMatch>> {
        let serial = ControllerSerial::parse("board")?;
        Ok(vec![ControllerMatch::Registered {
            controller: UsbController {
                serial,
                port: "/dev/so101-board".to_owned(),
            },
            directory: PathBuf::new(),
        }])
    }

    fn test_application() -> Result<TestApplicationParts> {
        let scratch = tempfile::tempdir()?;
        let registers = std::sync::Arc::new(std::sync::Mutex::new(initial_registers()));
        let opener_registers = std::sync::Arc::clone(&registers);
        let app = Application::with_io(
            scratch.path().join("setup"),
            scratch.path().join("lerobot"),
            ModelVariant::SoftGripperCamera,
            false,
            Box::new(discover_board),
            Box::new(move |_, _| Ok(SharedBus::new(std::sync::Arc::clone(&opener_registers)))),
        )?;
        Ok((app, registers, scratch))
    }

    fn set_positions(registers: &SharedRegisters, positions: [i64; 6]) -> Result<()> {
        registers
            .lock()
            .map_err(|_| anyhow::anyhow!("Test bus lock failed"))?
            .insert("present_position", positions);
        Ok(())
    }

    fn application_in_review() -> Result<ReviewApplicationParts> {
        let (mut app, registers, scratch) = test_application()?;
        app.act(Action::Begin {
            serial: "board".to_owned(),
            skip_reset: true,
        })?;
        app.act(Action::StartSweep { joint_index: None })?;

        app.act(Action::CheckMotorOrder)?;
        let mut positions = [3800; 6];
        positions[5] -= 100;
        set_positions(&registers, positions)?;
        app.act(Action::CheckMotorOrder)?;
        assert_eq!(app.view()?.detected_base_motor, Some(6));
        app.act(Action::ApplyDetectedMotorOrder)?;
        assert_eq!(
            app.session
                .as_ref()
                .context("Missing calibration session")?
                .setup
                .motor_ids
                .ordered(),
            [6, 5, 4, 3, 2, 1]
        );

        for position in [3300, 2800, 2300, 1800, 1300, 800, 500] {
            set_positions(&registers, [position; 6])?;
            app.poll();
        }
        let view = app.act(Action::FinishSweep)?;
        assert_eq!(view.session.stage, Stage::Review);
        let revision = view.review_revision.context("Missing review revision")?;
        Ok((app, scratch, revision))
    }

    #[test]
    fn save_requires_the_displayed_review_and_current_revision() -> Result<()> {
        let (mut app, _scratch, revision) = application_in_review()?;

        let unverified = app.act(Action::Save {
            model_verified: false,
            review_revision: revision,
        });
        let unverified = expect_error(unverified, "Saved without model verification")?;
        assert!(
            unverified
                .to_string()
                .contains("Review and confirm live calibration"),
            "{unverified:#}"
        );

        let stale = app.act(Action::Save {
            model_verified: true,
            review_revision: revision.wrapping_add(1),
        });
        let stale = expect_error(stale, "Saved a stale review revision")?;
        assert!(
            stale.to_string().contains("Calibration changed"),
            "{stale:#}"
        );

        let saved = app.act(Action::Save {
            model_verified: true,
            review_revision: revision,
        })?;
        assert_eq!(saved.session.stage, Stage::Saved);
        Ok(())
    }

    #[test]
    fn hardware_maintenance_requires_confirmation_and_no_active_calibration() -> Result<()> {
        let (mut app, _registers, _scratch) = test_application()?;
        let reset = expect_error(
            app.standalone_reset("board", Some(1), false),
            "Reset without confirmation",
        )?;
        assert!(reset.to_string().contains("pass --confirm"), "{reset:#}");
        let program = expect_error(
            app.program(&ProgramMotor {
                port: "/dev/so101-board".to_owned(),
                motor_id: 1,
                isolated_motor: false,
            }),
            "Programmed without isolation confirmation",
        )?;
        assert!(
            program.to_string().contains("isolated servo"),
            "{program:#}"
        );

        app.act(Action::Begin {
            serial: "board".to_owned(),
            skip_reset: true,
        })?;
        let reset = expect_error(
            app.standalone_reset("board", Some(1), true),
            "Reset one motor during calibration",
        )?;
        assert!(
            reset
                .to_string()
                .contains("Disconnect the current calibration"),
            "{reset:#}"
        );
        let program = expect_error(
            app.program(&ProgramMotor {
                port: "/dev/so101-board".to_owned(),
                motor_id: 1,
                isolated_motor: true,
            }),
            "Programmed during calibration",
        )?;
        assert!(
            program.to_string().contains("Disconnect calibration"),
            "{program:#}"
        );
        Ok(())
    }

    #[test]
    fn motor_order_uses_physical_ids_and_ignores_small_motion_across_encoder_zero() -> Result<()> {
        let motor_ids = MotorIds::from_joint_order([6, 2, 3, 4, 5, 1])?;
        let captured = MotorOrderCheck::Idle
            .observe([4095, 2000, 2000, 2000, 2000, 2000], motor_ids)
            .context("Expected to start measuring movement")?;

        for (positions, expected) in [
            ([3, 2000, 2000, 2000, 2000, 2070], Some([1, 2, 3, 4, 5, 6])),
            ([60, 2000, 2000, 2000, 2000, 2000], Some([6, 5, 4, 3, 2, 1])),
            ([3, 2000, 2000, 2000, 2000, 2000], None),
            ([3, 2070, 2000, 2000, 2000, 2000], None),
            ([60, 2000, 2000, 2000, 2000, 2070], None),
        ] {
            let order = captured
                .observe(positions, motor_ids)
                .and_then(MotorOrderCheck::detected_order)
                .map(MotorOrder::wiring);
            assert_eq!(order, expected, "unexpected order for {positions:?}");
        }
        Ok(())
    }
}
