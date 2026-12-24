//! One arm's preflight, torque, feedback, position goals and verified recovery.

use std::time::{Duration, Instant};

use anyhow::{Context, bail, ensure};
use rustypot::servo::feetech::sts3215::DEFINITION;

use crate::calibration::STS3215_RESOLUTION;
use crate::config::{FeetechConfig, FeetechMotor, ValidatedFeetechConfig};
use crate::numeric;
use crate::telemetry::{EnvironmentConfirmation, Feedback, Reconnection};

use super::bus::{ServoBus, StateBlock};
use super::environment::{EnvironmentHistory, EnvironmentLimits, EnvironmentSample};
#[cfg(feature = "os-serial-ports")]
use super::serial::SerialBus;
use super::units::{VelocityEstimator, describe_alarms, radians_to_steps, steps_to_radians};

/// `Present_Load` counts 0.1 % of rated load.
const LOAD_UNITS_PER_PERCENT: f64 = 10.0;
/// A recovered motor must still be close to the position held after reconnecting.
const RECOVERY_HOLD_TOLERANCE_RADIANS: f64 = 0.02;
/// `Torque_Enable` is not in the state block, so it costs its own round trip: read
/// it every few cycles. A servo that trips on a fault reports it in the block's
/// status byte every cycle; this only catches a silent loss such as a power dip.
const TORQUE_READ_INTERVAL: Duration = Duration::from_millis(100);

fn checked_goal(radians: f64, motor: &FeetechMotor) -> anyhow::Result<i64> {
    ensure!(
        radians.is_finite(),
        "Motor {} goal must be finite",
        motor.id
    );
    let goal = radians_to_steps(radians, motor);
    ensure!(
        (0..STS3215_RESOLUTION).contains(&goal),
        "Motor {} goal exceeds the encoder range",
        motor.id
    );
    Ok(goal)
}

enum TorqueMonitoring {
    Inactive,
    Active { last_read: Option<Instant> },
}

pub struct Servos<B: ServoBus> {
    bus: B,
    config: ValidatedFeetechConfig,
    position_mode: i64,
    arm_ids: Vec<u8>,
    driven_ids: Vec<u8>,
    all_ids: Vec<u8>,
    velocity_estimator: VelocityEstimator,
    environment_readings: Vec<EnvironmentHistory>,
    /// The goals of the last command, kept so the next one reuses the buffer.
    goal_steps: Vec<i64>,
    started: Instant,
    /// Set once torque is on: a servo that loses it mid-motion is a fault.
    torque_monitoring: TorqueMonitoring,
}

#[cfg(feature = "os-serial-ports")]
impl Servos<SerialBus> {
    /// # Errors
    /// The configuration is invalid or the port cannot be opened.
    pub fn open(config: FeetechConfig) -> anyhow::Result<Self> {
        let config = ValidatedFeetechConfig::try_from(config)?;
        let mut ids: Vec<u8> = config.joints.iter().map(|motor| motor.id).collect();
        ids.extend(config.gripper.iter().map(|gripper| gripper.motor.id));
        ids.extend(&config.passive_motor_ids);
        let bus = SerialBus::open(&config.port, &ids)?;
        Self::from_validated(bus, config)
    }
}

impl<B: ServoBus> Servos<B> {
    /// # Errors
    /// The configuration is invalid or the servo definition has no position mode.
    pub fn new(bus: B, config: FeetechConfig) -> anyhow::Result<Self> {
        Self::from_validated(bus, ValidatedFeetechConfig::try_from(config)?)
    }

    fn from_validated(bus: B, config: ValidatedFeetechConfig) -> anyhow::Result<Self> {
        let position_mode = DEFINITION
            .info
            .operating_modes
            .iter()
            .find(|(name, _)| *name == "position")
            .map(|(_, value)| i64::from(*value))
            .context("The STS3215 definition has no position mode")?;
        let arm_ids: Vec<u8> = config.joints.iter().map(|motor| motor.id).collect();
        let mut driven_ids = arm_ids.clone();
        driven_ids.extend(config.gripper.iter().map(|gripper| gripper.motor.id));
        let mut all_ids = driven_ids.clone();
        all_ids.extend(&config.passive_motor_ids);
        Ok(Self {
            bus,
            config,
            position_mode,
            velocity_estimator: VelocityEstimator::new(arm_ids.len()),
            environment_readings: (0..driven_ids.len())
                .map(|_| EnvironmentHistory::default())
                .collect(),
            goal_steps: Vec::with_capacity(arm_ids.len()),
            arm_ids,
            driven_ids,
            all_ids,
            started: Instant::now(),
            torque_monitoring: TorqueMonitoring::Inactive,
        })
    }

    /// The arm's motors, then the gripper's.
    fn driven_motors(&self) -> impl Iterator<Item = &FeetechMotor> {
        self.config
            .joints
            .iter()
            .chain(self.config.gripper.iter().map(|gripper| &gripper.motor))
    }

    #[must_use]
    pub fn bus(&self) -> &B {
        &self.bus
    }

    fn read_driven(&mut self, register: &str) -> anyhow::Result<Vec<i64>> {
        let values = self.bus.read(&self.driven_ids, register)?;
        ensure!(
            values.len() == self.driven_ids.len(),
            "The bus answered {} values for {register}, expected {}",
            values.len(),
            self.driven_ids.len()
        );
        Ok(values)
    }

    /// Inspect the standard STS3215 tuning and protection settings in driven motor order.
    /// Each register reports its own read failure so the remaining values stay available.
    pub fn inspect_tuning(&mut self) -> Vec<(String, Result<Vec<i64>, String>)> {
        const SERVO_TUNING_REGISTERS: &[&str] = &[
            "p_coefficient",
            "i_coefficient",
            "d_coefficient",
            "acceleration",
            "maximum_acceleration",
            "acceleration_multiplier",
            "minimum_startup_force",
            "cw_dead_zone",
            "ccw_dead_zone",
            "return_delay_time",
            "torque_limit",
            "max_torque_limit",
            "protective_torque",
            "overload_torque",
            "protection_current",
            "protection_time",
            "goal_speed",
            "maximum_velocity_limit",
            "operating_mode",
            "unloading_condition",
        ];

        self.dump_registers(SERVO_TUNING_REGISTERS)
    }

    /// Read tuning registers of every driven motor, for inspection only: nothing is
    /// written. A register the bus cannot read is reported as an error, not fatal.
    pub fn dump_registers(
        &mut self,
        registers: &[&str],
    ) -> Vec<(String, Result<Vec<i64>, String>)> {
        registers
            .iter()
            .map(|register| {
                (
                    (*register).to_owned(),
                    self.read_driven(register)
                        .map_err(|error| format!("{error:#}")),
                )
            })
            .collect()
    }

    fn check_motor_profile(&mut self) -> anyhow::Result<()> {
        let motors: Vec<FeetechMotor> = self.driven_motors().cloned().collect();
        let expected_calibration = [
            (
                "homing_offset",
                motors
                    .iter()
                    .map(|m| m.calibration.homing_offset)
                    .collect::<Vec<_>>(),
            ),
            (
                "min_position_limit",
                motors.iter().map(|m| m.calibration.range_min).collect(),
            ),
            (
                "max_position_limit",
                motors.iter().map(|m| m.calibration.range_max).collect(),
            ),
        ];
        for (register, expected) in expected_calibration {
            if self.read_driven(register)? != expected {
                bail!("Motor {register} differs from the calibration file");
            }
        }
        let modes = self.read_driven("operating_mode")?;
        if modes.iter().any(|mode| *mode != self.position_mode) {
            bail!("Every driven SO-101 motor must be in position mode");
        }
        if let Some(expected) = self.config.expected_return_delay_time {
            let delays = self.read_driven("return_delay_time")?;
            if delays.iter().any(|delay| *delay != i64::from(expected)) {
                bail!(
                    "Return_Delay_Time is {delays:?}, expected {expected} on every driven motor; \
                     each unit adds 2 us per motor to every read"
                );
            }
        }
        let proportional = self.read_driven("p_coefficient")?;
        let integral = self.read_driven("i_coefficient")?;
        let derivative = self.read_driven("d_coefficient")?;
        for (index, motor) in motors.iter().enumerate() {
            let gains = &motor.expected_gains;
            if [proportional[index], integral[index], derivative[index]]
                != [i64::from(gains.p), i64::from(gains.i), i64::from(gains.d)]
            {
                bail!(
                    "Motor {} has unexpected position gains {:?}",
                    motor.id,
                    [proportional[index], integral[index], derivative[index]]
                );
            }
        }
        Ok(())
    }

    fn check_motor_configuration(&mut self) -> anyhow::Result<()> {
        self.check_motor_profile()?;
        let voltages: Vec<f64> = self
            .read_driven("present_voltage")?
            .iter()
            .map(|tenths| numeric::register_value(*tenths) / 10.0)
            .collect();
        if voltages.iter().any(|volts| {
            !(self.config.min_voltage_volts..=self.config.max_voltage_volts).contains(volts)
        }) {
            bail!("Supply voltage out of range: {voltages:?}");
        }
        self.check_health_before_motion()
    }

    fn exceeds_temperature_limit(&self, feedback: &Feedback) -> bool {
        self.driven_ids
            .iter()
            .zip(&feedback.temperatures_celsius)
            .any(|(motor_id, initial_temperature)| {
                let evaluated_temperature = feedback
                    .environment_confirmations
                    .iter()
                    .find(|reading| reading.motor_id == *motor_id)
                    .map_or(*initial_temperature, |reading| reading.temperature_celsius);
                evaluated_temperature > self.config.max_temperature_celsius
            })
    }

    fn check_health_before_motion(&mut self) -> anyhow::Result<()> {
        let feedback = self.read_state()?;
        if let Some(ref fault) = feedback.fault {
            bail!("Motor alarm before motion: {fault}");
        }
        ensure!(
            !self.exceeds_temperature_limit(&feedback),
            "Motor temperature exceeds its configured limit"
        );
        Ok(())
    }

    /// The ids of the driven motors, the arm's joints in order then the gripper.
    #[must_use]
    pub fn driven_ids(&self) -> &[u8] {
        &self.driven_ids
    }

    /// Whether torque is on, for each driven motor.
    ///
    /// # Errors
    /// The bus did not answer.
    pub fn torque_enabled(&mut self) -> anyhow::Result<Vec<bool>> {
        self.read_driven("torque_enable")?
            .into_iter()
            .zip(&self.driven_ids)
            .map(|(torque, motor_id)| match torque {
                0 => Ok(false),
                1 => Ok(true),
                _ => anyhow::bail!("Motor {motor_id}: Invalid torque-enable value: {torque}"),
            })
            .collect()
    }

    fn read_state(&mut self) -> anyhow::Result<Feedback> {
        let mut feedback = Feedback::default();
        self.read_state_into(&mut feedback)?;
        Ok(feedback)
    }

    /// Check alarms and confirm severe environmental outliers without advancing the motion.
    fn read_environment_faults(
        &mut self,
        blocks: &[StateBlock],
        torque: Option<&[bool]>,
        feedback: &mut Feedback,
    ) -> anyhow::Result<Vec<String>> {
        let mut faults = Vec::new();
        feedback.temperatures_celsius.clear();
        feedback.voltages_volts.clear();
        feedback.environment_confirmations.clear();
        // Non-voltage servo alarms are immediate. Otherwise re-read voltage-only
        // alarms and severe environmental excursions before issuing a new setpoint.
        // The previous setpoint remains active during this bounded read; no
        // trajectory time advances here.
        let any_immediate_alarm = blocks
            .iter()
            .any(|block| EnvironmentSample::from(*block).has_immediate_alarm());
        let limits = EnvironmentLimits::from(&self.config);
        for (index, motor_id) in self.driven_ids.iter().copied().enumerate() {
            let initial = EnvironmentSample::from(blocks[index]);
            feedback.temperatures_celsius.push(initial.temperature);
            feedback.voltages_volts.push(initial.voltage);
            let followup = if !any_immediate_alarm && limits.needs_confirmation(initial) {
                let confirmation = self.bus.read_state_block(&[motor_id])?;
                ensure!(
                    confirmation.len() == 1,
                    "Motor {motor_id}: confirmation returned {} state blocks",
                    confirmation.len()
                );
                let block = confirmation[0];
                let sample = EnvironmentSample::from(block);
                feedback
                    .environment_confirmations
                    .push(EnvironmentConfirmation {
                        motor_id,
                        temperature_celsius: sample.temperature,
                        voltage_volts: sample.voltage,
                        status: block.status,
                        packet_status: block.packet_status,
                    });
                Some(sample)
            } else {
                None
            };
            let (next_history, outcome) =
                self.environment_readings[index].observe(&limits, initial, followup);
            self.environment_readings[index] = next_history;
            let temperature = outcome.temperature;
            let voltage = outcome.voltage;
            let alarm = outcome.alarm;
            let overheated = outcome.overheated;
            if outcome.voltage_fault {
                faults.push(format!(
                    "{motor_id}: supply voltage {voltage:.1}V outside configured limits"
                ));
            }
            let lost_torque = torque.is_some_and(|torque| !torque[index]);
            if alarm != 0 || overheated || lost_torque {
                faults.push(format!(
                    "{}: {}{}{} {temperature:.0}C",
                    motor_id,
                    if alarm == 0 && overheated {
                        "over temperature".to_owned()
                    } else {
                        describe_alarms(alarm)
                    },
                    if lost_torque { " torque off" } else { "" },
                    if overheated && alarm != 0 {
                        " over temperature"
                    } else {
                        ""
                    },
                ));
            }
        }
        Ok(faults)
    }

    fn read_state_into(&mut self, feedback: &mut Feedback) -> anyhow::Result<()> {
        // Torque is outside the live block, so it is checked every few cycles;
        // the block comes last so its position is the freshest measurement.
        let torque = match self.torque_monitoring {
            TorqueMonitoring::Active { last_read }
                if last_read.is_none_or(|read| read.elapsed() >= TORQUE_READ_INTERVAL) =>
            {
                let torque = self.torque_enabled()?;
                self.torque_monitoring = TorqueMonitoring::Active {
                    last_read: Some(Instant::now()),
                };
                Some(torque)
            }
            TorqueMonitoring::Active { .. } | TorqueMonitoring::Inactive => None,
        };
        let blocks = self.bus.read_state_block(&self.driven_ids)?;
        ensure!(
            blocks.len() == self.driven_ids.len(),
            "The bus answered {} state blocks, expected {}",
            blocks.len(),
            self.driven_ids.len()
        );
        let sampled_at = self.started.elapsed().as_secs_f64();

        let faults = self.read_environment_faults(&blocks, torque.as_deref(), feedback)?;
        let joint_count = self.arm_ids.len();
        feedback.positions.clear();
        feedback.positions.extend(
            self.config
                .joints
                .iter()
                .zip(&blocks)
                .map(|(motor, block)| steps_to_radians(block.position, motor)),
        );
        feedback.gripper_angle = self
            .config
            .gripper
            .as_ref()
            .map(|gripper| steps_to_radians(blocks[joint_count].position, &gripper.motor));
        feedback.efforts.clear();
        feedback.efforts.extend(
            self.config
                .joints
                .iter()
                .zip(&blocks)
                .map(|(motor, block)| {
                    f64::from(motor.sign.as_integer()) * numeric::register_value(block.load)
                        / LOAD_UNITS_PER_PERCENT
                }),
        );
        let velocities = self
            .velocity_estimator
            .update(&feedback.positions, sampled_at);
        feedback.velocities.clear();
        feedback.velocities.extend_from_slice(velocities);
        feedback.fault = (!faults.is_empty()).then(|| faults.join(", "));
        Ok(())
    }
}

impl<B: ServoBus> Servos<B> {
    /// Verify configuration, health and pose stability, then enable unpowered motors.
    ///
    /// # Errors
    /// A required hardware check, read or write failed.
    pub fn enable_recovery(
        &mut self,
        drift_limit_radians: f64,
    ) -> anyhow::Result<crate::telemetry::RecoveryObservation> {
        ensure!(
            drift_limit_radians.is_finite() && drift_limit_radians >= 0.0,
            "Invalid recovery drift limit"
        );
        let initial = self.observe_recovery()?;
        ensure!(
            initial.health_issue.is_none(),
            "Recovery health check failed: {:?}",
            initial.health_issue
        );
        let initial_positions = self.read_driven("present_position")?;
        self.check_motor_configuration()?;
        let measured = self.read_driven("present_position")?;
        for ((motor, before), after) in self.driven_motors().zip(&initial_positions).zip(&measured)
        {
            ensure!(
                (steps_to_radians(*before, motor) - steps_to_radians(*after, motor)).abs()
                    <= drift_limit_radians,
                "Motor {} moved during recovery checks",
                motor.id
            );
        }
        let torque = self.torque_enabled()?;
        ensure!(
            torque
                .iter()
                .copied()
                .eq(initial.motor_torque.iter().map(|(_, enabled)| *enabled)),
            "Motor torque changed during recovery checks"
        );
        if let Some(gripper) = &self.config.gripper {
            let limit = numeric::rounded(gripper.force_fraction.as_f64() * 1000.0);
            self.bus
                .write(&[gripper.motor.id], "torque_limit", &[limit])?;
        }
        self.bus
            .write(&self.driven_ids, "goal_position", &measured)?;
        ensure!(
            self.read_driven("goal_position")? == measured,
            "Recovery hold goals were not accepted"
        );
        let before_enable = self.read_driven("present_position")?;
        for ((motor, goal), position) in self.driven_motors().zip(&measured).zip(&before_enable) {
            ensure!(
                (steps_to_radians(*goal, motor) - steps_to_radians(*position, motor)).abs()
                    <= drift_limit_radians,
                "Motor {} moved before recovery enable",
                motor.id
            );
        }
        let unpowered = self
            .driven_ids
            .iter()
            .zip(torque)
            .filter_map(|(id, enabled)| (!enabled).then_some(*id))
            .collect::<Vec<_>>();
        if !unpowered.is_empty() {
            self.bus.set_torque(&unpowered, true)?;
        }
        self.hold_recovery()
    }

    /// Read torque state and fresh health evidence without commanding motion.
    ///
    /// # Errors
    /// A required hardware check, read or write failed.
    pub fn observe_recovery(&mut self) -> anyhow::Result<crate::telemetry::RecoveryObservation> {
        let motor_torque = self
            .driven_ids
            .clone()
            .into_iter()
            .zip(self.torque_enabled()?)
            .collect();
        let feedback = self.read_state()?;
        let health_issue = feedback.fault.clone().or_else(|| {
            if self.exceeds_temperature_limit(&feedback) {
                Some("Motor temperature exceeds its configured limit".into())
            } else if feedback.voltages_volts.iter().any(|voltage| {
                !(self.config.min_voltage_volts..=self.config.max_voltage_volts).contains(voltage)
            }) {
                Some("Motor voltage is outside its configured range".into())
            } else {
                None
            }
        });
        Ok(crate::telemetry::RecoveryObservation {
            feedback,
            motor_torque,
            health_issue,
        })
    }
    /// Refresh and verify an already energized hold at the measured pose.
    ///
    /// # Errors
    /// A required hardware check, read or write failed.
    pub fn hold_recovery(&mut self) -> anyhow::Result<crate::telemetry::RecoveryObservation> {
        let observation = self.observe_recovery()?;
        ensure!(
            observation.motor_torque.iter().all(|(_, enabled)| *enabled),
            "Not every driven motor has torque"
        );
        ensure!(
            observation.health_issue.is_none(),
            "Recovery health check failed: {:?}",
            observation.health_issue
        );
        let measured = self.read_driven("present_position")?;
        self.bus
            .write(&self.driven_ids, "goal_position", &measured)?;
        ensure!(
            self.read_driven("goal_position")? == measured,
            "Recovery hold goals were not accepted"
        );
        let confirmed = self.observe_recovery()?;
        ensure!(
            confirmed.motor_torque.iter().all(|(_, enabled)| *enabled),
            "Motor torque changed during recovery"
        );
        ensure!(
            confirmed.health_issue.is_none(),
            "Recovery health check failed: {:?}",
            confirmed.health_issue
        );
        let confirmed_positions = self.read_driven("present_position")?;
        for ((motor, goal), position) in self
            .driven_motors()
            .zip(&measured)
            .zip(&confirmed_positions)
        {
            let error = (steps_to_radians(*goal, motor) - steps_to_radians(*position, motor)).abs();
            ensure!(
                error <= RECOVERY_HOLD_TOLERANCE_RADIANS,
                "Motor {} moved away from its recovery hold by {error:.3} rad",
                motor.id
            );
        }
        self.torque_monitoring = TorqueMonitoring::Active { last_read: None };
        Ok(confirmed)
    }
    /// Read fresh hardware feedback into new buffers.
    ///
    /// # Errors
    /// The bus does not answer or its reply cannot be decoded.
    pub fn read_feedback(&mut self) -> anyhow::Result<Feedback> {
        self.read_state()
    }

    /// Replace feedback while reusing its buffers.
    ///
    /// # Errors
    /// The bus does not answer or its reply cannot be decoded.
    pub fn read_feedback_into(&mut self, feedback: &mut Feedback) -> anyhow::Result<()> {
        self.read_state_into(feedback)
    }

    /// Send joint position goals. The caller owns motion limits and timing.
    ///
    /// # Errors
    /// A required hardware check, read or write failed.
    pub fn command(&mut self, positions: &[f64]) -> anyhow::Result<()> {
        // Position mode has no per-command speed cap. The caller must bound
        // speed, acceleration and jerk before sending goals.
        ensure!(
            positions.len() == self.arm_ids.len(),
            "Expected {} joint goals, got {}",
            self.arm_ids.len(),
            positions.len()
        );
        self.goal_steps.clear();
        for (radians, motor) in positions.iter().zip(&self.config.joints) {
            self.goal_steps.push(checked_goal(*radians, motor)?);
        }
        self.bus
            .write(&self.arm_ids, "goal_position", &self.goal_steps)
    }

    /// Send a gripper position goal in model radians.
    ///
    /// # Errors
    /// A required hardware check, read or write failed.
    pub fn command_gripper(&mut self, angle: f64) -> anyhow::Result<()> {
        let gripper = self
            .config
            .gripper
            .as_ref()
            .context("This arm has no gripper")?;
        let goal = checked_goal(angle, &gripper.motor)?;
        self.bus
            .write(&[gripper.motor.id], "goal_position", &[goal])
    }

    /// Check the motor configuration and observe the current torque and feedback.
    /// Readable health problems are returned in the observation.
    ///
    /// # Errors
    /// The bus failed or the motor configuration differs from the profile.
    pub fn inspect_startup(&mut self) -> anyhow::Result<crate::telemetry::RecoveryObservation> {
        self.check_motor_profile()?;
        self.observe_recovery()
    }

    /// Check the servos before any torque: torque off, the arm's calibration and
    /// position-loop gains on the servos as the profile expects, position mode,
    /// supply voltage, motor temperature, and no alarm.
    ///
    /// # Errors
    /// The bus failed, or a servo is not as expected.
    pub fn preflight(&mut self) -> anyhow::Result<()> {
        let torque = self.bus.read(&self.all_ids, "torque_enable")?;
        ensure!(
            torque.len() == self.all_ids.len(),
            "Cannot confirm torque off: {} motors answered, expected {}",
            torque.len(),
            self.all_ids.len()
        );
        if torque.iter().any(|torque| *torque != 0) {
            bail!("All SO-101 motors must start with torque off");
        }
        self.check_motor_configuration()
    }

    /// Hold every driven motor where it is, then turn torque on. The gripper's
    /// grip force is capped in RAM (not EEPROM) first.
    ///
    /// # Errors
    /// The bus failed, a motor was unhealthy, or a servo's goal did not take.
    pub fn enable(&mut self) -> anyhow::Result<()> {
        self.check_health_before_motion()?;
        if let Some(gripper) = &self.config.gripper {
            let id = [gripper.motor.id];
            let present = self.bus.read(&id, "present_position")?;
            self.bus.write(&id, "goal_position", &present)?;
            let limit = numeric::rounded(gripper.force_fraction.as_f64() * 1000.0);
            self.bus.write(&id, "torque_limit", &[limit])?;
        }
        // Capture and verify raw goals immediately before torque-on, so the
        // startup hold does not rest on an earlier floating-point command.
        let present = self.read_driven("present_position")?;
        self.bus
            .write(&self.driven_ids, "goal_position", &present)?;
        let goals = self.read_driven("goal_position")?;
        if goals != present {
            bail!(
                "Startup hold goals differ from measured positions: \
                 measured={present:?}, goals={goals:?}"
            );
        }
        self.bus.set_torque(&self.driven_ids, true)?;
        self.torque_monitoring = TorqueMonitoring::Active { last_read: None };
        Ok(())
    }

    /// Reopen the bus as at startup and hear every motor. Nothing is written:
    /// startup writes nothing either, and the registers a power cycle resets
    /// (torque, goals, the gripper's torque limit) are the ones `enable` writes.
    pub fn reconnect(&mut self) -> Reconnection {
        let reconnection = self.bus.reconnect();
        if matches!(reconnection, Reconnection::Restored) {
            self.torque_monitoring = TorqueMonitoring::Inactive;
            self.velocity_estimator = VelocityEstimator::new(self.arm_ids.len());
            self.environment_readings
                .fill_with(EnvironmentHistory::default);
        }
        reconnection
    }

    /// Turn torque off, which drops the arm.
    ///
    /// # Errors
    /// A servo did not take it.
    pub fn release(&mut self) -> anyhow::Result<()> {
        self.bus.set_torque(&self.all_ids, false)?;
        let torque = self.bus.read(&self.all_ids, "torque_enable")?;
        ensure!(
            torque.len() == self.all_ids.len() && torque.iter().all(|value| *value == 0),
            "Cannot confirm torque off for every motor; the arm may still be powered"
        );
        self.torque_monitoring = TorqueMonitoring::Inactive;
        Ok(())
    }
}

#[cfg(test)]
#[allow(
    clippy::unwrap_used,
    clippy::panic,
    reason = "Test assertions fail immediately on unexpected outcomes"
)]
mod tests;
