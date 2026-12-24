//! Tests of the Feetech servos against a fake bus.

use std::collections::HashMap;
use std::f64::consts::PI;

use anyhow::bail;

use super::{Servos, TORQUE_READ_INTERVAL};
use crate::config::{FeetechConfig, FeetechGripper, FeetechMotor, Gains, MotorCalibration};
use crate::driver::{ServoBus, StateBlock};
use crate::telemetry::Reconnection;

fn motor(id: u8, sign: i32) -> FeetechMotor {
    FeetechMotor {
        id,
        sign,
        offset_radians: 0.1,
        calibration: MotorCalibration {
            homing_offset: 10 * i64::from(id),
            range_min: 500,
            range_max: 3500,
        },
        expected_gains: Gains { p: 16, i: 0, d: 32 },
    }
}

fn config() -> FeetechConfig {
    FeetechConfig {
        port: String::new(),
        joints: vec![motor(1, 1), motor(2, -1)],
        gripper: Some(FeetechGripper {
            motor: motor(3, 1),
            force_fraction: 0.5,
        }),
        passive_motor_ids: vec![],
        expected_return_delay_time: Some(0),
        max_temperature_celsius: 65.0,
        min_voltage_volts: 10.5,
        max_voltage_volts: 13.0,
    }
}

#[derive(Debug)]
struct TorqueChange {
    motor_id: u8,
    enabled: bool,
    goal_position: i64,
    torque_limit: Option<i64>,
}

/// A bus of three healthy servos at rest at the calibration pose.
#[derive(Default)]
struct FakeBus {
    registers: HashMap<(u8, String), i64>,
    /// Goal writes land this far off, as a servo that did not take them.
    goal_error: i64,
    /// A motor continues moving after the hold goal was written.
    drift_after_goal: Option<(u8, i64)>,
    torque_changes: Vec<TorqueChange>,
    fail_reads: bool,
    /// Replies carry one value fewer than asked for, as a bus that dropped a motor.
    short_replies: bool,
    confirmation_override: Option<(u8, i64, i64)>,
    confirmation_status: i64,
    fail_confirmation: bool,
}

impl FakeBus {
    fn healthy() -> Self {
        let mut bus = Self::default();
        for id in 1..=3_u8 {
            bus.add_healthy_motor(id);
        }
        bus
    }

    fn add_healthy_motor(&mut self, id: u8) {
        for (name, value) in [
            ("torque_enable", 0),
            ("homing_offset", 10 * i64::from(id)),
            ("min_position_limit", 500),
            ("max_position_limit", 3500),
            ("operating_mode", 0),
            ("p_coefficient", 16),
            ("i_coefficient", 0),
            ("d_coefficient", 32),
            ("present_voltage", 120),
            ("present_load", 0),
            ("return_delay_time", 0),
            ("status", 0),
            ("packet_status", 0),
            ("present_temperature", 30),
            ("present_position", 2047),
            ("goal_position", 0),
        ] {
            self.registers.insert((id, name.to_owned()), value);
        }
    }

    fn goals(&self) -> [i64; 3] {
        [1, 2, 3].map(|id| self.registers[&(id, "goal_position".into())])
    }

    fn set(&mut self, id: u8, name: &str, value: i64) {
        self.registers.insert((id, name.to_owned()), value);
    }
}

impl ServoBus for FakeBus {
    fn read_state_block(&mut self, ids: &[u8]) -> anyhow::Result<Vec<StateBlock>> {
        if self.fail_reads {
            bail!("no answer");
        }
        if ids.len() == 1 && self.fail_confirmation {
            bail!("confirmation failed");
        }
        let served = ids.len() - usize::from(self.short_replies);
        ids[..served]
            .iter()
            .map(|id| {
                let register = |name: &str| self.registers[&(*id, name.to_owned())];
                let mut block = StateBlock {
                    position: register("present_position"),
                    load: register("present_load"),
                    voltage: register("present_voltage"),
                    temperature: register("present_temperature"),
                    status: register("status"),
                    packet_status: u8::try_from(register("packet_status"))?,
                };
                if ids.len() == 1
                    && let Some((motor_id, temperature, voltage)) = self.confirmation_override
                    && *id == motor_id
                {
                    block.temperature = temperature;
                    block.voltage = voltage;
                    block.status = self.confirmation_status;
                    block.packet_status = 0;
                }
                Ok(block)
            })
            .collect()
    }

    fn read(&mut self, ids: &[u8], register: &str) -> anyhow::Result<Vec<i64>> {
        if self.fail_reads {
            bail!("no answer");
        }
        let served = ids.len() - usize::from(self.short_replies);
        Ok(ids[..served]
            .iter()
            .map(|id| self.registers[&(*id, register.to_owned())])
            .collect())
    }

    fn write(&mut self, ids: &[u8], register: &str, values: &[i64]) -> anyhow::Result<()> {
        for (id, value) in ids.iter().zip(values) {
            let stored = if register == "goal_position" {
                value + self.goal_error
            } else {
                *value
            };
            self.registers.insert((*id, register.to_owned()), stored);
        }
        if register == "goal_position"
            && let Some((id, drift)) = self.drift_after_goal.take()
        {
            let position = self.registers[&(id, "present_position".into())];
            self.set(id, "present_position", position + drift);
        }
        Ok(())
    }

    fn reconnect(&mut self) -> Reconnection {
        if self.fail_reads {
            Reconnection::Failed(anyhow::anyhow!("no answer"))
        } else {
            Reconnection::Restored
        }
    }

    fn set_torque(&mut self, ids: &[u8], enabled: bool) -> anyhow::Result<()> {
        for &motor_id in ids {
            self.torque_changes.push(TorqueChange {
                motor_id,
                enabled,
                goal_position: self.registers[&(motor_id, "goal_position".into())],
                torque_limit: self
                    .registers
                    .get(&(motor_id, "torque_limit".into()))
                    .copied(),
            });
            self.set(motor_id, "torque_enable", i64::from(enabled));
        }
        Ok(())
    }
}

fn servos(bus: FakeBus) -> Servos<FakeBus> {
    Servos::new(bus, config()).unwrap()
}

type ConfigCase = (&'static str, fn(&mut FeetechConfig));

#[track_caller]
fn reject_malformed_config(
    case: &str,
    fragment: &str,
    invalidate: impl FnOnce(&mut FeetechConfig),
) {
    let mut invalid = config();
    invalidate(&mut invalid);
    let Err(error) = Servos::new(FakeBus::healthy(), invalid) else {
        panic!("Accepted malformed configuration: {case}");
    };
    assert!(error.to_string().contains(fragment), "{case}: {error:#}");
}

#[test]
fn malformed_environment_configuration_is_refused_before_constructing_servos() {
    reject_malformed_config(
        "joint offset NaN",
        "offset must be finite",
        |config: &mut FeetechConfig| {
            config.joints[0].offset_radians = f64::NAN;
        },
    );
    let positive_finite_cases: [ConfigCase; 5] = [
        ("minimum voltage NaN", |config| {
            config.min_voltage_volts = f64::NAN;
        }),
        ("maximum voltage infinite", |config| {
            config.max_voltage_volts = f64::INFINITY;
        }),
        ("temperature NaN", |config| {
            config.max_temperature_celsius = f64::NAN;
        }),
        ("negative temperature", |config| {
            config.max_temperature_celsius = -1.0;
        }),
        ("negative minimum voltage", |config| {
            config.min_voltage_volts = -1.0;
        }),
    ];
    for (case, invalidate) in positive_finite_cases {
        reject_malformed_config(case, "positive and finite", invalidate);
    }
    reject_malformed_config(
        "empty voltage range",
        "voltage range is empty",
        |config: &mut FeetechConfig| {
            config.min_voltage_volts = config.max_voltage_volts;
        },
    );
}

#[test]
fn malformed_motor_configuration_is_refused_before_constructing_servos() {
    reject_malformed_config(
        "no joints",
        "no joint motors",
        |config: &mut FeetechConfig| config.joints.clear(),
    );
    reject_malformed_config(
        "repeated joint id",
        "reserved or repeated",
        |config: &mut FeetechConfig| {
            config.joints[1].id = config.joints[0].id;
        },
    );
    reject_malformed_config(
        "driven passive overlap",
        "reserved or repeated",
        |config: &mut FeetechConfig| {
            config.passive_motor_ids.push(1);
        },
    );
    reject_malformed_config(
        "repeated passive id",
        "reserved or repeated",
        |config: &mut FeetechConfig| {
            config.passive_motor_ids = vec![4, 4];
        },
    );
    reject_malformed_config(
        "reserved id",
        "reserved or repeated",
        |config: &mut FeetechConfig| {
            config.joints[0].id = 254;
        },
    );
    reject_malformed_config(
        "invalid sign",
        "sign must be 1 or -1",
        |config: &mut FeetechConfig| {
            config.joints[0].sign = 0;
        },
    );
    let range_cases: [ConfigCase; 2] = [
        ("range above encoder", |config| {
            config.joints[0].calibration.range_max = 4096;
        }),
        ("empty calibrated range", |config| {
            config.joints[0].calibration.range_min = config.joints[0].calibration.range_max;
        }),
    ];
    for (case, invalidate) in range_cases {
        reject_malformed_config(case, "invalid calibrated range", invalidate);
    }
    reject_malformed_config(
        "invalid homing offset",
        "homing offset",
        |config: &mut FeetechConfig| {
            config.joints[0].calibration.homing_offset = 2048;
        },
    );
    reject_malformed_config(
        "oversized gain",
        "position gains",
        |config: &mut FeetechConfig| {
            config.joints[0].expected_gains.p = 256;
        },
    );
    reject_malformed_config(
        "oversized return delay",
        "return delay",
        |config: &mut FeetechConfig| {
            config.expected_return_delay_time = Some(256);
        },
    );
    for force in [f64::NAN, 1.01, 0.0] {
        reject_malformed_config(
            "invalid gripper force",
            "Gripper force fraction",
            |config: &mut FeetechConfig| {
                config.gripper.as_mut().unwrap().force_fraction = force;
            },
        );
    }
}

#[test]
fn commands_set_encoder_goals_and_rejected_commands_preserve_them() {
    let mut arm = servos(FakeBus::healthy());
    arm.command(&[0.1 + PI / 2.0; 2]).unwrap();
    arm.command_gripper(0.1).unwrap();
    let expected_goals = [3071, 1023, 2047];
    assert_eq!(arm.bus.goals(), expected_goals);
    for positions in [
        &[][..],
        &[0.0],
        &[0.0; 3],
        &[f64::NAN, 0.0],
        &[0.0, f64::INFINITY],
        &[0.0, 1e300],
    ] {
        assert!(arm.command(positions).is_err(), "{positions:?}");
        assert_eq!(arm.bus.goals(), expected_goals);
    }
    for angle in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, 1e300] {
        assert!(arm.command_gripper(angle).is_err(), "{angle}");
        assert_eq!(arm.bus.goals(), expected_goals);
    }
}

#[test]
fn recovery_observation_distinguishes_bad_voltage_from_invalid_torque() {
    let mut bus = FakeBus::healthy();
    bus.set(1, "torque_enable", 1);
    bus.set(3, "torque_enable", 1);
    let mut arm = servos(bus);
    let observation = arm.observe_recovery().unwrap();
    assert_eq!(observation.motor_torque, [(1, true), (2, false), (3, true)]);
    assert_eq!(observation.feedback.positions.len(), 2);
    assert_eq!(observation.feedback.temperatures_celsius, [30.0; 3]);
    assert_eq!(observation.feedback.voltages_volts, [12.0; 3]);
    assert!(observation.health_issue.is_none());

    arm.bus.set(2, "present_voltage", 100);
    let observation = arm.observe_recovery().unwrap();
    assert_eq!(observation.feedback.voltages_volts, [12.0, 10.0, 12.0]);
    assert!(observation.health_issue.is_some());
    arm.bus.set(2, "present_voltage", 120);
    arm.bus.set(2, "torque_enable", 2);
    assert!(arm.observe_recovery().is_err());
}

#[test]
fn energized_recovery_holds_measured_positions_without_changing_torque() {
    let mut bus = FakeBus::healthy();
    for id in 1..=3 {
        bus.set(id, "torque_enable", 1);
    }
    let mut arm = servos(bus);
    arm.hold_recovery().unwrap();
    assert_eq!(arm.bus.goals(), [2047; 3]);
    assert_eq!(arm.bus.torque_changes.len(), 0);

    let mut mixed = FakeBus::healthy();
    mixed.set(1, "torque_enable", 1);
    let mut arm = servos(mixed);
    assert!(arm.hold_recovery().is_err());
    assert_eq!(arm.bus.goals(), [0; 3]);
    assert_eq!(arm.bus.torque_changes.len(), 0);

    for (goal_error, drift) in [(1, None), (0, Some((3, 100)))] {
        let mut bus = FakeBus::healthy();
        for id in 1..=3 {
            bus.set(id, "torque_enable", 1);
        }
        bus.goal_error = goal_error;
        bus.drift_after_goal = drift;
        let mut arm = servos(bus);
        assert!(
            arm.hold_recovery().is_err(),
            "goal error {goal_error}, drift {drift:?}"
        );
        assert!(arm.bus.torque_changes.is_empty());
    }
}

#[test]
fn approved_recovery_enables_only_unpowered_motors_after_checks() {
    let mut bus = FakeBus::healthy();
    bus.set(1, "torque_enable", 1);
    bus.set(3, "torque_enable", 1);
    let mut arm = servos(bus);
    let observation = arm.enable_recovery(0.02).unwrap();
    assert_eq!(observation.motor_torque, [(1, true), (2, true), (3, true)]);
    assert_eq!(arm.bus.torque_changes.len(), 1);
    let change = &arm.bus.torque_changes[0];
    assert_eq!(change.motor_id, 2);
    assert!(change.enabled);
    assert_eq!(change.goal_position, 2047);

    let mut bus = FakeBus::healthy();
    bus.set(1, "torque_enable", 1);
    bus.set(2, "operating_mode", 1);
    let mut arm = servos(bus);
    assert!(arm.enable_recovery(0.02).is_err());
    assert_eq!(arm.bus.torque_changes.len(), 0);

    let mut bus = FakeBus::healthy();
    bus.set(1, "torque_enable", 1);
    bus.drift_after_goal = Some((2, 100));
    let mut arm = servos(bus);
    assert!(arm.enable_recovery(0.02).is_err());
    assert_eq!(arm.bus.torque_changes.len(), 0);
}

#[test]
fn preflight_refuses_what_is_not_as_the_profile_expects() {
    let cases: [(&str, u8, i64); 7] = [
        ("return_delay_time", 3, 250),
        ("torque_enable", 2, 1),
        ("homing_offset", 1, 99),
        ("max_position_limit", 3, 3000),
        ("operating_mode", 2, 1),
        ("d_coefficient", 1, 0),
        ("present_voltage", 2, 90),
    ];
    for (register, id, value) in cases {
        let mut bus = FakeBus::healthy();
        bus.set(id, register, value);
        assert!(servos(bus).preflight().is_err(), "{register} on {id}");
    }
}

#[test]
fn startup_checks_alarms_and_confirmed_motor_temperature() {
    for (register, value) in [("status", 1 << 2), ("present_temperature", 90)] {
        let mut bus = FakeBus::healthy();
        bus.set(2, register, value);
        let mut arm = servos(bus);
        let message = arm.preflight().unwrap_err().to_string();
        assert!(message.contains("temperature"), "{message}");
        let message = arm.enable().unwrap_err().to_string();
        assert!(message.contains("temperature"), "{message}");
        assert_eq!(arm.bus.torque_changes.len(), 0);
    }

    let mut bus = FakeBus::healthy();
    bus.set(2, "present_temperature", 90);
    bus.confirmation_override = Some((2, 39, 120));
    let mut arm = servos(bus);
    arm.preflight().unwrap();
    arm.enable().unwrap();
}

#[test]
fn enabling_holds_every_motor_at_its_present_position_then_turns_torque_on() {
    let mut bus = FakeBus::healthy();
    bus.set(1, "present_position", 2100);
    bus.set(3, "present_position", 1900);
    let mut arm = servos(bus);
    arm.enable().unwrap();
    assert_eq!(arm.bus.torque_changes.len(), 3);
    let positions = [2100, 2047, 1900];
    assert_eq!(arm.bus.goals(), positions);
    for (motor_id, position) in (1..=3).zip(positions) {
        let change = arm
            .bus
            .torque_changes
            .iter()
            .find(|change| change.motor_id == motor_id)
            .unwrap();
        assert!(change.enabled, "{change:?}");
        assert_eq!(change.goal_position, position);
        if motor_id == 3 {
            assert_eq!(change.torque_limit, Some(500));
        }
    }
    assert_eq!(arm.bus.registers[&(3, "torque_limit".into())], 500);
}

#[test]
fn torque_does_not_go_on_when_a_hold_goal_did_not_take() {
    let mut bus = FakeBus::healthy();
    bus.goal_error = 1;
    let mut arm = servos(bus);
    assert!(arm.enable().is_err());
    assert_eq!(arm.bus.torque_changes.len(), 0);
}

#[test]
fn feedback_rejects_invalid_torque_and_checks_again_after_unverified_release() {
    let mut arm = servos(FakeBus::healthy());
    arm.enable().unwrap();
    arm.bus.set(1, "torque_enable", 2);
    for _ in 0..2 {
        let Err(error) = arm.read_feedback() else {
            panic!("Feedback accepted an invalid torque reading");
        };
        let error = error.to_string();
        assert!(error.contains("Invalid torque-enable value"), "{error}");
    }
    arm.bus.fail_reads = true;
    assert!(arm.release().is_err());
    arm.bus.fail_reads = false;
    let feedback = arm.read_feedback().unwrap();
    assert!(feedback.fault.unwrap().contains("torque off"));
    arm.release().unwrap();
    assert!(arm.read_feedback().unwrap().fault.is_none());
}

#[test]
fn feedback_converts_steps_loads_and_the_gripper() {
    let mut bus = FakeBus::healthy();
    bus.set(1, "present_position", 2047 + 512);
    bus.set(1, "present_load", -250);
    bus.set(2, "present_position", 2047 + 1024);
    bus.set(2, "present_load", 400);
    bus.set(3, "present_position", 2047);
    let mut arm = servos(bus);
    let started = std::time::Instant::now()
        .checked_sub(std::time::Duration::from_secs(1))
        .unwrap();
    arm.started = started;
    let feedback = arm.read_feedback().unwrap();
    assert!((feedback.positions[0] - (PI / 4.0 + 0.1)).abs() < 1e-3);
    assert!((feedback.positions[1] - (0.1 - PI / 2.0)).abs() < 1e-3);
    // Loads keep their direction, turned into the joint's frame by the motor's sign.
    assert!((feedback.efforts[0] + 25.0).abs() < 1e-9);
    assert!((feedback.efforts[1] + 40.0).abs() < 1e-9);
    assert!((feedback.gripper_angle.unwrap() - 0.1).abs() < 1e-9);
    assert_eq!(feedback.velocities.len(), 2);
    assert!(feedback.velocities.iter().all(|velocity| *velocity == 0.0));
    assert!(feedback.fault.is_none());

    arm.bus.set(1, "present_position", 2047 + 1024);
    arm.started = started
        .checked_sub(std::time::Duration::from_millis(100))
        .unwrap();
    let moving = arm.read_feedback().unwrap();
    assert!(moving.velocities[0] > 0.0);
    assert_eq!(moving.velocities[1], 0.0);
}

#[test]
fn an_unset_return_delay_is_not_checked() {
    let mut bus = FakeBus::healthy();
    bus.set(3, "return_delay_time", 250);
    let mut unchecked = config();
    unchecked.expected_return_delay_time = None;
    Servos::new(bus, unchecked).unwrap().preflight().unwrap();
}

#[test]
fn servo_alarm_is_reported_immediately_alongside_raw_temperatures() {
    let mut bus = FakeBus::healthy();
    bus.set(1, "status", 1 << 3);
    bus.set(3, "present_temperature", 70);
    let feedback = servos(bus).read_feedback().unwrap();
    assert_eq!(feedback.temperatures_celsius, [30.0, 30.0, 70.0]);
    assert_eq!(feedback.voltages_volts, [12.0, 12.0, 12.0]);
    let fault = feedback.fault.unwrap();
    assert!(fault.contains("1: current"), "{fault}");
    assert!(!fault.contains("3: over temperature"), "{fault}");
}

#[test]
fn packet_alarm_is_reported_even_when_register_status_is_clear() {
    let mut bus = FakeBus::healthy();
    bus.set(2, "packet_status", 4);
    let fault = servos(bus).read_feedback().unwrap().fault.unwrap();
    assert!(fault.contains("2: temperature"), "{fault}");
}

#[test]
fn runtime_voltage_limits_apply_to_every_driven_motor() {
    for motor in [1, 2, 3] {
        for (register_voltage, expected) in [(90, "9.0V"), (140, "14.0V")] {
            let mut bus = FakeBus::healthy();
            bus.set(motor, "present_voltage", register_voltage);
            let fault = servos(bus).read_feedback().unwrap().fault.unwrap();
            assert!(
                fault.contains(&format!("{motor}: supply voltage {expected}")),
                "{fault}"
            );
        }
    }
}

#[test]
fn severe_voltage_requires_a_healthy_confirmation() {
    for (initial_voltage, expected_voltage) in [(90, 9.0), (140, 14.0)] {
        let mut bus = FakeBus::healthy();
        bus.set(2, "present_voltage", initial_voltage);
        bus.confirmation_override = Some((2, 30, 120));
        let feedback = servos(bus).read_feedback().unwrap();
        assert!(
            feedback.fault.is_none(),
            "{initial_voltage}: {:?}",
            feedback.fault
        );
        assert_eq!(feedback.voltages_volts[1], expected_voltage);
        assert_eq!(feedback.environment_confirmations.len(), 1);
        assert_eq!(feedback.environment_confirmations[0].voltage_volts, 12.0);

        let mut unconfirmed = FakeBus::healthy();
        unconfirmed.set(2, "present_voltage", initial_voltage);
        let fault = servos(unconfirmed).read_feedback().unwrap().fault.unwrap();
        assert!(fault.contains("2: supply voltage"), "{fault}");
    }
}

#[test]
fn temperature_window_and_consecutive_voltage_counts_are_per_motor() {
    let mut arm = servos(FakeBus::healthy());
    arm.bus.set(1, "present_temperature", 66);
    arm.bus.set(2, "present_voltage", 104);
    for _ in 0..2 {
        assert!(arm.read_feedback().unwrap().fault.is_none());
    }
    arm.bus.set(1, "present_temperature", 30);
    let fault = arm.read_feedback().unwrap().fault.unwrap();
    assert!(fault.contains("2: supply voltage 10.4V"), "{fault}");
    assert!(!fault.contains("1:"), "{fault}");
    arm.bus.set(2, "present_voltage", 120);
    arm.bus.set(1, "present_temperature", 66);
    let fault = arm.read_feedback().unwrap().fault.unwrap();
    assert!(fault.contains("1: over temperature"), "{fault}");
}

#[test]
fn severe_spike_requires_confirmation_and_preserves_the_original_reading() {
    let mut bus = FakeBus::healthy();
    bus.set(2, "present_temperature", 77);
    bus.confirmation_override = Some((2, 32, 120));
    let mut arm = servos(bus);
    let feedback = arm.read_feedback().unwrap();
    assert!(feedback.fault.is_none());
    assert_eq!(feedback.temperatures_celsius[1], 77.0);
    assert_eq!(feedback.environment_confirmations.len(), 1);
    assert_eq!(
        feedback.environment_confirmations[0].temperature_celsius,
        32.0
    );

    arm.bus.fail_confirmation = true;
    assert!(arm.read_feedback().is_err());
}

#[test]
fn two_hot_reads_in_one_cycle_do_not_trip_and_age_out() {
    let mut bus = FakeBus::healthy();
    bus.confirmation_override = Some((2, 71, 120));
    let mut arm = servos(bus);
    for temperature in [37, 150, 36, 37, 66, 66] {
        arm.bus.set(2, "present_temperature", temperature);
        let feedback = arm.read_feedback().unwrap();
        assert!(feedback.fault.is_none(), "temperature {temperature}");
    }
    let fault = arm.read_feedback().unwrap().fault.unwrap();
    assert!(fault.contains("2: over temperature 66C"), "{fault}");
}

#[test]
fn transient_voltage_only_alarm_requires_healthy_confirmation() {
    for alarm_register in ["status", "packet_status"] {
        let mut bus = FakeBus::healthy();
        bus.set(3, "present_voltage", 100);
        bus.set(3, alarm_register, 1 << 0);
        bus.confirmation_override = Some((3, 30, 120));
        let feedback = servos(bus).read_feedback().unwrap();
        assert!(
            feedback.fault.is_none(),
            "{alarm_register}: {:?}",
            feedback.fault
        );
        assert_eq!(feedback.voltages_volts, [12.0, 12.0, 10.0]);
        assert_eq!(feedback.environment_confirmations.len(), 1);
        let confirmation = &feedback.environment_confirmations[0];
        assert_eq!(confirmation.motor_id, 3);
        assert!((confirmation.voltage_volts - 12.0).abs() < 1e-9);
        assert_eq!(confirmation.status, 0);
        assert_eq!(confirmation.packet_status, 0);
    }

    for (override_reply, status, expected) in [
        (None, 0, "3: voltage"),
        (Some((3, 30, 100)), 0, "3: voltage"),
        (Some((3, 30, 120)), 1 << 2, "temperature"),
    ] {
        let mut bus = FakeBus::healthy();
        bus.set(3, "present_voltage", 100);
        bus.set(3, "status", 1 << 0);
        bus.confirmation_override = override_reply;
        bus.confirmation_status = status;
        let fault = servos(bus).read_feedback().unwrap().fault.unwrap();
        assert!(fault.contains(expected), "{fault}");
    }
}

#[test]
fn combined_or_peer_immediate_alarms_skip_voltage_confirmation() {
    for (alarms, expected) in [
        (
            &[(2_u8, (1 << 0) | (1 << 2))][..],
            &["2: voltage+temperature"][..],
        ),
        (
            &[(1_u8, 1 << 3), (3_u8, 1 << 0)][..],
            &["1: current", "3: voltage"][..],
        ),
    ] {
        let mut bus = FakeBus::healthy();
        for &(motor_id, status) in alarms {
            bus.set(motor_id, "status", status);
        }
        bus.fail_confirmation = true;
        let feedback = servos(bus).read_feedback().unwrap();
        let fault = feedback.fault.unwrap();
        for fragment in expected {
            assert!(fault.contains(fragment), "{fault}");
        }
        assert!(feedback.environment_confirmations.is_empty());
    }
}

#[test]
fn losing_torque_after_enabling_is_a_fault() {
    let mut arm = servos(FakeBus::healthy());
    arm.enable().unwrap();
    assert!(arm.read_feedback().unwrap().fault.is_none());
    arm.bus.set(2, "torque_enable", 0);
    std::thread::sleep(TORQUE_READ_INTERVAL);
    let fault = arm.read_feedback().unwrap().fault.unwrap();
    assert!(fault.contains("torque off"), "{fault}");
}

#[test]
fn passive_motors_must_start_and_end_torque_free_without_joining_feedback() {
    let mut bus = FakeBus::healthy();
    bus.add_healthy_motor(4);
    bus.set(4, "torque_enable", 1);
    let mut passive_config = config();
    passive_config.passive_motor_ids = vec![4];
    let Err(error) = Servos::new(bus, passive_config.clone())
        .unwrap()
        .preflight()
    else {
        panic!("Preflight accepted a powered passive motor");
    };
    assert!(error.to_string().contains("torque off"), "{error:#}");

    let mut bus = FakeBus::healthy();
    bus.add_healthy_motor(4);
    let mut arm = Servos::new(bus, passive_config).unwrap();
    arm.enable().unwrap();
    assert_eq!(arm.bus.registers[&(4, "torque_enable".into())], 0);
    let feedback = arm.read_feedback().unwrap();
    assert_eq!(feedback.positions.len(), 2);
    assert_eq!(feedback.temperatures_celsius.len(), 3);

    arm.bus.set(4, "torque_enable", 1);
    arm.release().unwrap();
    assert_eq!(arm.bus.registers[&(4, "torque_enable".into())], 0);
}

#[test]
fn a_bus_that_stops_answering_is_a_plant_error() {
    let mut bus = FakeBus::healthy();
    bus.fail_reads = true;
    assert!(servos(bus).read_feedback().is_err());
}

#[test]
fn a_bus_reply_with_too_few_values_is_an_error_not_a_panic() {
    let mut bus = FakeBus::healthy();
    bus.short_replies = true;
    let mut arm = servos(bus);
    assert!(arm.read_feedback().is_err());
    assert!(
        arm.preflight()
            .unwrap_err()
            .to_string()
            .contains("Cannot confirm torque off")
    );
    let mut healthy = servos(FakeBus::healthy());
    healthy.enable().unwrap();
    healthy.bus.short_replies = true;
    assert!(healthy.torque_enabled().is_err());
    assert!(
        healthy
            .release()
            .unwrap_err()
            .to_string()
            .contains("Cannot confirm torque off")
    );
}
