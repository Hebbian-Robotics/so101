//! Per-motor environmental fault policy. The caller supplies one observation per cycle.

use crate::config::ValidatedFeetechConfig;
use crate::numeric;

use super::bus::StateBlock;
use super::units::VOLTAGE_ALARM_BIT;

const TEMPERATURE_WINDOW_MASK: u8 = 0b1111;
const TEMPERATURE_CONFIRMATION_CYCLES: u32 = 3;
const VOLTAGE_CONFIRMATION_SAMPLES: u8 = 3;
const SEVERE_TEMPERATURE_MARGIN_CELSIUS: f64 = 5.0;
const SEVERE_VOLTAGE_MARGIN_VOLTS: f64 = 1.0;

#[derive(Clone, Copy)]
pub(super) struct EnvironmentSample {
    pub temperature: f64,
    pub voltage: f64,
    pub alarm: i64,
}

impl EnvironmentSample {
    pub const fn has_immediate_alarm(self) -> bool {
        self.alarm & !VOLTAGE_ALARM_BIT != 0
    }
}

impl From<StateBlock> for EnvironmentSample {
    fn from(block: StateBlock) -> Self {
        Self {
            temperature: numeric::register_value(block.temperature),
            voltage: numeric::register_value(block.voltage) / 10.0,
            alarm: block.status | i64::from(block.packet_status),
        }
    }
}

pub(super) struct EnvironmentLimits {
    maximum_temperature: f64,
    minimum_voltage: f64,
    maximum_voltage: f64,
}

impl From<&ValidatedFeetechConfig> for EnvironmentLimits {
    fn from(config: &ValidatedFeetechConfig) -> Self {
        Self {
            maximum_temperature: config.max_temperature_celsius,
            minimum_voltage: config.min_voltage_volts,
            maximum_voltage: config.max_voltage_volts,
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum VoltageRange {
    Low,
    Normal,
    High,
}

impl EnvironmentLimits {
    fn voltage_range(&self, voltage: f64) -> VoltageRange {
        if voltage < self.minimum_voltage {
            VoltageRange::Low
        } else if voltage > self.maximum_voltage {
            VoltageRange::High
        } else {
            VoltageRange::Normal
        }
    }

    fn severe_voltage_range(&self, voltage: f64) -> VoltageRange {
        if voltage <= self.minimum_voltage - SEVERE_VOLTAGE_MARGIN_VOLTS {
            VoltageRange::Low
        } else if voltage >= self.maximum_voltage + SEVERE_VOLTAGE_MARGIN_VOLTS {
            VoltageRange::High
        } else {
            VoltageRange::Normal
        }
    }

    pub fn needs_confirmation(&self, sample: EnvironmentSample) -> bool {
        sample.alarm == VOLTAGE_ALARM_BIT
            || sample.temperature >= self.maximum_temperature + SEVERE_TEMPERATURE_MARGIN_CELSIUS
            || self.severe_voltage_range(sample.voltage) != VoltageRange::Normal
    }
}

#[derive(Clone, Copy, Default)]
enum VoltageStreak {
    #[default]
    Normal,
    Low(u8),
    High(u8),
}

impl VoltageStreak {
    fn observe(self, range: VoltageRange) -> Self {
        match (range, self) {
            (VoltageRange::Normal, _) => Self::Normal,
            (VoltageRange::Low, Self::Low(count)) => Self::Low(count.saturating_add(1)),
            (VoltageRange::High, Self::High(count)) => Self::High(count.saturating_add(1)),
            (VoltageRange::Low, _) => Self::Low(1),
            (VoltageRange::High, _) => Self::High(1),
        }
    }

    fn sustained(self) -> bool {
        match self {
            Self::Normal => false,
            Self::Low(count) | Self::High(count) => count >= VOLTAGE_CONFIRMATION_SAMPLES,
        }
    }
}

#[derive(Clone, Copy, Default)]
pub(super) struct EnvironmentHistory {
    hot_cycles: u8,
    voltage_streak: VoltageStreak,
}

pub(super) struct EnvironmentOutcome {
    pub temperature: f64,
    pub voltage: f64,
    pub alarm: i64,
    pub overheated: bool,
    pub voltage_fault: bool,
}

impl EnvironmentHistory {
    pub fn observe(
        self,
        limits: &EnvironmentLimits,
        initial: EnvironmentSample,
        confirmation: Option<EnvironmentSample>,
    ) -> (Self, EnvironmentOutcome) {
        // A confirmation replaces the measurement for this cycle. Non-voltage
        // alarms from either reply always fault; a voltage-only alarm clears
        // only when the confirmation has no alarm and voltage is back in range.
        let evaluated = confirmation.unwrap_or(initial);
        let hot = evaluated.temperature > limits.maximum_temperature;
        let hot_cycles = ((self.hot_cycles << 1) | u8::from(hot)) & TEMPERATURE_WINDOW_MASK;
        let voltage_range = limits.voltage_range(evaluated.voltage);
        let voltage_streak = self.voltage_streak.observe(voltage_range);
        let severe_voltage = voltage_range != VoltageRange::Normal
            && voltage_range == limits.severe_voltage_range(initial.voltage);
        let alarm = if confirmation.is_some()
            && initial.alarm == VOLTAGE_ALARM_BIT
            && evaluated.alarm == 0
            && voltage_range == VoltageRange::Normal
        {
            0
        } else {
            initial.alarm | evaluated.alarm
        };
        (
            Self {
                hot_cycles,
                voltage_streak,
            },
            EnvironmentOutcome {
                temperature: evaluated.temperature,
                voltage: evaluated.voltage,
                alarm,
                overheated: hot && hot_cycles.count_ones() >= TEMPERATURE_CONFIRMATION_CYCLES,
                voltage_fault: severe_voltage || voltage_streak.sustained(),
            },
        )
    }
}
