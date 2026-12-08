//! The serial bus: a register-level view of the servos, with retries and timing.

use std::collections::BTreeMap;
use std::sync::Arc;
use std::sync::mpsc::{self, Receiver, TryRecvError};
use std::time::{Duration, Instant};

use anyhow::{Context, anyhow, bail, ensure};
use hdrhistogram::Histogram;
use rustypot::SerialTransport;
use rustypot::bus::Bus;
use rustypot::servo::feetech::sts3215::DEFINITION;

use crate::telemetry::Reconnection;

/// A read whose reply is lost or corrupted is asked again this many times before
/// the bus counts as failed; one dropped packet should not end a motion.
pub(super) const READ_RETRIES: u32 = 1;
pub(super) const WRITE_RETRIES: u32 = 1;
pub(super) const TORQUE_RETRIES: u32 = 3;

/// The registers of the servos on one bus, by name. A bus that fails cannot be
/// recovered from inside the loop, so failures are opaque errors with context.
pub trait ServoBus {
    /// The live registers of every motor in `ids`, in one transaction.
    ///
    /// # Errors
    /// The bus did not answer after retries.
    fn read_state_block(&mut self, ids: &[u8]) -> anyhow::Result<Vec<StateBlock>>;
    /// # Errors
    /// The bus did not answer after retries, or a motor refused the read.
    fn read(&mut self, ids: &[u8], register: &str) -> anyhow::Result<Vec<i64>>;
    /// # Errors
    /// The bus did not take the write, after retries.
    fn write(&mut self, ids: &[u8], register: &str, values: &[i64]) -> anyhow::Result<()>;
    /// # Errors
    /// A servo did not take the torque change, after retries.
    fn set_torque(&mut self, ids: &[u8], enabled: bool) -> anyhow::Result<()>;
    /// Poll recovery of a lost bus without blocking the control loop.
    fn reconnect(&mut self) -> Reconnection;
}

const STATE_REGISTERS: [&str; 7] = [
    "present_position",
    "present_speed",
    "present_load",
    "present_voltage",
    "present_temperature",
    "async_write_flag",
    "status",
];

/// One motor's live registers, decoded as the servo reports them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StateBlock {
    /// Encoder steps.
    pub position: i64,
    /// PWM duty in tenths of a percent, signed by direction.
    pub load: i64,
    /// Tenths of a volt.
    pub voltage: i64,
    /// Degrees Celsius.
    pub temperature: i64,
    /// Feetech alarm bits.
    pub status: i64,
    /// Error bits returned in the protocol status packet.
    pub packet_status: u8,
}

/// Bus timings and retry counts for choosing a transport timeout.
pub struct BusTiming {
    /// Each answered attempt's round trip, in microseconds.
    pub answered_round_trip_microseconds: Histogram<u64>,
    /// Attempts beyond the first: replies lost, corrupted or late.
    pub retries: u64,
    /// Requests still unanswered after every retry.
    pub failed_requests: u64,
}

impl BusTiming {
    #[allow(
        clippy::expect_used,
        reason = "Fixed positive histogram bounds and three significant digits are valid"
    )]
    fn new() -> Self {
        Self {
            // Up to ten seconds, to three significant digits.
            answered_round_trip_microseconds: Histogram::new_with_bounds(1, 10_000_000, 3)
                .expect("the histogram bounds are valid"),
            retries: 0,
            failed_requests: 0,
        }
    }
}

/// rustypot's own error type; it is not `Send`, so it cannot be an error source.
type RustypotResult<T> = Result<T, Box<dyn std::error::Error>>;

/// How often the port of a lost bus is opened again.
pub(super) const RECONNECT_INTERVAL: Duration = Duration::from_secs(1);

/// A reconnection running on its own thread, so no cycle waits on a port that
/// may take a timeout per silent motor to answer.
struct Attempt {
    started: Instant,
    /// Gone once this attempt's outcome was taken.
    outcome: Option<Receiver<anyhow::Result<Bus>>>,
}

type OpenBus = dyn Fn(&[u8]) -> anyhow::Result<Bus> + Send + Sync;

/// STS3215 register I/O and reconnection over a Rustypot bus.
pub struct FeetechBus {
    label: String,
    motor_ids: Vec<u8>,
    /// None from a reconnection's start until it restores the bus.
    bus: Option<Bus>,
    open_bus: Arc<OpenBus>,
    attempt: Option<Attempt>,
    timing: BusTiming,
}

impl FeetechBus {
    /// Open a bus using caller-provided serial I/O. The factory is called at
    /// startup and again on the recovery thread if the connection is lost.
    ///
    /// # Errors
    /// The transport could not be opened.
    pub fn open_with_transport(
        label: &str,
        motor_ids: &[u8],
        open_transport: impl Fn() -> anyhow::Result<Box<dyn SerialTransport>> + Send + Sync + 'static,
    ) -> anyhow::Result<Self> {
        Self::connect(label, motor_ids, move |ids| {
            Ok(Bus::with_transport(
                open_transport()?,
                motor_definitions(ids),
            ))
        })
    }

    pub(super) fn connect(
        label: &str,
        motor_ids: &[u8],
        open_bus: impl Fn(&[u8]) -> anyhow::Result<Bus> + Send + Sync + 'static,
    ) -> anyhow::Result<Self> {
        let bus = open_bus(motor_ids)?;
        Ok(Self {
            label: label.to_owned(),
            motor_ids: motor_ids.to_vec(),
            bus: Some(bus),
            open_bus: Arc::new(open_bus),
            attempt: None,
            timing: BusTiming::new(),
        })
    }

    #[must_use]
    pub fn timing(&self) -> &BusTiming {
        &self.timing
    }

    pub(super) fn connected_bus(&mut self) -> anyhow::Result<&mut Bus> {
        self.bus
            .as_mut()
            .with_context(|| format!("The Feetech bus {} is disconnected", self.label))
    }

    /// Run one request with retries, timing each answered attempt and counting
    /// the ones that were not.
    fn timed_request<T>(
        bus: &mut Bus,
        timing: &mut BusTiming,
        retries: u32,
        register: &str,
        mut request: impl FnMut(&mut Bus) -> RustypotResult<T>,
    ) -> anyhow::Result<T> {
        let mut attempts = 0_u64;
        let outcome = bus.with_retries(retries, |bus| {
            attempts += 1;
            let sent = Instant::now();
            let answer = request(bus);
            if answer.is_ok() {
                timing.answered_round_trip_microseconds.saturating_record(
                    u64::try_from(sent.elapsed().as_micros()).unwrap_or(u64::MAX),
                );
            }
            answer
        });
        timing.retries += attempts.saturating_sub(1);
        if outcome.is_err() {
            timing.failed_requests += 1;
        }
        outcome.map_err(|failure| {
            crate::telemetry::CommunicationFailure(format!("Feetech bus, {register}: {failure}"))
                .into()
        })
    }
}

impl ServoBus for FeetechBus {
    fn read_state_block(&mut self, ids: &[u8]) -> anyhow::Result<Vec<StateBlock>> {
        let Some(bus) = self.bus.as_mut() else {
            bail!("The Feetech bus {} is disconnected", self.label);
        };
        let replies =
            Self::timed_request(bus, &mut self.timing, READ_RETRIES, "state block", |bus| {
                bus.sync_read_block_with_error(ids, &STATE_REGISTERS)
            })?;
        replies
            .iter()
            .map(|(values, packet_status)| {
                let [position, _, load, voltage, temperature, _, status] = values.as_slice() else {
                    bail!("Unexpected state register count: {}", values.len());
                };
                Ok(StateBlock {
                    position: *position,
                    load: *load,
                    voltage: *voltage,
                    temperature: *temperature,
                    status: *status,
                    packet_status: packet_status.byte(),
                })
            })
            .collect()
    }

    fn read(&mut self, ids: &[u8], register: &str) -> anyhow::Result<Vec<i64>> {
        let Some(bus) = self.bus.as_mut() else {
            bail!("The Feetech bus {} is disconnected", self.label);
        };
        // An STS3215's reply status holds alarms only, never a refusal, so the
        // value is all there is to read.
        Self::timed_request(bus, &mut self.timing, READ_RETRIES, register, |bus| {
            bus.sync_read_register(ids, register)
        })
    }

    fn write(&mut self, ids: &[u8], register: &str, values: &[i64]) -> anyhow::Result<()> {
        let Some(bus) = self.bus.as_mut() else {
            bail!("The Feetech bus {} is disconnected", self.label);
        };
        Self::timed_request(bus, &mut self.timing, WRITE_RETRIES, register, |bus| {
            bus.sync_write_register(ids, register, values)
        })
    }

    fn reconnect(&mut self) -> Reconnection {
        // Release the transport before opening a replacement, including exclusive OS ports.
        self.bus = None;
        if let Some(attempt) = &mut self.attempt
            && let Some(outcome) = &attempt.outcome
        {
            let finished = match outcome.try_recv() {
                Err(TryRecvError::Empty) => return Reconnection::Waiting,
                Ok(finished) => finished,
                Err(TryRecvError::Disconnected) => Err(anyhow!("The reconnection thread ended")),
            };
            attempt.outcome = None;
            return match finished {
                Ok(bus) => {
                    self.bus = Some(bus);
                    self.attempt = None;
                    Reconnection::Restored
                }
                Err(failure) => Reconnection::Failed(failure),
            };
        }
        if self
            .attempt
            .as_ref()
            .is_none_or(|attempt| attempt.started.elapsed() >= RECONNECT_INTERVAL)
        {
            let (sender, receiver) = mpsc::channel();
            let open_bus = Arc::clone(&self.open_bus);
            let label = self.label.clone();
            let motor_ids = self.motor_ids.clone();
            std::thread::spawn(move || {
                let _ = sender.send(open_answering_bus(&label, &motor_ids, open_bus.as_ref()));
            });
            self.attempt = Some(Attempt {
                started: Instant::now(),
                outcome: Some(receiver),
            });
        }
        Reconnection::Waiting
    }

    fn set_torque(&mut self, ids: &[u8], enabled: bool) -> anyhow::Result<()> {
        let failed = self
            .connected_bus()?
            .set_torque(ids, enabled, TORQUE_RETRIES);
        if failed.is_empty() {
            return Ok(());
        }
        let motors: Vec<String> = failed
            .iter()
            .map(|(id, failure)| format!("{id}: {failure}"))
            .collect();
        bail!(
            "Torque {} failed: {}",
            if enabled { "enable" } else { "disable" },
            motors.join(", ")
        )
    }
}

pub(super) fn motor_definitions(
    motor_ids: &[u8],
) -> BTreeMap<u8, rustypot::servo::ServoDefinition> {
    motor_ids.iter().map(|id| (*id, DEFINITION)).collect()
}

fn open_answering_bus(label: &str, motor_ids: &[u8], open_bus: &OpenBus) -> anyhow::Result<Bus> {
    let mut bus = open_bus(motor_ids)?;
    let answers = bus
        .sync_read_register(motor_ids, "torque_enable")
        .map_err(|failure| {
            anyhow!("Feetech bus {label}: motors {motor_ids:?} did not all answer: {failure}")
        })?;
    ensure!(
        answers.len() == motor_ids.len(),
        "Feetech bus {label}: {} of {} motors answered",
        answers.len(),
        motor_ids.len()
    );
    Ok(bus)
}
