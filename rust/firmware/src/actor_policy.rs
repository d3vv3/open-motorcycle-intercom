//! Policies shared by the live composition and host tests, not protocol algorithms.

use crate::bridge_rpc::Request;
use crate::timing_clock::{ClockError, ClockMapping, PhysicalTime, TimingTime};
use openhelmet_protocol::platform::Effect;
use openhelmet_protocol::protocol_audio::IngressAdmissionGate;
use openhelmet_protocol::protocol_tx::{RadioSendResult, SubmissionDisposition};
use openhelmet_protocol::tdma::{Snapshot, WorkMetadata};

/// A due alarm is serviced at the next phase boundary instead of waiting for the
/// rest of the pass. Command events only enqueue work; finish that work first.
pub fn due_timing_allowed(command_present: bool, alarm_pending: bool) -> bool {
    alarm_pending && !command_present
}

/// Formatting one diagnostic line costs up to about a millisecond of thread-mode
/// CPU that the cooperative executor cannot preempt, so the actor's alarm service
/// waits behind it (capture 010: every slot entry >400 \u00b5s sat in Wait, ~1/s = the
/// publication rate). Start a line only when no alarm is pending and none is due
/// within the formatting budget.
pub const DIAGNOSTIC_FORMAT_BUDGET_US: i64 = 1500;
pub fn diagnostic_format_allowed(alarm_pending: bool, next_alarm_in_us: Option<i64>) -> bool {
    !alarm_pending && next_alarm_in_us.is_none_or(|us| us > DIAGNOSTIC_FORMAT_BUDGET_US)
}

pub fn ingress_boundary_gate(gate: IngressAdmissionGate) -> IngressAdmissionGate {
    IngressAdmissionGate {
        enabled: false,
        ..gate
    }
}

/// Reserve only in the firmware-provided fit value; admission budgets and the
/// portable C-oracle fitter remain unchanged. With 64 us, passive captures 010-012
/// still saw radio budget rejects whose shortfall was 1..=60 us (fit-to-submit
/// software cost exceeded the reserve); 128 us covers that with 2x margin.
pub const AUDIO_FIT_HEADROOM_US: u32 = 128;

pub fn audio_fit_remaining_us(remaining: u32) -> u32 {
    remaining.saturating_sub(AUDIO_FIT_HEADROOM_US)
}

/// Audio fitting uses physical airtime, so measure the current slot against one
/// fresh physical sample and the same ceil-start/floor-END mapping as admission.
/// Invalid/unrepresentable windows fail closed; retain the core's u32 clamp.
pub fn slot_remaining_physical_us(
    snapshot: Snapshot,
    physical_now: i64,
    mapping: ClockMapping,
) -> u32 {
    if !snapshot.running || snapshot.slot_index < 0 || physical_now < 0 {
        return 0;
    }
    let slot = snapshot.slot;
    let Ok(window) = mapping.convert(
        TimingTime::new(slot.start_us),
        TimingTime::new(slot.deadline_us),
    ) else {
        return 0;
    };
    let now = physical_now as u64;
    let deadline = window.deadline().value();
    // Admission rejects deadlines it cannot narrow to i64; never fit more optimistically.
    if now < window.start().value() || i64::try_from(deadline).is_err() {
        return 0;
    }
    deadline.saturating_sub(now).min(u64::from(u32::MAX)) as u32
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TxWindow {
    Slot(WorkMetadata),
    Control(WorkMetadata),
}

impl TxWindow {
    /// `now` uses the supplied snapshot's timing units; capture preserves the
    /// source metadata for later physical deadline admission.
    pub fn capture(snapshot: Snapshot, callback: ActorCallback, now: i64) -> Option<Self> {
        Self::capture_result(snapshot, callback, now).ok()
    }

    pub fn capture_result(
        snapshot: Snapshot,
        callback: ActorCallback,
        now: i64,
    ) -> Result<Self, AdmissionRejection> {
        let (window, frame) = match callback {
            ActorCallback::Slot { slot, frame } if snapshot.slot_index == slot as i8 => {
                (Self::Slot(snapshot.slot), frame)
            }
            ActorCallback::Control { frame } => (Self::Control(snapshot.control), frame),
            _ => return Err(AdmissionRejection::CallbackSlotMismatch),
        };
        let metadata = window.metadata();
        if !snapshot.running {
            return Err(AdmissionRejection::Stopped);
        }
        if snapshot.generation != metadata.generation {
            return Err(AdmissionRejection::GenerationMismatch);
        }
        if snapshot.frame_counter != frame {
            return Err(AdmissionRejection::FrameMismatch);
        }
        if metadata.frame != frame {
            return Err(AdmissionRejection::WorkFrameMismatch);
        }
        if now < metadata.start_us {
            return Err(AdmissionRejection::BeforeTimingStart);
        }
        if now >= metadata.deadline_us {
            return Err(AdmissionRejection::TimingExpired);
        }
        Ok(window)
    }

    pub(crate) fn metadata(self) -> WorkMetadata {
        match self {
            Self::Slot(m) | Self::Control(m) => m,
        }
    }

    /// Original numeric admission: `now` and metadata are normalized physical us.
    /// Preserve its numeric behavior, including windows starting before zero.
    pub fn deadline(self, snapshot: Snapshot, now: i64, packet_len: usize) -> Option<u64> {
        self.evaluate(snapshot, now, packet_len).result.ok()
    }

    fn recapture(self, snapshot: Snapshot, now: i64) -> Result<(), AdmissionRejection> {
        let callback = match self {
            Self::Slot(m) => ActorCallback::Slot {
                slot: snapshot.slot_index as u8,
                frame: m.frame,
            },
            Self::Control(m) => ActorCallback::Control { frame: m.frame },
        };
        if Self::capture_result(snapshot, callback, now)? != self {
            return Err(AdmissionRejection::WindowMetadataChanged);
        }
        Ok(())
    }

    pub fn evaluate(self, snapshot: Snapshot, now: i64, packet_len: usize) -> AdmissionEvaluation {
        let mut evaluation = AdmissionEvaluation::new();
        evaluation.timing_now = Some(now);
        evaluation.result = (|| {
            self.recapture(snapshot, now)?;
            // Numeric history can have a negative start; no unsigned witness is invented.
            evaluation.physical_window_start = u64::try_from(self.metadata().start_us)
                .ok()
                .map(PhysicalTime::new);
            evaluation.physical_window_deadline = u64::try_from(self.metadata().deadline_us)
                .ok()
                .map(PhysicalTime::new);
            evaluate_budget(
                now,
                self.metadata().deadline_us,
                packet_len,
                &mut evaluation,
            )
        })();
        evaluation
    }

    pub fn deadline_for_clock(
        self,
        snapshot: Snapshot,
        physical_now: i64,
        packet_len: usize,
        mapping: ClockMapping,
    ) -> Option<u64> {
        self.evaluate_for_clock(snapshot, physical_now, packet_len, mapping)
            .result
            .ok()
    }

    pub fn evaluate_for_clock(
        self,
        snapshot: Snapshot,
        physical_now: i64,
        packet_len: usize,
        mapping: ClockMapping,
    ) -> AdmissionEvaluation {
        match u64::try_from(physical_now) {
            Ok(now) => {
                self.evaluate_with_mapping(snapshot, PhysicalTime::new(now), packet_len, mapping)
            }
            Err(_) => AdmissionEvaluation {
                result: Err(AdmissionRejection::NegativePhysicalClock),
                ..AdmissionEvaluation::new()
            },
        }
    }

    /// Mapped admission. Metadata stays in timing units; the
    /// airtime budget and returned radio deadline use physical microseconds.
    /// Windows before the mapping anchor are rejected, not reinterpreted as
    /// belonging to the current mapping. This API manages no clock lifecycle.
    pub fn deadline_with_mapping(
        self,
        snapshot: Snapshot,
        physical_now: PhysicalTime,
        packet_len: usize,
        mapping: ClockMapping,
    ) -> Option<u64> {
        self.evaluate_with_mapping(snapshot, physical_now, packet_len, mapping)
            .result
            .ok()
    }

    pub fn evaluate_with_mapping(
        self,
        snapshot: Snapshot,
        physical_now: PhysicalTime,
        packet_len: usize,
        mapping: ClockMapping,
    ) -> AdmissionEvaluation {
        let mut evaluation = AdmissionEvaluation::new();
        evaluation.result = (|| {
            let timing_now = mapping
                .timing_at(physical_now)
                .map_err(|error| AdmissionRejection::Conversion {
                    stage: ConversionStage::TimingNow,
                    error,
                })?
                .value();
            evaluation.timing_now = Some(timing_now);
            self.recapture(snapshot, timing_now)?;
            let metadata = self.metadata();
            let physical_window = mapping
                .convert(
                    TimingTime::new(metadata.start_us),
                    TimingTime::new(metadata.deadline_us),
                )
                .map_err(|error| AdmissionRejection::Conversion {
                    stage: ConversionStage::Window,
                    error,
                })?;
            evaluation.physical_window_start = Some(physical_window.start());
            evaluation.physical_window_deadline = Some(physical_window.deadline());
            if physical_now.value() < physical_window.start().value() {
                return Err(AdmissionRejection::BeforePhysicalStart);
            }
            if physical_now.value() >= physical_window.deadline().value() {
                return Err(AdmissionRejection::PhysicalExpired);
            }
            let now = i64::try_from(physical_now.value())
                .map_err(|_| AdmissionRejection::PhysicalNowNarrowing)?;
            let until = i64::try_from(physical_window.deadline().value())
                .map_err(|_| AdmissionRejection::PhysicalDeadlineNarrowing)?;
            evaluate_budget(now, until, packet_len, &mut evaluation)
        })();
        evaluation
    }
}

/// Source 2 Mbps budget includes ramp and the 100 us margin (also covers the
/// guard's 20 us latest-CPU-launch lead). Not physical timing qualification.
pub fn bounded_air_deadline(now: i64, until: i64, packet_len: usize) -> Option<u64> {
    evaluate_budget(now, until, packet_len, &mut AdmissionEvaluation::new()).ok()
}

/// Only the pre-driver airtime check can establish that no send was submitted.
pub fn bounded_air_deadline_classified(
    now: i64,
    until: i64,
    packet_len: usize,
) -> Result<u64, RadioSendResult> {
    bounded_air_deadline(now, until, packet_len).ok_or(RadioSendResult {
        code: -11,
        disposition: SubmissionDisposition::NotSubmitted,
    })
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ConversionStage {
    TimingNow,
    Window,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AdmissionRejection {
    CallbackSlotMismatch,
    Stopped,
    GenerationMismatch,
    FrameMismatch,
    WorkFrameMismatch,
    BeforeTimingStart,
    TimingExpired,
    WindowMetadataChanged,
    NegativePhysicalClock,
    Conversion {
        stage: ConversionStage,
        error: ClockError,
    },
    BeforePhysicalStart,
    PhysicalExpired,
    PhysicalNowNarrowing,
    PhysicalDeadlineNarrowing,
    PacketLengthConversion,
    BudgetArithmetic,
    NegativeBudgetClock,
    BudgetEndOverflow,
    BudgetTooShort,
    DeadlineCapOverflow,
    FinalDeadlineConversion,
}

impl AdmissionRejection {
    /// Stable bounded counter indices; conversion reserves seven errors per stage.
    pub const COUNT: usize = 34;

    pub const fn index(self) -> usize {
        match self {
            Self::CallbackSlotMismatch => 0,
            Self::Stopped => 1,
            Self::GenerationMismatch => 2,
            Self::FrameMismatch => 3,
            Self::WorkFrameMismatch => 4,
            Self::BeforeTimingStart => 5,
            Self::TimingExpired => 6,
            Self::WindowMetadataChanged => 7,
            Self::NegativePhysicalClock => 8,
            Self::Conversion { stage, error } => {
                let stage = match stage {
                    ConversionStage::TimingNow => 0,
                    ConversionStage::Window => 1,
                };
                let error = match error {
                    ClockError::PhysicalBeforeAnchor => 0,
                    ClockError::TimingBeforeAnchor => 1,
                    ClockError::TimingOverflow => 2,
                    ClockError::PhysicalOverflow => 3,
                    ClockError::CheckedArithmeticOverflow => 4,
                    ClockError::InvalidWindow => 5,
                    ClockError::RoundedEmptyWindow => 6,
                };
                9 + stage * 7 + error
            }
            Self::BeforePhysicalStart => 23,
            Self::PhysicalExpired => 24,
            Self::PhysicalNowNarrowing => 25,
            Self::PhysicalDeadlineNarrowing => 26,
            Self::PacketLengthConversion => 27,
            Self::BudgetArithmetic => 28,
            Self::NegativeBudgetClock => 29,
            Self::BudgetEndOverflow => 30,
            Self::BudgetTooShort => 31,
            Self::DeadlineCapOverflow => 32,
            Self::FinalDeadlineConversion => 33,
        }
    }
}

impl core::fmt::Display for AdmissionRejection {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        core::fmt::Debug::fmt(self, f)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AdmissionEvaluation {
    pub result: Result<u64, AdmissionRejection>,
    pub timing_now: Option<i64>,
    pub physical_window_start: Option<PhysicalTime>,
    pub physical_window_deadline: Option<PhysicalTime>,
    pub budget_us: Option<i64>,
}

impl AdmissionEvaluation {
    fn new() -> Self {
        Self {
            result: Err(AdmissionRejection::Stopped),
            timing_now: None,
            physical_window_start: None,
            physical_window_deadline: None,
            budget_us: None,
        }
    }
}

fn evaluate_budget(
    now: i64,
    until: i64,
    packet_len: usize,
    evaluation: &mut AdmissionEvaluation,
) -> Result<u64, AdmissionRejection> {
    use AdmissionRejection::*;
    let len = i64::try_from(packet_len).map_err(|_| PacketLengthConversion)?;
    let budget = 129i64
        .checked_add(
            4i64.checked_mul(len.checked_add(11).ok_or(BudgetArithmetic)?)
                .ok_or(BudgetArithmetic)?,
        )
        .ok_or(BudgetArithmetic)?
        .checked_add(100)
        .ok_or(BudgetArithmetic)?;
    evaluation.budget_us = Some(budget);
    if now < 0 {
        return Err(NegativeBudgetClock);
    }
    if now.checked_add(budget).ok_or(BudgetEndOverflow)? > until {
        return Err(BudgetTooShort);
    }
    u64::try_from(until.min(now.checked_add(1450).ok_or(DeadlineCapOverflow)?))
        .map_err(|_| FinalDeadlineConversion)
}

pub fn runtime_output(effect: Effect) -> Option<Result<Request, i32>> {
    Some(match effect {
        Effect::Status(status) => Ok(Request::Status(status)),
        Effect::Ack { command, result } => Ok(Request::Ack {
            command: command.kind as u8,
            generation: command.generation,
            result,
        }),
        Effect::DiscardBridgeAudio => Ok(Request::DiscardAudio),
        Effect::BridgeDelivery(enabled) => Ok(Request::Delivery(enabled)),
        Effect::MeshStopped => Request::event(4, &[]),
        Effect::SyncLost => Request::event(5, &[]),
        _ => return None,
    })
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ActorCallback {
    Slot { slot: u8, frame: u32 },
    Control { frame: u32 },
}

#[derive(Default)]
pub struct CallbackBuffer {
    entries: [Option<ActorCallback>; 3],
}

impl CallbackBuffer {
    pub fn push(&mut self, callback: ActorCallback) {
        let entry = self
            .entries
            .iter_mut()
            .find(|entry| entry.is_none())
            .expect("checked TDMA callback buffer overflow");
        *entry = Some(callback);
    }
    pub fn take(&mut self) -> [Option<ActorCallback>; 3] {
        core::mem::take(&mut self.entries)
    }
}

#[cfg(test)]
pub fn status_tx(
    input: &[u8; openhelmet_protocol::bridge::TRANSFER_SIZE],
    capable: bool,
) -> [u8; openhelmet_protocol::bridge::TRANSFER_SIZE] {
    if capable {
        *input
    } else {
        crate::unsupported_status_tx(input)
    }
}

#[derive(Default)]
pub struct Capability {
    strict_initialized: bool,
    external_ingress: bool,
    gate_published: bool,
}

impl Capability {
    pub fn snapshot(&self) -> (bool, bool, bool) {
        (
            self.strict_initialized,
            self.external_ingress,
            self.gate_published,
        )
    }
    pub fn strict_initialized(&mut self) {
        self.strict_initialized = true;
    }
    pub fn external_ingress(&mut self) {
        self.external_ingress = true;
    }
    pub fn gate_published(&mut self) {
        self.gate_published = true;
    }
    pub fn ready(&self) -> bool {
        self.strict_initialized && self.external_ingress && self.gate_published
    }
}

#[derive(Default)]
pub struct RfLifecycle {
    floor: u64,
    channel: u8,
    receiving: bool,
}

impl RfLifecycle {
    pub fn snapshot(&self) -> (bool, u64, u8) {
        (self.receiving, self.floor, self.channel)
    }
    /// Explicit stop/config invalidates all sessions observed so far. TX role
    /// restoration never calls this: queued pre-TX packets remain admissible.
    pub fn stop_or_configure(&mut self, last_epoch: u64, channel: u8) {
        self.floor = last_epoch.checked_add(1).expect("RF epoch exhausted");
        self.channel = channel;
        self.receiving = false;
    }
    pub fn started(&mut self, epoch: u64) {
        self.floor = self.floor.max(epoch);
        self.receiving = true;
    }
    pub fn accepts(&self, len: usize, channel: u8, epoch: u64, stamp: Option<i64>) -> bool {
        self.receiving
            && len <= 209
            && channel == self.channel
            && epoch >= self.floor
            && stamp.is_some()
    }
}

/// Counts terminal observations only; reservation is not physical completion.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct TxCounters {
    pub attempted: u32,
    pub physical_complete: u32,
    pub deadline: u32,
    pub fault: u32,
}

#[derive(Clone, Copy)]
pub enum TxTerminal {
    PhysicalComplete,
    Deadline,
    Pending,
    Fault,
}

impl TxCounters {
    /// Called only after awaiting an accepted ticket, including fault reports.
    pub fn record_send_result(&mut self, terminal: TxTerminal, code: i32) -> RadioSendResult {
        self.record(terminal);
        RadioSendResult {
            code,
            disposition: SubmissionDisposition::Accepted,
        }
    }

    pub fn record(&mut self, terminal: TxTerminal) {
        self.attempted = self.attempted.wrapping_add(1);
        let counter = match terminal {
            TxTerminal::PhysicalComplete => &mut self.physical_complete,
            TxTerminal::Deadline => &mut self.deadline,
            TxTerminal::Pending | TxTerminal::Fault => &mut self.fault,
        };
        *counter = counter.wrapping_add(1);
    }
}

#[cfg(test)]
#[path = "fixtures/tx_window_pre_diagnostic.rs"]
mod pre_diagnostic;

#[cfg(test)]
mod tests;
