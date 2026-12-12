//! Pure policies shared by the TIMER0 adapter and host models.

use openhelmet_protocol::tdma::{TimerKind, WorkKind};

use crate::timing_clock::{ClockError, ClockMapping, PhysicalTime, TimingTime};

pub const TIMER_KINDS: [TimerKind; 3] = [TimerKind::Frame, TimerKind::Slot, TimerKind::Control];
pub const HALF_RANGE_US: i64 = 1i64 << 31;

pub fn timer_index(kind: TimerKind) -> usize {
    match kind {
        TimerKind::Frame => 0,
        TimerKind::Slot => 1,
        TimerKind::Control => 2,
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AlarmRecord {
    pub deadline: i64,
    pub epoch: u64,
}

/// Hardware delays are actual microseconds, not rounded to the core's legacy
/// 100 us correction quantum. A low-word compare must be within half a wrap.
pub fn deadline(now: i64, delay: i64) -> Option<i64> {
    if now < 0 || !(0..HALF_RANGE_US).contains(&delay) {
        return None;
    }
    now.checked_add(delay)
}

/// Signed normalized timing targets share the current physical clock domain.
/// A negative target predates normalized anchor zero and is already due; it is
/// deferred at `now`, never installed as a negative physical deadline. Future
/// legacy-domain targets require a separate conversion before using this API.
pub fn absolute_deadline(now: i64, target: i64) -> Option<i64> {
    if now < 0 {
        return None;
    }
    if target < 0 {
        return Some(now);
    }
    if target <= now || target.checked_sub(now)? < HALF_RANGE_US {
        Some(target)
    } else {
        None
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ArmPlanError {
    InvalidDeadline,
    MappingFault,
}

/// Convert a timing-domain target to a physical alarm deadline. Only a proven
/// due target before the timing anchor may fall back to the fresh physical now.
pub fn mapped_absolute_deadline(
    now: i64,
    target: i64,
    mapping: ClockMapping,
) -> Result<i64, ArmPlanError> {
    let physical_now = u64::try_from(now).map_err(|_| ArmPlanError::InvalidDeadline)?;
    let timing_now = mapping
        .timing_at(PhysicalTime::new(physical_now))
        .map_err(|_| ArmPlanError::MappingFault)?;
    let due = target <= timing_now.value();
    let physical_target = match mapping.physical_not_before(TimingTime::new(target)) {
        Ok(physical) => i64::try_from(physical.value()).map_err(|_| ArmPlanError::MappingFault)?,
        Err(ClockError::TimingBeforeAnchor) if due => now,
        Err(_) => return Err(ArmPlanError::MappingFault),
    };
    if due && physical_target > now {
        return Err(ArmPlanError::InvalidDeadline);
    }
    absolute_deadline(now, physical_target).ok_or(ArmPlanError::InvalidDeadline)
}

pub fn next_epoch(previous: u64) -> Option<u64> {
    previous.checked_add(1)
}

/// Recheck the extended clock after writing the low CC word. Includes delay=0.
pub fn programmed_overdue(record: AlarmRecord, after_programming: i64) -> bool {
    after_programming >= record.deadline
}

pub fn is_current_due(pending: AlarmRecord, armed: Option<AlarmRecord>, now: i64) -> bool {
    classify_expiry(pending, armed, now) == Expiry::Due
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Expiry {
    Stale,
    Early,
    Due,
}

pub fn classify_expiry(pending: AlarmRecord, armed: Option<AlarmRecord>, now: i64) -> Expiry {
    if armed != Some(pending) {
        Expiry::Stale
    } else if now < pending.deadline {
        Expiry::Early
    } else {
        Expiry::Due
    }
}

/// Register/sidecar operations for the shared programming protocol. The hardware
/// adapter holds a critical section throughout; tests supply racing registers.
pub trait CompareRegisters {
    fn mask_interrupt(&mut self);
    fn clear_pending(&mut self);
    fn clear_event(&mut self);
    fn read_event(&mut self) -> u32;
    fn write_compare(&mut self, low: u32);
    fn read_compare(&mut self) -> u32;
    fn read_clock(&mut self) -> Option<i64>;
    fn publish_pending(&mut self, record: AlarmRecord);
    fn enable_interrupt(&mut self);
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Programmed {
    Enabled,
    Pending,
    ClockFault,
}

/// Arm operations in the current normalized physical domain, under one CS.
pub trait AbsoluteArmRegisters: CompareRegisters {
    /// Mask/clear the selected compare, then invalidate its arm and pending record.
    fn reset_arm(&mut self);
    /// Commit one checked global epoch increment; never wrap or reuse an epoch.
    fn allocate_epoch(&mut self) -> Option<u64>;
    /// Install the active record and mark it armed before any publication.
    fn activate_arm(&mut self, record: AlarmRecord);
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ArmResult {
    InvalidDeadline,
    MappingFault,
    EpochExhausted,
    ClockFault,
    Programmed {
        record: AlarmRecord,
        result: Programmed,
    },
}

/// Consume the authoritative absolute target, independently of relative hints.
/// Due alarms are published for thread-mode drain, never invoked synchronously.
pub fn arm_absolute(io: &mut impl AbsoluteArmRegisters, target: i64) -> ArmResult {
    arm_absolute_with(io, target, |now, target| {
        absolute_deadline(now, target).ok_or(ArmPlanError::InvalidDeadline)
    })
}

/// Reset and sample the physical clock before planning, then commit the same
/// physical record and compare protocol used by normalized absolute arms.
pub fn arm_absolute_with(
    io: &mut impl AbsoluteArmRegisters,
    target: i64,
    planner: impl FnOnce(i64, i64) -> Result<i64, ArmPlanError>,
) -> ArmResult {
    io.reset_arm();
    let Some(now) = io.read_clock() else {
        return ArmResult::ClockFault;
    };
    let deadline = match planner(now, target) {
        Ok(deadline) => deadline,
        Err(ArmPlanError::InvalidDeadline) => return ArmResult::InvalidDeadline,
        Err(ArmPlanError::MappingFault) => return ArmResult::MappingFault,
    };
    let Some(epoch) = io.allocate_epoch() else {
        return ArmResult::EpochExhausted;
    };
    let record = AlarmRecord { deadline, epoch };
    io.activate_arm(record);
    // Reset already masked and cleared the old arm; a due target needs no compare.
    let result = if deadline <= now {
        io.publish_pending(record);
        Programmed::Pending
    } else {
        program_compare(io, record)
    };
    if result == Programmed::ClockFault {
        io.reset_arm();
    }
    ArmResult::Programmed { record, result }
}

/// Used for fresh arms AND repair, without allocating/changing an epoch. The
/// second clear removes old-CC latches during replacement. Its following clock
/// read recovers any new-deadline event erased by that clear. Pipeline-delayed
/// old notifications beyond this sequence are handled by Expiry::Early repair.
pub fn program_compare(io: &mut impl CompareRegisters, record: AlarmRecord) -> Programmed {
    io.mask_interrupt();
    io.clear_pending();
    io.clear_event();
    let _ = io.read_event();
    io.write_compare(record.deadline as u32);
    let _ = io.read_compare();
    io.clear_event();
    let _ = io.read_event();
    let Some(after) = io.read_clock() else {
        return Programmed::ClockFault;
    };
    if programmed_overdue(record, after) {
        io.publish_pending(record);
        Programmed::Pending
    } else {
        io.enable_interrupt();
        Programmed::Enabled
    }
}

/// Choose by stored absolute deadline, never by TimerKind priority.
pub fn earliest(records: &[Option<AlarmRecord>; 3]) -> Option<usize> {
    records
        .iter()
        .enumerate()
        .filter_map(|(i, r)| r.map(|r| (i, r.deadline)))
        .min_by_key(|&(_, deadline)| deadline)
        .map(|(i, _)| i)
}

/// Drain at most two snapshots; dispatch-created due alarms can join the second batch.
pub fn drain_pending_alarms<C>(
    context: &mut C,
    mut collect: impl FnMut(&mut C) -> [Option<AlarmRecord>; 3],
    mut dispatch: impl FnMut(&mut C, usize, AlarmRecord),
) {
    for _ in 0..2 {
        let mut records = collect(context);
        if records.iter().all(Option::is_none) {
            break;
        }
        while let Some(index) = earliest(&records) {
            let record = records[index].take().expect("selected alarm");
            dispatch(context, index, record);
        }
    }
}

#[derive(Default)]
pub struct WorkFifo {
    entries: [Option<WorkKind>; 3],
    len: usize,
}

impl WorkFifo {
    pub fn submit(&mut self, kind: WorkKind) -> i32 {
        if self.entries[..self.len].contains(&Some(kind)) {
            return 0;
        }
        if self.len == self.entries.len() {
            return 0;
        }
        self.entries[self.len] = Some(kind);
        self.len += 1;
        1
    }

    /// Removes the queued/running marker before invoking the handler, allowing
    /// that handler to resubmit itself. Metadata remains owned by core Tdma.
    pub fn pop(&mut self) -> Option<WorkKind> {
        let kind = self.entries[0]?;
        self.cancel(kind);
        Some(kind)
    }

    pub fn cancel(&mut self, kind: WorkKind) {
        if let Some(index) = self.entries[..self.len]
            .iter()
            .position(|&k| k == Some(kind))
        {
            for i in index + 1..self.len {
                self.entries[i - 1] = self.entries[i];
            }
            self.len -= 1;
            self.entries[self.len] = None;
        }
    }
}

#[cfg(test)]
mod tests;
