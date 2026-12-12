//! Exclusive NoAck role owner with cancellation-safe tickets and consuming wait.
//! Async wait uses deferred IRQ notification and a nominal software timer fallback,
//! not a hard RF cutoff. Callers supply an independent monotonic microsecond clock.

use core::cell::UnsafeCell;
use core::future::{Future, poll_fn};
use core::marker::PhantomData;
use core::pin::pin;
use core::task::{Poll, Waker};

use cortex_m::peripheral::scb::VectActive;
use embassy_sync::waitqueue::AtomicWaker;

use crate::addresses::EsbAddresses;
use crate::config::{Channel, EsbConfig};
use crate::error::Error;
use crate::isr::{DriverParts, EsbPrx, EsbPtx, IrqMask, ReceivedPacket, unpend_irqs};
use crate::payload::PacketPool;
use crate::radio::StopOutcome;
use crate::rx_metadata::{ReceiveControl, RxEpoch, SharedReceiverContext};
use crate::state_machine::ExclusiveSendError;

/// Caller-serviced send window in monotonic microseconds.
pub const SEND_DEADLINE_US: u64 = 1450;

/// Opaque generation. Values never wrap or get reused by an owner.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OperationEpoch(u64);

impl OperationEpoch {
    /// Diagnostic identity; does not construct or authorize a ticket.
    pub const fn value(self) -> u64 {
        self.0
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DeadlineGuardError {
    Unavailable,
    Expired,
    HardwareFault,
}

/// How the prepared exclusive NoAck transmission is launched.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TxLaunch {
    Cpu,
    Scheduled,
}

/// Optional static deadline resource owner, not an arbitrary safe callback.
///
/// # Safety
/// Implementors must uniquely own their timer/PPI capabilities, bound to the
/// SAME unique RADIO consumed by this facade, initially disarmed at attachment.
/// Only the bound RADIO TXEN and DISABLE tasks may be written through owned
/// hardware PPI; raw task endpoints must remain private to the guard.
/// The monotonic microsecond domain must match begin's `now_us`.
/// State must be single-core ISR-safe using critical sections/atomics (`Sync`).
/// EVERY hook, including arm/disarm before activation, must NEVER synchronously
/// reenter Esb, drivers, Runtime, TDMA, borrowed actor state, or task polling.
/// Access only independent clock/resource state. No NMI/fault access is allowed.
/// Arm must reject unavailable, already-expired or faulty resources. Disarm
/// must be idempotent and synchronously disable the autonomous route before
/// returning (including after failed arm), before claim release/RX; it must preserve matching expiry
/// until the next arm; no hook other than arm may enable launch gating. Expired must
/// report only the requested epoch, and must
/// include latched compare expiry even if its IRQ has not yet run. On interrupt
/// may update expiry and pend RADIO/deferred work, never synchronously service
/// owner/actor state. IRQ setup belongs to the provider, not Esb activation.
/// Launch is called only after the DMA claim, TxNoAck state, register preparation
/// and release fence/barrier. Scheduled MUST arrange TXEN through owned hardware
/// PPI, never CPU fallback, and MUST NEVER re-enable gating after cutoff (in
/// particular, launch must not enable a group disabled by the deadline). An Err
/// must synchronously disable every pending launch route before returning;
/// the facade additionally disarms before stopping hardware and releasing claims.
/// Each successful arm establishes an autonomous current-TX cutoff effective no
/// later than the requested monotonic deadline, maintained until completion
/// disarm. Every reached matching expiry must be observable and preserved,
/// including expiry racing completion disarm or restoration. This is an unsafe
/// provider obligation, not hardware qualification supplied by this facade.
pub unsafe trait TxDeadlineGuard: Sync {
    fn arm(&self, epoch: OperationEpoch, deadline_us: u64) -> Result<(), DeadlineGuardError>;
    fn launch(&self, _epoch: OperationEpoch) -> Result<TxLaunch, DeadlineGuardError> {
        Ok(TxLaunch::Cpu)
    }
    fn disarm(&self);
    fn expired(&self, epoch: OperationEpoch) -> bool;
    fn on_interrupt(&self);
}

fn guard_fault(error: DeadlineGuardError) -> TxFault {
    match error {
        DeadlineGuardError::Expired => TxFault::Deadline,
        DeadlineGuardError::Unavailable | DeadlineGuardError::HardwareFault => {
            TxFault::DeadlineGuardFault
        }
    }
}

/// Private witness: only a successful actual arm and explicit opt-in set it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct GuardArm(bool);

/// Shared production orchestration; the launch closure is never run on failure.
fn arm_before_launch<R>(
    provider: Option<&dyn TxDeadlineGuard>,
    epoch: OperationEpoch,
    deadline_us: u64,
    launch: impl FnOnce(GuardArm) -> R,
) -> Result<R, TxFault> {
    let armed = if let Some(provider) = provider {
        provider.arm(epoch, deadline_us).map_err(guard_fault)?;
        GuardArm(true)
    } else {
        GuardArm(false)
    };
    Ok(launch(armed))
}

fn disarm_before_restore<R>(
    provider: Option<&dyn TxDeadlineGuard>,
    restore: impl FnOnce() -> R,
) -> R {
    if let Some(provider) = provider {
        provider.disarm();
    }
    restore()
}

fn restore_current<R>(
    current: bool,
    provider: Option<&dyn TxDeadlineGuard>,
    restore: impl FnOnce() -> R,
) -> Option<R> {
    current.then(|| disarm_before_restore(provider, restore))
}

fn guard_expired(provider: Option<&dyn TxDeadlineGuard>, epoch: OperationEpoch) -> bool {
    provider.is_some_and(|guard| guard.expired(epoch))
}

fn disarm_completion(provider: Option<&dyn TxDeadlineGuard>, epoch: OperationEpoch) -> bool {
    disarm_before_restore(provider, || guard_expired(provider, epoch))
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TxFault {
    /// This call was rejected without accessing state. Not a terminal TX fault.
    WrongContext,
    /// A receive control call cannot alter an in-flight send.
    Busy,
    /// IRQ activation must precede a receive start request.
    NotReady,
    TimedOut,
    /// Matching provider expiry, including END latched before late service.
    Deadline,
    DeadlineGuardFault,
    Cancelled,
    PowerCycled,
    ClockRegressed,
    ReceiverUnavailable,
    StaleEpoch,
    /// Receive-session counter exhausted; this owner cannot start RX again.
    RxEpochOverflow,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TxOutcome {
    Pending,
    /// Current-TX END and DISABLED were observed, stop did not reset RADIO, and
    /// the PRX role was restored. RX may remain explicitly stopped.
    PhysicalComplete,
    Fault(TxFault),
}

/// Terminal arbitration after restoration and the existing matching expiry queries.
fn finalize_after_restore(
    proposed: TxOutcome,
    restoration_fault: Option<TxFault>,
    matching_expiry: bool,
) -> TxOutcome {
    if matching_expiry || proposed == TxOutcome::Fault(TxFault::Deadline) {
        TxOutcome::Fault(TxFault::Deadline)
    } else if let Some(fault) = restoration_fault {
        TxOutcome::Fault(fault)
    } else {
        proposed
    }
}

/// Where the existing current-TX END + DISABLED completion predicate was observed.
/// This is not a timestamp or proof of success before an RF deadline.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TxCompletionOrigin {
    RadioIrq,
    TaskService,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TxReport {
    pub epoch: OperationEpoch,
    pub outcome: TxOutcome,
}

/// Pure context policy: the access closure cannot run in any exception class.
fn with_thread_context<R>(active: VectActive, access: impl FnOnce() -> R) -> Result<R, TxFault> {
    match active {
        VectActive::ThreadMode => Ok(access()),
        _ => Err(TxFault::WrongContext),
    }
}

/// Keep the architectural MMIO query separate from the host-testable policy.
fn task_access<R>(access: impl FnOnce() -> R) -> Result<R, TxFault> {
    with_thread_context(cortex_m::peripheral::SCB::vect_active(), access)
}

fn ticket_finished(outcome: TxOutcome) -> bool {
    !matches!(
        outcome,
        TxOutcome::Pending | TxOutcome::Fault(TxFault::WrongContext)
    )
}

/// Private adapter boundary: no endpoint method may retain an inner state loan.
trait WaitEndpoint {
    fn epoch(&self) -> OperationEpoch;
    fn check_context(&self) -> Result<(), TxFault>;
    fn register(&self, waker: &Waker);
    fn poll(&mut self, now_us: u64) -> TxReport;
}

fn wait_step(
    endpoint: &mut impl WaitEndpoint,
    now_us: &mut impl FnMut() -> u64,
    waker: &Waker,
) -> Option<TxReport> {
    let report = match endpoint.check_context() {
        Ok(()) => {
            // RawWaker clone/drop and the clock run outside any Inner/IrqMask loan.
            // Register first: an interrupt between registration and poll is not lost.
            endpoint.register(waker);
            let now = now_us();
            endpoint.poll(now)
        }
        Err(fault) => TxReport {
            epoch: endpoint.epoch(),
            outcome: TxOutcome::Fault(fault),
        },
    };
    (report.outcome != TxOutcome::Pending).then_some(report)
}

/// Production wait protocol, also exercised by software-only endpoints/timers.
/// Owning the endpoint preserves the real ticket's cancellation Drop across await.
async fn wait_with<E: WaitEndpoint, F: Future<Output = ()>>(
    mut endpoint: E,
    mut now_us: impl FnMut() -> u64,
    mut fallback: impl FnMut() -> F,
) -> TxReport {
    if let Some(report) =
        poll_fn(|cx| Poll::Ready(wait_step(&mut endpoint, &mut now_us, cx.waker()))).await
    {
        return report;
    }
    loop {
        // Construct only after a gated Pending; never call the timer in IRQ context.
        let mut timer = pin!(fallback());
        let report = poll_fn(|cx| {
            if let Some(report) = wait_step(&mut endpoint, &mut now_us, cx.waker()) {
                return Poll::Ready(Some(report));
            }
            if timer.as_mut().poll(cx).is_ready() {
                // Resample the independent clock, then replace an exhausted timer
                // if still pending. Never sleep on a Ready timer or spin on it.
                return Poll::Ready(wait_step(&mut endpoint, &mut now_us, cx.waker()));
            }
            Poll::Pending
        })
        .await;
        if let Some(report) = report {
            return report;
        }
    }
}

struct Flight {
    epoch: OperationEpoch,
    deadline_us: u64,
    signal: Option<StopOutcome>,
    completion: Option<TxCompletionOrigin>,
    guard_expired: bool,
    guarded_completion_retention: bool,
}

impl Flight {
    fn query_expiry(&mut self, provider: Option<&dyn TxDeadlineGuard>) -> bool {
        let expired = guard_expired(provider, self.epoch);
        self.guard_expired |= expired;
        expired
    }
}

/// The hook alone supplies completion evidence; a stop result does not.
fn observe_tx_event(
    flight: &mut Flight,
    provider: Option<&dyn TxDeadlineGuard>,
    origin: TxCompletionOrigin,
    event: impl FnOnce(&mut dyn FnMut()) -> Option<StopOutcome>,
) -> Option<StopOutcome> {
    let mut expired = guard_expired(provider, flight.epoch);
    let mut completed = false;
    let stop = event(&mut || {
        expired |= disarm_completion(provider, flight.epoch);
        completed = true;
    });
    flight.guard_expired |= expired;
    if completed {
        flight.completion.get_or_insert(origin);
    }
    stop
}

/// Pure policy, shared by production transitions and host-only tests.
struct Control {
    sequence: u64,
    clock_us: u64,
    active: Option<Flight>,
    last: Option<TxReport>,
}

impl Control {
    fn new() -> Self {
        Self {
            sequence: 0,
            clock_us: 0,
            active: None,
            last: None,
        }
    }

    fn can_begin(&self, now_us: u64) -> Result<(), Error> {
        if self.active.is_some() {
            return Err(Error::Busy);
        }
        if now_us < self.clock_us || now_us.checked_add(SEND_DEADLINE_US).is_none() {
            return Err(Error::InvalidParam);
        }
        if self.sequence == u64::MAX {
            return Err(Error::NotReady);
        }
        Ok(())
    }

    #[cfg(test)]
    fn begin(&mut self, now_us: u64) -> OperationEpoch {
        self.begin_until(now_us, now_us + SEND_DEADLINE_US)
    }

    fn can_begin_until(&self, now_us: u64, until_us: u64) -> Result<(), Error> {
        self.can_begin(now_us)?;
        if until_us <= now_us || until_us > now_us + SEND_DEADLINE_US {
            return Err(Error::InvalidParam);
        }
        Ok(())
    }

    fn begin_until(&mut self, now_us: u64, until_us: u64) -> OperationEpoch {
        // Caller checked under the same exclusive guard, before moving owners.
        assert!(self.can_begin_until(now_us, until_us).is_ok());
        self.sequence += 1;
        self.clock_us = now_us;
        let epoch = OperationEpoch(self.sequence);
        self.active = Some(Flight {
            epoch,
            deadline_us: until_us,
            signal: None,
            completion: None,
            guard_expired: false,
            guarded_completion_retention: false,
        });
        epoch
    }

    fn matches(&self, epoch: OperationEpoch) -> bool {
        self.active
            .as_ref()
            .is_some_and(|flight| flight.epoch == epoch)
    }

    fn signal(&mut self, epoch: OperationEpoch, stop: StopOutcome) {
        if let Some(flight) = self.active.as_mut().filter(|flight| flight.epoch == epoch) {
            // A later normal event cannot erase a reset fault.
            if flight.signal != Some(StopOutcome::PowerCycled) {
                flight.signal = Some(stop);
            }
        }
    }

    fn evaluate(&mut self, now_us: u64) -> TxOutcome {
        let regressed = now_us < self.clock_us;
        self.clock_us = self.clock_us.max(now_us);
        let Some(flight) = &self.active else {
            return TxOutcome::Pending;
        };
        if flight.guard_expired {
            return TxOutcome::Fault(TxFault::Deadline);
        }
        if flight.signal == Some(StopOutcome::PowerCycled) {
            return TxOutcome::Fault(TxFault::PowerCycled);
        }
        if regressed {
            return TxOutcome::Fault(TxFault::ClockRegressed);
        }
        // Explicitly armed provider contract can retain current normal completion
        // across late service. Diagnostics and completion origin do not authorize it.
        if flight.signal == Some(StopOutcome::Normal)
            && flight.completion.is_some()
            && flight.guarded_completion_retention
        {
            return TxOutcome::PhysicalComplete;
        }
        // Strict default: late service remains a timeout.
        if now_us >= flight.deadline_us {
            return TxOutcome::Fault(TxFault::TimedOut);
        }
        if flight.signal == Some(StopOutcome::Normal) {
            TxOutcome::PhysicalComplete
        } else {
            TxOutcome::Pending
        }
    }

    fn finish(&mut self, outcome: TxOutcome) -> TxReport {
        assert!(outcome != TxOutcome::Pending);
        let flight = self.active.take().expect("finish requires an operation");
        let report = TxReport {
            epoch: flight.epoch,
            outcome,
        };
        self.last = Some(report);
        report
    }

    fn outcome(&self, epoch: OperationEpoch) -> TxOutcome {
        self.report(epoch).outcome
    }

    fn report(&self, epoch: OperationEpoch) -> TxReport {
        if self
            .active
            .as_ref()
            .is_some_and(|flight| flight.epoch == epoch)
        {
            return TxReport {
                epoch,
                outcome: TxOutcome::Pending,
            };
        }
        match self.last {
            Some(report) if report.epoch == epoch => report,
            _ => TxReport {
                epoch,
                outcome: TxOutcome::Fault(TxFault::StaleEpoch),
            },
        }
    }
}

enum Role<const N: usize, const SIZE: usize> {
    Prx(EsbPrx<N, SIZE>),
    Ptx(EsbPtx<N, SIZE>),
}

struct Inner<const N: usize, const SIZE: usize> {
    // None exists only during a masked, synchronous, consuming conversion.
    role: Option<Role<N, SIZE>>,
    config: EsbConfig,
    addresses: EsbAddresses,
    next_pid: u8,
    activated: bool,
    receive_control: ReceiveControl,
    control: Control,
    last_fault: Option<TxFault>,
    receiver: SharedReceiverContext,
    deadline: Option<&'static dyn TxDeadlineGuard>,
}

impl<const N: usize, const SIZE: usize> Inner<N, SIZE> {
    fn recv_start(&mut self) -> Result<RxEpoch, TxFault> {
        let role = &mut self.role;
        let deadline = self.deadline;
        let result = self.receive_control.start(
            &mut self.receiver,
            self.config.channel,
            self.activated,
            self.control.active.is_some(),
            |context| {
                let Some(Role::Prx(driver)) = role.as_mut() else {
                    return Err(TxFault::NotReady);
                };
                if driver.take_stop_fault() {
                    return Err(TxFault::PowerCycled);
                }
                if driver.receiver_idle() {
                    disarm_before_restore(deadline, || {
                        driver.set_rx_metadata_context(context);
                        driver
                            .start_exclusive_rx()
                            .map_err(|_| TxFault::ReceiverUnavailable)
                    })?;
                }
                Ok(())
            },
        );
        let result = if result == Err(TxFault::PowerCycled) {
            // A faulted ISR receiver needs register reconstruction, not merely
            // an idle starvation retry. Preserve the fault even if rearm succeeds.
            Err(self.restore_prx(false).unwrap_or(TxFault::PowerCycled))
        } else {
            result
        };
        if let Err(fault) = result
            && !matches!(fault, TxFault::Busy | TxFault::NotReady)
        {
            self.last_fault = Some(fault);
        }
        result
    }

    fn recv_stop(&mut self) -> Result<(), TxFault> {
        let role = &mut self.role;
        let deadline = self.deadline;
        let result = self
            .receive_control
            .stop(self.control.active.is_some(), || {
                let stop = disarm_before_restore(deadline, || {
                    match role.as_mut().expect("owner must be published") {
                        Role::Prx(driver) => driver.quiesce(),
                        Role::Ptx(driver) => driver.quiesce(),
                    }
                });
                if stop == StopOutcome::PowerCycled {
                    Err(TxFault::PowerCycled)
                } else {
                    Ok(())
                }
            });
        if result == Err(TxFault::PowerCycled) {
            // Stop reset the RADIO configuration. Reconstruct a quiescent PRX
            // while desire is false so a later explicit start is safe.
            let _ = self.restore_prx(false);
        }
        if let Err(fault) = result
            && fault != TxFault::Busy
        {
            self.last_fault = Some(fault);
        }
        result
    }

    fn quiesce(&mut self) -> StopOutcome {
        match self.role.as_mut().expect("owner must be published") {
            Role::Prx(driver) => driver.quiesce(),
            Role::Ptx(driver) => driver.quiesce(),
        }
    }

    /// Only called after quiesce with RADIO + PRIMASK masked. These
    /// consuming helpers enforce Idle/no DMA indices and move the real owners;
    /// the temporary empty role is never visible to an IRQ or an await point.
    fn take_parts(&mut self) -> DriverParts<N, SIZE> {
        match self.role.take().expect("owner must be published") {
            Role::Prx(driver) => driver.into_parts(),
            Role::Ptx(driver) => {
                let (parts, next_pid) = driver.into_parts();
                self.next_pid = next_pid;
                parts
            }
        }
    }

    fn restore_prx(&mut self, reset_duplicates: bool) -> Option<TxFault> {
        disarm_before_restore(self.deadline, || {
            self.restore_prx_disarmed(reset_duplicates)
        })
    }

    fn restore_prx_disarmed(&mut self, reset_duplicates: bool) -> Option<TxFault> {
        let stop = self.quiesce();
        // Dormant config spends no epoch; active RX exhaustion fails before
        // consuming/reconstructing owners or starting another receiver.
        let context = match self.receive_control.prepare_session(
            &mut self.receiver,
            self.config.channel,
            self.activated,
        ) {
            Ok(context) => context,
            Err(fault) => {
                self.last_fault = Some(fault);
                return Some(fault);
            }
        };
        let mut parts = self.take_parts();
        parts.prepare(&self.config, &self.addresses, reset_duplicates);
        self.role = Some(Role::Prx(EsbPrx::from_parts(parts, &self.addresses)));
        let Role::Prx(driver) = self.role.as_mut().expect("PRX was published") else {
            unreachable!()
        };
        driver.set_rx_metadata_context(context);
        let started = if self.receive_control.wanted(self.activated) {
            driver.start_exclusive_rx()
        } else {
            Ok(())
        };
        if stop == StopOutcome::PowerCycled {
            Some(TxFault::PowerCycled)
        } else if started.is_err() {
            Some(TxFault::ReceiverUnavailable)
        } else {
            None
        }
    }

    fn poll_tx_event(&mut self, origin: TxCompletionOrigin) {
        if let (Some(Role::Ptx(driver)), Some(flight)) =
            (self.role.as_mut(), self.control.active.as_mut())
        {
            let epoch = flight.epoch;
            let stop = observe_tx_event(flight, self.deadline, origin, |before_completion| {
                driver.exclusive_radio_event_with_completion(before_completion)
            });
            if let Some(stop) = stop {
                self.control.signal(epoch, stop);
            }
        }
    }

    fn service(&mut self, now_us: u64) -> Option<TxReport> {
        if !self.activated || self.receiver.overflowed() {
            return None;
        }
        if self.control.active.is_none() {
            self.control.evaluate(now_us);
            if let Some(Role::Prx(driver)) = self.role.as_mut() {
                if driver.take_stop_fault() {
                    self.last_fault = Some(self.restore_prx(false).unwrap_or(TxFault::PowerCycled));
                } else if self.receive_control.wanted(self.activated) && driver.receiver_idle() {
                    let _ = self.recv_start();
                }
            }
            return None;
        }
        self.poll_tx_event(TxCompletionOrigin::TaskService);
        let mut outcome = self.control.evaluate(now_us);
        if outcome == TxOutcome::Pending {
            return None;
        }
        let restored = self.restore_prx(false);
        // Disarm preserves a compare racing the earlier event sample. Check it
        // before publishing even a timeout/clock/reset restoration result.
        let flight = self.control.active.as_mut().expect("active TX");
        let expired = flight.query_expiry(self.deadline);
        outcome = finalize_after_restore(outcome, restored, expired || flight.guard_expired);
        if let TxOutcome::Fault(fault) = outcome {
            self.last_fault = Some(fault);
        }
        Some(self.control.finish(outcome))
    }
}

/// A single static RADIO owner, initially PRX. Inner drivers and their
/// addresses are never exposed; IRQs bind to this stable outer address only.
/// Safe state/control and receive calls reject every exception context, including
/// NMI, before masking IRQs or borrowing state/pool, even before activation.
pub struct Esb<const N: usize = 4, const SIZE: usize = 256> {
    inner: UnsafeCell<Inner<N, SIZE>>,
    pool: &'static PacketPool<N, SIZE>,
    tx_notifier: AtomicWaker,
}

// SAFETY: on the single Cortex-M core, every safe state/pool access first rejects
// all exception contexts, even before unsafe activation. Thread-mode inner access
// then holds IrqMask (including PRIMASK). An NMI cannot reborrow through safe APIs
// while that guard is held. Unsafe IRQ access requires the activation/dispatch
// contract (bound, non-NMI handlers, no nesting); no inner borrow escapes.
// Deadline providers are Sync and their unsafe implementor contract forbids
// synchronous hook reentry even in ThreadMode and before activation.
// TX Waker clone/drop/wake always run outside Inner/IrqMask loans. Activation
// additionally requires deferred polling on this same core's ThreadMode executor.
unsafe impl<const N: usize, const SIZE: usize> Send for Esb<N, SIZE> {}
unsafe impl<const N: usize, const SIZE: usize> Sync for Esb<N, SIZE> {}

impl<const N: usize, const SIZE: usize> Esb<N, SIZE> {
    /// Checks thread mode, then validates the NoAck config and pool before
    /// RADIO MMIO. Leaves IRQs masked; receiving begins only after static
    /// placement and unsafe activation. Exception context returns Busy.
    pub fn new(
        radio: embassy_nrf::Peri<'static, embassy_nrf::peripherals::RADIO>,
        pool: &'static PacketPool<N, SIZE>,
        config: &EsbConfig,
        addresses: &EsbAddresses,
    ) -> Result<Self, Error> {
        Self::new_inner(radio, pool, config, addresses, None, None)
    }

    /// Like new, with an actor-independent static shared-clock accessor.
    /// The hook is called only in the bound RADIO ISR for valid new NoAck RX,
    /// after normal quiescence and before publication, never by task methods.
    /// None or a negative time means unavailable, not a fabricated zero.
    /// This hook does not timestamp RADIO END or service TX deadlines.
    pub fn new_with_rx_clock(
        radio: embassy_nrf::Peri<'static, embassy_nrf::peripherals::RADIO>,
        pool: &'static PacketPool<N, SIZE>,
        config: &EsbConfig,
        addresses: &EsbAddresses,
        clock: fn() -> Option<i64>,
    ) -> Result<Self, Error> {
        Self::new_inner(radio, pool, config, addresses, Some(clock), None)
    }

    /// Like new_with_rx_clock, with a static unsafe-implemented deadline owner.
    /// No TIMER4/PPI driver is supplied here. The existing RADIO tokens
    /// are consumed unchanged; no additional peripheral token is fabricated.
    pub fn new_with_rx_clock_and_deadline(
        radio: embassy_nrf::Peri<'static, embassy_nrf::peripherals::RADIO>,
        pool: &'static PacketPool<N, SIZE>,
        config: &EsbConfig,
        addresses: &EsbAddresses,
        clock: fn() -> Option<i64>,
        deadline: &'static dyn TxDeadlineGuard,
    ) -> Result<Self, Error> {
        Self::new_inner(radio, pool, config, addresses, Some(clock), Some(deadline))
    }

    fn new_inner(
        radio: embassy_nrf::Peri<'static, embassy_nrf::peripherals::RADIO>,
        pool: &'static PacketPool<N, SIZE>,
        config: &EsbConfig,
        addresses: &EsbAddresses,
        clock: Option<fn() -> Option<i64>>,
        deadline: Option<&'static dyn TxDeadlineGuard>,
    ) -> Result<Self, Error> {
        task_access(|| {
            let mut driver = EsbPrx::new(radio, pool, config, addresses)?;
            let _guard = IrqMask::new();
            if let Some(deadline) = deadline {
                deadline.disarm();
            }
            if driver.quiesce() == StopOutcome::PowerCycled {
                return Err(Error::RadioFault);
            }
            Ok(Self {
                inner: UnsafeCell::new(Inner {
                    role: Some(Role::Prx(driver)),
                    config: config.clone(),
                    addresses: addresses.clone(),
                    next_pid: 0,
                    activated: false,
                    receive_control: ReceiveControl::new(),
                    control: Control::new(),
                    last_fault: None,
                    receiver: SharedReceiverContext::new(clock),
                    deadline,
                }),
                pool,
                tx_notifier: AtomicWaker::new(),
            })
        })
        .unwrap_or(Err(Error::Busy))
    }

    /// Bind only this outer facade, never references to its movable drivers.
    ///
    /// # Safety
    /// On a single Cortex-M core, both vectors must dispatch exclusively to this
    /// exact static owner. Configure clocks and equal preemption priorities so
    /// RADIO never nest/reenter. No raw peripheral/state borrows or other
    /// owners may coexist. Waker clone/drop/wake must NEVER synchronously poll
    /// tasks or reenter facade/driver/actor state, and must schedule only this
    /// same core's ThreadMode executor. NMI/fault handlers must not access it.
    /// Activation itself must run in thread mode. Safe state/control methods
    /// enforce thread mode independently of this contract, including before setup.
    /// Complete all setup before activation and service send deadlines thereafter.
    /// An installed RX clock must be single-core/ISR-safe and must not reenter
    /// the facade, any driver, Runtime or TDMA actor, or poll tasks synchronously.
    /// It may access only independent clock state, never aliased owner state.
    /// An installed deadline IRQ must also never nest RADIO;
    /// its provider controls setup/enabling. Activation never unmasks TIMER4.
    pub unsafe fn activate(&'static self) -> Result<(), Error> {
        unsafe { self.activate_with_receive(true) }
    }

    /// Publish/unmask the same IRQ owner without starting RX or spending an epoch.
    /// Call `recv_start` in ThreadMode to request the first receive session.
    ///
    /// # Safety
    /// All static placement, single-core, non-nesting RADIO/deadline
    /// vector, independent-clock and deferred-waker obligations of `activate` apply.
    pub unsafe fn activate_stopped(&'static self) -> Result<(), Error> {
        unsafe { self.activate_with_receive(false) }
    }

    unsafe fn activate_with_receive(&'static self, request_rx: bool) -> Result<(), Error> {
        let mut guard = IrqMask::new();
        let inner = unsafe { &mut *self.inner.get() };
        if inner.activated {
            return Err(Error::Busy);
        }
        unpend_irqs();
        if let Some(deadline) = inner.deadline {
            deadline.disarm();
        }
        if inner.receiver.overflowed() {
            return Err(Error::NotReady);
        }
        if !matches!(&inner.role, Some(Role::Prx(_))) {
            return Err(Error::NotReady);
        }
        inner.activated = true;
        let result = if request_rx {
            inner.recv_start().map(|_| ()).map_err(|fault| match fault {
                TxFault::RxEpochOverflow | TxFault::NotReady => Error::NotReady,
                TxFault::PowerCycled => Error::RadioFault,
                _ => Error::OutOfMemory,
            })
        } else {
            Ok(())
        };
        if inner.receiver.overflowed() {
            inner.activated = false;
        } else {
            guard.enable_on_drop();
        }
        result
    }

    /// Request PRX in ThreadMode. Healthy already-requested PRX is idempotent;
    /// an idle retry keeps its epoch. Active TX returns Busy without touching it.
    /// ReceiverUnavailable retains desire for service recovery; an adapter whose
    /// START failed must call `recv_stop` to withdraw that desire. Overflow is
    /// sticky and fail-closed, requiring a new owner. No clock callback is invoked.
    pub fn recv_start(&self) -> Result<RxEpoch, TxFault> {
        task_access(|| {
            let _guard = IrqMask::new();
            unsafe { &mut *self.inner.get() }.recv_start()
        })?
    }

    /// Withdraw PRX desire before disarm-first quiescence. Does not cancel TX:
    /// Busy leaves all state unchanged. Queued/held packets remain available.
    /// PowerCycled is sticky but desire remains false; service cannot restart RX.
    /// Safe in ThreadMode even before activation; repeated stops are idempotent.
    pub fn recv_stop(&self) -> Result<(), TxFault> {
        task_access(|| {
            let _guard = IrqMask::new();
            unsafe { &mut *self.inner.get() }.recv_stop()
        })?
    }

    /// ThreadMode diagnostic: None when stopped, otherwise the last requested
    /// PRX epoch, including during PTX. Valid even with legacy metadata disabled;
    /// it is a session capability, not proof of a timestamp or healthy RX.
    /// Backends must track a minimum accepted epoch after explicit stop/channel
    /// changes, not compare every queued packet to this value: ordinary TX restore
    /// advances it without invalidating older queued/held records.
    pub fn receiver_epoch(&self) -> Result<Option<RxEpoch>, TxFault> {
        task_access(|| {
            let _guard = IrqMask::new();
            let inner = unsafe { &*self.inner.get() };
            inner.receive_control.epoch(&inner.receiver)
        })
    }

    /// Starts hardware TX, not merely an enqueue. The default absolute deadline
    /// is `now_us + 1450`, using a caller-supplied nonwrapping monotonic clock.
    /// Allowed after IRQ activation even when RX is explicitly stopped. Completion
    /// restores the PRX role, but starts reception only while it is requested.
    /// Call service/poll before that deadline; Drop synchronously cancels.
    /// Exception context returns Busy before touching state or hardware.
    pub fn begin_send_no_ack_to(
        &self,
        pipe: u8,
        payload: &[u8],
        now_us: u64,
    ) -> Result<SendTicket<'_, N, SIZE>, Error> {
        let until_us = now_us.saturating_add(SEND_DEADLINE_US);
        self.begin_send_no_ack_to_until(pipe, payload, now_us, until_us)
    }

    /// Absolute caller cutoff, no later than the default 1450 us deadline.
    /// Invalid bounds reject before IRQ masking, claims, counters or MMIO.
    pub fn begin_send_no_ack_to_until(
        &self,
        pipe: u8,
        payload: &[u8],
        now_us: u64,
        until_us: u64,
    ) -> Result<SendTicket<'_, N, SIZE>, Error> {
        task_access(|| {
            let maximum = now_us
                .checked_add(SEND_DEADLINE_US)
                .ok_or(Error::InvalidParam)?;
            if until_us <= now_us || until_us > maximum {
                return Err(Error::InvalidParam);
            }
            let _guard = IrqMask::new();
            let inner = unsafe { &mut *self.inner.get() };
            if !inner.activated || inner.receiver.overflowed() {
                return Err(Error::NotReady);
            }
            if pipe >= 8
                || payload.is_empty()
                || payload.len() > usize::from(inner.config.payload_length)
            {
                return Err(Error::InvalidParam);
            }
            inner.control.can_begin_until(now_us, until_us)?;
            if disarm_before_restore(inner.deadline, || inner.quiesce()) == StopOutcome::PowerCycled
            {
                inner.last_fault = Some(inner.restore_prx(false).unwrap_or(TxFault::PowerCycled));
                return Err(Error::RadioFault);
            }
            let mut parts = inner.take_parts();
            parts.prepare(&inner.config, &inner.addresses, false);
            inner.role = Some(Role::Ptx(EsbPtx::from_parts(parts, inner.next_pid)));
            let epoch = inner.control.begin_until(now_us, until_us);
            let deadline_us = inner
                .control
                .active
                .as_ref()
                .expect("prepared TX")
                .deadline_us;
            let provider = inner.deadline;
            let Some(Role::Ptx(driver)) = inner.role.as_mut() else {
                unreachable!()
            };
            let flight = inner.control.active.as_mut().expect("prepared TX");
            let launched = arm_before_launch(inner.deadline, epoch, deadline_us, |armed| {
                assert_eq!(flight.epoch, epoch);
                flight.guarded_completion_retention = armed.0;
                driver.begin_exclusive_no_ack_with_launch(pipe, payload, || {
                    provider.map_or(Ok(TxLaunch::Cpu), |provider| provider.launch(epoch))
                })
            });
            let launched = match launched {
                Ok(result) => result,
                Err(fault) => {
                    let _ = inner.restore_prx(false);
                    inner.control.finish(TxOutcome::Fault(fault));
                    inner.last_fault = Some(fault);
                    return Err(Error::RadioFault);
                }
            };
            if let Err(error) = launched {
                if let ExclusiveSendError::Guard(error) = error {
                    let fault = guard_fault(error);
                    let _ = inner.restore_prx(false);
                    inner.control.finish(TxOutcome::Fault(fault));
                    inner.last_fault = Some(fault);
                    return Err(Error::RadioFault);
                }
                let ExclusiveSendError::Driver(error) = error else {
                    unreachable!()
                };
                let fault = inner
                    .restore_prx(false)
                    .unwrap_or(TxFault::ReceiverUnavailable);
                inner.control.finish(TxOutcome::Fault(fault));
                inner.last_fault = Some(fault);
                return Err(if fault == TxFault::PowerCycled {
                    Error::RadioFault
                } else {
                    error
                });
            }
            Ok(SendTicket {
                esb: self,
                epoch,
                finished: false,
                _thread_owner: PhantomData,
            })
        })
        .unwrap_or(Err(Error::Busy))
    }

    /// MUST be driven by the caller's timer/task even if a ticket is forgotten.
    /// No hardware deadline timer is installed by this facade. Late service times
    /// out by default; an explicitly opted-in, successfully armed provider can
    /// retain current normal completion, subject to expiry and restoration faults.
    /// Retention does not qualify an RF timestamp or hardware cutoff.
    /// Exception-context calls return None without servicing or accessing state.
    pub fn service(&self, now_us: u64) -> Option<TxReport> {
        let report = task_access(|| {
            let _guard = IrqMask::new();
            unsafe { &mut *self.inner.get() }.service(now_us)
        })
        .unwrap_or(None);
        if report.is_some() {
            self.tx_notifier.wake();
        }
        report
    }

    fn poll_epoch(&self, epoch: OperationEpoch, now_us: u64) -> TxReport {
        let (report, published) = task_access(|| {
            let _guard = IrqMask::new();
            let inner = unsafe { &mut *self.inner.get() };
            // Keep the generation check and service in one critical section. A
            // retained stale ticket must not service/timeout a newer operation.
            let published = inner.control.matches(epoch) && inner.service(now_us).is_some();
            (inner.control.report(epoch), published)
        })
        .unwrap_or_else(|fault| {
            (
                TxReport {
                    epoch,
                    outcome: TxOutcome::Fault(fault),
                },
                false,
            )
        });
        if published {
            self.tx_notifier.wake();
        }
        report
    }

    /// A completion is published only by task service after PRX restoration.
    /// Only the latest terminal report is retained; older epochs become stale.
    /// WrongContext rejects this call only; it does not terminate the operation.
    pub fn check_tx_outcome(&self, epoch: OperationEpoch) -> TxOutcome {
        task_access(|| {
            let _guard = IrqMask::new();
            unsafe { &*self.inner.get() }.control.outcome(epoch)
        })
        .unwrap_or_else(TxOutcome::Fault)
    }

    /// Stops before freeing DMA claims; stale epochs cannot cancel a new send.
    /// WrongContext leaves the operation pending and must be retried in task context.
    pub fn cancel(&self, epoch: OperationEpoch) -> TxOutcome {
        let outcome = task_access(|| {
            let _guard = IrqMask::new();
            let inner = unsafe { &mut *self.inner.get() };
            let current = inner.control.matches(epoch);
            let expired = current
                && (inner
                    .control
                    .active
                    .as_mut()
                    .expect("active TX")
                    .query_expiry(inner.deadline)
                    || inner
                        .control
                        .active
                        .as_ref()
                        .is_some_and(|flight| flight.guard_expired));
            let Some(restored) = restore_current(current, inner.deadline, || {
                inner.restore_prx_disarmed(false)
            }) else {
                return inner.control.outcome(epoch);
            };
            let fault = if expired
                || inner
                    .control
                    .active
                    .as_mut()
                    .expect("active TX")
                    .query_expiry(inner.deadline)
            {
                TxFault::Deadline
            } else {
                restored.unwrap_or(TxFault::Cancelled)
            };
            inner.last_fault = Some(fault);
            inner.control.finish(TxOutcome::Fault(fault)).outcome
        })
        .unwrap_or_else(TxOutcome::Fault);
        if ticket_finished(outcome) {
            self.tx_notifier.wake();
        }
        outcome
    }

    /// Changes channel/addresses only when no send is in flight. Received packet
    /// handles and queued RX data remain valid. Only a channel change resets the
    /// RX duplicate history; ordinary role switches and address updates do not.
    /// A valid requested configuration remains applied on a reset/rearm error;
    /// service retries the receiver when packet buffers become available, only
    /// while reception is requested. Dormant/stopped configuration spends no epoch.
    /// Exception context returns Busy, including before activation.
    pub fn configure_idle(&self, channel: Channel, addresses: &EsbAddresses) -> Result<(), Error> {
        task_access(|| {
            if channel.0 > Channel::MAX {
                return Err(Error::InvalidParam);
            }
            let _guard = IrqMask::new();
            let inner = unsafe { &mut *self.inner.get() };
            if inner.control.active.is_some() {
                return Err(Error::Busy);
            }
            if inner.receiver.overflowed() {
                return Err(Error::NotReady);
            }
            let stop = disarm_before_restore(inner.deadline, || inner.quiesce());
            let reset_duplicates = channel != inner.config.channel;
            inner.config.channel = channel;
            inner.addresses = addresses.clone();
            let restored = inner.restore_prx(reset_duplicates);
            let fault = if restored == Some(TxFault::RxEpochOverflow) {
                restored
            } else if stop == StopOutcome::PowerCycled {
                Some(TxFault::PowerCycled)
            } else {
                restored
            };
            match fault {
                Some(fault) => {
                    inner.last_fault = Some(fault);
                    Err(if fault == TxFault::RxEpochOverflow {
                        Error::NotReady
                    } else if fault == TxFault::PowerCycled {
                        Error::RadioFault
                    } else {
                        Error::OutOfMemory
                    })
                }
                None => Ok(()),
            }
        })
        .unwrap_or(Err(Error::Busy))
    }

    /// Sticky diagnostic, including receiver faults that have no send epoch.
    /// In exception context returns Some(WrongContext) without reading/changing it.
    pub fn last_fault(&self) -> Option<TxFault> {
        task_access(|| {
            let _guard = IrqMask::new();
            unsafe { &*self.inner.get() }.last_fault
        })
        .unwrap_or(Some(TxFault::WrongContext))
    }

    /// Task-only dequeue. Exception context returns Busy without accessing the pool.
    pub fn try_receive(&self) -> Result<Option<ReceivedPacket<'_, N, SIZE>>, Error> {
        task_access(|| {
            self.pool
                .try_receive_rx()
                .map(|idx| ReceivedPacket::from_pool(self.pool, idx))
        })
        .map_err(|_| Error::Busy)
    }

    /// Task-only receive; every poll rejects exception context with Busy before
    /// polling the pool's channel. Recreate the future in task context on rejection.
    pub async fn receive(&self) -> Result<ReceivedPacket<'_, N, SIZE>, Error> {
        let receive = task_access(|| self.pool.receive_rx()).map_err(|_| Error::Busy)?;
        let mut receive = pin!(receive);
        poll_fn(|cx| {
            task_access(|| {
                receive
                    .as_mut()
                    .poll(cx)
                    .map(|idx| Ok(ReceivedPacket::from_pool(self.pool, idx)))
            })
            .unwrap_or(Poll::Ready(Err(Error::Busy)))
        })
        .await
    }

    /// # Safety
    /// Only the bound RADIO IRQ may call this after activation. RADIO
    /// must not nest or overlap any facade/driver/peripheral state borrow.
    /// Never call from NMI/fault handlers. This intentionally has no task gate.
    /// The RX clock hook must obey the single-core, independent-clock and no
    /// facade/Runtime/TDMA reentry contract of activate. Wakers must defer polling.
    pub unsafe fn on_radio_interrupt(&self) {
        {
            let inner = unsafe { &mut *self.inner.get() };
            if inner.receiver.overflowed() {
                return;
            }
            match inner
                .role
                .as_mut()
                .expect("role moves only with IRQs masked")
            {
                Role::Prx(driver) if inner.receive_control.wanted(inner.activated) => {
                    driver.exclusive_radio_event()
                }
                Role::Prx(_) => {}
                Role::Ptx(_) => inner.poll_tx_event(TxCompletionOrigin::RadioIrq),
            }
            // TX stays disabled/Idle until task service consumes the role. RX stays
            // in the same role; no conversion or epoch rollover here.
            cortex_m::peripheral::NVIC::unpend(crate::pac::Interrupt::RADIO);
        }
        // Driver completion/disarm/claim cleanup precedes deferred notification.
        self.tx_notifier.wake();
    }

    /// Dispatch to the provider if present, then notify the waiter outside state
    /// loans. Task service still publishes TX reports. No provider means only a
    /// spurious notification. This hook alone does not enforce a hard deadline:
    /// a concrete TIMER4/PPI-to-RADIO_DISABLE guard is not implemented here.
    ///
    /// # Safety
    /// Bind the deadline vector to this exact static outer owner on one core.
    /// RADIO and deadline TIMER (e.g. TIMER4) must
    /// have equal preemption priorities and never nest/reenter or overlap ANY
    /// facade/driver/Runtime/TDMA borrow. No NMI/fault calls. Complete provider
    /// setup before enabling its IRQ; activate does not unmask the deadline IRQ.
    /// Provider notification must pend RADIO or deferred work, not poll tasks.
    pub unsafe fn on_deadline_interrupt(&'static self) {
        {
            let inner = unsafe { &*self.inner.get() };
            if let Some(provider) = inner.deadline {
                provider.on_interrupt();
            }
        }
        self.tx_notifier.wake();
    }
}

/// Send operation borrowing only the outer owner. Dropping a pending ticket in
/// ThreadMode quiesces TX and restores PRX, including when owned by `wait`.
/// Neither Send nor Sync: keep the ticket in its creating task, not IRQ handlers.
///
/// ```compile_fail
/// use openhelmet_radio::SendTicket;
/// fn require_send() {
///     fn assert_send<S: Send>() {}
///     assert_send::<SendTicket<'static, 4, 256>>();
/// }
/// ```
///
/// ```compile_fail
/// use openhelmet_radio::SendTicket;
/// fn require_sync() {
///     fn assert_sync<S: Sync>() {}
///     assert_sync::<SendTicket<'static, 4, 256>>();
/// }
/// ```
#[must_use = "poll/service the send deadline or drop the ticket to cancel"]
pub struct SendTicket<'a, const N: usize, const SIZE: usize> {
    esb: &'a Esb<N, SIZE>,
    epoch: OperationEpoch,
    finished: bool,
    _thread_owner: PhantomData<*mut ()>,
}

impl<const N: usize, const SIZE: usize> SendTicket<'_, N, SIZE> {
    pub fn epoch(&self) -> OperationEpoch {
        self.epoch
    }

    /// WrongContext does not mark this ticket finished; later task polling or
    /// task-context Drop must still service/cancel its pending TX.
    pub fn poll(&mut self, now_us: u64) -> TxOutcome {
        let outcome = self.esb.poll_epoch(self.epoch, now_us).outcome;
        self.finished |= ticket_finished(outcome);
        outcome
    }

    /// Consume this ticket and await its physical terminal report after task
    /// service restores PRX (or publishes a restoration fault), never enqueue or
    /// launch success. The future owns the ticket, not the caller's payload, which
    /// begin already copied into the owned pool. Pending Drop uses the real cancel.
    ///
    /// Poll and drop only in the creating core's ThreadMode executor. WrongContext
    /// returns a diagnostic without registration or clock calls; it does not finish
    /// TX, and the ensuing Drop's cancellation is also rejected in IRQ context.
    /// ThreadMode service/cancel is then still owed; the pool keeps the DMA claim.
    ///
    /// `now_us` must be an infallible, independent monotonic microsecond accessor
    /// in begin's clock domain (e.g. SharedClock TIMER0), not the Embassy RTC clock.
    /// It runs outside Inner loans/masks, must not dismantle/change operation epochs
    /// or reenter facade/actor state. Use a fail-stop wrapper for a fallible clock.
    /// An Embassy time driver is required. Nominal 250 us fallback ticks service the
    /// 1450 us deadline without IRQs; RTC quantization/executor latency are not a
    /// hard deadline guarantee. Notifications may be spurious; poll checks epochs.
    ///
    /// ```compile_fail
    /// use openhelmet_radio::SendTicket;
    /// fn require_send(ticket: SendTicket<'_, 4, 256>) {
    ///     fn assert_send<S: Send>(_: S) {}
    ///     assert_send(ticket.wait(|| 0));
    /// }
    /// ```
    ///
    /// ```compile_fail
    /// use openhelmet_radio::SendTicket;
    /// fn require_sync(ticket: SendTicket<'_, 4, 256>) {
    ///     fn assert_sync<S: Sync>(_: S) {}
    ///     assert_sync(ticket.wait(|| 0));
    /// }
    /// ```
    pub async fn wait(self, now_us: fn() -> u64) -> TxReport {
        wait_with(self, now_us, || embassy_time::Timer::after_micros(250)).await
    }

    /// Consumes the ticket. WrongContext does not mark it finished, but its Drop
    /// cancellation is also rejected there; task service/Esb::cancel is still owed.
    pub fn cancel(mut self) -> TxOutcome {
        let outcome = self.esb.cancel(self.epoch);
        self.finished |= ticket_finished(outcome);
        outcome
    }
}

impl<const N: usize, const SIZE: usize> WaitEndpoint for SendTicket<'_, N, SIZE> {
    fn epoch(&self) -> OperationEpoch {
        self.epoch
    }

    fn check_context(&self) -> Result<(), TxFault> {
        task_access(|| ())
    }

    fn register(&self, waker: &Waker) {
        self.esb.tx_notifier.register(waker);
    }

    fn poll(&mut self, now_us: u64) -> TxReport {
        let report = self.esb.poll_epoch(self.epoch, now_us);
        self.finished |= ticket_finished(report.outcome);
        report
    }
}

impl<const N: usize, const SIZE: usize> Drop for SendTicket<'_, N, SIZE> {
    fn drop(&mut self) {
        if !self.finished {
            self.esb.cancel(self.epoch);
        }
    }
}

#[cfg(test)]
mod tests;
