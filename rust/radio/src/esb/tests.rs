extern crate std;

use super::{
    Control, DeadlineGuardError, OperationEpoch, SEND_DEADLINE_US, TxDeadlineGuard, TxFault,
    TxLaunch, TxOutcome, arm_before_launch, disarm_before_restore, disarm_completion,
    finalize_after_restore, guard_expired, restore_current, ticket_finished, with_thread_context,
};
use super::{TxCompletionOrigin, TxReport, observe_tx_event};
use crate::error::Error;
use crate::isr::ReceivedPacket;
use crate::payload::PacketPool;
use crate::radio::StopOutcome;
use core::cell::{Cell, RefCell};
use core::task::Poll;
use cortex_m::peripheral::scb::VectActive;
use std::sync::Mutex;
use std::vec::Vec;

struct WaitModel {
    control: RefCell<Control>,
    notifier: embassy_sync::waitqueue::AtomicWaker,
    context: Cell<VectActive>,
    now: Cell<u64>,
    timer_ready: Cell<bool>,
    arms: Cell<usize>,
    registrations: Cell<usize>,
    clocks: Cell<usize>,
    drops: Cell<usize>,
    cancels: Cell<usize>,
    restored: Cell<bool>,
    on_register: Cell<Option<StopOutcome>>,
}

impl WaitModel {
    fn new() -> Self {
        let mut control = Control::new();
        control.begin(100);
        Self {
            control: RefCell::new(control),
            notifier: embassy_sync::waitqueue::AtomicWaker::new(),
            context: Cell::new(VectActive::ThreadMode),
            now: Cell::new(100),
            timer_ready: Cell::new(false),
            arms: Cell::new(0),
            registrations: Cell::new(0),
            clocks: Cell::new(0),
            drops: Cell::new(0),
            cancels: Cell::new(0),
            restored: Cell::new(false),
            on_register: Cell::new(None),
        }
    }

    fn irq(&self, epoch: OperationEpoch, stop: StopOutcome) {
        let mut control = self.control.borrow_mut();
        if let Some(flight) = control
            .active
            .as_mut()
            .filter(|flight| flight.epoch == epoch)
        {
            let _ = observe_tx_event(flight, None, TxCompletionOrigin::RadioIrq, |hook| {
                if stop == StopOutcome::Normal {
                    hook(); // Modeled current-TX END + DISABLED predicate.
                }
                Some(stop)
            });
        }
        control.signal(epoch, stop);
        drop(control);
        self.notifier.wake(); // Signal loan is gone; not a terminal publication.
    }

    fn clock(&self) -> u64 {
        assert!(self.control.try_borrow_mut().is_ok());
        self.clocks.set(self.clocks.get() + 1);
        self.now.get()
    }

    fn fallback(&self) -> ModelTimer<'_> {
        self.arms.set(self.arms.get() + 1);
        self.timer_ready.set(false);
        ModelTimer(self)
    }

    fn endpoint(&self, epoch: OperationEpoch) -> ModelTicket<'_> {
        ModelTicket {
            model: self,
            epoch,
            finished: false,
            _pinned: core::marker::PhantomPinned,
        }
    }
}

struct ModelTimer<'a>(&'a WaitModel);

impl core::future::Future for ModelTimer<'_> {
    type Output = ();
    fn poll(self: core::pin::Pin<&mut Self>, _: &mut core::task::Context<'_>) -> Poll<()> {
        if self.0.timer_ready.get() {
            Poll::Ready(())
        } else {
            Poll::Pending
        }
    }
}

// Software adapter Drop only: this does NOT execute real MMIO ticket Drop.
struct ModelTicket<'a> {
    model: &'a WaitModel,
    epoch: OperationEpoch,
    finished: bool,
    _pinned: core::marker::PhantomPinned,
}

impl super::WaitEndpoint for ModelTicket<'_> {
    fn epoch(&self) -> OperationEpoch {
        self.epoch
    }

    fn check_context(&self) -> Result<(), TxFault> {
        with_thread_context(self.model.context.get(), || ())
    }

    fn register(&self, waker: &core::task::Waker) {
        assert!(self.model.control.try_borrow_mut().is_ok());
        self.model
            .registrations
            .set(self.model.registrations.get() + 1);
        self.model.notifier.register(waker);
        if let Some(stop) = self.model.on_register.take() {
            self.model.irq(self.epoch, stop);
        }
    }

    fn poll(&mut self, now: u64) -> TxReport {
        let (report, published) = {
            let mut control = self.model.control.borrow_mut();
            let mut published = false;
            if control.matches(self.epoch) {
                let outcome = control.evaluate(now);
                if ticket_finished(outcome) {
                    self.model.restored.set(true); // Modeled PRX restoration.
                    control.finish(outcome);
                    published = true;
                }
            }
            (control.report(self.epoch), published)
        };
        if published {
            assert!(self.model.restored.get());
            self.model.notifier.wake();
        }
        self.finished |= ticket_finished(report.outcome);
        report
    }
}

impl Drop for ModelTicket<'_> {
    fn drop(&mut self) {
        self.model.drops.set(self.model.drops.get() + 1);
        if !self.finished && self.check_context_for_drop() {
            let mut control = self.model.control.borrow_mut();
            if control.matches(self.epoch) {
                self.model.cancels.set(self.model.cancels.get() + 1);
                self.model.restored.set(true);
                control.finish(TxOutcome::Fault(TxFault::Cancelled));
            }
        }
    }
}

impl ModelTicket<'_> {
    fn check_context_for_drop(&self) -> bool {
        self.model.context.get() == VectActive::ThreadMode
    }
}

#[derive(Default)]
struct WakeCount(core::sync::atomic::AtomicUsize);

impl std::task::Wake for WakeCount {
    fn wake(self: std::sync::Arc<Self>) {
        self.0.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
    }
    fn wake_by_ref(self: &std::sync::Arc<Self>) {
        self.0.fetch_add(1, core::sync::atomic::Ordering::Relaxed);
    }
}

fn model_waker() -> (std::sync::Arc<WakeCount>, core::task::Waker) {
    let count = std::sync::Arc::new(WakeCount::default());
    (count.clone(), core::task::Waker::from(count))
}

#[test]
fn wait_registration_race_does_not_lose_irq_and_restores_before_report() {
    use core::future::Future;
    let model = WaitModel::new();
    model.on_register.set(Some(StopOutcome::Normal));
    let (count, waker) = model_waker();
    let future = super::wait_with(
        model.endpoint(OperationEpoch(1)),
        || model.clock(),
        || model.fallback(),
    );
    let mut future = core::pin::pin!(future);
    let report = future
        .as_mut()
        .poll(&mut core::task::Context::from_waker(&waker));
    assert_eq!(
        report,
        Poll::Ready(super::TxReport {
            epoch: OperationEpoch(1),
            outcome: TxOutcome::PhysicalComplete,
        })
    );
    assert!(model.restored.get());
    assert!(count.0.load(core::sync::atomic::Ordering::Relaxed) >= 1);
    assert_eq!(model.arms.get(), 0);
    assert_eq!(model.drops.get(), 1);
    assert_eq!(model.cancels.get(), 0);
}

#[test]
fn wait_two_pending_polls_one_irq_and_only_terminal_completion() {
    use core::future::Future;
    let model = WaitModel::new();
    let (count, waker) = model_waker();
    let mut samples = Vec::new();
    {
        let mut future = core::pin::pin!(super::wait_with(
            model.endpoint(OperationEpoch(1)),
            || {
                let now = model.clock();
                samples.push(now);
                now
            },
            || model.fallback()
        ));
        let mut cx = core::task::Context::from_waker(&waker);
        assert_eq!(future.as_mut().poll(&mut cx), Poll::Pending);
        assert_eq!(future.as_mut().poll(&mut cx), Poll::Pending);
        assert!(!model.restored.get());
        model.irq(OperationEpoch(1), StopOutcome::Normal);
        assert_eq!(count.0.load(core::sync::atomic::Ordering::Relaxed), 1);
        assert_eq!(
            model.control.borrow().outcome(OperationEpoch(1)),
            TxOutcome::Pending
        );
        model.now.set(200);
        let Poll::Ready(report) = future.as_mut().poll(&mut cx) else {
            panic!("terminal report expected")
        };
        assert_eq!(report.outcome, TxOutcome::PhysicalComplete);
        assert!(model.restored.get());
    }
    assert_eq!(samples, [100, 100, 100, 200]);
    assert_eq!(
        samples.last().copied(),
        Some(model.control.borrow().clock_us)
    );
}

#[test]
fn wait_fallback_resets_ready_timer_and_services_deadline_without_irq() {
    use core::future::Future;
    let model = WaitModel::new();
    let (_, waker) = model_waker();
    let mut samples = Vec::new();
    let mut terminal_samples = [1549, 1550].into_iter();
    {
        let mut future = core::pin::pin!(super::wait_with(
            model.endpoint(OperationEpoch(1)),
            || {
                let now = model.clock();
                let now = if now == 1549 {
                    terminal_samples.next().expect("only two terminal samples")
                } else {
                    now
                };
                samples.push(now);
                now
            },
            || model.fallback()
        ));
        let mut cx = core::task::Context::from_waker(&waker);
        assert_eq!(future.as_mut().poll(&mut cx), Poll::Pending);
        for now in [350, 600, 850, 1100, 1350] {
            model.now.set(now);
            model.timer_ready.set(true);
            let arms = model.arms.get();
            assert_eq!(future.as_mut().poll(&mut cx), Poll::Pending);
            assert_eq!(model.arms.get(), arms + 1);
            assert!(!model.timer_ready.get());
        }
        model.now.set(1549);
        model.timer_ready.set(true);
        let Poll::Ready(report) = future.as_mut().poll(&mut cx) else {
            panic!("deadline report expected")
        };
        assert_eq!(report.outcome, TxOutcome::Fault(TxFault::TimedOut));
        assert!(model.restored.get());
        assert_eq!(model.cancels.get(), 0);
    }
    assert_eq!(&samples[samples.len() - 2..], &[1549, 1550]);
    assert_eq!(samples.len(), model.clocks.get());
    assert_eq!(
        samples.last().copied(),
        Some(model.control.borrow().clock_us)
    );
}

#[test]
fn wait_fault_is_terminal_and_stale_notification_cannot_complete_new_epoch() {
    use core::future::Future;
    let model = WaitModel::new();
    model
        .control
        .borrow_mut()
        .finish(TxOutcome::Fault(TxFault::Cancelled));
    let current = model.control.borrow_mut().begin(100);
    let (_, waker) = model_waker();
    let mut future = core::pin::pin!(super::wait_with(
        model.endpoint(current),
        || model.clock(),
        || model.fallback()
    ));
    let mut cx = core::task::Context::from_waker(&waker);
    assert_eq!(future.as_mut().poll(&mut cx), Poll::Pending);
    model.irq(OperationEpoch(1), StopOutcome::Normal);
    assert_eq!(future.as_mut().poll(&mut cx), Poll::Pending);
    model.irq(current, StopOutcome::PowerCycled);
    let Poll::Ready(report) = future.as_mut().poll(&mut cx) else {
        panic!("fault report expected")
    };
    assert_eq!(report.epoch, current);
    assert_eq!(report.outcome, TxOutcome::Fault(TxFault::PowerCycled));
    assert!(model.restored.get());
}

#[test]
fn wait_pending_future_drop_owns_one_adapter_cancellation() {
    use core::future::Future;
    let model = WaitModel::new();
    let (_, waker) = model_waker();
    {
        let mut future = core::pin::pin!(super::wait_with(
            model.endpoint(OperationEpoch(1)),
            || model.clock(),
            || model.fallback()
        ));
        assert_eq!(
            future
                .as_mut()
                .poll(&mut core::task::Context::from_waker(&waker)),
            Poll::Pending
        );
    }
    assert_eq!(model.drops.get(), 1);
    assert_eq!(model.cancels.get(), 1);
    assert!(model.restored.get());
    // AtomicWaker owns a valid Rust Waker after future Drop, no ticket pointer.
    model.notifier.wake();
    assert_eq!(model.cancels.get(), 1);
}

#[test]
fn wait_wrong_context_gates_initial_and_resumed_registration_clock_and_timer() {
    use core::future::Future;
    for initially_wrong in [true, false] {
        let model = WaitModel::new();
        let (_, waker) = model_waker();
        let mut future = core::pin::pin!(super::wait_with(
            model.endpoint(OperationEpoch(1)),
            || model.clock(),
            || model.fallback()
        ));
        let mut cx = core::task::Context::from_waker(&waker);
        if !initially_wrong {
            assert_eq!(future.as_mut().poll(&mut cx), Poll::Pending);
        }
        model.context.set(VectActive::from(2).unwrap());
        let before = (
            model.registrations.get(),
            model.clocks.get(),
            model.arms.get(),
        );
        let interrupted_loan = model.control.borrow_mut();
        let Poll::Ready(report) = future.as_mut().poll(&mut cx) else {
            panic!("context rejection expected")
        };
        assert_eq!(report.outcome, TxOutcome::Fault(TxFault::WrongContext));
        assert_eq!(
            (
                model.registrations.get(),
                model.clocks.get(),
                model.arms.get()
            ),
            before
        );
        drop(interrupted_loan);
        assert!(model.control.borrow().matches(OperationEpoch(1)));
        assert_eq!(model.drops.get(), 1);
        assert_eq!(model.cancels.get(), 0);
    }
}

#[test]
fn wait_stale_ticket_does_not_service_or_cancel_current_epoch() {
    use core::future::Future;
    let model = WaitModel::new();
    model
        .control
        .borrow_mut()
        .finish(TxOutcome::Fault(TxFault::Cancelled));
    let current = model.control.borrow_mut().begin(100);
    model
        .control
        .borrow_mut()
        .finish(TxOutcome::PhysicalComplete);
    let newest = model.control.borrow_mut().begin(100);
    let (_, waker) = model_waker();
    let mut future = core::pin::pin!(super::wait_with(
        model.endpoint(OperationEpoch(1)),
        || model.clock(),
        || model.fallback()
    ));
    let Poll::Ready(report) = future
        .as_mut()
        .poll(&mut core::task::Context::from_waker(&waker))
    else {
        panic!("stale report expected")
    };
    assert_eq!(report.outcome, TxOutcome::Fault(TxFault::StaleEpoch));
    assert_ne!(current, newest);
    assert!(model.control.borrow().matches(newest));
    assert_eq!(model.cancels.get(), 0);
    assert!(!model.restored.get());
}

#[derive(Default)]
struct GuardState {
    epoch: Option<OperationEpoch>,
    deadline: u64,
    error: Option<DeadlineGuardError>,
    expired: bool,
    expire_on_disarm: bool,
    expiry_samples: std::collections::VecDeque<bool>,
    routed: bool,
    launch_result: Option<Result<TxLaunch, DeadlineGuardError>>,
    calls: Vec<&'static str>,
}

#[derive(Default)]
struct FakeGuard(Mutex<GuardState>);

// SAFETY: host-only independent Mutex state, no MMIO, actors or reentry.
// No timer/PPI/RADIO capability is fabricated by this orchestration model.
unsafe impl TxDeadlineGuard for FakeGuard {
    fn arm(&self, epoch: OperationEpoch, deadline_us: u64) -> Result<(), DeadlineGuardError> {
        let mut state = self.0.lock().unwrap();
        state.calls.push("arm");
        state.epoch = Some(epoch);
        state.deadline = deadline_us;
        state.routed = true; // Model partially armed hardware even on error.
        state.expired = state.error == Some(DeadlineGuardError::Expired);
        state.error.map_or(Ok(()), Err)
    }

    fn disarm(&self) {
        let mut state = self.0.lock().unwrap();
        state.calls.push("disarm");
        state.routed = false;
        state.expired |= state.expire_on_disarm;
    }

    fn launch(&self, epoch: OperationEpoch) -> Result<TxLaunch, DeadlineGuardError> {
        let mut state = self.0.lock().unwrap();
        assert_eq!(state.epoch, Some(epoch));
        state.calls.push("guard_launch");
        let result = state.launch_result.unwrap_or(Ok(TxLaunch::Cpu));
        if result.is_err() {
            state.routed = false;
        }
        result
    }

    fn expired(&self, epoch: OperationEpoch) -> bool {
        let mut state = self.0.lock().unwrap();
        state.calls.push("expired");
        let expired = state.expiry_samples.pop_front().unwrap_or(state.expired);
        state.epoch == Some(epoch) && expired
    }

    fn on_interrupt(&self) {
        let mut state = self.0.lock().unwrap();
        state.calls.push("irq");
        state.expired = true;
    }
}

#[test]
fn deadline_arm_precedes_launch_with_the_prepared_absolute_deadline() {
    let guard = FakeGuard::default();
    let mut control = Control::new();
    let epoch = control.begin(100);
    let deadline = control.active.as_ref().unwrap().deadline_us;
    arm_before_launch(Some(&guard), epoch, deadline, |armed| {
        assert!(armed.0);
        let mut state = guard.0.lock().unwrap();
        assert_eq!(state.epoch, Some(epoch));
        assert_eq!(state.deadline, 100 + SEND_DEADLINE_US);
        assert!(state.routed);
        state.calls.push("launch");
    })
    .unwrap();
    assert_eq!(guard.0.lock().unwrap().calls, ["arm", "launch"]);
}

#[test]
fn caller_cutoff_is_stored_and_armed_instead_of_default_deadline() {
    let guard = FakeGuard::default();
    let mut control = Control::new();
    let epoch = control.begin_until(16_500, 17_500);
    let deadline = control.active.as_ref().unwrap().deadline_us;
    arm_before_launch(Some(&guard), epoch, deadline, |_| {
        assert_eq!(guard.0.lock().unwrap().deadline, 17_500);
    })
    .unwrap();
    assert_eq!(control.evaluate(17_499), TxOutcome::Pending);
    assert_eq!(
        control.evaluate(17_500),
        TxOutcome::Fault(TxFault::TimedOut)
    );
}

#[test]
fn invalid_caller_cutoffs_do_not_claim_or_increment_epoch() {
    let mut control = Control::new();
    for until in [0, 100, 1551, u64::MAX] {
        assert_eq!(
            control.can_begin_until(100, until),
            Err(Error::InvalidParam)
        );
        assert_eq!(control.sequence, 0);
        assert_eq!(control.clock_us, 0);
        assert!(control.active.is_none());
    }
    assert_eq!(
        control.can_begin_until(u64::MAX, u64::MAX),
        Err(Error::InvalidParam)
    );
    assert_eq!(control.can_begin_until(100, 101), Ok(()));
    assert_eq!(control.can_begin_until(100, 1550), Ok(()));
    control.begin_until(100, 101);
    assert_eq!(control.evaluate(101), TxOutcome::Fault(TxFault::TimedOut));
}

fn prepared_launch_model(result: Result<TxLaunch, DeadlineGuardError>) {
    use crate::state_machine::{StatePtx, prepare_and_launch};
    use core::sync::atomic::{Ordering, compiler_fence};

    // Real pool claim plus a register/state model: no fabricated peripherals,
    // physical DMA, barrier, stop or ISR execution is asserted here.
    let pool = PacketPool::<1, 256>::new();
    let guard = FakeGuard::default();
    let epoch = Control::new().begin(100);
    guard.0.lock().unwrap().launch_result = Some(result);
    guard.arm(epoch, 1550).unwrap();
    let idx = pool.alloc_tx().unwrap();
    unsafe {
        pool.header_mut(idx).set_no_ack(true);
        pool.buf_mut(idx)[crate::header::EsbHeader::PAYLOAD_OFFSET] = 42;
    }
    pool.claim_allocated_tx(idx);
    let state = Cell::new(StatePtx::TxNoAck);
    let dma = unsafe { pool.dma_ptr(idx) };
    let prepared = Cell::new(false);
    let cpu_starts = Cell::new(0);
    let actual = prepare_and_launch(
        &mut (),
        |_| {
            assert_eq!(state.get(), StatePtx::TxNoAck);
            assert_eq!(pool.alloc_tx(), None);
            guard.0.lock().unwrap().calls.push("prepare_dma");
            compiler_fence(Ordering::Release);
            guard.0.lock().unwrap().calls.push("fence");
            prepared.set(true);
        },
        || {
            assert!(prepared.get());
            assert_eq!(state.get(), StatePtx::TxNoAck);
            assert_eq!(unsafe { pool.dma_ptr(idx) }, dma);
            assert_eq!(pool.alloc_tx(), None);
            guard.launch(epoch)
        },
        |_| {
            cpu_starts.set(cpu_starts.get() + 1);
            guard.0.lock().unwrap().calls.push("cpu_start");
        },
    );
    assert_eq!(actual, result.map(|_| ()));
    assert_eq!(cpu_starts.get(), usize::from(result == Ok(TxLaunch::Cpu)));
    assert_eq!(pool.alloc_tx(), None); // Even Err retains the DMA claim.
    assert_eq!(state.get(), StatePtx::TxNoAck);
    let mut expected = std::vec!["arm", "prepare_dma", "fence", "guard_launch"];
    if result == Ok(TxLaunch::Cpu) {
        expected.push("cpu_start");
    }
    assert_eq!(guard.0.lock().unwrap().calls, expected);
    if result.is_err() {
        assert!(!guard.0.lock().unwrap().routed);
    }
    disarm_before_restore(Some(&guard), || {
        assert!(!guard.0.lock().unwrap().routed);
        assert_eq!(pool.alloc_tx(), None);
        guard.0.lock().unwrap().calls.push("stop"); // Quiescent-stop model.
        pool.release_tx(idx);
        state.set(StatePtx::Idle);
        guard.0.lock().unwrap().calls.push("release");
    });
    expected.extend(["disarm", "stop", "release"]);
    assert_eq!(guard.0.lock().unwrap().calls, expected);
    assert_eq!(pool.alloc_tx(), Some(idx));
}

#[test]
fn prepared_cpu_launch_starts_exactly_once() {
    prepared_launch_model(Ok(TxLaunch::Cpu));
}

#[test]
fn prepared_scheduled_launch_never_starts_cpu() {
    prepared_launch_model(Ok(TxLaunch::Scheduled));
}

#[test]
fn existing_provider_without_launch_override_defaults_to_cpu() {
    struct LegacyGuard;
    // SAFETY: independent no-resource host stub, no reentry or hardware.
    unsafe impl TxDeadlineGuard for LegacyGuard {
        fn arm(&self, _: OperationEpoch, _: u64) -> Result<(), DeadlineGuardError> {
            Ok(())
        }
        fn disarm(&self) {}
        fn expired(&self, _: OperationEpoch) -> bool {
            false
        }
        fn on_interrupt(&self) {}
    }
    let provider: &dyn TxDeadlineGuard = &LegacyGuard;
    assert_eq!(provider.launch(OperationEpoch(1)), Ok(TxLaunch::Cpu));
}

#[test]
fn prepared_expired_launch_retains_claim_until_disarm_stop_release() {
    prepared_launch_model(Err(DeadlineGuardError::Expired));
    assert_eq!(
        super::guard_fault(DeadlineGuardError::Expired),
        TxFault::Deadline
    );
}

#[test]
fn prepared_faulty_launch_retains_claim_until_disarm_stop_release() {
    prepared_launch_model(Err(DeadlineGuardError::HardwareFault));
    prepared_launch_model(Err(DeadlineGuardError::Unavailable));
    assert_eq!(
        super::guard_fault(DeadlineGuardError::HardwareFault),
        TxFault::DeadlineGuardFault
    );
}

#[test]
fn every_arm_error_is_terminal_without_launch_and_disarms_before_restore() {
    for (error, fault) in [
        (DeadlineGuardError::Unavailable, TxFault::DeadlineGuardFault),
        (DeadlineGuardError::Expired, TxFault::Deadline),
        (
            DeadlineGuardError::HardwareFault,
            TxFault::DeadlineGuardFault,
        ),
    ] {
        let guard = FakeGuard::default();
        guard.0.lock().unwrap().error = Some(error);
        let mut control = Control::new();
        let epoch = control.begin(100);
        let result =
            arm_before_launch::<()>(Some(&guard), epoch, 1550, |_| panic!("must not launch"));
        assert_eq!(result, Err(fault));
        disarm_before_restore(Some(&guard), || {
            let mut state = guard.0.lock().unwrap();
            assert!(!state.routed);
            // Ordered model, not executed RADIO stop or real claim release.
            state
                .calls
                .extend(["quiesce", "disabled", "release", "take", "rx_epoch", "rx"]);
        });
        let report = control.finish(TxOutcome::Fault(fault));
        assert!(ticket_finished(report.outcome));
        assert_ne!(report.outcome, TxOutcome::Fault(TxFault::WrongContext));
        assert_eq!(
            guard.0.lock().unwrap().calls,
            [
                "arm", "disarm", "quiesce", "disabled", "release", "take", "rx_epoch", "rx"
            ]
        );
    }
}

#[test]
fn matching_expiry_overrides_latched_end_completion_and_late_service() {
    for now in [101, 1550, 2000] {
        let guard = FakeGuard::default();
        let mut control = Control::new();
        let epoch = control.begin(100);
        guard.arm(epoch, 1550).unwrap();
        guard.on_interrupt();
        assert!(!guard_expired(Some(&guard), OperationEpoch(0)));
        control.signal(epoch, StopOutcome::Normal); // Model END + DISABLED.
        control.active.as_mut().unwrap().guard_expired = disarm_completion(Some(&guard), epoch);
        assert!(guard_expired(Some(&guard), epoch)); // Disarm preserves expiry.
        assert_eq!(control.evaluate(now), TxOutcome::Fault(TxFault::Deadline));
    }
}

#[test]
fn first_completion_origin_survives_repoll_and_late_timeout() {
    for origin in [
        TxCompletionOrigin::RadioIrq,
        TxCompletionOrigin::TaskService,
    ] {
        let mut control = Control::new();
        let epoch = control.begin(100);
        let stop = observe_tx_event(control.active.as_mut().unwrap(), None, origin, |hook| {
            hook();
            Some(StopOutcome::Normal)
        })
        .unwrap();
        control.signal(epoch, stop);
        assert_eq!(control.evaluate(101), TxOutcome::PhysicalComplete);
        // An Idle driver can return a retained stop without invoking the predicate.
        let _ = observe_tx_event(
            control.active.as_mut().unwrap(),
            None,
            TxCompletionOrigin::TaskService,
            |_| Some(StopOutcome::Normal),
        );
        let outcome = control.evaluate(1550);
        assert_eq!(outcome, TxOutcome::Fault(TxFault::TimedOut));
        let report = control.finish(outcome);
        assert_eq!(control.report(epoch), report);
    }
}

fn arm_flight(
    control: &mut Control,
    provider: Option<&dyn TxDeadlineGuard>,
) -> Result<(), TxFault> {
    let flight = control.active.as_mut().unwrap();
    let epoch = flight.epoch;
    arm_before_launch(provider, epoch, flight.deadline_us, |armed| {
        assert_eq!(flight.epoch, epoch);
        flight.guarded_completion_retention = armed.0;
    })
}

fn complete_flight(
    control: &mut Control,
    provider: Option<&dyn TxDeadlineGuard>,
    origin: TxCompletionOrigin,
    stop: StopOutcome,
) {
    let flight = control.active.as_mut().unwrap();
    let epoch = flight.epoch;
    let observed = observe_tx_event(flight, provider, origin, |hook| {
        hook();
        Some(stop)
    })
    .unwrap();
    control.signal(epoch, observed);
}

#[test]
fn explicit_successful_arm_retains_both_completion_origins_at_and_after_cutoff() {
    for origin in [
        TxCompletionOrigin::RadioIrq,
        TxCompletionOrigin::TaskService,
    ] {
        for now in [499, 500, 501, 10_000] {
            let guard = FakeGuard::default();
            let mut control = Control::new();
            let epoch = control.begin_until(100, 500);
            assert!(
                !control
                    .active
                    .as_ref()
                    .unwrap()
                    .guarded_completion_retention
            );
            arm_flight(&mut control, Some(&guard)).unwrap();
            assert!(
                control
                    .active
                    .as_ref()
                    .unwrap()
                    .guarded_completion_retention
            );
            assert_eq!(guard.0.lock().unwrap().calls, ["arm"]);
            complete_flight(&mut control, Some(&guard), origin, StopOutcome::Normal);
            assert_eq!(control.evaluate(now), TxOutcome::PhysicalComplete);
            // Model the unchanged service restoration and final expiry query.
            disarm_before_restore(Some(&guard), || {});
            control.active.as_mut().unwrap().query_expiry(Some(&guard));
            assert_eq!(control.evaluate(now), TxOutcome::PhysicalComplete);
            let report = control.finish(TxOutcome::PhysicalComplete);
            assert_eq!(report.epoch, epoch);
            assert_eq!(
                guard.0.lock().unwrap().calls,
                ["arm", "expired", "disarm", "expired", "disarm", "expired",]
            );
        }
    }
}

#[test]
fn absent_and_unarmed_providers_cannot_authorize_late_completion() {
    for origin in [
        TxCompletionOrigin::RadioIrq,
        TxCompletionOrigin::TaskService,
    ] {
        let retaining = FakeGuard::default();
        for (provider, armed) in [
            (None, true),
            (Some(&retaining as &dyn TxDeadlineGuard), false),
        ] {
            let mut control = Control::new();
            let epoch = control.begin_until(100, 500);
            if armed {
                arm_flight(&mut control, provider).unwrap();
            } else {
                // Even an actual provider arm outside the flight orchestration
                // cannot grant this flight a witness from pointer presence.
                retaining.arm(epoch, 500).unwrap();
            }
            complete_flight(&mut control, provider, origin, StopOutcome::Normal);
            assert!(
                !control
                    .active
                    .as_ref()
                    .unwrap()
                    .guarded_completion_retention
            );
            assert_eq!(control.evaluate(500), TxOutcome::Fault(TxFault::TimedOut));
            assert_eq!(control.evaluate(501), TxOutcome::Fault(TxFault::TimedOut));
        }
    }
}

#[test]
fn retained_completion_finalizes_restoration_faults_and_expiry_before_publication() {
    for origin in [
        TxCompletionOrigin::RadioIrq,
        TxCompletionOrigin::TaskService,
    ] {
        for restoration_fault in [
            Some(TxFault::PowerCycled),
            Some(TxFault::ReceiverUnavailable),
            Some(TxFault::RxEpochOverflow),
            None,
        ] {
            for expired_after_restore in [false, true] {
                let guard = FakeGuard::default();
                let mut control = Control::new();
                let epoch = control.begin_until(100, 500);
                arm_flight(&mut control, Some(&guard)).unwrap();
                {
                    let mut state = guard.0.lock().unwrap();
                    state
                        .expiry_samples
                        .extend([false, false, expired_after_restore]);
                }
                complete_flight(&mut control, Some(&guard), origin, StopOutcome::Normal);
                let proposed = control.evaluate(10_000);
                assert_eq!(proposed, TxOutcome::PhysicalComplete);
                // Supply the restoration result without MMIO. Execute the same
                // production arbitration as service, then publish its result.
                let restored = disarm_before_restore(Some(&guard), || restoration_fault);
                let flight = control.active.as_mut().unwrap();
                let expired = flight.query_expiry(Some(&guard));
                let outcome =
                    finalize_after_restore(proposed, restored, expired || flight.guard_expired);
                let expected = if expired_after_restore {
                    TxOutcome::Fault(TxFault::Deadline)
                } else {
                    restoration_fault.map_or(TxOutcome::PhysicalComplete, TxOutcome::Fault)
                };
                let report = control.finish(outcome);
                assert_eq!(report.epoch, epoch);
                assert_eq!(report.outcome, expected);
                assert!(control.active.is_none());
                assert_eq!(control.report(epoch), report);
                assert_eq!(
                    guard.0.lock().unwrap().calls,
                    ["arm", "expired", "disarm", "expired", "disarm", "expired",]
                );
            }
        }
    }
}

#[test]
fn successful_restoration_does_not_promote_strict_late_completion() {
    for origin in [
        TxCompletionOrigin::RadioIrq,
        TxCompletionOrigin::TaskService,
    ] {
        let mut control = Control::new();
        let epoch = control.begin_until(100, 500);
        arm_flight(&mut control, None).unwrap();
        complete_flight(&mut control, None, origin, StopOutcome::Normal);
        let proposed = control.evaluate(500);
        assert_eq!(proposed, TxOutcome::Fault(TxFault::TimedOut));
        let restored = disarm_before_restore(None, || None);
        let flight = control.active.as_mut().unwrap();
        let expired = flight.query_expiry(None);
        let outcome = finalize_after_restore(proposed, restored, expired || flight.guard_expired);
        let report = control.finish(outcome);
        assert_eq!(report.epoch, epoch);
        assert_eq!(report.outcome, TxOutcome::Fault(TxFault::TimedOut));
        assert_eq!(control.report(epoch), report);
    }
}

#[test]
fn failed_arm_never_grants_a_witness() {
    for error in [
        DeadlineGuardError::Unavailable,
        DeadlineGuardError::Expired,
        DeadlineGuardError::HardwareFault,
    ] {
        let guard = FakeGuard::default();
        guard.0.lock().unwrap().error = Some(error);
        let mut control = Control::new();
        control.begin_until(100, 500);
        assert_eq!(
            arm_flight(&mut control, Some(&guard)),
            Err(super::guard_fault(error))
        );
        assert!(
            !control
                .active
                .as_ref()
                .unwrap()
                .guarded_completion_retention
        );
        assert_eq!(guard.0.lock().unwrap().calls, ["arm"]);
        disarm_before_restore(Some(&guard), || {});
        assert_eq!(
            control
                .finish(TxOutcome::Fault(super::guard_fault(error)))
                .outcome,
            TxOutcome::Fault(super::guard_fault(error))
        );
    }
}

#[test]
fn opted_in_flight_still_requires_current_normal_completion() {
    for evidence in 0..3 {
        let guard = FakeGuard::default();
        let mut control = Control::new();
        let epoch = control.begin_until(100, 500);
        arm_flight(&mut control, Some(&guard)).unwrap();
        if evidence == 1 {
            // Hook without the driver's normal quiescence signal is insufficient.
            let _ = observe_tx_event(
                control.active.as_mut().unwrap(),
                Some(&guard),
                TxCompletionOrigin::TaskService,
                |before| {
                    before();
                    None
                },
            );
        } else if evidence == 2 {
            assert_eq!(control.evaluate(499), TxOutcome::Pending);
            control.signal(OperationEpoch(0), StopOutcome::Normal);
            assert_eq!(control.evaluate(499), TxOutcome::Pending);
            control.signal(epoch, StopOutcome::Normal); // No current completion hook.
        } else {
            assert_eq!(control.evaluate(499), TxOutcome::Pending);
        }
        assert_eq!(control.evaluate(500), TxOutcome::Fault(TxFault::TimedOut));
    }
}

#[test]
fn expiry_at_each_existing_query_and_disarm_race_overrides_completion() {
    for origin in [
        TxCompletionOrigin::RadioIrq,
        TxCompletionOrigin::TaskService,
    ] {
        for samples in [
            [true, false, false],
            [false, true, false],
            [false, false, true],
        ] {
            let guard = FakeGuard::default();
            let mut control = Control::new();
            control.begin_until(100, 500);
            arm_flight(&mut control, Some(&guard)).unwrap();
            guard.0.lock().unwrap().expiry_samples.extend(samples);
            complete_flight(&mut control, Some(&guard), origin, StopOutcome::Normal);
            let tentative = control.evaluate(500);
            assert_eq!(
                tentative,
                if samples[0] || samples[1] {
                    TxOutcome::Fault(TxFault::Deadline)
                } else {
                    TxOutcome::PhysicalComplete
                }
            );
            disarm_before_restore(Some(&guard), || {});
            let flight = control.active.as_mut().unwrap();
            let expired = flight.query_expiry(Some(&guard));
            let outcome = finalize_after_restore(tentative, None, expired || flight.guard_expired);
            assert_eq!(outcome, TxOutcome::Fault(TxFault::Deadline));
            assert_eq!(
                control.finish(outcome).outcome,
                TxOutcome::Fault(TxFault::Deadline)
            );
        }
        let guard = FakeGuard::default();
        let mut control = Control::new();
        control.begin_until(100, 500);
        arm_flight(&mut control, Some(&guard)).unwrap();
        guard.0.lock().unwrap().expire_on_disarm = true;
        complete_flight(&mut control, Some(&guard), origin, StopOutcome::Normal);
        assert_eq!(control.evaluate(500), TxOutcome::Fault(TxFault::Deadline));
    }
}

#[test]
fn retention_preserves_reset_clock_faults_and_new_flight_starts_strict() {
    for fault in [TxFault::PowerCycled, TxFault::ClockRegressed] {
        let guard = FakeGuard::default();
        let mut control = Control::new();
        let epoch = control.begin_until(100, 500);
        arm_flight(&mut control, Some(&guard)).unwrap();
        complete_flight(
            &mut control,
            Some(&guard),
            TxCompletionOrigin::RadioIrq,
            if fault == TxFault::PowerCycled {
                StopOutcome::PowerCycled
            } else {
                StopOutcome::Normal
            },
        );
        if fault == TxFault::PowerCycled {
            control.signal(epoch, StopOutcome::Normal);
        }
        let now = if fault == TxFault::ClockRegressed {
            99
        } else {
            500
        };
        assert_eq!(control.evaluate(now), TxOutcome::Fault(fault));
        // Matching expiry keeps precedence over both reset and regression.
        control.active.as_mut().unwrap().guard_expired = true;
        assert_eq!(control.evaluate(now), TxOutcome::Fault(TxFault::Deadline));
        control.finish(TxOutcome::Fault(TxFault::Deadline));
        let next = control.begin(500);
        assert_ne!(epoch, next);
        assert!(
            !control
                .active
                .as_ref()
                .unwrap()
                .guarded_completion_retention
        );
        complete_flight(
            &mut control,
            None,
            TxCompletionOrigin::TaskService,
            StopOutcome::Normal,
        );
        assert_eq!(control.evaluate(1950), TxOutcome::Fault(TxFault::TimedOut));
    }
}

#[test]
fn successful_arm_with_failed_launch_finishes_fault_and_never_returns_ticket() {
    let guard = FakeGuard::default();
    let mut control = Control::new();
    let epoch = control.begin_until(100, 500);
    let flight = control.active.as_mut().unwrap();
    let result = arm_before_launch(Some(&guard), epoch, 500, |armed| {
        flight.guarded_completion_retention = armed.0;
        Err::<(), _>(TxFault::ReceiverUnavailable) // Driver launch failure model.
    })
    .unwrap();
    assert!(
        control
            .active
            .as_ref()
            .unwrap()
            .guarded_completion_retention
    );
    disarm_before_restore(Some(&guard), || {});
    let fault = result.unwrap_err();
    assert_eq!(
        control.finish(TxOutcome::Fault(fault)).outcome,
        TxOutcome::Fault(TxFault::ReceiverUnavailable)
    );
    assert!(control.active.is_none());
}

#[test]
fn stop_results_without_completion_predicate_do_not_fabricate_origin() {
    for stop in [
        None,
        Some(StopOutcome::Normal),
        Some(StopOutcome::PowerCycled),
    ] {
        let mut control = Control::new();
        let epoch = control.begin(100);
        let observed = observe_tx_event(
            control.active.as_mut().unwrap(),
            None,
            TxCompletionOrigin::TaskService,
            |_| stop,
        );
        if let Some(stop) = observed {
            control.signal(epoch, stop);
        }
        assert!(control.active.as_ref().unwrap().completion.is_none());
    }
}

#[test]
fn completion_observation_does_not_erase_reset_signal_precedence() {
    let mut control = Control::new();
    let epoch = control.begin(100);
    let stop = observe_tx_event(
        control.active.as_mut().unwrap(),
        None,
        TxCompletionOrigin::RadioIrq,
        |hook| {
            hook();
            Some(StopOutcome::PowerCycled)
        },
    )
    .unwrap();
    control.signal(epoch, stop);
    control.signal(epoch, StopOutcome::Normal);
    let outcome = control.evaluate(101);
    assert_eq!(outcome, TxOutcome::Fault(TxFault::PowerCycled));
    assert_eq!(control.finish(outcome).outcome, outcome);
}

#[test]
fn event_and_post_restore_queries_latch_only_observed_expiry_in_order() {
    // True at initial sample, at completion/disarm, or only after restoration.
    for samples in [
        [true, false, false],
        [false, true, false],
        [false, false, true],
        [false, false, false],
    ] {
        let guard = FakeGuard::default();
        let mut control = Control::new();
        let epoch = control.begin(100);
        guard.arm(epoch, 1550).unwrap();
        guard.0.lock().unwrap().expiry_samples.extend(samples);
        let stop = observe_tx_event(
            control.active.as_mut().unwrap(),
            Some(&guard),
            TxCompletionOrigin::RadioIrq,
            |hook| {
                hook();
                guard.0.lock().unwrap().calls.push("stop_release");
                Some(StopOutcome::Normal)
            },
        )
        .unwrap();
        control.signal(epoch, stop);
        disarm_before_restore(Some(&guard), || {
            guard.0.lock().unwrap().calls.push("restore")
        });
        control.active.as_mut().unwrap().query_expiry(Some(&guard));
        let outcome = control.evaluate(101);
        let report = control.finish(outcome);
        assert_eq!(report.epoch, epoch);
        assert_eq!(
            outcome,
            if samples.contains(&true) {
                TxOutcome::Fault(TxFault::Deadline)
            } else {
                TxOutcome::PhysicalComplete
            }
        );
        assert_eq!(
            guard.0.lock().unwrap().calls,
            [
                "arm",
                "expired",
                "disarm",
                "expired",
                "stop_release",
                "disarm",
                "restore",
                "expired"
            ]
        );
    }
}

#[test]
fn cancellation_queries_keep_short_circuit_and_disarm_expiry_evidence() {
    for (initial, latched, at_disarm) in [
        (true, false, false),
        (false, true, false),
        (false, false, true),
        (false, false, false),
    ] {
        let guard = FakeGuard::default();
        let mut control = Control::new();
        let epoch = control.begin(100);
        guard.arm(epoch, 1550).unwrap();
        {
            let mut state = guard.0.lock().unwrap();
            state.expired = initial;
            state.expire_on_disarm = at_disarm;
        }
        let flight = control.active.as_mut().unwrap();
        flight.guard_expired = latched;
        let expired = flight.query_expiry(Some(&guard)) || flight.guard_expired;
        restore_current(true, Some(&guard), || {
            guard.0.lock().unwrap().calls.push("restore")
        })
        .unwrap();
        let expired = expired || flight.query_expiry(Some(&guard));
        let report = control.finish(TxOutcome::Fault(if expired {
            TxFault::Deadline
        } else {
            TxFault::Cancelled
        }));
        assert_eq!(
            report.outcome == TxOutcome::Fault(TxFault::Deadline),
            initial || latched || at_disarm
        );
        let mut calls = std::vec!["arm", "expired", "disarm", "restore"];
        if !initial && !latched {
            calls.push("expired");
        }
        assert_eq!(guard.0.lock().unwrap().calls, calls);
    }
}

#[test]
fn retained_old_report_and_unknown_epoch_do_not_leak_new_flight_evidence() {
    let mut control = Control::new();
    let old = control.begin(100);
    let _ = observe_tx_event(
        control.active.as_mut().unwrap(),
        None,
        TxCompletionOrigin::RadioIrq,
        |hook| {
            hook();
            Some(StopOutcome::Normal)
        },
    );
    let old_report = control.finish(TxOutcome::Fault(TxFault::Cancelled));
    let current = control.begin(200);
    control.active.as_mut().unwrap().guard_expired = true;
    assert_eq!(control.report(old), old_report);
    assert_eq!(control.report(current).outcome, TxOutcome::Pending);
    assert_eq!(control.clock_us, 200);
    control.finish(TxOutcome::Fault(TxFault::Deadline));
    assert_eq!(
        control.report(old).outcome,
        TxOutcome::Fault(TxFault::StaleEpoch)
    );
}

#[test]
fn wait_propagates_full_retained_report_without_servicing_new_flight() {
    use core::future::Future;
    let model = WaitModel::new();
    let old = OperationEpoch(1);
    model.irq(old, StopOutcome::Normal);
    model
        .control
        .borrow_mut()
        .active
        .as_mut()
        .unwrap()
        .guard_expired = true;
    let retained = model
        .control
        .borrow_mut()
        .finish(TxOutcome::Fault(TxFault::Deadline));
    let current = model.control.borrow_mut().begin(200);
    model.now.set(10_000); // Would time out the newer flight if serviced.
    let (_, waker) = model_waker();
    let mut future = core::pin::pin!(super::wait_with(
        model.endpoint(old),
        || model.clock(),
        || model.fallback()
    ));
    assert_eq!(
        future
            .as_mut()
            .poll(&mut core::task::Context::from_waker(&waker)),
        Poll::Ready(retained)
    );
    assert!(model.control.borrow().matches(current));
    assert_eq!(model.control.borrow().clock_us, 200);
    assert_eq!(model.cancels.get(), 0);
}

#[test]
fn provider_expiry_without_physical_completion_is_a_deadline_fault() {
    let guard = FakeGuard::default();
    let mut control = Control::new();
    let epoch = control.begin(100);
    guard.arm(epoch, 1550).unwrap();
    guard.on_interrupt();
    control.active.as_mut().unwrap().guard_expired = guard_expired(Some(&guard), epoch);
    assert_eq!(control.evaluate(101), TxOutcome::Fault(TxFault::Deadline));
    assert_eq!(control.active.as_ref().unwrap().signal, None);
    assert_eq!(
        control.finish(TxOutcome::Fault(TxFault::Deadline)).epoch,
        epoch
    );
}

#[test]
fn cancellation_and_pending_drop_model_disarm_but_stale_epochs_do_not() {
    // Both real Esb::cancel and SendTicket::drop reach restore_current.
    // This executes that helper, NOT physical facade/ticket Drop or MMIO.
    for via_pending_drop in [false, true] {
        let guard = FakeGuard::default();
        let mut control = Control::new();
        let old = control.begin(10);
        control.finish(TxOutcome::Fault(TxFault::Cancelled));
        let current = control.begin(20);
        guard.arm(current, 1470).unwrap();
        assert_eq!(
            restore_current::<()>(control.matches(old), Some(&guard), || {
                panic!("stale restore")
            }),
            None
        );
        assert_eq!(guard.0.lock().unwrap().calls, ["arm"]);
        let finished = ticket_finished(control.outcome(current));
        if !via_pending_drop || !finished {
            restore_current(control.matches(current), Some(&guard), || {
                let mut state = guard.0.lock().unwrap();
                assert!(!state.routed);
                state.calls.push("restore");
            })
            .unwrap();
            control.finish(TxOutcome::Fault(TxFault::Cancelled));
        }
        assert_eq!(guard.0.lock().unwrap().calls, ["arm", "disarm", "restore"]);
    }
}

#[test]
fn unguarded_helpers_preserve_legacy_launch_completion_and_timeout_policy() {
    let mut control = Control::new();
    let epoch = control.begin(100);
    assert_eq!(
        arm_before_launch(None, epoch, 1550, |armed| {
            assert!(!armed.0);
            7
        }),
        Ok(7)
    );
    assert!(!disarm_completion(None, epoch));
    control.signal(epoch, StopOutcome::Normal);
    assert_eq!(control.evaluate(101), TxOutcome::PhysicalComplete);
    assert_eq!(control.evaluate(1550), TxOutcome::Fault(TxFault::TimedOut));
    assert_eq!(disarm_before_restore(None, || 8), 8);
}

#[test]
fn completion_and_all_restoration_models_disable_the_route_first() {
    let guard = FakeGuard::default();
    let epoch = OperationEpoch(1);
    guard.arm(epoch, 1550).unwrap();
    assert!(!disarm_completion(Some(&guard), epoch));
    assert!(!guard.0.lock().unwrap().routed);
    for reason in [
        "timeout",
        "launch_error",
        "power_cycle",
        "idle_recovery",
        "dormant_config",
    ] {
        guard.arm(epoch, 1550).unwrap();
        disarm_before_restore(Some(&guard), || {
            let mut state = guard.0.lock().unwrap();
            assert!(!state.routed, "{reason}");
            state.calls.push(reason);
        });
    }
    // Names above model branches; production call sites are source-checked.
}

#[test]
fn receive_controls_reject_exception_before_helper_or_guard() {
    use crate::config::Channel;
    use crate::rx_metadata::{ReceiveControl, SharedReceiverContext};

    let control = RefCell::new(ReceiveControl::new());
    let receiver = RefCell::new(SharedReceiverContext::new(None));
    let _control_loan = control.borrow_mut();
    let _receiver_loan = receiver.borrow_mut();
    for vector in 1..=u8::MAX {
        let Some(active) = VectActive::from(vector) else {
            continue;
        };
        assert_eq!(
            with_thread_context(active, || {
                control.borrow_mut().start(
                    &mut receiver.borrow_mut(),
                    Channel(7),
                    true,
                    false,
                    |_| panic!("exception created guard/start"),
                )
            }),
            Err(TxFault::WrongContext)
        );
        assert_eq!(
            with_thread_context(active, || {
                control
                    .borrow_mut()
                    .stop(false, || panic!("exception disarmed"))
            }),
            Err(TxFault::WrongContext)
        );
        assert_eq!(
            with_thread_context(active, || { control.borrow().epoch(&receiver.borrow()) }),
            Err(TxFault::WrongContext)
        );
    }
}

#[test]
fn every_exception_is_rejected_before_guard_state_or_pool_access() {
    // Model an interrupted task holding the exclusive state/channel borrow.
    // The production safe entrypoints all use this same closure gate; only
    // task_access performs MMIO, and that wrapper is not executed on host.
    let state = RefCell::new(Control::new());
    let borrowed = state.borrow_mut();
    let guard_creations = Cell::new(0);
    for vector in 1..=u8::MAX {
        let Some(active) = VectActive::from(vector) else {
            continue;
        };
        assert_eq!(
            with_thread_context(active, || {
                guard_creations.set(guard_creations.get() + 1);
                state.borrow_mut().begin(100)
            }),
            Err(TxFault::WrongContext),
            "vector {vector}"
        );
    }
    assert_eq!(guard_creations.get(), 0);
    assert!(borrowed.active.is_none());
    assert!(borrowed.last.is_none());
    drop(borrowed);
    assert_eq!(
        with_thread_context(VectActive::ThreadMode, || state.borrow_mut().begin(100)),
        Ok(OperationEpoch(1))
    );
}

#[test]
fn receive_gate_is_checked_again_on_each_poll() {
    let queue_polls = Cell::new(0);
    let poll_queue = || {
        queue_polls.set(queue_polls.get() + 1);
        Poll::<usize>::Pending
    };
    assert_eq!(
        with_thread_context(VectActive::ThreadMode, poll_queue),
        Ok(Poll::Pending)
    );
    for vector in 1..=u8::MAX {
        if let Some(active) = VectActive::from(vector) {
            assert_eq!(
                with_thread_context(active, poll_queue),
                Err(TxFault::WrongContext)
            );
        }
    }
    assert_eq!(queue_polls.get(), 1);
    assert_eq!(
        with_thread_context(VectActive::ThreadMode, poll_queue),
        Ok(Poll::Pending)
    );
    assert_eq!(queue_polls.get(), 2);
}

#[test]
fn wrong_context_diagnostic_does_not_read_or_change_sticky_fault() {
    let sticky = RefCell::new(Some(TxFault::PowerCycled));
    let borrowed = sticky.borrow_mut();
    let reads = Cell::new(0);
    let reported = with_thread_context(VectActive::from(2).expect("NMI"), || {
        reads.set(reads.get() + 1);
        *sticky.borrow()
    })
    .unwrap_or(Some(TxFault::WrongContext));
    assert_eq!(reported, Some(TxFault::WrongContext));
    assert_eq!(reads.get(), 0);
    assert_eq!(*borrowed, Some(TxFault::PowerCycled));
    drop(borrowed);
    assert_eq!(
        with_thread_context(VectActive::ThreadMode, || *sticky.borrow()),
        Ok(Some(TxFault::PowerCycled))
    );
}

#[test]
fn wrong_context_is_nonterminal_and_leaves_pending_tx_cancellable() {
    let mut control = Control::new();
    let epoch = control.begin(100);
    let active = VectActive::from(2).expect("NMI");
    let outcome = with_thread_context(active, || {
        control.finish(TxOutcome::Fault(TxFault::Cancelled)).outcome
    })
    .unwrap_or_else(TxOutcome::Fault);
    assert_eq!(outcome, TxOutcome::Fault(TxFault::WrongContext));
    assert!(!ticket_finished(outcome));
    assert!(!ticket_finished(TxOutcome::Pending));
    assert!(control.matches(epoch));
    assert!(control.last.is_none());
    let cancelled = with_thread_context(VectActive::ThreadMode, || {
        control.finish(TxOutcome::Fault(TxFault::Cancelled))
    })
    .expect("task cancellation");
    assert!(ticket_finished(cancelled.outcome));
    assert!(ticket_finished(TxOutcome::PhysicalComplete));
    assert_eq!(control.outcome(epoch), cancelled.outcome);
}

#[test]
fn idle_send_signal_and_service_publication_are_distinct() {
    let mut control = Control::new();
    let epoch = control.begin(100);
    assert_eq!(control.can_begin(101), Err(Error::Busy));
    assert_eq!(control.evaluate(101), TxOutcome::Pending);
    control.signal(epoch, StopOutcome::Normal);
    assert_eq!(control.outcome(epoch), TxOutcome::Pending);
    assert_eq!(control.evaluate(102), TxOutcome::PhysicalComplete);
    let report = control.finish(TxOutcome::PhysicalComplete);
    assert_eq!(report.epoch, epoch);
    assert_eq!(control.outcome(epoch), TxOutcome::PhysicalComplete);
    assert_eq!(control.can_begin(103), Ok(()));
}

#[test]
fn deadline_is_exclusive_and_late_physical_signal_is_not_success() {
    for signal in [None, Some(StopOutcome::Normal)] {
        let mut control = Control::new();
        let epoch = control.begin(0);
        assert_eq!(control.evaluate(SEND_DEADLINE_US - 1), TxOutcome::Pending);
        if let Some(stop) = signal {
            control.signal(epoch, stop);
        }
        assert_eq!(
            control.evaluate(SEND_DEADLINE_US),
            TxOutcome::Fault(TxFault::TimedOut)
        );
    }
}

#[test]
fn cancelled_or_completed_epochs_cannot_complete_or_cancel_new_send() {
    for terminal in [
        TxOutcome::PhysicalComplete,
        TxOutcome::Fault(TxFault::Cancelled),
        TxOutcome::Fault(TxFault::TimedOut),
    ] {
        let mut control = Control::new();
        let old = control.begin(10);
        control.finish(terminal);
        let current = control.begin(20);
        assert_ne!(old, current);
        assert!(!control.matches(old));
        control.signal(old, StopOutcome::Normal);
        assert_eq!(control.evaluate(21), TxOutcome::Pending);
        assert_eq!(control.outcome(current), TxOutcome::Pending);
        control.signal(current, StopOutcome::Normal);
        control.finish(TxOutcome::PhysicalComplete);
        assert_eq!(control.outcome(old), TxOutcome::Fault(TxFault::StaleEpoch));
    }
}

#[test]
fn reset_and_clock_faults_never_become_physical_success() {
    let mut control = Control::new();
    let epoch = control.begin(100);
    control.signal(epoch, StopOutcome::PowerCycled);
    control.signal(epoch, StopOutcome::Normal);
    assert_eq!(
        control.evaluate(101),
        TxOutcome::Fault(TxFault::PowerCycled)
    );
    control.finish(TxOutcome::Fault(TxFault::PowerCycled));
    let next = control.begin(200);
    control.signal(next, StopOutcome::Normal);
    assert_eq!(
        control.evaluate(199),
        TxOutcome::Fault(TxFault::ClockRegressed)
    );
}

#[test]
fn epochs_and_deadline_clock_never_wrap_or_accept_unknown_generation() {
    let mut control = Control::new();
    assert_eq!(
        control.outcome(OperationEpoch(0)),
        TxOutcome::Fault(TxFault::StaleEpoch)
    );
    assert_eq!(control.can_begin(u64::MAX), Err(Error::InvalidParam));
    control.sequence = u64::MAX;
    assert_eq!(control.can_begin(0), Err(Error::NotReady));
    control.sequence = 0;
    control.clock_us = 10;
    assert_eq!(control.can_begin(9), Err(Error::InvalidParam));
}

#[test]
fn shared_pool_preserves_received_handle_during_software_tx_claim() {
    // Software pool transitions only: no RADIO registers, consuming
    // driver conversions, actual DMA, or ticket Drop are executed here.
    let pool = PacketPool::<2, 16>::new();
    assert!(pool.rx_to_dma(0));
    unsafe {
        pool.header_mut(0).length = 3;
        pool.buf_mut(0)[4..7].copy_from_slice(&[10, 20, 30]);
    }
    pool.rx_complete(0, None);
    let rx = ReceivedPacket::from_pool(&pool, pool.try_receive_rx().expect("received packet"));
    let tx = pool.alloc_tx().expect("other free buffer");
    assert_ne!(tx, rx.index());
    unsafe {
        pool.buf_mut(tx)[4..7].copy_from_slice(&[40, 50, 60]);
    }
    pool.claim_allocated_tx(tx);
    assert_eq!(rx.payload(), &[10, 20, 30]);
    pool.release_tx(tx);
    assert!(pool.rx_to_dma(tx));
    assert_eq!(rx.payload(), &[10, 20, 30]);
    pool.release_tx(tx);
    drop(rx);
    assert!(pool.rx_to_dma(0));
    pool.release_tx(0);
}
