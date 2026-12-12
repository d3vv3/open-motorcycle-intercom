//! ARM-private live actor/SPI rendezvous; never entered from IRQ context.

use core::cell::RefCell;
use core::future::{Future, poll_fn};
use core::pin::pin;
use core::sync::atomic::{AtomicBool, Ordering};
use core::task::Poll;
use cortex_m::peripheral::scb::VectActive;
use critical_section::Mutex;
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, signal::Signal};
use openhelmet_firmware::bridge_rpc::{Error, Request, State, Ticket};
use openhelmet_firmware::transport::{thread_access, thread_mode};

static SLOT: Mutex<RefCell<State>> = Mutex::new(RefCell::new(State::inactive()));
static REQUEST_WAKE: Signal<CriticalSectionRawMutex, ()> = Signal::new();
static RESULT_WAKE: Signal<CriticalSectionRawMutex, ()> = Signal::new();
static BRIDGE_INITIALIZED: AtomicBool = AtomicBool::new(false);
static DELIVERY: openhelmet_firmware::bridge_delivery::Coordinator =
    openhelmet_firmware::bridge_delivery::Coordinator::new();

pub(crate) fn bridge_initialized() -> bool {
    BRIDGE_INITIALIZED.load(Ordering::Acquire)
}

pub(crate) fn snapshot() -> Result<openhelmet_firmware::bridge_rpc::Snapshot, Error> {
    access(|state| (state.snapshot(), false), || {})
}

fn vector() -> u16 {
    match cortex_m::peripheral::SCB::vect_active() {
        VectActive::ThreadMode => 0,
        _ => 1,
    }
}

fn access<T>(op: impl FnOnce(&mut State) -> (T, bool), notify: impl FnOnce()) -> Result<T, Error> {
    thread_access(
        vector(),
        || {
            critical_section::with(|cs| {
                let mut state = SLOT.borrow(cs).borrow_mut();
                op(&mut state)
            })
        },
        notify,
    )
    .map_err(|_| Error::WrongContext)
}

async fn wait(signal: &Signal<CriticalSectionRawMutex, ()>) -> Result<(), Error> {
    thread_mode(vector()).map_err(|_| Error::WrongContext)?;
    let mut future = pin!(signal.wait());
    poll_fn(|cx| {
        if thread_mode(vector()).is_err() {
            return Poll::Ready(Err(Error::WrongContext));
        }
        future.as_mut().poll(cx).map(Ok)
    })
    .await
}

/// Unique single initialization lease. Neither endpoint is Copy or Clone.
pub(crate) struct Actor {
    _private: (),
}
pub(crate) struct Server {
    _private: (),
}

impl Actor {
    pub(crate) fn apply_rx(&mut self, request: Result<Request, i32>) -> i32 {
        thread_mode(vector()).expect("RX Bridge thread context");
        DELIVERY.apply(request)
    }
    pub(crate) fn initialize() -> Result<(Self, Server), Error> {
        access(|state| (state.initialize(), false), || {})??;
        Ok((Self { _private: () }, Server { _private: () }))
    }
}

#[path = "bridge_rpc_call.rs"]
mod call;

impl Server {
    pub(crate) fn coordinator(&self) -> &'static openhelmet_firmware::bridge_delivery::Coordinator {
        &DELIVERY
    }
    pub(crate) fn mark_bridge_initialized(&mut self) {
        DELIVERY.initialize();
        assert!(
            !BRIDGE_INITIALIZED.swap(true, Ordering::Release),
            "duplicate Bridge owner"
        );
    }
    pub(crate) fn execute(&mut self) -> Result<bool, Error> {
        let Some((ticket, request)) = access(|state| (state.claim(), false), || {})? else {
            return Ok(false);
        };
        // Owned request and ticket only: no SLOT loan or CS spans Bridge work.
        let result = DELIVERY.apply(Ok(request));
        access(
            |state| {
                let completion = state.complete(ticket, result);
                let wake = matches!(completion, Ok(true));
                (completion, wake)
            },
            || RESULT_WAKE.signal(()),
        )??;
        Ok(true)
    }
    /// One server waiter; a wake is only a hint, never a result or a claim.
    pub(crate) async fn wait(&mut self) -> Result<(), Error> {
        wait(&REQUEST_WAKE).await
    }
}
