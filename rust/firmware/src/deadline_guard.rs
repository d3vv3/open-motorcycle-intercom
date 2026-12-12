//! ARM-private TIMER4/PPI owner. Scheduled TX is installed, never called by RX.

use core::cell::RefCell;
use core::ptr::NonNull;
use critical_section::Mutex;
use embassy_nrf::interrupt::typelevel::{Interrupt, RADIO, TIMER4};
use embassy_nrf::ppi::{Ppi, PpiGroup, Task};
use embassy_nrf::timer::{Frequency, Timer};
use embassy_nrf::{Peri, pac, peripherals};
use embassy_nrf_esb::{
    CompletionPolicy as VendorCompletionPolicy, DeadlineGuardError, OperationEpoch,
    TxDeadlineGuard, TxLaunch,
};
use nrf_embassy_firmware::deadline::{Error, Registers, State};

use crate::shared_clock::SharedClock;

/// Unique deadline leases moved together into the same static owner.
pub(crate) struct Resources {
    pub(crate) timer: Peri<'static, peripherals::TIMER4>,
    pub(crate) ch3: Peri<'static, peripherals::PPI_CH3>,
    pub(crate) ch4: Peri<'static, peripherals::PPI_CH4>,
    pub(crate) group0: Peri<'static, peripherals::PPI_GROUP0>,
}

struct Hardware {
    timer: Timer<'static>,
    cutoff: Ppi<'static, peripherals::PPI_CH3, 1, 2>,
    _start: Ppi<'static, peripherals::PPI_CH4, 1, 1>,
    group: PpiGroup<'static, peripherals::PPI_GROUP0>,
    disable: Task<'static>,
}

impl Registers for Hardware {
    fn pair(&mut self) -> Option<(u32, u64)> {
        // Conservative early mapping: T4 capture precedes T0 capture/extension.
        let raw = self.timer.cc(3).capture();
        let now = SharedClock::read_static().ok()?;
        let pair = (raw, u64::try_from(now).ok()?);

        Some(pair)
    }
    fn group_off(&mut self) {
        self.group.disable_all();
        let _ = pac::PPI.chen().read();
    }
    fn group_on(&mut self) {
        self.group.enable_all();
        let _ = pac::PPI.chen().read();
    }
    fn group_enabled(&mut self) -> bool {
        pac::PPI.chen().read().ch(4)
    }
    fn cutoff_route(&mut self, enabled: bool) {
        if enabled {
            self.cutoff.enable();
        } else {
            self.cutoff.disable();
        }
        let _ = pac::PPI.chen().read();
    }
    fn deadline_interrupt(&mut self, enabled: bool) {
        if enabled {
            pac::TIMER4.intenset().write(|w| w.set_compare(0, true));
        } else {
            pac::TIMER4
                .intenclr()
                .write_value(pac::timer::regs::Int(0xffff_ffff));
        }
    }
    fn clear_pending(&mut self) {
        TIMER4::unpend();
    }
    fn event(&mut self, index: usize) -> bool {
        pac::TIMER4.events_compare(index).read() != 0
    }
    fn clear_event(&mut self, index: usize) {
        self.timer.cc(index).clear_events();
    }
    fn write_cc(&mut self, index: usize, raw: u32) {
        self.timer.cc(index).write(raw);
    }
    fn read_cc(&mut self, index: usize) -> u32 {
        self.timer.cc(index).read()
    }
    fn radio_disable(&mut self) {
        // Only overdue/fault cutoff, never CPU TXEN. DMA stays with the facade.
        self.disable.trigger();
        cortex_m::asm::dsb();
    }
}

struct Owner {
    hardware: Hardware,
    state: State<OperationEpoch>,
}

impl Drop for Owner {
    fn drop(&mut self) {
        self.state.disarm(&mut self.hardware);

        TIMER4::disable();
        TIMER4::unpend();
        // Hardware's Timer lease Drop stops the counter only at owner teardown.
    }
}
static OWNER: Mutex<RefCell<Option<Owner>>> = Mutex::new(RefCell::new(None));
pub(crate) struct Provider;
static PROVIDER: Provider = Provider;

fn with_owner<R>(f: impl FnOnce(&mut Owner) -> R) -> R {
    use cortex_m::peripheral::scb::{Exception, VectActive};
    // PRIMASK cannot serialize NMI/HardFault. Contract violations fail-stop
    // before taking CS or a state loan; no facade/actor call is made here.
    assert!(!matches!(
        cortex_m::peripheral::SCB::vect_active(),
        VectActive::Exception(Exception::NonMaskableInt | Exception::HardFault)
    ));
    critical_section::with(|cs| {
        let mut owner = OWNER.borrow(cs).borrow_mut();
        f(owner.as_mut().expect("deadline owner installed"))
    })
}

fn error(error: Error) -> DeadlineGuardError {
    match error {
        Error::Expired => DeadlineGuardError::Expired,
        Error::Unavailable => DeadlineGuardError::Unavailable,
        Error::HardwareFault => DeadlineGuardError::HardwareFault,
    }
}

// SAFETY: same uniquely consumed RADIO as the static facade; raw endpoints are
// private validated MMIO tasks. TIMER4/CH3/CH4/GROUP0 are consumed once and held
// in static CS Mutex/RefCell state. All hooks serialize on one core, never enter
// facade/Runtime/TDMA or poll wakers; NMI/fault use is forbidden. TIMER4/RADIO/T2
// share nonnesting P2. Only arm enables GROUP0; errors disable pending routes
// before returning. IRQ may only pend RADIO after releasing the owner loan.
// Source programming latency and half-wrap stall liveness remain unqualified.
// The strengthened unsafe obligation of guarded completion retention is
// that every successful arm establishes an autonomous current-TX cutoff effective
// no later than the requested monotonic deadline and maintained until completion
// disarm, preserving every reached matching expiry, including disarm/restoration
// races. TIMER4 runs continuously at 1 MHz; pair() captures TIMER4 before reading
// the current SharedClock TIMER0 physical microsecond domain used by admission.
// Adding deadline - now to that earlier TIMER4 capture is a conservative early
// source mapping under the current clock contract, independent of TDMA profiles.
// CC0/CH3 drives RADIO DISABLE and GROUP0 DISABLE; CH3 is outside GROUP0, and only
// arm enables launch gating. The existing disarm samples latched compare expiry
// before clearing events and retains it until the next arm. These source mappings
// and protocol checks do not prove physical propagation latency, clock agreement,
// or expiry preservation in actual hardware races. Hardware qualification of the
// strengthened obligation remains unmet. This feature is for controlled
// experimental validation, not release qualification or an attested timing proof.
unsafe impl TxDeadlineGuard for Provider {
    fn completion_policy(&self) -> VendorCompletionPolicy {
        VendorCompletionPolicy::RetainGuardedCompletion
    }

    fn arm(&self, epoch: OperationEpoch, deadline_us: u64) -> Result<(), DeadlineGuardError> {
        with_owner(|owner| owner.state.arm(&mut owner.hardware, epoch, deadline_us)).map_err(error)
    }
    fn launch(&self, epoch: OperationEpoch) -> Result<TxLaunch, DeadlineGuardError> {
        with_owner(|owner| owner.state.launch(&mut owner.hardware, epoch))
            .map(|()| TxLaunch::Scheduled)
            .map_err(error)
    }
    fn disarm(&self) {
        with_owner(|owner| {
            // Guard routes/expiry first. Compare-event clearing preserves CC2;
            // diagnostic freeze still finishes before the facade restores RX.
            owner.state.disarm(&mut owner.hardware);
        });
    }

    fn expired(&self, epoch: OperationEpoch) -> bool {
        with_owner(|owner| owner.state.expired(&mut owner.hardware, epoch))
    }
    fn on_interrupt(&self) {
        if with_owner(|owner| owner.state.on_interrupt(&mut owner.hardware)) {
            RADIO::pend();
        }
    }
}

/// Consume the resource bundle by value; all leases remain with one static owner.
pub(crate) fn initialize(
    radio: &Peri<'static, peripherals::RADIO>,
    resources: Resources,
) -> &'static Provider {
    let Resources {
        timer,
        ch3,
        ch4,
        group0,
    } = resources;
    let _same_radio = radio;

    TIMER4::disable();
    TIMER4::unpend();
    // Neutralize inherited owned routes before changing timer/group/endpoints.
    pac::PPI.chenclr().write(|w| {
        w.set_ch(3, true);
        w.set_ch(4, true);
    });
    let _ = pac::PPI.chen().read();
    pac::PPI.fork(4).tep().write_value(0);
    pac::TIMER4
        .intenclr()
        .write_value(pac::timer::regs::Int(0xffff_ffff));
    // No steal, clone or task getter: borrow the real RADIO token only during
    // private endpoint validation, then let the caller move it into Esb.
    let txen_ptr = NonNull::new(pac::RADIO.tasks_txen().as_ptr()).expect("RADIO TXEN pointer");
    let disable_ptr =
        NonNull::new(pac::RADIO.tasks_disable().as_ptr()).expect("RADIO DISABLE pointer");
    assert_eq!(txen_ptr.as_ptr() as usize, 0x4000_1000);
    assert_eq!(disable_ptr.as_ptr() as usize, 0x4000_1010);
    // SAFETY: validated nRF52840 TASKS registers of the borrowed unique RADIO.
    let txen = unsafe { Task::new_unchecked(txen_ptr) };
    let disable = unsafe { Task::new_unchecked(disable_ptr) };
    let timer = Timer::new(timer);
    timer.set_frequency(Frequency::F1MHz);
    pac::TIMER4
        .shorts()
        .write_value(pac::timer::regs::Shorts(0));
    let mut group = PpiGroup::new(group0);
    let mut start = Ppi::new_one_to_one(ch4, timer.cc(1).event_compare(), txen);
    start.disable();
    group.add_channel(&start); // CH3 deliberately outside the group.
    group.disable_all();
    let mut cutoff = Ppi::new_one_to_two(
        ch3,
        timer.cc(0).event_compare(),
        disable,
        group.task_disable_all(),
    );
    cutoff.disable();

    let mut hardware = Hardware {
        timer,
        cutoff,
        _start: start,
        group,
        disable,
    };
    let mut state = State::new();
    state.disarm(&mut hardware);
    hardware.timer.start(); // Continuous 32-bit 1 MHz, no runtime CLR/STOP.
    critical_section::with(|cs| {
        let mut owner = OWNER.borrow(cs).borrow_mut();
        assert!(owner.is_none(), "deadline tokens consumed exactly once");
        *owner = Some(Owner { hardware, state });
    });
    &PROVIDER
}

/// Called only after the exact static facade IRQ reference is published.
pub(crate) fn enable_irq() {
    use embassy_nrf::interrupt::Priority;
    TIMER4::set_priority(Priority::P2);
    TIMER4::unpend();
    // SAFETY: custom vector bound, static owner/facade installed, compares masked.
    unsafe {
        TIMER4::enable();
    }
}
