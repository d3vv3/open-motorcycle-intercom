//! Pure Rust ESB (Enhanced ShockBurst) for nRF52, built on Embassy async.
//!
//! This scoped fork supports only the NoAck profile. General ACK support and
//! MPSL are unsupported; see README_UPSTREAM.md and UPSTREAM.md. Drivers return
//! masked and require static placement, IRQ setup, and unsafe activation.
//! `Esb` owns exclusive NoAck role conversion and caller-serviced send tickets;
//! it does not provide runtime timer wiring or hardware deadline enforcement.
//!
//! # Inherited Upstream Features (Not Supported In Full)
//!
//! - PTX (Primary Transmitter) and PRX (Primary Receiver) roles
//! - ACK with payload (bidirectional data)
//! - Multi-pipe support (up to 8 pipes)
//! - Retransmission with configurable attempts
//! - Embassy async API (`send().await`, `receive().await`)
//! - Suspend/resume for MPSL timeslots and BLE/ESB hot-switching
//!
//! # Chip selection
//!
//! Only the nRF52840 is supported; the `nrf52840` feature is on by default.
//!
//! # Timer selection
//!
//! Timer peripheral is selected via generics at init time, not feature gates.
//! TIMER0 is reserved for MPSL. Use TIMER1–TIMER4.

#![no_std]

// Chip feature guard. Host-side unit tests intentionally compile without a chip.
#[cfg(all(not(test), not(feature = "nrf52840")))]
compile_error!("The nrf52840 chip feature must be enabled");

pub mod addresses;
pub mod config;
pub mod error;
pub mod esb;
pub use esb::{
    CompletionPolicy, DeadlineGuardError, Esb, OperationEpoch, SendTicket, TxCompletionOrigin,
    TxDeadlineGuard, TxEndCapture, TxEndCaptureReason, TxFault, TxLaunch, TxObservations,
    TxOutcome, TxReport,
};
pub mod header;
pub mod payload;
mod rx_metadata;
pub use rx_metadata::{RxEpoch, RxMetadata};
pub(crate) mod radio;
pub mod state_machine;
pub mod suspend;
pub mod timer;
pub mod transport;

// Re-export driver types from isr module
pub mod isr;

/// Define RADIO and TIMER interrupt handlers for an ESB driver reference.
///
/// The first argument may be `static mut Option<&'static Esb<_>>` for the owning
/// facade (bind only the stable outer owner), or `static mut Option<&'static EsbPtx<_>>`
/// for standalone PTX, or
/// `static mut Option<&'static EsbPrx<_>>`. The second argument is the timer
/// interrupt name, for example `TIMER1`.
///
/// This macro is intended for `cortex-m-rt` style examples. Applications using
/// a different interrupt binding model can call `on_radio_interrupt()` and
/// `on_timer_interrupt()` directly from their own handlers.
#[macro_export]
macro_rules! esb_interrupts {
    ($driver_ref:ident, $timer_interrupt:ident $(,)?) => {
        #[cortex_m_rt::interrupt]
        fn RADIO() {
            if let Some(driver) = unsafe { $driver_ref } {
                unsafe {
                    driver.on_radio_interrupt();
                }
            }
        }

        #[cortex_m_rt::interrupt]
        fn $timer_interrupt() {
            if let Some(driver) = unsafe { $driver_ref } {
                unsafe {
                    driver.on_timer_interrupt();
                }
            }
        }
    };
}

/// PTX-specific alias for [`esb_interrupts!`].
#[macro_export]
macro_rules! esb_ptx_interrupts {
    ($driver_ref:ident, $timer_interrupt:ident $(,)?) => {
        $crate::esb_interrupts!($driver_ref, $timer_interrupt);
    };
}

/// PRX-specific alias for [`esb_interrupts!`].
#[macro_export]
macro_rules! esb_prx_interrupts {
    ($driver_ref:ident, $timer_interrupt:ident $(,)?) => {
        $crate::esb_interrupts!($driver_ref, $timer_interrupt);
    };
}

pub(crate) use embassy_nrf::pac;
