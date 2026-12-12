//! Pure Rust ESB (Enhanced ShockBurst) for nRF52, built on Embassy async.
//!
//! This scoped fork supports only the NoAck profile. General ACK support and
//! MPSL are unsupported. Drivers return
//! masked and require static placement, IRQ setup, and unsafe activation.
//! `Esb` owns exclusive NoAck role conversion and caller-serviced send tickets;
//! it does not provide runtime timer wiring or hardware deadline enforcement.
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
pub mod timer;
pub mod transport;

// Re-export driver types from isr module
pub mod isr;

pub(crate) use embassy_nrf::pac;
