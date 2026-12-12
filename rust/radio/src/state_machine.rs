//! ESB PTX and PRX state machines.
//!
//! Implements the ESB protocol state machines for Primary Transmitter (PTX)
//! and Primary Receiver (PRX) roles. All state machine logic runs in a single
//! ISR context (RADIO ISR) - the TIMER ISR only sets a flag and pends the
//! RADIO ISR (R9). The exclusive owning facade also processes TX events and
//! quiescent role transitions in task context with both IRQs/PRIMASK masked.
//!
//! The state machines are pure event processors: they receive event flags
//! rather than owning shared state. This avoids self-referential struct
//! issues and makes the code testable.
//!
//! Ref: esb-ng `src/irq.rs` lines 155–425.

use crate::error::Error;
use crate::header::EsbHeader;
use crate::payload::PacketPool;
use crate::radio::{EsbRadio, RxResult, StopOutcome};
use crate::timer::EsbTimer;
use crate::timer::TimerInstance;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum ExclusiveSendError {
    Driver(Error),
    Guard(crate::esb::DeadlineGuardError),
}

/// Exclusive production launch ordering. The caller already owns the DMA claim
/// and has published TxNoAck. Neither failure nor Scheduled releases that claim.
pub(crate) fn prepare_and_launch<C>(
    context: &mut C,
    prepare: impl FnOnce(&mut C),
    launch: impl FnOnce() -> Result<crate::esb::TxLaunch, crate::esb::DeadlineGuardError>,
    launch_cpu: impl FnOnce(&mut C),
) -> Result<(), crate::esb::DeadlineGuardError> {
    prepare(context);
    match launch()? {
        crate::esb::TxLaunch::Cpu => launch_cpu(context),
        crate::esb::TxLaunch::Scheduled => {}
    }
    Ok(())
}

// ---- PTX States ----

/// PTX state machine states.
///
/// Ref: esb-ng `src/irq.rs` lines 17–28.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum StatePtx {
    /// Radio idle — waiting for TX queue entry.
    #[default]
    Idle,
    /// Transmitting a NoAck packet (no ACK expected).
    TxNoAck,
}

// ---- PRX States ----

/// PRX state machine states.
///
/// Ref: esb-ng `src/irq.rs` lines 31–41.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum StatePrx {
    /// Radio idle — not listening.
    #[default]
    Idle,
    /// Listening for incoming packets.
    Receiver,
}

// ---- ISR Event Flags ----

/// Events checked at the start of each ISR invocation.
///
/// Passed to the state machine from the ISR wrapper.
/// Ref: esb-ng `src/irq.rs` lines 105–108.
#[derive(Debug, Clone, Copy)]
pub(crate) struct IsrEvents {
    /// RADIO EVENTS_DISABLED fired.
    pub disabled: bool,
    /// TIMER ISR set the flag and pended RADIO ISR.
    pub timer: bool,
}

impl IsrEvents {
    /// Neither disabled nor timer — user-triggered event.
    pub(crate) fn user_event(self) -> bool {
        !self.disabled && !self.timer
    }
}

/// Result of PTX event handling.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PtxEvent {
    /// No special event — state machine progressed normally.
    None,
    /// Max retransmit attempts reached — packet dropped.
    MaxAttempts,
}

/// Result of PRX event handling.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PrxEvent {
    /// No special event.
    None,
    /// New valid packet received and queued.
    Received,
    /// Duplicate packet detected — ACK sent but no new data.
    Duplicate,
    /// NoAck packet received — queued but no ACK sent.
    ReceivedNoAck,
    /// CRC check failed — radio auto-restarted.
    BadCrc,
}

/// Sentinel value meaning "no active DMA buffer".
const NO_IDX: usize = usize::MAX;

// ---- PTX State Machine ----

/// PTX (Primary Transmitter) state machine.
///
/// Holds radio, timer, and protocol state. All methods are called from
/// ISR context only (R9).
///
/// Ref: esb-ng `src/irq.rs` lines 191–310.
#[allow(dead_code)]
pub(crate) struct PtxStateMachine<T: TimerInstance> {
    pub(crate) radio: EsbRadio,
    pub(crate) timer: EsbTimer<T>,
    state: StatePtx,
    /// 2-bit packet identifier for duplicate detection (incremented per new packet).
    pid: u8,
    /// Current TX packet pool index (IN_DMA while transmitting).
    tx_idx: usize,
    no_ack_completion: Option<StopOutcome>,
}

#[allow(dead_code)]
impl<T: TimerInstance> PtxStateMachine<T> {
    /// Create a new PTX state machine.
    pub(crate) fn new(radio: EsbRadio, timer: EsbTimer<T>) -> Self {
        Self {
            radio,
            timer,
            state: StatePtx::Idle,
            pid: 0,
            tx_idx: NO_IDX,
            no_ack_completion: None,
        }
    }

    /// Get current PTX state.
    pub(crate) fn state(&self) -> StatePtx {
        self.state
    }

    /// Check and clear ISR event flags.
    ///
    /// Returns events with disabled flag from radio, timer flag from caller.
    /// Leave END latched across timer IRQs until quiescence or the next TX handoff.
    /// Ref: esb-ng `src/irq.rs` lines 135–152.
    pub(crate) fn check_events(&mut self, timer_flag: bool) -> IsrEvents {
        let disabled = self.radio.check_disabled_event();
        if disabled {
            self.radio.clear_disabled_event();
        }
        IsrEvents {
            disabled,
            timer: timer_flag,
        }
    }

    /// Exclusive facade disarms its autonomous route before stop/claim release.
    pub(crate) fn handle_radio_event_with_completion<const N: usize, const SIZE: usize>(
        &mut self,
        pool: &PacketPool<N, SIZE>,
        timer_flag: bool,
        before_completion: impl FnOnce(),
    ) -> PtxEvent {
        let evts = self.check_events(timer_flag);

        // If neither disabled nor timer, it's a user-triggered event
        // (e.g., new packet enqueued). Only valid in Idle state.
        if evts.user_event() && self.state != StatePtx::Idle {
            return PtxEvent::None;
        }

        match self.state {
            StatePtx::Idle => PtxEvent::None,

            StatePtx::TxNoAck => {
                // DISABLED alone may be an abort, not a full packet transmission.
                if !no_ack_tx_completed(self.state, evts, self.radio.check_end_event()) {
                    return PtxEvent::None;
                }
                before_completion();
                let stop = self.radio.stop();
                self.radio.finish_tx_no_ack();
                self.release_tx(pool);
                self.advance_pid();
                self.no_ack_completion = Some(stop);
                self.go_idle();
                PtxEvent::None
            }
        }
    }

    /// Transition to idle without dequeuing the next packet.
    fn go_idle(&mut self) {
        self.radio.disable_disabled_interrupt();
        self.state = StatePtx::Idle;
    }

    fn advance_pid(&mut self) {
        self.pid = (self.pid + 1) & 0x03;
    }

    /// Release the current TX buffer back to the pool.
    fn release_tx<const N: usize, const SIZE: usize>(&mut self, pool: &PacketPool<N, SIZE>) {
        if self.tx_idx != NO_IDX {
            pool.release_tx(self.tx_idx);
            self.tx_idx = NO_IDX;
        }
    }

    /// Handle TIMER ISR — clear events, pend RADIO ISR.
    /// Ref: esb-ng `src/irq.rs` lines 49–66.
    pub(crate) fn handle_timer_event(&self) {
        if self.timer.is_retransmit_fired() {
            self.timer.disarm_retransmit();
        }
        if self.timer.is_ack_timeout_fired() {
            self.timer.disarm_ack_timeout();
        }
        pend_radio_isr();
    }

    pub(crate) fn start_exclusive_no_ack_with_launch<const N: usize, const SIZE: usize>(
        &mut self,
        pool: &PacketPool<N, SIZE>,
        pipe: u8,
        payload: &[u8],
        launch: impl FnOnce() -> Result<crate::esb::TxLaunch, crate::esb::DeadlineGuardError>,
    ) -> Result<(), ExclusiveSendError> {
        if self.state != StatePtx::Idle || self.tx_idx != NO_IDX {
            return Err(ExclusiveSendError::Driver(Error::Busy));
        }
        let idx = pool
            .alloc_tx()
            .ok_or(ExclusiveSendError::Driver(Error::TxFull))?;
        let header = unsafe { pool.header_mut(idx) };
        header.pipe = pipe;
        header.length = payload.len() as u8;
        header.set_no_ack(true);
        header.set_pid(self.pid);
        let buffer = unsafe { pool.buf_mut(idx) };
        buffer[EsbHeader::PAYLOAD_OFFSET..EsbHeader::PAYLOAD_OFFSET + payload.len()]
            .copy_from_slice(payload);
        pool.claim_allocated_tx(idx);
        self.no_ack_completion = None;
        self.tx_idx = idx;
        self.state = StatePtx::TxNoAck;
        prepare_and_launch(
            &mut self.radio,
            |radio| radio.prepare_transmit(pipe, unsafe { pool.dma_ptr(idx) }, false),
            launch,
            |radio| radio.launch_transmit_cpu(),
        )
        .map_err(ExclusiveSendError::Guard)
    }

    pub(crate) fn take_no_ack_completion(&mut self) -> Option<StopOutcome> {
        self.no_ack_completion.take()
    }

    /// Caller masks both IRQs and PRIMASK. Claims remain owned until stop returns.
    pub(crate) fn quiesce<const N: usize, const SIZE: usize>(
        &mut self,
        pool: &PacketPool<N, SIZE>,
    ) -> StopOutcome {
        let stop = self.radio.stop();
        if self.tx_idx != NO_IDX {
            // An aborted packet may already have reached a peer; don't reuse PID.
            self.advance_pid();
        }
        self.release_tx(pool);
        self.timer.clear_all_events();
        self.radio.clear_all_events();
        self.state = StatePtx::Idle;
        self.no_ack_completion = None;
        stop
    }

    pub(crate) fn into_parts(self) -> (EsbRadio, EsbTimer<T>, u8) {
        assert!(self.state == StatePtx::Idle && self.tx_idx == NO_IDX);
        assert!(self.radio.is_quiescent());
        (self.radio, self.timer, self.pid)
    }

    pub(crate) fn from_parts(radio: EsbRadio, timer: EsbTimer<T>, next_pid: u8) -> Self {
        let mut sm = Self::new(radio, timer);
        sm.pid = next_pid & 3;
        sm
    }
}

// ---- PRX State Machine ----

/// PRX (Primary Receiver) state machine.
/// Ref: esb-ng `src/irq.rs` lines 312–425.
#[allow(dead_code)]
pub(crate) struct PrxStateMachine<T: TimerInstance> {
    pub(crate) radio: EsbRadio,
    pub(crate) timer: EsbTimer<T>,
    state: StatePrx,
    /// Enabled pipe bitmask.
    enabled_pipes: u8,
    /// Current RX DMA buffer pool index.
    rx_idx: usize,
    rx_metadata_context: Option<crate::rx_metadata::RxMetadataContext>,
}

#[allow(dead_code)]
impl<T: TimerInstance> PrxStateMachine<T> {
    /// Create a new PRX state machine.
    pub(crate) fn new(radio: EsbRadio, timer: EsbTimer<T>, enabled_pipes: u8) -> Self {
        Self {
            radio,
            timer,
            state: StatePrx::Idle,
            enabled_pipes,
            rx_idx: NO_IDX,
            rx_metadata_context: None,
        }
    }

    /// Get current PRX state.
    pub(crate) fn state(&self) -> StatePrx {
        self.state
    }

    /// Only install a new session while no RX DMA claim is active.
    pub(crate) fn set_rx_metadata_context(
        &mut self,
        context: Option<crate::rx_metadata::RxMetadataContext>,
    ) {
        assert!(self.state == StatePrx::Idle && self.rx_idx == NO_IDX);
        self.rx_metadata_context = context;
    }

    /// Check and clear ISR event flags.
    pub(crate) fn check_events(&mut self, timer_flag: bool) -> IsrEvents {
        let disabled = self.radio.check_disabled_event();
        if disabled {
            self.radio.clear_disabled_event();
        }
        IsrEvents {
            disabled,
            timer: timer_flag,
        }
    }

    /// Start receiving on enabled pipes.
    /// Ref: esb-ng `src/irq.rs` lines 386–395.
    pub(crate) fn start_receiving<const N: usize, const SIZE: usize>(
        &mut self,
        pool: &PacketPool<N, SIZE>,
    ) -> Result<(), Error> {
        if self.state != StatePrx::Idle {
            return Ok(());
        }

        let Some(idx) = alloc_dma_buffer(pool) else {
            return Err(Error::OutOfMemory);
        };
        self.rx_idx = idx;
        let dma_ptr = unsafe { pool.dma_ptr(idx) };
        self.arm_rx(dma_ptr);
        self.state = StatePrx::Receiver;
        Ok(())
    }

    /// Handle a RADIO ISR event.
    /// Ref: esb-ng `src/irq.rs` lines 316–383.
    pub(crate) fn handle_radio_event<const N: usize, const SIZE: usize>(
        &mut self,
        pool: &PacketPool<N, SIZE>,
        timer_flag: bool,
    ) -> (PrxEvent, Option<usize>) {
        let evts = self.check_events(timer_flag);

        if evts.user_event() && self.state != StatePrx::Idle {
            return (PrxEvent::None, None);
        }

        match self.state {
            StatePrx::Receiver => {
                debug_assert!(evts.disabled, "Receiver: expected disabled event");

                match self.radio.check_packet() {
                    RxResult::RadioFault => (PrxEvent::None, None),
                    RxResult::BadCrc => {
                        // Bad CRC — radio already restarted with same PACKETPTR.
                        (PrxEvent::BadCrc, None)
                    }
                    RxResult::NewPacket => {
                        // No DMA ownership transfer or CPU buffer borrow before
                        // RADIO is stopped, even on duplicate/unsupported ACK paths.
                        let radio = stop_before_access(&mut self.radio, |radio| radio.stop());
                        // Power-cycling invalidated configuration/metadata. Keep
                        // the DMA claim until task service quiesces and recovers.
                        if radio.has_stop_fault() {
                            return (PrxEvent::None, None);
                        }
                        let pipe = radio.rx_match() as usize;
                        let crc = radio.rx_crc();
                        let rssi = radio.rssi_sample();

                        let rx_idx = self.rx_idx;
                        let header = unsafe { pool.header_mut(rx_idx) };
                        let pid = header.pid();
                        // Local no-ACK profile also delivers ACK-request packets,
                        // without pending RX, ACK payload dequeue, or fallback TX.

                        let is_dup = self.radio.check_duplicate(pipe, pid, crc);

                        if is_dup {
                            // Duplicate NoAck — restart RX with new buffer
                            match alloc_dma_buffer(pool) {
                                Some(new_idx) => {
                                    // rx_idx is IN_DMA, use release_tx for IN_DMA→FREE
                                    pool.release_tx(rx_idx);
                                    self.rx_idx = new_idx;
                                    let dma_ptr = unsafe { pool.dma_ptr(new_idx) };
                                    self.restart_rx_no_ack(dma_ptr);
                                }
                                None => {
                                    // Re-use current buffer
                                    let dma_ptr = unsafe { pool.dma_ptr(rx_idx) };
                                    self.restart_rx_no_ack(dma_ptr);
                                }
                            }
                            return (PrxEvent::Duplicate, None);
                        }

                        // New packet — update detection, write metadata
                        self.radio.update_detection(pipe, pid, crc);
                        let header = unsafe { pool.header_mut(rx_idx) };
                        header.rssi = rssi;
                        header.pipe = pipe as u8;

                        // NoAck: deliver to app, no ACK
                        crate::rx_metadata::publish_new_rx(pool, rx_idx, self.rx_metadata_context);
                        self.rx_idx = NO_IDX;

                        match alloc_dma_buffer(pool) {
                            Some(new_idx) => {
                                self.rx_idx = new_idx;
                                let dma_ptr = unsafe { pool.dma_ptr(new_idx) };
                                self.restart_rx_no_ack(dma_ptr);
                            }
                            None => {
                                // No buffer available - stop radio and go idle

                                self.radio.stop();
                                self.state = StatePrx::Idle;
                            }
                        }
                        (PrxEvent::ReceivedNoAck, Some(rx_idx))
                    }
                }
            }

            StatePrx::Idle => {
                debug_assert!(evts.user_event(), "Idle: expected user event");
                let _ = self.start_receiving(pool);
                (PrxEvent::None, None)
            }
        }
    }

    /// Arm RX to start listening.
    fn arm_rx(&mut self, dma_ptr: *mut u8) {
        self.radio.start_receiving(self.enabled_pipes, dma_ptr);
    }

    /// Restart RX after a NoAck packet (stop any TX ramp, then re-arm RX).
    fn restart_rx_no_ack(&mut self, dma_ptr: *mut u8) {
        // Receiver processing already stopped RADIO before touching pool claims.
        self.radio.complete_rx_no_ack(dma_ptr);
    }

    /// Handle TIMER ISR — defensively clear any stale timer events.
    /// PRX doesn't use timers in normal operation, so we don't pend
    /// the RADIO ISR (unlike PTX). A stale timer event should not
    /// trigger state machine processing.
    pub(crate) fn handle_timer_event(&self) {
        if self.timer.is_retransmit_fired() {
            self.timer.disarm_retransmit();
        }
        if self.timer.is_ack_timeout_fired() {
            self.timer.disarm_ack_timeout();
        }
    }

    /// Stop receiving and go idle.
    /// Ref: esb-ng `src/irq.rs` lines 398–406.
    pub(crate) fn stop_receiving<const N: usize, const SIZE: usize>(
        &mut self,
        pool: &PacketPool<N, SIZE>,
    ) {
        self.radio.stop();
        self.timer.disarm_retransmit();
        self.timer.disarm_ack_timeout();
        let _ = self.check_events(false);

        if self.rx_idx != NO_IDX {
            // rx_idx is IN_DMA, use release_tx (issue 3).
            pool.release_tx(self.rx_idx);
            self.rx_idx = NO_IDX;
        }
        self.state = StatePrx::Idle;
    }

    pub(crate) fn quiesce<const N: usize, const SIZE: usize>(
        &mut self,
        pool: &PacketPool<N, SIZE>,
    ) -> StopOutcome {
        let stop = self.radio.stop();
        // stop_receiving's second stop is normal on the now-disabled hardware.
        self.stop_receiving(pool);
        self.timer.clear_all_events();
        self.radio.clear_all_events();
        stop
    }

    pub(crate) fn into_parts(self) -> (EsbRadio, EsbTimer<T>) {
        assert!(self.state == StatePrx::Idle && self.rx_idx == NO_IDX);
        assert!(self.radio.is_quiescent());
        (self.radio, self.timer)
    }

    pub(crate) fn from_parts(radio: EsbRadio, timer: EsbTimer<T>, enabled_pipes: u8) -> Self {
        Self::new(radio, timer, enabled_pipes)
    }
}

// ---- Helpers ----

fn no_ack_tx_completed(state: StatePtx, events: IsrEvents, end: bool) -> bool {
    state == StatePtx::TxNoAck && end && events.disabled
}

/// Return CPU access only after the supplied quiescence operation completes.
fn stop_before_access<T, S>(owner: &mut T, stop: impl FnOnce(&mut T) -> S) -> &mut T {
    stop(owner);
    owner
}

/// Allocate a free buffer and transition it to DMA state.
fn alloc_dma_buffer<const N: usize, const SIZE: usize>(
    pool: &PacketPool<N, SIZE>,
) -> Option<usize> {
    (0..N).find(|&i| pool.rx_to_dma(i))
}

/// Pend the RADIO ISR.
#[cfg(feature = "nrf52840")]
fn pend_radio_isr() {
    cortex_m::peripheral::NVIC::pend(crate::pac::Interrupt::RADIO);
}

#[cfg(test)]
mod tests {
    extern crate std;

    #[test]
    fn mocked_helper_returns_access_only_after_stop_callback() {
        let mut trace = std::vec::Vec::new();
        let stopped = super::stop_before_access(&mut trace, |trace| trace.push("stop callback"));
        stopped.push("returned access");
        assert_eq!(trace, ["stop callback", "returned access"]);
    }

    #[test]
    fn no_ack_completion_requires_end_and_disabled_independent_of_timer() {
        for state in [super::StatePtx::Idle, super::StatePtx::TxNoAck] {
            for disabled in [false, true] {
                for timer in [false, true] {
                    for end in [false, true] {
                        let events = super::IsrEvents { disabled, timer };
                        assert_eq!(
                            super::no_ack_tx_completed(state, events, end),
                            state == super::StatePtx::TxNoAck && end && disabled,
                            "state={state:?}, end={end}, disabled={disabled}, timer={timer}"
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn no_ack_disabled_without_end_is_an_abort_not_completion() {
        for timer in [false, true] {
            let events = super::IsrEvents {
                disabled: true,
                timer,
            };
            assert!(!super::no_ack_tx_completed(
                super::StatePtx::TxNoAck,
                events,
                false
            ));
        }
    }

    #[test]
    fn no_ack_normal_end_and_disabled_complete() {
        let events = super::IsrEvents {
            disabled: true,
            timer: false,
        };
        assert!(super::no_ack_tx_completed(
            super::StatePtx::TxNoAck,
            events,
            true
        ));
    }
}
