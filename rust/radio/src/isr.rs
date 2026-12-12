use crate::addresses::EsbAddresses;
use crate::config::EsbConfig;
use crate::error::Error;
use crate::esb::{DeadlineGuardError, TxLaunch};
use crate::header::EsbHeader;
use crate::payload::PacketPool;
use crate::radio::{EsbRadio, StopOutcome};
use crate::state_machine::{ExclusiveSendError, PrxStateMachine, PtxStateMachine};

/// Default pool size (number of packet buffers).
pub const DEFAULT_POOL_N: usize = 4;

/// Default buffer size per packet (4-byte header + 252-byte payload).
pub const DEFAULT_POOL_SIZE: usize = 256;

/// Unique owners moved only between quiescent, consuming role conversions.
pub(crate) struct DriverParts<const N: usize, const SIZE: usize> {
    pub(crate) radio: EsbRadio,
    radio_token: embassy_nrf::Peri<'static, embassy_nrf::peripherals::RADIO>,
    pool: &'static PacketPool<N, SIZE>,
}

impl<const N: usize, const SIZE: usize> DriverParts<N, SIZE> {
    pub(crate) fn prepare(
        &mut self,
        config: &EsbConfig,
        addresses: &EsbAddresses,
        reset_duplicates: bool,
    ) {
        assert!(self.radio.is_quiescent());
        self.radio.init(config, addresses);
        if reset_duplicates {
            self.radio.reset_detection_state();
        }
        self.radio.clear_all_events();
        unpend_irqs();
    }
}

// ---- NVIC helpers ----

#[cfg(feature = "nrf52840")]
fn unpend_radio_irq() {
    cortex_m::peripheral::NVIC::unpend(crate::pac::Interrupt::RADIO);
}

pub(crate) struct IrqMask {
    radio_enabled: bool,
    interrupts_enabled: bool,
}

impl IrqMask {
    pub(crate) fn new() -> Self {
        // PRIMASK also serializes safe task calls made from other IRQ contexts.
        let interrupts_enabled = cortex_m::register::primask::read().is_active();
        cortex_m::interrupt::disable();
        let radio_enabled = cortex_m::peripheral::NVIC::is_enabled(crate::pac::Interrupt::RADIO);
        cortex_m::peripheral::NVIC::mask(crate::pac::Interrupt::RADIO);
        Self {
            radio_enabled,
            interrupts_enabled,
        }
    }

    fn keep_masked(mut self) {
        self.radio_enabled = false;
    }

    pub(crate) fn enable_on_drop(&mut self) {
        self.radio_enabled = true;
    }
}

impl Drop for IrqMask {
    fn drop(&mut self) {
        // SAFETY: restore only the states saved before this non-awaiting guard.
        unsafe {
            if self.radio_enabled {
                cortex_m::peripheral::NVIC::unmask(crate::pac::Interrupt::RADIO);
            }
            if self.interrupts_enabled {
                cortex_m::interrupt::enable();
            }
        }
    }
}

pub(crate) fn unpend_irqs() {
    unpend_radio_irq();
}

fn validate_pool<const N: usize, const SIZE: usize>(payload_length: u8) -> Result<(), Error> {
    if N < 2 || SIZE < EsbHeader::PAYLOAD_OFFSET + usize::from(payload_length) {
        return Err(Error::InvalidParam);
    }
    Ok(())
}

// ---- PTX Driver ----

/// Embassy async PTX (Primary Transmitter) driver.
///
/// Combines radio, packet pool, and PTX state machine.
/// Place in a `static` via `static_cell`.
pub struct EsbPtx<const N: usize = DEFAULT_POOL_N, const SIZE: usize = DEFAULT_POOL_SIZE> {
    sm: PtxStateMachine,
    _radio: embassy_nrf::Peri<'static, embassy_nrf::peripherals::RADIO>,
    pool: &'static PacketPool<N, SIZE>,
}

impl<const N: usize, const SIZE: usize> EsbPtx<N, SIZE> {
    pub(crate) fn from_parts(parts: DriverParts<N, SIZE>, next_pid: u8) -> Self {
        Self {
            sm: PtxStateMachine::from_parts(parts.radio, next_pid),
            _radio: parts.radio_token,
            pool: parts.pool,
        }
    }

    pub(crate) fn into_parts(self) -> (DriverParts<N, SIZE>, u8) {
        let (radio, next_pid) = self.sm.into_parts();
        (
            DriverParts {
                radio,
                radio_token: self._radio,
                pool: self.pool,
            },
            next_pid,
        )
    }

    pub(crate) fn quiesce(&mut self) -> StopOutcome {
        let sm = &mut self.sm;
        let stop = sm.quiesce(self.pool);
        unpend_irqs();
        if sm.radio.take_stop_fault() {
            StopOutcome::PowerCycled
        } else {
            stop
        }
    }

    pub(crate) fn begin_exclusive_no_ack_with_launch(
        &mut self,
        pipe: u8,
        payload: &[u8],
        launch: impl FnOnce() -> Result<TxLaunch, DeadlineGuardError>,
    ) -> Result<(), ExclusiveSendError> {
        self.sm
            .start_exclusive_no_ack_with_launch(self.pool, pipe, payload, launch)
    }

    pub(crate) fn exclusive_radio_event_with_completion(
        &mut self,
        before_completion: impl FnOnce(),
    ) -> Option<StopOutcome> {
        let sm = &mut self.sm;
        sm.handle_radio_event_with_completion(self.pool, before_completion);
        let completion = sm.take_no_ack_completion();
        if sm.radio.take_stop_fault() {
            Some(StopOutcome::PowerCycled)
        } else {
            completion
        }
    }
}

/// Embassy async PRX (Primary Receiver) driver.
pub struct EsbPrx<const N: usize = DEFAULT_POOL_N, const SIZE: usize = DEFAULT_POOL_SIZE> {
    sm: PrxStateMachine,
    _radio: embassy_nrf::Peri<'static, embassy_nrf::peripherals::RADIO>,
    pool: &'static PacketPool<N, SIZE>,
}

impl<const N: usize, const SIZE: usize> EsbPrx<N, SIZE> {
    pub(crate) fn from_parts(parts: DriverParts<N, SIZE>, addresses: &EsbAddresses) -> Self {
        Self {
            sm: PrxStateMachine::from_parts(parts.radio, addresses.enabled_mask()),
            _radio: parts.radio_token,
            pool: parts.pool,
        }
    }

    pub(crate) fn into_parts(self) -> DriverParts<N, SIZE> {
        let radio = self.sm.into_parts();
        DriverParts {
            radio,
            radio_token: self._radio,
            pool: self.pool,
        }
    }

    pub(crate) fn quiesce(&mut self) -> StopOutcome {
        let sm = &mut self.sm;
        let stop = sm.quiesce(self.pool);
        unpend_irqs();
        if sm.radio.take_stop_fault() {
            StopOutcome::PowerCycled
        } else {
            stop
        }
    }

    pub(crate) fn start_exclusive_rx(&mut self) -> Result<(), Error> {
        self.sm.start_receiving(self.pool)
    }

    pub(crate) fn set_rx_metadata_context(
        &mut self,
        context: Option<crate::rx_metadata::RxMetadataContext>,
    ) {
        self.sm.set_rx_metadata_context(context);
    }

    pub(crate) fn exclusive_radio_event(&mut self) {
        self.sm.handle_radio_event(self.pool);
    }

    pub(crate) fn take_stop_fault(&mut self) -> bool {
        self.sm.radio.take_stop_fault()
    }

    pub(crate) fn receiver_idle(&mut self) -> bool {
        self.sm.state() == crate::state_machine::StatePrx::Idle
    }

    /// Create a new PRX driver.
    /// Validates configuration/pool before MMIO and returns with both IRQs
    /// masked and unpended. Place statically, bind IRQs, then activate.
    pub fn new(
        _radio: embassy_nrf::Peri<'static, embassy_nrf::peripherals::RADIO>,
        pool: &'static PacketPool<N, SIZE>,
        config: &EsbConfig,
        addresses: &EsbAddresses,
    ) -> Result<Self, Error> {
        config.validate()?;
        validate_pool::<N, SIZE>(config.payload_length)?;
        let guard = IrqMask::new();
        unpend_irqs();
        let mut radio = EsbRadio::new(crate::pac::RADIO);
        radio.stop();
        radio.init(config, addresses);

        let enabled_pipes = addresses.enabled_mask();
        let sm = PrxStateMachine::new(radio, enabled_pipes);

        unpend_irqs();
        guard.keep_masked();

        Ok(Self { sm, _radio, pool })
    }
}

// ---- Received Packet Handle ----

/// A received packet from the ESB pool.
///
/// Provides read access to the packet metadata and payload.
/// Drop to release the buffer back to the pool.
pub struct ReceivedPacket<'a, const N: usize, const SIZE: usize> {
    pool: &'a PacketPool<N, SIZE>,
    idx: usize,
}

impl<const N: usize, const SIZE: usize> ReceivedPacket<'_, N, SIZE> {
    pub(crate) fn from_pool(pool: &PacketPool<N, SIZE>, idx: usize) -> ReceivedPacket<'_, N, SIZE> {
        ReceivedPacket { pool, idx }
    }
    /// Get the pipe number.
    pub fn pipe(&self) -> u8 {
        let header = unsafe { self.pool.header(self.idx) };
        header.pipe
    }

    /// Copy the receive snapshot. Legacy drivers and constructors return None.
    /// A failed clock retains channel/epoch metadata with timestamp_us = None.
    pub fn metadata(&self) -> Option<crate::RxMetadata> {
        self.pool.rx_metadata(self.idx)
    }

    /// Get the RSSI value.
    pub fn rssi(&self) -> u8 {
        let header = unsafe { self.pool.header(self.idx) };
        header.rssi
    }

    /// Get the payload length.
    pub fn len(&self) -> usize {
        let header = unsafe { self.pool.header(self.idx) };
        header.length as usize
    }

    /// Check if the payload is empty.
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Get the payload as a byte slice.
    pub fn payload(&self) -> &[u8] {
        let buf = unsafe { self.pool.buf(self.idx) };
        let header = unsafe { self.pool.header(self.idx) };
        let len = header.length as usize;
        let payload_offset = EsbHeader::PAYLOAD_OFFSET;
        let end = (payload_offset + len).min(buf.len());
        &buf[payload_offset..end]
    }

    /// Get the pool index (for advanced use).
    #[cfg(test)]
    pub(crate) fn index(&self) -> usize {
        self.idx
    }
}

impl<const N: usize, const SIZE: usize> Drop for ReceivedPacket<'_, N, SIZE> {
    fn drop(&mut self) {
        self.pool.release_rx(self.idx);
    }
}

#[cfg(test)]
mod tests {
    use super::validate_pool;
    use crate::error::Error;
    #[test]
    fn pool_validation_checks_count_and_complete_dma_capacity() {
        assert_eq!(validate_pool::<2, 256>(252), Ok(()));
        assert_eq!(validate_pool::<2, 255>(252), Err(Error::InvalidParam));
        assert_eq!(validate_pool::<0, 256>(252), Err(Error::InvalidParam));
        assert_eq!(validate_pool::<1, 256>(252), Err(Error::InvalidParam));
        assert_eq!(validate_pool::<2, 0>(32), Err(Error::InvalidParam));
        assert_eq!(validate_pool::<2, 35>(32), Err(Error::InvalidParam));
        assert_eq!(validate_pool::<2, 36>(32), Ok(()));
        assert_eq!(validate_pool::<2, 3>(0), Err(Error::InvalidParam));
    }
}
