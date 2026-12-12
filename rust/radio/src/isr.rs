use core::sync::atomic::{AtomicBool, Ordering};

use crate::addresses::EsbAddresses;
use crate::config::EsbConfig;
use crate::error::Error;
use crate::esb::{DeadlineGuardError, TxLaunch};
use crate::header::EsbHeader;
use crate::payload::PacketPool;
use crate::radio::{EsbRadio, StopOutcome};
use crate::state_machine::{ExclusiveSendError, PrxStateMachine, PtxStateMachine};
use crate::timer::{EsbTimer, TimerInstance};

/// Default pool size (number of packet buffers).
pub const DEFAULT_POOL_N: usize = 4;

/// Default buffer size per packet (4-byte header + 252-byte payload).
pub const DEFAULT_POOL_SIZE: usize = 256;

/// Unique owners moved only between quiescent, consuming role conversions.
pub(crate) struct DriverParts<T: TimerInstance, const N: usize, const SIZE: usize> {
    pub(crate) radio: EsbRadio,
    timer: EsbTimer<T>,
    radio_token: embassy_nrf::Peri<'static, embassy_nrf::peripherals::RADIO>,
    pool: &'static PacketPool<N, SIZE>,
}

impl<T: TimerInstance, const N: usize, const SIZE: usize> DriverParts<T, N, SIZE> {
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
        self.timer.clear_all_events();
        unpend_irqs::<T>();
    }
}

// ---- NVIC helpers ----

#[cfg(feature = "nrf52840")]
fn unpend_radio_irq() {
    cortex_m::peripheral::NVIC::unpend(crate::pac::Interrupt::RADIO);
}

pub(crate) struct IrqMask<T: TimerInstance> {
    radio_enabled: bool,
    timer_enabled: bool,
    interrupts_enabled: bool,
    _timer: core::marker::PhantomData<T>,
}

impl<T: TimerInstance> IrqMask<T> {
    pub(crate) fn new() -> Self {
        // PRIMASK also serializes safe task calls made from other IRQ contexts.
        let interrupts_enabled = cortex_m::register::primask::read().is_active();
        cortex_m::interrupt::disable();
        let radio_enabled = cortex_m::peripheral::NVIC::is_enabled(crate::pac::Interrupt::RADIO);
        let timer_enabled =
            cortex_m::peripheral::NVIC::is_enabled(crate::timer::timer_interrupt::<T>());
        cortex_m::peripheral::NVIC::mask(crate::pac::Interrupt::RADIO);
        cortex_m::peripheral::NVIC::mask(crate::timer::timer_interrupt::<T>());
        Self {
            radio_enabled,
            timer_enabled,
            interrupts_enabled,
            _timer: core::marker::PhantomData,
        }
    }

    fn keep_masked(mut self) {
        self.radio_enabled = false;
        self.timer_enabled = false;
    }

    pub(crate) fn enable_on_drop(&mut self) {
        self.radio_enabled = true;
        self.timer_enabled = true;
    }
}

impl<T: TimerInstance> Drop for IrqMask<T> {
    fn drop(&mut self) {
        // SAFETY: restore only the states saved before this non-awaiting guard.
        unsafe {
            if self.radio_enabled {
                cortex_m::peripheral::NVIC::unmask(crate::pac::Interrupt::RADIO);
            }
            if self.timer_enabled {
                cortex_m::peripheral::NVIC::unmask(crate::timer::timer_interrupt::<T>());
            }
            if self.interrupts_enabled {
                cortex_m::interrupt::enable();
            }
        }
    }
}

pub(crate) fn unpend_irqs<T: TimerInstance>() {
    unpend_radio_irq();
    cortex_m::peripheral::NVIC::unpend(crate::timer::timer_interrupt::<T>());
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
/// Combines radio, timer, packet pool, and PTX state machine.
/// Place in a `static` via `static_cell`.
pub struct EsbPtx<
    T: TimerInstance,
    const N: usize = DEFAULT_POOL_N,
    const SIZE: usize = DEFAULT_POOL_SIZE,
> {
    sm: PtxStateMachine<T>,
    _radio: embassy_nrf::Peri<'static, embassy_nrf::peripherals::RADIO>,
    pool: &'static PacketPool<N, SIZE>,
    /// Shared flag set by TIMER ISR, read/cleared by RADIO ISR.
    timer_flag: AtomicBool,
}

impl<T: TimerInstance, const N: usize, const SIZE: usize> EsbPtx<T, N, SIZE> {
    pub(crate) fn from_parts(parts: DriverParts<T, N, SIZE>, next_pid: u8) -> Self {
        Self {
            sm: PtxStateMachine::from_parts(parts.radio, parts.timer, next_pid),
            _radio: parts.radio_token,
            pool: parts.pool,
            timer_flag: AtomicBool::new(false),
        }
    }

    pub(crate) fn into_parts(self) -> (DriverParts<T, N, SIZE>, u8) {
        let (radio, timer, next_pid) = self.sm.into_parts();
        (
            DriverParts {
                radio,
                timer,
                radio_token: self._radio,
                pool: self.pool,
            },
            next_pid,
        )
    }

    pub(crate) fn quiesce(&mut self) -> StopOutcome {
        let sm = &mut self.sm;
        let stop = sm.quiesce(self.pool);
        self.timer_flag.store(false, Ordering::Release);
        unpend_irqs::<T>();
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
        let timer = self.timer_flag.swap(false, Ordering::AcqRel);
        let sm = &mut self.sm;
        sm.handle_radio_event_with_completion(self.pool, timer, before_completion);
        let completion = sm.take_no_ack_completion();
        if sm.radio.take_stop_fault() {
            Some(StopOutcome::PowerCycled)
        } else {
            completion
        }
    }

    pub(crate) fn exclusive_timer_event(&mut self) {
        self.timer_flag.store(true, Ordering::Release);
        self.sm.handle_timer_event();
    }
}

/// Embassy async PRX (Primary Receiver) driver.
pub struct EsbPrx<
    T: TimerInstance,
    const N: usize = DEFAULT_POOL_N,
    const SIZE: usize = DEFAULT_POOL_SIZE,
> {
    sm: PrxStateMachine<T>,
    _radio: embassy_nrf::Peri<'static, embassy_nrf::peripherals::RADIO>,
    pool: &'static PacketPool<N, SIZE>,
    timer_flag: AtomicBool,
}

impl<T: TimerInstance, const N: usize, const SIZE: usize> EsbPrx<T, N, SIZE> {
    pub(crate) fn from_parts(parts: DriverParts<T, N, SIZE>, addresses: &EsbAddresses) -> Self {
        Self {
            sm: PrxStateMachine::from_parts(parts.radio, parts.timer, addresses.enabled_mask()),
            _radio: parts.radio_token,
            pool: parts.pool,
            timer_flag: AtomicBool::new(false),
        }
    }

    pub(crate) fn into_parts(self) -> DriverParts<T, N, SIZE> {
        let (radio, timer) = self.sm.into_parts();
        DriverParts {
            radio,
            timer,
            radio_token: self._radio,
            pool: self.pool,
        }
    }

    pub(crate) fn quiesce(&mut self) -> StopOutcome {
        let sm = &mut self.sm;
        let stop = sm.quiesce(self.pool);
        self.timer_flag.store(false, Ordering::Release);
        unpend_irqs::<T>();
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
        let timer = self.timer_flag.swap(false, Ordering::AcqRel);
        self.sm.handle_radio_event(self.pool, timer);
    }

    pub(crate) fn exclusive_timer_event(&mut self) {
        self.timer_flag.store(true, Ordering::Release);
        self.sm.handle_timer_event();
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
        timer: embassy_nrf::Peri<'static, T>,
        _radio: embassy_nrf::Peri<'static, embassy_nrf::peripherals::RADIO>,
        pool: &'static PacketPool<N, SIZE>,
        config: &EsbConfig,
        addresses: &EsbAddresses,
    ) -> Result<Self, Error> {
        config.validate()?;
        validate_pool::<N, SIZE>(config.payload_length)?;
        let guard = IrqMask::<T>::new();
        unpend_irqs::<T>();
        let mut radio = EsbRadio::new(crate::pac::RADIO);
        radio.stop();
        radio.init(config, addresses);

        let esb_timer = EsbTimer::new(timer);
        let enabled_pipes = addresses.enabled_mask();
        let sm = PrxStateMachine::new(radio, esb_timer, enabled_pipes);

        unpend_irqs::<T>();
        guard.keep_masked();

        Ok(Self {
            sm,
            _radio,
            pool,
            timer_flag: AtomicBool::new(false),
        })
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

#[allow(dead_code)]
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
