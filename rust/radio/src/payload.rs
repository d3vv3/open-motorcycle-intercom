//! ESB packet buffer pool with word-aligned DMA storage.
//!
//! Each packet is a fixed-size buffer preceded by a 4-byte [`EsbHeader`].
//! The layout is `[rssi, pipe, length, pid_no_ack, payload...]` where bytes 2+ are the DMA region.
//!
//! Buffer states are tracked with atomic state machines:
//! `free → tx_allocated → in_dma → free` (TX path)
//! `free → in_dma → rx_queued → free` (RX path)
//!
//! # Safety
//!
//! `Packet` is `pub(crate)` — it cannot be constructed or accessed outside this module.
//! All access goes through `PacketPool` methods, which enforce the state machine invariants.
//! This ensures no data race between the ISR and application context.

use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicU8, AtomicU32, Ordering, compiler_fence};

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;

use crate::header::EsbHeader;
use crate::rx_metadata::{MetadataSlot, RxMetadata};

/// Maximum ESB payload length.
pub const MAX_PAYLOAD: usize = 252;

/// Packet buffer states (atomic state machine).
mod state {
    pub const FREE: u8 = 0;
    pub const TX_ALLOCATED: u8 = 1;
    pub const IN_DMA: u8 = 3;
    pub const RX_QUEUED: u8 = 4;
}

/// A single word-aligned packet buffer.
///
/// Layout: `[EsbHeader (4 bytes) | payload (SIZE bytes)]`.
/// DMA pointer points to offset 2 (the `length` field) per ESB hardware convention.
///
/// This type is `pub(crate)` to prevent external construction. All access is mediated
/// through `PacketPool`.
#[repr(C, align(4))]
pub(crate) struct Packet<const SIZE: usize> {
    data: UnsafeCell<[u8; SIZE]>,
}

impl<const SIZE: usize> Packet<SIZE> {
    /// Create a zeroed packet buffer.
    pub(crate) const fn new() -> Self {
        Self {
            data: UnsafeCell::new([0u8; SIZE]),
        }
    }

    /// Get a pointer to the DMA region (offset 2 from start).
    pub(crate) fn dma_ptr(&self) -> *mut u8 {
        unsafe { (*self.data.get()).as_mut_ptr().add(EsbHeader::DMA_OFFSET) }
    }

    /// Access the full buffer as a mutable slice.
    ///
    /// # Safety
    ///
    /// Caller must hold exclusive access (guaranteed by pool state machine).
    #[allow(clippy::mut_from_ref)]
    pub(crate) unsafe fn buf_mut(&self) -> &mut [u8; SIZE] {
        unsafe { &mut *self.data.get() }
    }

    /// Access the full buffer as a slice.
    ///
    /// # Safety
    ///
    /// Caller must ensure no concurrent mutable access.
    pub(crate) unsafe fn buf(&self) -> &[u8; SIZE] {
        unsafe { &*self.data.get() }
    }

    /// Access the header portion.
    ///
    /// # Safety
    ///
    /// Caller must hold exclusive access.
    #[allow(clippy::mut_from_ref)]
    pub(crate) unsafe fn header_mut(&self) -> &mut EsbHeader {
        unsafe {
            let ptr = self.data.get() as *mut EsbHeader;
            &mut *ptr
        }
    }

    /// Read-only access to the header portion.
    ///
    /// # Safety
    ///
    /// Caller must ensure no concurrent mutable access.
    pub(crate) unsafe fn header(&self) -> &EsbHeader {
        unsafe {
            let ptr = self.data.get() as *const EsbHeader;
            &*ptr
        }
    }
}

// SAFETY: Packet is pub(crate), only constructed by PacketPool::new().
// The pool's atomic state machine ensures no concurrent access to any Packet.
unsafe impl<const SIZE: usize> Send for Packet<SIZE> {}
unsafe impl<const SIZE: usize> Sync for Packet<SIZE> {}

const _: () = assert!(core::mem::align_of::<Packet<1>>() >= 4);

/// Independent wrapping counters since pool initialization.
#[derive(Clone, Copy, Debug, Default)]
pub struct RxCounters {
    pub bad_crc: u32,
    pub duplicates: u32,
    pub starved: u32,
    pub queue_rejects: u32,
}

/// A pool of packet buffers with atomic state tracking and async queues.
///
/// `N` = number of packets, `SIZE` = buffer size per packet (including 4-byte header).
/// Typical sizes: `SIZE = 256` (4-byte header + 252-byte payload).
///
/// Must be placed in a `static` (e.g. via `static_cell::make_static`).
pub struct PacketPool<const N: usize, const SIZE: usize> {
    storage: [Packet<SIZE>; N],
    state: [AtomicU8; N],
    metadata: [MetadataSlot; N],
    rx_queue: Channel<CriticalSectionRawMutex, usize, N>,
    pub(crate) bad_crc: AtomicU32,
    pub(crate) duplicates: AtomicU32,
    pub(crate) starved: AtomicU32,
    queue_rejects: AtomicU32,
}

// SAFETY: PacketPool is thread-safe because all access is mediated by the
// atomic state machine. The embassy-sync Channels are Send+Sync.
unsafe impl<const N: usize, const SIZE: usize> Send for PacketPool<N, SIZE> {}
unsafe impl<const N: usize, const SIZE: usize> Sync for PacketPool<N, SIZE> {}

impl<const N: usize, const SIZE: usize> Default for PacketPool<N, SIZE> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize, const SIZE: usize> PacketPool<N, SIZE> {
    /// Create a zeroed pool.
    ///
    /// Must be placed in a `static` (e.g. via `static_cell`).
    pub const fn new() -> Self {
        #[allow(clippy::declare_interior_mutable_const)]
        const NEW: AtomicU8 = AtomicU8::new(state::FREE);
        Self {
            storage: [const { Packet::new() }; N],
            state: [NEW; N],
            metadata: [const { MetadataSlot::new() }; N],
            rx_queue: Channel::new(),
            bad_crc: AtomicU32::new(0),
            duplicates: AtomicU32::new(0),
            starved: AtomicU32::new(0),
            queue_rejects: AtomicU32::new(0),
        }
    }

    pub fn rx_counters(&self) -> RxCounters {
        RxCounters {
            bad_crc: self.bad_crc.load(Ordering::Relaxed),
            duplicates: self.duplicates.load(Ordering::Relaxed),
            starved: self.starved.load(Ordering::Relaxed),
            queue_rejects: self.queue_rejects.load(Ordering::Relaxed),
        }
    }

    /// Allocate a packet for TX: transitions `free → tx_allocated`.
    ///
    /// Returns an index into the pool. Caller should fill the buffer then call
    /// `claim_allocated_tx()`.
    #[allow(clippy::manual_find)]
    pub(crate) fn alloc_tx(&self) -> Option<usize> {
        for i in 0..N {
            if self.state[i]
                .compare_exchange(
                    state::FREE,
                    state::TX_ALLOCATED,
                    Ordering::Acquire,
                    Ordering::Relaxed,
                )
                .is_ok()
            {
                return Some(i);
            }
        }
        None
    }

    pub(crate) fn claim_allocated_tx(&self, index: usize) {
        assert!(
            self.state[index]
                .compare_exchange(
                    state::TX_ALLOCATED,
                    state::IN_DMA,
                    Ordering::AcqRel,
                    Ordering::Relaxed,
                )
                .is_ok()
        );
        compiler_fence(Ordering::Release);
    }

    /// Release a TX packet after DMA completes: `in_dma → free`.
    pub(crate) fn release_tx(&self, index: usize) {
        debug_assert!(index < N);
        compiler_fence(Ordering::Acquire);
        self.state[index].store(state::FREE, Ordering::Release);
    }

    /// Transition an RX packet to DMA ownership: `free → in_dma`.
    ///
    /// Returns false if the slot was not free.
    pub(crate) fn rx_to_dma(&self, index: usize) -> bool {
        debug_assert!(index < N);
        let ok = self.state[index]
            .compare_exchange(
                state::FREE,
                state::IN_DMA,
                Ordering::AcqRel,
                Ordering::Relaxed,
            )
            .is_ok();
        if ok {
            compiler_fence(Ordering::Release);
        }
        ok
    }

    /// Complete RX: transition `in_dma → rx_queued` and enqueue for app.
    pub(crate) fn rx_complete(&self, index: usize, metadata: Option<RxMetadata>) {
        debug_assert!(index < N);
        debug_assert_eq!(self.state[index].load(Ordering::Acquire), state::IN_DMA);
        compiler_fence(Ordering::Acquire);
        self.metadata[index].write(metadata);
        self.state[index].store(state::RX_QUEUED, Ordering::Release);
        if self.rx_queue.try_send(index).is_err() {
            self.queue_rejects.fetch_add(1, Ordering::Relaxed);
            self.release_rx(index);
        }
    }

    pub(crate) fn rx_metadata(&self, index: usize) -> Option<RxMetadata> {
        let slot_state = self.state[index].load(Ordering::Acquire);
        debug_assert_eq!(slot_state, state::RX_QUEUED);
        self.metadata[index].read()
    }

    /// Receive the next RX packet (async, called from app context).
    pub(crate) async fn receive_rx(&self) -> usize {
        self.rx_queue.receive().await
    }

    /// Try to receive an RX packet without blocking.
    pub(crate) fn try_receive_rx(&self) -> Option<usize> {
        self.rx_queue.try_receive().ok()
    }

    /// Release an RX packet back to the pool: `rx_queued → free`.
    pub(crate) fn release_rx(&self, index: usize) {
        debug_assert!(index < N);
        compiler_fence(Ordering::Acquire);
        self.state[index].store(state::FREE, Ordering::Release);
    }
}

impl<const N: usize, const SIZE: usize> PacketPool<N, SIZE> {
    /// Get the DMA pointer for a packet by index.
    ///
    /// # Safety
    ///
    /// Caller must ensure the packet is in IN_DMA state.
    pub(crate) unsafe fn dma_ptr(&self, index: usize) -> *mut u8 {
        self.storage[index].dma_ptr()
    }

    /// Get mutable buffer access for a packet by index.
    ///
    /// # Safety
    ///
    /// Caller must ensure exclusive access per state machine.
    #[allow(clippy::mut_from_ref)]
    pub(crate) unsafe fn buf_mut(&self, index: usize) -> &mut [u8; SIZE] {
        unsafe { self.storage[index].buf_mut() }
    }

    /// Get the header for a packet by index.
    ///
    /// # Safety
    ///
    /// Caller must ensure exclusive access per state machine.
    #[allow(clippy::mut_from_ref)]
    pub(crate) unsafe fn header_mut(&self, index: usize) -> &mut EsbHeader {
        unsafe { self.storage[index].header_mut() }
    }

    /// Get read-only access to a packet header by index.
    ///
    /// # Safety
    ///
    /// Caller must ensure no concurrent mutable access.
    pub(crate) unsafe fn header(&self, index: usize) -> &EsbHeader {
        unsafe { self.storage[index].header() }
    }

    /// Get read access to a packet buffer by index.
    ///
    /// # Safety
    ///
    /// Caller must ensure no concurrent mutable access.
    pub(crate) unsafe fn buf(&self, index: usize) -> &[u8; SIZE] {
        unsafe { self.storage[index].buf() }
    }
}

#[cfg(test)]
mod tests {
    extern crate std;

    use super::{PacketPool, state};

    #[test]
    fn tx_claim_blocks_rx_until_dma_release() {
        let pool = PacketPool::<1, 16>::new();
        let idx = pool.alloc_tx().unwrap();
        assert!(!pool.rx_to_dma(idx));
        pool.claim_allocated_tx(idx);
        assert!(!pool.rx_to_dma(idx));
        assert_eq!(pool.alloc_tx(), None);
        pool.release_tx(idx);
        assert!(pool.rx_to_dma(idx));
        pool.release_tx(idx);
        assert_eq!(pool.alloc_tx(), Some(idx));
    }

    #[test]
    fn rx_dma_claim_rejects_busy_packet_and_preserves_contents() {
        let pool = PacketPool::<1, 16>::new();

        assert!(pool.rx_to_dma(0));
        assert!(!pool.rx_to_dma(0));
        assert_eq!(
            pool.state[0].load(core::sync::atomic::Ordering::Acquire),
            state::IN_DMA
        );

        unsafe {
            pool.header_mut(0).pipe = 2;
            pool.header_mut(0).length = 3;
            let buf = pool.buf_mut(0);
            buf[4..7].copy_from_slice(&[0xA0, 0xB1, 0xC2]);
        }

        unsafe {
            assert_eq!(pool.header(0).pipe, 2);
            assert_eq!(pool.header(0).length, 3);
            assert_eq!(&pool.buf(0)[4..7], &[0xA0, 0xB1, 0xC2]);
        }
    }

    #[test]
    fn rx_complete_queues_packet_until_app_releases_it() {
        let pool = PacketPool::<1, 16>::new();

        assert!(pool.rx_to_dma(0));
        unsafe {
            pool.header_mut(0).pipe = 3;
            pool.header_mut(0).length = 2;
            pool.buf_mut(0)[4..6].copy_from_slice(&[0x11, 0x22]);
        }

        pool.rx_complete(0, None);
        assert_eq!(
            pool.state[0].load(core::sync::atomic::Ordering::Acquire),
            state::RX_QUEUED
        );
        assert_eq!(pool.try_receive_rx(), Some(0));
        assert_eq!(pool.try_receive_rx(), None);
        assert!(!pool.rx_to_dma(0));

        unsafe {
            assert_eq!(pool.header(0).pipe, 3);
            assert_eq!(pool.header(0).length, 2);
            assert_eq!(&pool.buf(0)[4..6], &[0x11, 0x22]);
        }

        pool.release_rx(0);
        assert_eq!(
            pool.state[0].load(core::sync::atomic::Ordering::Acquire),
            state::FREE
        );
        assert!(pool.rx_to_dma(0));
    }

    #[test]
    fn queue_full_publication_releases_claim_and_reuse_clears_metadata() {
        use crate::config::Channel;
        use crate::rx_metadata::{SharedReceiverContext, publish_new_rx};

        let pool = PacketPool::<1, 16>::new();
        // With N queue entries and N exclusive claims, full cannot occur in
        // normal operation. Inject queue pressure to exercise fail-closed cleanup.
        pool.rx_queue.try_send(0).unwrap();
        let mut context = SharedReceiverContext::new(Some(|| Some(123)));
        context.prepare_session(Channel(7), true).unwrap();
        assert!(pool.rx_to_dma(0));
        publish_new_rx(&pool, 0, context.snapshot());
        assert_eq!(pool.rx_counters().queue_rejects, 1);

        assert_eq!(
            pool.state[0].load(core::sync::atomic::Ordering::Acquire),
            state::FREE
        );
        assert_eq!(pool.try_receive_rx(), Some(0));
        assert!(pool.rx_to_dma(0));
        pool.rx_complete(0, None);
        let held = crate::isr::ReceivedPacket::from_pool(&pool, pool.try_receive_rx().unwrap());
        assert_eq!(held.metadata(), None);
        drop(held);
        assert!(pool.rx_to_dma(0));
    }
}
