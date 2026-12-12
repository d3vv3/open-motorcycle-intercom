#![no_std]
#![forbid(unsafe_code)]

pub mod actor_policy;
#[cfg(feature = "nonblocking-bridge-delivery")]
pub mod bridge_delivery;
#[cfg(all(test, feature = "nonblocking-bridge-delivery"))]
mod bridge_delivery_actor_tests;
pub mod bridge_rpc;
pub mod cancel;
pub mod clock;
pub mod deadline;
pub mod diagnostics;
pub mod receiver;
#[cfg(feature = "reset-diagnostics")]
pub mod reset_diagnostics;
#[cfg(feature = "rx-blocking-trace")]
pub mod rx_blocking_trace;
#[cfg(all(test, feature = "same-slot-audio-refit"))]
mod same_slot_refit_tests;
#[cfg(feature = "slot-entry-trace")]
pub mod slot_entry_trace;
#[cfg(feature = "sync-trace")]
pub mod sync_trace;
pub mod timing;
pub mod timing_clock;
pub mod transport;
#[cfg(feature = "sync-trace")]
pub mod tx_diagnostics;
#[cfg(feature = "sync-trace")]
pub mod tx_end_capture;
#[cfg(feature = "sync-trace")]
pub mod tx_failure_trace;

use nrf_embassy::bridge::{MAX_PAYLOAD, TRANSFER_SIZE};
use openhelmet_wire::bridge as frame;

/// Preserve framing, sequence, v6 membership and padding, but do not advertise
/// LC3 readiness before the radio/protocol/audio adapters actually exist.
pub fn unsupported_status_tx(input: &[u8; TRANSFER_SIZE]) -> [u8; TRANSFER_SIZE] {
    let mut output = *input;
    if let Ok(decoded) = frame::decode(input, MAX_PAYLOAD)
        && decoded.frame_type == 2
        && decoded.payload.len() >= 10
        && decoded.payload[3] == 6
    {
        let mut payload = [0; MAX_PAYLOAD];
        let len = decoded.payload.len();
        payload[..len].copy_from_slice(decoded.payload);
        payload[7..10].fill(0);
        frame::encode(
            &mut output,
            MAX_PAYLOAD,
            decoded.seq,
            decoded.frame_type,
            &payload[..len],
        );
    }
    output
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unsupported_status_crc_valid_and_other_fields_preserved() {
        for seq in [0, 1, 254, 255] {
            let mut input = [0x5a; TRANSFER_SIZE];
            let payload = [2, 255, 7, 6, 3, 255, 9, 0xa5, 2, 20, 42];
            let len = frame::encode(&mut input, MAX_PAYLOAD, seq, 2, &payload);
            let output = unsupported_status_tx(&input);
            let decoded = frame::decode(&output, MAX_PAYLOAD).unwrap();
            assert_eq!(decoded.seq, seq);
            assert_eq!(decoded.frame_type, 2);
            assert_eq!(&decoded.payload[..7], &payload[..7]);
            assert_eq!(&decoded.payload[7..10], &[0, 0, 0]);
            assert_eq!(decoded.payload[10], 42);
            assert_eq!(output[1], input[1]);
            assert_eq!(&output[len..], &input[len..]);
            assert_ne!(decoded.payload[7..10], [0xa5, 2, 20]);
            assert_eq!(unsupported_status_tx(&output), output);
        }
    }

    #[test]
    fn non_status_idle_and_invalid_crc_are_not_rewritten() {
        let idle = [0; TRANSFER_SIZE];
        assert_eq!(unsupported_status_tx(&idle), idle);
        let mut input = [0; TRANSFER_SIZE];
        let len = frame::encode(&mut input, MAX_PAYLOAD, 8, 3, &[7, 1, 9, 255]);
        assert_eq!(unsupported_status_tx(&input), input);
        input[len - 1] ^= 1;
        assert_eq!(unsupported_status_tx(&input), input);
    }
}
