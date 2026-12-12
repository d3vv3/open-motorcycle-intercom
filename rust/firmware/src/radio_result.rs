use crate::actor_policy::{TxCounters, TxTerminal};
use openhelmet_protocol::protocol_tx::{RadioSendResult, SubmissionDisposition};
use openhelmet_protocol::runtime::{EBUSY, EINVAL, ENOTSUP};
use openhelmet_radio::{TxFault, TxOutcome, error::Error};

pub fn error_errno(error: Error) -> i32 {
    match error {
        Error::TxFull | Error::RxEmpty | Error::OutOfMemory => -11,
        Error::InvalidParam | Error::InvalidAddress => EINVAL,
        Error::NotReady => ENOTSUP,
        Error::Busy => EBUSY,
        Error::RadioFault => -5,
    }
}

pub fn fault_errno(fault: TxFault) -> i32 {
    match fault {
        TxFault::WrongContext => -1,
        TxFault::Busy => EBUSY,
        TxFault::NotReady => ENOTSUP,
        TxFault::TimedOut | TxFault::Deadline => -110,
        TxFault::Cancelled => -125,
        TxFault::StaleEpoch => -116,
        TxFault::RxEpochOverflow => -75,
        TxFault::ReceiverUnavailable => -11,
        TxFault::DeadlineGuardFault | TxFault::PowerCycled | TxFault::ClockRegressed => -5,
    }
}

pub fn launch_error(error: Error) -> RadioSendResult {
    // A failed launch may have touched hardware before returning an error.
    RadioSendResult {
        code: error_errno(error),
        disposition: SubmissionDisposition::Unknown,
    }
}

pub fn record_outcome(tx: &mut TxCounters, outcome: TxOutcome) -> RadioSendResult {
    let (terminal, rc) = match outcome {
        TxOutcome::PhysicalComplete => (TxTerminal::PhysicalComplete, 0),
        TxOutcome::Pending => (TxTerminal::Pending, -5),
        TxOutcome::Fault(fault @ (TxFault::Deadline | TxFault::TimedOut)) => {
            (TxTerminal::Deadline, fault_errno(fault))
        }
        TxOutcome::Fault(fault) => (TxTerminal::Fault, fault_errno(fault)),
    };
    tx.record_send_result(terminal, rc)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn retry_errno_does_not_determine_submission() {
        for error in [Error::OutOfMemory, Error::RxEmpty, Error::TxFull] {
            let result = launch_error(error);
            assert_eq!(result.code, -11);
            assert_eq!(result.disposition, SubmissionDisposition::Unknown);
        }
        let mut tx = TxCounters::default();
        let result = record_outcome(&mut tx, TxOutcome::Fault(TxFault::ReceiverUnavailable));
        assert_eq!(result.code, -11);
        assert_eq!(result.disposition, SubmissionDisposition::Accepted);
        assert_eq!((tx.attempted, tx.fault), (1, 1));
    }

    #[test]
    fn both_timeout_paths_count_as_deadlines() {
        let mut tx = TxCounters::default();
        for fault in [TxFault::Deadline, TxFault::TimedOut] {
            assert_eq!(record_outcome(&mut tx, TxOutcome::Fault(fault)).code, -110);
        }
        assert_eq!((tx.attempted, tx.deadline, tx.fault), (2, 2, 0));
    }
}
