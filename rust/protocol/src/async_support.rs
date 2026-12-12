use core::future::Future;
use core::pin::{pin, Pin};
use core::task::{Context, Poll, Waker};

pub(super) use crate::test_support::finish;

pub(super) fn poll<F: Future>(future: Pin<&mut F>) -> Poll<F::Output> {
    future.poll(&mut Context::from_waker(Waker::noop()))
}

pub(super) fn finish_after_two_pending<F: Future>(future: F) -> F::Output {
    let mut future = pin!(future);
    assert!(poll(future.as_mut()).is_pending());
    assert!(poll(future.as_mut()).is_pending());
    match poll(future.as_mut()) {
        Poll::Ready(value) => value,
        Poll::Pending => panic!("operation did not complete on third poll"),
    }
}
