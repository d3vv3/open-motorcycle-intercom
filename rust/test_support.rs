use core::future::Future;
use core::pin::pin;
use core::task::{Context, Poll, Waker};

/// Poll deterministic host models, which advance without an interrupt source.
pub fn finish<F: Future>(future: F) -> F::Output {
    let mut future = pin!(future);
    for _ in 0..128 {
        if let Poll::Ready(value) = future
            .as_mut()
            .poll(&mut Context::from_waker(Waker::noop()))
        {
            return value;
        }
    }
    panic!("host model did not complete in 128 polls");
}
