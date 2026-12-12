use super::{Actor, Error, REQUEST_WAKE, RESULT_WAKE, Request, Ticket, access, wait};

impl Actor {
    /// The actor stays borrowed until completion or cancellation, so the
    /// private result signal has only one waiter.
    pub(crate) async fn call(&mut self, request: Request) -> Result<i32, Error> {
        let ticket = access(
            |state| {
                let result = state.reserve(request);
                let wake = result.is_ok();
                (result, wake)
            },
            || REQUEST_WAKE.signal(()),
        )??;
        let mut pending = Pending {
            ticket,
            active: true,
        };
        loop {
            if let Some(result) = access(|state| (state.take_result(ticket), false), || {})?? {
                pending.active = false;
                return Ok(result);
            }
            wait(&RESULT_WAKE).await?;
        }
    }
}

struct Pending {
    ticket: Ticket,
    active: bool,
}
impl Drop for Pending {
    fn drop(&mut self) {
        // Moving a polled call into IRQ context violates the thread-only contract.
        // Fail-stop rather than enter a CS there or silently leak a reservation.
        let canceled = access(
            |state| {
                if self.active {
                    (state.cancel(self.ticket), false)
                } else {
                    (Ok(()), false)
                }
            },
            || {},
        );
        assert!(matches!(canceled, Ok(Ok(()))));
    }
}
