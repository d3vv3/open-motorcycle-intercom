//! Register-independent autonomous cutoff protocol. No physical timing claim.

pub const START_LEAD_US: u32 = 20;
pub const START_MARGIN_US: u32 = 2;
pub const MAX_REMAINING_US: u32 = i32::MAX as u32;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    Unavailable,
    Expired,
    HardwareFault,
}

/// Implementations must capture TIMER4 BEFORE reading the shared TIMER0 clock.
/// Programming must finish well before the parked half-wrap compare; neither
/// this protocol nor its 20 us lead bounds CPU stalls or MMIO latency.
pub trait Registers {
    fn pair(&mut self) -> Option<(u32, u64)>;
    fn group_off(&mut self);
    fn group_on(&mut self);
    fn group_enabled(&mut self) -> bool;
    fn cutoff_route(&mut self, enabled: bool);
    fn deadline_interrupt(&mut self, enabled: bool);
    fn clear_pending(&mut self);
    fn event(&mut self, index: usize) -> bool;
    fn clear_event(&mut self, index: usize);
    fn write_cc(&mut self, index: usize, raw: u32);
    fn read_cc(&mut self, index: usize) -> u32;
    fn radio_disable(&mut self);
}

#[derive(Clone, Copy)]
struct Arm<E> {
    epoch: E,
    deadline: u64,
    raw: u32,
    launched: bool,
}

pub struct State<E> {
    active: Option<Arm<E>>,
    expired: Option<E>,
}

impl<E: Copy + Eq> Default for State<E> {
    fn default() -> Self {
        Self::new()
    }
}

impl<E: Copy + Eq> State<E> {
    pub const fn new() -> Self {
        Self {
            active: None,
            expired: None,
        }
    }

    pub fn expired(&mut self, io: &mut impl Registers, epoch: E) -> bool {
        self.expired == Some(epoch)
            || self
                .active
                .is_some_and(|arm| arm.epoch == epoch && (io.event(0) || !io.group_enabled()))
    }

    pub fn disarm(&mut self, io: &mut impl Registers) {
        // Gate first, retaining a cutoff that was latched before event clearing.
        io.group_off();
        io.cutoff_route(false);
        io.deadline_interrupt(false);
        if let Some(arm) = self.active.take()
            && io.event(0)
        {
            self.expired = Some(arm.epoch);
        }
        io.clear_pending();
        for index in 0..6 {
            io.clear_event(index);
            let _ = io.event(index);
        }
    }

    fn fail(&mut self, io: &mut impl Registers, error: Error) -> Error {
        if error == Error::Expired {
            if let Some(arm) = self.active {
                self.expired = Some(arm.epoch);
            }
            io.group_off();
            io.radio_disable();
        }
        self.disarm(io);
        error
    }

    fn program(io: &mut impl Registers, index: usize, raw: u32) -> Result<(), Error> {
        io.clear_event(index);
        let _ = io.event(index);
        io.write_cc(index, raw);
        if io.read_cc(index) != raw {
            return Err(Error::HardwareFault);
        }
        io.clear_event(index);
        let _ = io.event(index);
        Ok(())
    }

    fn due(io: &mut impl Registers, arm: Arm<E>) -> Result<(u32, u64), Error> {
        let (raw, now) = io.pair().ok_or(Error::Unavailable)?;
        if io.event(0)
            || !io.group_enabled()
            || now >= arm.deadline
            || arm.raw.wrapping_sub(raw) == 0
            || arm.raw.wrapping_sub(raw) > MAX_REMAINING_US
        {
            return Err(Error::Expired);
        }
        Ok((raw, now))
    }

    pub fn arm(&mut self, io: &mut impl Registers, epoch: E, deadline: u64) -> Result<(), Error> {
        self.disarm(io);
        self.expired = None;
        let result = (|| {
            let (raw, now) = io.pair().ok_or(Error::Unavailable)?;
            let Some(remaining) = deadline.checked_sub(now) else {
                self.expired = Some(epoch);
                return Err(Error::Expired);
            };
            if remaining == 0 {
                self.expired = Some(epoch);
                return Err(Error::Expired);
            }
            if remaining > u64::from(MAX_REMAINING_US) {
                return Err(Error::Unavailable);
            }
            self.active = Some(Arm {
                epoch,
                deadline,
                raw: raw.wrapping_add(remaining as u32),
                launched: false,
            });
            Self::program(io, 1, raw.wrapping_add(0x8000_0000))?;
            // The ONLY gate enable. Cutoff route is still off and START parked.
            io.group_on();
            Self::program(io, 0, self.active.unwrap().raw)?;
            io.cutoff_route(true);
            io.deadline_interrupt(true);
            Self::due(io, self.active.unwrap())?;
            Ok(())
        })();
        result.map_err(|error| {
            if error == Error::Expired {
                self.expired = Some(epoch);
            }
            self.fail(io, error)
        })
    }

    pub fn launch(&mut self, io: &mut impl Registers, epoch: E) -> Result<(), Error> {
        self.try_launch(io, epoch)
            .map_err(|error| self.fail(io, error))
    }

    fn try_launch(&mut self, io: &mut impl Registers, epoch: E) -> Result<(), Error> {
        if self.expired == Some(epoch) {
            return Err(Error::Expired);
        }
        let arm = self.active.ok_or(Error::Unavailable)?;
        if arm.epoch != epoch || arm.launched {
            return Err(Error::HardwareFault);
        }
        let (raw, now) = Self::due(io, arm)?;
        if arm.raw.wrapping_sub(raw) <= START_LEAD_US + START_MARGIN_US
            || arm.deadline - now <= u64::from(START_LEAD_US + START_MARGIN_US)
        {
            return Err(Error::Expired);
        }
        let start = raw.wrapping_add(START_LEAD_US);
        Self::program(io, 1, start)?;
        let (after, _) = Self::due(io, arm)?;
        let lead = start.wrapping_sub(after);
        if io.event(1) || lead <= START_MARGIN_US || lead > MAX_REMAINING_US {
            return Err(Error::Expired);
        }
        self.active.as_mut().unwrap().launched = true;
        Ok(())
    }

    /// Stale IRQs without the current compare event cannot mutate the epoch.
    pub fn on_interrupt(&mut self, io: &mut impl Registers) -> bool {
        if let Some(arm) = self.active
            && io.event(0)
        {
            self.expired = Some(arm.epoch);
            io.group_off();
            io.deadline_interrupt(false);
            io.clear_event(0);
            let _ = io.event(0);
            io.clear_pending();
            return true;
        }
        io.clear_pending();
        false
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;

    struct Fake {
        raw: u32,
        now: u64,
        clock: bool,
        cc: [u32; 6],
        events: [bool; 6],
        group: bool,
        route: bool,
        interrupt: bool,
        enables: u32,
        disables: u32,
        tx: u32,
        old_latch: bool,
        jump_on_write: Option<(usize, u32)>,
        bad_readback: bool,
    }
    impl Fake {
        fn new() -> Self {
            Self {
                raw: 100,
                now: 1000,
                clock: true,
                cc: [0; 6],
                events: [false; 6],
                group: false,
                route: false,
                interrupt: false,
                enables: 0,
                disables: 0,
                tx: 0,
                old_latch: false,
                jump_on_write: None,
                bad_readback: false,
            }
        }
        fn advance(&mut self, ticks: u32) {
            let before = self.raw;
            self.raw = self.raw.wrapping_add(ticks);
            self.now += u64::from(ticks);
            // Model chronological compare events, including cutoff before START.
            let cutoff = self.cc[0].wrapping_sub(before);
            let start = self.cc[1].wrapping_sub(before);
            if start > 0
                && start <= ticks
                && self.group
                && !(self.route && cutoff > 0 && cutoff <= start)
            {
                self.tx += 1;
            }
            for index in 0..6 {
                let delta = self.cc[index].wrapping_sub(before);
                if delta > 0 && delta <= ticks {
                    self.events[index] = true;
                }
            }
            if self.events[0] && self.route {
                self.group = false;
                self.disables += 1;
            }
        }
        fn assert_off(&self) {
            assert!(!self.group);
            assert!(!self.route);
            assert!(!self.interrupt);
        }
    }
    impl Registers for Fake {
        fn pair(&mut self) -> Option<(u32, u64)> {
            self.clock.then_some((self.raw, self.now))
        }
        fn group_off(&mut self) {
            self.group = false;
        }
        fn group_on(&mut self) {
            assert!(!self.route);
            assert_eq!(self.cc[1], self.raw.wrapping_add(0x8000_0000));
            self.group = true;
            self.enables += 1;
        }
        fn group_enabled(&mut self) -> bool {
            self.group
        }
        fn cutoff_route(&mut self, enabled: bool) {
            self.route = enabled;
        }
        fn deadline_interrupt(&mut self, enabled: bool) {
            self.interrupt = enabled;
        }
        fn clear_pending(&mut self) {}
        fn event(&mut self, index: usize) -> bool {
            self.events[index]
        }
        fn clear_event(&mut self, index: usize) {
            self.events[index] = false;
        }
        fn write_cc(&mut self, index: usize, raw: u32) {
            if index == 0 {
                assert!(!self.interrupt);
                assert!(!self.route);
            }
            if self.old_latch {
                self.events[index] = true;
            }
            self.cc[index] = raw;
            if let Some((selected, ticks)) = self.jump_on_write
                && selected == index
            {
                self.jump_on_write = None;
                self.advance(ticks);
            }
        }
        fn read_cc(&mut self, index: usize) -> u32 {
            self.cc[index] ^ u32::from(self.bad_readback)
        }
        fn radio_disable(&mut self) {
            assert!(!self.group);
            self.disables += 1;
        }
    }

    #[test]
    fn disarm_preserves_capture_value_and_latched_expiry_for_later_diagnostics() {
        let mut io = Fake::new();
        let mut state = State::new();
        state.arm(&mut io, 1, 1100).unwrap();
        io.cc[2] = 175;
        io.events[0] = true;
        io.events[2] = true;
        state.disarm(&mut io);
        io.assert_off();
        assert_eq!(io.cc[2], 175);
        assert!(io.events.iter().all(|event| !event));
        assert!(state.expired(&mut io, 1));
        assert!(!state.expired(&mut io, 2));
    }

    #[test]
    fn group_enabled_only_once_in_arm_and_scheduled_start_is_real() {
        let mut io = Fake::new();
        let mut state = State::new();
        state.arm(&mut io, 1, 1100).unwrap();
        assert_eq!(io.cc[0], 200);
        state.launch(&mut io, 1).unwrap();
        assert_eq!(io.cc[1], 120);
        assert_eq!(io.enables, 1);
        assert_eq!(io.tx, 0);
        io.advance(20);
        assert_eq!(io.tx, 1);
        io.advance(80);
        assert!(!io.group);
        assert!(state.expired(&mut io, 1));
        state.disarm(&mut io);
        state.disarm(&mut io);
        assert!(state.expired(&mut io, 1));
        io.assert_off();
    }

    #[test]
    fn old_compare_latched_while_masked_is_removed_after_write() {
        let mut io = Fake::new();
        io.old_latch = true;
        let mut state = State::new();
        state.arm(&mut io, 1, 1100).unwrap();
        assert!(!io.events[0]);
        assert!(!io.events[1]);
        assert!(!state.on_interrupt(&mut io));
        assert!(!state.expired(&mut io, 1));
        state.launch(&mut io, 1).unwrap();
        assert!(!io.events[1]);
    }

    #[test]
    fn crossing_target_with_route_off_requires_software_cut() {
        let mut io = Fake::new();
        io.jump_on_write = Some((0, 101));
        let mut state = State::new();
        assert_eq!(state.arm(&mut io, 7, 1100), Err(Error::Expired));
        io.assert_off();
        assert!(state.expired(&mut io, 7));
        assert_eq!(io.disables, 1);
        assert_eq!(io.tx, 0);
    }

    #[test]
    fn wrapped_raw_and_exact_remaining_bounds() {
        let mut io = Fake::new();
        io.raw = u32::MAX - 9;
        let mut state = State::new();
        state.arm(&mut io, 1, 1100).unwrap();
        assert_eq!(io.cc[0], 90);
        state.launch(&mut io, 1).unwrap();
        assert_eq!(io.cc[1], 10);
        state.disarm(&mut io);
        state
            .arm(&mut io, 2, 1000 + u64::from(MAX_REMAINING_US))
            .unwrap();
        state.disarm(&mut io);
        assert_eq!(
            state.arm(&mut io, 3, 1001 + u64::from(MAX_REMAINING_US)),
            Err(Error::Unavailable)
        );
        io.assert_off();
        assert_eq!(state.arm(&mut io, 4, 1000), Err(Error::Expired));
        assert!(state.expired(&mut io, 4));
        assert_eq!(state.arm(&mut io, 5, 999), Err(Error::Expired));
        assert!(state.expired(&mut io, 5));
        io.assert_off();
        io.clock = false;
        assert_eq!(state.arm(&mut io, 6, 1100), Err(Error::Unavailable));
        io.assert_off();
    }

    #[test]
    fn cutoff_during_payload_preparation_cannot_reenable_or_cpu_launch() {
        let mut io = Fake::new();
        let mut state = State::new();
        state.arm(&mut io, 1, 1100).unwrap();
        io.advance(100);
        assert!(!io.group);
        assert_eq!(state.launch(&mut io, 1), Err(Error::Expired));
        io.advance(100);
        assert_eq!(io.enables, 1);
        assert_eq!(io.tx, 0);
        io.assert_off();
    }

    #[test]
    fn close_start_margin_and_start_at_deadline_rejected() {
        for remaining in [20, 21, 22, 23] {
            let mut io = Fake::new();
            let mut state = State::new();
            state.arm(&mut io, 1, 1000 + remaining).unwrap();
            let result = state.launch(&mut io, 1);
            if remaining <= 22 {
                assert_eq!(result, Err(Error::Expired));
                io.assert_off();
                assert_eq!(io.tx, 0);
            } else {
                result.unwrap();
                assert_eq!(io.cc[1], 120);
            }
        }
    }

    #[test]
    fn every_launch_error_disables_routes_before_return() {
        for failure in 0..5 {
            let mut io = Fake::new();
            let mut state = State::new();
            state.arm(&mut io, 1, 1100).unwrap();
            match failure {
                0 => io.clock = false,
                1 => {}
                2 => {
                    state.launch(&mut io, 1).unwrap();
                }
                3 => io.bad_readback = true,
                _ => io.jump_on_write = Some((1, 20)),
            }
            assert!(
                state
                    .launch(&mut io, if failure == 1 { 2 } else { 1 })
                    .is_err()
            );
            io.assert_off();
            assert_eq!(io.enables, 1);
            // A real START can precede a late programming error. No DMA claim
            // is released by this helper; facade DISARM/quiescence must follow.
            assert_eq!(io.tx, u32::from(failure == 4));
        }
    }

    #[test]
    fn stale_irq_does_not_change_current_epoch_and_cutoff_is_cached() {
        let mut io = Fake::new();
        let mut state = State::new();
        state.arm(&mut io, 1, 1100).unwrap();
        io.advance(100);
        state.disarm(&mut io);
        state.arm(&mut io, 2, 1200).unwrap();
        assert!(!state.on_interrupt(&mut io));
        assert!(!state.expired(&mut io, 1));
        assert!(!state.expired(&mut io, 2));
        state.launch(&mut io, 2).unwrap();
        io.advance(100);
        assert!(state.on_interrupt(&mut io));
        assert!(state.expired(&mut io, 2));
        assert!(!state.expired(&mut io, 1));
        state.disarm(&mut io);
        assert!(state.expired(&mut io, 2));
        io.assert_off();
    }
}
