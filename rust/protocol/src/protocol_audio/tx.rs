use super::*;

impl Runtime {
    pub(super) fn consume_local_audio_entries(&mut self, count: u8, success: bool) {
        {
            // Observe entries present before the existing tail advance; do not
            // change its policy even for test probes requesting past empty.
            let actual = count.min(self.audio_state.tx_depth());
            self.audio_state.counters.local_entries_consumed = self
                .audio_state
                .counters
                .local_entries_consumed
                .wrapping_add(u32::from(actual));
        }
        self.audio_state.tx_tail = (self.audio_state.tx_tail + count) % 16;
        self.audio_state.tx_depth_dbg = self.audio_state.tx_depth();
        if success && self.audio_state.tx_depth_dbg == 0 {
            inc(&mut self.audio_state.counters.tx_queue_drain);
        }
    }
    fn finish_local_entry(&mut self, outcome: LocalOutcome) {
        if outcome == LocalOutcome::NoTimeBeforeAttempt {
            // Nothing reached the radio. Keep speech for the next slot, where
            // a verified predecessor copy can carry both frames in one send.
            if let Some(seq) = self.local_tail_is_active_v2() {
                self.audio_state.deferred_pending = true;
                self.audio_state.deferred_seq = seq;
                self.audio_state.relay_contention_turn = false;
                return;
            }
            let actual = 1.min(self.audio_state.tx_depth());
            self.audio_state.counters.local_prefit_consumed = self
                .audio_state
                .counters
                .local_prefit_consumed
                .wrapping_add(u32::from(actual));
        }
        self.consume_local_audio_entries(1, outcome == LocalOutcome::Success);
    }
    pub(super) fn local_tail_is_active_v2(&self) -> Option<u16> {
        let entry = &self.audio_state.tx[usize::from(self.audio_state.tx_tail)];
        if entry.packet_type != 13 {
            return None;
        }
        let bundle = b::audio_bundle_parse(&entry.data[..usize::from(entry.len)])?;
        (bundle.flags & b::CURRENT_ACTIVE != 0).then_some(bundle.current_seq)
    }
    pub(super) fn deferred_tail_has_proven_successor(&self) -> bool {
        let s = &self.audio_state;
        if !s.deferred_pending || s.tx_depth() < 2 {
            return false;
        }
        let tail = &s.tx[usize::from(s.tx_tail)];
        let next = &s.tx[usize::from((s.tx_tail + 1) % 16)];
        if tail.packet_type != 13 || next.packet_type != 13 {
            return false;
        }
        let tail_bundle =
            b::audio_bundle_parse(&tail.data[..usize::from(tail.len)]).map(core_audio_bundle_view);
        let successor_bundle =
            b::audio_bundle_parse(&next.data[..usize::from(next.len)]).map(core_audio_bundle_view);
        c::successor_carries_prev1(
            s.deferred_seq,
            tail_bundle.as_ref(),
            successor_bundle.as_ref(),
        )
    }
    pub(super) async fn transmit_relay_audio_v2_impl(
        &mut self,
        packet: &mut [u8; 209],
        len: &mut usize,
        prev1: &mut bool,
        prev2: &mut bool,
        reserve: u32,
        p: &mut impl AdaptivePlatform,
    ) -> i32 {
        let payload_len = usize::from(u16::from_le_bytes([packet[7], packet[8]]));
        if payload_len != *len - 9 {
            inc(&mut self.audio_state.counters.bundle_bad);
            return EINVAL;
        }
        let Some(bundle) = b::audio_bundle_parse(&packet[9..*len]) else {
            inc(&mut self.audio_state.counters.bundle_bad);
            return EINVAL;
        };
        *prev1 = !bundle.previous1_data.is_empty();
        *prev2 = !bundle.previous2_data.is_empty();
        let remaining = p.audio_effect(AudioEffect::SlotRemainingUs) as u32;
        if remaining < reserve.wrapping_add(CURRENT_ONLY_AIRTIME_US) {
            return ETIME;
        }
        let (strips, count) = fit_candidates(*len, *prev1, *prev2, remaining.wrapping_sub(reserve));
        let mut bundle_len = payload_len;
        for _ in 0..strips.unwrap_or(count - 1) {
            let oldest_is_prev2 = *prev2;
            if !b::audio_bundle_strip_oldest(&mut packet[9..], &mut bundle_len) {
                inc(&mut self.audio_state.counters.bundle_bad);
                return EINVAL;
            }
            packet[7..9].copy_from_slice(&(bundle_len as u16).to_le_bytes());
            *len = 9 + bundle_len;
            if oldest_is_prev2 {
                inc(&mut self.audio_state.counters.prev2_stripped);
                *prev2 = false;
            } else {
                inc(&mut self.audio_state.counters.prev1_stripped);
                *prev1 = false;
            }
        }
        if strips.is_none() {
            inc(&mut self.audio_state.counters.bundle_late_drop);
            return ETIME;
        }
        p.radio_send_async(RadioSend {
            bytes: &packet[..*len],
            pipe: 0,
            address: [0xe7; 5],
        })
        .await
    }
    pub(super) async fn transmit_relay_entry_impl(
        &mut self,
        reserve: u32,
        p: &mut impl AdaptivePlatform,
    ) -> bool {
        let queued = self.session.relay_ring[usize::from(self.session.relay_tail)];
        let mut packet = [0; 209];
        let mut len = usize::from(queued.len);
        let mut prev1 = false;
        let mut prev2 = false;
        let ret = if (9..=209).contains(&len) && queued.data[1] == 13 {
            packet[..len].copy_from_slice(&queued.data[..len]);
            self.transmit_relay_audio_v2_impl(
                &mut packet,
                &mut len,
                &mut prev1,
                &mut prev2,
                reserve,
                p,
            )
            .await
        } else {
            inc(&mut self.audio_state.counters.bundle_bad);
            EINVAL
        };
        if ret == 0 {
            inc(&mut self.audio_state.counters.tx_count);
            self.session.relay_bitmap |= c::node_bit(packet[2]);
            inc(&mut self.audio_state.counters.bundle_tx);
            if prev1 {
                inc(&mut self.audio_state.counters.prev1_forwarded);
            }
            if prev2 {
                inc(&mut self.audio_state.counters.prev2_forwarded);
            }
        } else if ret != ETIME {
            inc(&mut self.protocol.stat_tx_fail);
        }
        self.session.relay_tail = (self.session.relay_tail + 1) % 16;
        ret == 0
    }
    pub(super) async fn transmit_local_entry_impl(
        &mut self,
        entry: &AudioEntry,
        flags: u8,
        retain_prev1: bool,
        reserve: u32,
        p: &mut impl AdaptivePlatform,
    ) -> LocalOutcome {
        let mut ret = EINVAL;
        let mut count_e2e = false;
        if entry.packet_type == 13 {
            let mut data = entry.data;
            let mut len = usize::from(entry.len);
            data[3] &= !b::RELAYED;
            if let Some(bundle) = b::audio_bundle_parse(&data[..len]) {
                let mut prev1 = !bundle.previous1_data.is_empty();
                let mut prev2 = !bundle.previous2_data.is_empty();
                let active = bundle.flags & b::CURRENT_ACTIVE;
                let remaining = p.audio_effect(AudioEffect::SlotRemainingUs) as u32;
                if remaining < reserve.wrapping_add(CURRENT_ONLY_AIRTIME_US) {
                    inc(&mut self.audio_state.counters.local_prefit_no_time);
                    return LocalOutcome::NoTimeBeforeAttempt;
                }
                let (strips, count) =
                    fit_candidates(9 + len, prev1, prev2, remaining.wrapping_sub(reserve));
                let mut stripped1 = false;
                let mut stripped2 = false;
                let mut valid = true;
                for _ in 0..strips.unwrap_or(count - 1) {
                    let oldest_is_prev2 = prev2;
                    if !oldest_is_prev2 && retain_prev1 {
                        return LocalOutcome::FallbackOriginal;
                    }
                    if !b::audio_bundle_strip_oldest(&mut data, &mut len) {
                        inc(&mut self.audio_state.counters.bundle_bad);
                        valid = false;
                        break;
                    }
                    if oldest_is_prev2 {
                        prev2 = false;
                        stripped2 = true;
                    } else {
                        prev1 = false;
                        stripped1 = true;
                    }
                }
                if stripped2 {
                    inc(&mut self.audio_state.counters.prev2_stripped);
                }
                if stripped1 {
                    inc(&mut self.audio_state.counters.prev1_stripped);
                }
                self.note_audio_activity(self.membership.node_id, active, p);
                if valid && strips.is_none() {
                    inc(&mut self.audio_state.counters.bundle_late_drop);
                    ret = ETIME;
                } else if valid {
                    inc(&mut self.audio_state.counters.rf_audio_try);
                    let seq = self.protocol.tx_seq;
                    self.protocol.tx_seq = seq.wrapping_add(1);
                    let result = self
                        .tx_send_packet_ex_classified_impl(
                            13,
                            &data[..len],
                            2,
                            flags,
                            self.membership.node_id,
                            seq,
                            p,
                        )
                        .await;
                    ret = result.code;
                }
                if ret == 0 {
                    inc(&mut self.audio_state.counters.bundle_tx);
                    self.audio_state.counters.bundle_max_bytes =
                        self.audio_state.counters.bundle_max_bytes.max(len as u32);
                    if prev1 {
                        inc(&mut self.audio_state.counters.prev1_forwarded);
                    }
                    if prev2 {
                        inc(&mut self.audio_state.counters.prev2_forwarded);
                    }
                    count_e2e = true;
                }
            } else {
                inc(&mut self.audio_state.counters.bundle_bad);
            }
        } else {
            inc(&mut self.audio_state.counters.bundle_bad);
        }
        if ret == 0 {
            inc(&mut self.audio_state.counters.tx_count);
            if count_e2e {
                inc(&mut self.audio_state.counters.rf_tx_frames);
            }
            inc(&mut self.audio_state.counters.rf_audio_ok);
            LocalOutcome::Success
        } else {
            if ret != ETIME {
                inc(&mut self.protocol.stat_tx_fail);
                inc(&mut self.audio_state.counters.rf_audio_fail);
            }
            LocalOutcome::Failed
        }
    }
    pub(super) fn note_tx_starvation(&mut self, p: &mut impl AdaptivePlatform) {
        let total = self.audio_state.counters.tx_starvation;
        if total != 0 && total % 64 == 1 {
            let time_to_slot = p.audio_effect(AudioEffect::TimeToSlotUs) as i32;
            p.audio_effect(AudioEffect::Starvation {
                total,
                role: self.membership.role,
                node: self.membership.node_id,
                slot: self.membership.slot_index,
                depth: self.audio_state.tx_depth_dbg,
                ingress: self.audio_state.ingress_used,
                time_to_slot,
            });
        }
    }
    pub async fn audio_slot_tx_handler_async(
        &mut self,
        _slot: u8,
        _frame: u32,
        p: &mut impl AdaptivePlatform,
    ) {
        if !accepts_protocol_algorithms(p.integration(), p.owned_protocol_algorithms()) {
            return;
        }
        self.audio_drain_ingress(p);
        let now = p.uptime_ms() as u32;
        while !self.relay_queue_empty()
            && now.wrapping_sub(
                self.session.relay_ring[usize::from(self.session.relay_tail)].queued_ms,
            ) > FRAME_MS
        {
            inc(&mut self.audio_state.counters.relay_ring_drop);
            self.session.relay_tail = (self.session.relay_tail + 1) % 16;
        }
        let recent = self.audio_state.counters.spi_audio_in != 0
            && now.wrapping_sub(self.audio_state.last_audio_in_time) < 120;
        self.audio_state.tx_depth_dbg = self.audio_state.tx_depth();
        let local = self.membership.state == State::Active
            && self.audio_state.tx_head != self.audio_state.tx_tail;
        let relay = !self.relay_queue_empty();
        let flags = 1 | if self.is_speaker_granted(self.membership.node_id) {
            4
        } else {
            0
        };
        if local
            && relay
            && !self.audio_state.deferred_pending
            && p.audio_effect(AudioEffect::SlotRemainingUs) as u32 >= 2 * CURRENT_ONLY_AIRTIME_US
        {
            let relay_first = self.audio_state.relay_contention_turn;
            self.audio_state.relay_contention_turn = !relay_first;
            if relay_first {
                self.transmit_relay_entry_impl(CURRENT_ONLY_AIRTIME_US, p)
                    .await;
                if p.audio_effect(AudioEffect::SlotRemainingUs) as u32 >= CURRENT_ONLY_AIRTIME_US {
                    let entry = self.audio_state.tx[usize::from(self.audio_state.tx_tail)];
                    let outcome = self
                        .transmit_local_entry_impl(&entry, flags, false, 0, p)
                        .await;
                    self.finish_local_entry(outcome);
                }
            } else {
                let entry = self.audio_state.tx[usize::from(self.audio_state.tx_tail)];
                let outcome = self
                    .transmit_local_entry_impl(&entry, flags, false, CURRENT_ONLY_AIRTIME_US, p)
                    .await;
                self.finish_local_entry(outcome);
                if p.audio_effect(AudioEffect::SlotRemainingUs) as u32 >= CURRENT_ONLY_AIRTIME_US {
                    self.transmit_relay_entry_impl(0, p).await;
                }
            }
            return;
        }
        let deferred = if local && relay && self.audio_state.relay_contention_turn {
            self.local_tail_is_active_v2()
        } else {
            None
        };
        if c::defer_local_tail(
            local,
            relay,
            self.audio_state.relay_contention_turn,
            deferred.is_some(),
        ) {
            self.audio_state.deferred_pending = true;
            self.audio_state.deferred_seq = deferred.unwrap_or(0);
            self.audio_state.relay_contention_turn = false;
            self.transmit_relay_entry_impl(0, p).await;
        } else if local {
            let proven = self.deferred_tail_has_proven_successor();
            let deferred_seq = self.audio_state.deferred_seq;
            self.audio_state.deferred_pending = false;
            self.audio_state.deferred_seq = 0;
            if proven {
                let entry = self.audio_state.tx[usize::from((self.audio_state.tx_tail + 1) % 16)];
                let outcome = self
                    .transmit_local_entry_impl(&entry, flags, true, 0, p)
                    .await;
                if outcome == LocalOutcome::NoTimeBeforeAttempt {
                    self.audio_state.deferred_pending = true;
                    self.audio_state.deferred_seq = deferred_seq;
                    self.audio_state.relay_contention_turn = false;
                    return;
                }
                if outcome == LocalOutcome::Success {
                    self.consume_local_audio_entries(2, true);
                    inc(&mut self.audio_state.counters.local_deferred_recovery);
                    if relay {
                        self.audio_state.relay_contention_turn = true;
                    }
                    return;
                }
                if outcome.failed() {
                    self.audio_state.relay_contention_turn = false;
                    return;
                }
            }
            let entry = self.audio_state.tx[usize::from(self.audio_state.tx_tail)];
            let outcome = self
                .transmit_local_entry_impl(&entry, flags, false, 0, p)
                .await;
            if relay && !self.audio_state.relay_contention_turn {
                self.audio_state.relay_contention_turn = true;
            }
            self.finish_local_entry(outcome);
        } else if relay {
            self.transmit_relay_entry_impl(0, p).await;
            self.audio_state.relay_contention_turn = false;
        } else if recent {
            inc(&mut self.audio_state.counters.tx_starvation);
            self.note_tx_starvation(p);
        }
    }
}
