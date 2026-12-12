use super::*;

impl Runtime {
    pub fn audio_capture_ingress(&self) -> IngressToken {
        IngressToken::from_gate(self.audio_state.boundary)
    }
    pub fn ingress_admission_gate(&self) -> IngressAdmissionGate {
        IngressAdmissionGate {
            enabled: self.audio_state.ingress_enabled && self.audio_state.boundary.enabled,
            epoch: self.audio_state.boundary.epoch,
        }
    }
    /// Select a single external 16-entry mailbox after Runtime initialization.
    /// Busy local storage is never purged or otherwise changed by this call.
    pub fn use_external_ingress(&mut self) -> Result<(), i32> {
        if self.audio_state.ingress_used != 0 {
            return Err(EBUSY);
        }
        self.audio_state.external_ingress = true;
        Ok(())
    }
    pub(crate) fn reset_ingress_mode(&mut self) {
        self.audio_state.external_ingress = false;
    }
    /// Apply completed producer/purge deltas, not anticipated queue operations.
    /// No processing counters or work/log effects are synthesized here.
    pub fn account_external_ingress(&mut self, delta: IngressDeltaAccounting) -> Result<(), i32> {
        if !self.audio_state.external_ingress {
            return Err(ENOTSUP);
        }
        let counters = &mut self.audio_state.counters;
        counters.ingress_msgq_drop = counters
            .ingress_msgq_drop
            .wrapping_add(delta.overwritten)
            .wrapping_add(delta.failed_enqueue);
        counters.tx_overwrite = counters.tx_overwrite.wrapping_add(delta.overwritten);
        counters.ingress_purge_drop = counters.ingress_purge_drop.wrapping_add(delta.purged);
        Ok(())
    }
    /// Apply the scalar count of malformed bundles rejected by the external
    /// producer. The caller takes/resets its pending count exactly once.
    pub fn account_external_ingress_validation(&mut self, count: u32) -> Result<(), i32> {
        if !self.audio_state.external_ingress {
            return Err(ENOTSUP);
        }
        self.audio_state.counters.bundle_bad =
            self.audio_state.counters.bundle_bad.wrapping_add(count);
        Ok(())
    }
    /// Process one already-dequeued external message. This is not producer ACK:
    /// ACK acknowledges completed mailbox publication, not future actor acceptance.
    /// The caller owns capacity, serialized drop-oldest publication and purge.
    /// Valid requests are trusted as already admitted; this immutable validation
    /// type cannot prove publication. Closing admission without purge preserves
    /// accepted messages. Processing rechecks epoch, ACTIVE state and local enable.
    pub fn consume_prepared_ingress(
        &mut self,
        prepared: &PreparedIngress,
        p: &mut impl AdaptivePlatform,
    ) -> i32 {
        if !self.audio_state.external_ingress
            || !accepts_protocol_algorithms(p.integration(), p.owned_protocol_algorithms())
            || !p.owned_audio_wrappers()
        {
            return ENOTSUP;
        }
        let request = match prepared.request() {
            Ok(request) => request,
            Err(_) => {
                inc(&mut self.audio_state.counters.bundle_bad);
                return EINVAL;
            }
        };
        if request.captured_epoch != self.audio_state.boundary.epoch {
            return EAGAIN;
        }
        self.process_audio_ingress(&request.entry, p)
    }
    pub(super) fn process_audio_ingress(
        &mut self,
        entry: &AudioEntry,
        p: &mut impl AdaptivePlatform,
    ) -> i32 {
        if self.membership.state != State::Active || !self.audio_state.boundary.enabled {
            inc(&mut self.audio_state.counters.ingress_inactive_drop);
            return EAGAIN;
        }
        let data = &entry.data[..usize::from(entry.len)];
        let bundle = if entry.packet_type == 13 {
            b::audio_bundle_parse(data)
        } else {
            None
        };
        let Some(bundle) = bundle else {
            inc(&mut self.audio_state.counters.bundle_bad);
            return EINVAL;
        };
        let flags = bundle.flags & b::CURRENT_ACTIVE;
        self.audio_state.counters.bundle_max_bytes = self
            .audio_state
            .counters
            .bundle_max_bytes
            .max(u32::from(entry.len));
        let seq = c::seq16_accept(
            Some(&mut self.audio_state.spi_seq[usize::from(self.membership.node_id)]),
            bundle.current_seq,
        );
        if seq.classification == c::SeqClass::Gap {
            inc(&mut self.audio_state.counters.spi_in_gap_evt);
            self.audio_state.counters.spi_in_gap_fr = self
                .audio_state
                .counters
                .spi_in_gap_fr
                .wrapping_add(u32::from(seq.gap));
        } else if seq.classification == c::SeqClass::OldReset {
            inc(&mut self.audio_state.counters.spi_in_reset_evt);
        }
        inc(&mut self.audio_state.counters.spi_in_frames);
        inc(&mut self.audio_state.counters.spi_audio_in);
        self.audio_state.last_audio_in_time = p.uptime_ms() as u32;
        self.note_audio_activity(self.membership.node_id, flags, p);
        if flags != 0 {
            self.protocol.last_local_active_ms = p.uptime_ms() as u32;
        }
        self.adaptive_local_voice(flags != 0, p);
        if self.membership.slot_index >= 0 {
            let tts = p.audio_effect(AudioEffect::TimeToSlotUs) as i32;
            if tts >= 0 {
                inc(&mut self.audio_state.phase_hist[(tts as usize / 2000).min(9)]);
            }
        }
        if self.membership.role == Role::Coordinator {
            self.audio_update_speaker_grants(p);
        }
        let next = (self.audio_state.tx_head + 1) % 16;
        if next == self.audio_state.tx_tail {
            inc(&mut self.audio_state.counters.tx_ring_drop);
            self.audio_state.tx_tail = (self.audio_state.tx_tail + 1) % 16;
            self.audio_state.deferred_pending = false;
            self.audio_state.deferred_seq = 0;
        }
        let target = &mut self.audio_state.tx[usize::from(self.audio_state.tx_head)];
        target.data[..data.len()].copy_from_slice(data);
        target.len = entry.len;
        target.audio_flags = flags;
        target.packet_type = entry.packet_type;
        self.audio_state.tx_head = next;
        self.audio_state.tx_depth_dbg = self.audio_state.tx_depth();
        0
    }
    pub fn audio_admit_ingress(
        &mut self,
        request: IngressRequest,
        p: &mut impl AdaptivePlatform,
    ) -> i32 {
        if self.audio_state.external_ingress
            || !accepts_protocol_algorithms(p.integration(), p.owned_protocol_algorithms())
            || !p.owned_audio_wrappers()
        {
            return ENOTSUP;
        }
        let s = &mut self.audio_state;
        if !s.ingress_enabled || !s.boundary.enabled || request.captured_epoch != s.boundary.epoch {
            return EAGAIN;
        }
        if s.ingress_used == 16 {
            s.ingress_read = (s.ingress_read + 1) % 16;
            s.ingress_used -= 1;
            inc(&mut s.counters.ingress_msgq_drop);
            inc(&mut s.counters.tx_overwrite);
        }
        s.ingress[usize::from(s.ingress_write)] = request.entry;
        s.ingress_write = (s.ingress_write + 1) % 16;
        s.ingress_used += 1;
        s.work_pending = true;
        p.audio_effect(AudioEffect::SubmitWork);
        0
    }
    pub fn audio_send_v2(&mut self, data: &[u8], p: &mut impl AdaptivePlatform) -> i32 {
        if rejects_nonstrict_hardware(p) {
            return ENOTSUP;
        }
        let token = self.audio_capture_ingress();
        self.audio_admit_prepared(token.validate(data), p)
    }
    pub fn audio_admit_prepared(
        &mut self,
        prepared: PreparedIngress,
        p: &mut impl AdaptivePlatform,
    ) -> i32 {
        if rejects_nonstrict_hardware(p) {
            return ENOTSUP;
        }
        match prepared.result {
            Ok(request) => self.audio_admit_ingress(request, p),
            Err(_) => {
                inc(&mut self.audio_state.counters.bundle_bad);
                EINVAL
            }
        }
    }
    pub fn audio_drain_ingress(&mut self, p: &mut impl AdaptivePlatform) {
        if rejects_nonstrict_hardware(p) {
            return;
        }
        while self.audio_state.ingress_used != 0 {
            let entry = self.audio_state.ingress[usize::from(self.audio_state.ingress_read)];
            self.audio_state.ingress_read = (self.audio_state.ingress_read + 1) % 16;
            self.audio_state.ingress_used -= 1;
            self.process_audio_ingress(&entry, p);
        }
    }
    pub fn audio_ingress_work_handler(&mut self, p: &mut impl AdaptivePlatform) {
        if rejects_nonstrict_hardware(p) {
            return;
        }
        self.audio_state.work_pending = false;
        self.audio_drain_ingress(p);
    }
}
