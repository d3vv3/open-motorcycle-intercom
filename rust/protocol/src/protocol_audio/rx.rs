use super::*;

impl Runtime {
    /// Direct audio RX, after outer RX has supplied readable header/backing bytes.
    /// Deliberately does not invent version/channel/outer-length validation here.
    /// Await presence outputs before actual BridgeDeliver IO. Cancellation keeps
    /// prior RX state; no delivery result, relay enqueue, rollback or replay is synthesized.
    pub async fn audio_process_rx_packet_async(
        &mut self,
        data: &[u8],
        rssi: i8,
        received_us: i64,
        p: &mut impl AdaptivePlatform,
    ) -> Result<bool, Error> {
        if !accepts_protocol_algorithms(p.integration(), p.owned_protocol_algorithms())
            || !p.owned_audio_wrappers()
        {
            return Err(Error::NotIntegrated);
        }
        let raw = data.get(..9).ok_or(Error::ShortPayload)?;
        let t = raw[1];
        if t == 1 {
            inc(&mut self.audio_state.counters.rf_rx_malformed);
            return Ok(true);
        }
        if t != 13 {
            return Ok(false);
        }
        if self.membership.state != State::Active {
            inc(&mut self.audio_state.counters.rf_rx_inactive_drop);
            return Ok(true);
        }
        let id = raw[2];
        let flags = raw[5];
        let ttl = raw[4];
        if !c::node_id_valid(id) {
            inc(&mut self.audio_state.counters.rf_rx_malformed);
            return Ok(true);
        }
        let adaptive = self.protocol.adaptive.snapshot();
        if adaptive.members & c::node_bit(id) == 0
            || !a::identity_valid(Some(&adaptive.nodes[usize::from(id - 1)].identity))
            || ttl != if flags & 2 != 0 { 1 } else { 2 }
        {
            inc(&mut self.audio_state.counters.rf_rx_malformed);
            return Ok(true);
        }
        if id == self.membership.node_id {
            inc(&mut self.audio_state.counters.rf_rx_self_drop);
            return Ok(true);
        }
        let len = usize::from(u16::from_le_bytes([raw[7], raw[8]]));
        let payload = data.get(9..9 + len).ok_or(Error::ShortPayload)?;
        let Some(bundle) = b::audio_bundle_parse(payload) else {
            inc(&mut self.audio_state.counters.bundle_bad);
            inc(&mut self.audio_state.counters.rf_rx_malformed);
            return Ok(true);
        };
        if !c::audio_replay_accept(
            Some(&mut self.dedupe),
            id,
            bundle.current_seq,
            false,
            p.uptime_ms() as u32,
        ) {
            inc(&mut self.audio_state.counters.rf_rx_duplicate_drop);
            return Ok(true);
        }
        inc(&mut self.audio_state.counters.bundle_rx);
        self.audio_state.counters.bundle_max_bytes =
            self.audio_state.counters.bundle_max_bytes.max(len as u32);
        if flags & 2 == 0 {
            self.update_peer_last_seen_impl(id, rssi, p).await;
        } else {
            self.note_peer_presence(id, p);
        }
        self.note_audio_activity(id, bundle.flags & b::CURRENT_ACTIVE, p);
        if self.membership.role == Role::Coordinator {
            self.audio_update_speaker_grants(p);
        }
        self.track_rf_e2e_sequence(id, bundle.current_seq);
        inc(&mut self.audio_state.counters.rf_rx_audio_ok);
        let gate = self.audio_state.boundary;
        if gate.enabled && received_us >= gate.receipt_cutoff_us {
            let mut delivery = [0; 200];
            delivery[..len].copy_from_slice(payload);
            delivery[3] = (delivery[3] & !b::RELAYED) | if flags & 2 != 0 { b::RELAYED } else { 0 };
            let effect = AudioEffect::BridgeDeliver {
                source: id,
                bundle: &delivery[..len],
            };
            let result = p.audio_effect_async(effect).await;
            if result == 0 {
                inc(&mut self.audio_state.counters.audio_fwd);
                inc(&mut self.audio_state.counters.spi_out_frames);
                inc(&mut self.audio_state.counters.spi_out_ok);
            } else {
                inc(&mut self.audio_state.counters.spi_out_drop);
            }
        }
        if ttl == 2
            && flags & 2 == 0
            && flags & 1 != 0
            && self.relay_permitted_for_source(id, flags)
            && (p.uptime_ms() as u32).wrapping_sub((received_us / 1000) as u32) <= FRAME_MS
        {
            self.enqueue_relay_packet(
                &data[..9 + len],
                ttl - 1,
                flags | 2,
                (received_us / 1000) as u32,
            );
        }
        Ok(true)
    }
}
