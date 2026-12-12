#include "phone_internal.h"

static uint32_t sbc_sample_rate(uint8_t value)
{
    if (value & ESP_A2D_SBC_CIE_SF_48K) return 48000u;
    if (value & ESP_A2D_SBC_CIE_SF_44K) return 44100u;
    if (value & ESP_A2D_SBC_CIE_SF_32K) return 32000u;
    if (value & ESP_A2D_SBC_CIE_SF_16K) return 16000u;
    return 0u;
}

static void log_a2dp_peer(const char *event, const uint8_t *bda)
{
    ESP_LOGI(TAG, "A2DP %s peer=%02x:%02x:%02x:%02x:%02x:%02x", event,
             bda[0], bda[1], bda[2], bda[3], bda[4], bda[5]);
}

static bool sbc_channel_mode_supported(uint8_t mode)
{
    return (mode & (ESP_A2D_SBC_CIE_CH_MODE_MONO | ESP_A2D_SBC_CIE_CH_MODE_STEREO |
                    ESP_A2D_SBC_CIE_CH_MODE_DUAL_CHANNEL | ESP_A2D_SBC_CIE_CH_MODE_JOINT_STEREO)) != 0u;
}

static void clear_pending_sbc_locked(const uint8_t *bda)
{
    for (size_t i = 0; i < MAX_PENDING_SBC_CONFIGS; ++i) {
        if (s_phone.pending_sbc[i].valid &&
            (bda == NULL || memcmp(s_phone.pending_sbc[i].bda, bda, ESP_BD_ADDR_LEN) == 0)) {
            s_phone.pending_sbc[i].valid = false;
        }
    }
}

static void clear_mismatched_pending_sbc_locked(const uint8_t *bda)
{
    for (size_t i = 0; i < MAX_PENDING_SBC_CONFIGS; ++i) {
        if (s_phone.pending_sbc[i].valid &&
            memcmp(s_phone.pending_sbc[i].bda, bda, ESP_BD_ADDR_LEN) != 0) {
            s_phone.pending_sbc[i].valid = false;
        }
    }
}

static bool take_pending_sbc_locked(const uint8_t *bda, uint32_t *rate, uint8_t *channels)
{
    for (size_t i = 0; i < MAX_PENDING_SBC_CONFIGS; ++i) {
        if (s_phone.pending_sbc[i].valid &&
            memcmp(s_phone.pending_sbc[i].bda, bda, ESP_BD_ADDR_LEN) == 0) {
            *rate = s_phone.pending_sbc[i].rate;
            *channels = s_phone.pending_sbc[i].channels;
            s_phone.pending_sbc[i].valid = false;
            return true;
        }
    }
    return false;
}

static void cache_pending_sbc(const uint8_t *bda, uint32_t rate, uint8_t channels)
{
    size_t slot = MAX_PENDING_SBC_CONFIGS;
    for (size_t i = 0; i < MAX_PENDING_SBC_CONFIGS; ++i) {
        if (s_phone.pending_sbc[i].valid &&
            memcmp(s_phone.pending_sbc[i].bda, bda, ESP_BD_ADDR_LEN) == 0) {
            slot = i;
            break;
        }
        if (slot == MAX_PENDING_SBC_CONFIGS && !s_phone.pending_sbc[i].valid) slot = i;
    }
    if (slot == MAX_PENDING_SBC_CONFIGS) {
        return;
    }
    memcpy(s_phone.pending_sbc[slot].bda, bda, ESP_BD_ADDR_LEN);
    s_phone.pending_sbc[slot].rate = rate;
    s_phone.pending_sbc[slot].channels = channels;
    s_phone.pending_sbc[slot].valid = true;
}

static void request_configure(uint32_t rate, uint8_t channels)
{
    portENTER_CRITICAL(&s_phone.desired_lock);
    atomic_store_explicit(&s_phone.a2dp_audio_active, false, memory_order_release);
    atomic_store_explicit(&s_phone.force_reconfigure, true, memory_order_release);
    atomic_store_explicit(&s_phone.sample_rate, rate, memory_order_release);
    atomic_store_explicit(&s_phone.channels, channels, memory_order_release);
    atomic_store_explicit(&s_phone.desired_configured, true, memory_order_release);
    uint32_t generation = atomic_fetch_add_explicit(&s_phone.desired_generation, 1u, memory_order_acq_rel) + 1u;
    portEXIT_CRITICAL(&s_phone.desired_lock);
    phone_queue_control((control_intent_t){CONTROL_CONFIGURE, rate, channels, false, generation});
}

static void request_active(bool active)
{
    portENTER_CRITICAL(&s_phone.desired_lock);
    atomic_store_explicit(&s_phone.desired_active, active, memory_order_release);
    bool was_active = atomic_load_explicit(&s_phone.media_streaming, memory_order_relaxed);
    if (was_active != active) s_phone.media_transition_ms = esp_timer_get_time() / 1000;
    atomic_store_explicit(&s_phone.media_streaming, active, memory_order_release);
    if (!active) atomic_store_explicit(&s_phone.a2dp_audio_active, false, memory_order_release);
    uint32_t generation = atomic_fetch_add_explicit(&s_phone.desired_generation, 1u, memory_order_acq_rel) + 1u;
    portEXIT_CRITICAL(&s_phone.desired_lock);
    phone_queue_control((control_intent_t){CONTROL_ACTIVE, 0, 0, active, generation});
}

static void request_unconfigure(void)
{
    portENTER_CRITICAL(&s_phone.desired_lock);
    atomic_store_explicit(&s_phone.desired_configured, false, memory_order_release);
    atomic_store_explicit(&s_phone.desired_active, false, memory_order_release);
    atomic_store_explicit(&s_phone.media_streaming, false, memory_order_relaxed);
    s_phone.media_transition_ms = 0;
    atomic_store_explicit(&s_phone.a2dp_audio_active, false, memory_order_release);
    uint32_t generation = atomic_fetch_add_explicit(&s_phone.desired_generation, 1u, memory_order_acq_rel) + 1u;
    portEXIT_CRITICAL(&s_phone.desired_lock);
    phone_queue_control((control_intent_t){CONTROL_CONFIGURE, 0u, 0u, false, generation});
}

void phone_a2dp_data_callback(const uint8_t *data, uint32_t len)
{
    if (data == NULL || len < sizeof(int16_t)) return;
    if (!atomic_load_explicit(&s_phone.a2dp_audio_active, memory_order_acquire)) {
        bool expected = false;
        if (atomic_compare_exchange_strong_explicit(&s_phone.inactive_pcm_logged, &expected, true,
                                                    memory_order_acq_rel, memory_order_acquire)) {
            ESP_LOGW(TAG, "A2DP PCM callback received while route is not active; waiting for format");
        }
        return;
    }
    uint8_t channels = atomic_load_explicit(&s_phone.pcm_channels, memory_order_acquire);
    if (channels != 1u && channels != 2u) return;
    size_t frame_bytes = (size_t)channels * sizeof(int16_t);
    size_t frames = len / frame_bytes;
    size_t received = frames;
    size_t accepted_total = 0u;
    while (frames != 0u) {
        size_t chunk = frames > AUDIO_BLUETOOTH_PLAYBACK_MAX_FRAMES ? AUDIO_BLUETOOTH_PLAYBACK_MAX_FRAMES : frames;
        size_t chunk_bytes = chunk * frame_bytes;
        memcpy(s_phone.a2dp_pcm_scratch, data, chunk_bytes);
        size_t accepted = audio_bluetooth_playback_enqueue(AUDIO_BLUETOOTH_MUSIC,
                                                            s_phone.a2dp_pcm_scratch, chunk);
        accepted_total += accepted;
        if (accepted != chunk) break;
        data += chunk_bytes;
        frames -= chunk;
    }
    bool expected = false;
    if (accepted_total != 0u && atomic_compare_exchange_strong_explicit(
                                   &s_phone.first_pcm_logged, &expected, true,
                                   memory_order_acq_rel, memory_order_acquire)) {
        ESP_LOGI(TAG, "A2DP first PCM callback: received_frames=%u accepted_frames=%u",
                 (unsigned)received, (unsigned)accepted_total);
    }
}

void phone_a2dp_callback(esp_a2d_cb_event_t event, esp_a2d_cb_param_t *param)
{
    switch (event) {
    case ESP_A2D_PROF_STATE_EVT:
        if (s_phone.profile_events != NULL) {
            if (param->a2d_prof_stat.init_state == ESP_A2D_INIT_SUCCESS) xEventGroupSetBits(s_phone.profile_events, PROFILE_A2DP_INIT);
            else if (param->a2d_prof_stat.init_state == ESP_A2D_DEINIT_SUCCESS) xEventGroupSetBits(s_phone.profile_events, PROFILE_A2DP_DEINIT);
        }
        break;
    case ESP_A2D_CONNECTION_STATE_EVT:
        if (atomic_load_explicit(&s_phone.terminal, memory_order_acquire)) break;
        if (param->conn_stat.state == ESP_A2D_CONNECTION_STATE_CONNECTED &&
            !phone_bluetooth_enabled()) {
            ESP_LOGW(TAG, "A2DP connection refused while Bluetooth is off");
            (void)esp_a2d_sink_disconnect(param->conn_stat.remote_bda);
            break;
        }
        if (param->conn_stat.state == ESP_A2D_CONNECTION_STATE_CONNECTED) {
            portENTER_CRITICAL(&s_phone.peer_lock);
            bool can_select = phone_audio_a2dp_selection_allowed(
                atomic_load_explicit(&s_phone.a2dp_connected, memory_order_relaxed),
                s_phone.hf_peer_pending, s_phone.hf_peer_bound);
            bool reject_ct = false;
            bool reject_tg = false;
            if (can_select) {
                memcpy(s_phone.peer, param->conn_stat.remote_bda, ESP_BD_ADDR_LEN);
                atomic_fetch_add_explicit(&s_phone.media_peer_epoch, 1u, memory_order_release);
                atomic_fetch_add_explicit(&s_phone.call_peer_epoch, 1u, memory_order_release);
                reject_ct = s_phone.ct_peer_pending &&
                            memcmp(s_phone.ct_peer, s_phone.peer, ESP_BD_ADDR_LEN) != 0;
                reject_tg = s_phone.tg_peer_pending &&
                            memcmp(s_phone.tg_peer, s_phone.peer, ESP_BD_ADDR_LEN) != 0;
                if (!reject_ct && !reject_tg)
                    atomic_store_explicit(&s_phone.a2dp_connected, true, memory_order_release);
            }
            portEXIT_CRITICAL(&s_phone.peer_lock);
            if (!can_select) {
                ESP_LOGW(TAG, "A2DP selection rejected while current session or HFP teardown is pending");
                (void)esp_a2d_sink_disconnect(param->conn_stat.remote_bda);
                break;
            }
            if (reject_ct || reject_tg) {
                ESP_LOGW(TAG, "Split-role AVRCP peer observed; resetting the selected A2DP session");
                (void)esp_a2d_sink_disconnect(param->conn_stat.remote_bda);
                break;
            }
            phone_volume_session_reset();
            atomic_store_explicit(&s_phone.first_pcm_logged, false, memory_order_release);
            atomic_store_explicit(&s_phone.inactive_pcm_logged, false, memory_order_release);
            log_a2dp_peer("connected", param->conn_stat.remote_bda);
            if (s_phone.hf_ready) {
                uint32_t connect_epoch;
                portENTER_CRITICAL(&s_phone.peer_lock);
                bool still_selected = atomic_load_explicit(&s_phone.a2dp_connected, memory_order_relaxed) &&
                    memcmp(s_phone.peer, param->conn_stat.remote_bda, ESP_BD_ADDR_LEN) == 0;
                connect_epoch = s_phone.hf_connect_epoch;
                if (still_selected && !s_phone.hf_peer_pending && !s_phone.hf_peer_bound) {
                    memcpy(s_phone.hf_peer, param->conn_stat.remote_bda, ESP_BD_ADDR_LEN);
                    s_phone.hf_peer_pending = true;
                    s_phone.hf_teardown_requested = false;
                    connect_epoch = ++s_phone.hf_connect_epoch;
                } else {
                    still_selected = false;
                }
                portEXIT_CRITICAL(&s_phone.peer_lock);
                if (still_selected) {
                    esp_err_t hf_ret = esp_hf_client_connect(param->conn_stat.remote_bda);
                    if (hf_ret != ESP_OK) {
                        ESP_LOGW(TAG, "HFP SLC connect request failed: %s", esp_err_to_name(hf_ret));
                        portENTER_CRITICAL(&s_phone.peer_lock);
                        if (s_phone.hf_peer_pending && !s_phone.hf_peer_bound &&
                            s_phone.hf_connect_epoch == connect_epoch &&
                            memcmp(s_phone.hf_peer, param->conn_stat.remote_bda, ESP_BD_ADDR_LEN) == 0) {
                            s_phone.hf_peer_pending = false;
                            s_phone.hf_teardown_requested = false;
                            s_phone.hf_teardown_next_tick = 0;
                            s_phone.hf_connect_epoch++;
                        }
                        portEXIT_CRITICAL(&s_phone.peer_lock);
                    }
                }
            }
            atomic_store_explicit(&s_phone.avrc_ct_connected, false, memory_order_release);
            atomic_store_explicit(&s_phone.avrc_tg_connected, false, memory_order_release);
            atomic_store_explicit(&s_phone.ct_play_status_supported, false, memory_order_release);
            atomic_store_explicit(&s_phone.ct_track_supported, false, memory_order_release);
            (void)phone_set_discoverable_internal(false);
            bool matching_ct = false;
            portENTER_CRITICAL(&s_phone.peer_lock);
            if (s_phone.ct_peer_pending &&
                memcmp(s_phone.ct_peer, s_phone.peer, ESP_BD_ADDR_LEN) == 0) {
                atomic_store_explicit(&s_phone.avrc_ct_connected, true, memory_order_release);
                matching_ct = true;
            }
            if (s_phone.tg_peer_pending &&
                memcmp(s_phone.tg_peer, s_phone.peer, ESP_BD_ADDR_LEN) == 0) {
                atomic_store_explicit(&s_phone.avrc_tg_connected, true, memory_order_release);
            }
            portEXIT_CRITICAL(&s_phone.peer_lock);
            if (matching_ct) phone_query_capabilities_if_selected();
            uint32_t pending_rate = 0u;
            uint8_t pending_channels = 0u;
            bool have_pending = false;
            portENTER_CRITICAL(&s_phone.peer_lock);
            clear_mismatched_pending_sbc_locked(param->conn_stat.remote_bda);
            have_pending = take_pending_sbc_locked(param->conn_stat.remote_bda,
                                                   &pending_rate, &pending_channels);
            portEXIT_CRITICAL(&s_phone.peer_lock);
            if (have_pending) request_configure(pending_rate, pending_channels);
        } else if (param->conn_stat.state == ESP_A2D_CONNECTION_STATE_DISCONNECTED &&
                   phone_peer_is_selected(param->conn_stat.remote_bda)) {
            portENTER_CRITICAL(&s_phone.peer_lock);
            bool hf_occupied = s_phone.hf_peer_bound || s_phone.hf_peer_pending;
            bool hf_slc = s_phone.hf_peer_bound &&
                atomic_load_explicit(&s_phone.hf_slc_connected, memory_order_relaxed);
            if (hf_occupied) {
                s_phone.hf_teardown_requested = true;
                s_phone.hf_teardown_next_tick = 0;
            }
            atomic_store_explicit(&s_phone.a2dp_connected, false, memory_order_release);
            atomic_store_explicit(&s_phone.avrc_tg_connected, false, memory_order_release);
            atomic_fetch_add_explicit(&s_phone.media_peer_epoch, 1u, memory_order_release);
            atomic_fetch_add_explicit(&s_phone.call_peer_epoch, 1u, memory_order_release);
            atomic_store_explicit(&s_phone.first_pcm_logged, false, memory_order_release);
            atomic_store_explicit(&s_phone.inactive_pcm_logged, false, memory_order_release);
            clear_pending_sbc_locked(NULL);
            portEXIT_CRITICAL(&s_phone.peer_lock);
            atomic_store_explicit(&s_phone.sco_active, false, memory_order_release);
            phone_request_call_route(false, 0u);
            request_active(false);
            log_a2dp_peer("disconnected", param->conn_stat.remote_bda);
            atomic_store_explicit(&s_phone.avrc_ct_connected, false, memory_order_release);
            if (hf_slc) phone_volume_session_invalidate();
            else phone_volume_session_reset();
            atomic_store_explicit(&s_phone.ct_play_status_supported, false, memory_order_release);
            atomic_store_explicit(&s_phone.ct_track_supported, false, memory_order_release);
            request_unconfigure();
            portENTER_CRITICAL(&s_phone.peer_lock);
            s_phone.ct_peer_pending = false;
            s_phone.tg_peer_pending = false;
            atomic_fetch_add_explicit(&s_phone.media_peer_epoch, 1u, memory_order_release);
            atomic_fetch_add_explicit(&s_phone.call_peer_epoch, 1u, memory_order_release);
            portEXIT_CRITICAL(&s_phone.peer_lock);
            (void)phone_set_discoverable_internal(false);
            if (hf_occupied) phone_wake_volume_worker();
        } else if (param->conn_stat.state == ESP_A2D_CONNECTION_STATE_DISCONNECTED) {
            portENTER_CRITICAL(&s_phone.peer_lock);
            clear_pending_sbc_locked(param->conn_stat.remote_bda);
            portEXIT_CRITICAL(&s_phone.peer_lock);
        }
        break;
    case ESP_A2D_AUDIO_CFG_EVT:
        if (atomic_load_explicit(&s_phone.terminal, memory_order_acquire)) break;
        {
            const uint8_t *bda = param->audio_cfg.remote_bda;
            uint8_t codec_type = param->audio_cfg.mcc.type;
            if (codec_type != ESP_A2D_MCT_SBC) {
                ESP_LOGW(TAG, "A2DP AUDIO_CFG peer=%02x:%02x:%02x:%02x:%02x:%02x rejected: codec_type=%u",
                         bda[0], bda[1], bda[2], bda[3], bda[4], bda[5], codec_type);
                portENTER_CRITICAL(&s_phone.peer_lock);
                bool selected = atomic_load_explicit(&s_phone.a2dp_connected,
                                                     memory_order_acquire) &&
                                memcmp(s_phone.peer, bda, ESP_BD_ADDR_LEN) == 0;
                clear_pending_sbc_locked(bda);
                portEXIT_CRITICAL(&s_phone.peer_lock);
                if (selected) {
                    request_unconfigure();
                }
                break;
            }
            const esp_a2d_cie_sbc_t *sbc = &param->audio_cfg.mcc.cie.sbc_info;
            uint32_t rate = sbc_sample_rate(sbc->samp_freq);
            bool channels_valid = sbc_channel_mode_supported(sbc->ch_mode);
            uint8_t channels = (sbc->ch_mode & ESP_A2D_SBC_CIE_CH_MODE_MONO) != 0u ? 1u : 2u;
            if (rate == 0u || !channels_valid) {
                ESP_LOGW(TAG, "A2DP AUDIO_CFG peer=%02x:%02x:%02x:%02x:%02x:%02x rejected: %s%s",
                         bda[0], bda[1], bda[2], bda[3], bda[4], bda[5],
                         rate == 0u ? "unsupported rate" : "",
                         !channels_valid ? (rate == 0u ? ", unsupported channels" : "unsupported channels") : "");
                portENTER_CRITICAL(&s_phone.peer_lock);
                bool selected = atomic_load_explicit(&s_phone.a2dp_connected,
                                                     memory_order_acquire) &&
                                memcmp(s_phone.peer, bda, ESP_BD_ADDR_LEN) == 0;
                clear_pending_sbc_locked(bda);
                portEXIT_CRITICAL(&s_phone.peer_lock);
                if (selected) {
                    request_unconfigure();
                }
                break;
            }
            ESP_LOGI(TAG, "A2DP AUDIO_CFG peer=%02x:%02x:%02x:%02x:%02x:%02x accepted: SBC rate=%lu channels=%u mode=0x%02x",
                     bda[0], bda[1], bda[2], bda[3], bda[4], bda[5], rate, channels, sbc->ch_mode);
            bool selected = false;
            portENTER_CRITICAL(&s_phone.peer_lock);
            selected = atomic_load_explicit(&s_phone.a2dp_connected, memory_order_acquire) &&
                       memcmp(s_phone.peer, bda, ESP_BD_ADDR_LEN) == 0;
            if (!selected) cache_pending_sbc(bda, rate, channels);
            portEXIT_CRITICAL(&s_phone.peer_lock);
            if (selected) request_configure(rate, channels);
        }
        break;
    case ESP_A2D_AUDIO_STATE_EVT:
        if (atomic_load_explicit(&s_phone.terminal, memory_order_acquire)) break;
        if (phone_peer_is_selected(param->audio_stat.remote_bda)) {
            const char *state = param->audio_stat.state == ESP_A2D_AUDIO_STATE_STARTED
                                    ? "started"
                                     : "suspended";
            ESP_LOGI(TAG, "A2DP audio %s", state);
            request_active(param->audio_stat.state == ESP_A2D_AUDIO_STATE_STARTED);
        }
        break;
    default:
        break;
    }
}
