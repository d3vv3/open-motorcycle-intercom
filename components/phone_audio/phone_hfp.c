#include "phone_internal.h"

static void set_call_indicator(uint8_t *indicator, uint8_t value)
{
    phone_audio_call_state_t snapshot;
    phone_audio_call_state_cb_t callback;
    void *context;
    portENTER_CRITICAL(&s_phone.call_state_lock);
    *indicator = value;
    phone_audio_call_state_reduce(&s_phone.call_indicators, &s_phone.call_state);
    snapshot = s_phone.call_state;
    callback = s_phone.call_state_callback;
    context = s_phone.call_state_context;
    portEXIT_CRITICAL(&s_phone.call_state_lock);
    phone_volume_profile_refresh();
    if (callback) callback(&snapshot, context);
}

void phone_audio_set_call_state_callback(phone_audio_call_state_cb_t callback, void *context)
{
    phone_audio_call_state_t snapshot;
    portENTER_CRITICAL(&s_phone.call_state_lock);
    s_phone.call_state_callback = callback;
    s_phone.call_state_context = context;
    snapshot = s_phone.call_state;
    portEXIT_CRITICAL(&s_phone.call_state_lock);
    if (callback) callback(&snapshot, context);
}

void phone_reset_call_indicators(bool slc_connected)
{
    phone_audio_call_state_t snapshot;
    phone_audio_call_state_cb_t callback;
    void *context;
    portENTER_CRITICAL(&s_phone.call_state_lock);
    memset(&s_phone.call_indicators, 0, sizeof(s_phone.call_indicators));
    s_phone.call_indicators.slc_connected = slc_connected;
    phone_audio_call_state_reduce(&s_phone.call_indicators, &s_phone.call_state);
    snapshot = s_phone.call_state;
    callback = s_phone.call_state_callback;
    context = s_phone.call_state_context;
    portEXIT_CRITICAL(&s_phone.call_state_lock);
    phone_volume_profile_refresh();
    if (callback) callback(&snapshot, context);
}

void phone_reset_sco_pacing(void)
{
    uint32_t rate = atomic_load_explicit(&s_phone.call_sample_rate, memory_order_acquire);
    atomic_store_explicit(&s_phone.expected_sco_samples, rate == 8000u ? 60u : 120u,
                          memory_order_release);
    atomic_store_explicit(&s_phone.outgoing_ready_pending, false, memory_order_release);
    atomic_store_explicit(&s_phone.outgoing_ready_pending_since_us, 0, memory_order_release);
    atomic_store_explicit(&s_phone.next_sco_ready_us, esp_timer_get_time() + SCO_INTERVAL_US,
                          memory_order_release);
}

/* IDF v6.1 legacy HCI PCM hooks. These APIs are deprecated upstream; keep this
 * adapter isolated so a future external-codec migration changes only this block. */
void phone_hfp_pcm_incoming(const uint8_t *data, uint32_t len)
{
    if (data == NULL || (len & 1u) != 0u ||
        !atomic_load_explicit(&s_phone.sco_active, memory_order_acquire)) return;
    atomic_fetch_add_explicit(&s_phone.hfp_incoming_frames, len / 2u, memory_order_relaxed);
    while (len != 0u) {
        uint32_t bytes = len > sizeof(s_phone.hfp_pcm_incoming_scratch)
                              ? sizeof(s_phone.hfp_pcm_incoming_scratch) : len;
        bytes &= ~1u;
        memcpy(s_phone.hfp_pcm_incoming_scratch, data, bytes);
        size_t accepted = audio_bluetooth_playback_enqueue(AUDIO_BLUETOOTH_CALL,
                                                            s_phone.hfp_pcm_incoming_scratch, bytes / 2u);
        if (accepted != bytes / 2u) {
            unsigned dropped = (unsigned)((bytes / 2u) - accepted);
            atomic_fetch_add_explicit(&s_phone.pcm_drops, dropped, memory_order_relaxed);
            atomic_fetch_add_explicit(&s_phone.hfp_incoming_drops, dropped,
                                      memory_order_relaxed);
        }
        data += bytes;
        len -= bytes;
    }
}

uint32_t phone_hfp_pcm_outgoing(uint8_t *data, uint32_t len)
{
    if (data == NULL || (len & 1u) != 0u) return 0u;
    atomic_store_explicit(&s_phone.outgoing_ready_pending, false, memory_order_release);
    atomic_store_explicit(&s_phone.outgoing_ready_pending_since_us, 0, memory_order_release);
    atomic_fetch_add_explicit(&s_phone.hfp_outgoing_callbacks, 1u, memory_order_relaxed);
    if (!atomic_load_explicit(&s_phone.sco_active, memory_order_acquire)) {
        memset(data, 0, len);
        atomic_fetch_add_explicit(&s_phone.silence_padding, len / 2u, memory_order_relaxed);
        atomic_fetch_add_explicit(&s_phone.hfp_padded_samples, len / 2u, memory_order_relaxed);
        return len;
    }
    uint32_t requested_samples = len / 2u;
    if (requested_samples > 0u && requested_samples <= AUDIO_ROUTE_MAX_MIC_READ_SAMPLES) {
        atomic_store_explicit(&s_phone.expected_sco_samples, requested_samples,
                              memory_order_release);
    }
    uint32_t remaining = len;
    uint8_t *destination = data;
    while (remaining != 0u) {
        uint32_t bytes = remaining > sizeof(s_phone.hfp_pcm_outgoing_scratch)
                              ? sizeof(s_phone.hfp_pcm_outgoing_scratch) : remaining;
        size_t samples = audio_bluetooth_mic_read(s_phone.hfp_pcm_outgoing_scratch, bytes / 2u);
        memcpy(destination, s_phone.hfp_pcm_outgoing_scratch,
               samples * sizeof(*s_phone.hfp_pcm_outgoing_scratch));
        if (samples * sizeof(*s_phone.hfp_pcm_outgoing_scratch) < bytes) {
            memset(destination + samples * sizeof(*s_phone.hfp_pcm_outgoing_scratch), 0,
                   bytes - samples * sizeof(*s_phone.hfp_pcm_outgoing_scratch));
        }
        if (samples != bytes / 2u) {
            unsigned padded = (unsigned)(bytes / 2u - samples);
            atomic_fetch_add_explicit(&s_phone.silence_padding, padded, memory_order_relaxed);
            atomic_fetch_add_explicit(&s_phone.hfp_padded_samples, padded,
                                      memory_order_relaxed);
        }
        destination += bytes;
        remaining -= bytes;
    }
    return len;
}

void phone_request_call_route(bool active, uint32_t rate)
{
    portENTER_CRITICAL(&s_phone.desired_lock);
    atomic_store_explicit(&s_phone.desired_call_active, active, memory_order_release);
    if (rate != 0u) atomic_store_explicit(&s_phone.call_sample_rate, rate, memory_order_release);
    uint32_t generation = atomic_fetch_add_explicit(&s_phone.desired_generation, 1u, memory_order_acq_rel) + 1u;
    portEXIT_CRITICAL(&s_phone.desired_lock);
    phone_queue_control((control_intent_t){CONTROL_CALL_ACTIVE, rate, 1u, active, generation});
}

void phone_hfp_callback(esp_hf_client_cb_event_t event, esp_hf_client_cb_param_t *param)
{
    if (event == ESP_HF_CLIENT_PROF_STATE_EVT) {
        if (s_phone.profile_events != NULL) {
            if (param->prof_stat.state == ESP_HF_INIT_SUCCESS) xEventGroupSetBits(s_phone.profile_events, PROFILE_HF_INIT);
            else if (param->prof_stat.state == ESP_HF_DEINIT_SUCCESS) xEventGroupSetBits(s_phone.profile_events, PROFILE_HF_DEINIT);
        }
        return;
    }
    if (atomic_load_explicit(&s_phone.terminal, memory_order_acquire)) return;
    if (event == ESP_HF_CLIENT_CONNECTION_STATE_EVT) {
        bool allowed;
        portENTER_CRITICAL(&s_phone.peer_lock);
        allowed = phone_audio_hfp_connection_allowed(
            atomic_load_explicit(&s_phone.a2dp_connected, memory_order_relaxed), s_phone.peer,
            s_phone.hf_peer_pending, s_phone.hf_peer_bound, s_phone.hf_teardown_requested,
            s_phone.hf_peer, param->conn_stat.remote_bda,
            param->conn_stat.state == ESP_HF_CLIENT_CONNECTION_STATE_DISCONNECTED);
        portEXIT_CRITICAL(&s_phone.peer_lock);
        /* Bluetooth off: refuse every new or progressing HFP link. */
        if (!phone_bluetooth_enabled() &&
            param->conn_stat.state != ESP_HF_CLIENT_CONNECTION_STATE_DISCONNECTED)
            allowed = false;
        if (!allowed && param->conn_stat.state != ESP_HF_CLIENT_CONNECTION_STATE_DISCONNECTED) {
            bool teardown_peer;
            portENTER_CRITICAL(&s_phone.peer_lock);
            teardown_peer = s_phone.hf_teardown_requested &&
                (s_phone.hf_peer_pending || s_phone.hf_peer_bound) &&
                memcmp(s_phone.hf_peer, param->conn_stat.remote_bda, ESP_BD_ADDR_LEN) == 0;
            if (teardown_peer) s_phone.hf_teardown_next_tick = 0;
            portEXIT_CRITICAL(&s_phone.peer_lock);
            if (teardown_peer) phone_wake_volume_worker();
            else (void)esp_hf_client_disconnect(param->conn_stat.remote_bda);
        }
        if (!allowed) return;
    }
    if (event == ESP_HF_CLIENT_AUDIO_STATE_EVT) {
        bool bound;
        portENTER_CRITICAL(&s_phone.peer_lock);
        bound = s_phone.hf_peer_bound &&
                memcmp(s_phone.hf_peer, param->audio_stat.remote_bda, ESP_BD_ADDR_LEN) == 0;
        portEXIT_CRITICAL(&s_phone.peer_lock);
        if (!bound) return;
    }
    if (event == ESP_HF_CLIENT_CIND_CALL_EVT || event == ESP_HF_CLIENT_CIND_CALL_SETUP_EVT ||
          event == ESP_HF_CLIENT_CIND_CALL_HELD_EVT || event == ESP_HF_CLIENT_RING_IND_EVT ||
          event == ESP_HF_CLIENT_CLIP_EVT || event == ESP_HF_CLIENT_VOLUME_CONTROL_EVT ||
          event == ESP_HF_CLIENT_AT_RESPONSE_EVT) {
        portENTER_CRITICAL(&s_phone.peer_lock);
        bool bound_slc = s_phone.hf_peer_bound &&
            atomic_load_explicit(&s_phone.hf_slc_connected, memory_order_relaxed);
        portEXIT_CRITICAL(&s_phone.peer_lock);
        if (!bound_slc) return;
    }
    switch (event) {
    case ESP_HF_CLIENT_CONNECTION_STATE_EVT: {
        portENTER_CRITICAL(&s_phone.peer_lock);
        bool was_slc = atomic_load_explicit(&s_phone.hf_slc_connected, memory_order_relaxed);
        bool was_bound = s_phone.hf_peer_bound;
        bool same_hf_peer = (was_bound || s_phone.hf_peer_pending) &&
                            memcmp(s_phone.hf_peer, param->conn_stat.remote_bda, ESP_BD_ADDR_LEN) == 0;
        bool disconnected = param->conn_stat.state == ESP_HF_CLIENT_CONNECTION_STATE_DISCONNECTED;
        if (param->conn_stat.state == ESP_HF_CLIENT_CONNECTION_STATE_SLC_CONNECTED) {
            memcpy(s_phone.hf_peer, param->conn_stat.remote_bda, ESP_BD_ADDR_LEN);
            s_phone.hf_peer_pending = false;
            s_phone.hf_peer_bound = true;
            atomic_store_explicit(&s_phone.hf_slc_connected, true, memory_order_release);
        } else if (disconnected && same_hf_peer) {
            s_phone.hf_peer_pending = false;
            s_phone.hf_peer_bound = false;
            s_phone.hf_teardown_requested = false;
            s_phone.hf_teardown_next_tick = 0;
            s_phone.hf_connect_epoch++;
            atomic_store_explicit(&s_phone.hf_slc_connected, false, memory_order_release);
        } else if (!same_hf_peer && !was_bound && !s_phone.hf_peer_pending) {
            memcpy(s_phone.hf_peer, param->conn_stat.remote_bda, ESP_BD_ADDR_LEN);
            s_phone.hf_peer_pending = true;
            s_phone.hf_connect_epoch++;
        }
        if (was_slc != atomic_load_explicit(&s_phone.hf_slc_connected, memory_order_relaxed) ||
            was_bound != s_phone.hf_peer_bound ||
            (s_phone.hf_peer_bound && !same_hf_peer))
            atomic_fetch_add_explicit(&s_phone.call_peer_epoch, 1u, memory_order_release);
        portEXIT_CRITICAL(&s_phone.peer_lock);
        if (param->conn_stat.state == ESP_HF_CLIENT_CONNECTION_STATE_SLC_CONNECTED && !was_slc) {
            phone_reset_call_indicators(true);
        }
        if (disconnected && was_bound && same_hf_peer) {
            phone_reset_call_indicators(false);
            portENTER_CRITICAL(&s_phone.volume_lock);
            s_phone.volume.call_pending = false;
            s_phone.volume.call_revision++;
            portEXIT_CRITICAL(&s_phone.volume_lock);
        }
        if (disconnected && same_hf_peer) {
            if (was_bound && !atomic_load_explicit(&s_phone.a2dp_connected, memory_order_acquire))
                phone_volume_session_reset();
            phone_reset_sco_pacing();
            phone_request_call_route(false, 0u);
        }
        ESP_LOGI(TAG, "HFP connection state=%d", param->conn_stat.state);
        break;
    }
    case ESP_HF_CLIENT_AUDIO_STATE_EVT: {
        if (!atomic_load_explicit(&s_phone.hf_slc_connected, memory_order_acquire)) break;
        bool connected = param->audio_stat.state == ESP_HF_CLIENT_AUDIO_STATE_CONNECTED ||
                         param->audio_stat.state == ESP_HF_CLIENT_AUDIO_STATE_CONNECTED_MSBC;
        uint32_t rate = param->audio_stat.state == ESP_HF_CLIENT_AUDIO_STATE_CONNECTED_MSBC ? 16000u : 8000u;
        atomic_store_explicit(&s_phone.sco_active, false, memory_order_release);
        phone_audio_call_state_t snapshot;
        phone_audio_call_state_cb_t callback;
        void *context;
        portENTER_CRITICAL(&s_phone.call_state_lock);
        s_phone.call_indicators.audio_connected = connected;
        s_phone.call_indicators.wideband = param->audio_stat.state == ESP_HF_CLIENT_AUDIO_STATE_CONNECTED_MSBC;
        s_phone.call_indicators.sample_rate = connected ? rate : 0u;
        phone_audio_call_state_reduce(&s_phone.call_indicators, &s_phone.call_state);
        snapshot = s_phone.call_state;
        callback = s_phone.call_state_callback;
        context = s_phone.call_state_context;
        portEXIT_CRITICAL(&s_phone.call_state_lock);
        phone_volume_profile_refresh();
        if (callback) callback(&snapshot, context);
        phone_request_call_route(connected && atomic_load_explicit(&s_phone.a2dp_connected,
                                                              memory_order_acquire),
                           connected ? rate : 0u);
        phone_reset_sco_pacing();
        ESP_LOGI(TAG, "HFP audio state=%d rate=%lu", param->audio_stat.state, (unsigned long)rate);
        break;
    }
    case ESP_HF_CLIENT_CIND_CALL_EVT:
        set_call_indicator(&s_phone.call_indicators.call, (uint8_t)param->call.status);
        ESP_LOGI(TAG, "HFP call=%u", (unsigned)param->call.status);
        break;
    case ESP_HF_CLIENT_CIND_CALL_SETUP_EVT:
        set_call_indicator(&s_phone.call_indicators.call_setup, (uint8_t)param->call_setup.status);
        ESP_LOGI(TAG, "HFP callsetup=%u", (unsigned)param->call_setup.status);
        break;
    case ESP_HF_CLIENT_CIND_CALL_HELD_EVT:
        set_call_indicator(&s_phone.call_indicators.call_held, (uint8_t)param->call_held.status);
        ESP_LOGI(TAG, "HFP callheld=%u", (unsigned)param->call_held.status);
        break;
    case ESP_HF_CLIENT_RING_IND_EVT:
        ESP_LOGI(TAG, "HFP ring");
        break;
    case ESP_HF_CLIENT_CLIP_EVT:
        ESP_LOGI(TAG, "HFP caller ID received (redacted)");
        break;
    case ESP_HF_CLIENT_VOLUME_CONTROL_EVT:
        if (param->volume_control.type == ESP_HF_VOLUME_CONTROL_TARGET_SPK &&
            param->volume_control.volume >= 0 && param->volume_control.volume <= 15) {
            uint8_t peer[ESP_BD_ADDR_LEN];
            uint32_t epoch;
            if (phone_volume_peer_snapshot(PHONE_VOLUME_CALL, peer, &epoch))
                phone_apply_remote_volume(PHONE_VOLUME_CALL, (uint8_t)param->volume_control.volume);
        }
        break;
    case ESP_HF_CLIENT_AT_RESPONSE_EVT:
        ESP_LOGI(TAG, "HFP AT response=%d", param->at_response.code);
        break;
    default:
        break;
    }
}

esp_err_t phone_audio_get_call_state(phone_audio_call_state_t *state)
{
    if (state == NULL) return ESP_ERR_INVALID_ARG;
    portENTER_CRITICAL(&s_phone.call_state_lock);
    *state = s_phone.call_state;
    portEXIT_CRITICAL(&s_phone.call_state_lock);
    return ESP_OK;
}

static phone_audio_call_phase_t call_phase_snapshot(void)
{
    phone_audio_call_phase_t phase;
    portENTER_CRITICAL(&s_phone.call_state_lock);
    phase = s_phone.call_state.phase;
    portEXIT_CRITICAL(&s_phone.call_state_lock);
    return phase;
}

static esp_err_t call_command(esp_err_t (*command)(void), bool answer)
{
    if (s_phone.lifecycle_mutex == NULL || xSemaphoreTake(s_phone.lifecycle_mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    uint8_t peer[ESP_BD_ADDR_LEN];
    esp_err_t ret = ESP_ERR_INVALID_STATE;
    if (!atomic_load_explicit(&s_phone.initialized, memory_order_acquire) ||
        atomic_load_explicit(&s_phone.terminal, memory_order_acquire) ||
        !atomic_load_explicit(&s_phone.hf_slc_connected, memory_order_acquire) ||
        !phone_selected_peer_copy(peer) ||
        (answer ? call_phase_snapshot() != PHONE_AUDIO_CALL_PHASE_INCOMING
                : (call_phase_snapshot() != PHONE_AUDIO_CALL_PHASE_INCOMING &&
                   call_phase_snapshot() != PHONE_AUDIO_CALL_PHASE_OUTGOING_DIALING &&
                   call_phase_snapshot() != PHONE_AUDIO_CALL_PHASE_OUTGOING_ALERTING &&
                   call_phase_snapshot() != PHONE_AUDIO_CALL_PHASE_ACTIVE &&
                   call_phase_snapshot() != PHONE_AUDIO_CALL_PHASE_HELD))) goto done;
    ret = command();
done:
    xSemaphoreGive(s_phone.lifecycle_mutex);
    return ret;
}

esp_err_t phone_audio_answer_call(void)
{
    return call_command(esp_hf_client_answer_call, true);
}

esp_err_t phone_audio_reject_call(void)
{
    return call_command(esp_hf_client_reject_call, false);
}

esp_err_t phone_audio_dial(const char *number)
{
    if (number != NULL && strnlen(number, ESP_BT_HF_CLIENT_NUMBER_LEN) >= ESP_BT_HF_CLIENT_NUMBER_LEN) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_phone.lifecycle_mutex == NULL || xSemaphoreTake(s_phone.lifecycle_mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    uint8_t peer[ESP_BD_ADDR_LEN];
    char copied_number[ESP_BT_HF_CLIENT_NUMBER_LEN];
    const char *argument = NULL;
    esp_err_t ret = ESP_ERR_INVALID_STATE;
    if (!atomic_load_explicit(&s_phone.initialized, memory_order_acquire) ||
        atomic_load_explicit(&s_phone.terminal, memory_order_acquire) ||
        !atomic_load_explicit(&s_phone.hf_slc_connected, memory_order_acquire) ||
        !phone_selected_peer_copy(peer) ||
        call_phase_snapshot() != PHONE_AUDIO_CALL_PHASE_IDLE) goto done;
    if (number != NULL) {
        strncpy(copied_number, number, sizeof(copied_number) - 1u);
        copied_number[sizeof(copied_number) - 1u] = '\0';
        argument = copied_number;
    }
    ret = esp_hf_client_dial(argument);
done:
    memset(copied_number, 0, sizeof(copied_number));
    xSemaphoreGive(s_phone.lifecycle_mutex);
    return ret;
}
