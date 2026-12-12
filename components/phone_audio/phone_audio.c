#include "phone_internal.h"

phone_audio_context_t s_phone = {
    .peer_lock = portMUX_INITIALIZER_UNLOCKED,
    .call_state_lock = portMUX_INITIALIZER_UNLOCKED,
    .desired_lock = portMUX_INITIALIZER_UNLOCKED,
    .volume_lock = portMUX_INITIALIZER_UNLOCKED,
};
static portMUX_TYPE s_lifecycle_init_lock = portMUX_INITIALIZER_UNLOCKED;

bool phone_peer_is_selected(const uint8_t *bda)
{
    bool same;
    portENTER_CRITICAL(&s_phone.peer_lock);
    same = atomic_load_explicit(&s_phone.a2dp_connected, memory_order_acquire) &&
           memcmp(s_phone.peer, bda, ESP_BD_ADDR_LEN) == 0;
    portEXIT_CRITICAL(&s_phone.peer_lock);
    return same;
}

bool phone_selected_peer_copy(uint8_t *bda)
{
    bool selected;
    portENTER_CRITICAL(&s_phone.peer_lock);
    selected = atomic_load_explicit(&s_phone.a2dp_connected, memory_order_acquire);
    if (selected) memcpy(bda, s_phone.peer, ESP_BD_ADDR_LEN);
    portEXIT_CRITICAL(&s_phone.peer_lock);
    return selected;
}

bool phone_avrc_role_matches_locked(const uint8_t *bda, bool ct)
{
    return (ct ? s_phone.ct_peer_pending : s_phone.tg_peer_pending) &&
           memcmp(ct ? s_phone.ct_peer : s_phone.tg_peer, bda, ESP_BD_ADDR_LEN) == 0;
}

bool phone_volume_peer_snapshot(phone_volume_profile_t profile, uint8_t *peer, uint32_t *epoch)
{
    portENTER_CRITICAL(&s_phone.peer_lock);
    bool selected = atomic_load_explicit(&s_phone.a2dp_connected, memory_order_relaxed) &&
        (profile == PHONE_VOLUME_MEDIA
            ? atomic_load_explicit(&s_phone.avrc_tg_connected, memory_order_relaxed) &&
              s_phone.tg_peer_pending && memcmp(s_phone.peer, s_phone.tg_peer, ESP_BD_ADDR_LEN) == 0
            : atomic_load_explicit(&s_phone.hf_slc_connected, memory_order_relaxed) &&
              s_phone.hf_peer_bound && memcmp(s_phone.peer, s_phone.hf_peer, ESP_BD_ADDR_LEN) == 0);
    if (selected) {
        memcpy(peer, s_phone.peer, ESP_BD_ADDR_LEN);
        *epoch = atomic_load_explicit(profile == PHONE_VOLUME_MEDIA ? &s_phone.media_peer_epoch :
                                      &s_phone.call_peer_epoch, memory_order_relaxed);
    }
    portEXIT_CRITICAL(&s_phone.peer_lock);
    return selected;
}

static bool volume_peer_current(phone_volume_profile_t profile, const uint8_t *peer, uint32_t epoch)
{
    uint8_t current[ESP_BD_ADDR_LEN];
    uint32_t current_epoch;
    return phone_volume_peer_snapshot(profile, current, &current_epoch) && current_epoch == epoch &&
           memcmp(peer, current, ESP_BD_ADDR_LEN) == 0;
}

static uint32_t volume_peer_epoch(phone_volume_profile_t profile)
{
    return atomic_load_explicit(profile == PHONE_VOLUME_MEDIA ? &s_phone.media_peer_epoch :
                                &s_phone.call_peer_epoch, memory_order_acquire);
}

bool phone_bluetooth_enabled(void)
{
    return !atomic_load(&s_phone.bluetooth_disabled);
}

/* Callers on the Bluedroid, timer and application tasks race the enable switch.
 * Each re-reads it after posting the scan mode and re-posts on a change, so the
 * last mode queued to Bluedroid always matches the final switch value. */

void phone_wake_volume_worker(void)
{
    phone_queue_control((control_intent_t){.kind = CONTROL_ACTIVE});
}

void phone_volume_profile_refresh(void)
{
    phone_audio_call_state_t call;
    portENTER_CRITICAL(&s_phone.call_state_lock);
    call = s_phone.call_state;
    portEXIT_CRITICAL(&s_phone.call_state_lock);
    phone_volume_profile_t profile = atomic_load_explicit(&s_phone.hf_slc_connected, memory_order_acquire) &&
        (call.phase != PHONE_AUDIO_CALL_PHASE_IDLE || call.audio_connected)
        ? PHONE_VOLUME_CALL : PHONE_VOLUME_MEDIA;
    portENTER_CRITICAL(&s_phone.volume_lock);
    phone_volume_profile(&s_phone.volume, profile);
    portEXIT_CRITICAL(&s_phone.volume_lock);
    phone_wake_volume_worker();
}

void phone_volume_session_reset(void)
{
    portENTER_CRITICAL(&s_phone.volume_lock);
    phone_volume_disconnect(&s_phone.volume);
    portEXIT_CRITICAL(&s_phone.volume_lock);
    phone_wake_volume_worker();
}

void phone_volume_session_invalidate(void)
{
    portENTER_CRITICAL(&s_phone.volume_lock);
    phone_volume_invalidate_session(&s_phone.volume);
    portEXIT_CRITICAL(&s_phone.volume_lock);
    phone_wake_volume_worker();
}

void phone_apply_remote_volume(phone_volume_profile_t profile, uint8_t wire)
{
    portENTER_CRITICAL(&s_phone.volume_lock);
    bool accepted = phone_volume_remote(&s_phone.volume, profile, wire);
    portEXIT_CRITICAL(&s_phone.volume_lock);
    if (accepted) phone_wake_volume_worker();
}

void phone_queue_control(control_intent_t intent)
{
    if (!atomic_load_explicit(&s_phone.initialized, memory_order_acquire) ||
        atomic_load_explicit(&s_phone.terminal, memory_order_acquire) ||
        s_phone.control_queue == NULL) return;
    if (xQueueSend(s_phone.control_queue, &intent, 0) != pdPASS) {
        ESP_LOGW(TAG, "Audio control queue full; latest intent will be retried");
    }
}

static bool retryable(esp_err_t ret)
{
    return ret == ESP_ERR_TIMEOUT || ret == ESP_ERR_INVALID_STATE;
}

static esp_err_t route_result(esp_err_t ret)
{
    if (ret != ESP_OK && retryable(ret)) {
        TickType_t now = xTaskGetTickCount();
        if (!s_phone.route_failure_logged ||
            (TickType_t)(now - s_phone.route_failure_log_tick) >=
            pdMS_TO_TICKS(ROUTE_FAILURE_LOG_MS)) {
            ESP_LOGW(TAG, "Audio route intent remains pending: %s", esp_err_to_name(ret));
            s_phone.route_failure_log_tick = now;
            s_phone.route_failure_logged = true;
        }
    }
    return ret;
}

static esp_err_t apply_route_intent(void)
{
    desired_snapshot_t desired;
    portENTER_CRITICAL(&s_phone.desired_lock);
    desired.generation = atomic_load_explicit(&s_phone.desired_generation, memory_order_relaxed);
    desired.configured = atomic_load_explicit(&s_phone.desired_configured, memory_order_relaxed);
    desired.active = atomic_load_explicit(&s_phone.desired_active, memory_order_relaxed);
    desired.call_active = atomic_load_explicit(&s_phone.desired_call_active, memory_order_relaxed);
    desired.rate = atomic_load_explicit(&s_phone.sample_rate, memory_order_relaxed);
    desired.channels = atomic_load_explicit(&s_phone.channels, memory_order_relaxed);
    desired.call_rate = atomic_load_explicit(&s_phone.call_sample_rate, memory_order_relaxed);
    desired.force_reconfigure = atomic_load_explicit(&s_phone.force_reconfigure, memory_order_relaxed);
    portEXIT_CRITICAL(&s_phone.desired_lock);
    uint32_t generation = desired.generation;
    bool configured = desired.configured;
    bool active = desired.active;
    bool call_active = desired.call_active;
    uint32_t call_rate = desired.call_rate;
    uint32_t rate = desired.rate;
    uint8_t channels = desired.channels;
    esp_err_t ret = ESP_OK;
    if (atomic_load_explicit(&s_phone.terminal, memory_order_acquire)) {
        configured = false;
        active = false;
        call_active = false;
    }
    if (atomic_load_explicit(&s_phone.desired_generation, memory_order_acquire) != generation) {
        return route_result(ESP_ERR_INVALID_STATE);
    }

    bool format_changed = desired.force_reconfigure ||
                          !s_phone.applied_configured || s_phone.applied_rate != rate ||
                          s_phone.applied_channels != channels;
    if (call_active) {
        ret = audio_bluetooth_playback_set_active(AUDIO_BLUETOOTH_MUSIC, false);
        if (ret != ESP_OK) return route_result(ret);
        s_phone.applied_active = false;
        if (!s_phone.applied_call_configured || s_phone.applied_call_rate != call_rate) {
            if (s_phone.applied_mic_active) {
                ret = audio_bluetooth_mic_set_active(false);
                if (ret != ESP_OK) return route_result(ret);
                s_phone.applied_mic_active = false;
            }
            if (s_phone.applied_call_playback_active) {
                ret = audio_bluetooth_playback_set_active(AUDIO_BLUETOOTH_CALL, false);
                if (ret != ESP_OK) return route_result(ret);
                s_phone.applied_call_playback_active = false;
            }
            ret = audio_bluetooth_playback_configure(AUDIO_BLUETOOTH_CALL, call_rate, 1u);
            if (ret == ESP_OK) ret = audio_bluetooth_mic_configure(call_rate);
            if (ret != ESP_OK) return route_result(ret);
            s_phone.applied_call_configured = true;
            s_phone.applied_call_rate = call_rate;
        }
        if (!s_phone.applied_call_playback_active) {
            ret = audio_bluetooth_playback_set_active(AUDIO_BLUETOOTH_CALL, true);
            if (ret != ESP_OK) return route_result(ret);
            s_phone.applied_call_playback_active = true;
        }
        if (!s_phone.applied_mic_active) {
            ret = audio_bluetooth_mic_set_active(true);
            if (ret != ESP_OK) {
                if (s_phone.applied_call_playback_active) {
                    esp_err_t call_off = audio_bluetooth_playback_set_active(AUDIO_BLUETOOTH_CALL, false);
                    if (call_off == ESP_OK) s_phone.applied_call_playback_active = false;
                }
                atomic_store_explicit(&s_phone.sco_active, false, memory_order_release);
                return route_result(ret);
            }
            s_phone.applied_mic_active = true;
        }
        if (s_phone.applied_call_playback_active && s_phone.applied_mic_active) {
            atomic_store_explicit(&s_phone.sco_active, true, memory_order_release);
        } else {
            atomic_store_explicit(&s_phone.sco_active, false, memory_order_release);
        }
    } else {
        esp_err_t mic_ret = s_phone.applied_mic_active ? audio_bluetooth_mic_set_active(false) : ESP_OK;
        if (mic_ret == ESP_OK) s_phone.applied_mic_active = false;
        esp_err_t call_ret = s_phone.applied_call_playback_active
                                 ? audio_bluetooth_playback_set_active(AUDIO_BLUETOOTH_CALL, false)
                                 : ESP_OK;
        if (call_ret == ESP_OK) s_phone.applied_call_playback_active = false;
        if (mic_ret == ESP_OK && call_ret == ESP_OK) {
            s_phone.applied_call_configured = false;
            atomic_store_explicit(&s_phone.sco_active, false, memory_order_release);
        } else {
            atomic_store_explicit(&s_phone.sco_active, false, memory_order_release);
            return route_result(mic_ret != ESP_OK ? mic_ret : call_ret);
        }
    }
    if (configured && format_changed) {
        ret = audio_bluetooth_playback_configure(AUDIO_BLUETOOTH_MUSIC, rate, channels);
        if (ret != ESP_OK) return route_result(ret);
        s_phone.applied_configured = true;
        s_phone.applied_rate = rate;
        s_phone.applied_channels = channels;
        s_phone.applied_active = false;
        portENTER_CRITICAL(&s_phone.desired_lock);
        if (atomic_load_explicit(&s_phone.desired_generation, memory_order_relaxed) == generation) {
            atomic_store_explicit(&s_phone.force_reconfigure, false, memory_order_relaxed);
        }
        portEXIT_CRITICAL(&s_phone.desired_lock);
        atomic_store_explicit(&s_phone.pcm_channels, channels, memory_order_release);
        ESP_LOGI(TAG, "A2DP route format applied: rate=%lu channels=%u", rate, channels);
    }
    bool route_active = !call_active && active && s_phone.applied_configured;
    if (!configured && !call_active) route_active = false;
    if (s_phone.applied_active != route_active) {
        ret = audio_bluetooth_playback_set_active(AUDIO_BLUETOOTH_MUSIC, route_active);
        if (ret != ESP_OK) return route_result(ret);
        s_phone.applied_active = route_active;
        ESP_LOGI(TAG, "A2DP route active=%s applied", route_active ? "yes" : "no");
    }
    if (!configured && !call_active) {
        s_phone.applied_configured = false;
        atomic_store_explicit(&s_phone.a2dp_audio_active, false, memory_order_release);
    } else {
        atomic_store_explicit(&s_phone.a2dp_audio_active, route_active, memory_order_release);
    }
    if (atomic_load_explicit(&s_phone.desired_generation, memory_order_acquire) != generation) {
        atomic_store_explicit(&s_phone.a2dp_audio_active, false, memory_order_release);
        return route_result(ESP_ERR_INVALID_STATE);
    }
    s_phone.applied_generation = generation;
    return ESP_OK;
}

static void control_worker(void *arg)
{
    (void)arg;
    control_intent_t intent;
    unsigned terminal_cycles = 0u;
    atomic_store_explicit(&s_phone.shutdown_success, false, memory_order_release);
    while (true) {
        bool terminal = atomic_load_explicit(&s_phone.terminal, memory_order_acquire);
        if (!terminal) {
            uint8_t teardown_peer[ESP_BD_ADDR_LEN];
            uint32_t teardown_epoch = 0;
            bool teardown_due = false;
            TickType_t now = xTaskGetTickCount();
            portENTER_CRITICAL(&s_phone.peer_lock);
            if (s_phone.hf_teardown_requested &&
                (s_phone.hf_peer_pending || s_phone.hf_peer_bound) &&
                !atomic_load_explicit(&s_phone.a2dp_connected, memory_order_relaxed) &&
                (s_phone.hf_teardown_next_tick == 0 ||
                 (int32_t)(now - s_phone.hf_teardown_next_tick) >= 0)) {
                memcpy(teardown_peer, s_phone.hf_peer, ESP_BD_ADDR_LEN);
                teardown_epoch = s_phone.hf_connect_epoch;
                s_phone.hf_teardown_next_tick = now + pdMS_TO_TICKS(HFP_TEARDOWN_RETRY_MS);
                teardown_due = true;
            }
            portEXIT_CRITICAL(&s_phone.peer_lock);
            if (teardown_due && s_phone.hf_ready &&
                !atomic_load_explicit(&s_phone.terminal, memory_order_acquire)) {
                portENTER_CRITICAL(&s_phone.peer_lock);
                bool current = s_phone.hf_teardown_requested &&
                    (s_phone.hf_peer_pending || s_phone.hf_peer_bound) &&
                    !atomic_load_explicit(&s_phone.a2dp_connected, memory_order_relaxed) &&
                    s_phone.hf_connect_epoch == teardown_epoch &&
                    memcmp(s_phone.hf_peer, teardown_peer, ESP_BD_ADDR_LEN) == 0;
                portEXIT_CRITICAL(&s_phone.peer_lock);
                if (current && !atomic_load_explicit(&s_phone.terminal, memory_order_acquire)) {
                    esp_err_t ret = esp_hf_client_disconnect(teardown_peer);
                    if (ret != ESP_OK)
                        ESP_LOGW(TAG, "HFP SLC disconnect request failed; will retry: %s",
                                 esp_err_to_name(ret));
                }
            }
            phone_volume_policy_t volume;
            portENTER_CRITICAL(&s_phone.volume_lock);
            volume = s_phone.volume;
            portEXIT_CRITICAL(&s_phone.volume_lock);
            if (s_phone.applied_volume_revision != volume.revision) {
                if (audio_set_volume(AUDIO_VOLUME_BLUETOOTH, volume.percent) == ESP_OK) {
                    /* A newer request remains pending even if this older write completed. */
                    s_phone.applied_volume_revision = volume.revision;
                }
            }
            uint8_t peer[ESP_BD_ADDR_LEN];
            uint32_t epoch;
            if (phone_volume_peer_snapshot(PHONE_VOLUME_MEDIA, peer, &epoch)) {
                phone_volume_tx_t tx = phone_volume_rn_tx(&volume, epoch);
                bool eligible;
                if (volume_peer_current(PHONE_VOLUME_MEDIA, peer, epoch)) {
                    portENTER_CRITICAL(&s_phone.volume_lock);
                    eligible = phone_volume_rn_eligible(&s_phone.volume, &tx,
                        volume_peer_epoch(PHONE_VOLUME_MEDIA));
                    portEXIT_CRITICAL(&s_phone.volume_lock);
                } else eligible = false;
                if (eligible && !atomic_load_explicit(&s_phone.terminal, memory_order_acquire) &&
                    volume_peer_current(PHONE_VOLUME_MEDIA, peer, epoch)) {
                    esp_avrc_rn_param_t param = {.volume = tx.wire};
                    esp_avrc_rn_rsp_t rsp = tx.rn == PHONE_VOLUME_RN_INTERIM
                        ? ESP_AVRC_RN_RSP_INTERIM : ESP_AVRC_RN_RSP_CHANGED;
                    esp_err_t ret = esp_avrc_tg_send_rn_rsp(ESP_AVRC_RN_VOLUME_CHANGE, rsp, &param);
                    bool current = !atomic_load_explicit(&s_phone.terminal, memory_order_acquire) &&
                                   volume_peer_current(PHONE_VOLUME_MEDIA, peer, epoch);
                    portENTER_CRITICAL(&s_phone.volume_lock);
                    phone_volume_rn_result(&s_phone.volume, &tx,
                        volume_peer_epoch(PHONE_VOLUME_MEDIA), ret == ESP_OK && current);
                    portEXIT_CRITICAL(&s_phone.volume_lock);
                }
            }
            if (phone_volume_peer_snapshot(PHONE_VOLUME_CALL, peer, &epoch)) {
                phone_volume_tx_t tx = phone_volume_call_tx(&volume, epoch);
                bool eligible;
                if (volume_peer_current(PHONE_VOLUME_CALL, peer, epoch)) {
                    portENTER_CRITICAL(&s_phone.volume_lock);
                    eligible = phone_volume_call_eligible(&s_phone.volume, &tx,
                        volume_peer_epoch(PHONE_VOLUME_CALL));
                    portEXIT_CRITICAL(&s_phone.volume_lock);
                } else eligible = false;
                if (eligible && !atomic_load_explicit(&s_phone.terminal, memory_order_acquire) &&
                    volume_peer_current(PHONE_VOLUME_CALL, peer, epoch)) {
                    esp_err_t ret = esp_hf_client_volume_update(ESP_HF_VOLUME_CONTROL_TARGET_SPK, tx.wire);
                    bool current = !atomic_load_explicit(&s_phone.terminal, memory_order_acquire) &&
                                   volume_peer_current(PHONE_VOLUME_CALL, peer, epoch);
                    portENTER_CRITICAL(&s_phone.volume_lock);
                    phone_volume_call_result(&s_phone.volume, &tx,
                        volume_peer_epoch(PHONE_VOLUME_CALL), ret == ESP_OK && current);
                    portEXIT_CRITICAL(&s_phone.volume_lock);
                }
            }
        }
        bool generation_changed;
        portENTER_CRITICAL(&s_phone.desired_lock);
        generation_changed = atomic_load_explicit(&s_phone.desired_generation, memory_order_relaxed) !=
                             s_phone.applied_generation;
        portEXIT_CRITICAL(&s_phone.desired_lock);
        if (generation_changed || terminal) {
            (void)apply_route_intent();
        }

        int64_t now_us = esp_timer_get_time();
        bool sco_ready = !terminal && s_phone.applied_call_playback_active &&
                         s_phone.applied_mic_active &&
                         atomic_load_explicit(&s_phone.hf_slc_connected, memory_order_acquire) &&
                         atomic_load_explicit(&s_phone.a2dp_connected, memory_order_acquire) &&
                         atomic_load_explicit(&s_phone.sco_active, memory_order_acquire);
        if (!sco_ready) {
            phone_reset_sco_pacing();
        } else {
            bool pending = atomic_load_explicit(&s_phone.outgoing_ready_pending, memory_order_acquire);
            int64_t pending_since = atomic_load_explicit(&s_phone.outgoing_ready_pending_since_us,
                                                         memory_order_acquire);
            if (pending && pending_since != 0 && now_us - pending_since >= SCO_PENDING_TIMEOUT_US) {
                bool expected = true;
                if (atomic_compare_exchange_strong_explicit(&s_phone.outgoing_ready_pending, &expected,
                                                            false, memory_order_acq_rel,
                                                            memory_order_acquire)) {
                    atomic_store_explicit(&s_phone.outgoing_ready_pending_since_us, 0,
                                          memory_order_release);
                    atomic_fetch_add_explicit(&s_phone.hfp_pending_timeouts, 1u, memory_order_relaxed);
                    atomic_store_explicit(&s_phone.next_sco_ready_us, now_us + SCO_INTERVAL_US,
                                          memory_order_release);
                }
            }
            int64_t deadline = atomic_load_explicit(&s_phone.next_sco_ready_us, memory_order_acquire);
            if (deadline == 0) {
                deadline = now_us + SCO_INTERVAL_US;
                atomic_store_explicit(&s_phone.next_sco_ready_us, deadline, memory_order_release);
            }
            uint32_t expected_samples = atomic_load_explicit(&s_phone.expected_sco_samples,
                                                               memory_order_acquire);
            uint32_t call_rate = atomic_load_explicit(&s_phone.call_sample_rate,
                                                      memory_order_acquire);
            size_t required_input_samples = call_rate == 8000u
                                                ? (size_t)expected_samples * 2u + 1u
                                                : (size_t)expected_samples + 1u;
            if (!atomic_load_explicit(&s_phone.outgoing_ready_pending, memory_order_acquire) &&
                now_us >= deadline &&
                audio_bluetooth_mic_available_samples() >= required_input_samples) {
                bool expected_pending = false;
                if (atomic_compare_exchange_strong_explicit(&s_phone.outgoing_ready_pending,
                                                            &expected_pending, true,
                                                            memory_order_acq_rel,
                                                            memory_order_acquire)) {
                    int64_t notify_us = esp_timer_get_time();
                    atomic_store_explicit(&s_phone.outgoing_ready_pending_since_us, notify_us,
                                          memory_order_release);
                    atomic_fetch_add_explicit(&s_phone.hfp_ready_notifications, 1u,
                                              memory_order_relaxed);
                    esp_hf_client_outgoing_data_ready();
                    atomic_store_explicit(&s_phone.next_sco_ready_us,
                                           notify_us - deadline >= SCO_INTERVAL_US
                                              ? notify_us + SCO_INTERVAL_US
                                              : deadline + SCO_INTERVAL_US,
                                          memory_order_release);
                }
            }
        }

        if (terminal) {
            terminal_cycles++;
            bool inactive = !s_phone.applied_active && !s_phone.applied_call_playback_active &&
                            !s_phone.applied_mic_active &&
                            !s_phone.applied_call_configured;
            if (inactive || terminal_cycles >= CONTROL_RETRY_LIMIT) break;
            (void)xQueueReceive(s_phone.control_queue, &intent, 1);
        } else {
            TickType_t wait_ticks = pdMS_TO_TICKS(CONTROL_POLL_MS);
            if (sco_ready) {
                int64_t wait_us = atomic_load_explicit(&s_phone.next_sco_ready_us, memory_order_acquire) -
                                  esp_timer_get_time();
                int64_t pending_since = atomic_load_explicit(&s_phone.outgoing_ready_pending_since_us,
                                                             memory_order_acquire);
                if (atomic_load_explicit(&s_phone.outgoing_ready_pending, memory_order_acquire) &&
                    pending_since != 0) {
                    int64_t timeout_wait = pending_since + SCO_PENDING_TIMEOUT_US -
                                           esp_timer_get_time();
                    if (timeout_wait < wait_us) wait_us = timeout_wait;
                }
                uint32_t wait_ms = wait_us > 0 ? (uint32_t)((wait_us + 999) / 1000) : 1u;
                TickType_t until_ready = pdMS_TO_TICKS(wait_ms);
                if (until_ready == 0) until_ready = 1;
                wait_ticks = until_ready < wait_ticks ? until_ready : wait_ticks;
            }
            (void)xQueueReceive(s_phone.control_queue, &intent, wait_ticks);
        }
    }
    atomic_store_explicit(&s_phone.a2dp_audio_active, false, memory_order_release);
    for (unsigned attempt = 0u; attempt < 2u &&
                                 (s_phone.applied_mic_active || s_phone.applied_call_playback_active);
         ++attempt) {
        if (s_phone.applied_mic_active && audio_bluetooth_mic_set_active(false) == ESP_OK) {
            s_phone.applied_mic_active = false;
        }
        if (s_phone.applied_call_playback_active &&
            audio_bluetooth_playback_set_active(AUDIO_BLUETOOTH_CALL, false) == ESP_OK) {
            s_phone.applied_call_playback_active = false;
        }
        if (s_phone.applied_mic_active || s_phone.applied_call_playback_active) vTaskDelay(1);
    }
    if (!s_phone.applied_mic_active && !s_phone.applied_call_playback_active && s_phone.applied_active) {
        if (audio_bluetooth_playback_set_active(AUDIO_BLUETOOTH_MUSIC, false) == ESP_OK) {
            s_phone.applied_active = false;
        }
    }
    atomic_store_explicit(&s_phone.sco_active, false, memory_order_release);
    atomic_store_explicit(&s_phone.shutdown_success,
                          !s_phone.applied_mic_active && !s_phone.applied_call_playback_active &&
                              !s_phone.applied_active,
                          memory_order_release);
    xSemaphoreGive(s_phone.control_done);
    vTaskDelete(NULL);
}

static esp_err_t wait_profile(EventBits_t bit)
{
    EventBits_t result = xEventGroupWaitBits(s_phone.profile_events, bit, pdTRUE, pdTRUE, pdMS_TO_TICKS(PROFILE_WAIT_MS));
    return (result & bit) != 0u ? ESP_OK : ESP_ERR_TIMEOUT;
}

static esp_err_t stop_control_resources(void)
{
    esp_err_t first_error = ESP_OK;
    if (s_phone.pairing_timer != NULL) {
        if (xTimerStop(s_phone.pairing_timer, pdMS_TO_TICKS(TIMER_COMMAND_WAIT_MS)) != pdPASS) {
            ESP_LOGW(TAG, "Pairing timer stop failed");
            first_error = ESP_FAIL;
        }
    }
    if (s_phone.control_task != NULL) {
        portENTER_CRITICAL(&s_phone.desired_lock);
        atomic_store_explicit(&s_phone.desired_active, false, memory_order_relaxed);
        atomic_store_explicit(&s_phone.desired_configured, false, memory_order_relaxed);
        atomic_store_explicit(&s_phone.desired_call_active, false, memory_order_relaxed);
        uint32_t generation = atomic_fetch_add_explicit(&s_phone.desired_generation, 1u, memory_order_relaxed) + 1u;
        portEXIT_CRITICAL(&s_phone.desired_lock);
        control_intent_t intent = {CONTROL_ACTIVE, 0, 0, false, generation};
        if (s_phone.control_queue != NULL) (void)xQueueSend(s_phone.control_queue, &intent, 0);
        if (xSemaphoreTake(s_phone.control_done, pdMS_TO_TICKS(PROFILE_WAIT_MS)) != pdTRUE) {
            ESP_LOGW(TAG, "Audio control worker did not stop");
            if (first_error == ESP_OK) first_error = ESP_ERR_TIMEOUT;
        } else {
            s_phone.control_task = NULL;
            if (!atomic_load_explicit(&s_phone.shutdown_success, memory_order_acquire) &&
                first_error == ESP_OK) first_error = ESP_ERR_TIMEOUT;
        }
    }
    return first_error;
}

static esp_err_t deinit_profile(bool *ready, EventBits_t bit, esp_err_t (*deinit)(void))
{
    if (!*ready) return ESP_OK;
    if ((xEventGroupGetBits(s_phone.profile_events) & bit) != 0u) {
        xEventGroupClearBits(s_phone.profile_events, bit);
        *ready = false;
        return ESP_OK;
    }
    esp_err_t ret = deinit();
    if (ret == ESP_OK || ret == ESP_ERR_INVALID_STATE) {
        EventBits_t result = xEventGroupWaitBits(s_phone.profile_events, bit, pdFALSE, pdTRUE,
                                                  pdMS_TO_TICKS(PROFILE_WAIT_MS));
        if ((result & bit) != 0u) {
            xEventGroupClearBits(s_phone.profile_events, bit);
            *ready = false;
            return ESP_OK;
        }
        ESP_LOGW(TAG, "Profile deinit completion was not observed");
        return ret == ESP_OK ? ESP_ERR_TIMEOUT : ret;
    }
    return ret;
}

static esp_err_t phone_audio_cleanup_locked(void)
{
    esp_err_t first_error = ESP_OK;
    bool sco_was_active = atomic_load_explicit(&s_phone.sco_active, memory_order_acquire);
    atomic_store_explicit(&s_phone.terminal, true, memory_order_release);
    atomic_store_explicit(&s_phone.bluetooth_live, false, memory_order_release);
    atomic_store_explicit(&s_phone.sco_active, false, memory_order_release);
    portENTER_CRITICAL(&s_phone.desired_lock);
    atomic_store_explicit(&s_phone.desired_call_active, false, memory_order_relaxed);
    atomic_store_explicit(&s_phone.desired_active, false, memory_order_relaxed);
    atomic_store_explicit(&s_phone.desired_configured, false, memory_order_relaxed);
    atomic_fetch_add_explicit(&s_phone.desired_generation, 1u, memory_order_relaxed);
    portEXIT_CRITICAL(&s_phone.desired_lock);
    atomic_store_explicit(&s_phone.avrc_ct_connected, false, memory_order_release);
    atomic_store_explicit(&s_phone.avrc_tg_connected, false, memory_order_release);
    portENTER_CRITICAL(&s_phone.peer_lock);
    atomic_fetch_add_explicit(&s_phone.media_peer_epoch, 1u, memory_order_release);
    atomic_fetch_add_explicit(&s_phone.call_peer_epoch, 1u, memory_order_release);
    portEXIT_CRITICAL(&s_phone.peer_lock);
    phone_volume_session_reset();
    atomic_store_explicit(&s_phone.ct_play_status_supported, false, memory_order_release);
    atomic_store_explicit(&s_phone.ct_track_supported, false, memory_order_release);

    if (s_phone.bluedroid_ready) {
        esp_err_t ret = phone_set_discoverable_internal(false);
        if (ret != ESP_OK) first_error = ret;
    }
    esp_err_t ret = stop_control_resources();
    if (ret != ESP_OK && first_error == ESP_OK) first_error = ret;
    if (s_phone.control_task != NULL) {
        /* Route shutdown is a prerequisite for tearing down profile callbacks. */
        return first_error == ESP_OK ? ESP_ERR_TIMEOUT : first_error;
    }
    uint8_t hf_peer[ESP_BD_ADDR_LEN];
    if (s_phone.hf_ready && phone_selected_peer_copy(hf_peer)) {
        if (sco_was_active) {
            (void)esp_hf_client_disconnect_audio(hf_peer);
        }
        if (atomic_load_explicit(&s_phone.hf_slc_connected, memory_order_acquire)) {
            (void)esp_hf_client_disconnect(hf_peer);
        }
    }
    atomic_store_explicit(&s_phone.hf_slc_connected, false, memory_order_release);
    ret = deinit_profile(&s_phone.hf_ready, PROFILE_HF_DEINIT, esp_hf_client_deinit);
    if (ret != ESP_OK && first_error == ESP_OK) first_error = ret;
    ret = deinit_profile(&s_phone.avrc_ct_ready, PROFILE_CT_DEINIT, esp_avrc_ct_deinit);
    if (ret != ESP_OK && first_error == ESP_OK) first_error = ret;
    ret = deinit_profile(&s_phone.avrc_tg_ready, PROFILE_TG_DEINIT, esp_avrc_tg_deinit);
    if (ret != ESP_OK && first_error == ESP_OK) first_error = ret;
    ret = deinit_profile(&s_phone.a2dp_ready, PROFILE_A2DP_DEINIT, esp_a2d_sink_deinit);
    if (ret != ESP_OK && first_error == ESP_OK) first_error = ret;
    if (s_phone.hf_ready || s_phone.avrc_ct_ready || s_phone.avrc_tg_ready || s_phone.a2dp_ready) {
        /* Keep lower layers alive until every profile callback confirms deinit. */
        return first_error == ESP_OK ? ESP_ERR_TIMEOUT : first_error;
    }
    if (s_phone.bluedroid_ready && s_phone.bluedroid_enabled) {
        ret = esp_bluedroid_disable();
        if (ret == ESP_OK) s_phone.bluedroid_enabled = false;
        else if (first_error == ESP_OK) first_error = ret;
    }
    if (s_phone.bluedroid_ready && !s_phone.bluedroid_enabled) {
        ret = esp_bluedroid_deinit();
        if (ret == ESP_OK) s_phone.bluedroid_ready = false;
        else if (first_error == ESP_OK) first_error = ret;
    }
    if (s_phone.bluedroid_ready || s_phone.bluedroid_enabled) {
        /* The controller must remain intact until Bluedroid has fully gone away. */
        return first_error == ESP_OK ? ESP_ERR_INVALID_STATE : first_error;
    }
    if (s_phone.controller_ready && s_phone.controller_enabled) {
        ret = esp_bt_controller_disable();
        if (ret == ESP_OK) s_phone.controller_enabled = false;
        else if (first_error == ESP_OK) first_error = ret;
    }
    if (s_phone.controller_ready && !s_phone.controller_enabled) {
        ret = esp_bt_controller_deinit();
        if (ret == ESP_OK) s_phone.controller_ready = false;
        else if (first_error == ESP_OK) first_error = ret;
    }
    if (!s_phone.avrc_ct_ready && !s_phone.avrc_tg_ready && !s_phone.a2dp_ready && !s_phone.hf_ready &&
        !s_phone.bluedroid_ready && !s_phone.controller_ready && s_phone.control_task == NULL) {
        portENTER_CRITICAL(&s_phone.desired_lock);
        atomic_store_explicit(&s_phone.media_streaming, false, memory_order_relaxed);
        s_phone.media_transition_ms = 0;
        portEXIT_CRITICAL(&s_phone.desired_lock);
        atomic_store_explicit(&s_phone.a2dp_connected, false, memory_order_release);
        atomic_store_explicit(&s_phone.avrc_ct_connected, false, memory_order_release);
        atomic_store_explicit(&s_phone.avrc_tg_connected, false, memory_order_release);
        atomic_store_explicit(&s_phone.hf_slc_connected, false, memory_order_release);
        atomic_store_explicit(&s_phone.sco_active, false, memory_order_release);
        portENTER_CRITICAL(&s_phone.peer_lock);
        memset(s_phone.peer, 0, sizeof(s_phone.peer));
        memset(s_phone.ct_peer, 0, sizeof(s_phone.ct_peer));
        memset(s_phone.tg_peer, 0, sizeof(s_phone.tg_peer));
        s_phone.ct_peer_pending = false;
        s_phone.tg_peer_pending = false;
        s_phone.hf_peer_bound = false;
        s_phone.hf_peer_pending = false;
        s_phone.hf_teardown_requested = false;
        s_phone.hf_teardown_next_tick = 0;
        atomic_fetch_add_explicit(&s_phone.media_peer_epoch, 1u, memory_order_release);
        atomic_fetch_add_explicit(&s_phone.call_peer_epoch, 1u, memory_order_release);
        portEXIT_CRITICAL(&s_phone.peer_lock);
        phone_reset_call_indicators(false);
        atomic_store_explicit(&s_phone.initialized, false, memory_order_release);
    }
    return first_error;
}

esp_err_t phone_audio_init(void)
{
    portENTER_CRITICAL(&s_lifecycle_init_lock);
    if (s_phone.lifecycle_mutex == NULL) {
        s_phone.lifecycle_mutex =
            xSemaphoreCreateMutexStatic(&s_phone.lifecycle_mutex_storage);
        if (s_phone.lifecycle_mutex == NULL) {
            portEXIT_CRITICAL(&s_lifecycle_init_lock);
            return ESP_ERR_NO_MEM;
        }
    }
    SemaphoreHandle_t lifecycle_mutex = s_phone.lifecycle_mutex;
    portEXIT_CRITICAL(&s_lifecycle_init_lock);
    if (xSemaphoreTake(lifecycle_mutex, portMAX_DELAY) != pdTRUE) return ESP_ERR_TIMEOUT;
    if (atomic_load_explicit(&s_phone.terminal, memory_order_acquire) ||
        atomic_load_explicit(&s_phone.initialized, memory_order_acquire)) {
        xSemaphoreGive(lifecycle_mutex);
        return ESP_ERR_INVALID_STATE;
    }
    atomic_store_explicit(&s_phone.initialized, true, memory_order_release);
    uint8_t initial_volume = audio_get_volume(AUDIO_VOLUME_BLUETOOTH);
    portENTER_CRITICAL(&s_phone.volume_lock);
    phone_volume_init(&s_phone.volume, initial_volume);
    portEXIT_CRITICAL(&s_phone.volume_lock);
    esp_err_t ret = ESP_OK;
    if (s_phone.profile_events == NULL) s_phone.profile_events = xEventGroupCreateStatic(&s_phone.profile_event_storage);
    if (s_phone.control_done == NULL) s_phone.control_done = xSemaphoreCreateBinaryStatic(&s_phone.control_done_storage);
    if (s_phone.command_response == NULL) s_phone.command_response = xSemaphoreCreateBinaryStatic(&s_phone.command_response_storage);
    atomic_store_explicit(&s_phone.expected_command_label, UINT8_MAX, memory_order_release);
    if (s_phone.control_queue == NULL) s_phone.control_queue = xQueueCreateStatic(CONTROL_QUEUE_LENGTH, sizeof(control_intent_t),
                                                                                     s_phone.control_queue_data,
                                                                                     &s_phone.control_queue_storage);
    s_phone.control_task = xTaskCreateStatic(control_worker, "phone_ctrl", 3072, NULL, 5,
                                             s_phone.control_task_stack,
                                             &s_phone.control_task_storage);
    if (s_phone.pairing_timer == NULL) s_phone.pairing_timer = xTimerCreateStatic("pair_window", pdMS_TO_TICKS(PAIRING_WINDOW_MS),
                                                                                    pdFALSE, NULL, phone_pairing_timer_callback,
                                                                                    &s_phone.pairing_timer_storage);
    if (s_phone.profile_events == NULL || s_phone.control_done == NULL ||
        s_phone.command_response == NULL || s_phone.control_queue == NULL || s_phone.control_task == NULL ||
        s_phone.pairing_timer == NULL) {
        ret = ESP_ERR_NO_MEM;
        goto fail;
    }
    ret = esp_bt_controller_mem_release(ESP_BT_MODE_BLE);
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) goto fail;
    esp_bt_controller_config_t controller_config = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ret = esp_bt_controller_init(&controller_config);
    if (ret != ESP_OK) goto fail;
    s_phone.controller_ready = true;
    ret = esp_bt_controller_enable(ESP_BT_MODE_CLASSIC_BT);
    if (ret != ESP_OK) goto fail;
    s_phone.controller_enabled = true;
    esp_bluedroid_config_t bluedroid_config = BT_BLUEDROID_INIT_CONFIG_DEFAULT();
    ret = esp_bluedroid_init_with_cfg(&bluedroid_config);
    if (ret != ESP_OK) goto fail;
    s_phone.bluedroid_ready = true;
    ret = esp_bluedroid_enable();
    if (ret != ESP_OK) goto fail;
    s_phone.bluedroid_enabled = true;
    atomic_store_explicit(&s_phone.bluetooth_live, true, memory_order_release);
    ret = esp_hf_client_register_callback(phone_hfp_callback);
    if (ret != ESP_OK) goto fail;
    /* Legacy HCI CVSD/mSBC PCM callbacks are registered while Bluedroid is
     * enabled and remain static for the terminal lifetime. */
    ret = esp_hf_client_register_data_callback(phone_hfp_pcm_incoming, phone_hfp_pcm_outgoing);
    if (ret != ESP_OK) goto fail;
    ret = esp_bt_gap_set_device_name("OMI ESP32-S31");
    if (ret != ESP_OK) goto fail;
    esp_bt_io_cap_t io_cap = ESP_BT_IO_CAP_NONE;
    ret = esp_bt_gap_set_security_param(ESP_BT_SP_IOCAP_MODE, &io_cap, sizeof(io_cap));
    if (ret != ESP_OK) goto fail;
    ret = esp_bt_gap_register_callback(phone_gap_callback);
    if (ret != ESP_OK) goto fail;
    ret = esp_avrc_ct_register_callback(phone_avrc_ct_callback);
    if (ret != ESP_OK) goto fail;
    ret = esp_avrc_ct_init();
    if (ret != ESP_OK) goto fail;
    s_phone.avrc_ct_ready = true;
    ret = wait_profile(PROFILE_CT_INIT);
    if (ret != ESP_OK) goto fail;
    ret = esp_avrc_tg_register_callback(phone_avrc_tg_callback);
    if (ret != ESP_OK) goto fail;
    ret = esp_avrc_tg_init();
    if (ret != ESP_OK) goto fail;
    s_phone.avrc_tg_ready = true;
    ret = wait_profile(PROFILE_TG_INIT);
    if (ret != ESP_OK) goto fail;
    esp_avrc_rn_evt_cap_mask_t capabilities = {0};
    esp_avrc_rn_evt_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_SET, &capabilities, ESP_AVRC_RN_VOLUME_CHANGE);
    ret = esp_avrc_tg_set_rn_evt_cap(&capabilities);
    if (ret != ESP_OK) goto fail;
    esp_avrc_psth_bit_mask_t commands = {0};
    ret = esp_avrc_tg_set_psth_cmd_filter(ESP_AVRC_PSTH_FILTER_SUPPORTED_CMD, &commands);
    if (ret != ESP_OK) goto fail;
    ret = esp_a2d_register_callback(phone_a2dp_callback);
    if (ret != ESP_OK) goto fail;
    ret = esp_a2d_sink_register_data_callback(phone_a2dp_data_callback);
    if (ret != ESP_OK) goto fail;
    ret = esp_a2d_sink_init();
    if (ret != ESP_OK) goto fail;
    s_phone.a2dp_ready = true;
    ret = wait_profile(PROFILE_A2DP_INIT);
    if (ret != ESP_OK) goto fail;
    ret = esp_hf_client_init();
    if (ret != ESP_OK) goto fail;
    s_phone.hf_ready = true;
    ret = wait_profile(PROFILE_HF_INIT);
    if (ret != ESP_OK) goto fail;
    ESP_LOGI(TAG, "A2DP path: internal SBC (external codec disabled)");
    int bond_count = esp_bt_gap_get_bond_device_num();
    if (bond_count < 0) {
        ret = ESP_FAIL;
        goto fail;
    }
    ESP_LOGI(TAG, "Bluetooth bonds: %d", bond_count);
    /* Bluetooth switched off before init (mesh owns the radio): no boot pairing window. */
    bool open_window = bond_count == 0 && phone_bluetooth_enabled();
    ret = phone_set_discoverable_internal(open_window);
    if (ret != ESP_OK) goto fail;
    if (open_window) {
        atomic_store_explicit(&s_phone.pairing_deadline_tick,
                              (uint32_t)(xTaskGetTickCount() +
                                         pdMS_TO_TICKS(PAIRING_WINDOW_MS)),
                              memory_order_release);
        if (xTimerStart(s_phone.pairing_timer, pdMS_TO_TICKS(TIMER_COMMAND_WAIT_MS)) != pdPASS) {
            (void)phone_set_discoverable_internal(false);
            ret = ESP_FAIL;
            goto fail;
        }
        ESP_LOGI(TAG, "Pairing window opened for 120 seconds");
    } else if (!phone_bluetooth_enabled()) {
        ESP_LOGI(TAG, "Bluetooth off; device is non-connectable and non-discoverable");
    } else {
        ESP_LOGI(TAG, "Pairing window closed; device remains connectable and non-discoverable");
    }
    xSemaphoreGive(lifecycle_mutex);
    phone_audio_state_t state;
    if (phone_audio_get_state(&state) == ESP_OK) {
        ESP_LOGI(TAG, "Phone audio initialized: initialized=%s discoverable=%s pairing=%s",
                 state.initialized ? "yes" : "no",
                 state.discoverable ? "yes" : "no",
                 state.pairing_window_open ? "open" : "closed");
    } else {
        ESP_LOGW(TAG, "Phone audio initialized, but state query failed");
    }
    return ESP_OK;
fail:
    ESP_LOGE(TAG, "Bluetooth phone audio initialization failed: %s", esp_err_to_name(ret));
    (void)phone_audio_cleanup_locked();
    xSemaphoreGive(lifecycle_mutex);
    return ret;
}

esp_err_t phone_audio_deinit(void)
{
    if (s_phone.lifecycle_mutex == NULL ||
        xSemaphoreTake(s_phone.lifecycle_mutex, portMAX_DELAY) != pdTRUE) return ESP_ERR_TIMEOUT;
    esp_err_t ret = phone_audio_cleanup_locked();
    xSemaphoreGive(s_phone.lifecycle_mutex);
    return ret;
}

esp_err_t phone_audio_get_state(phone_audio_state_t *state)
{
    if (state == NULL) return ESP_ERR_INVALID_ARG;
    state->initialized = atomic_load_explicit(&s_phone.initialized, memory_order_acquire);
    state->terminal = atomic_load_explicit(&s_phone.terminal, memory_order_acquire);
    state->a2dp_connected = atomic_load_explicit(&s_phone.a2dp_connected, memory_order_acquire);
    portENTER_CRITICAL(&s_phone.desired_lock);
    state->media_streaming = atomic_load_explicit(&s_phone.media_streaming, memory_order_relaxed);
    state->media_transition_ms = s_phone.media_transition_ms;
    portEXIT_CRITICAL(&s_phone.desired_lock);
    state->a2dp_audio_active = atomic_load_explicit(&s_phone.a2dp_audio_active, memory_order_acquire);
    state->avrcp_connected = atomic_load_explicit(&s_phone.avrc_ct_connected, memory_order_acquire);
    state->discoverable = atomic_load_explicit(&s_phone.discoverable, memory_order_acquire);
    state->pairing_window_open = state->discoverable;
    state->volume_control_limited = false;
    state->sample_rate = atomic_load_explicit(&s_phone.sample_rate, memory_order_acquire);
    state->channels = atomic_load_explicit(&s_phone.channels, memory_order_acquire);
    state->hfp_connected = atomic_load_explicit(&s_phone.hf_slc_connected, memory_order_acquire);
    state->new_bonds = atomic_load_explicit(&s_phone.new_bonds, memory_order_acquire);
    state->bluetooth_enabled = phone_bluetooth_enabled();
    state->reconnect_peer_known = atomic_load(&s_phone.reconnect_peer_valid);
    portENTER_CRITICAL(&s_phone.call_state_lock);
    state->call = s_phone.call_state;
    portEXIT_CRITICAL(&s_phone.call_state_lock);
    return ESP_OK;
}

void phone_audio_log_stats(void)
{
    if (!atomic_load_explicit(&s_phone.initialized, memory_order_acquire)) return;
    ESP_LOGI(TAG,
             "HFP stats incoming_frames=%lu incoming_drops=%lu outgoing_callbacks=%lu "
             "padded_samples=%lu ready_notifications=%lu pending_timeouts=%lu "
             "expected_samples=%lu slc=%u sco=%u ready_pending=%u",
             (unsigned long)atomic_load_explicit(&s_phone.hfp_incoming_frames, memory_order_relaxed),
             (unsigned long)atomic_load_explicit(&s_phone.hfp_incoming_drops, memory_order_relaxed),
             (unsigned long)atomic_load_explicit(&s_phone.hfp_outgoing_callbacks, memory_order_relaxed),
             (unsigned long)atomic_load_explicit(&s_phone.hfp_padded_samples, memory_order_relaxed),
             (unsigned long)atomic_load_explicit(&s_phone.hfp_ready_notifications, memory_order_relaxed),
             (unsigned long)atomic_load_explicit(&s_phone.hfp_pending_timeouts, memory_order_relaxed),
             (unsigned long)atomic_load_explicit(&s_phone.expected_sco_samples, memory_order_relaxed),
             (unsigned)atomic_load_explicit(&s_phone.hf_slc_connected, memory_order_relaxed),
             (unsigned)atomic_load_explicit(&s_phone.sco_active, memory_order_relaxed),
             (unsigned)atomic_load_explicit(&s_phone.outgoing_ready_pending, memory_order_relaxed));
}

uint8_t phone_audio_get_volume(void)
{
    if (!atomic_load_explicit(&s_phone.initialized, memory_order_acquire) ||
        atomic_load_explicit(&s_phone.terminal, memory_order_acquire))
        return audio_get_volume(AUDIO_VOLUME_BLUETOOTH);
    portENTER_CRITICAL(&s_phone.volume_lock);
    uint8_t percent = s_phone.volume.percent;
    portEXIT_CRITICAL(&s_phone.volume_lock);
    return percent;
}

esp_err_t phone_audio_set_volume(uint8_t percent)
{
    if (percent > 100u) return ESP_ERR_INVALID_ARG;
    if (atomic_load_explicit(&s_phone.terminal, memory_order_acquire))
        return ESP_ERR_INVALID_STATE;
    if (!atomic_load_explicit(&s_phone.initialized, memory_order_acquire))
        return audio_set_volume(AUDIO_VOLUME_BLUETOOTH, percent);
    portENTER_CRITICAL(&s_phone.volume_lock);
    if (atomic_load_explicit(&s_phone.terminal, memory_order_acquire)) {
        portEXIT_CRITICAL(&s_phone.volume_lock);
        return ESP_ERR_INVALID_STATE;
    }
    (void)phone_volume_local(&s_phone.volume, percent);
    portEXIT_CRITICAL(&s_phone.volume_lock);
    phone_wake_volume_worker();
    return ESP_OK;
}

static esp_err_t bluetooth_disable_locked(void)
{
    bool was_enabled = !atomic_exchange(&s_phone.bluetooth_disabled, true);
    if (s_phone.pairing_timer != NULL &&
        xTimerStop(s_phone.pairing_timer, pdMS_TO_TICKS(TIMER_COMMAND_WAIT_MS)) != pdPASS)
        ESP_LOGW(TAG, "Pairing window timer stop failed");
    esp_err_t ret = phone_set_discoverable_internal(false);
    uint8_t peer[ESP_BD_ADDR_LEN];
    bool selected = phone_selected_peer_copy(peer);
    if (was_enabled) {
        if (selected) memcpy(s_phone.reconnect_peer, peer, ESP_BD_ADDR_LEN);
        atomic_store(&s_phone.reconnect_peer_valid, selected);
    }
    if (selected) {
        /* HFP follows through the A2DP-disconnected teardown path; AVRCP
         * closes with the link. */
        esp_err_t disconnect = esp_a2d_sink_disconnect(peer);
        if (disconnect != ESP_OK) {
            ESP_LOGW(TAG, "A2DP disconnect for Bluetooth off failed: %s",
                     esp_err_to_name(disconnect));
            if (ret == ESP_OK) ret = disconnect;
        }
    }
    bool hf_occupied;
    portENTER_CRITICAL(&s_phone.peer_lock);
    hf_occupied = s_phone.hf_peer_bound || s_phone.hf_peer_pending;
    if (hf_occupied) {
        s_phone.hf_teardown_requested = true;
        s_phone.hf_teardown_next_tick = 0;
    }
    portEXIT_CRITICAL(&s_phone.peer_lock);
    if (hf_occupied) phone_wake_volume_worker();
    ESP_LOGI(TAG, "Bluetooth off: non-connectable, non-discoverable%s",
             selected ? ", phone disconnecting" : "");
    return ret;
}

static esp_err_t bluetooth_enable_locked(bool reconnect)
{
    atomic_store(&s_phone.bluetooth_disabled, false);
    esp_err_t ret = phone_set_discoverable_internal(false);
    bool remembered = atomic_exchange(&s_phone.reconnect_peer_valid, false);
    ESP_LOGI(TAG, "Bluetooth on: connectable, non-discoverable (%s)", esp_err_to_name(ret));
    if (reconnect && remembered && ret == ESP_OK) {
        /* Single best-effort attempt; HFP follows the A2DP-connected path. */
        esp_err_t connect = esp_a2d_sink_connect(s_phone.reconnect_peer);
        ESP_LOGI(TAG, "Reconnecting last phone: %s", esp_err_to_name(connect));
    }
    return ret;
}

esp_err_t phone_audio_set_enabled(bool enabled, bool reconnect)
{
    portENTER_CRITICAL(&s_lifecycle_init_lock);
    SemaphoreHandle_t lifecycle_mutex = s_phone.lifecycle_mutex;
    if (lifecycle_mutex == NULL) {
        /* Before phone_audio_init: only record the switch for init to honour. */
        atomic_store(&s_phone.bluetooth_disabled, !enabled);
        portEXIT_CRITICAL(&s_lifecycle_init_lock);
        return ESP_OK;
    }
    portEXIT_CRITICAL(&s_lifecycle_init_lock);
    if (xSemaphoreTake(lifecycle_mutex, portMAX_DELAY) != pdTRUE) return ESP_ERR_TIMEOUT;
    esp_err_t ret = ESP_OK;
    if (atomic_load_explicit(&s_phone.terminal, memory_order_acquire)) {
        ret = ESP_ERR_INVALID_STATE;
    } else if (!atomic_load_explicit(&s_phone.initialized, memory_order_acquire) ||
               !s_phone.bluedroid_enabled) {
        atomic_store(&s_phone.bluetooth_disabled, !enabled);
    } else {
        ret = enabled ? bluetooth_enable_locked(reconnect) : bluetooth_disable_locked();
    }
    xSemaphoreGive(lifecycle_mutex);
    return ret;
}
