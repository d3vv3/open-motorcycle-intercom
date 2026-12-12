#include "phone_internal.h"

static bool allocate_command_label(uint8_t *label)
{
    for (unsigned attempt = 0u; attempt < AVRCP_LABEL_COUNT - AVRCP_LABEL_COMMAND_FIRST; ++attempt) {
        uint8_t value = atomic_fetch_add_explicit(&s_phone.command_transaction, 1u,
                                                   memory_order_relaxed);
        uint8_t candidate = (uint8_t)(AVRCP_LABEL_COMMAND_FIRST +
                                      (value % (AVRCP_LABEL_COUNT - AVRCP_LABEL_COMMAND_FIRST)));
        uint16_t mask = (uint16_t)(1u << candidate);
        uint16_t old = atomic_fetch_or_explicit(&s_phone.command_labels_in_use, mask,
                                                memory_order_acq_rel);
        if ((old & mask) == 0u) {
            *label = candidate;
            return true;
        }
    }
    return false;
}

static void release_command_label(uint8_t label)
{
    if (label < AVRCP_LABEL_COMMAND_FIRST || label >= AVRCP_LABEL_COUNT) return;
    atomic_fetch_and_explicit(&s_phone.command_labels_in_use,
                              (uint16_t)~(1u << label), memory_order_acq_rel);
}

static void register_remote_notification(uint8_t event_id)
{
    uint8_t label = event_id == ESP_AVRC_RN_PLAY_STATUS_CHANGE ? AVRCP_LABEL_PLAY_STATUS : AVRCP_LABEL_TRACK;
    esp_err_t ret = esp_avrc_ct_send_register_notification_cmd(label, event_id, 0);
    if (ret != ESP_OK) ESP_LOGW(TAG, "AVRCP notification registration failed: %s", esp_err_to_name(ret));
}

void phone_query_capabilities_if_selected(void)
{
    uint8_t peer[ESP_BD_ADDR_LEN];
    if (!phone_selected_peer_copy(peer) || !atomic_load_explicit(&s_phone.avrc_ct_connected, memory_order_acquire)) return;
    esp_err_t ret = esp_avrc_ct_send_get_rn_capabilities_cmd(AVRCP_LABEL_CAPABILITIES);
    if (ret != ESP_OK) ESP_LOGW(TAG, "AVRCP capability query failed: %s", esp_err_to_name(ret));
}

void phone_avrc_ct_callback(esp_avrc_ct_cb_event_t event, esp_avrc_ct_cb_param_t *param)
{
    switch (event) {
    case ESP_AVRC_CT_PROF_STATE_EVT:
        if (s_phone.profile_events != NULL) {
            if (param->avrc_ct_init_stat.state == ESP_AVRC_INIT_SUCCESS) xEventGroupSetBits(s_phone.profile_events, PROFILE_CT_INIT);
            else if (param->avrc_ct_init_stat.state == ESP_AVRC_DEINIT_SUCCESS) xEventGroupSetBits(s_phone.profile_events, PROFILE_CT_DEINIT);
        }
        break;
    case ESP_AVRC_CT_PASSTHROUGH_RSP_EVT: {
        uint8_t expected = atomic_load_explicit(&s_phone.expected_command_label, memory_order_acquire);
        release_command_label(param->psth_rsp.tl);
        if (param->psth_rsp.tl == expected && s_phone.command_response != NULL) {
            atomic_store_explicit(&s_phone.command_response_code, (uint8_t)param->psth_rsp.rsp_code,
                                  memory_order_release);
            xSemaphoreGive(s_phone.command_response);
        }
        break;
    }
    case ESP_AVRC_CT_CONNECTION_STATE_EVT:
        if (atomic_load_explicit(&s_phone.terminal, memory_order_acquire)) break;
        portENTER_CRITICAL(&s_phone.peer_lock);
        if (param->conn_stat.connected) {
            if (atomic_load_explicit(&s_phone.a2dp_connected, memory_order_acquire) &&
                memcmp(s_phone.peer, param->conn_stat.remote_bda, ESP_BD_ADDR_LEN) != 0) {
                uint8_t selected_peer[ESP_BD_ADDR_LEN];
                memcpy(selected_peer, s_phone.peer, ESP_BD_ADDR_LEN);
                s_phone.ct_peer_pending = false;
                atomic_store_explicit(&s_phone.avrc_ct_connected, false, memory_order_release);
                atomic_store_explicit(&s_phone.ct_play_status_supported, false, memory_order_release);
                atomic_store_explicit(&s_phone.ct_track_supported, false, memory_order_release);
                portEXIT_CRITICAL(&s_phone.peer_lock);
                ESP_LOGW(TAG, "Split-role AVRCP CT peer observed; resetting the selected A2DP session");
                (void)esp_a2d_sink_disconnect(selected_peer);
                break;
            }
            memcpy(s_phone.ct_peer, param->conn_stat.remote_bda, ESP_BD_ADDR_LEN);
            s_phone.ct_peer_pending = true;
        } else if (phone_avrc_role_matches_locked(param->conn_stat.remote_bda, true)) {
            s_phone.ct_peer_pending = false;
            atomic_store_explicit(&s_phone.ct_play_status_supported, false, memory_order_release);
            atomic_store_explicit(&s_phone.ct_track_supported, false, memory_order_release);
            atomic_store_explicit(&s_phone.command_labels_in_use, 0u, memory_order_release);
            atomic_store_explicit(&s_phone.expected_command_label, UINT8_MAX,
                                  memory_order_release);
        }
        bool selected = atomic_load_explicit(&s_phone.a2dp_connected, memory_order_acquire) &&
                        memcmp(s_phone.peer, param->conn_stat.remote_bda, ESP_BD_ADDR_LEN) == 0;
        portEXIT_CRITICAL(&s_phone.peer_lock);
        if (!selected) break;
        atomic_store_explicit(&s_phone.avrc_ct_connected, param->conn_stat.connected, memory_order_release);
        if (param->conn_stat.connected) phone_query_capabilities_if_selected();
        break;
    case ESP_AVRC_CT_GET_RN_CAPABILITIES_RSP_EVT:
        if (atomic_load_explicit(&s_phone.terminal, memory_order_acquire)) break;
        if (!atomic_load_explicit(&s_phone.avrc_ct_connected, memory_order_acquire)) break;
        if (esp_avrc_rn_evt_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_TEST, &param->get_rn_caps_rsp.evt_set, ESP_AVRC_RN_PLAY_STATUS_CHANGE)) {
            atomic_store_explicit(&s_phone.ct_play_status_supported, true, memory_order_release);
            register_remote_notification(ESP_AVRC_RN_PLAY_STATUS_CHANGE);
        }
        if (esp_avrc_rn_evt_bit_mask_operation(ESP_AVRC_BIT_MASK_OP_TEST, &param->get_rn_caps_rsp.evt_set, ESP_AVRC_RN_TRACK_CHANGE)) {
            atomic_store_explicit(&s_phone.ct_track_supported, true, memory_order_release);
            register_remote_notification(ESP_AVRC_RN_TRACK_CHANGE);
        }
        break;
    case ESP_AVRC_CT_CHANGE_NOTIFY_EVT:
        if (atomic_load_explicit(&s_phone.terminal, memory_order_acquire)) break;
        if (param->change_ntf.event_id == ESP_AVRC_RN_PLAY_STATUS_CHANGE && atomic_load_explicit(&s_phone.ct_play_status_supported, memory_order_acquire)) register_remote_notification(param->change_ntf.event_id);
        else if (param->change_ntf.event_id == ESP_AVRC_RN_TRACK_CHANGE && atomic_load_explicit(&s_phone.ct_track_supported, memory_order_acquire)) register_remote_notification(param->change_ntf.event_id);
        break;
    default:
        break;
    }
}

void phone_avrc_tg_callback(esp_avrc_tg_cb_event_t event, esp_avrc_tg_cb_param_t *param)
{
    switch (event) {
    case ESP_AVRC_TG_PROF_STATE_EVT:
        if (s_phone.profile_events != NULL) {
            if (param->avrc_tg_init_stat.state == ESP_AVRC_INIT_SUCCESS) xEventGroupSetBits(s_phone.profile_events, PROFILE_TG_INIT);
            else if (param->avrc_tg_init_stat.state == ESP_AVRC_DEINIT_SUCCESS) xEventGroupSetBits(s_phone.profile_events, PROFILE_TG_DEINIT);
        }
        break;
    case ESP_AVRC_TG_CONNECTION_STATE_EVT: {
        if (atomic_load_explicit(&s_phone.terminal, memory_order_acquire)) break;
        portENTER_CRITICAL(&s_phone.peer_lock);
        bool was_tg_bound = s_phone.tg_peer_pending &&
                            memcmp(s_phone.tg_peer, param->conn_stat.remote_bda, ESP_BD_ADDR_LEN) == 0;
        bool was_tg_connected = atomic_load_explicit(&s_phone.avrc_tg_connected, memory_order_relaxed);
        if (param->conn_stat.connected) {
            if (atomic_load_explicit(&s_phone.a2dp_connected, memory_order_acquire) &&
                memcmp(s_phone.peer, param->conn_stat.remote_bda, ESP_BD_ADDR_LEN) != 0) {
                uint8_t selected_peer[ESP_BD_ADDR_LEN];
                memcpy(selected_peer, s_phone.peer, ESP_BD_ADDR_LEN);
                s_phone.tg_peer_pending = false;
                atomic_store_explicit(&s_phone.avrc_tg_connected, false, memory_order_release);
                atomic_fetch_add_explicit(&s_phone.media_peer_epoch, 1u, memory_order_release);
                portEXIT_CRITICAL(&s_phone.peer_lock);
                ESP_LOGW(TAG, "Split-role AVRCP TG peer observed; resetting the selected A2DP session");
                (void)esp_a2d_sink_disconnect(selected_peer);
                break;
            }
            memcpy(s_phone.tg_peer, param->conn_stat.remote_bda, ESP_BD_ADDR_LEN);
            s_phone.tg_peer_pending = true;
        } else if (phone_avrc_role_matches_locked(param->conn_stat.remote_bda, false)) {
            s_phone.tg_peer_pending = false;
        }
        bool selected = atomic_load_explicit(&s_phone.a2dp_connected, memory_order_acquire) &&
                        memcmp(s_phone.peer, param->conn_stat.remote_bda, ESP_BD_ADDR_LEN) == 0;
        if (selected) atomic_store_explicit(&s_phone.avrc_tg_connected, param->conn_stat.connected, memory_order_release);
        if (was_tg_bound != s_phone.tg_peer_pending ||
            (selected && was_tg_connected != param->conn_stat.connected))
            atomic_fetch_add_explicit(&s_phone.media_peer_epoch, 1u, memory_order_release);
        portEXIT_CRITICAL(&s_phone.peer_lock);
        if (selected && !param->conn_stat.connected) {
            portENTER_CRITICAL(&s_phone.volume_lock);
            s_phone.volume.registration++;
            s_phone.volume.rn = PHONE_VOLUME_RN_NONE;
            s_phone.volume.rn_changed = false;
            portEXIT_CRITICAL(&s_phone.volume_lock);
        }
        break;
    }
    case ESP_AVRC_TG_SET_ABSOLUTE_VOLUME_CMD_EVT:
        if (atomic_load_explicit(&s_phone.terminal, memory_order_acquire)) break;
        if (atomic_load_explicit(&s_phone.avrc_tg_connected, memory_order_acquire) &&
            param->set_abs_vol.volume <= 127u) {
            portENTER_CRITICAL(&s_phone.peer_lock);
            bool selected = atomic_load_explicit(&s_phone.a2dp_connected, memory_order_relaxed) &&
                            s_phone.tg_peer_pending &&
                            memcmp(s_phone.peer, s_phone.tg_peer, ESP_BD_ADDR_LEN) == 0;
            portEXIT_CRITICAL(&s_phone.peer_lock);
            if (selected) phone_apply_remote_volume(PHONE_VOLUME_MEDIA, param->set_abs_vol.volume);
        }
        break;
    case ESP_AVRC_TG_REGISTER_NOTIFICATION_EVT:
        if (!atomic_load_explicit(&s_phone.terminal, memory_order_acquire) &&
            param->reg_ntf.event_id == ESP_AVRC_RN_VOLUME_CHANGE &&
            atomic_load_explicit(&s_phone.avrc_tg_connected, memory_order_acquire)) {
            portENTER_CRITICAL(&s_phone.peer_lock);
            bool selected = atomic_load_explicit(&s_phone.a2dp_connected, memory_order_relaxed) &&
                            s_phone.tg_peer_pending &&
                            memcmp(s_phone.peer, s_phone.tg_peer, ESP_BD_ADDR_LEN) == 0;
            portEXIT_CRITICAL(&s_phone.peer_lock);
            if (selected) {
                portENTER_CRITICAL(&s_phone.volume_lock);
                phone_volume_register(&s_phone.volume);
                portEXIT_CRITICAL(&s_phone.volume_lock);
                phone_wake_volume_worker();
            }
        }
        break;
    default:
        break;
    }
}

static bool media_command_allowed_now(void)
{
    phone_audio_call_phase_t phase;
    portENTER_CRITICAL(&s_phone.call_state_lock);
    phase = s_phone.call_state.phase;
    bool sco_active = atomic_load_explicit(&s_phone.sco_active, memory_order_relaxed);
    portEXIT_CRITICAL(&s_phone.call_state_lock);
    return phase == PHONE_AUDIO_CALL_PHASE_IDLE && !sco_active;
}

static esp_err_t send_media_command(esp_avrc_pt_cmd_t command)
{
    if (s_phone.lifecycle_mutex == NULL ||
        xSemaphoreTake(s_phone.lifecycle_mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    uint8_t peer[ESP_BD_ADDR_LEN];
    esp_err_t ret = ESP_OK;
    if (atomic_load_explicit(&s_phone.terminal, memory_order_acquire) ||
        !atomic_load_explicit(&s_phone.avrc_ct_connected, memory_order_acquire) ||
        !phone_selected_peer_copy(peer)) {
        ret = ESP_ERR_INVALID_STATE;
        goto done;
    }
    (void)xSemaphoreTake(s_phone.command_response, 0);
    uint8_t pressed_transaction;
    uint8_t released_transaction;
    if (!allocate_command_label(&pressed_transaction)) {
        ret = ESP_ERR_NO_MEM;
        goto done;
    }
    if (!allocate_command_label(&released_transaction)) {
        release_command_label(pressed_transaction);
        ret = ESP_ERR_NO_MEM;
        goto done;
    }
    atomic_store_explicit(&s_phone.expected_command_label, released_transaction, memory_order_release);
    if (!media_command_allowed_now()) {
        release_command_label(pressed_transaction);
        release_command_label(released_transaction);
        atomic_store_explicit(&s_phone.expected_command_label, UINT8_MAX, memory_order_release);
        ret = ESP_ERR_INVALID_STATE;
        goto done;
    }
    ret = esp_avrc_ct_send_passthrough_cmd(pressed_transaction, command,
                                            ESP_AVRC_PT_CMD_STATE_PRESSED);
    if (ret != ESP_OK) {
        release_command_label(pressed_transaction);
        release_command_label(released_transaction);
        ret = ESP_ERR_INVALID_STATE;
    } else {
        vTaskDelay(pdMS_TO_TICKS(50));
        esp_err_t release_result = esp_avrc_ct_send_passthrough_cmd(
            released_transaction, command, ESP_AVRC_PT_CMD_STATE_RELEASED);
        if (release_result != ESP_OK) {
            release_command_label(released_transaction);
            ESP_LOGW(TAG, "AVRCP passthrough release send failed: %s",
                     esp_err_to_name(release_result));
            ret = release_result;
        } else if (xSemaphoreTake(s_phone.command_response,
                                  pdMS_TO_TICKS(COMMAND_RESPONSE_WAIT_MS)) != pdTRUE) {
            atomic_store_explicit(&s_phone.expected_command_label, UINT8_MAX,
                                  memory_order_release);
            ret = ESP_ERR_TIMEOUT;
        } else if (atomic_load_explicit(&s_phone.command_response_code,
                                       memory_order_acquire) != ESP_AVRC_RSP_ACCEPT) {
            ret = ESP_FAIL;
        } else {
            ret = ESP_OK;
        }
    }
    atomic_store_explicit(&s_phone.expected_command_label, UINT8_MAX, memory_order_release);
done:
    xSemaphoreGive(s_phone.lifecycle_mutex);
    return ret;
}

esp_err_t phone_audio_play(void)
{
    return send_media_command(ESP_AVRC_PT_CMD_PLAY);
}

esp_err_t phone_audio_pause(void)
{
    return send_media_command(ESP_AVRC_PT_CMD_PAUSE);
}

esp_err_t phone_audio_next(void)
{
    return send_media_command(ESP_AVRC_PT_CMD_FORWARD);
}

esp_err_t phone_audio_previous(void)
{
    return send_media_command(ESP_AVRC_PT_CMD_BACKWARD);
}
