#include "phone_internal.h"

esp_err_t phone_set_discoverable_internal(bool discoverable)
{
    bool enabled = phone_bluetooth_enabled();
    esp_err_t ret;
    for (unsigned attempt = 0u;; ++attempt) {
        bool visible = discoverable && enabled;
        ret = esp_bt_gap_set_scan_mode(
            enabled ? ESP_BT_CONNECTABLE : ESP_BT_NON_CONNECTABLE,
            visible ? ESP_BT_GENERAL_DISCOVERABLE : ESP_BT_NON_DISCOVERABLE);
        if (ret == ESP_OK) atomic_store(&s_phone.discoverable, visible);
        bool now_enabled = phone_bluetooth_enabled();
        if (now_enabled == enabled || attempt >= 3u) break;
        enabled = now_enabled;
    }
    return ret;
}

static esp_err_t open_pairing_window_locked(void)
{
    if (!phone_bluetooth_enabled()) return ESP_ERR_INVALID_STATE;
    esp_err_t ret = phone_set_discoverable_internal(true);
    if (ret != ESP_OK) return ret;
    atomic_store_explicit(&s_phone.pairing_deadline_tick,
                          (uint32_t)(xTaskGetTickCount() + pdMS_TO_TICKS(PAIRING_WINDOW_MS)),
                          memory_order_release);
    if (xTimerReset(s_phone.pairing_timer, pdMS_TO_TICKS(TIMER_COMMAND_WAIT_MS)) != pdPASS) {
        (void)phone_set_discoverable_internal(false);
        return ESP_FAIL;
    }
    return ESP_OK;
}

void phone_pairing_timer_callback(TimerHandle_t timer)
{
    (void)timer;
    if (atomic_load_explicit(&s_phone.initialized, memory_order_acquire) &&
        atomic_load_explicit(&s_phone.bluetooth_live, memory_order_acquire) &&
        !atomic_load_explicit(&s_phone.terminal, memory_order_acquire)) {
        TickType_t now = xTaskGetTickCount();
        TickType_t deadline = (TickType_t)atomic_load_explicit(
            &s_phone.pairing_deadline_tick, memory_order_acquire);
        if ((int32_t)(now - deadline) < 0) {
            if (xTimerChangePeriod(s_phone.pairing_timer, deadline - now, 0) != pdPASS) {
                ESP_LOGW(TAG, "Pairing window timer refresh failed");
            }
            return;
        }
        esp_err_t ret = phone_set_discoverable_internal(false);
        if (ret != ESP_OK) {
            ESP_LOGW(TAG, "Pairing window close failed: %s", esp_err_to_name(ret));
        }
    }
}

static bool pairing_allowed(const uint8_t *bda)
{
    return atomic_load_explicit(&s_phone.initialized, memory_order_acquire) &&
           phone_bluetooth_enabled() &&
           (atomic_load_explicit(&s_phone.discoverable, memory_order_acquire) ||
            phone_peer_is_selected(bda));
}

/* Pairing bookkeeping runs only on the Bluedroid GAP callback task. */
static void note_pairing_request(const uint8_t *bda, bool allowed)
{
    s_phone.pairing_peer_pending = allowed;
    if (allowed) memcpy(s_phone.pairing_peer, bda, ESP_BD_ADDR_LEN);
}

void phone_gap_callback(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param)
{
    switch (event) {
    case ESP_BT_GAP_CFM_REQ_EVT: {
        bool allowed = pairing_allowed(param->cfm_req.bda);
        note_pairing_request(param->cfm_req.bda, allowed);
        (void)esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, allowed);
        break;
    }
    case ESP_BT_GAP_PIN_REQ_EVT: {
        esp_bt_pin_code_t pin = {'0', '0', '0', '0'};
        bool allowed = !param->pin_req.min_16_digit && pairing_allowed(param->pin_req.bda);
        note_pairing_request(param->pin_req.bda, allowed);
        (void)esp_bt_gap_pin_reply(param->pin_req.bda, allowed, allowed ? 4 : 0, pin);
        break;
    }
    case ESP_BT_GAP_AUTH_CMPL_EVT: {
        bool success = param->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS;
        /* Bluedroid reports a successful AUTH_CMPL only when a new link key was
         * generated and stored; a bonded phone reconnecting with its stored key
         * gets no AUTH_CMPL. With IO cap NONE, just-works SSP is auto-accepted
         * inside Bluedroid without a CFM/PIN request, so a success while the
         * pairing window is open also counts as a new bond. */
        bool requested = s_phone.pairing_peer_pending &&
            memcmp(s_phone.pairing_peer, param->auth_cmpl.bda, ESP_BD_ADDR_LEN) == 0;
        if (requested) s_phone.pairing_peer_pending = false;
        bool window_open = atomic_load_explicit(&s_phone.discoverable, memory_order_acquire);
        bool fresh = success && (requested || window_open);
        if (fresh) atomic_fetch_add_explicit(&s_phone.new_bonds, 1u, memory_order_release);
        ESP_LOGI(TAG, "Bluetooth authentication %s%s", success ? "succeeded" : "failed",
                 fresh ? " (new bond)" : "");
        break;
    }
    default:
        break;
    }
}

esp_err_t phone_audio_set_discoverable(bool discoverable)
{
    if (s_phone.lifecycle_mutex == NULL ||
        xSemaphoreTake(s_phone.lifecycle_mutex, portMAX_DELAY) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }
    if (!atomic_load_explicit(&s_phone.initialized, memory_order_acquire) ||
        atomic_load_explicit(&s_phone.terminal, memory_order_acquire) ||
        s_phone.pairing_timer == NULL || (discoverable && !phone_bluetooth_enabled())) {
        xSemaphoreGive(s_phone.lifecycle_mutex);
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t ret = phone_set_discoverable_internal(discoverable);
    if (ret == ESP_OK) {
        if (discoverable) {
            atomic_store_explicit(&s_phone.pairing_deadline_tick,
                                  (uint32_t)(xTaskGetTickCount() +
                                             pdMS_TO_TICKS(PAIRING_WINDOW_MS)),
                                  memory_order_release);
        }
        BaseType_t timer_result = discoverable
                                      ? xTimerReset(s_phone.pairing_timer, pdMS_TO_TICKS(TIMER_COMMAND_WAIT_MS))
                                      : xTimerStop(s_phone.pairing_timer, pdMS_TO_TICKS(TIMER_COMMAND_WAIT_MS));
        if (timer_result != pdPASS) {
            if (discoverable) (void)phone_set_discoverable_internal(false);
            ret = ESP_FAIL;
        }
    }
    xSemaphoreGive(s_phone.lifecycle_mutex);
    return ret;
}
