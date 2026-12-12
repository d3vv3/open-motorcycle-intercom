#pragma once

#include "phone_audio.h"
#include "phone_audio_volume.h"

#include <stdatomic.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "freertos/timers.h"
#include "audio.h"
#include "esp_a2dp_api.h"
#include "esp_avrc_api.h"
#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_gap_bt_api.h"
#include "esp_hf_client_api.h"
#include "esp_log.h"
#include "esp_timer.h"

#define TAG "phone_audio"

#define PROFILE_WAIT_MS 5000
#define PAIRING_WINDOW_MS 120000
#define CONTROL_QUEUE_LENGTH 8
#define CONTROL_POLL_MS 100
#define HFP_TEARDOWN_RETRY_MS 1000
#define SCO_INTERVAL_US 7500
#define SCO_PENDING_TIMEOUT_US 30000
#define CONTROL_RETRY_LIMIT 80
#define ROUTE_FAILURE_LOG_MS 1000
#define TIMER_COMMAND_WAIT_MS 100
#define COMMAND_RESPONSE_WAIT_MS 2000
#define MAX_CLASSIC_BONDS 16
#define MAX_PENDING_SBC_CONFIGS 4
#define PROFILE_CT_INIT BIT0
#define PROFILE_TG_INIT BIT1
#define PROFILE_A2DP_INIT BIT2
#define PROFILE_CT_DEINIT BIT3
#define PROFILE_TG_DEINIT BIT4
#define PROFILE_A2DP_DEINIT BIT5
#define PROFILE_HF_INIT BIT6
#define PROFILE_HF_DEINIT BIT7

/* These labels are never used for another command while the corresponding
 * notification registration is alive. Passthrough commands use 3..15. A
 * timed-out label stays quarantined until its response or CT disconnect; the
 * bounded 13-label pool therefore fails closed instead of aliasing a stale
 * response to a newer command. */
#define AVRCP_LABEL_CAPABILITIES 0
#define AVRCP_LABEL_PLAY_STATUS 1
#define AVRCP_LABEL_TRACK 2
#define AVRCP_LABEL_COMMAND_FIRST 3
#define AVRCP_LABEL_COUNT 16

typedef enum {
    CONTROL_CONFIGURE,
    CONTROL_ACTIVE,
    CONTROL_CALL_CONFIGURE,
    CONTROL_CALL_ACTIVE,
} control_kind_t;

typedef struct {
    control_kind_t kind;
    uint32_t rate;
    uint8_t channels;
    bool active;
    uint32_t generation;
} control_intent_t;

typedef struct {
    uint32_t generation;
    bool configured;
    bool active;
    bool call_active;
    uint32_t rate;
    uint8_t channels;
    uint32_t call_rate;
    bool force_reconfigure;
} desired_snapshot_t;

typedef struct {
    bool valid;
    uint8_t bda[ESP_BD_ADDR_LEN];
    uint32_t rate;
    uint8_t channels;
} pending_sbc_config_t;

typedef struct {
    atomic_bool initialized;
    atomic_bool terminal;
    atomic_bool a2dp_connected;
    atomic_bool media_streaming;
    int64_t media_transition_ms;
    atomic_bool a2dp_audio_active;
    atomic_bool hf_slc_connected;
    atomic_bool sco_active;
    atomic_bool desired_call_active;
    atomic_uint call_sample_rate;
    atomic_uint pcm_drops;
    atomic_uint silence_padding;
    atomic_uint hfp_incoming_frames;
    atomic_uint hfp_incoming_drops;
    atomic_uint hfp_outgoing_callbacks;
    atomic_uint hfp_padded_samples;
    atomic_uint hfp_ready_notifications;
    atomic_uint hfp_pending_timeouts;
    atomic_uint expected_sco_samples;
    atomic_bool outgoing_ready_pending;
    atomic_llong outgoing_ready_pending_since_us;
    atomic_llong next_sco_ready_us;
    atomic_bool avrc_ct_connected;
    atomic_bool avrc_tg_connected;
    atomic_bool ct_play_status_supported;
    atomic_bool ct_track_supported;
    atomic_bool discoverable;
    /* Application switch: Bluetooth off is non-connectable and refuses links. */
    atomic_bool bluetooth_disabled;
    /* Peer dropped by phone_audio_set_enabled(false); lifecycle mutex owns the bytes. */
    atomic_bool reconnect_peer_valid;
    uint8_t reconnect_peer[ESP_BD_ADDR_LEN];
    atomic_bool bluetooth_live;
    atomic_bool desired_configured;
    atomic_bool desired_active;
    atomic_bool force_reconfigure;
    atomic_bool first_pcm_logged;
    atomic_bool inactive_pcm_logged;
    atomic_uint desired_generation;
    atomic_uint sample_rate;
    atomic_uchar channels;
    atomic_uchar pcm_channels;
    atomic_uchar command_transaction;
    atomic_ushort command_labels_in_use;
    SemaphoreHandle_t lifecycle_mutex;
    StaticSemaphore_t lifecycle_mutex_storage;
    uint8_t peer[ESP_BD_ADDR_LEN];
    uint8_t ct_peer[ESP_BD_ADDR_LEN];
    uint8_t tg_peer[ESP_BD_ADDR_LEN];
    uint8_t hf_peer[ESP_BD_ADDR_LEN];
    bool hf_peer_pending;
    bool hf_peer_bound;
    bool hf_teardown_requested;
    uint32_t hf_connect_epoch;
    TickType_t hf_teardown_next_tick;
    /* A2DP bumps both; TG/HFP bump only their role so unrelated replies remain valid. */
    atomic_uint media_peer_epoch;
    atomic_uint call_peer_epoch;
    pending_sbc_config_t pending_sbc[MAX_PENDING_SBC_CONFIGS];
    bool ct_peer_pending;
    bool tg_peer_pending;
    portMUX_TYPE peer_lock;
    EventGroupHandle_t profile_events;
    StaticEventGroup_t profile_event_storage;
    QueueHandle_t control_queue;
    StaticQueue_t control_queue_storage;
    uint8_t control_queue_data[CONTROL_QUEUE_LENGTH * sizeof(control_intent_t)];
    TaskHandle_t control_task;
    StaticTask_t control_task_storage;
    StackType_t control_task_stack[3072 / sizeof(StackType_t)];
    SemaphoreHandle_t control_done;
    StaticSemaphore_t control_done_storage;
    SemaphoreHandle_t command_response;
    StaticSemaphore_t command_response_storage;
    atomic_uchar expected_command_label;
    atomic_uchar command_response_code;
    phone_audio_call_state_t call_state;
    phone_audio_call_indicators_t call_indicators;
    portMUX_TYPE call_state_lock;
    phone_audio_call_state_cb_t call_state_callback;
    void *call_state_context;
    atomic_uint pairing_deadline_tick;
    /* Bonds created by a fresh pairing this boot; reconnects never bump it. */
    atomic_uint new_bonds;
    /* GAP-callback-only: the peer whose pairing request we accepted. */
    uint8_t pairing_peer[ESP_BD_ADDR_LEN];
    bool pairing_peer_pending;
    TimerHandle_t pairing_timer;
    StaticTimer_t pairing_timer_storage;
    bool controller_ready;
    bool bluedroid_ready;
    bool avrc_ct_ready;
    bool avrc_tg_ready;
    bool a2dp_ready;
    bool hf_ready;
    bool controller_enabled;
    bool bluedroid_enabled;
    bool applied_configured;
    bool applied_active;
    uint32_t applied_rate;
    uint8_t applied_channels;
    uint32_t applied_generation;
    bool applied_call_configured;
    bool applied_call_playback_active;
    bool applied_mic_active;
    uint32_t applied_call_rate;
    portMUX_TYPE desired_lock;
    portMUX_TYPE volume_lock;
    phone_volume_policy_t volume;
    uint32_t applied_volume_revision;
    atomic_bool shutdown_success;
    TickType_t route_failure_log_tick;
    bool route_failure_logged;
    _Alignas(4) int16_t a2dp_pcm_scratch[AUDIO_BLUETOOTH_PLAYBACK_MAX_FRAMES * 2u];
    _Alignas(4) int16_t hfp_pcm_incoming_scratch[320];
    _Alignas(4) int16_t hfp_pcm_outgoing_scratch[320];
} phone_audio_context_t;


extern phone_audio_context_t s_phone;

void phone_a2dp_data_callback(const uint8_t *data, uint32_t len);
void phone_a2dp_callback(esp_a2d_cb_event_t event, esp_a2d_cb_param_t *param);
bool phone_peer_is_selected(const uint8_t *bda);
bool phone_selected_peer_copy(uint8_t *bda);
bool phone_avrc_role_matches_locked(const uint8_t *bda, bool ct);
bool phone_volume_peer_snapshot(phone_volume_profile_t profile, uint8_t *peer, uint32_t *epoch);
bool phone_bluetooth_enabled(void);
void phone_wake_volume_worker(void);
void phone_volume_profile_refresh(void);
void phone_volume_session_reset(void);
void phone_volume_session_invalidate(void);
void phone_apply_remote_volume(phone_volume_profile_t profile, uint8_t wire);
void phone_queue_control(control_intent_t intent);
void phone_query_capabilities_if_selected(void);
void phone_avrc_ct_callback(esp_avrc_ct_cb_event_t event, esp_avrc_ct_cb_param_t *param);
void phone_avrc_tg_callback(esp_avrc_tg_cb_event_t event, esp_avrc_tg_cb_param_t *param);
esp_err_t phone_set_discoverable_internal(bool discoverable);
void phone_pairing_timer_callback(TimerHandle_t timer);
void phone_gap_callback(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param);
void phone_reset_call_indicators(bool slc_connected);
void phone_reset_sco_pacing(void);
void phone_hfp_pcm_incoming(const uint8_t *data, uint32_t len);
uint32_t phone_hfp_pcm_outgoing(uint8_t *data, uint32_t len);
void phone_request_call_route(bool active, uint32_t rate);
void phone_hfp_callback(esp_hf_client_cb_event_t event, esp_hf_client_cb_param_t *param);
