#pragma once

#include <string.h>
#include "audio_bundle.h"
#include "audio_frame.h"

/* Preserve the original time of each predecessor: a bundle can straddle call resume. */
static inline bool nrf_bundle_frame(const audio_bundle_view_t *bundle, int64_t timestamp_us,
                                    unsigned age, audio_frame_t *frame)
{
    const uint8_t *data;
    size_t len;
    uint8_t active;
    switch (age) {
    case 0:
        data = bundle->current_data;
        len = bundle->current_len;
        active = AUDIO_BUNDLE_FLAG_CURRENT_ACTIVE;
        break;
    case 1:
        data = bundle->previous1_data;
        len = bundle->previous1_len;
        active = AUDIO_BUNDLE_FLAG_PREVIOUS1_ACTIVE;
        break;
    case 2:
        data = bundle->previous2_data;
        len = bundle->previous2_len;
        active = AUDIO_BUNDLE_FLAG_PREVIOUS2_ACTIVE;
        break;
    default:
        return false;
    }
    if (len == 0 || len > sizeof(frame->data)) return false;
    memcpy(frame->data, data, len);
    frame->len = (uint16_t)len;
    frame->timestamp_ms = (timestamp_us - (int64_t)age * MESH_FRAME_MS * 1000) / 1000;
    frame->active = (bundle->flags & active) != 0;
    frame->seq = (uint16_t)(bundle->current_seq - age);
    frame->has_seq = true;
    frame->hop_count = (bundle->flags & AUDIO_BUNDLE_FLAG_RELAYED) != 0;
    frame->mesh_epoch = 0;
    return true;
}
