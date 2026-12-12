#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint8_t data[64];     /**< Encoded data (LC3: 48 bytes; sized to MESH_MAX_ENCODED_FRAME_BYTES) */
    uint16_t len;         /**< Actual length of encoded data */
    int64_t timestamp_ms; /**< Capture timestamp */
    bool active;          /**< Sender VOX active (speech) vs intentional silence/comfort frame */
    uint16_t seq;         /**< End-to-end frame sequence (valid only when has_seq) */
    bool has_seq;         /**< Transport supplied a per-frame sequence number */
    uint8_t hop_count;    /**< Validated receive path: 0 direct, 1 relayed (default 0) */
    uint32_t mesh_epoch;  /**< Local TX metadata only; not part of the radio packet. */
} audio_frame_t;
