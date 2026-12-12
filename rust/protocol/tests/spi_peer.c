#include "shared/audio_bundle.h"
#include "shared/bridge_frame.h"
#include "shared/bridge_protocol_defs.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

int main(void)
{
    uint8_t bytes[256];
    bridge_frame_view_t frame;
    const bridge_status_payload_t status = {
        .role = 2, .peer_count = 3, .node_id = 4, .version = BRIDGE_PROTOCOL_VERSION,
        .mesh_state = BRIDGE_MESH_STATE_ACTIVE, .slot_index = -1, .coordinator_id = 1,
        .marker = BRIDGE_STATUS_V2_MARKER, .audio_codec = MESH_AUDIO_V2_CODEC_LC3,
        .audio_frame_ms = MESH_FRAME_MS,
    };
    const bridge_command_ack_payload_t ack = {BRIDGE_COMMAND_AUDIO_PAUSE, 254, -1};
    assert(fread(bytes, 1, sizeof(bytes), stdin) == sizeof(bytes));
    assert(bridge_frame_decode(bytes, sizeof(bytes), 251, &frame) == BRIDGE_FRAME_OK);
    assert(frame.type == BRIDGE_PKT_STATUS && frame.payload_len == sizeof(status));
    assert(memcmp(frame.payload, &status, sizeof(status)) == 0);
    assert(fread(bytes, 1, sizeof(bytes), stdin) == sizeof(bytes));
    assert(bridge_frame_decode(bytes, sizeof(bytes), 251, &frame) == BRIDGE_FRAME_OK);
    assert(frame.type == BRIDGE_PKT_MESH_EVENT && frame.payload_len == 1 + sizeof(ack));
    assert(frame.payload[0] == BRIDGE_EVENT_COMMAND_ACK);
    assert(memcmp(frame.payload + 1, &ack, sizeof(ack)) == 0);

    uint8_t now[MESH_LC3_FRAME_BYTES] = {0x13};
    uint8_t prev[MESH_LC3_FRAME_BYTES] = {0x42};
    const audio_bundle_view_t bundle = {
        .current_data = now, .current_len = sizeof(now),
        .previous1_data = prev, .previous1_len = sizeof(prev),
        .current_seq = 0x1234, .stream_id = 4, .codec = MESH_AUDIO_V2_CODEC_LC3,
        .flags = AUDIO_BUNDLE_FLAG_CURRENT_ACTIVE | AUDIO_BUNDLE_FLAG_PREVIOUS1_PRESENT,
    };
    uint8_t payload[200];
    size_t len;
    assert(audio_bundle_encode(&bundle, payload, sizeof(payload), &len));
    size_t n = bridge_frame_encode(bytes, sizeof(bytes), 251, 255, BRIDGE_PKT_AUDIO_V2, payload, len);
    assert(n > 0 && fwrite(bytes, 1, n, stdout) == n);
}
