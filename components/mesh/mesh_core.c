#include "mesh_core.h"

#include <string.h>

bool mesh_core_node_id_valid(uint8_t node_id)
{
    return node_id > 0 && node_id <= MESH_MAX_NODES;
}

uint8_t mesh_core_node_bit(uint8_t node_id)
{
    return mesh_core_node_id_valid(node_id) ? (uint8_t)(1U << (node_id - 1U)) : 0;
}

bool mesh_core_bitmap_contains(uint8_t bitmap, uint8_t node_id)
{
    uint8_t bit = mesh_core_node_bit(node_id);
    return bit != 0 && (bitmap & bit) != 0;
}

uint8_t mesh_core_first_free_node_id(uint8_t occupied_bitmap)
{
    for (uint8_t node_id = 1; node_id <= MESH_MAX_NODES; node_id++) {
        if (!mesh_core_bitmap_contains(occupied_bitmap, node_id)) {
            return node_id;
        }
    }
    return 0;
}

void mesh_core_dedupe_reset(mesh_core_dedupe_t *cache)
{
    if (cache != NULL) {
        memset(cache, 0, sizeof(*cache));
    }
}

bool mesh_core_dedupe_contains(const mesh_core_dedupe_t *cache, uint8_t type, uint8_t src_id,
                               uint8_t seq)
{
    if (cache == NULL) {
        return false;
    }
    for (size_t i = 0; i < MESH_CORE_DEDUPE_CAPACITY; i++) {
        const mesh_core_packet_key_t *entry = &cache->entries[i];
        if (entry->valid && entry->type == type && entry->src_id == src_id && entry->seq == seq) {
            return true;
        }
    }
    return false;
}

bool mesh_core_dedupe_accept(mesh_core_dedupe_t *cache, uint8_t type, uint8_t src_id, uint8_t seq)
{
    if (cache == NULL || mesh_core_dedupe_contains(cache, type, src_id, seq)) {
        return false;
    }
    cache->entries[cache->next] = (mesh_core_packet_key_t){
        .type = type,
        .src_id = src_id,
        .seq = seq,
        .valid = true,
    };
    cache->next = (uint8_t)((cache->next + 1U) % MESH_CORE_DEDUPE_CAPACITY);
    return true;
}

void mesh_core_dedupe_purge_node(mesh_core_dedupe_t *cache, uint8_t node_id)
{
    if (cache == NULL) {
        return;
    }
    for (size_t i = 0; i < MESH_CORE_DEDUPE_CAPACITY; i++) {
        if (cache->entries[i].valid && cache->entries[i].src_id == node_id) {
            cache->entries[i].valid = false;
        }
    }
}

void mesh_core_seq8_reset(mesh_core_seq8_t *state)
{
    if (state != NULL) {
        *state = (mesh_core_seq8_t){0};
    }
}

mesh_core_seq_result_t mesh_core_seq8_accept(mesh_core_seq8_t *state, uint8_t seq)
{
    mesh_core_seq_result_t result = {.classification = MESH_CORE_SEQ_FIRST, .gap = 0};
    if (state == NULL) {
        return result;
    }
    if (!state->initialized) {
        state->initialized = true;
        state->last = seq;
        return result;
    }

    uint8_t delta = (uint8_t)(seq - state->last);
    if (delta == 0) {
        result.classification = MESH_CORE_SEQ_DUPLICATE;
        return result;
    }
    if (delta == 1) {
        result.classification = MESH_CORE_SEQ_IN_ORDER;
    } else if (delta < 0x80U) {
        result.classification = MESH_CORE_SEQ_GAP;
        result.gap = (uint16_t)(delta - 1U);
    } else {
        result.classification = MESH_CORE_SEQ_OLD_RESET;
    }
    state->last = seq;
    return result;
}

int mesh_core_address_compare(const uint8_t *a, const uint8_t *b, size_t address_len)
{
    if (address_len == 0 || a == b) {
        return 0;
    }
    if (a == NULL) {
        return -1;
    }
    if (b == NULL) {
        return 1;
    }
    for (size_t i = 0; i < address_len; i++) {
        if (a[i] != b[i]) {
            return a[i] < b[i] ? -1 : 1;
        }
    }
    return 0;
}

int64_t mesh_core_recover_frame_boundary(int64_t expected_us, int64_t now_us, int64_t frame_us)
{
    if (frame_us <= 0 || now_us <= expected_us) {
        return expected_us;
    }
    return expected_us + ((now_us - expected_us) / frame_us) * frame_us;
}

static bool speaker_selected(const uint8_t *selected, size_t slot_count, uint8_t node_id)
{
    for (size_t i = 0; i < slot_count; i++) {
        if (selected[i] == node_id) {
            return true;
        }
    }
    return false;
}

size_t mesh_core_select_speakers(const uint8_t *previous, size_t slot_count,
                                 const int64_t *active_since_ms, uint8_t *selected)
{
    if (selected == NULL || slot_count == 0) {
        return 0;
    }
    memset(selected, 0, slot_count);
    if (previous == NULL || active_since_ms == NULL) {
        return 0;
    }

    size_t count = 0;
    for (size_t i = 0; i < slot_count && count < slot_count; i++) {
        uint8_t node_id = previous[i];
        if (mesh_core_node_id_valid(node_id) && active_since_ms[node_id] > 0 &&
            !speaker_selected(selected, slot_count, node_id)) {
            selected[count++] = node_id;
        }
    }

    while (count < slot_count) {
        uint8_t best = 0;
        int64_t best_since = 0;
        for (uint8_t node_id = 1; node_id <= MESH_MAX_NODES; node_id++) {
            int64_t since = active_since_ms[node_id];
            if (since <= 0 || speaker_selected(selected, slot_count, node_id)) {
                continue;
            }
            if (best == 0 || since < best_since) {
                best = node_id;
                best_since = since;
            }
        }
        if (best == 0) {
            break;
        }
        selected[count++] = best;
    }
    return count;
}
