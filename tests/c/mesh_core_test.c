#include "components/mesh/mesh_core.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static void test_ids_and_bitmaps(void)
{
    assert(!mesh_core_node_id_valid(0));
    assert(mesh_core_node_id_valid(1));
    assert(mesh_core_node_id_valid(8));
    assert(!mesh_core_node_id_valid(9));
    assert(mesh_core_node_bit(1) == 0x01);
    assert(mesh_core_node_bit(8) == 0x80);
    assert(mesh_core_node_bit(9) == 0);
    assert(mesh_core_bitmap_contains(0x81, 1));
    assert(mesh_core_bitmap_contains(0x81, 8));
    assert(!mesh_core_bitmap_contains(0x81, 2));
    assert(mesh_core_first_free_node_id(0x05) == 2);
    assert(mesh_core_first_free_node_id(0xff) == 0);
}

static void test_dedupe(void)
{
    mesh_core_dedupe_t cache;
    mesh_core_dedupe_reset(&cache);
    assert(mesh_core_dedupe_accept(&cache, 1, 2, 250));
    assert(mesh_core_dedupe_contains(&cache, 1, 2, 250));
    assert(!mesh_core_dedupe_accept(&cache, 1, 2, 250));
    assert(mesh_core_dedupe_accept(&cache, 1, 2, 251));
    assert(mesh_core_dedupe_accept(&cache, 1, 2, 0));
    for (uint8_t i = 1; i <= 30; i++) {
        assert(mesh_core_dedupe_accept(&cache, 2, 3, i));
    }
    assert(!mesh_core_dedupe_contains(&cache, 1, 2, 250));
    assert(mesh_core_dedupe_contains(&cache, 1, 2, 0));
    mesh_core_dedupe_purge_node(&cache, 2);
    assert(!mesh_core_dedupe_contains(&cache, 1, 2, 0));
    assert(mesh_core_dedupe_contains(&cache, 2, 3, 1));
    mesh_core_dedupe_reset(&cache);
    assert(!mesh_core_dedupe_contains(&cache, 2, 3, 1));
}

static void test_sequences(void)
{
    mesh_core_seq8_t seq8 = {0};
    mesh_core_seq_result_t result = mesh_core_seq8_accept(&seq8, 254);
    assert(result.classification == MESH_CORE_SEQ_FIRST);
    assert(mesh_core_seq8_accept(&seq8, 255).classification == MESH_CORE_SEQ_IN_ORDER);
    assert(mesh_core_seq8_accept(&seq8, 0).classification == MESH_CORE_SEQ_IN_ORDER);
    result = mesh_core_seq8_accept(&seq8, 3);
    assert(result.classification == MESH_CORE_SEQ_GAP && result.gap == 2);
    assert(mesh_core_seq8_accept(&seq8, 3).classification == MESH_CORE_SEQ_DUPLICATE);
    assert(mesh_core_seq8_accept(&seq8, 2).classification == MESH_CORE_SEQ_OLD_RESET);
    assert(mesh_core_seq8_accept(&seq8, 3).classification == MESH_CORE_SEQ_IN_ORDER);
    mesh_core_seq8_reset(&seq8);
    assert(mesh_core_seq8_accept(&seq8, 8).classification == MESH_CORE_SEQ_FIRST);
}

static void test_election(void)
{
    const uint8_t a5[5] = {1, 2, 3, 4, 5};
    const uint8_t b5[5] = {1, 2, 3, 4, 6};
    const uint8_t a6[6] = {0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0x01};
    const uint8_t b6[6] = {0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0x00};
    assert(mesh_core_address_compare(a5, b5, sizeof(a5)) < 0);
    assert(mesh_core_address_compare(b5, a5, sizeof(a5)) > 0);
    assert(mesh_core_address_compare(a5, a5, sizeof(a5)) == 0);
    assert(mesh_core_address_compare(a6, b6, sizeof(a6)) > 0);
}

static void test_frame_boundary_recovery(void)
{
    const int64_t expected = 1000000;
    const int64_t frame_us = 20000;

    assert(mesh_core_recover_frame_boundary(expected, expected - 100, frame_us) == expected);
    assert(mesh_core_recover_frame_boundary(expected, expected + 2100, frame_us) == expected);
    assert(mesh_core_recover_frame_boundary(expected, expected + 10000, frame_us) == expected);
    assert(mesh_core_recover_frame_boundary(expected, expected + 20000, frame_us) ==
           expected + frame_us);
    assert(mesh_core_recover_frame_boundary(expected, expected + 25000, frame_us) ==
           expected + frame_us);
    assert(mesh_core_recover_frame_boundary(expected, expected + 65000, frame_us) ==
           expected + 3 * frame_us);
}

static void test_speaker_selection(void)
{
    uint8_t previous[2] = {0, 0};
    uint8_t selected[2] = {0, 0};
    int64_t since[MESH_MAX_NODES + 1] = {0};

    /* No activity selects nobody. */
    assert(mesh_core_select_speakers(previous, 2, since, selected) == 0);
    assert(selected[0] == 0 && selected[1] == 0);

    /* Earliest talk spurt wins the free slots, not the lowest node id. */
    since[7] = 100;
    since[2] = 200;
    since[5] = 300;
    assert(mesh_core_select_speakers(previous, 2, since, selected) == 2);
    assert(selected[0] == 7 && selected[1] == 2);

    /* Granted speakers keep their slot while active, newcomers wait. */
    previous[0] = 7;
    previous[1] = 2;
    since[1] = 50;
    assert(mesh_core_select_speakers(previous, 2, since, selected) == 2);
    assert(selected[0] == 7 && selected[1] == 2);

    /* A grant frees only when its holder goes silent. */
    since[2] = 0;
    assert(mesh_core_select_speakers(previous, 2, since, selected) == 2);
    assert(selected[0] == 7 && selected[1] == 1);

    /* Tie on start time falls back to the lower node id. */
    memset(since, 0, sizeof(since));
    previous[0] = 0;
    previous[1] = 0;
    since[6] = 400;
    since[3] = 400;
    assert(mesh_core_select_speakers(previous, 2, since, selected) == 2);
    assert(selected[0] == 3 && selected[1] == 6);

    /* Invalid previous ids and duplicate entries are ignored. */
    previous[0] = 9;
    previous[1] = 6;
    assert(mesh_core_select_speakers(previous, 2, since, selected) == 2);
    assert(selected[0] == 6 && selected[1] == 3);

    /* Degenerate arguments select nobody. */
    assert(mesh_core_select_speakers(NULL, 2, since, selected) == 0);
    assert(mesh_core_select_speakers(previous, 0, since, selected) == 0);
    assert(mesh_core_select_speakers(previous, 2, NULL, selected) == 0);
}

/* Firmware airtime model constants (mesh_protocol.c): 129 us ramp,
 * 4 us/byte at 2 Mbps, 11 bytes on-air overhead, 100 us TX margin. */
#define TEST_RAMP_US 129u
#define TEST_US_PER_BYTE 4u
#define TEST_OVERHEAD_BYTES 11u
#define TEST_MARGIN_US 100u

int main(void)
{
    test_ids_and_bitmaps();
    test_dedupe();
    test_sequences();
    test_election();
    test_frame_boundary_recovery();
    test_speaker_selection();
    puts("mesh_core tests passed");
    return 0;
}
