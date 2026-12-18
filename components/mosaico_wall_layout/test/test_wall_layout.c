/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <math.h>
#include <string.h>

#include "unity.h"
#include "wall_layout.h"
#include "wall_layout_priv.h"
#include "wall_layout_rssi.h"
#include "wall_layout_swipe.h"
#include "wall_layout_yaw.h"
#include "wall_side.h"
#include "wall_state.h"
#include "wall_zero_check.h"

static wall_layout_screen_t make_screen(uint64_t id, uint8_t up, uint8_t contacts, uint8_t bottom,
                                        int16_t top_k, uint32_t now_ms)
{
    wall_layout_screen_t s = {
        .id = id, .heard_ms = now_ms, .up = up, .still = true, .bottom = bottom,
        .bottom_ly = bottom == WALL_LAYOUT_BOTTOM_F ? 1040 : WALL_LAYOUT_LY_NONE,
        .top_k = top_k, .rx_k = 0, .lx_k = 0, .contacts = contacts, .mag_status = WALL_LAYOUT_MAG_READY,
        .yaw_deg = WALL_LAYOUT_YAW_UNKNOWN,
    };
    return s;
}

TEST_CASE("wall_side debounces contact, holds committed drops, and clears onset on gap", "[mosaico_wall_layout]")
{
    wall_side_t side;
    wall_side_init(&side);
    TEST_ASSERT_EQUAL_UINT8(0, wall_side_process(&side, 1250, 0, 100));
    TEST_ASSERT_EQUAL_UINT8(1U << 1, wall_side_process(&side, 1250, 0, 200));
    TEST_ASSERT_EQUAL_UINT32(100, wall_side_onset_ms(&side, 1U << 1));

    wall_side_set_committed(&side, 1U << 1);
    for (uint32_t t = 250; t <= 1000; t += 50) {
        TEST_ASSERT_EQUAL_UINT8(1U << 1, wall_side_process(&side, 0, 0, t));
    }
    TEST_ASSERT_EQUAL_UINT8(0, wall_side_process(&side, 0, 0, 1050));

    TEST_ASSERT_EQUAL_UINT8(0, wall_side_process(&side, 1250, 0, 2000));
    TEST_ASSERT_EQUAL_UINT8(1U << 1, wall_side_process(&side, 1250, 0, 2100));
    TEST_ASSERT_EQUAL_UINT32(0, wall_side_onset_ms(&side, 1U << 1));
}

TEST_CASE("wall_state calibrates 0/180 zero cancellation and rejects Z gradient", "[mosaico_wall_layout]")
{
    wall_state_t st;
    wall_state_init(&st);
    const int16_t v0[WALL_STATE_AXES] = { 120, 240, 50, -80, 1250, 40 };
    const int16_t v180[WALL_STATE_AXES] = { 80, 160, 60, -120, 1250, 50 };
    wall_state_zero_request_yaw(&st, 100, 1, 0);
    for (uint32_t t = 100; t <= 600; t += 50) wall_state_sample(&st, v0, WALL_LAYOUT_UP_FLAT, 0, true, t);
    TEST_ASSERT_EQUAL(WALL_STATE_ZERO_DONE, wall_state_zero_poll(&st));
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 240.0f, st.zero);

    wall_state_zero_request_yaw(&st, 700, 1, 180);
    for (uint32_t t = 700; t <= 1200; t += 50) wall_state_sample(&st, v180, WALL_LAYOUT_UP_FLAT, 0, true, t);
    TEST_ASSERT_EQUAL(WALL_STATE_ZERO_DONE, wall_state_zero_poll(&st));
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 200.0f, st.zero);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, 100.0f, st.zero_rx);
    TEST_ASSERT_FLOAT_WITHIN(1.0f, -100.0f, st.zero_lx);

    /* Large Z change between 0 and 180 indicates local iron gradient -> reject. */
    const int16_t v_bad[WALL_STATE_AXES] = { 80, 160, 400, -120, 1250, 50 };
    wall_state_zero_request_yaw(&st, 2000, 1, 0);
    for (uint32_t t = 2000; t <= 2500; t += 50) wall_state_sample(&st, v0, WALL_LAYOUT_UP_FLAT, 0, true, t);
    TEST_ASSERT_EQUAL(WALL_STATE_ZERO_DONE, wall_state_zero_poll(&st));
    wall_state_zero_request_yaw(&st, 2600, 1, 180);
    for (uint32_t t = 2600; t <= 3100; t += 50) wall_state_sample(&st, v_bad, WALL_LAYOUT_UP_FLAT, 0, true, t);
    TEST_ASSERT_EQUAL(WALL_STATE_ZERO_FAILED, wall_state_zero_poll(&st));
}

TEST_CASE("wall_layout Q and L frames round-trip with RSSI, yaw, and swipes", "[mosaico_wall_layout]")
{
    wall_layout_t l;
    wall_layout_init(&l, 0x1111);
    wall_layout_screen_t peer = make_screen(0x2222, 0, 1U << 3, WALL_LAYOUT_BOTTOM_R, 0, 5000);
    wall_layout_heard(&l, &peer);

    wall_layout_screen_t tx = make_screen(0x1111, WALL_LAYOUT_UP_FLAT, 1U << 1, WALL_LAYOUT_BOTTOM_F, 1020, 5000);
    tx.remember[1] = 0x2222; tx.remember_edge[1] = 3; tx.remember_proven = 1U << 1;
    tx.swipe_out_ms[1] = 4800; tx.rssi_count = 1; tx.rssi_peer[0] = 0x2222; tx.rssi_dbm[0] = -18;
    tx.yaw_epoch = 2; tx.yaw_deg = 270; tx.tilt_g = 21; tx.tilt_hint = 1;

    uint8_t wire[WALL_LAYOUT_WIRE_SIZE];
    TEST_ASSERT_EQUAL_UINT32(WALL_LAYOUT_WIRE_SIZE, wall_layout_encode(&tx, 5000, wire));
    wall_layout_screen_t rx;
    TEST_ASSERT_TRUE(wall_layout_decode(&l, wire, sizeof(wire), 0x1111, 5000, &rx));
    TEST_ASSERT_EQUAL_INT16(1020, rx.top_k);
    TEST_ASSERT_EQUAL_UINT64(0x2222, rx.remember[1]);
    TEST_ASSERT_EQUAL_UINT8(1U << 1, rx.remember_proven);
    TEST_ASSERT_EQUAL_UINT32(4800, rx.swipe_out_ms[1]);
    TEST_ASSERT_EQUAL_INT8(-18, rx.rssi_dbm[0]);
    TEST_ASSERT_EQUAL_INT16(270, rx.yaw_deg);
    TEST_ASSERT_EQUAL_UINT8(2, rx.yaw_epoch);

    l.decided.count = 1;
    l.decided.seam[0] = (wall_layout_seam_t) { .a = 0x1111, .b = 0x2222, .ea = 1, .eb = 3 };
    l.decided_confirmed = 1;
    uint8_t dec[WALL_LAYOUT_DECISION_MAX];
    const size_t dlen = wall_layout_encode_decision(&l, 7, dec, sizeof(dec));
    TEST_ASSERT_GREATER_THAN_UINT32(5, dlen);

    wall_layout_t follower;
    wall_layout_init(&follower, 0x2222);
    wall_layout_heard(&follower, &tx);
    wall_layout_heard(&follower, &peer);
    TEST_ASSERT_TRUE(wall_layout_adopt_received(&follower, 0x1111, dec, dlen, 5000, 5000));
    uint64_t partner = 0; uint8_t pe = 0;
    TEST_ASSERT_TRUE(wall_layout_partner(&follower, 0x2222, 3, &partner, &pe));
    TEST_ASSERT_EQUAL_HEX64(0x1111, partner);
    TEST_ASSERT_EQUAL_UINT8(1, pe);
}

TEST_CASE("wall_layout solves pair, uses RSSI against far screen, and resolves swipe", "[mosaico_wall_layout]")
{
    wall_layout_t l;
    wall_layout_init(&l, 1);
    const uint32_t t0 = 1000, t1 = t0 + WALL_LAYOUT_LISTEN_MS + WALL_LAYOUT_DWELL_MS + 100;
    wall_layout_screen_t s1 = make_screen(1, 0, 1U << 1, WALL_LAYOUT_BOTTOM_R, 0, t0);
    wall_layout_screen_t s2 = make_screen(2, 0, 1U << 3, WALL_LAYOUT_BOTTOM_R, 0, t0);
    wall_layout_screen_t s3 = make_screen(3, 0, 1U << 3, WALL_LAYOUT_BOTTOM_R, 0, t0);
    s1.rssi_count = 2; s1.rssi_peer[0] = 2; s1.rssi_dbm[0] = -14; s1.rssi_peer[1] = 3; s1.rssi_dbm[1] = -46;
    s2.rssi_count = 2; s2.rssi_peer[0] = 1; s2.rssi_dbm[0] = -15; s2.rssi_peer[1] = 3; s2.rssi_dbm[1] = -45;
    s3.rssi_count = 2; s3.rssi_peer[0] = 1; s3.rssi_dbm[0] = -47; s3.rssi_peer[1] = 2; s3.rssi_dbm[1] = -46;
    wall_layout_heard(&l, &s1); wall_layout_heard(&l, &s2); wall_layout_heard(&l, &s3);
    s1.heard_ms = s2.heard_ms = s3.heard_ms = t1;
    wall_layout_heard(&l, &s1); wall_layout_heard(&l, &s2); wall_layout_heard(&l, &s3);

    wall_layout_why_t why;
    wall_layout_decide(&l, t1, &why);
    wall_layout_decide(&l, t1 + WALL_LAYOUT_DWELL_MS + 50, &why);
    uint64_t p = 0; uint8_t pe = 0;
    TEST_ASSERT_TRUE(wall_layout_partner(&l, 1, 1, &p, &pe));
    TEST_ASSERT_EQUAL_UINT64(2, p);
    TEST_ASSERT_EQUAL_UINT8(3, pe);

    /* Without RSSI bias, a cross-screen swipe from 1/RIGHT to 3/LEFT proves seam 1-3. */
    wall_layout_init(&l, 1);
    s1.rssi_count = s2.rssi_count = s3.rssi_count = 0;
    s1.swipe_out_ms[1] = t1 - 120;
    s3.swipe_in_ms[3] = t1 - 80;
    s1.heard_ms = s2.heard_ms = s3.heard_ms = t0;
    wall_layout_heard(&l, &s1); wall_layout_heard(&l, &s2); wall_layout_heard(&l, &s3);
    s1.heard_ms = s2.heard_ms = s3.heard_ms = t1;
    wall_layout_heard(&l, &s1); wall_layout_heard(&l, &s2); wall_layout_heard(&l, &s3);
    TEST_ASSERT_TRUE(wall_layout_swipe_proves(&l, 1, 1, 3, 3, t1, WALL_LAYOUT_SWIPE_KEEP_MS));
    wall_layout_decide(&l, t1, &why);
    TEST_ASSERT_TRUE(wall_layout_partner(&l, 1, 1, &p, &pe));
    TEST_ASSERT_EQUAL_UINT64(3, p);
}

TEST_CASE("wall_layout yaw sync penalizes contradictory flat orientation", "[mosaico_wall_layout]")
{
    wall_layout_t l;
    wall_layout_init(&l, 1);
    wall_layout_screen_t a = make_screen(1, WALL_LAYOUT_UP_FLAT, 1U << 1, WALL_LAYOUT_BOTTOM_R, 0, 5000);
    wall_layout_screen_t b = make_screen(2, WALL_LAYOUT_UP_FLAT, 1U << 3, WALL_LAYOUT_BOTTOM_R, 0, 5000);
    a.yaw_epoch = b.yaw_epoch = 1; a.yaw_deg = 10; b.yaw_deg = 10;
    wall_layout_heard(&l, &a); wall_layout_heard(&l, &b);
    l.decided.count = 1;
    l.decided.seam[0] = (wall_layout_seam_t) { .a = 1, .b = 2, .ea = 1, .eb = 3 };
    l.decided_confirmed = 1;
    wall_layout_yaw_sync(&l, 5000);
    TEST_ASSERT_TRUE(wall_layout_yaw_proves(&l, 1, 1, 2, 3));
    TEST_ASSERT_FALSE(wall_layout_yaw_proves(&l, 1, 1, 2, 1));
}

TEST_CASE("wall_zero_check flags disturbed top field after calm window", "[mosaico_wall_layout]")
{
    wall_layout_t l;
    wall_layout_init(&l, 1);
    wall_layout_screen_t self = make_screen(1, 0, 0, WALL_LAYOUT_BOTTOM_R, -900, 10000);
    wall_layout_heard(&l, &self);
    wall_zero_check_t zc;
    wall_zero_check_init(&zc);
    bool tripped = false;
    for (uint32_t t = 10000; t <= 10000 + WALL_ZERO_CHECK_CALM_MS + 500; t += 500) {
        self.heard_ms = t;
        wall_layout_heard(&l, &self);
        tripped |= wall_zero_check_step(&zc, &l, &self, t);
    }
    TEST_ASSERT_TRUE(tripped);
    TEST_ASSERT_TRUE(zc.disturbed);
    TEST_ASSERT_TRUE(zc.top_needs_proof);
}
