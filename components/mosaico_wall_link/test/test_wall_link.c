/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <math.h>
#include <string.h>

#include "mosaico_wall_link.h"
#include "unity.h"
#include "wall_link_remember.h"
#include "wall_radio_state.h"
#include "wall_tilt.h"
#include "wall_turn.h"
#include "wall_zero_store.h"

TEST_CASE("wall_tilt applies flat/standing hysteresis, hold time, and mute", "[mosaico_wall_link]")
{
    wall_tilt_t tilt;
    wall_tilt_init(&tilt);
    TEST_ASSERT_EQUAL_UINT8(WALL_TILT_UP_FLAT, tilt.up);
    TEST_ASSERT_EQUAL_UINT8(WALL_TILT_UP_FLAT, wall_tilt_hint(&tilt));

    bool changed = false;
    for (int i = 0; i < 40; ++i) {
        changed |= wall_tilt_update(&tilt, 0.0f, 1.0f, 0.0f, 0.0f, (int64_t)(i + 1) * 20000);
    }
    TEST_ASSERT_TRUE(changed);
    TEST_ASSERT_EQUAL_UINT8(0, tilt.up);
    TEST_ASSERT_EQUAL_UINT8(0, wall_tilt_hint(&tilt));

    wall_tilt_mute(&tilt, 1000000);
    TEST_ASSERT_FALSE(wall_tilt_update(&tilt, 1.0f, 0.0f, 0.0f, 0.0f, 1050000));
    TEST_ASSERT_EQUAL_UINT8(0, tilt.up);
}

TEST_CASE("wall_turn calibrates gyro bias, freezes at rest, and tracks 90 deg yaw", "[mosaico_wall_link]")
{
    wall_turn_t turn = { 0 };
    int64_t t = 20000;
    for (int i = 0; i < WALL_TURN_BIAS_SAMPLES + 5; ++i, t += 20000) {
        wall_turn_step_yaw(&turn, 0.0f, 0.0f, 1.0f, 0.5f, -0.5f, 1.2f, false, t);
    }
    TEST_ASSERT_TRUE(turn.bias_ready);
    TEST_ASSERT_TRUE(turn.yaw_valid);
    TEST_ASSERT_INT16_WITHIN(2, 0, turn.yaw_deg);

    /* Rotate +90 deg around Z over 1 s (50 steps at 90 dps + 1.2 dps bias). */
    for (int i = 0; i < 50; ++i, t += 20000) {
        wall_turn_step_yaw(&turn, 0.0f, 0.0f, 1.0f, 0.5f, -0.5f, 91.2f, true, t);
    }
    TEST_ASSERT_TRUE(turn.yaw_valid);
    TEST_ASSERT_INT16_WITHIN(5, 90, turn.yaw_deg);

    /* Saturation forces a fresh yaw epoch. */
    const uint8_t ep = turn.yaw_epoch;
    wall_turn_step_yaw(&turn, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1900.0f, true, t + 20000);
    TEST_ASSERT_NOT_EQUAL(ep, turn.yaw_epoch);
}

TEST_CASE("wall_radio_state deduplicates 2-copy frames and resets on reboot", "[mosaico_wall_link]")
{
    static wall_radio_state_t st;
    memset(&st, 0, sizeof(st));
    wall_radio_state_message_t m = { .source = 0xAA, .boot = 1, .sequence = 10, .rx_us = 1000, .len = 4,
                                     .data = { MOSAICO_WALL_WIRE_MAGIC, 8, 0, 0 } };
    TEST_ASSERT_TRUE(wall_radio_state_push(&st, &m));
    TEST_ASSERT_FALSE(wall_radio_state_push(&st, &m));
    m.sequence = 11;
    TEST_ASSERT_TRUE(wall_radio_state_push(&st, &m));

    wall_radio_state_message_t out = { 0 };
    TEST_ASSERT_TRUE(wall_radio_state_pop(&st, &out));
    TEST_ASSERT_EQUAL_UINT32(11, out.sequence);
    TEST_ASSERT_FALSE(wall_radio_state_pop(&st, &out));

    /* New boot resets sequence gate so sequence=1 is accepted. */
    m.boot = 2;
    m.sequence = 1;
    TEST_ASSERT_TRUE(wall_radio_state_push(&st, &m));
    /* Delayed frames from the previous boot must not replace the new state. */
    m.boot = 1;
    m.sequence = 12;
    m.data[0] = MOSAICO_WALL_DECISION_MAGIC;
    TEST_ASSERT_FALSE(wall_radio_state_push(&st, &m));
    TEST_ASSERT_TRUE(wall_radio_state_pop(&st, &out));
    TEST_ASSERT_EQUAL_UINT32(2, out.boot);
    TEST_ASSERT_EQUAL_UINT32(1, out.sequence);
}

TEST_CASE("wall_link_remember gates proven mask on soft reboot and recontact", "[mosaico_wall_link]")
{
    const uint64_t peers[4] = { 0, 0x2222, 0, 0 };
    const uint8_t edges[4] = { 0, 3, 0, 0 };
    wall_link_remember_t blob;
    wall_link_remember_encode(peers, edges, 0xFF, &blob);
    TEST_ASSERT_EQUAL_UINT8(1U << 1, blob.proven_mask);

    uint64_t dp[4];
    uint8_t de[4];
    uint8_t proven = 0;
    uint8_t stored = 0;
    TEST_ASSERT_TRUE(wall_link_remember_decode(&blob, sizeof(blob), false, dp, de, &proven, &stored));
    TEST_ASSERT_EQUAL_UINT8(0, proven);
    TEST_ASSERT_EQUAL_UINT8(1U << 1, stored);

    TEST_ASSERT_TRUE(wall_link_remember_decode(&blob, sizeof(blob), true, dp, de, &proven, &stored));
    TEST_ASSERT_EQUAL_UINT8(1U << 1, proven);
    TEST_ASSERT_EQUAL_HEX64(0x2222, dp[1]);
    blob.peer_edge[1] = 2;
    TEST_ASSERT_FALSE(wall_link_remember_decode(&blob, sizeof(blob), true, dp, de, &proven, &stored));
    blob.peer_edge[1] = 5;
    TEST_ASSERT_FALSE(wall_link_remember_decode(&blob, sizeof(blob), true, dp, de, &proven, &stored));
    TEST_ASSERT_FALSE(wall_link_remember_recontact_demotes(2000, 1, 1000, 3000));
    TEST_ASSERT_TRUE(wall_link_remember_recontact_demotes(5000, 1, 1000, 3000));
    TEST_ASSERT_EQUAL_UINT32(128, MOSAICO_WALL_PAYLOAD_SIZE);
}

TEST_CASE("shared wall zero round-trips all axes without struct padding", "[mosaico_wall_link]")
{
    const wall_zero_values_t z = { 147.125f, -10.0f / 3.0f, 0.0f };
    char text[WALL_ZERO_TEXT_SIZE];
    TEST_ASSERT_TRUE(wall_zero_encode(&z, text, sizeof(text)));
    TEST_ASSERT_EQUAL_STRING("v1,147.125,-3.33333325,0", text);
    wall_zero_values_t read = { 0 };
    TEST_ASSERT_TRUE(wall_zero_decode(text, &read));
    TEST_ASSERT_TRUE(z.right_y == read.right_y && z.right_x == read.right_x && z.left_x == read.left_x);
    TEST_ASSERT_FALSE(wall_zero_encode(&z, text, strlen(text)));
    const wall_zero_values_t invalid = { NAN, 10, 5 };
    TEST_ASSERT_FALSE(wall_zero_encode(&invalid, text, sizeof(text)));
}

TEST_CASE("edited shared values never partially replace a valid zero", "[mosaico_wall_link]")
{
    const char *invalid[] = {
        "", "v2,1,2,3", "v1,1,2", "v1,1,,3", "v1,1,2,3,4", "v1,1,2,3x", "v1, 1,2,3",
        "v1,nan,2,3", "v1,1,-inf,3", "v1,1,2,1e99", "v1,1,2,0xff", "v1,-1200,0,0",
        "v1,0,1200,0", "v1,0,0,-1200",
    };
    wall_zero_values_t z = { 147, -20, 5 };
    for (size_t i = 0; i < sizeof(invalid) / sizeof(invalid[0]); ++i) {
        TEST_ASSERT_FALSE(wall_zero_decode(invalid[i], &z));
        TEST_ASSERT_TRUE(z.right_y == 147 && z.right_x == -20 && z.left_x == 5);
    }
    TEST_ASSERT_TRUE(wall_zero_decode("v1,0,-1199.5,1.25", &z));
    TEST_ASSERT_TRUE(z.right_y == 0 && z.right_x == -1199.5f && z.left_x == 1.25f);
}
