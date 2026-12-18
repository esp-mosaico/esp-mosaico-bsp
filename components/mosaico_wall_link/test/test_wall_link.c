/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <string.h>

#include "unity.h"
#include "wall_key.h"
#include "wall_link_remember.h"
#include "wall_radio_state.h"
#include "wall_tilt.h"
#include "wall_turn.h"

TEST_CASE("wall_key detects still single click, double click, and ignores long hold", "[mosaico_wall_link]")
{
    wall_key_t k = { 0 };
    TEST_ASSERT_EQUAL(WALL_KEY_NONE, wall_key_sample(&k, true, true, 100));
    TEST_ASSERT_EQUAL(WALL_KEY_NONE, wall_key_sample(&k, false, true, 220));
    TEST_ASSERT_EQUAL(WALL_KEY_SINGLE, wall_key_sample(&k, false, true, 800));

    TEST_ASSERT_EQUAL(WALL_KEY_NONE, wall_key_sample(&k, true, true, 1000));
    TEST_ASSERT_EQUAL(WALL_KEY_NONE, wall_key_sample(&k, false, true, 1120));
    TEST_ASSERT_EQUAL(WALL_KEY_NONE, wall_key_sample(&k, true, true, 1250));
    TEST_ASSERT_EQUAL(WALL_KEY_DOUBLE, wall_key_sample(&k, false, true, 1380));

    TEST_ASSERT_EQUAL(WALL_KEY_NONE, wall_key_sample(&k, true, true, 2000));
    TEST_ASSERT_EQUAL(WALL_KEY_NONE, wall_key_sample(&k, false, true, 2700));
    TEST_ASSERT_EQUAL(WALL_KEY_NONE, wall_key_sample(&k, false, true, 3500));
}

TEST_CASE("wall_tilt applies flat/standing hysteresis, hold time, and mute", "[mosaico_wall_link]")
{
    wall_tilt_t tilt;
    wall_tilt_init(&tilt);
    TEST_ASSERT_EQUAL_UINT8(WALL_UP_FLAT, wall_tilt_classify(0.1f, 0.1f));
    TEST_ASSERT_EQUAL_UINT8(0, wall_tilt_classify(0.0f, 1.0f));
    TEST_ASSERT_EQUAL_UINT8(1, wall_tilt_classify(1.0f, 0.0f));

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
    wall_radio_state_t st = { 0 };
    wall_radio_state_message_t m = { .source = 0xAA, .boot = 1, .sequence = 10, .rx_us = 1000, .len = 4,
                                     .data = { WALL_LAYOUT_WIRE_MAGIC, 8, 0, 0 } };
    TEST_ASSERT_TRUE(wall_radio_state_push(&st, &m));
    TEST_ASSERT_FALSE(wall_radio_state_push(&st, &m));
    m.sequence = 11;
    TEST_ASSERT_TRUE(wall_radio_state_push(&st, &m));

    wall_radio_state_message_t out = { 0 };
    TEST_ASSERT_TRUE(wall_radio_state_pop(&st, &out));
    TEST_ASSERT_EQUAL_UINT32(11, out.sequence);
    TEST_ASSERT_FALSE(wall_radio_state_pop(&st, &out));

    /* New boot resets sequence gate so sequence=1 is accepted. */
    m.boot = 2; m.sequence = 1;
    TEST_ASSERT_TRUE(wall_radio_state_push(&st, &m));
    TEST_ASSERT_TRUE(wall_radio_state_pop(&st, &out));
    TEST_ASSERT_EQUAL_UINT32(1, out.sequence);
}

TEST_CASE("wall_link_remember gates proven mask on soft reboot and recontact", "[mosaico_wall_link]")
{
    const uint64_t peers[4] = { 0, 0x2222, 0, 0 };
    const uint8_t edges[4] = { 0, 3, 0, 0 };
    wall_link_remember_t blob;
    wall_link_remember_encode(peers, edges, 0xFF, &blob);
    TEST_ASSERT_EQUAL_UINT8(1U << 1, blob.proven_mask);

    uint64_t dp[4]; uint8_t de[4], proven = 0, stored = 0;
    TEST_ASSERT_TRUE(wall_link_remember_decode(&blob, sizeof(blob), false, dp, de, &proven, &stored));
    TEST_ASSERT_EQUAL_UINT8(0, proven);
    TEST_ASSERT_EQUAL_UINT8(1U << 1, stored);

    TEST_ASSERT_TRUE(wall_link_remember_decode(&blob, sizeof(blob), true, dp, de, &proven, &stored));
    TEST_ASSERT_EQUAL_UINT8(1U << 1, proven);
    TEST_ASSERT_EQUAL_HEX64(0x2222, dp[1]);
    TEST_ASSERT_FALSE(wall_link_remember_recontact_demotes(2000, 1, 1000, 3000));
    TEST_ASSERT_TRUE(wall_link_remember_recontact_demotes(5000, 1, 1000, 3000));
}
