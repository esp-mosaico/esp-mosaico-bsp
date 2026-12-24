/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "unity.h"
#include "mosaico_wall_touch.h"

TEST_CASE("mosaico_wall_touch detects EDGE_OUT and EDGE_IN crossings", "[mosaico_wall_touch]")
{
    mosaico_wall_touch_t t;
    mosaico_wall_touch_init(&t);
    mosaico_wall_touch_set_cell(&t, 0, 0, 480);
    mosaico_wall_touch_event_t ev;
    mosaico_wall_touch_crossing_t c[MOSAICO_WALL_TOUCH_CROSSINGS_MAX];

    /* Swipe from center to right edge band -> EDGE_OUT on MOSAICO_EDGE_RIGHT. */
    TEST_ASSERT_FALSE(mosaico_wall_touch_sample(&t, 240, 240, true, 10000, &ev));
    TEST_ASSERT_TRUE(mosaico_wall_touch_busy(&t));
    TEST_ASSERT_FALSE(mosaico_wall_touch_sample(&t, 280, 240, true, 30000, &ev));
    TEST_ASSERT_FALSE(mosaico_wall_touch_sample(&t, 450, 240, true, 60000, &ev));
    TEST_ASSERT_TRUE(mosaico_wall_touch_sample(&t, 470, 240, false, 80000, &ev));
    TEST_ASSERT_EQUAL(MOSAICO_WALL_TOUCH_EDGE_OUT, ev.kind);
    TEST_ASSERT_EQUAL(MOSAICO_EDGE_RIGHT, ev.edge);
    TEST_ASSERT_EQUAL_INT(1, mosaico_wall_touch_crossings(&ev, 80000, c));
    TEST_ASSERT_FALSE(c[0].in);
    TEST_ASSERT_EQUAL(MOSAICO_EDGE_RIGHT, c[0].edge);

    /* Swipe entering from left edge band and stopping inside -> EDGE_IN on MOSAICO_EDGE_LEFT. */
    TEST_ASSERT_FALSE(mosaico_wall_touch_sample(&t, 12, 240, true, 100000, &ev));
    TEST_ASSERT_FALSE(mosaico_wall_touch_sample(&t, 80, 240, true, 140000, &ev));
    TEST_ASSERT_FALSE(mosaico_wall_touch_sample(&t, 120, 240, true, 180000, &ev));
    TEST_ASSERT_TRUE(mosaico_wall_touch_sample(&t, 130, 240, false, 220000, &ev));
    TEST_ASSERT_EQUAL(MOSAICO_WALL_TOUCH_EDGE_IN, ev.kind);
    TEST_ASSERT_EQUAL(MOSAICO_EDGE_LEFT, ev.edge);
    TEST_ASSERT_EQUAL_INT(1, mosaico_wall_touch_crossings(&ev, 220000, c));
    TEST_ASSERT_TRUE(c[0].in);
    TEST_ASSERT_EQUAL_INT64(100000, c[0].at_us);
}

TEST_CASE("mosaico_wall_touch detects EDGE_THROUGH, EDGE_PASS, and fast extrapolation", "[mosaico_wall_touch]")
{
    mosaico_wall_touch_t t;
    mosaico_wall_touch_init(&t);
    mosaico_wall_touch_set_cell(&t, 0, 0, 480);
    mosaico_wall_touch_event_t ev;
    mosaico_wall_touch_crossing_t c[MOSAICO_WALL_TOUCH_CROSSINGS_MAX];

    /* Enter left edge, exit right edge -> EDGE_THROUGH (2 crossings). */
    TEST_ASSERT_FALSE(mosaico_wall_touch_sample(&t, 10, 240, true, 10000, &ev));
    TEST_ASSERT_FALSE(mosaico_wall_touch_sample(&t, 240, 240, true, 30000, &ev));
    TEST_ASSERT_FALSE(mosaico_wall_touch_sample(&t, 470, 240, true, 50000, &ev));
    TEST_ASSERT_TRUE(mosaico_wall_touch_sample(&t, 475, 240, false, 60000, &ev));
    TEST_ASSERT_EQUAL(MOSAICO_WALL_TOUCH_EDGE_THROUGH, ev.kind);
    TEST_ASSERT_EQUAL_INT(2, mosaico_wall_touch_crossings(&ev, 60000, c));
    TEST_ASSERT_TRUE(c[0].in);
    TEST_ASSERT_EQUAL(MOSAICO_EDGE_LEFT, c[0].edge);
    TEST_ASSERT_FALSE(c[1].in);
    TEST_ASSERT_EQUAL(MOSAICO_EDGE_RIGHT, c[1].edge);

    /* Brief tap (< 70 ms, < slop) -> EDGE_PASS (all 4 edges). */
    TEST_ASSERT_FALSE(mosaico_wall_touch_sample(&t, 240, 240, true, 200000, &ev));
    TEST_ASSERT_TRUE(mosaico_wall_touch_sample(&t, 245, 240, false, 230000, &ev));
    TEST_ASSERT_EQUAL(MOSAICO_WALL_TOUCH_EDGE_PASS, ev.kind);
    TEST_ASSERT_EQUAL_INT(8, mosaico_wall_touch_crossings(&ev, 230000, c));

    /* Fast swipe stopping before edge band extrapolates to EDGE_OUT on MOSAICO_EDGE_TOP. */
    TEST_ASSERT_FALSE(mosaico_wall_touch_sample(&t, 240, 240, true, 300000, &ev));
    TEST_ASSERT_FALSE(mosaico_wall_touch_sample(&t, 240, 220, true, 320000, &ev));
    TEST_ASSERT_FALSE(mosaico_wall_touch_sample(&t, 240, 140, true, 340000, &ev));
    TEST_ASSERT_FALSE(mosaico_wall_touch_sample(&t, 240, 70, true, 360000, &ev));
    TEST_ASSERT_TRUE(mosaico_wall_touch_sample(&t, 240, 70, false, 375000, &ev));
    TEST_ASSERT_EQUAL(MOSAICO_WALL_TOUCH_EDGE_OUT, ev.kind);
    TEST_ASSERT_EQUAL(MOSAICO_EDGE_TOP, ev.edge);
}

TEST_CASE("wall touch ignores invalid lift coordinates and drops stale or reversed timestamps", "[mosaico_wall_touch]")
{
    mosaico_wall_touch_t t;
    mosaico_wall_touch_event_t ev;
    mosaico_wall_touch_init(&t);
    mosaico_wall_touch_set_cell(&t, 0, 0, 480);
    TEST_ASSERT_FALSE(mosaico_wall_touch_sample(&t, 240, 240, true, 10000, &ev));
    TEST_ASSERT_TRUE(mosaico_wall_touch_sample(&t, 0, 0, false, 20000, &ev));
    TEST_ASSERT_EQUAL(MOSAICO_WALL_TOUCH_EDGE_PASS, ev.kind);

    TEST_ASSERT_FALSE(mosaico_wall_touch_sample(&t, 240, 240, true, 30000, &ev));
    TEST_ASSERT_FALSE(mosaico_wall_touch_sample(&t, 270, 240, true, 50000, &ev));
    TEST_ASSERT_FALSE(mosaico_wall_touch_sample(&t, 0, 0, false, 650000, &ev));
    TEST_ASSERT_FALSE(mosaico_wall_touch_busy(&t));
    TEST_ASSERT_FALSE(mosaico_wall_touch_sample(&t, 12, 240, true, 700000, &ev));
    TEST_ASSERT_FALSE(mosaico_wall_touch_sample(&t, 12, 240, false, 699999, &ev));
    TEST_ASSERT_FALSE(mosaico_wall_touch_busy(&t));

    mosaico_wall_touch_set_cell(&t, INT32_MAX - 100, 0, 480);
    TEST_ASSERT_FALSE(mosaico_wall_touch_sample(&t, (float)INT32_MAX, 240, true, 710000, &ev));
    TEST_ASSERT_FALSE(mosaico_wall_touch_sample(&t, (float)INT32_MAX, 240, true, 730000, &ev));
}
