/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <math.h>
#include <string.h>

#include "unity.h"
#include "mosaico_wall_layout.h"
#include "wall_layout.h"
#include "wall_layout_priv.h"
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
    for (uint32_t t = 250; t < 500; t += 50) {
        TEST_ASSERT_EQUAL_UINT8(1U << 1, wall_side_process(&side, 0, 0, t));
    }
    TEST_ASSERT_EQUAL_UINT8(0, wall_side_process(&side, 0, 0, 500));

    TEST_ASSERT_EQUAL_UINT8(0, wall_side_process(&side, 1250, 0, 2000));
    TEST_ASSERT_EQUAL_UINT8(1U << 1, wall_side_process(&side, 1250, 0, 2100));
    TEST_ASSERT_EQUAL_UINT32(0, wall_side_onset_ms(&side, 1U << 1));
}

TEST_CASE("zero waits for release of top neighbor and motion after BOOT", "[mosaico_wall_layout]")
{
    mosaico_wall_engine_handle_t eng = mosaico_wall_engine_create(5);
    TEST_ASSERT_NOT_NULL(eng);
    mosaico_wall_local_input_t in = {
        .has_mag = true, .mag_ut = { 120, 240, 50, -80, 1250, 40 },
        .up_edge = MOSAICO_EDGE_NONE, .yaw_deg = MOSAICO_WALL_YAW_UNKNOWN,
    };
    mosaico_wall_local_status_t out;
    mosaico_wall_engine_request_zero(eng, 100, 0, MOSAICO_WALL_YAW_UNKNOWN);
    for (uint32_t t = 100; t <= 1800; t += 50) {
        in.now_ms = t;
        in.still = t >= 500;
        in.paired_mask = t >= 800 && t < 1400 ? 1U : 0;
        mosaico_wall_engine_sample(eng, &in, &out);
        TEST_ASSERT_FALSE(out.cal_notice_valid);
        TEST_ASSERT_EQUAL(t == 1800, out.cal_saved);
    }
    mosaico_wall_engine_request_zero(eng, 2000, 0, MOSAICO_WALL_YAW_UNKNOWN);
    in.paired_mask = 1U;
    for (uint32_t t = 2000; t <= 2000 + WALL_STATE_ZERO_WAIT_MS; t += 50) {
        in.now_ms = t;
        mosaico_wall_engine_sample(eng, &in, &out);
        TEST_ASSERT_FALSE(out.cal_saved);
    }
    TEST_ASSERT_TRUE(out.cal_notice_valid);
    TEST_ASSERT_EQUAL(MOSAICO_WALL_CAL_FAILED, out.cal_notice);
    TEST_ASSERT_EQUAL(MOSAICO_WALL_CAL_READY, out.cal_state);
    mosaico_wall_engine_destroy(eng);
}

TEST_CASE("isolated bottom flip needs two matching zero samples within the confirmation window", "[mosaico_wall_layout]")
{
    wall_state_t st;
    wall_state_init(&st);
    wall_state_set_zero(&st, 180);
    const int16_t mag[WALL_STATE_AXES] = { -508, 217, 50, -660, 1040, 40 };
    const uint32_t starts[] = { 100, 1000 + WALL_STATE_ZERO_CONFIRM_MS, 2000 + WALL_STATE_ZERO_CONFIRM_MS };
    for (int i = 0; i < 3; ++i) {
        wall_state_zero_request(&st, starts[i]);
        for (uint32_t dt = 0; dt <= 500; dt += 50) {
            wall_state_sample(&st, mag, WALL_LAYOUT_UP_FLAT, 0, true, starts[i] + dt);
        }
        TEST_ASSERT_EQUAL(i < 2 ? WALL_STATE_ZERO_DIFFERS : WALL_STATE_ZERO_DONE, wall_state_zero_poll(&st));
        TEST_ASSERT_FLOAT_WITHIN(1.0f, i < 2 ? 180.0f : 217.0f, st.zero);
    }
}

TEST_CASE("vertical session rejects one-sided flips and releases on separation", "[mosaico_wall_layout]")
{
    static wall_layout_t l;
    wall_layout_init(&l, 1, NULL);
    const wall_layout_seam_t seam = { 1, 2, WALL_LAYOUT_EDGE_TOP, WALL_LAYOUT_EDGE_BOTTOM };
    /* Isolated boards 1778 and 595E produced these readings while lying flat. */
    wall_layout_screen_t a = make_screen(1, WALL_LAYOUT_UP_FLAT, 0, WALL_LAYOUT_BOTTOM_F, 160, 1000);
    wall_layout_screen_t b = make_screen(2, WALL_LAYOUT_UP_FLAT, 0, WALL_LAYOUT_BOTTOM_F, -100, 1000);
    wall_layout_heard(&l, &a);
    wall_layout_heard(&l, &b);
    l.decided.count = 1;
    l.decided.seam[0] = seam;
    l.decided_confirmed = 1;
    TEST_ASSERT_FALSE(wall_layout_seam_admissible(&l, &seam, 1000));
    l.decided_remote = true;
    TEST_ASSERT_FALSE(wall_layout_seam_admissible(&l, &seam, 1000));

    a.top_k = 1670;
    wall_layout_heard(&l, &a);
    TEST_ASSERT_TRUE(wall_layout_seam_admissible(&l, &seam, 1000));
    a.seam[0] = b.id; a.seam_edge[0] = 2;
    b.seam[2] = a.id; b.seam_edge[2] = 0;
    a.top_k = 380;
    wall_layout_heard(&l, &a);
    wall_layout_heard(&l, &b);
    TEST_ASSERT_TRUE(wall_layout_seam_admissible(&l, &seam, 1000));
    a.top_k = -40;
    wall_layout_heard(&l, &a);
    TEST_ASSERT_FALSE(wall_layout_seam_admissible(&l, &seam, 1000));
    a.top_k = 1670;
    b.bottom = WALL_LAYOUT_BOTTOM_R;
    wall_layout_heard(&l, &a);
    wall_layout_heard(&l, &b);
    TEST_ASSERT_FALSE(wall_layout_seam_admissible(&l, &seam, 1000));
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
    static wall_layout_t l;
    wall_layout_init(&l, 0x1111, NULL);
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

    static wall_layout_t follower;
    wall_layout_init(&follower, 0x2222, NULL);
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
    static wall_layout_t l;
    wall_layout_scratch_t *scratch = wall_layout_scratch_alloc();
    TEST_ASSERT_NOT_NULL(scratch);
    wall_layout_init(&l, 1, scratch);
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
    wall_layout_init(&l, 1, scratch);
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

    /* Symmetric 3-screen chain: swipe confirming the already-shown seam clears prompt_edge. */
    wall_layout_init(&l, 1, scratch);
    static wall_layout_job_t job;
    static wall_layout_result_t res;
    memset(&job, 0, sizeof(job));
    wall_layout_screen_t m = make_screen(1, WALL_LAYOUT_UP_FLAT, (1U << 1) | (1U << 3), WALL_LAYOUT_BOTTOM_R, 0, t0);
    wall_layout_screen_t a = make_screen(2, WALL_LAYOUT_UP_FLAT, 1U << 3, WALL_LAYOUT_BOTTOM_R, 0, t0);
    wall_layout_screen_t b = make_screen(3, WALL_LAYOUT_UP_FLAT, 1U << 3, WALL_LAYOUT_BOTTOM_R, 0, t0);
    wall_layout_heard(&l, &m); wall_layout_heard(&l, &a); wall_layout_heard(&l, &b);
    m.heard_ms = a.heard_ms = b.heard_ms = t1;
    wall_layout_heard(&l, &m); wall_layout_heard(&l, &a); wall_layout_heard(&l, &b);
    TEST_ASSERT_TRUE((wall_layout_job_step(&job, &l, t1, true) & WALL_LAYOUT_JOB_SEARCH) != 0);
    uint32_t req = wall_layout_job_begin(&job, &l, t1);
    wall_layout_analyze_bounded(&l, t1, &job.submitted, wall_layout_job_nodes(&job), false, &res);
    wall_layout_job_finish(&job, &l, req, &res, t1);
    wall_layout_job_step(&job, &l, t1 + WALL_LAYOUT_DWELL_MS + 50, true);
    TEST_ASSERT_EQUAL_INT(2, res.why.near);
    TEST_ASSERT_NOT_EQUAL(WALL_LAYOUT_NO_PROMPT, wall_layout_prompt_edge(&l, 1));
    uint64_t shown_r = 0; uint8_t shown_re = 0;
    TEST_ASSERT_TRUE(wall_layout_partner(&l, 1, 1, &shown_r, &shown_re));
    const uint32_t t2 = t1 + WALL_LAYOUT_DWELL_MS + 200;
    m.heard_ms = a.heard_ms = b.heard_ms = t2;
    m.swipe_out_ms[1] = t2 - 40;
    if (shown_r == 2) a.swipe_in_ms[3] = t2 - 20; else b.swipe_in_ms[3] = t2 - 20;
    wall_layout_heard(&l, &m); wall_layout_heard(&l, &a); wall_layout_heard(&l, &b);
    TEST_ASSERT_TRUE((wall_layout_job_step(&job, &l, t2, true) & WALL_LAYOUT_JOB_SEARCH) != 0);
    req = wall_layout_job_begin(&job, &l, t2);
    wall_layout_analyze_bounded(&l, t2, &job.submitted, wall_layout_job_nodes(&job), false, &res);
    wall_layout_job_finish(&job, &l, req, &res, t2);
    TEST_ASSERT_EQUAL_INT(1, res.why.near);
    TEST_ASSERT_EQUAL_UINT8(WALL_LAYOUT_NO_PROMPT, wall_layout_prompt_edge(&l, 1));
    wall_layout_scratch_free(scratch);
}

TEST_CASE("wall_layout yaw sync penalizes contradictory flat orientation", "[mosaico_wall_layout]")
{
    static wall_layout_t l;
    wall_layout_scratch_t *scratch = wall_layout_scratch_alloc();
    TEST_ASSERT_NOT_NULL(scratch);
    wall_layout_init(&l, 1, scratch);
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
    wall_layout_scratch_free(scratch);
}

TEST_CASE("wall_zero_check flags disturbed top field after calm window", "[mosaico_wall_layout]")
{
    static wall_layout_t l;
    wall_layout_scratch_t *scratch = wall_layout_scratch_alloc();
    TEST_ASSERT_NOT_NULL(scratch);
    wall_layout_init(&l, 1, scratch);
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
    wall_layout_scratch_free(scratch);
}

TEST_CASE("mosaico_wall_engine lifecycle, async snapshot isolation, and mosaico_edge_t API", "[mosaico_wall_layout]")
{
    mosaico_wall_engine_handle_t eng = mosaico_wall_engine_create(0x1111);
    TEST_ASSERT_NOT_NULL(eng);
    mosaico_wall_engine_state_t es;
    mosaico_wall_engine_state(eng, 5000, &es);
    TEST_ASSERT_EQUAL(MOSAICO_WALL_CAL_CALIBRATING, es.cal_state);
    TEST_ASSERT_EQUAL(MOSAICO_EDGE_NONE, es.prompt_edge);

    const mosaico_wall_zero_blob_t zb = {
        .version = MOSAICO_WALL_ZERO_BLOB_VERSION, .have_x = true, .level = 100.0f, .rx = 20.0f, .lx = -20.0f,
    };
    mosaico_wall_engine_set_zero(eng, &zb);
    mosaico_wall_engine_state(eng, 5000, &es);
    TEST_ASSERT_EQUAL(MOSAICO_WALL_CAL_READY, es.cal_state);

    mosaico_wall_zero_blob_t got = { 0 };
    TEST_ASSERT_TRUE(mosaico_wall_engine_get_zero(eng, &got));
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 100.0f, got.level);

    /* Sample local board + verify swipe_only wakeup does not corrupt magnetometer state. */
    mosaico_wall_local_input_t in = {
        .now_ms = 5000, .has_mag = true, .mag_ut = { 1250, 100, 0, -20, 1250, 0 },
        .up_edge = MOSAICO_EDGE_TOP, .still = true, .yaw_deg = MOSAICO_WALL_YAW_UNKNOWN,
    };
    mosaico_wall_local_status_t st;
    for (int i = 0; i < 6; ++i) { in.now_ms = 5000 + (uint32_t)i * 50U; mosaico_wall_engine_sample(eng, &in, &st); }
    const int16_t settled_top_k = st.top_k;
    in.now_ms = 5320; in.has_mag = false; in.swipe_only = true; in.swipe_out_ms[1] = 5320; in.force_wire = true;
    mosaico_wall_engine_sample(eng, &in, &st);
    TEST_ASSERT_EQUAL(settled_top_k, st.top_k);
    TEST_ASSERT_TRUE(st.wire_due);

    /* Mutating sampler-side job state after begin_async must not corrupt worker snapshot. */
    mosaico_wall_engine_run_async(eng);
    const uint32_t req = mosaico_wall_engine_begin_async(eng, 5350);
    TEST_ASSERT_NOT_EQUAL(0, req);
    TEST_ASSERT_EQUAL(0, mosaico_wall_engine_begin_async(eng, 5351));
    TEST_ASSERT_EQUAL(MOSAICO_WALL_JOB_REJECTED, mosaico_wall_engine_finish_async(eng, req, 5352, NULL));
    mosaico_wall_engine_cancel_job(eng);
    mosaico_wall_engine_run_async(eng);
    mosaico_wall_engine_run_async(eng);
    TEST_ASSERT_EQUAL(MOSAICO_WALL_JOB_REJECTED, mosaico_wall_engine_finish_async(eng, req + 1, 5370, NULL));
    TEST_ASSERT_EQUAL(0, mosaico_wall_engine_begin_async(eng, 5371));
    mosaico_wall_solve_stats_t stats = { 0 };
    const unsigned flags = mosaico_wall_engine_finish_async(eng, req, 5400, &stats);
    TEST_ASSERT_TRUE((flags & MOSAICO_WALL_JOB_REJECTED) != 0);
    TEST_ASSERT_EQUAL(MOSAICO_WALL_JOB_REJECTED, mosaico_wall_engine_finish_async(eng, req, 5401, NULL));
    const uint32_t next = mosaico_wall_engine_begin_async(eng, 5402);
    TEST_ASSERT_NOT_EQUAL(0, next);
    TEST_ASSERT_NOT_EQUAL(req, next);
    mosaico_wall_engine_run_async(eng);
    (void)mosaico_wall_engine_finish_async(eng, next, 5403, NULL);

    mosaico_wall_engine_destroy(eng);
}

TEST_CASE("a 3x4 boot layout keeps all 17 seams even when every seam needs proof", "[mosaico_wall_layout]")
{
    static wall_layout_t leader, follower;
    wall_layout_scratch_t *scratch = wall_layout_scratch_alloc();
    TEST_ASSERT_NOT_NULL(scratch);
    wall_layout_init(&leader, 1, scratch);
    wall_layout_init(&follower, 12, NULL);
    wall_layout_set_t expected = { 0 };
    const int dx[8] = { 0, 1, 1, 1, 0, -1, -1, -1 };
    const int dy[8] = { -1, -1, 0, 1, 1, 1, 0, -1 };
    for (int y = 0; y < 3; ++y) {
        for (int x = 0; x < 4; ++x) {
            const uint64_t id = 1 + y * 4 + x;
            uint8_t cells = 0;
            for (int c = 0; c < 8; ++c) {
                if (x + dx[c] >= 0 && x + dx[c] < 4 && y + dy[c] >= 0 && y + dy[c] < 3) cells |= 1U << c;
            }
            float top, rx, lx;
            wall_layout_predict_readings(cells, &top, &rx, &lx);
            wall_layout_screen_t s = make_screen(id, 0, (x < 3 ? 2 : 0) | (x ? 8 : 0),
                                                  y < 2 ? WALL_LAYOUT_BOTTOM_F : WALL_LAYOUT_BOTTOM_R,
                                                  (int16_t)lroundf(top * 1000.0f), 100);
            if (x && y < 2) s.bottom_ly = 600;
            s.rx_k = (int16_t)lroundf(rx * 1000.0f);
            s.lx_k = (int16_t)lroundf(lx * 1000.0f);
            for (int e = 0; e < 4; ++e) {
                if (!(cells & (1U << (2 * e)))) continue;
                const uint64_t peer = id + dy[2 * e] * 4 + dx[2 * e];
                const uint8_t pe = (e + 2) & 3;
                s.remember[e] = peer;
                s.remember_edge[e] = pe;
                s.remember_proven |= 1U << e;
                if (id < peer) expected.seam[expected.count++] = (wall_layout_seam_t) { id, peer, (uint8_t)e, pe };
            }
            wall_layout_heard(&leader, &s);
            wall_layout_heard(&follower, &s);
        }
    }
    wall_layout_why_t why;
    wall_layout_decide(&leader, 3500, &why);
    wall_layout_decide(&leader, 3900, &why);
    TEST_ASSERT_EQUAL_INT(12, why.screens);
    TEST_ASSERT_EQUAL_INT(17, leader.decided.count);
    TEST_ASSERT_TRUE(wall_layout_same_set(&expected, &leader.decided));

    for (int k = 0; k < expected.count; ++k) {
        TEST_ASSERT_TRUE(wall_layout_seam_admissible(&leader, &expected.seam[k], 3900));
    }
    wall_layout_forget_confirmation(&leader);
    leader.prompt_id = 12;
    leader.prompt_edge = 3;
    uint8_t data[WALL_LAYOUT_DECISION_MAX];
    const size_t len = wall_layout_encode_decision(&leader, 1, data, sizeof(data));
    TEST_ASSERT_EQUAL_UINT32(75, len);
    TEST_ASSERT_EQUAL_UINT32(0, wall_layout_encode_decision(&leader, 1, data, len - 1));
    TEST_ASSERT_TRUE(wall_layout_adopt_received(&follower, 1, data, len, 3950, 3950));
    TEST_ASSERT_TRUE(wall_layout_same_set(&expected, &follower.decided));
    TEST_ASSERT_EQUAL_INT(34, follower.ambiguous_count);
    TEST_ASSERT_EQUAL_UINT8(3, wall_layout_prompt_edge(&follower, 12));
    TEST_ASSERT_FALSE(wall_layout_adopt_received(&follower, 1, data, len - 1, 4000, 4000));
    data[len - 1] = data[len - 2];
    TEST_ASSERT_FALSE(wall_layout_adopt_received(&follower, 1, data, len, 4000, 4000));
    TEST_ASSERT_EQUAL_UINT32(3950, follower.leader_ms);
    TEST_ASSERT_TRUE(wall_layout_same_set(&expected, &follower.decided));
    wall_layout_scratch_free(scratch);
}

TEST_CASE("wall observation rejects bad edges, self, foreign timestamps and invalid orientation", "[mosaico_wall_layout]")
{
    mosaico_wall_engine_handle_t eng = mosaico_wall_engine_create(5);
    TEST_ASSERT_NOT_NULL(eng);
    wall_layout_screen_t peer = make_screen(1, 0, 0, WALL_LAYOUT_BOTTOM_R, 0, 5000);
    uint8_t data[WALL_LAYOUT_WIRE_SIZE];
    wall_layout_encode(&peer, 5000, data);
    TEST_ASSERT_FALSE(mosaico_wall_engine_observe_wire(eng, 5, 1, data, sizeof(data), 5000, 5000, NULL));
    TEST_ASSERT_FALSE(mosaico_wall_engine_observe_wire(eng, 1, 0, data, sizeof(data), 5000, 5000, NULL));
    TEST_ASSERT_FALSE(mosaico_wall_engine_observe_wire(eng, 1, 1, data, sizeof(data), 5000, 10001, NULL));
    data[2] = 4;
    TEST_ASSERT_FALSE(mosaico_wall_engine_observe_wire(eng, 1, 1, data, sizeof(data), 5000, 5000, NULL));
    data[2] = 0;
    data[12] = 255;
    TEST_ASSERT_FALSE(mosaico_wall_engine_observe_wire(eng, 1, 1, data, sizeof(data), 5000, 5000, NULL));
    mosaico_wall_engine_state_t state;
    mosaico_wall_engine_state(eng, 5000, &state);
    TEST_ASSERT_EQUAL_UINT64(5, state.leader);
    data[12] = 0;
    TEST_ASSERT_TRUE(mosaico_wall_engine_observe_wire(eng, 1, 1, data, sizeof(data), 5000, 5000, NULL));
    mosaico_wall_engine_state(eng, 5000, &state);
    TEST_ASSERT_EQUAL_UINT64(1, state.leader);
    mosaico_wall_engine_destroy(eng);
}

TEST_CASE("wall engine releases stale side contacts only after a sensor gap", "[mosaico_wall_layout]")
{
    mosaico_wall_engine_handle_t eng = mosaico_wall_engine_create(7);
    TEST_ASSERT_NOT_NULL(eng);
    mosaico_wall_local_input_t in = {
        .has_mag = true, .still = true, .mag_ut = { 1250, 0, 0, 0, 1250, 0 },
        .up_edge = MOSAICO_EDGE_TOP, .yaw_deg = MOSAICO_WALL_YAW_UNKNOWN,
    };
    mosaico_wall_local_status_t st;
    for (in.now_ms = 50; in.now_ms <= 500; in.now_ms += 50) mosaico_wall_engine_sample(eng, &in, &st);
    TEST_ASSERT_EQUAL_UINT8(2, st.side_mask);
    in.has_mag = false;
    mosaico_wall_engine_sample(eng, &in, &st);
    TEST_ASSERT_EQUAL_UINT8(2, st.side_mask);
    in.now_ms = 500 + WALL_STATE_MAX_SAMPLE_GAP_MS + 1;
    mosaico_wall_engine_sample(eng, &in, &st);
    TEST_ASSERT_EQUAL_UINT8(0, st.side_mask);
    TEST_ASSERT_EQUAL_UINT32(0, st.own_contact_ms[1]);
    mosaico_wall_engine_destroy(eng);
}
