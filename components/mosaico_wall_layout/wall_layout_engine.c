/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "mosaico_wall_layout.h"
#include "wall_layout.h"
#include "wall_layout_priv.h"
#include "wall_side.h"
#include "wall_state.h"
#include "wall_zero_check.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#if defined(ESP_PLATFORM)
#include "esp_heap_caps.h"
#endif

#define BOOT_SETTLE_MS 3000U
#define TOP_EVIDENCE_K 350

static void *alloc_big(size_t bytes)
{
#if defined(ESP_PLATFORM)
    return heap_caps_calloc_prefer(1, bytes, 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT, MALLOC_CAP_8BIT);
#else
    return calloc(1, bytes);
#endif
}

static void free_big(void *ptr)
{
#if defined(ESP_PLATFORM)
    heap_caps_free(ptr);
#else
    free(ptr);
#endif
}

wall_layout_scratch_t *wall_layout_scratch_alloc(void)
{
    wall_layout_scratch_t *s = (wall_layout_scratch_t *)alloc_big(sizeof(*s));
    if (!s) return NULL;
    s->bound_tables = alloc_big(wall_layout_table_scratch_size());
    s->search_buf = alloc_big(wall_layout_search_scratch_size());
    if (!s->bound_tables || !s->search_buf) { wall_layout_scratch_free(s); return NULL; }
    return s;
}

void wall_layout_scratch_free(wall_layout_scratch_t *s)
{
    if (!s) return;
    free_big(s->search_buf);
    free_big(s->bound_tables);
    free_big(s);
}

enum async_phase { ASYNC_IDLE, ASYNC_READY, ASYNC_RUNNING, ASYNC_DONE };

struct mosaico_wall_engine {
    uint64_t self_id;
    wall_side_t side;
    uint8_t side_mask;
    wall_state_t state;
    wall_zero_check_t zero_check;
    wall_layout_t layout, async_layout;
    wall_layout_job_t job;
    wall_layout_evidence_t async_ev;
    wall_layout_result_t async_result;
    wall_layout_screen_t sent, state_queued, pending_wire_screen;
    uint32_t started_ms, changed_ms, top_change_ms, bottom_change_ms, async_at_ms;
    int async_max_nodes;
    enum async_phase async_phase;
    bool top_level_known, bottom_level_known, had_top_evidence, had_bottom_f;
};

static inline int edge_to_idx(mosaico_edge_t e) { return (e >= MOSAICO_EDGE_TOP && e <= MOSAICO_EDGE_LEFT) ? (int)e - (int)MOSAICO_EDGE_TOP : -1; }
static inline mosaico_edge_t idx_to_edge(int idx) { return (idx >= 0 && idx < 4) ? (mosaico_edge_t)(MOSAICO_EDGE_TOP + idx) : MOSAICO_EDGE_NONE; }
static inline uint32_t known_moment(const struct mosaico_wall_engine *eng, uint32_t t) { return (t && eng->started_ms && (uint32_t)(t - eng->started_ms) >= BOOT_SETTLE_MS) ? t : 0; }
static inline bool k_changed(int16_t now, int16_t was) { return (now == WALL_LAYOUT_K_UNKNOWN) != (was == WALL_LAYOUT_K_UNKNOWN) || abs(now - was) >= WALL_LAYOUT_K_CHANGE; }
static inline bool ly_changed(int16_t now, int16_t was) { return (now == WALL_LAYOUT_LY_NONE) != (was == WALL_LAYOUT_LY_NONE) || abs(now - was) >= WALL_LAYOUT_LY_CHANGE; }
static inline mosaico_wall_cal_state_t cal_state_of(const struct mosaico_wall_engine *eng) { return (eng && eng->state.have_zero && eng->state.have_zero_x) ? MOSAICO_WALL_CAL_READY : MOSAICO_WALL_CAL_CALIBRATING; }

static uint32_t own_contact_ms(const struct mosaico_wall_engine *eng, int e)
{
    if (e == WALL_LAYOUT_EDGE_TOP) return eng->top_change_ms;
    if (e == WALL_LAYOUT_EDGE_BOTTOM) return eng->bottom_change_ms;
    const uint8_t bit = (uint8_t)(1U << e);
    return (eng->side_mask & bit) ? wall_side_onset_ms(&eng->side, bit) : 0;
}

static bool same_partners(const wall_layout_screen_t *a, const wall_layout_screen_t *b)
{
    if (a->remember_proven != b->remember_proven) return false;
    for (int e = 0; e < 4; ++e) {
        if (a->side[e] != b->side[e] || (a->side[e] && a->side_edge[e] != b->side_edge[e]) ||
            a->seam[e] != b->seam[e] || (a->seam[e] && a->seam_edge[e] != b->seam_edge[e]) ||
            a->remember[e] != b->remember[e] || (a->remember[e] && a->remember_edge[e] != b->remember_edge[e])) return false;
    }
    return true;
}

static bool observe_screen_internal(struct mosaico_wall_engine *eng, const wall_layout_screen_t *st)
{
    wall_layout_t *l = &eng->layout;
    const wall_layout_screen_t *s = wall_layout_heard_screen(l, st->id);
    if (!s) {
        if (wall_layout_leader(l, st->heard_ms) == l->self && !l->decided_confirmed && st->id != l->self) {
            l->listen_ms = st->heard_ms ? st->heard_ms : 1;
        }
        wall_layout_heard(l, st);
        return true;
    }
    const wall_layout_screen_t before = *s;
    wall_layout_heard(l, st);
    bool urgent = wall_layout_screen_restarted(&before, s) || s->still != before.still ||
                  s->mag_status != before.mag_status ||
                  (s->top_k == WALL_LAYOUT_K_UNKNOWN) != (before.top_k == WALL_LAYOUT_K_UNKNOWN) ||
                  (s->top_k != WALL_LAYOUT_K_UNKNOWN && abs((int)s->top_k - (int)before.top_k) >= WALL_LAYOUT_K_CHANGE);
    for (int e = 0; e < 4; ++e) {
        const uint8_t bit = (uint8_t)(1U << e);
        const uint32_t onset = wall_layout_edge_onset(s, e);
        const bool ch_contact =
            (onset && onset != wall_layout_edge_onset(&before, e)) ||
            (s->mag_status != WALL_LAYOUT_MAG_MISSING && before.mag_status != WALL_LAYOUT_MAG_MISSING &&
             (((s->contacts ^ before.contacts) & bit) ||
              (e == WALL_LAYOUT_EDGE_BOTTOM && s->bottom != WALL_LAYOUT_BOTTOM_UNKNOWN &&
               before.bottom != WALL_LAYOUT_BOTTOM_UNKNOWN && s->bottom != before.bottom)));
        if (ch_contact || before.up != s->up ||
            before.swipe_in_ms[e] != s->swipe_in_ms[e] || before.swipe_out_ms[e] != s->swipe_out_ms[e] ||
            before.side[e] != s->side[e] || before.seam[e] != s->seam[e] ||
            before.side_edge[e] != s->side_edge[e] || before.seam_edge[e] != s->seam_edge[e]) urgent = true;
    }
    return urgent;
}

static inline void fill_stats(const wall_layout_why_t *why, mosaico_wall_solve_stats_t *out)
{
    if (out) *out = (mosaico_wall_solve_stats_t) { why->screens, why->nodes, why->near, why->best, why->truncated, why->changed };
}

mosaico_wall_engine_handle_t mosaico_wall_engine_create(uint64_t self_id)
{
    if (!self_id) return NULL;
    struct mosaico_wall_engine *eng = (struct mosaico_wall_engine *)alloc_big(sizeof(*eng));
    if (!eng) return NULL;
    wall_layout_scratch_t *scratch = wall_layout_scratch_alloc();
    if (!scratch) { free_big(eng); return NULL; }
    eng->self_id = self_id;
    wall_side_init(&eng->side);
    wall_state_init(&eng->state);
    wall_zero_check_init(&eng->zero_check);
    wall_layout_init(&eng->layout, self_id, scratch);
    eng->sent.top_k = eng->sent.rx_k = eng->sent.lx_k = WALL_LAYOUT_K_UNKNOWN;
    eng->state_queued = eng->sent;
    return eng;
}

void mosaico_wall_engine_destroy(mosaico_wall_engine_handle_t eng)
{
    if (!eng) return;
    wall_layout_scratch_free(eng->layout.scratch);
    free_big(eng);
}

void mosaico_wall_engine_set_zero(mosaico_wall_engine_handle_t eng, const mosaico_wall_zero_blob_t *blob)
{
    if (!eng || !blob || blob->version != WALL_STATE_ZERO_VERSION) return;
    if (!(fabsf(blob->level) < WALL_STATE_XY_EDGE) ||
        (blob->have_x && !(fabsf(blob->rx) < WALL_STATE_XY_EDGE && fabsf(blob->lx) < WALL_STATE_XY_EDGE))) return;
    wall_state_set_zero(&eng->state, blob->level);
    eng->state.have_zero_x = false;
    if (blob->have_x) {
        wall_state_set_zero_x(&eng->state, blob->rx, blob->lx);
    }
}

bool mosaico_wall_engine_get_zero(const mosaico_wall_engine_handle_t eng, mosaico_wall_zero_blob_t *out)
{
    if (!eng || !out || !eng->state.have_zero) return false;
    *out = (mosaico_wall_zero_blob_t) { WALL_STATE_ZERO_VERSION, eng->state.have_zero_x, eng->state.zero, eng->state.zero_rx, eng->state.zero_lx };
    return true;
}

void mosaico_wall_engine_request_zero(mosaico_wall_engine_handle_t eng, uint32_t now_ms, uint8_t yaw_epoch, int16_t yaw_deg)
{
    if (eng) wall_state_zero_request_yaw(&eng->state, now_ms, yaw_epoch, yaw_deg);
}

void mosaico_wall_engine_sample(mosaico_wall_engine_handle_t eng, const mosaico_wall_local_input_t *in,
                                mosaico_wall_local_status_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    if (!eng || !in) return;
    const uint32_t now_ms = in->now_ms;
    const int up_idx = edge_to_idx(in->up_edge);
    const uint8_t up = up_idx >= 0 ? (uint8_t)up_idx : WALL_LAYOUT_UP_FLAT;

    if (!in->swipe_only) {
        if (in->has_mag) {
            if (!eng->started_ms) eng->started_ms = now_ms ? now_ms : 1;
            wall_side_set_committed(&eng->side, in->paired_mask);
            eng->side_mask = wall_side_process(&eng->side, in->mag_ut[0], in->mag_ut[3], now_ms);
            wall_state_set_heading(&eng->state, in->yaw_epoch, in->yaw_deg);
            /* A top neighbor need not saturate either side sensor or flip the bottom. */
            eng->state.paired = in->paired_mask != 0;
            wall_state_sample(&eng->state, in->mag_ut, up, eng->side_mask, in->still, now_ms);
        } else {
            wall_state_no_sample(&eng->state, now_ms);
            if (!eng->state.sample_valid) eng->side_mask = 0;
        }
        wall_layout_screen_t cur;
        wall_state_fill(&eng->state, &cur);
        const bool top_known = !eng->zero_check.disturbed && cur.top_k != WALL_LAYOUT_K_UNKNOWN;
        const bool top_ev = top_known && cur.top_k >= (eng->had_top_evidence ? WALL_LAYOUT_TOP_RELEASE_K : TOP_EVIDENCE_K);
        if (!top_ev) eng->top_change_ms = 0;
        else if (!eng->zero_check.top_needs_proof && eng->top_level_known && !eng->had_top_evidence) eng->top_change_ms = now_ms;
        eng->top_level_known = top_known;
        eng->had_top_evidence = top_ev;

        if (cur.bottom != WALL_LAYOUT_BOTTOM_UNKNOWN) {
            const bool bot_f = cur.bottom == WALL_LAYOUT_BOTTOM_F;
            if (bot_f && eng->bottom_level_known && !eng->had_bottom_f) eng->bottom_change_ms = now_ms;
            else if (!bot_f) eng->bottom_change_ms = 0;
            eng->bottom_level_known = true;
            eng->had_bottom_f = bot_f;
        } else {
            eng->bottom_level_known = false;
            eng->bottom_change_ms = 0;
        }

        const wall_state_zero_result_t zr = wall_state_zero_poll(&eng->state);
        if (zr == WALL_STATE_ZERO_DONE) {
            wall_layout_job_invalidate(&eng->job, &eng->layout, now_ms);
            wall_zero_check_init(&eng->zero_check);
            out->cal_saved = true;
        } else if (zr == WALL_STATE_ZERO_FAILED || zr == WALL_STATE_ZERO_DIFFERS) {
            out->cal_notice_valid = true;
            out->cal_notice = zr == WALL_STATE_ZERO_FAILED ? MOSAICO_WALL_CAL_FAILED : MOSAICO_WALL_CAL_DIFFERS;
        }
    }

    wall_layout_screen_t st = { .id = eng->self_id, .heard_ms = now_ms };
    wall_state_fill(&eng->state, &st);
    if (eng->side.recovering && st.mag_status == WALL_LAYOUT_MAG_READY) st.mag_status = WALL_LAYOUT_MAG_SETTLING;
    for (int e = 0; e < 4; ++e) {
        const int pe = edge_to_idx(in->paired_peer_edge[e]);
        if (in->paired_peer[e] && in->paired_peer[e] != eng->self_id && pe >= 0 && !((pe ^ e) & 1)) {
            const uint8_t peu = (uint8_t)pe;
            if (e & 1) { st.side[e] = in->paired_peer[e]; st.side_edge[e] = peu; }
            else { st.seam[e] = in->paired_peer[e]; st.seam_edge[e] = peu; }
        }
        const int re = edge_to_idx(in->remember_peer_edge[e]);
        if (in->remember_peer[e] && in->remember_peer[e] != eng->self_id && re >= 0 && !((re ^ e) & 1)) {
            st.remember[e] = in->remember_peer[e];
            st.remember_edge[e] = (uint8_t)re;
            st.remember_proven |= in->remember_proven_mask & (1U << e);
        }
        const uint32_t made = own_contact_ms(eng, e), handled = st.handled_ms;
        uint32_t so = in->swipe_out_ms[e], si = in->swipe_in_ms[e];
        if ((made && (int32_t)(so - made) < 0) || (handled && (int32_t)(handled - so) > 250)) so = 0;
        if ((made && (int32_t)(si - made) < 0) || (handled && (int32_t)(handled - si) > 250)) si = 0;
        st.swipe_out_ms[e] = (so && now_ms - so < WALL_LAYOUT_SWIPE_KEEP_MS) ? so : 0;
        st.swipe_in_ms[e] = (si && now_ms - si < WALL_LAYOUT_SWIPE_KEEP_MS) ? si : 0;
        out->own_contact_ms[e] = made;
    }
    for (int side = 0; st.mag_status != WALL_LAYOUT_MAG_MISSING && side < 2; ++side) {
        const uint8_t bit = (uint8_t)(1U << (side ? 3 : 1));
        st.onset_ms[side] = (eng->side_mask & bit) ? known_moment(eng, wall_side_onset_ms(&eng->side, bit)) : 0;
    }
    st.top_change_ms = st.top_k != WALL_LAYOUT_K_UNKNOWN ? known_moment(eng, eng->top_change_ms) : 0;
    st.bottom_change_ms = st.bottom == WALL_LAYOUT_BOTTOM_F ? known_moment(eng, eng->bottom_change_ms) : 0;
    st.turn_deg = in->turn_deg; st.yaw_epoch = in->yaw_epoch; st.yaw_deg = in->yaw_deg;
    if (in->have_gravity) {
        st.tilt_g = (uint8_t)((in->tilt_strength_pct > 100 ? 100 : in->tilt_strength_pct) + 1);
        const int hi = edge_to_idx(in->tilt_hint_edge);
        st.tilt_hint = hi >= 0 ? (uint8_t)(hi + 1) : 0;
    }
    st.rssi_count = in->rssi_count > WALL_LAYOUT_RSSI_MAX ? WALL_LAYOUT_RSSI_MAX : in->rssi_count;
    for (int k = 0; k < st.rssi_count; ++k) { st.rssi_peer[k] = in->rssi_peer[k]; st.rssi_dbm[k] = in->rssi_dbm[k]; }

    if (!in->swipe_only && wall_zero_check_step(&eng->zero_check, &eng->layout, &st, now_ms)) {
        out->top_field_changed = true;
        out->top_k_flips = eng->zero_check.k; out->top_expected_flips = eng->zero_check.expected; out->top_floor_flips = eng->zero_check.floor;
    }
    st.top_disturbed = eng->zero_check.disturbed;
    st.top_needs_proof = eng->zero_check.top_needs_proof;
    if (st.top_disturbed || st.top_needs_proof) eng->top_change_ms = st.top_change_ms = out->own_contact_ms[WALL_LAYOUT_EDGE_TOP] = 0;

    const wall_layout_screen_t *was = &eng->state_queued;
    const bool top = st.top_disturbed != was->top_disturbed || st.top_needs_proof != was->top_needs_proof ||
                     k_changed(st.top_k, was->top_k) || wall_zero_check_joined(st.top_k) != wall_zero_check_joined(was->top_k);
    const bool rx = k_changed(st.rx_k, was->rx_k), lx = k_changed(st.lx_k, was->lx_k);
    const bool ly = st.bottom != was->bottom || ly_changed(st.bottom_ly, was->bottom_ly);
    if (was->id) {
        if (!top && !st.top_disturbed && !st.top_needs_proof) st.top_k = was->top_k;
        if (!rx) st.rx_k = was->rx_k;
        if (!lx) st.lx_k = was->lx_k;
        if (!ly) st.bottom_ly = was->bottom_ly;
    }
    const bool rssi_ch = was->id && wall_layout_rssi_stabilize(&st, was, WALL_LAYOUT_RSSI_HYST_DB);
    const bool yaw_ch = was->id && wall_layout_yaw_stabilize(&st, was, WALL_LAYOUT_YAW_HYST_DEG);

    eng->sent = st;
    out->urgent_decide = observe_screen_internal(eng, &st);
    const bool urgent = st.contacts != was->contacts || st.up != was->up || !same_partners(&st, was) ||
                        st.top_change_ms != was->top_change_ms || st.bottom_change_ms != was->bottom_change_ms ||
                        memcmp(st.onset_ms, was->onset_ms, sizeof(st.onset_ms)) != 0 ||
                        memcmp(st.swipe_out_ms, was->swipe_out_ms, sizeof(st.swipe_out_ms)) != 0 ||
                        memcmp(st.swipe_in_ms, was->swipe_in_ms, sizeof(st.swipe_in_ms)) != 0;
    const bool changed = !was->id || urgent || top || rx || lx || ly || rssi_ch || yaw_ch ||
                         st.mag_status != was->mag_status || st.still != was->still;
    const bool boot_settling = !was->id && st.mag_status == WALL_LAYOUT_MAG_SETTLING && eng->started_ms &&
                               (int32_t)(now_ms - eng->started_ms) < 250;
    if (!boot_settling && (!was->id || urgent || in->force_wire ||
                           wall_layout_send_due(changed, st.still, now_ms, was->heard_ms, eng->changed_ms))) {
        out->wire_len = wall_layout_encode(&st, now_ms, out->wire);
        out->wire_due = true; out->wire_changed = changed;
        eng->pending_wire_screen = st;
        out->top_or_bottom_logged = (top && st.top_k != WALL_LAYOUT_K_UNKNOWN) ||
                                    (st.bottom != WALL_LAYOUT_BOTTOM_UNKNOWN && st.bottom != was->bottom);
    }

    out->side_mask = eng->side_mask;
    out->top_disturbed = st.top_disturbed; out->top_needs_proof = st.top_needs_proof;
    out->top_k = st.top_k; out->rx_k = st.rx_k; out->lx_k = st.lx_k;
    out->bottom_flipped = st.bottom == WALL_LAYOUT_BOTTOM_F; out->prev_bottom_flipped = was->bottom == WALL_LAYOUT_BOTTOM_F;
    out->still = st.still; out->cal_state = cal_state_of(eng);
}

void mosaico_wall_engine_commit_wire(mosaico_wall_engine_handle_t eng, bool changed, uint32_t now_ms)
{
    if (!eng) return;
    if (changed) eng->changed_ms = now_ms;
    eng->state_queued = eng->pending_wire_screen;
}

bool mosaico_wall_engine_observe_wire(mosaico_wall_engine_handle_t eng, uint64_t source_id, uint32_t boot_id,
                                      const uint8_t *data, size_t len, uint32_t built_ms, uint32_t now_ms, bool *urgent_out)
{
    if (urgent_out) *urgent_out = false;
    wall_layout_screen_t st;
    if (!eng || !data || !boot_id || source_id == eng->self_id ||
        (int32_t)(now_ms - built_ms) > WALL_LAYOUT_STALE_MS ||
        !wall_layout_decode(&eng->layout, data, len, source_id, built_ms, &st)) return false;
    st.observation_boot = boot_id;
    const bool u = observe_screen_internal(eng, &st);
    if (urgent_out) *urgent_out = u;
    return true;
}

bool mosaico_wall_engine_adopt_decision(mosaico_wall_engine_handle_t eng, uint64_t sender_id,
                                        const uint8_t *data, size_t len, uint32_t built_ms, uint32_t now_ms)
{
    if (!eng || !data) return false;
    const uint64_t ol = eng->layout.leader; const uint32_t om = eng->layout.leader_ms;
    const bool ch = wall_layout_adopt_received(&eng->layout, sender_id, data, len, built_ms, now_ms);
    if (ol != eng->layout.leader || om != eng->layout.leader_ms) wall_layout_job_cancel(&eng->job);
    return ch;
}

mosaico_wall_seed_result_t mosaico_wall_engine_seed_decision(mosaico_wall_engine_handle_t eng, uint64_t sender_id,
                                                             const uint8_t *data, size_t len, uint32_t now_ms)
{
    if (!eng || !data) return MOSAICO_WALL_SEED_NONE;
    const uint64_t ol = eng->layout.leader; const uint32_t om = eng->layout.leader_ms;
    const int got = wall_layout_seed(&eng->layout, sender_id, data, len, now_ms);
    if (ol != eng->layout.leader || om != eng->layout.leader_ms) wall_layout_job_cancel(&eng->job);
    if (got == WALL_LAYOUT_SEEDED) { wall_layout_job_invalidate(&eng->job, &eng->layout, now_ms); return MOSAICO_WALL_SEEDED; }
    return got == WALL_LAYOUT_SEED_SHORT ? MOSAICO_WALL_SEED_SHORT : MOSAICO_WALL_SEED_NONE;
}

size_t mosaico_wall_engine_encode_decision(const mosaico_wall_engine_handle_t eng, uint8_t seq, uint8_t *out, size_t cap)
{
    return (eng && out) ? wall_layout_encode_decision(&eng->layout, seq, out, cap) : 0;
}

void mosaico_wall_engine_state(const mosaico_wall_engine_handle_t eng, uint32_t now_ms, mosaico_wall_engine_state_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    out->prompt_edge = MOSAICO_EDGE_NONE; out->cal_state = MOSAICO_WALL_CAL_CALIBRATING; out->decided_empty = true;
    if (!eng) return;
    const uint8_t pe = wall_layout_prompt_edge(&eng->layout, eng->self_id);
    out->leader = wall_layout_leader(&eng->layout, now_ms); out->remote_leader = eng->layout.leader;
    out->pending_ms = eng->layout.pending_ms; out->prompt_edge = pe <= 3 ? idx_to_edge((int)pe) : MOSAICO_EDGE_NONE;
    out->cal_state = cal_state_of(eng); out->ambiguous_mask = wall_layout_ambiguous_edges(&eng->layout, eng->self_id);
    out->has_pending = eng->layout.have_pending; out->decided_empty = eng->layout.decided.count == 0;
    out->decided_remote = eng->layout.decided_remote; out->whole_view = wall_layout_whole_view(&eng->layout, now_ms);
}

bool mosaico_wall_engine_holds_decision(const mosaico_wall_engine_handle_t eng, uint32_t since_ms, bool awaiting, uint32_t now_ms) { return eng && wall_layout_job_holds_decision(&eng->layout, since_ms, awaiting, now_ms); }
void mosaico_wall_engine_clear_yaw(mosaico_wall_engine_handle_t eng) { if (eng) wall_layout_yaw_clear(&eng->layout); }
void mosaico_wall_engine_cancel_job(mosaico_wall_engine_handle_t eng) { if (eng) wall_layout_job_cancel(&eng->job); }
void mosaico_wall_engine_invalidate_job(mosaico_wall_engine_handle_t eng, uint32_t now_ms) { if (eng) wall_layout_job_invalidate(&eng->job, &eng->layout, now_ms); }
void mosaico_wall_engine_stop_search(mosaico_wall_engine_handle_t eng, bool stop)
{
    if (eng) __atomic_store_n(&eng->layout.scratch->stop_search, stop, __ATOMIC_RELAXED);
}

unsigned mosaico_wall_engine_job_step(mosaico_wall_engine_handle_t eng, uint32_t now_ms, bool worker_idle, mosaico_wall_solve_stats_t *stats_out)
{
    if (!eng) return 0;
    worker_idle = worker_idle && __atomic_load_n(&eng->async_phase, __ATOMIC_ACQUIRE) == ASYNC_IDLE;
    const unsigned flags = wall_layout_job_step(&eng->job, &eng->layout, now_ms, worker_idle);
    if (worker_idle && eng->job.have_candidate) fill_stats(&eng->job.candidate.why, stats_out);
    return flags;
}

uint32_t mosaico_wall_engine_begin_async(mosaico_wall_engine_handle_t eng, uint32_t now_ms)
{
    if (!eng || __atomic_load_n(&eng->async_phase, __ATOMIC_ACQUIRE) != ASYNC_IDLE) return 0;
    const uint32_t req = wall_layout_job_begin(&eng->job, &eng->layout, now_ms);
    eng->async_layout = eng->layout;
    wall_layout_job_input(&eng->job, &eng->async_layout);
    eng->async_ev = eng->job.submitted; eng->async_max_nodes = wall_layout_job_nodes(&eng->job); eng->async_at_ms = now_ms;
    __atomic_store_n(&eng->async_phase, ASYNC_READY, __ATOMIC_RELEASE);
    return req;
}

void mosaico_wall_engine_run_async(mosaico_wall_engine_handle_t eng)
{
    enum async_phase expected = ASYNC_READY;
    if (!eng || !__atomic_compare_exchange_n(&eng->async_phase, &expected, ASYNC_RUNNING, false,
                                              __ATOMIC_ACQUIRE, __ATOMIC_RELAXED)) return;
    wall_layout_analyze_bounded(&eng->async_layout, eng->async_at_ms, &eng->async_ev,
                                eng->async_max_nodes, true, &eng->async_result);
    __atomic_store_n(&eng->async_phase, ASYNC_DONE, __ATOMIC_RELEASE);
}

unsigned mosaico_wall_engine_finish_async(mosaico_wall_engine_handle_t eng, uint32_t request_id, uint32_t now_ms, mosaico_wall_solve_stats_t *stats_out)
{
    if (!eng || __atomic_load_n(&eng->async_phase, __ATOMIC_ACQUIRE) != ASYNC_DONE ||
        request_id != eng->job.request_id) return MOSAICO_WALL_JOB_REJECTED;
    const unsigned flags = wall_layout_job_finish(&eng->job, &eng->layout, request_id, &eng->async_result, now_ms);
    if (!(flags & WALL_LAYOUT_JOB_REJECTED)) fill_stats(&eng->job.candidate.why, stats_out);
    __atomic_store_n(&eng->async_phase, ASYNC_IDLE, __ATOMIC_RELEASE);
    return flags;
}

bool mosaico_wall_engine_partner(const mosaico_wall_engine_handle_t eng, mosaico_edge_t local_edge,
                                 uint64_t *peer_id, mosaico_edge_t *peer_edge, bool *admissible, uint32_t now_ms)
{
    const int e = edge_to_idx(local_edge);
    uint64_t peer = 0; uint8_t pe = 0;
    if (!eng || e < 0 || !wall_layout_partner(&eng->layout, eng->self_id, e, &peer, &pe)) return false;
    if (peer_id) *peer_id = peer;
    if (peer_edge) *peer_edge = idx_to_edge(pe);
    if (admissible) {
        const wall_layout_seam_t seam = { eng->self_id, peer, (uint8_t)e, pe };
        *admissible = wall_layout_seam_admissible(&eng->layout, &seam, now_ms);
    }
    return true;
}

void mosaico_wall_engine_edge_info(const mosaico_wall_engine_handle_t eng, mosaico_edge_t local_edge,
                                   uint64_t actual_peer, mosaico_edge_t actual_edge,
                                   uint64_t rem_peer, mosaico_edge_t rem_edge, uint32_t now_ms, mosaico_wall_edge_info_t *out)
{
    if (!out) return;
    memset(out, 0, sizeof(*out));
    out->peer_edge = MOSAICO_EDGE_NONE;
    const int e = edge_to_idx(local_edge);
    if (!eng || e < 0) return;
    if (mosaico_wall_engine_partner(eng, local_edge, &out->peer_id, &out->peer_edge, &out->admissible, now_ms)) {
        const int pe = edge_to_idx(out->peer_edge);
        out->decided = true;
        out->swiped = wall_layout_swipe_proves(&eng->layout, eng->self_id, e, out->peer_id, pe, now_ms, MOSAICO_WALL_SWIPE_KEEP_MS);
        out->can_remember = wall_layout_seam_can_remember(&eng->layout, eng->self_id, e, out->peer_id, pe, now_ms);
        out->anchored = wall_layout_seam_anchored(&eng->layout, eng->self_id, e, out->peer_id, pe);
        out->timed_alone = wall_layout_seam_timed_alone(&eng->layout, now_ms, eng->self_id, e, out->peer_id, pe);
    }
    const bool formed = out->decided && actual_peer && actual_peer == out->peer_id && actual_edge == out->peer_edge;
    const bool dec_rem = out->decided && rem_peer && rem_peer == out->peer_id && rem_edge == out->peer_edge;
    out->top_held = (e == WALL_LAYOUT_EDGE_TOP) && (formed || dec_rem) &&
                    (eng->sent.top_disturbed || eng->sent.top_k == WALL_LAYOUT_K_UNKNOWN ||
                     eng->sent.top_k >= (int16_t)(WALL_LAYOUT_K_JOINED_FLOOR * 1000.0f));
    out->felt = (e & 1) ? (((eng->side_mask >> e) & 1U) != 0)
                        : (e == WALL_LAYOUT_EDGE_TOP ? (eng->had_top_evidence || out->top_held) : eng->had_bottom_f);
    out->rem_peer_placed_present = rem_peer && wall_layout_placed(&eng->layout, rem_peer) &&
                                   mosaico_wall_engine_peer_present(eng, rem_peer, now_ms);
}

bool mosaico_wall_engine_peer_present(const mosaico_wall_engine_handle_t eng, uint64_t peer_id, uint32_t now_ms)
{
    if (!eng || !peer_id) return false;
    const wall_layout_screen_t *s = wall_layout_heard_screen(&eng->layout, peer_id);
    return s && wall_layout_present(&eng->layout, s, now_ms);
}

void mosaico_wall_engine_format_decided(const mosaico_wall_engine_handle_t eng, char *buf, size_t cap)
{
    if (!buf || !cap) return;
    if (!eng || !eng->layout.decided.count) { (void)snprintf(buf, cap, "nothing"); return; }
    static const char *const k_edge[4] = { "TOP", "RIGHT", "BOTTOM", "LEFT" };
    size_t n = 0;
    for (int k = 0; k < eng->layout.decided.count && n < cap; ++k) {
        const wall_layout_seam_t *s = &eng->layout.decided.seam[k];
        n += (size_t)snprintf(buf + n, cap - n, "%s%04x/%s-%04x/%s", k ? " " : "",
                              (unsigned)(s->a & 0xFFFFU), k_edge[s->ea & 3U], (unsigned)(s->b & 0xFFFFU), k_edge[s->eb & 3U]);
    }
}
