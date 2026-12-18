/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "wall_layout_rssi.h"

#include <stdlib.h>
#include <string.h>

static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }
static uint16_t get16(const uint8_t *p) { return (uint16_t)((p[0] << 8) | p[1]); }

static int rssi_of(const wall_layout_screen_t *s, uint64_t peer)
{
    const int n = s->rssi_count <= WALL_LAYOUT_RSSI_MAX ? s->rssi_count : WALL_LAYOUT_RSSI_MAX;
    for (int k = 0; k < n; ++k) {
        if (s->rssi_peer[k] == peer && s->rssi_dbm[k] != WALL_LAYOUT_RSSI_NONE && s->rssi_dbm[k] < 0) {
            return s->rssi_dbm[k];
        }
    }
    return WALL_LAYOUT_RSSI_NONE;
}

bool wall_layout_rssi_observed(const wall_layout_screen_t *a, const wall_layout_screen_t *b)
{
    return rssi_of(a, b->id) != WALL_LAYOUT_RSSI_NONE || rssi_of(b, a->id) != WALL_LAYOUT_RSSI_NONE;
}

bool wall_layout_rssi_near_seam(const wall_layout_screen_t *a, int ea, const wall_layout_screen_t *b, int eb)
{
    const int ab = rssi_of(a, b->id), ba = rssi_of(b, a->id);
    if (ab == WALL_LAYOUT_RSSI_NONE || ba == WALL_LAYOUT_RSSI_NONE) return false;
    const float limit = (ea == WALL_LAYOUT_EDGE_TOP && eb == WALL_LAYOUT_EDGE_TOP)
                            ? WALL_LAYOUT_RSSI_NEAR_DBM
                            : WALL_LAYOUT_RSSI_NEAR_DBM - WALL_LAYOUT_RSSI_FREE_DB;
    return (ab > ba ? ab : ba) >= limit;
}

static bool screen_stale(const wall_layout_work_t *w, const wall_layout_screen_t *s)
{
    return w->l && s->id != w->l->self && (int32_t)(w->now_ms - s->heard_ms) > WALL_LAYOUT_STALE_MS;
}

static int best_in_view(const wall_layout_work_t *w, int idx, bool is_tx, int skip, int *count_out)
{
    const wall_layout_screen_t *si = wall_layout_scr(w, idx);
    int best = WALL_LAYOUT_RSSI_NONE, cnt = 0;
    for (int k = 0; k < w->v.n; ++k) {
        if (k == idx || k == skip) continue;
        const wall_layout_screen_t *sk = wall_layout_scr(w, k);
        if (screen_stale(w, sk)) continue;
        const int v = is_tx ? rssi_of(sk, si->id) : rssi_of(si, sk->id);
        if (v != WALL_LAYOUT_RSSI_NONE) {
            if (v > best) best = v;
            cnt++;
        }
    }
    if (count_out) *count_out = cnt;
    return best;
}

static bool dir_drop(const wall_layout_work_t *w, int r, int s, int dbm, bool clamp_near, float *drop_out)
{
    int rx_n = 0, tx_n = 0;
    int rx_best = best_in_view(w, r, false, -1, &rx_n);
    int tx_best = best_in_view(w, s, true, -1, &tx_n);
    if (clamp_near && rx_best > WALL_LAYOUT_RSSI_NEAR_DBM) rx_best = WALL_LAYOUT_RSSI_NEAR_DBM;
    if (clamp_near && tx_best > WALL_LAYOUT_RSSI_NEAR_DBM) tx_best = WALL_LAYOUT_RSSI_NEAR_DBM;
    const bool have_rx = rx_n >= 2 || (rx_n == 1 && rx_best > dbm);
    const bool have_tx = tx_n >= 2 || (tx_n == 1 && tx_best > dbm);
    if (!have_rx && !have_tx) return false;
    const float d_rx = have_rx && rx_best > dbm ? (float)(rx_best - dbm) : 0.0f;
    const float d_tx = have_tx && tx_best > dbm ? (float)(tx_best - dbm) : 0.0f;
    *drop_out = (have_rx && have_tx) ? (d_rx < d_tx ? d_rx : d_tx) : (have_tx ? d_tx : d_rx);
    return true;
}

float wall_layout_rssi_penalty(const wall_layout_work_t *w, int i, int j)
{
    const wall_layout_screen_t *a = wall_layout_scr(w, i), *b = wall_layout_scr(w, j);
    if (screen_stale(w, a) || screen_stale(w, b) || !a->still || !b->still) return 0.0f;
    const int r_ij = rssi_of(a, b->id), r_ji = rssi_of(b, a->id);
    if (r_ij == WALL_LAYOUT_RSSI_NONE && r_ji == WALL_LAYOUT_RSSI_NONE) return 0.0f;
    float drop_sum = 0.0f, d = 0.0f;
    int drop_n = 0;
    if (r_ij != WALL_LAYOUT_RSSI_NONE && dir_drop(w, i, j, r_ij, true, &d)) { drop_sum += d; drop_n++; }
    if (r_ji != WALL_LAYOUT_RSSI_NONE && dir_drop(w, j, i, r_ji, true, &d)) { drop_sum += d; drop_n++; }
    float total = 0.0f;
    if (drop_n > 0) {
        const float rel_drop = drop_sum / (float)drop_n;
        if (rel_drop > WALL_LAYOUT_RSSI_FREE_DB) {
            total = (rel_drop - WALL_LAYOUT_RSSI_FREE_DB) * WALL_LAYOUT_RSSI_REL_SLOPE;
            if (total > WALL_LAYOUT_RSSI_REL_MAX) total = WALL_LAYOUT_RSSI_REL_MAX;
        }
    }
    const int stronger = r_ij > r_ji ? r_ij : r_ji;
    if (r_ij != WALL_LAYOUT_RSSI_NONE && r_ji != WALL_LAYOUT_RSSI_NONE && stronger < WALL_LAYOUT_RSSI_FAR_DBM) {
        total += (float)(WALL_LAYOUT_RSSI_FAR_DBM - stronger) * WALL_LAYOUT_RSSI_FAR_SLOPE;
    }
    if (total > WALL_LAYOUT_RSSI_CAP) total = WALL_LAYOUT_RSSI_CAP;
    return total > 0.0f ? -total : 0.0f;
}

float wall_layout_rssi_top_penalty(const wall_layout_work_t *w, int i, int j)
{
    const wall_layout_screen_t *a = wall_layout_scr(w, i), *b = wall_layout_scr(w, j);
    if (screen_stale(w, a) || screen_stale(w, b) || !a->still || !b->still) return 0.0f;
    const int r_ij = rssi_of(a, b->id), r_ji = rssi_of(b, a->id);
    float d1 = 0.0f, d2 = 0.0f;
    if (r_ij == WALL_LAYOUT_RSSI_NONE || r_ji == WALL_LAYOUT_RSSI_NONE ||
        !dir_drop(w, i, j, r_ij, false, &d1) || !dir_drop(w, j, i, r_ji, false, &d2)) return 0.0f;
    const float top_drop = 0.5f * (d1 + d2);
    if (top_drop <= WALL_LAYOUT_RSSI_TOP_FREE_DB) return 0.0f;
    float top_pen = (top_drop - WALL_LAYOUT_RSSI_TOP_FREE_DB) * WALL_LAYOUT_RSSI_TOP_SLOPE;
    return -(top_pen > WALL_LAYOUT_RSSI_TOP_MAX ? WALL_LAYOUT_RSSI_TOP_MAX : top_pen);
}

float wall_layout_rssi_top_touch_bonus(const wall_layout_work_t *w, int i, int j)
{
    const wall_layout_screen_t *a = wall_layout_scr(w, i), *b = wall_layout_scr(w, j);
    if (screen_stale(w, a) || screen_stale(w, b) || !a->still || !b->still ||
        a->mag_status != WALL_LAYOUT_MAG_READY || b->mag_status != WALL_LAYOUT_MAG_READY) return 0.0f;
    const bool a_strong = !a->top_disturbed && !a->top_needs_proof &&
                          a->top_k != WALL_LAYOUT_K_UNKNOWN && a->top_k >= WALL_LAYOUT_PROMPT_TOP_K;
    const bool b_strong = !b->top_disturbed && !b->top_needs_proof &&
                          b->top_k != WALL_LAYOUT_K_UNKNOWN && b->top_k >= WALL_LAYOUT_PROMPT_TOP_K;
    if (a_strong == b_strong) return 0.0f;
    const wall_layout_screen_t *weak = a_strong ? b : a;
    if (!weak->top_disturbed && (weak->top_k == WALL_LAYOUT_K_UNKNOWN || weak->top_k < WALL_LAYOUT_TOP_DRIFT_MIN_K)) {
        return 0.0f;
    }
    const uint32_t ta = (a->top_disturbed || a->top_needs_proof) ? 0 : wall_layout_edge_onset(a, WALL_LAYOUT_EDGE_TOP);
    const uint32_t tb = (b->top_disturbed || b->top_needs_proof) ? 0 : wall_layout_edge_onset(b, WALL_LAYOUT_EDGE_TOP);
    if (ta && tb && !wall_layout_seam_timed(w->l, a->id, WALL_LAYOUT_EDGE_TOP, b->id, WALL_LAYOUT_EDGE_TOP)) return 0.0f;
    const int r_ij = rssi_of(a, b->id), r_ji = rssi_of(b, a->id);
    if (r_ij == WALL_LAYOUT_RSSI_NONE || r_ji == WALL_LAYOUT_RSSI_NONE ||
        r_ij < WALL_LAYOUT_RSSI_TOP_TOUCH_DBM || r_ji < WALL_LAYOUT_RSSI_TOP_TOUCH_DBM) return 0.0f;
    const int oi = best_in_view(w, i, false, j, NULL), oj = best_in_view(w, j, false, i, NULL);
    if ((oi != WALL_LAYOUT_RSSI_NONE && r_ij - oi < WALL_LAYOUT_RSSI_TOP_TOUCH_GAP_DB) ||
        (oj != WALL_LAYOUT_RSSI_NONE && r_ji - oj < WALL_LAYOUT_RSSI_TOP_TOUCH_GAP_DB)) return 0.0f;
    return WALL_LAYOUT_RSSI_TOP_TOUCH_BONUS;
}

float wall_layout_rssi_edge_penalty(const wall_layout_work_t *w, int i, int ei, int j, int ej)
{
    const float base = wall_layout_rssi_penalty(w, i, j);
    if (ei != WALL_LAYOUT_EDGE_TOP || ej != WALL_LAYOUT_EDGE_TOP) return base;
    const float top = wall_layout_rssi_top_penalty(w, i, j);
    return base < top ? base : top;
}

void wall_layout_rssi_encode(const wall_layout_screen_t *s, uint8_t *out)
{
    memset(out, 0, WALL_LAYOUT_RSSI_WIRE);
    int n = 0;
    const int limit = s->rssi_count <= WALL_LAYOUT_RSSI_MAX ? s->rssi_count : WALL_LAYOUT_RSSI_MAX;
    for (int k = 0; k < limit; ++k) {
        if (!s->rssi_peer[k] || s->rssi_dbm[k] == WALL_LAYOUT_RSSI_NONE || s->rssi_dbm[k] >= 0) continue;
        put16(&out[1 + 3 * n], wall_layout_tag(s->rssi_peer[k]));
        out[3 + 3 * n] = (uint8_t)s->rssi_dbm[k];
        n++;
    }
    out[0] = (uint8_t)n;
}

void wall_layout_rssi_decode(const wall_layout_t *l, const uint8_t *data, wall_layout_screen_t *out)
{
    out->rssi_count = 0;
    const int raw = data[0] <= WALL_LAYOUT_RSSI_MAX ? data[0] : WALL_LAYOUT_RSSI_MAX;
    int n = 0;
    for (int k = 0; k < raw; ++k) {
        const uint64_t peer = wall_layout_resolve(l, get16(&data[1 + 3 * k]), NULL);
        const int8_t dbm = (int8_t)data[3 + 3 * k];
        if (!peer || peer == out->id || dbm == WALL_LAYOUT_RSSI_NONE || dbm >= 0) continue;
        bool dup = false;
        for (int q = 0; q < n && !dup; ++q) dup = out->rssi_peer[q] == peer;
        if (!dup) {
            out->rssi_peer[n] = peer;
            out->rssi_dbm[n++] = dbm;
        }
    }
    out->rssi_count = (uint8_t)n;
}

bool wall_layout_rssi_stabilize(wall_layout_screen_t *now, const wall_layout_screen_t *was, int hyst_db)
{
    const int nn = now->rssi_count <= WALL_LAYOUT_RSSI_MAX ? now->rssi_count : WALL_LAYOUT_RSSI_MAX;
    const int wn = was->rssi_count <= WALL_LAYOUT_RSSI_MAX ? was->rssi_count : WALL_LAYOUT_RSSI_MAX;
    bool changed = nn != wn;
    for (int k = 0; k < nn; ++k) {
        bool matched = false;
        for (int q = 0; q < wn; ++q) {
            if (was->rssi_peer[q] == now->rssi_peer[k]) {
                matched = true;
                if (abs((int)now->rssi_dbm[k] - (int)was->rssi_dbm[q]) < hyst_db) now->rssi_dbm[k] = was->rssi_dbm[q];
                else changed = true;
                break;
            }
        }
        if (!matched) changed = true;
    }
    return changed;
}
