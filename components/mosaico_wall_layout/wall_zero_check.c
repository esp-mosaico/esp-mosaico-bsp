/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "wall_zero_check.h"
#include "wall_layout_priv.h"
#include "wall_layout_swipe.h"

#include <math.h>
#include <string.h>

#define TOP 0
#define BOTTOM 2
#define MILLI 1000.0f

static const wall_layout_screen_t *screen_of(const wall_layout_t *l, uint64_t id)
{
    for (int i = 0; i < l->count; ++i) {
        if (l->screen[i].id == id) return &l->screen[i];
    }
    return NULL;
}

static bool still_long_enough(const wall_layout_screen_t *s, uint32_t now_ms)
{
    return s->still && (!s->handled_ms || (int32_t)(now_ms - s->handled_ms) >= WALL_LAYOUT_RECENT_MS);
}

static bool wall_still(const wall_layout_t *l, uint32_t now_ms)
{
    for (int i = 0; i < l->count; ++i) {
        const wall_layout_screen_t *s = &l->screen[i];
        if (wall_layout_present(l, s, now_ms) && !still_long_enough(s, now_ms)) return false;
    }
    return true;
}

void wall_zero_check_init(wall_zero_check_t *c) { memset(c, 0, sizeof(*c)); }

float wall_zero_check_floor(float expected)
{
    return (expected >= 0.0f ? WALL_ZERO_CHECK_GAIN_MIN : WALL_ZERO_CHECK_GAIN_MAX) * expected - WALL_ZERO_CHECK_SPREAD;
}

bool wall_zero_check_backed(const wall_layout_t *l, uint64_t id, uint32_t now_ms)
{
    uint64_t peer = 0;
    uint8_t pe = 0;
    const bool doubt = (wall_layout_ambiguous_edges(l, id) & (1U << TOP)) != 0;
    if (!wall_layout_partner(l, id, TOP, &peer, &pe)) return !doubt;
    if (wall_layout_swipe_proves(l, id, TOP, peer, pe, now_ms, WALL_LAYOUT_SWIPE_KEEP_MS)) return true;
    const wall_layout_screen_t *me = screen_of(l, id), *p = screen_of(l, peer);
    if (!me || !p || !wall_layout_present(l, p, now_ms) || doubt) return false;
    const bool remembered = me->remember[TOP] == peer && me->remember_edge[TOP] == pe &&
                            p->remember[pe] == id && p->remember_edge[pe] == TOP &&
                            ((me->remember_proven & (1U << TOP)) || (p->remember_proven & (1U << pe)));
    bool reads;
    if (pe == TOP) {
        reads = !p->top_disturbed && !p->top_needs_proof && p->top_k != WALL_LAYOUT_K_UNKNOWN &&
                p->top_k >= (int16_t)(WALL_LAYOUT_K_JOINED_MIN * MILLI);
    } else if (pe == BOTTOM) {
        reads = p->bottom == WALL_LAYOUT_BOTTOM_F;
    } else {
        reads = ((p->contacts >> pe) & 1U) != 0;
    }
    return remembered || reads;
}

static uint32_t oldest_neighbour_report(const wall_layout_t *l, const uint64_t cells[8], uint32_t now_ms)
{
    uint32_t oldest = 0;
    for (int i = 0; i < WALL_LAYOUT_CELLS; ++i) {
        if (!cells[i]) continue;
        const wall_layout_screen_t *s = screen_of(l, cells[i]);
        if (!s || s->mag_status != WALL_LAYOUT_MAG_READY || !still_long_enough(s, now_ms)) return UINT32_MAX;
        const uint32_t age = now_ms - s->heard_ms;
        if (age > oldest) oldest = age;
    }
    return oldest;
}

bool wall_zero_check_joined(int16_t k)
{
    return k >= (int16_t)(WALL_LAYOUT_K_JOINED_MIN * MILLI) && k <= (int16_t)(WALL_LAYOUT_K_JOINED_MAX * MILLI);
}

static bool both_tops_joined(const wall_layout_t *l, const wall_layout_screen_t *local, uint64_t peer)
{
    const wall_layout_screen_t *p = screen_of(l, peer);
    return wall_zero_check_joined(local->top_k) && p && wall_zero_check_joined(p->top_k);
}

static bool recovery_prediction(wall_zero_check_t *c, const wall_layout_t *l, const wall_layout_screen_t *local,
                                uint32_t now_ms, uint32_t *oldest_report)
{
    uint64_t cells[WALL_LAYOUT_CELLS];
    int8_t turns[WALL_LAYOUT_CELLS];
    if (!wall_layout_recovery_cells(l, now_ms, cells, turns)) return false;
    *oldest_report = oldest_neighbour_report(l, cells, now_ms);
    if (*oldest_report > WALL_ZERO_CHECK_REPORT_GAP_MS) return false;
    for (int e = 0; e < 4; ++e) {
        uint64_t peer;
        uint8_t pe;
        if (wall_layout_partner(l, l->self, e, &peer, &pe) && cells[2 * e] != peer) return false;
    }
    uint64_t top_peer = 0;
    if (!wall_zero_check_backed(l, l->self, now_ms)) {
        uint8_t pe;
        if (!wall_layout_partner(l, l->self, TOP, &top_peer, &pe) || pe != TOP ||
            !both_tops_joined(l, local, top_peer)) return false;
    }
    if (c->recovery_top_peer != top_peer || c->recovery_up != local->up ||
        memcmp(c->recovery_cells, cells, sizeof(cells)) || memcmp(c->recovery_turns, turns, sizeof(turns))) {
        c->recovery_top_peer = top_peer;
        c->recovery_up = local->up;
        memcpy(c->recovery_cells, cells, sizeof(cells));
        memcpy(c->recovery_turns, turns, sizeof(turns));
        c->pending_ms = 0;
    }
    uint8_t mask = 0;
    for (int i = 0; i < WALL_LAYOUT_CELLS; ++i) {
        if (cells[i]) mask |= (uint8_t)(1U << i);
    }
    wall_layout_predict_readings(mask, &c->expected, NULL, NULL);
    return true;
}

static bool top_clean_and_open(const wall_layout_t *l, const wall_layout_screen_t *local, float expected)
{
    uint64_t peer;
    uint8_t pe;
    return local->top_k < (int16_t)(WALL_LAYOUT_K_JOINED_MIN * MILLI) &&
           fabsf((float)local->top_k / MILLI - expected) <= WALL_ZERO_CHECK_SPREAD &&
           !(wall_layout_ambiguous_edges(l, l->self) & (1U << TOP)) &&
           !wall_layout_partner(l, l->self, TOP, &peer, &pe);
}

bool wall_zero_check_step(wall_zero_check_t *c, const wall_layout_t *l, const wall_layout_screen_t *local,
                          uint32_t now_ms)
{
    if (local->mag_status != WALL_LAYOUT_MAG_READY || local->top_k == WALL_LAYOUT_K_UNKNOWN ||
        !still_long_enough(local, now_ms)) {
        c->checked_ms = c->pending_ms = c->open_ms = 0;
        return false;
    }
    if (c->disturbed) {
        if (c->pending_ms &&
            (oldest_neighbour_report(l, c->recovery_cells, now_ms) > WALL_ZERO_CHECK_REPORT_GAP_MS ||
             (float)local->top_k / MILLI < c->floor ||
             (c->recovery_top_peer ? !both_tops_joined(l, local, c->recovery_top_peer)
                                   : !wall_zero_check_backed(l, l->self, now_ms)))) {
            c->pending_ms = 0;
        }
    } else if (!wall_still(l, now_ms) || !wall_layout_view_fresh(l, now_ms) ||
               !wall_zero_check_backed(l, l->self, now_ms)) {
        c->checked_ms = c->pending_ms = c->open_ms = 0;
        return false;
    }
    if (c->open_ms && !top_clean_and_open(l, local, c->expected)) c->open_ms = 0;
    const bool changed = !wall_layout_same_set(&c->decided, &l->decided);
    if (changed) {
        c->decided = l->decided;
        c->open_ms = 0;
        if (!c->disturbed) c->pending_ms = 0;
    }
    const uint32_t since_check = now_ms - c->checked_ms;
    if (!changed && c->checked_ms && since_check < WALL_ZERO_CHECK_EVERY_MS) return false;
    if (since_check > 2U * WALL_ZERO_CHECK_EVERY_MS) c->pending_ms = c->open_ms = 0;
    c->checked_ms = now_ms ? now_ms : 1;
    float sd;
    uint32_t oldest_report = 0;
    const bool predicted = c->disturbed ? recovery_prediction(c, l, local, now_ms, &oldest_report)
                                        : wall_layout_expected_k(l, l->self, now_ms, &c->expected, &sd);
    if (!predicted) {
        c->pending_ms = c->open_ms = 0;
        return false;
    }
    c->k = (float)local->top_k / MILLI;
    c->floor = wall_zero_check_floor(c->expected) + (c->disturbed ? WALL_ZERO_CHECK_RECOVERY_MARGIN : 0.0f);
    const bool disturbed = c->k < c->floor;
    if (c->top_needs_proof && !c->disturbed) {
        if (disturbed || !top_clean_and_open(l, local, c->expected)) c->open_ms = 0;
        else if (!c->open_ms) c->open_ms = c->checked_ms;
        else if (now_ms - c->open_ms >= WALL_ZERO_CHECK_CALM_MS) { c->top_needs_proof = false; c->open_ms = 0; }
    }
    if (disturbed == c->disturbed) { c->pending_ms = 0; return false; }
    if (!c->pending_ms) {
        if (oldest_report <= WALL_LAYOUT_EVERY_STILL_MS + WALL_LAYOUT_MIN_GAP_MS) c->pending_ms = c->checked_ms;
        return false;
    }
    const int32_t elapsed = (int32_t)(now_ms - c->pending_ms);
    if (elapsed < (int32_t)WALL_ZERO_CHECK_CALM_MS ||
        oldest_report > (uint32_t)elapsed - WALL_ZERO_CHECK_CALM_MS) return false;
    c->disturbed = disturbed;
    c->top_needs_proof = true;
    c->pending_ms = 0;
    return true;
}
