/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "wall_layout_priv.h"

#include <math.h>

#define N WALL_LAYOUT_SCREENS
#define NONE WALL_LAYOUT_NONE
#define CELLS WALL_LAYOUT_CELLS
#define EDGE_TOP WALL_LAYOUT_EDGE_TOP
#define EDGE_RIGHT WALL_LAYOUT_EDGE_RIGHT
#define EDGE_BOTTOM WALL_LAYOUT_EDGE_BOTTOM
#define EDGE_LEFT WALL_LAYOUT_EDGE_LEFT

static const int8_t CELL_EDGE[CELLS] = { EDGE_TOP, EDGE_TOP, EDGE_RIGHT, EDGE_BOTTOM, EDGE_BOTTOM, EDGE_BOTTOM, EDGE_LEFT, EDGE_TOP };
static const int8_t CELL_THEN[CELLS] = { NONE, EDGE_RIGHT, NONE, EDGE_RIGHT, NONE, EDGE_LEFT, NONE, EDGE_LEFT };

bool wall_layout_partner(const wall_layout_t *l, uint64_t id, int edge, uint64_t *peer, uint8_t *peer_edge)
{
    for (int k = 0; k < l->decided.count; ++k) {
        const wall_layout_seam_t *s = &l->decided.seam[k];
        if (s->a == id && s->ea == edge) { *peer = s->b; *peer_edge = s->eb; return true; }
        if (s->b == id && s->eb == edge) { *peer = s->a; *peer_edge = s->ea; return true; }
    }
    return false;
}

uint8_t wall_layout_prompt_edge(const wall_layout_t *l, uint64_t id)
{
    return l->prompt_id && l->prompt_id == id ? l->prompt_edge : WALL_LAYOUT_NO_PROMPT;
}

uint8_t wall_layout_ambiguous_edges(const wall_layout_t *l, uint64_t id)
{
    uint8_t mask = 0;
    for (int k = 0; k < l->ambiguous_count; ++k) if (l->ambiguous[k].id == id) mask |= (uint8_t)(1U << l->ambiguous[k].edge);
    return mask;
}

static void keep_component(wall_layout_work_t *w, int center)
{
    uint32_t comp = 1U << center, before;
    do {
        before = comp;
        for (int k = 0; k < w->ndecided; ++k) {
            const uint32_t ends = (1U << w->decided[k].a) | (1U << w->decided[k].b);
            if (comp & ends) comp |= ends;
        }
    } while (comp != before);
    int kept = 0;
    for (int k = 0; k < w->ndecided; ++k) if (comp & (1U << w->decided[k].a)) w->decided[kept++] = w->decided[k];
    w->ndecided = kept;
}

static bool decided_grid(const wall_layout_t *l, uint64_t id, uint32_t now_ms, wall_layout_work_t *w, int *i, bool local_recovery)
{
    wall_layout_gather_ex(w, l, now_ms, local_recovery);
    *i = wall_layout_view_index(w, id);
    if (*i == NONE) return false;
    if (local_recovery) keep_component(w, *i);
    return wall_layout_place(w, w->decided, w->ndecided, &w->g);
}

bool wall_layout_expected_k(const wall_layout_t *l, uint64_t id, uint32_t now_ms, float *k, float *sd)
{
    wall_layout_work_t *w = &l->scratch->view_work;
    int i;
    if (!decided_grid(l, id, now_ms, w, &i, false)) return false;
    float var;
    wall_layout_predict_top(wall_layout_cell_mask(&w->g, w->v.n, i), k, &var);
    *sd = sqrtf(var);
    return true;
}

bool wall_layout_recovery_cells(const wall_layout_t *l, uint32_t now_ms, uint64_t cell[8], int8_t turn[8])
{
    wall_layout_work_t *w = &l->scratch->view_work;
    int i;
    if (!decided_grid(l, l->self, now_ms, w, &i, true)) return false;
    const wall_layout_grid_t *g = &w->g;
    for (int c = 0; c < CELLS; ++c) {
        const int j = wall_layout_grid_beyond(g, w->v.n, i, CELL_EDGE[c], CELL_THEN[c]);
        cell[c] = j != NONE ? wall_layout_scr(w, j)->id : 0;
        turn[c] = (int8_t)(j != NONE ? (g->rot[j] - g->rot[i]) & 3 : -1);
    }
    return true;
}

static inline bool standing_still(const wall_layout_screen_t *s, uint8_t up, uint32_t now_ms)
{
    return s && up < 4 && s->still && s->mag_status == WALL_LAYOUT_MAG_READY &&
           (!s->handled_ms || (int32_t)(now_ms - s->handled_ms) >= WALL_LAYOUT_PROMPT_QUIET_MS);
}

static bool timing_proves(const wall_layout_t *l, uint32_t now_ms, uint64_t a, int ea,
                          uint64_t b, int eb, uint32_t max_age_ms, bool standing_axis)
{
    const wall_layout_screen_t *sa = wall_layout_heard_screen(l, a), *sb = wall_layout_heard_screen(l, b);
    if (!sa || !sb || sa == sb || !wall_layout_present(l, sa, now_ms) || !wall_layout_present(l, sb, now_ms) ||
        wall_layout_onset_bonus(sa, ea, sb, eb) <= 0.0f ||
        (max_age_ms && (now_ms - wall_layout_contact_ms(sa, ea) >= max_age_ms ||
                        now_ms - wall_layout_contact_ms(sb, eb) >= max_age_ms))) return false;
    uint8_t eff_up[N];
    if (standing_axis) wall_layout_effective_ups(l, now_ms, eff_up);
    for (int i = 0; i < l->count; ++i) {
        const wall_layout_screen_t *x = &l->screen[i];
        if (!wall_layout_present(l, x, now_ms)) continue;
        const bool skip_other = standing_axis && standing_still(x, eff_up[i], now_ms);
        for (int e = 0; e < 4; ++e) {
            if (skip_other && ((ea ^ e) & 1)) continue;
            if ((x != sb || e != eb) && x != sa && wall_layout_onset_bonus(sa, ea, x, e) > 0.0f) return false;
            if ((x != sa || e != ea) && x != sb && wall_layout_onset_bonus(sb, eb, x, e) > 0.0f) return false;
        }
    }
    return true;
}

bool wall_layout_timing_proves(const wall_layout_t *l, uint32_t now_ms, uint64_t a, int ea, uint64_t b, int eb, uint32_t max_age_ms)
{
    return timing_proves(l, now_ms, a, ea, b, eb, max_age_ms, false);
}

bool wall_layout_result_timing(const wall_layout_t *l, const wall_layout_seam_t *s, uint32_t now_ms, bool complete)
{
    const wall_layout_screen_t *sa = wall_layout_heard_screen(l, s->a), *sb = wall_layout_heard_screen(l, s->b);
    bool separate_axes = false;
    if (complete && sa && sb && ((s->ea ^ s->eb) & 1) == 0) {
        uint8_t eff_up[N];
        wall_layout_effective_ups(l, now_ms, eff_up);
        separate_axes = standing_still(sa, eff_up[sa - l->screen], now_ms) &&
                        standing_still(sb, eff_up[sb - l->screen], now_ms);
    }
    return timing_proves(l, now_ms, s->a, s->ea, s->b, s->eb, WALL_LAYOUT_FAST_PROOF_MS, separate_axes);
}
