/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "wall_layout_priv.h"
#include "wall_layout_result.h"
#include "wall_layout_swipe.h"

#define NONE WALL_LAYOUT_NONE

int wall_layout_edge_state(const wall_layout_screen_t *s, int e)
{
    if (s->mag_status == WALL_LAYOUT_MAG_MISSING) return WALL_LAYOUT_EDGE_UNKNOWN;
    switch (e) {
    case WALL_LAYOUT_EDGE_TOP:
        if (s->top_disturbed) return WALL_LAYOUT_EDGE_UNKNOWN;
        if (s->top_change_ms) return WALL_LAYOUT_EDGE_FEELS;
        if (s->top_k == WALL_LAYOUT_K_UNKNOWN || wall_layout_flat_up(s->up)) return WALL_LAYOUT_EDGE_UNKNOWN;
        return s->top_k >= WALL_LAYOUT_PROMPT_TOP_K ? WALL_LAYOUT_EDGE_FEELS : WALL_LAYOUT_EDGE_FREE;
    case WALL_LAYOUT_EDGE_BOTTOM:
        return s->bottom == WALL_LAYOUT_BOTTOM_F ? WALL_LAYOUT_EDGE_FEELS : WALL_LAYOUT_EDGE_FREE;
    default:
        return ((s->contacts >> e) & 1U) ? WALL_LAYOUT_EDGE_FEELS : WALL_LAYOUT_EDGE_FREE;
    }
}

bool wall_layout_prompt_contact(const wall_layout_screen_t *s, int e)
{
    if (!s || !s->still || s->mag_status == WALL_LAYOUT_MAG_MISSING) return false;
    switch (e) {
    case WALL_LAYOUT_EDGE_TOP:
        return !s->top_disturbed && !wall_layout_flat_up(s->up) && s->top_k != WALL_LAYOUT_K_UNKNOWN &&
               s->top_k >= WALL_LAYOUT_PROMPT_TOP_K;
    case WALL_LAYOUT_EDGE_RIGHT:
    case WALL_LAYOUT_EDGE_LEFT:
        return wall_layout_edge_state(s, e) == WALL_LAYOUT_EDGE_FEELS;
    default:
        return false;
    }
}

int wall_layout_prompt_rank(const wall_layout_screen_t *s, int e)
{
    if (wall_layout_prompt_contact(s, e)) return 0;
    if (!s || !s->still || e < 0 || e >= 4 || e == WALL_LAYOUT_EDGE_BOTTOM ||
        wall_layout_edge_state(s, e) == WALL_LAYOUT_EDGE_FREE) return -1;
    for (int k = 0; k < 4; ++k) {
        if (wall_layout_prompt_contact(s, k)) return 1;
    }
    return -1;
}

static bool already_swiped(const wall_layout_work_t *w, int i, int e)
{
    const wall_layout_screen_t *a = wall_layout_scr(w, i);
    if (!a->swipe_out_ms[e] && !a->swipe_in_ms[e]) return false;
    const wall_layout_swipe_view_t view = { .layout = w->l, .indices = w->v.idx, .up = w->v.up, .count = w->v.n };
    for (int j = 0; j < w->v.n; ++j) {
        const wall_layout_screen_t *b = wall_layout_scr(w, j);
        for (int f = 0; f < 4 && j != i; ++f) {
            if (wall_layout_swipe_proves(w->l, a->id, e, b->id, f, w->now_ms, WALL_LAYOUT_SWIPE_KEEP_MS) &&
                wall_layout_swipe_bonus(&view, a, e, b, f) > 0.0f) return true;
        }
    }
    return false;
}

void wall_layout_prompt_suggestion(const wall_layout_work_t *w, uint64_t *id, uint8_t *edge)
{
    *id = 0;
    *edge = WALL_LAYOUT_NO_PROMPT;
    const int n = w->near_n;
    if (!n) return;
    int best_rank = 4;
    float best_left = 1e30f;
    for (int i = 0; i < w->v.n; ++i) {
        for (int e = 0; e < 4; ++e) {
            const int rank = wall_layout_prompt_rank(wall_layout_scr(w, i), e);
            if (rank < 0 || !wall_layout_result_ambiguous(w, i, e) ||
                (rank == 0 && wall_layout_result_possible(w, i, e, WALL_LAYOUT_PARTNER_NONE))) continue;
            const int ask_rank = rank + (already_swiped(w, i, e) ? 2 : 0);
            int8_t peer[WALL_LAYOUT_NEAR];
            uint8_t peer_edge[WALL_LAYOUT_NEAR], count[WALL_LAYOUT_NEAR];
            int np = 0;
            bool occupied = true;
            for (int m = 0; m < n; ++m) {
                int pe;
                const int j = wall_layout_partner_in(w->near_seams[m], w->near_count[m], i, e, &pe);
                if (j == NONE && rank == 0) { occupied = false; break; }
                int q = 0;
                while (q < np && !(peer[q] == j && (j == NONE || peer_edge[q] == pe))) q++;
                if (q == np) { peer[np] = (int8_t)j; peer_edge[np] = (uint8_t)pe; count[np++] = 0; }
                count[q]++;
            }
            if (!occupied) continue;
            int left = 0;
            for (int q = 0; q < np; ++q) left += (int)count[q] * (int)count[q];
            if (ask_rank < best_rank || (ask_rank == best_rank && (float)left < best_left)) {
                best_rank = ask_rank;
                best_left = (float)left;
                *id = wall_layout_scr(w, i)->id;
                *edge = (uint8_t)e;
            }
        }
    }
    if (!*id && w->truncated) {
        for (int rep = 0; rep < 2 && !*id; ++rep) {
            for (int i = 0; i < w->v.n && !*id; ++i) {
                for (int e = 0; e < 4; ++e) {
                    int pe;
                    if (wall_layout_prompt_contact(wall_layout_scr(w, i), e) &&
                        wall_layout_partner_in(w->near_seams[0], w->near_count[0], i, e, &pe) != NONE &&
                        (int)already_swiped(w, i, e) == rep) {
                        *id = wall_layout_scr(w, i)->id;
                        *edge = (uint8_t)e;
                        break;
                    }
                }
            }
        }
    }
}
