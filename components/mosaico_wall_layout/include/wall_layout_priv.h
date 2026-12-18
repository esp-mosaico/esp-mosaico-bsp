/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include "wall_layout.h"

#include <stdbool.h>
#include <stdint.h>

#if defined(ESP_PLATFORM)
#include "sdkconfig.h"
#endif
#if defined(ESP_PLATFORM) && defined(CONFIG_SPIRAM_ALLOW_BSS_SEG_EXTERNAL_MEMORY)
#include "esp_attr.h"
#define WALL_LAYOUT_BIG EXT_RAM_BSS_ATTR
#else
#define WALL_LAYOUT_BIG
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define WALL_LAYOUT_EDGE_TOP 0
#define WALL_LAYOUT_EDGE_RIGHT 1
#define WALL_LAYOUT_EDGE_BOTTOM 2
#define WALL_LAYOUT_EDGE_LEFT 3
#define WALL_LAYOUT_NONE (-1)
#define WALL_LAYOUT_CELLS 8
#define WALL_LAYOUT_CELL_TOP_RIGHT 1
#define WALL_LAYOUT_CELL_RIGHT 2
#define WALL_LAYOUT_CELL_BOTTOM_LEFT 5
#define WALL_LAYOUT_CELL_LEFT 6
#define WALL_LAYOUT_CELL_TOP_LEFT 7
#define WALL_LAYOUT_TAKEN(cells, c) (((cells) >> (c)) & 1U)
#define WALL_LAYOUT_TRITS 6561
#define WALL_LAYOUT_TRITS_UNKNOWN (WALL_LAYOUT_TRITS - 1)
#define WALL_LAYOUT_PARTNER_NONE (4 * WALL_LAYOUT_SCREENS)
#define WALL_LAYOUT_PARTNERS (WALL_LAYOUT_PARTNER_NONE + 1)
#define WALL_LAYOUT_SCORE_TIE 1e-4f

typedef struct { int n, idx[WALL_LAYOUT_SCREENS]; bool recent[WALL_LAYOUT_SCREENS]; uint8_t up[WALL_LAYOUT_SCREENS]; } wall_layout_view_t;
typedef struct { int8_t a; uint8_t ea; int8_t b; uint8_t eb; } wall_layout_pair_t;

typedef struct {
    int8_t partner[WALL_LAYOUT_SCREENS][4], group[WALL_LAYOUT_SCREENS], x[WALL_LAYOUT_SCREENS], y[WALL_LAYOUT_SCREENS];
    uint8_t partner_edge[WALL_LAYOUT_SCREENS][4], rot[WALL_LAYOUT_SCREENS];
} wall_layout_grid_t;

typedef struct {
    const wall_layout_t *l;
    uint32_t now_ms;
    wall_layout_view_t v;
    wall_layout_pair_t current[2 * WALL_LAYOUT_SCREENS], decided[2 * WALL_LAYOUT_SCREENS], remembered[2 * WALL_LAYOUT_SCREENS];
    int ncurrent, ndecided, nremembered, evaluated, nodes, near_n;
    wall_layout_grid_t g;
    const float *bound[WALL_LAYOUT_SCREENS];
    float pair[WALL_LAYOUT_SCREENS][4][WALL_LAYOUT_SCREENS][4], pair_max[WALL_LAYOUT_SCREENS][4];
    float margin, best, second;
    bool truncated;
    float (*partner_best)[4][WALL_LAYOUT_PARTNERS];
    float near_score[WALL_LAYOUT_NEAR];
    int near_count[WALL_LAYOUT_NEAR], near_rank[WALL_LAYOUT_NEAR];
    wall_layout_pair_t near_seams[WALL_LAYOUT_NEAR][2 * WALL_LAYOUT_SCREENS];
} wall_layout_work_t;

static inline bool wall_layout_screen_restarted(const wall_layout_screen_t *before, const wall_layout_screen_t *after)
{
    return before->id == after->id && before->observation_boot && after->observation_boot &&
           before->observation_boot != after->observation_boot;
}

static inline bool wall_layout_pair_remembered(const wall_layout_screen_t *a, int ea,
                                               const wall_layout_screen_t *b, int eb)
{
    return a->remember[ea] == b->id && a->remember_edge[ea] == eb &&
           b->remember[eb] == a->id && b->remember_edge[eb] == ea;
}

static inline bool wall_layout_pair_proven(const wall_layout_screen_t *a, int ea,
                                           const wall_layout_screen_t *b, int eb)
{
    return wall_layout_pair_remembered(a, ea, b, eb) &&
           ((a->remember_proven >> ea) & 1U) && ((b->remember_proven >> eb) & 1U);
}

static inline bool wall_layout_flat_same_side(const wall_layout_work_t *w, int i, int ei, int j, int ej)
{
    return (ei & 1) && ei == ej && w->v.up[i] == WALL_LAYOUT_UP_FLAT && w->v.up[j] == WALL_LAYOUT_UP_FLAT;
}

const wall_layout_screen_t *wall_layout_scr(const wall_layout_work_t *w, int i);

static inline bool wall_layout_pair_remembered_active(const wall_layout_work_t *w, int i, int ei, int j, int ej)
{
    const wall_layout_screen_t *a = wall_layout_scr(w, i);
    const wall_layout_screen_t *b = wall_layout_scr(w, j);
    if (!wall_layout_pair_remembered(a, ei, b, ej)) return false;
    return !(w->l && w->l->prefer_upright_flat && wall_layout_flat_same_side(w, i, ei, j, ej) &&
             !wall_layout_pair_proven(a, ei, b, ej));
}

static inline uint32_t wall_layout_edge_onset(const wall_layout_screen_t *s, int e)
{
    switch (e) {
    case WALL_LAYOUT_EDGE_TOP: return s->top_change_ms;
    case WALL_LAYOUT_EDGE_BOTTOM: return s->bottom_change_ms;
    case WALL_LAYOUT_EDGE_RIGHT: return s->onset_ms[0];
    case WALL_LAYOUT_EDGE_LEFT: return s->onset_ms[1];
    default: return 0;
    }
}

uint64_t wall_layout_resolve(const wall_layout_t *l, uint16_t tag, bool *shared);
bool wall_layout_flat_up(uint8_t up);
int wall_layout_dir_of(int e, int rot);
bool wall_layout_same_pair(const wall_layout_pair_t *a, const wall_layout_pair_t *b);
bool wall_layout_place(const wall_layout_work_t *w, const wall_layout_pair_t *seams, int count, wall_layout_grid_t *g);
int wall_layout_placement_seams(const wall_layout_work_t *w, const wall_layout_grid_t *g, wall_layout_pair_t *seams,
                                int count);
float wall_layout_score(const wall_layout_work_t *w, const wall_layout_pair_t *seams, int count, wall_layout_grid_t *g);
uint8_t wall_layout_cell_mask(const wall_layout_grid_t *g, int n, int i);
void wall_layout_gather(wall_layout_work_t *w, const wall_layout_t *l, uint32_t now_ms);
void wall_layout_to_set(const wall_layout_work_t *w, const wall_layout_pair_t *pairs, int n, wall_layout_set_t *out);
bool wall_layout_view_fresh(const wall_layout_t *l, uint32_t now_ms);
bool wall_layout_listen_elapsed(const wall_layout_t *l, uint32_t now_ms);
void wall_layout_expire_timers(wall_layout_t *l, uint32_t now_ms);
bool wall_layout_timing_proves(const wall_layout_t *l, uint32_t now_ms, uint64_t a, int ea, uint64_t b, int eb,
                               uint32_t max_age_ms);
bool wall_layout_result_timing(const wall_layout_t *l, const wall_layout_seam_t *s, uint32_t now_ms, bool complete);
bool wall_layout_recovery_cells(const wall_layout_t *l, uint32_t now_ms, uint64_t cell[8], int8_t turn[8]);
int wall_layout_partner_in(const wall_layout_pair_t *seams, int count, int i, int e, int *pe);
enum { WALL_LAYOUT_EDGE_FREE, WALL_LAYOUT_EDGE_FEELS, WALL_LAYOUT_EDGE_UNKNOWN };
int wall_layout_edge_state(const wall_layout_screen_t *screen, int edge);
bool wall_layout_prompt_contact(const wall_layout_screen_t *screen, int edge);
int wall_layout_prompt_rank(const wall_layout_screen_t *screen, int edge);
void wall_layout_prompt_suggestion(const wall_layout_work_t *w, uint64_t *id, uint8_t *edge);
float wall_layout_domain_ll(const wall_layout_work_t *w, int i, uint8_t cells);
float wall_layout_pair_bonus(const wall_layout_work_t *w, int i, int ei, int j, int ej);
void wall_layout_age_strokes(wall_layout_t *l, int slot, const wall_layout_screen_t *next);
float wall_layout_stroke_score(const wall_layout_work_t *w, const wall_layout_pair_t *p);
bool wall_layout_swipe_contact(const wall_layout_screen_t *s, int edge);
bool wall_layout_swipe_pair_contact(const wall_layout_screen_t *a, int ea, const wall_layout_screen_t *b, int eb);
void wall_layout_prepare_pairs(wall_layout_work_t *w);
void wall_layout_prepare_bounds(wall_layout_work_t *w);
void wall_layout_prepare(wall_layout_work_t *w);
void wall_layout_search_bounded(wall_layout_work_t *w, int max_nodes, bool stoppable);
void wall_layout_search_stop(bool stop);

#ifdef __cplusplus
}
#endif
