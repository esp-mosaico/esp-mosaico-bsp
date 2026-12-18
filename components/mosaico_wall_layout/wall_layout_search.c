/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
/* Exact branch-and-bound layout search over grid placements (Redelmeier order). */
#include "wall_layout_priv.h"
#include "wall_layout_result.h"

#include <string.h>

#define N WALL_LAYOUT_SCREENS
#define NONE WALL_LAYOUT_NONE
#define NO_SCORE WALL_LAYOUT_NO_SCORE
#define CELLS WALL_LAYOUT_CELLS
#define GRID (2 * N + 3)
#define MID (N + 1)
#define QUEUE (4 * N)
#define FRAMES (5 * N + 2)
#define OPTIONS (2 * N + 1)
#define TIE WALL_LAYOUT_SCORE_TIE
#define PRIO_LEAD_WEIGHT 0.5f
#define PRIO_MAX_WEIGHT 0.05f
#define STOP_EVERY 1024

enum { CELL_UNREACHED, CELL_QUEUED, CELL_EMPTY, CELL_SCREEN };
enum { FRAME_CELL, FRAME_CLOSE };

static const int8_t DX[4] = { 0, 1, 0, -1 }, DY[4] = { 1, 0, -1, 0 };
static const int8_t CELL_X[CELLS] = { 0, 1, 1, 1, 0, -1, -1, -1 };
static const int8_t CELL_Y[CELLS] = { 1, 1, 0, -1, -1, -1, 0, 1 };
static const int16_t POW3[CELLS] = { 1, 3, 9, 27, 81, 243, 729, 2187 };

typedef struct {
    uint8_t cell[GRID][GRID];
    int8_t qx[QUEUE], qy[QUEUE];
    int head, tail;
} group_t;

typedef struct {
    int8_t screen;
    uint8_t rot;
    float bound;
} option_t;

typedef struct {
    uint8_t kind;
    int8_t x, y, q_swap, open_before;
    int nopt, next, seams_before, tail_before;
    bool applied;
    float pairs_before, closed_before;
    option_t opt[OPTIONS];
} frame_t;

typedef struct {
    int ngroups, nplaced, nseams;
    int8_t open, group[N], x[N], y[N];
    uint8_t rot[N];
    float closed, pairs;
    wall_layout_pair_t seams[2 * N];
} state_t;

static WALL_LAYOUT_BIG group_t s_grp_saved[N];
static WALL_LAYOUT_BIG frame_t s_frame[FRAMES];
static group_t s_cur_grp;
static int8_t s_cur_grp_id = NONE, s_cache_open = NONE, s_prio_open = NONE;
static state_t s;
static int8_t s_off_x[4][CELLS], s_off_y[4][CELLS];
static int16_t s_rev_pow3[4][3][3], s_trits[N], s_trits_closed[N];
static int s_n;
static bool s_flat[N], s_open_ok[N], s_stop;
static uint8_t s_dead[N];
static float s_edge_prio[N][4], s_unknown[N], s_open_bound[N], s_prio[GRID][GRID];
static uint16_t s_prio_gen[GRID][GRID], s_prio_epoch;

static void offsets(void)
{
    memset(s_rev_pow3, 0, sizeof(s_rev_pow3));
    for (int r = 0; r < 4; ++r) {
        const int right = wall_layout_dir_of(WALL_LAYOUT_EDGE_RIGHT, r);
        const int up = wall_layout_dir_of(WALL_LAYOUT_EDGE_TOP, r);
        for (int c = 0; c < CELLS; ++c) {
            const int8_t ox = (int8_t)(CELL_X[c] * DX[right] + CELL_Y[c] * DX[up]);
            const int8_t oy = (int8_t)(CELL_X[c] * DY[right] + CELL_Y[c] * DY[up]);
            s_off_x[r][c] = ox;
            s_off_y[r][c] = oy;
            s_rev_pow3[r][oy + 1][ox + 1] = POW3[c];
        }
    }
}

static inline uint8_t cell_at(const group_t *g, int x, int y) { return g->cell[y][x]; }
static void cache_clear(void) { memset(s_open_ok, 0, sizeof(s_open_ok)); }

static inline void trits_touch(const group_t *g, int x, int y, int delta_open, int delta_closed)
{
    for (int dy = -1; dy <= 1; ++dy) {
        const uint8_t *row = &g->cell[y + dy][x - 1];
        for (int dx = -1; dx <= 1; ++dx) {
            if (dx == 0 && dy == 0) continue;
            const uint8_t v = row[dx + 1];
            if (v >= CELL_SCREEN) {
                const int m = v - CELL_SCREEN;
                const int16_t p3 = s_rev_pow3[s.rot[m]][1 - dy][1 - dx];
                s_trits[m] = (int16_t)(s_trits[m] + delta_open * p3);
                if (delta_closed) s_trits_closed[m] = (int16_t)(s_trits_closed[m] + delta_closed * p3);
                s_open_ok[m] = false;
            }
        }
    }
}

static inline void trits_both_at(const group_t *g, int x, int y, int rot, int16_t *out_open, int16_t *out_closed)
{
    int idx_open = 0, idx_closed = 0;
    const int8_t *ox = s_off_x[rot], *oy = s_off_y[rot];
    for (int c = 0; c < CELLS; ++c) {
        const uint8_t v = cell_at(g, x + ox[c], y + oy[c]);
        if (v >= CELL_SCREEN) { idx_open += POW3[c]; idx_closed += POW3[c]; }
        else if (v != CELL_EMPTY) idx_open += 2 * POW3[c];
    }
    *out_open = (int16_t)idx_open;
    *out_closed = (int16_t)idx_closed;
}

static inline int trits_from_nbr(const uint8_t nbr[8], int rot, bool ortho)
{
    int idx = 0;
    const int shift = (8 - rot * 2) & 7;
    for (int c = 0; c < CELLS; ++c) {
        uint8_t t = nbr[(c + shift) & 7];
        if (ortho && (c & 1) && t == 2) t = 0;
        idx += POW3[c] * t;
    }
    return idx;
}

static inline float open_bound(const wall_layout_work_t *w, int i)
{
    if (s_cache_open != s.open) { cache_clear(); s_cache_open = s.open; }
    if (!s_open_ok[i]) { s_open_bound[i] = w->bound[i][s_trits[i]]; s_open_ok[i] = true; }
    return s_open_bound[i];
}

static float bound(const wall_layout_work_t *w)
{
    float ub = s.closed + s.pairs;
    for (int i = 0; i < s_n; ++i) {
        if (s.group[i] == NONE) ub += s_unknown[i];
        else if (s.group[i] == s.open) ub += open_bound(w, i);
    }
    return ub;
}

static inline void prio_touch(int x, int y)
{
    for (int d = 0; d < 4; ++d) s_prio_gen[y + DY[d]][x + DX[d]] = 0;
}

static inline void push_around(group_t *g, int x, int y)
{
    for (int d = 0; d < 4; ++d) {
        const int nx = x + DX[d], ny = y + DY[d];
        if (g->cell[ny][nx] == CELL_UNREACHED && g->tail < QUEUE) {
            g->cell[ny][nx] = CELL_QUEUED;
            g->qx[g->tail] = (int8_t)nx;
            g->qy[g->tail++] = (int8_t)ny;
        }
    }
}

static void open_group(const wall_layout_work_t *w, int seed)
{
    if (s_cur_grp_id != NONE) s_grp_saved[s_cur_grp_id] = s_cur_grp;
    const int k = s.ngroups++;
    group_t *g = &s_cur_grp;
    s_cur_grp_id = (int8_t)k;
    memset(g->cell, CELL_UNREACHED, sizeof(g->cell));
    for (int c = 0; c < GRID; ++c) {
        g->cell[0][c] = g->cell[GRID - 1][c] = g->cell[c][0] = g->cell[c][GRID - 1] = CELL_EMPTY;
    }
    g->head = g->tail = 0;
    g->cell[MID][MID] = (uint8_t)(CELL_SCREEN + seed);
    s.open = s.group[seed] = (int8_t)k;
    s.x[seed] = s.y[seed] = MID;
    s.rot[seed] = s_flat[seed] ? 0 : w->v.up[seed];
    s_trits[seed] = WALL_LAYOUT_TRITS_UNKNOWN;
    s_trits_closed[seed] = 0;
    s.nplaced++;
    cache_clear();
    s_prio_open = NONE;
    push_around(g, MID, MID);
}

static int first_unplaced(void)
{
    for (int i = 0; i < s_n; ++i) {
        if (s.group[i] == NONE) return i;
    }
    return NONE;
}

static void apply(const wall_layout_work_t *w, frame_t *f, const option_t *o)
{
    f->seams_before = s.nseams;
    f->pairs_before = s.pairs;
    f->closed_before = s.closed;
    f->open_before = s.open;
    group_t *g = &s_cur_grp;
    f->tail_before = g->tail;
    if (f->kind == FRAME_CLOSE) {
        for (int i = 0; i < s_n; ++i) {
            if (s.group[i] == s.open) s.closed += w->bound[i][s_trits_closed[i]];
        }
        const int seed = first_unplaced();
        if (seed != NONE) open_group(w, seed);
        else s.open = NONE;
        return;
    }
    if (o->screen == NONE) {
        g->cell[f->y][f->x] = CELL_EMPTY;
        trits_touch(g, f->x, f->y, -2, 0);
        return;
    }
    const int j = o->screen;
    trits_both_at(g, f->x, f->y, o->rot, &s_trits[j], &s_trits_closed[j]);
    g->cell[f->y][f->x] = (uint8_t)(CELL_SCREEN + j);
    prio_touch(f->x, f->y);
    s.group[j] = s.open;
    s.x[j] = f->x; s.y[j] = f->y; s.rot[j] = o->rot;
    s_open_ok[j] = false;
    s.nplaced++;
    trits_touch(g, f->x, f->y, -1, 1);
    for (int d = 0; d < 4; ++d) {
        const uint8_t v = cell_at(g, f->x + DX[d], f->y + DY[d]);
        if (v < CELL_SCREEN) continue;
        const int m = v - CELL_SCREEN;
        const wall_layout_pair_t p = { (int8_t)j, (uint8_t)((d + o->rot) & 3), (int8_t)m, (uint8_t)((d + 2 + s.rot[m]) & 3) };
        s.seams[s.nseams++] = p;
        s.pairs += w->pair[p.a][p.ea][p.b][p.eb];
    }
    if (s.nplaced == s_n) {
        for (int i = 0; i < s_n; ++i) {
            if (s.group[i] == s.open) s.closed += w->bound[i][s_trits_closed[i]];
        }
        s.open = NONE;
        return;
    }
    push_around(g, f->x, f->y);
}

static void undo(frame_t *f, const option_t *o)
{
    if (f->kind == FRAME_CLOSE) {
        if (s.open != NONE && s.open != f->open_before) {
            for (int i = 0; i < s_n; ++i) {
                if (s.group[i] == s.open) { s.group[i] = NONE; s.nplaced--; }
            }
            s.ngroups--;
            s_cur_grp = s_grp_saved[f->open_before];
            s_cur_grp_id = f->open_before;
            cache_clear();
            s_prio_open = NONE;
        }
        s.open = f->open_before;
        s.closed = f->closed_before;
        return;
    }
    s.open = f->open_before;
    s.closed = f->closed_before;
    group_t *g = &s_cur_grp;
    if (o->screen != NONE) {
        for (int t = f->tail_before; t < g->tail; ++t) g->cell[g->qy[t]][g->qx[t]] = CELL_UNREACHED;
        g->tail = f->tail_before;
        prio_touch(f->x, f->y);
        s.group[o->screen] = NONE;
        s_open_ok[o->screen] = false;
        s.nplaced--;
        s.nseams = f->seams_before;
        s.pairs = f->pairs_before;
        g->cell[f->y][f->x] = CELL_QUEUED;
        trits_touch(g, f->x, f->y, 1, -1);
    } else {
        g->cell[f->y][f->x] = CELL_QUEUED;
        trits_touch(g, f->x, f->y, 2, 0);
    }
}

static void insert_option(frame_t *f, float *prio, int screen, int rot, float ub, float order)
{
    int k = f->nopt++;
    const option_t mine = { .screen = (int8_t)screen, .rot = (uint8_t)rot, .bound = ub };
    while (k > 0 && prio[k - 1] < order) { f->opt[k] = f->opt[k - 1]; prio[k] = prio[k - 1]; k--; }
    f->opt[k] = mine;
    prio[k] = order;
}

static float cell_prio(const group_t *g, int cx, int cy)
{
    bool dead_end = false;
    float max_b = 0.0f;
    int neighbors = 0;
    for (int d = 0; d < 4; ++d) {
        const uint8_t v = cell_at(g, cx + DX[d], cy + DY[d]);
        if (v < CELL_SCREEN) continue;
        neighbors++;
        const int m = v - CELL_SCREEN, em = (d + 2 + s.rot[m]) & 3;
        if (s_edge_prio[m][em] > max_b) max_b = s_edge_prio[m][em];
        dead_end |= (s_dead[m] >> em) & 1U;
    }
    return max_b * 1000.0f + (dead_end ? 100.0f : 0.0f) + (float)neighbors;
}

static int pick_cell(const group_t *g)
{
    if (s_prio_open != s.open) {
        if (++s_prio_epoch == 0) { memset(s_prio_gen, 0, sizeof(s_prio_gen)); s_prio_epoch = 1; }
        s_prio_open = s.open;
    }
    int best_q = g->head;
    float best_prio = -1e30f;
    for (int q = g->head; q < g->tail; ++q) {
        const int cx = g->qx[q], cy = g->qy[q];
        if (s_prio_gen[cy][cx] != s_prio_epoch) {
            s_prio[cy][cx] = cell_prio(g, cx, cy);
            s_prio_gen[cy][cx] = s_prio_epoch;
        }
        if (s_prio[cy][cx] > best_prio) { best_prio = s_prio[cy][cx]; best_q = q; }
    }
    return best_q;
}

static void open_frame(wall_layout_work_t *w, frame_t *f, float cut, float *cut_best)
{
    f->nopt = f->next = 0;
    f->applied = false;
    group_t *g = &s_cur_grp;
    float opt_prio[OPTIONS];
    if (g->head >= g->tail || s.nplaced == s_n) {
        f->kind = FRAME_CLOSE;
        option_t o = { .screen = NONE, .rot = 0 };
        apply(w, f, &o);
        const float ub = bound(w);
        undo(f, &o);
        if (ub < cut) { if (ub > *cut_best) *cut_best = ub; }
        else insert_option(f, opt_prio, NONE, 0, ub, ub);
        return;
    }
    f->kind = FRAME_CELL;
    const int q_pick = pick_cell(g);
    f->q_swap = (int8_t)q_pick;
    if (q_pick != g->head) {
        const int8_t tx = g->qx[g->head], ty = g->qy[g->head];
        g->qx[g->head] = g->qx[q_pick]; g->qy[g->head] = g->qy[q_pick];
        g->qx[q_pick] = tx; g->qy[q_pick] = ty;
    }
    const int fx = g->qx[g->head], fy = g->qy[g->head];
    f->x = (int8_t)fx; f->y = (int8_t)fy;
    g->head++;

    const bool last_screen = (s.nplaced + 1 == s_n), empty_closes = (g->head >= g->tail);
    float base_empty = s.closed + s.pairs, base_taken = s.closed + s.pairs;
    for (int i = 0; i < s_n; ++i) {
        if (s.group[i] == NONE) {
            base_empty += (empty_closes && last_screen) ? w->bound[i][0] : s_unknown[i];
            base_taken += s_unknown[i];
        } else if (s.group[i] == s.open) {
            const int dx = fx - s.x[i], dy = fy - s.y[i];
            const bool near = dx >= -1 && dx <= 1 && dy >= -1 && dy <= 1;
            const int16_t p3 = near ? s_rev_pow3[s.rot[i]][dy + 1][dx + 1] : 0;
            float be = 0.0f;
            if (!empty_closes) { be = near ? w->bound[i][s_trits[i] - 2 * p3] : open_bound(w, i); base_empty += be; }
            else base_empty += w->bound[i][s_trits_closed[i]];
            if (last_screen) base_taken += w->bound[i][s_trits_closed[i] + p3];
            else if (near) base_taken += w->bound[i][s_trits[i] - p3];
            else base_taken += empty_closes ? open_bound(w, i) : be;
        }
    }

    uint8_t nbr[CELLS];
    for (int c = 0; c < CELLS; ++c) {
        const uint8_t v = cell_at(g, fx + CELL_X[c], fy + CELL_Y[c]);
        nbr[c] = v >= CELL_SCREEN ? 1U : (v == CELL_EMPTY || last_screen ? 0U : 2U);
    }

    int nbeside = 0;
    int8_t beside_d[4], beside_m[4];
    uint8_t beside_em[4];
    for (int d = 0; d < 4; ++d) {
        const uint8_t v = cell_at(g, fx + DX[d], fy + DY[d]);
        if (v >= CELL_SCREEN) {
            beside_d[nbeside] = (int8_t)d;
            beside_m[nbeside] = (int8_t)(v - CELL_SCREEN);
            beside_em[nbeside++] = (uint8_t)((d + 2 + s.rot[v - CELL_SCREEN]) & 3);
        }
    }
    int trit_rot[4] = { NONE, NONE, NONE, NONE }, trit_ortho[4] = { NONE, NONE, NONE, NONE };
    const int pref_turn = (nbeside > 0 && (beside_em[0] & 1) && s.rot[beside_m[0]] == 2) ? 1 : 0;
    for (int j = 0; j < s_n; ++j) {
        if (s.group[j] != NONE) continue;
        const bool flat = s_flat[j];
        const float base_j = base_taken - s_unknown[j];
        bool ok[2] = { false, false };
        int rots[2] = { 0, 0 };
        float ubs[2] = { NO_SCORE, NO_SCORE }, pairs[2] = { 0.0f, 0.0f };
        for (int turn = 0; turn < (flat ? 2 : 1); ++turn) {
            const int rot = flat ? 2 * turn : w->v.up[j];
            bool fit = true;
            for (int b = 0; b < nbeside && fit; ++b) {
                fit = flat == s_flat[beside_m[b]] && (((beside_d[b] + rot) ^ beside_em[b]) & 1) == 0;
            }
            if (!fit) continue;
            if (trit_rot[rot] == NONE) trit_rot[rot] = trits_from_nbr(nbr, rot, false);
            float pair = 0.0f;
            for (int b = 0; b < nbeside; ++b) pair += w->pair[j][(beside_d[b] + rot) & 3][beside_m[b]][beside_em[b]];
            const float ub = base_j + w->bound[j][trit_rot[rot]] + pair;
            if (ub < cut) { if (ub > *cut_best) *cut_best = ub; continue; }
            ok[turn] = true; rots[turn] = rot; ubs[turn] = ub; pairs[turn] = pair;
        }
        float orders[2] = { ubs[0], ubs[1] };
        if (ok[0] && ok[1]) {
            if (trit_ortho[rots[0]] == NONE) trit_ortho[rots[0]] = trits_from_nbr(nbr, rots[0], true);
            if (trit_ortho[rots[1]] == NONE) trit_ortho[rots[1]] = trits_from_nbr(nbr, rots[1], true);
            const float o0 = base_j + w->bound[j][trit_ortho[rots[0]]] + pairs[0];
            const float o1 = base_j + w->bound[j][trit_ortho[rots[1]]] + pairs[1];
            if ((pref_turn ? o1 : o0) + TIE >= (pref_turn ? o0 : o1)) {
                orders[pref_turn] = ubs[0] > ubs[1] ? ubs[0] : ubs[1];
                orders[1 - pref_turn] = (ubs[0] < ubs[1] ? ubs[0] : ubs[1]) - TIE;
            }
        }
        for (int turn = 0; turn < (flat ? 2 : 1); ++turn) {
            if (ok[turn]) insert_option(f, opt_prio, j, rots[turn], ubs[turn], orders[turn]);
        }
    }
    if (base_empty < cut) { if (base_empty > *cut_best) *cut_best = base_empty; }
    else insert_option(f, opt_prio, NONE, 0, base_empty, base_empty);
}

static void close_frame(frame_t *f)
{
    if (f->kind != FRAME_CELL) return;
    group_t *g = &s_cur_grp;
    g->head--;
    const int q_pick = f->q_swap;
    if (q_pick != g->head) {
        const int8_t tx = g->qx[g->head], ty = g->qy[g->head];
        g->qx[g->head] = g->qx[q_pick]; g->qy[g->head] = g->qy[q_pick];
        g->qx[q_pick] = tx; g->qy[q_pick] = ty;
    }
}

static void gather_screens(const wall_layout_work_t *w)
{
    s_n = w->v.n;
    for (int i = 0; i < s_n; ++i) {
        const wall_layout_screen_t *sm = wall_layout_scr(w, i);
        s_flat[i] = wall_layout_flat_up(w->v.up[i]);
        s_unknown[i] = w->bound[i][WALL_LAYOUT_TRITS_UNKNOWN];
        s_dead[i] = 0;
        for (int e = 0; e < 4; ++e) {
            float b1 = 0.0f, b2 = 0.0f;
            for (int j = 0; j < s_n; ++j) {
                for (int ej = 0; ej < 4 && j != i; ++ej) {
                    const float b = w->pair[i][e][j][ej];
                    if (b > b1) { b2 = b1; b1 = b; }
                    else if (b > b2) b2 = b;
                }
            }
            s_edge_prio[i][e] = PRIO_LEAD_WEIGHT * (b1 - b2) + PRIO_MAX_WEIGHT * b1;
            if (w->pair_max[i][e] != 0.0f || sm->mag_status == WALL_LAYOUT_MAG_MISSING) continue;
            const bool dead = ((e & 1) && !((sm->contacts >> e) & 1U)) ||
                              (e == WALL_LAYOUT_EDGE_BOTTOM && sm->bottom == WALL_LAYOUT_BOTTOM_R) ||
                              (e == WALL_LAYOUT_EDGE_TOP && !sm->top_disturbed &&
                               sm->top_k != WALL_LAYOUT_K_UNKNOWN && sm->top_k < 250);
            if (dead) s_dead[i] |= (uint8_t)(1U << e);
        }
    }
    cache_clear();
    s_cache_open = s_prio_open = NONE;
}

void wall_layout_search_stop(bool stop) { __atomic_store_n(&s_stop, stop, __ATOMIC_RELAXED); }

void wall_layout_search_bounded(wall_layout_work_t *w, int max_nodes, bool stoppable)
{
    static bool ready;
    if (!ready) { offsets(); ready = true; }
    w->best = w->second = NO_SCORE;
    w->near_n = w->evaluated = w->nodes = 0;
    w->truncated = false;
    wall_layout_result_reset(w);
    if (w->v.n == 0) return;
    gather_screens(w);
    wall_layout_grid_t g;
    const float shown = wall_layout_score(w, w->decided, w->ndecided, &g);
    const float remembered = wall_layout_score(w, w->remembered, w->nremembered, &g);
    const float known = shown > remembered ? shown : remembered;
    s.ngroups = s.nplaced = s.nseams = 0;
    s.open = s_cur_grp_id = NONE;
    s.closed = s.pairs = 0.0f;
    memset(s.group, NONE, sizeof(s.group));
    open_group(w, 0);
    float cut_best = NO_SCORE;
    open_frame(w, &s_frame[0], (w->best > known ? w->best : known) - w->margin - TIE, &cut_best);
    int depth = 0;
    while (depth >= 0) {
        frame_t *f = &s_frame[depth];
        if (f->applied) { undo(f, &f->opt[f->next - 1]); f->applied = false; }
        const float cut = (w->best > known ? w->best : known) - w->margin - TIE;
        while (f->next < f->nopt && f->opt[f->next].bound < cut) {
            if (f->opt[f->next].bound > cut_best) cut_best = f->opt[f->next].bound;
            f->next++;
        }
        if (f->next >= f->nopt) { close_frame(f); depth--; continue; }
        apply(w, f, &f->opt[f->next++]);
        f->applied = true;
        w->nodes++;
        if (s.open == NONE) {
            w->evaluated++;
            wall_layout_result_keep(w, s.seams, s.nseams, s.closed + s.pairs, false);
            continue;
        }
        if (w->nodes >= max_nodes || depth + 1 >= FRAMES ||
            (stoppable && w->nodes % STOP_EVERY == 0 && __atomic_load_n(&s_stop, __ATOMIC_RELAXED))) {
            w->truncated = true;
            break;
        }
        open_frame(w, &s_frame[++depth], cut, &cut_best);
    }
    if (cut_best > w->second) w->second = cut_best;
    wall_layout_result_offer(w, w->decided, w->ndecided);
    wall_layout_result_offer(w, w->remembered, w->nremembered);
}
