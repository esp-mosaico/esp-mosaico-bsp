/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "wall_layout.h"
#include "wall_layout_priv.h"

#include <math.h>
#include <stdlib.h>
#include <pthread.h>
#include <string.h>

#ifdef ESP_PLATFORM
#include "esp_attr.h"
#else
#define EXT_RAM_BSS_ATTR
#endif

#define EDGE_TOP WALL_LAYOUT_EDGE_TOP
#define EDGE_RIGHT WALL_LAYOUT_EDGE_RIGHT
#define EDGE_BOTTOM WALL_LAYOUT_EDGE_BOTTOM
#define EDGE_LEFT WALL_LAYOUT_EDGE_LEFT
#define NONE WALL_LAYOUT_NONE
#define N WALL_LAYOUT_SCREENS
#define WIRE_VERSION 8
#define WIRE_MAG_SHIFT 6
#define WIRE_TOP_DISTURBED (1U << 3)
#define WIRE_TOP_NEEDS_PROOF (1U << 6)  /* TOP's remembered edge flags at byte 42 */
#define AGE_NEVER 0xFFFFU
#define LOG_SQRT_2PI 0.9189385f
#define MILLI 1000.0f
#define NO_SCORE WALL_LAYOUT_NO_SCORE
#define CELLS WALL_LAYOUT_CELLS
#define CELL_TOP_RIGHT WALL_LAYOUT_CELL_TOP_RIGHT
#define CELL_RIGHT WALL_LAYOUT_CELL_RIGHT
#define CELL_BOTTOM_LEFT WALL_LAYOUT_CELL_BOTTOM_LEFT
#define CELL_LEFT WALL_LAYOUT_CELL_LEFT
#define CELL_TOP_LEFT WALL_LAYOUT_CELL_TOP_LEFT
#define TAKEN WALL_LAYOUT_TAKEN
#define DECISION_HEAD 5
#define DECISION_SEAM 2
#define DECISION_NODE 3
_Static_assert(N <= 16, "decision endpoints have a four-bit node index");
_Static_assert(DECISION_HEAD + DECISION_SEAM * 2 * N + DECISION_NODE * N <= WALL_LAYOUT_DECISION_MAX,
               "all seams and ambiguity masks must fit together");

static const int8_t DX[4] = { 0, 1, 0, -1 };
static const int8_t DY[4] = { 1, 0, -1, 0 };
static const int8_t CELL_EDGE[CELLS] = { EDGE_TOP, EDGE_TOP, EDGE_RIGHT, EDGE_BOTTOM, EDGE_BOTTOM, EDGE_BOTTOM, EDGE_LEFT,
                                         EDGE_TOP };
static const int8_t CELL_THEN[CELLS] = { NONE, EDGE_RIGHT, NONE, EDGE_RIGHT, NONE, EDGE_LEFT, NONE, EDGE_LEFT };
static const int16_t POW3[CELLS] = { 1, 3, 9, 27, 81, 243, 729, 2187 };

static const float TOP_EFFECT[CELLS] = { 1.03f, 0.62f, -0.15f, -0.55f, -0.89f, 0.37f, 0.03f, -0.38f };
static const float RX_EFFECT[CELLS] = { 0.00f, -1.00f, 0.00f, -1.15f, -0.10f, 0.25f, -0.70f, 0.30f };
static const float LX_EFFECT[CELLS] = { 0.05f, 0.21f, -0.68f, 0.23f, -0.42f, -1.66f, 0.00f, -0.83f };

const wall_layout_screen_t *wall_layout_scr(const wall_layout_work_t *w, int i) { return &w->l->screen[w->v.idx[i]]; }
bool wall_layout_flat_up(uint8_t up) { return up > 3; }
int wall_layout_dir_of(int e, int rot) { return (e - rot) & 3; }

static bool facing(const wall_layout_work_t *w, int i, int ea, int j, int eb)
{
    if ((ea & 1) != (eb & 1)) return false;
    const uint8_t ua = w->v.up[i], ub = w->v.up[j];
    const bool flat = wall_layout_flat_up(ua);
    if (flat != wall_layout_flat_up(ub)) return false;
    return flat || wall_layout_dir_of(eb, ub) == ((wall_layout_dir_of(ea, ua) + 2) & 3);
}

bool wall_layout_same_pair(const wall_layout_pair_t *a, const wall_layout_pair_t *b)
{
    return (a->a == b->a && a->ea == b->ea && a->b == b->b && a->eb == b->eb) ||
           (a->a == b->b && a->ea == b->eb && a->b == b->a && a->eb == b->ea);
}

static void init_ll_tables(void);

void wall_layout_init(wall_layout_t *l, uint64_t self, wall_layout_scratch_t *scratch)
{
    init_ll_tables();
    memset(l, 0, sizeof(*l));
    l->self = self;
    l->scratch = scratch;
    l->prompt_edge = WALL_LAYOUT_NO_PROMPT;
}

static void keep_moment(uint32_t *ms, uint32_t was)
{
    const int32_t apart = (int32_t)(*ms - was);
    if (*ms && was && apart > -WALL_LAYOUT_MOMENT_SAME_MS && apart < WALL_LAYOUT_MOMENT_SAME_MS) *ms = was;
}

static void keep_moments(wall_layout_screen_t *s, const wall_layout_screen_t *was)
{
    keep_moment(&s->handled_ms, was->handled_ms); keep_moment(&s->top_change_ms, was->top_change_ms);
    keep_moment(&s->bottom_change_ms, was->bottom_change_ms);
    for (int k = 0; k < 2; ++k) keep_moment(&s->onset_ms[k], was->onset_ms[k]);
    for (int e = 0; e < 4; ++e) { keep_moment(&s->swipe_out_ms[e], was->swipe_out_ms[e]); keep_moment(&s->swipe_in_ms[e], was->swipe_in_ms[e]); }
}

void wall_layout_heard(wall_layout_t *l, const wall_layout_screen_t *s)
{
    int slot = NONE, oldest = NONE;
    for (int i = 0; i < l->count; ++i) {
        if (l->screen[i].id == s->id) { slot = i; break; }
        if (l->screen[i].id != l->self &&
            (oldest == NONE || (int32_t)(l->screen[i].heard_ms - l->screen[oldest].heard_ms) < 0)) {
            oldest = i;
        }
    }
    if (slot == NONE && l->count < WALL_LAYOUT_SCREENS) {
        slot = l->count++;
    } else if (slot == NONE && oldest != NONE) {
        const bool gone = (int32_t)(s->heard_ms - l->screen[oldest].heard_ms) >= WALL_LAYOUT_STALE_MS;
        slot = gone || s->id == l->self ? oldest : NONE;
        if (slot != NONE) l->dropped_ms = l->screen[oldest].heard_ms ? l->screen[oldest].heard_ms : 1;
    }
    if (!l->listen_ms) {
        l->listen_ms = s->heard_ms ? s->heard_ms : 1;
        l->listen_done = false;
    }
    wall_layout_expire_timers(l, s->heard_ms);
    if (slot == NONE) {
        l->refused_ms = s->heard_ms ? s->heard_ms : 1;
        return;
    }
    wall_layout_screen_t next = *s;
    if (l->screen[slot].id == s->id && s->id != l->self) {
        if ((int32_t)(s->heard_ms - l->screen[slot].heard_ms) < 0) return;
        if (!wall_layout_screen_restarted(&l->screen[slot], s)) keep_moments(&next, &l->screen[slot]);
    }
    wall_layout_age_strokes(l, slot, &next);
    if (l->screen[slot].id == next.id) wall_layout_result_recontact(l, &l->screen[slot], &next);
    wall_layout_yaw_heard(l, &l->screen[slot], &next);
    l->screen[slot] = next;
    for (int e = 0; e < 4; ++e) {
        if (next.swipe_out_ms[e] || next.swipe_in_ms[e]) {
            wall_layout_yaw_purge_swiped(l, next.heard_ms);
            break;
        }
    }
}

static int occupant(const wall_layout_grid_t *g, int n, int group, int x, int y)
{
    for (int i = 0; i < n; ++i) if (g->group[i] == group && g->x[i] == x && g->y[i] == y) return i;
    return NONE;
}

bool wall_layout_place(const wall_layout_work_t *w, const wall_layout_pair_t *seams, int count, wall_layout_grid_t *g)
{
    const int n = w->v.n;
    memset(g->partner, NONE, sizeof(g->partner));
    memset(g->group, NONE, sizeof(g->group));
    for (int i = 0; i < count; ++i) {
        const wall_layout_pair_t *p = &seams[i];
        if (g->partner[p->a][p->ea] != NONE || g->partner[p->b][p->eb] != NONE) return false;
        g->partner[p->a][p->ea] = p->b; g->partner_edge[p->a][p->ea] = p->eb;
        g->partner[p->b][p->eb] = p->a; g->partner_edge[p->b][p->eb] = p->ea;
    }
    int group = 0, queue[WALL_LAYOUT_SCREENS];
    for (int s = 0; s < n; ++s) {
        if (g->group[s] != NONE) continue;
        g->group[s] = (int8_t)group;
        g->x[s] = g->y[s] = 0;
        g->rot[s] = wall_layout_flat_up(w->v.up[s]) ? 0 : w->v.up[s];
        int head = 0, tail = 0;
        queue[tail++] = s;
        while (head < tail) {
            const int a = queue[head++];
            for (int e = 0; e < 4; ++e) {
                const int b = g->partner[a][e];
                if (b == NONE) continue;
                const int d = wall_layout_dir_of(e, g->rot[a]), facing_dir = (d + 2) & 3, eb = g->partner_edge[a][e];
                const int x = g->x[a] + DX[d], y = g->y[a] + DY[d];
                if (wall_layout_flat_up(w->v.up[b]) != wall_layout_flat_up(w->v.up[a])) return false;
                const int rot = wall_layout_flat_up(w->v.up[b]) ? ((eb - facing_dir) & 3) : w->v.up[b];
                if (!wall_layout_flat_up(w->v.up[b]) && wall_layout_dir_of(eb, rot) != facing_dir) return false;
                if (g->group[b] != NONE) {
                    if (g->group[b] != group || g->x[b] != x || g->y[b] != y || g->rot[b] != rot) return false;
                    continue;
                }
                g->group[b] = (int8_t)group; g->x[b] = (int8_t)x; g->y[b] = (int8_t)y; g->rot[b] = (uint8_t)rot;
                queue[tail++] = b;
            }
        }
        group++;
    }
    for (int i = 0; i < n; ++i) {
        if (occupant(g, n, g->group[i], g->x[i], g->y[i]) != i) return false;
    }
    return true;
}

int wall_layout_grid_beyond(const wall_layout_grid_t *g, int n, int i, int e1, int e2)
{
    const int d1 = wall_layout_dir_of(e1, g->rot[i]);
    int x = g->x[i] + DX[d1], y = g->y[i] + DY[d1];
    if (e2 != NONE) { const int d2 = wall_layout_dir_of(e2, g->rot[i]); x += DX[d2]; y += DY[d2]; }
    return occupant(g, n, g->group[i], x, y);
}

uint8_t wall_layout_cell_mask(const wall_layout_grid_t *g, int n, int i)
{
    uint8_t mask = 0;
    for (int c = 0; c < CELLS; ++c) mask |= wall_layout_grid_beyond(g, n, i, CELL_EDGE[c], CELL_THEN[c]) != NONE ? (uint8_t)(1U << c) : 0U;
    return mask;
}

static EXT_RAM_BSS_ATTR float s_top_mean[256];
static EXT_RAM_BSS_ATTR float s_rx_mean[256];
static EXT_RAM_BSS_ATTR float s_lx_mean[256];
static float s_log_side[2][2], s_log_bot_free_r, s_log_bot_join_r, s_log_bot_join_flat, s_x_sd;
static bool s_tables_ready;
static pthread_mutex_t s_table_lock = PTHREAD_MUTEX_INITIALIZER;

static void init_ll_tables(void)
{
    if (__atomic_load_n(&s_tables_ready, __ATOMIC_ACQUIRE)) return;
    pthread_mutex_lock(&s_table_lock);
    if (__atomic_load_n(&s_tables_ready, __ATOMIC_RELAXED)) {
        pthread_mutex_unlock(&s_table_lock);
        return;
    }
    s_top_mean[0] = 0.0f;
    s_rx_mean[0] = 0.0f;
    s_lx_mean[0] = 0.0f;
    for (int c = 0; c < CELLS; ++c) {
        const int bit = 1 << c;
        for (int m = 0; m < bit; ++m) {
            s_top_mean[m | bit] = s_top_mean[m] + TOP_EFFECT[c];
            s_rx_mean[m | bit] = s_rx_mean[m] + RX_EFFECT[c];
            s_lx_mean[m | bit] = s_lx_mean[m] + LX_EFFECT[c];
        }
    }
    s_log_side[0][0] = logf(1.0f - WALL_LAYOUT_SIDE_FREE); s_log_side[0][1] = logf(WALL_LAYOUT_SIDE_FREE);
    s_log_side[1][0] = logf(1.0f - WALL_LAYOUT_SIDE_JOINED); s_log_side[1][1] = logf(WALL_LAYOUT_SIDE_JOINED);
    s_log_bot_free_r = logf(1.0f - WALL_LAYOUT_BOTTOM_STUCK_F - WALL_LAYOUT_BOTTOM_EDGE_F);
    s_log_bot_join_r = logf(1.0f - WALL_LAYOUT_BOTTOM_JOINED_F);
    s_log_bot_join_flat = logf(WALL_LAYOUT_BOTTOM_JOINED_F / WALL_LAYOUT_LY_RANGE);
    s_x_sd = WALL_LAYOUT_K_X_SD;
    __atomic_store_n(&s_tables_ready, true, __ATOMIC_RELEASE);
    pthread_mutex_unlock(&s_table_lock);
}

void wall_layout_predict_readings(uint8_t cells, float *top, float *rx, float *lx)
{
    init_ll_tables();
    if (top) *top = s_top_mean[cells];
    if (rx) *rx = s_rx_mean[cells];
    if (lx) *lx = s_lx_mean[cells];
}

void wall_layout_predict_top(uint8_t cells, float *mean, float *var)
{
    init_ll_tables();
    *mean = s_top_mean[cells];
    *var = WALL_LAYOUT_K_REF_SD * WALL_LAYOUT_K_REF_SD + (cells ? WALL_LAYOUT_K_AROUND_SD * WALL_LAYOUT_K_AROUND_SD : 0.0f);
}

static inline float normal_sd(float x, float mean, float var, float sd)
{
    const float d = x - mean;
    return expf(-0.5f * d * d / var - LOG_SQRT_2PI) / sd;
}

static float normal(float x, float mean, float var) { return normal_sd(x, mean, var, sqrtf(var)); }

static float band(float k, float lo, float hi)
{
    const float s = WALL_LAYOUT_K_CLASS_EDGE * 1.4142136f;
    return 0.5f * (erff((k - lo) / s) - erff((k - hi) / s)) / (hi - lo);
}

static float top_loglik_sd(float k, float mean, float var, float sd, float var_b, float sd_b, bool joined,
                           float loose)
{
    if (joined && k < WALL_LAYOUT_K_JOINED_FLOOR) {
        return logf(WALL_LAYOUT_K_BELOW_FLOOR);
    }
    const float stuck = joined ? 0.0f : WALL_LAYOUT_STUCK;
    const float p = (1.0f - WALL_LAYOUT_OUTLIER - stuck - WALL_LAYOUT_K_LOOSE) * normal_sd(k, mean, var, sd) +
                    WALL_LAYOUT_K_LOOSE * loose +
                    stuck * normal_sd(k, mean + WALL_LAYOUT_K_BELOW, var_b, sd_b) +
                    WALL_LAYOUT_OUTLIER / WALL_LAYOUT_K_RANGE;
    return logf(p);
}

static float bottom_loglik(const wall_layout_work_t *w, int i, uint8_t cells)
{
    init_ll_tables();
    const wall_layout_screen_t *s = wall_layout_scr(w, i);
    if (s->bottom == WALL_LAYOUT_BOTTOM_UNKNOWN) return 0.0f;
    const bool f = s->bottom == WALL_LAYOUT_BOTTOM_F;
    if (!TAKEN(cells, 4)) {
        if (!f) return s_log_bot_free_r;
        float p = WALL_LAYOUT_BOTTOM_STUCK_F / WALL_LAYOUT_LY_RANGE;
        if (s->bottom_ly != WALL_LAYOUT_LY_NONE) {
            p += WALL_LAYOUT_BOTTOM_EDGE_F *
                 normal((float)s->bottom_ly, WALL_LAYOUT_LY_EDGE, WALL_LAYOUT_LY_EDGE_SD * WALL_LAYOUT_LY_EDGE_SD);
        }
        return logf(p);
    }
    if (!f) return s_log_bot_join_r;
    const bool sitting = wall_layout_flat_up(w->v.up[i]) || w->v.up[i] == EDGE_TOP;
    if (!sitting || s->bottom_ly == WALL_LAYOUT_LY_NONE) return s_log_bot_join_flat;
    const float mean = TAKEN(cells, CELL_BOTTOM_LEFT) ? WALL_LAYOUT_LY_SHARED : WALL_LAYOUT_LY_ALONE;
    const float p = (1.0f - WALL_LAYOUT_OUTLIER) * normal((float)s->bottom_ly, mean, WALL_LAYOUT_LY_SD * WALL_LAYOUT_LY_SD) +
                    WALL_LAYOUT_OUTLIER / WALL_LAYOUT_LY_RANGE;
    return logf(WALL_LAYOUT_BOTTOM_JOINED_F * p);
}

static float x_loglik(const wall_layout_screen_t *s, uint8_t cells)
{
    if (!s->still) return 0.0f;
    float total = 0.0f;
    const float var = WALL_LAYOUT_K_X_SD * WALL_LAYOUT_K_X_SD;
    if (s->rx_k != WALL_LAYOUT_K_UNKNOWN && !TAKEN(cells, CELL_RIGHT)) {
        total += logf((1.0f - WALL_LAYOUT_OUTLIER_X) * normal_sd((float)s->rx_k / MILLI, s_rx_mean[cells], var, s_x_sd) +
                      WALL_LAYOUT_OUTLIER_X / WALL_LAYOUT_K_RANGE);
    }
    if (s->lx_k != WALL_LAYOUT_K_UNKNOWN && !TAKEN(cells, CELL_LEFT)) {
        total += logf((1.0f - WALL_LAYOUT_OUTLIER_X) * normal_sd((float)s->lx_k / MILLI, s_lx_mean[cells], var, s_x_sd) +
                      WALL_LAYOUT_OUTLIER_X / WALL_LAYOUT_K_RANGE);
    }
    return total;
}

static bool mag_unready(const wall_layout_screen_t *s)
{
    return s->mag_status == WALL_LAYOUT_MAG_MISSING ||
           (s->mag_status == WALL_LAYOUT_MAG_SETTLING && s->contacts == 0 &&
            s->top_k == WALL_LAYOUT_K_UNKNOWN && s->bottom == WALL_LAYOUT_BOTTOM_UNKNOWN);
}

float wall_layout_domain_ll(const wall_layout_work_t *w, int i, uint8_t cells)
{
    init_ll_tables();
    const wall_layout_screen_t *s = wall_layout_scr(w, i);
    if (mag_unready(s)) return 0.0f;
    float total = 0.0f;
    if (s->top_k != WALL_LAYOUT_K_UNKNOWN) {
        float mean, var;
        wall_layout_predict_top(cells, &mean, &var);
        if (!s->still) var += WALL_LAYOUT_K_MOVING_SD * WALL_LAYOUT_K_MOVING_SD;
        const float var_b = var + WALL_LAYOUT_K_BELOW_SD * WALL_LAYOUT_K_BELOW_SD;
        const float weight = s->top_disturbed ? WALL_LAYOUT_TOP_DISTURBED_WEIGHT : 1.0f;
        const float tk = (float)s->top_k / MILLI;
        const bool joined = TAKEN(cells, 0) != 0;
        const float loose = joined ? band(tk, WALL_LAYOUT_K_JOINED_MIN, WALL_LAYOUT_K_JOINED_MAX) :
                                     band(tk, WALL_LAYOUT_K_FREE_MIN, WALL_LAYOUT_K_FREE_MAX);
        total += weight * top_loglik_sd(tk, mean, var, sqrtf(var), var_b, sqrtf(var_b), joined, loose);
    }
    total += bottom_loglik(w, i, cells);
    total += x_loglik(s, cells);
    total += s_log_side[TAKEN(cells, 2 * EDGE_RIGHT) != 0][(s->contacts >> EDGE_RIGHT) & 1U];
    total += s_log_side[TAKEN(cells, 2 * EDGE_LEFT) != 0][(s->contacts >> EDGE_LEFT) & 1U];
    return total;
}

/* ---- what a seam earns besides the magnetic readings ---------------------- */

uint32_t wall_layout_contact_ms(const wall_layout_screen_t *s, int e)
{
    if (s->mag_status == WALL_LAYOUT_MAG_MISSING ||
        (e == EDGE_TOP && (s->top_disturbed || s->top_needs_proof))) return 0;
    return wall_layout_edge_onset(s, e);
}

static float apart_ms(uint32_t a, uint32_t b) { const int32_t d = (int32_t)(a - b); return fabsf((float)d); }

float wall_layout_onset_bonus(const wall_layout_screen_t *a, int ea, const wall_layout_screen_t *b, int eb)
{
    const uint32_t ta = wall_layout_contact_ms(a, ea), tb = wall_layout_contact_ms(b, eb);
    if (!ta || !tb) return 0.0f;
    const float apart = apart_ms(ta, tb);
    return apart < WALL_LAYOUT_ONSET_WINDOW_MS ? WALL_LAYOUT_ONSET_SYNC * (1.0f - apart / WALL_LAYOUT_ONSET_WINDOW_MS) : 0.0f;
}

static float remember_side(const wall_layout_screen_t *a, int ea) { return (a->remember_proven >> ea) & 1U ? WALL_LAYOUT_REMEMBER_BONUS : WALL_LAYOUT_REMEMBER_TENTATIVE; }

static float remember_bonus(const wall_layout_work_t *w, int i, int ei, int j, int ej)
{ return wall_layout_pair_remembered_active(w, i, ei, j, ej) ? remember_side(wall_layout_scr(w, i), ei) + remember_side(wall_layout_scr(w, j), ej) : 0.0f; }

const wall_layout_screen_t *wall_layout_heard_screen(const wall_layout_t *l, uint64_t id)
{
    for (int i = 0; i < l->count; ++i) if (l->screen[i].id == id) return &l->screen[i];
    return NULL;
}

static bool paired_by_heard(const wall_layout_t *l, uint64_t id, uint32_t now_ms)
{
    for (int i = 0; i < l->count; ++i) {
        const wall_layout_screen_t *o = &l->screen[i];
        if (o->id == id || (o->id != l->self && (int32_t)(now_ms - o->heard_ms) > WALL_LAYOUT_STALE_MS)) continue;
        for (int e = 0; e < 4; ++e) {
            if (o->side[e] == id || o->seam[e] == id) return true;
        }
    }
    return false;
}

bool wall_layout_present(const wall_layout_t *l, const wall_layout_screen_t *s, uint32_t now_ms)
{
    const int32_t unheard = (int32_t)(now_ms - s->heard_ms);
    if (s->id == l->self || unheard <= WALL_LAYOUT_STALE_MS || paired_by_heard(l, s->id, now_ms)) return true;
    if (!s->still || unheard > WALL_LAYOUT_FELT_HOLD_MS) return false;
    int felt = 0;
    for (int k = 0; k < l->decided.count; ++k) {
        const wall_layout_seam_t *d = &l->decided.seam[k];
        if (d->a != s->id && d->b != s->id) continue;
        const wall_layout_screen_t *o = wall_layout_heard_screen(l, d->a == s->id ? d->b : d->a);
        const int eo = d->a == s->id ? d->eb : d->ea;
        if (!(eo & 1)) continue;
        if (!o) return false;
        const int32_t o_unheard = (int32_t)(now_ms - o->heard_ms);
        if (o->id != l->self && o_unheard > WALL_LAYOUT_STALE_MS) {
            if (!o->still) return false;
            if (o_unheard < WALL_LAYOUT_MISSING_MS) felt++;
            continue;
        }
        if (o->mag_status == WALL_LAYOUT_MAG_MISSING) continue;
        if (!((o->contacts >> eo) & 1U)) return false;
        const uint32_t made = wall_layout_contact_ms(o, eo);
        if (made && (int32_t)(made - s->heard_ms) > 0) return false;
        felt++;
    }
    return felt > 0;
}

bool wall_layout_seam_timed(const wall_layout_t *l, uint64_t a, int ea, uint64_t b, int eb)
{
    const wall_layout_screen_t *sa = wall_layout_heard_screen(l, a), *sb = wall_layout_heard_screen(l, b);
    return sa && sb && sa != sb && wall_layout_onset_bonus(sa, ea, sb, eb) > 0.0f;
}

static bool turned_together(const wall_layout_screen_t *a, const wall_layout_screen_t *b)
{
    if (abs(a->turn_deg) < WALL_LAYOUT_TURN_MIN_DEG || abs(b->turn_deg) < WALL_LAYOUT_TURN_MIN_DEG ||
        !a->handled_ms || !b->handled_ms) return false;
    int d = (a->turn_deg - b->turn_deg) % 360;
    d = d > 180 ? d - 360 : d < -180 ? d + 360 : d;
    return abs(d) <= WALL_LAYOUT_TURN_AGREE_DEG && abs((int32_t)(a->handled_ms - b->handled_ms)) <= WALL_LAYOUT_TURN_SYNC_MS;
}

static bool same_side_direct_proof(const wall_layout_work_t *w, int i, int ei, int j, int ej, float onset, float stroke)
{
    const wall_layout_screen_t *a = wall_layout_scr(w, i), *b = wall_layout_scr(w, j);
    return onset > 0.0f || stroke > 0.0f || wall_layout_pair_proven(a, ei, b, ej) ||
           wall_layout_yaw_proves(w->l, a->id, ei, b->id, ej);
}

static bool edge_confirmed_other(const wall_layout_t *l, uint64_t id, int edge, uint64_t peer, int peer_edge)
{
    for (int k = 0; k < l->decided.count && k < 32; ++k) {
        if (!(l->decided_confirmed & (1U << k))) continue;
        const wall_layout_seam_t *d = &l->decided.seam[k];
        if (d->a == id && d->ea == edge) return d->b != peer || d->eb != peer_edge;
        if (d->b == id && d->eb == edge) return d->a != peer || d->ea != peer_edge;
    }
    return false;
}

static bool pair_confirmed_cap(const wall_layout_t *l, uint64_t a, uint64_t b)
{
    for (int k = 0; k < l->decided.count && k < 32; ++k) {
        if (!(l->decided_confirmed & (1U << k))) continue;
        const wall_layout_seam_t *d = &l->decided.seam[k];
        if (!((d->ea & 1) || (d->eb & 1)) && ((d->a == a && d->b == b) || (d->a == b && d->b == a))) return true;
    }
    return false;
}

static bool screen_other_side_same_proven(const wall_layout_work_t *w, int idx, int edge)
{
    const int opp = edge ^ 2;
    const wall_layout_screen_t *s = wall_layout_scr(w, idx);
    if (!(s->contacts & (1U << opp))) return false;
    for (int k = 0; k < w->v.n; ++k) {
        if (k == idx || !wall_layout_flat_up(w->v.up[k]) ||
            wall_layout_rssi_penalty(w, idx, k) <= -WALL_LAYOUT_SCORE_TIE) continue;
        const wall_layout_screen_t *o = wall_layout_scr(w, k);
        if (!(o->contacts & (1U << opp))) continue;
        const wall_layout_pair_t op = { (int8_t)idx, (uint8_t)opp, (int8_t)k, (uint8_t)opp };
        if (wall_layout_onset_bonus(s, opp, o, opp) > 0.0f || wall_layout_pair_proven(s, opp, o, opp) ||
            wall_layout_stroke_score(w, &op) > 0.0f) return true;
        if (wall_layout_yaw_proves(w->l, s->id, opp, o->id, opp) &&
            !pair_confirmed_cap(w->l, s->id, o->id) &&
            !edge_confirmed_other(w->l, s->id, opp, o->id, opp) &&
            !edge_confirmed_other(w->l, o->id, opp, s->id, opp)) return true;
    }
    return false;
}

static float same_side_penalty(const wall_layout_work_t *w, int i, int ei, int j, int ej, float onset, float stroke)
{
    if (!w->l || !wall_layout_flat_same_side(w, i, ei, j, ej)) return 0.0f;
    if (same_side_direct_proof(w, i, ei, j, ej, onset, stroke) ||
        screen_other_side_same_proven(w, i, ei) || screen_other_side_same_proven(w, j, ej)) return 0.0f;
    return -WALL_LAYOUT_SAME_SIDE_PENALTY;
}

static float pair_bonus(const wall_layout_work_t *w, int i, int ei, int j, int ej, float distance)
{
    const wall_layout_pair_t p = { (int8_t)i, (uint8_t)ei, (int8_t)j, (uint8_t)ej };
    const wall_layout_screen_t *a = wall_layout_scr(w, i), *b = wall_layout_scr(w, j);
    const float onset = wall_layout_onset_bonus(a, ei, b, ej);
    const float yaw = wall_layout_yaw_penalty(w, i, ei, j, ej);
    const float top_touch = (ei == EDGE_TOP && ej == EDGE_TOP) ? wall_layout_rssi_top_touch_bonus(w, i, j) : 0.0f;
    float total = 0.0f;
    for (int k = 0; k < w->ncurrent; ++k) {
        if (wall_layout_same_pair(&p, &w->current[k])) {
            total += ((w->v.recent[i] || w->v.recent[j]) && !turned_together(a, b))
                         ? WALL_LAYOUT_KEEP_MOVED : WALL_LAYOUT_KEEP_STILL;
            break;
        }
    }
    const float stroke = wall_layout_stroke_score(w, &p);
    return total + onset + remember_bonus(w, i, ei, j, ej) + stroke + distance + top_touch + yaw +
           same_side_penalty(w, i, ei, j, ej, onset, stroke);
}

float wall_layout_pair_bonus(const wall_layout_work_t *w, int i, int ei, int j, int ej)
{
    return pair_bonus(w, i, ei, j, ej, wall_layout_rssi_edge_penalty(w, i, ei, j, ej));
}

typedef struct {
    int16_t top_k, rx_k, lx_k, bottom_ly;
    uint8_t bottom, contacts, up, still;
    bool mag_missing, top_disturbed;
    float pair_max[4];
} readings_t;

typedef struct {
    bool valid;
    readings_t r;
    float t[WALL_LAYOUT_TRITS];
} bound_table_t;

size_t wall_layout_table_scratch_size(void) { return (size_t)N * sizeof(bound_table_t); }

static void readings_of(const wall_layout_work_t *w, int i, readings_t *r)
{
    const wall_layout_screen_t *s = wall_layout_scr(w, i);
    memset(r, 0, sizeof(*r));
    r->top_k = s->top_k; r->rx_k = s->rx_k; r->lx_k = s->lx_k; r->bottom_ly = s->bottom_ly;
    r->bottom = s->bottom; r->contacts = s->contacts; r->up = w->v.up[i]; r->still = s->still;
    r->mag_missing = mag_unready(s); r->top_disturbed = s->top_disturbed;
    memcpy(r->pair_max, w->pair_max[i], sizeof(r->pair_max));
}

/* t[cells as trits] = the best readings' log-likelihood + open-edge seam
 * bonuses over the cells not known yet (trit 2). An orthogonal edge (even
 * cell) can only earn pair_max[i][e] when a screen actually sits there
 * (trit 1), never when the cell is left empty (trit 0). */
static void build_table(const wall_layout_work_t *w, int i, float *t, const float *leaves)
{
    static const int16_t TRIT4[16] = { 0, 1, 3, 4, 9, 10, 12, 13, 27, 28, 30, 31, 36, 37, 39, 40 };
    if (leaves != t) {
        init_ll_tables();
        const wall_layout_screen_t *s = wall_layout_scr(w, i);
        const bool fast = !leaves && !mag_unready(s);
        const float bot[4] = {
            fast ? bottom_loglik(w, i, 0) : 0.0f, fast ? bottom_loglik(w, i, 1U << 4) : 0.0f,
            fast ? bottom_loglik(w, i, 1U << 5) : 0.0f, fast ? bottom_loglik(w, i, (1U << 4) | (1U << 5)) : 0.0f,
        };
        const float mv = s->still ? 0.0f : WALL_LAYOUT_K_MOVING_SD * WALL_LAYOUT_K_MOVING_SD;
        const float v0 = WALL_LAYOUT_K_REF_SD * WALL_LAYOUT_K_REF_SD + mv;
        const float v1 = v0 + WALL_LAYOUT_K_AROUND_SD * WALL_LAYOUT_K_AROUND_SD;
        const float vb0 = v0 + WALL_LAYOUT_K_BELOW_SD * WALL_LAYOUT_K_BELOW_SD;
        const float vb1 = v1 + WALL_LAYOUT_K_BELOW_SD * WALL_LAYOUT_K_BELOW_SD;
        const float sd0 = sqrtf(v0), sd1 = sqrtf(v1), sdb0 = sqrtf(vb0), sdb1 = sqrtf(vb1);
        const float tk = (float)s->top_k / MILLI, tw = s->top_disturbed ? WALL_LAYOUT_TOP_DISTURBED_WEIGHT : 1.0f;
        const bool have_top = fast && s->top_k != WALL_LAYOUT_K_UNKNOWN;
        const float loose_j = have_top ? band(tk, WALL_LAYOUT_K_JOINED_MIN, WALL_LAYOUT_K_JOINED_MAX) : 0.0f;
        const float loose_f = have_top ? band(tk, WALL_LAYOUT_K_FREE_MIN, WALL_LAYOUT_K_FREE_MAX) : 0.0f;
        const float sr0 = s_log_side[0][(s->contacts >> EDGE_RIGHT) & 1U], sr1 = s_log_side[1][(s->contacts >> EDGE_RIGHT) & 1U];
        const float sl0 = s_log_side[0][(s->contacts >> EDGE_LEFT) & 1U], sl1 = s_log_side[1][(s->contacts >> EDGE_LEFT) & 1U];
        for (int m = 0; m < (1 << CELLS); ++m) {
            const int idx = TRIT4[m & 15] + 81 * TRIT4[m >> 4];
            if (leaves) { t[idx] = leaves[idx]; continue; }
            if ((m & 0x55) == 0 && m != 0) { t[idx] = NO_SCORE; continue; }
            if (!fast) { t[idx] = 0.0f; continue; }
            float total = 0.0f;
            if (have_top) {
                const bool joined = (m & 1) != 0;
                total += tw * top_loglik_sd(tk, s_top_mean[m], m ? v1 : v0, m ? sd1 : sd0,
                                            m ? vb1 : vb0, m ? sdb1 : sdb0, joined, joined ? loose_j : loose_f);
            }
            total += bot[(m >> 4) & 3];
            total += x_loglik(s, (uint8_t)m);
            total += (TAKEN(m, 2 * EDGE_RIGHT) ? sr1 : sr0);
            total += (TAKEN(m, 2 * EDGE_LEFT) ? sl1 : sl0);
            t[idx] = total;
        }
    }
    for (int c = 0; c < CELLS; ++c) {
        const int p = POW3[c], step = 3 * p, high_masks = 1 << (CELLS - c - 1);
        const float bonus = (c & 1) == 0 ? w->pair_max[i][c >> 1] : 0.0f;
        for (int m = 0; m < high_masks; ++m) {
            const int base = step * (TRIT4[m & 15] + 81 * TRIT4[m >> 4]), end = base + p;
            if (bonus == 0.0f) {
                for (int k = base; k < end; ++k) t[k + 2 * p] = t[k] > t[k + p] ? t[k] : t[k + p];
            } else {
                for (int k = base; k < end; ++k) {
                    const float a = t[k], b = t[k + p] + bonus;
                    t[k + 2 * p] = a > b ? a : b;
                }
            }
        }
    }
}

static const float *table_for(const wall_layout_work_t *w, int i, bool used[N])
{
    bound_table_t *table = w->l->scratch->bound_tables;
    readings_t r;
    readings_of(w, i, &r);
    int source = NONE, slot = NONE;
    for (int k = 0; k < N; ++k) {
        if (!table[k].valid) continue;
        if (!memcmp(&table[k].r, &r, sizeof(r))) { used[k] = true; return table[k].t; }
        if (!memcmp(&table[k].r, &r, offsetof(readings_t, pair_max))) {
            if (source == NONE) source = k;
            if (!used[k] && slot == NONE) source = slot = k;
        }
    }
    for (int k = 0; k < N && slot == NONE; ++k) slot = !used[k] && !table[k].valid ? k : NONE;
    for (int k = 0; k < N && slot == NONE; ++k) slot = !used[k] ? k : NONE;
    bound_table_t *b = &table[slot];
    b->valid = false;
    build_table(w, i, b->t, source == NONE ? NULL : table[source].t);
    memcpy(&b->r, &r, sizeof(r));
    b->valid = true;
    used[slot] = true;
    return b->t;
}

void wall_layout_prepare_pairs(wall_layout_work_t *w)
{
    const int n = w->v.n;
    memset(w->pair, 0, sizeof(w->pair));
    memset(w->pair_max, 0, sizeof(w->pair_max));
    for (int i = 0; i < n; ++i) {
        for (int j = i + 1; j < n; ++j) {
            const float base_dist = wall_layout_rssi_penalty(w, i, j);
            for (int ei = 0; ei < 4; ++ei) {
                for (int ej = ei & 1; ej < 4; ej += 2) {
                    if (!facing(w, i, ei, j, ej)) continue;
                    float distance = base_dist;
                    if (ei == EDGE_TOP && ej == EDGE_TOP) {
                        const float top_dist = wall_layout_rssi_top_penalty(w, i, j);
                        if (top_dist < distance) distance = top_dist;
                    }
                    const float bonus = pair_bonus(w, i, ei, j, ej, distance), half = 0.5f * bonus;
                    w->pair[i][ei][j][ej] = w->pair[j][ej][i][ei] = bonus;
                    if (half > w->pair_max[i][ei]) w->pair_max[i][ei] = half;
                    if (half > w->pair_max[j][ej]) w->pair_max[j][ej] = half;
                }
            }
        }
    }
}

void wall_layout_prepare_bounds(wall_layout_work_t *w)
{
    bound_table_t *table = w->l->scratch->bound_tables;
    bool used[N] = { false };
    for (int i = 0; i < w->v.n; ++i) {
        readings_t r;
        readings_of(w, i, &r);
        for (int k = 0; k < N; ++k) {
            if (table[k].valid && !memcmp(&table[k].r, &r, sizeof(r))) used[k] = true;
        }
    }
    for (int i = 0; i < w->v.n; ++i) w->bound[i] = table_for(w, i, used);
}

void wall_layout_prepare(wall_layout_work_t *w) { wall_layout_prepare_pairs(w); wall_layout_prepare_bounds(w); }

float wall_layout_score(const wall_layout_work_t *w, const wall_layout_pair_t *seams, int count, wall_layout_grid_t *g)
{
    for (int i = 0; i < w->strokes.count; ++i) {
        const wall_layout_pair_t *p = &w->strokes.seam[i];
        int pe;
        if (wall_layout_partner_in(seams, count, p->a, p->ea, &pe) != p->b || pe != p->eb) return NO_SCORE;
    }
    if (!wall_layout_place(w, seams, count, g)) return NO_SCORE;
    wall_layout_pair_t all[2 * N];
    if (count > 0) memcpy(all, seams, (size_t)count * sizeof(all[0]));
    const int full_count = wall_layout_placement_seams(w, g, all, count);
    float total = 0.0f;
    for (int i = 0; i < w->v.n; ++i) total += wall_layout_domain_ll(w, i, wall_layout_cell_mask(g, w->v.n, i));
    for (int k = 0; k < full_count; ++k) total += wall_layout_pair_bonus(w, all[k].a, all[k].ea, all[k].b, all[k].eb);
    return total;
}

int wall_layout_view_index(const wall_layout_work_t *w, uint64_t id)
{
    for (int i = 0; i < w->v.n; ++i) if (wall_layout_scr(w, i)->id == id) return i;
    return NONE;
}

void wall_layout_gather_ex(wall_layout_work_t *w, const wall_layout_t *l, uint32_t now_ms, bool include_unheard)
{
    w->l = l; w->now_ms = now_ms; w->margin = WALL_LAYOUT_MARGIN; w->v.n = 0;
    for (int i = 0; i < l->count; ++i) {
        const wall_layout_screen_t *s = &l->screen[i];
        if (!include_unheard && !wall_layout_present(l, s, now_ms)) continue;
        w->v.recent[w->v.n] = !s->still || (s->handled_ms && (int32_t)(now_ms - s->handled_ms) < WALL_LAYOUT_RECENT_MS);
        w->v.up[w->v.n] = s->up;
        w->v.idx[w->v.n++] = i;
    }
    for (int i = 1; i < w->v.n; ++i) {
        const int idx = w->v.idx[i]; const bool recent = w->v.recent[i]; const uint8_t up = w->v.up[i];
        const uint64_t id = l->screen[idx].id;
        int j = i;
        while (j > 0 && l->screen[w->v.idx[j - 1]].id > id) {
            w->v.idx[j] = w->v.idx[j - 1]; w->v.recent[j] = w->v.recent[j - 1]; w->v.up[j] = w->v.up[j - 1]; j--;
        }
        w->v.idx[j] = idx; w->v.recent[j] = recent; w->v.up[j] = up;
    }
    wall_layout_tilt_unify(l, w->v.idx, w->v.n, w->v.up);
    for (int pass = 0; pass < w->v.n; ++pass) {
        for (int i = 0; i < w->v.n; ++i) {
            const wall_layout_screen_t *s = wall_layout_scr(w, i);
            for (int e = EDGE_RIGHT; e <= EDGE_LEFT; e += 2) {
                const int j = s->side[e] ? wall_layout_view_index(w, s->side[e]) : NONE;
                if (j != NONE && j != i && wall_layout_confirmed(l, s->id, e, s->side[e], s->side_edge[e]) &&
                    wall_layout_flat_up(w->v.up[i]) && !wall_layout_flat_up(w->v.up[j])) {
                    w->v.up[i] = (uint8_t)((e - ((wall_layout_dir_of(s->side_edge[e], w->v.up[j]) + 2) & 3)) & 3);
                }
            }
        }
    }
    w->ncurrent = w->ndecided = w->nremembered = 0;
    for (int k = 0; k < l->decided.count; ++k) {
        const wall_layout_seam_t *d = &l->decided.seam[k];
        const int a = wall_layout_view_index(w, d->a), b = wall_layout_view_index(w, d->b);
        if (a != NONE && b != NONE) {
            const wall_layout_pair_t p = { (int8_t)a, d->ea, (int8_t)b, d->eb };
            if (l->decided_confirmed & (1U << k)) w->current[w->ncurrent++] = p;
            w->decided[w->ndecided++] = p;
        }
    }
    for (int i = 0; i < w->v.n; ++i) {
        const wall_layout_screen_t *s = wall_layout_scr(w, i);
        for (int e = 0; e < 4; ++e) {
            const int rj = s->remember[e] ? wall_layout_view_index(w, s->remember[e]) : NONE;
            if (rj > i && w->nremembered < 2 * N && remember_bonus(w, i, e, rj, s->remember_edge[e]) > 0.0f) {
                w->remembered[w->nremembered++] = (wall_layout_pair_t) { (int8_t)i, (uint8_t)e, (int8_t)rj, s->remember_edge[e] };
            }
            const uint64_t peer = (e & 1) ? s->side[e] : s->seam[e];
            const int j = peer ? wall_layout_view_index(w, peer) : NONE;
            const uint8_t ej = (e & 1) ? s->side_edge[e] : s->seam_edge[e];
            if (j == NONE || j == i || !facing(w, i, e, j, ej) || !wall_layout_confirmed(l, s->id, e, peer, ej)) continue;
            const wall_layout_pair_t p = { (int8_t)i, (uint8_t)e, (int8_t)j, ej };
            bool known = false;
            for (int k = 0; k < w->ncurrent && !known; ++k) known = wall_layout_same_pair(&w->current[k], &p);
            if (!known && w->ncurrent < 2 * N) w->current[w->ncurrent++] = p;
        }
    }
}

void wall_layout_gather(wall_layout_work_t *w, const wall_layout_t *l, uint32_t now_ms) { wall_layout_gather_ex(w, l, now_ms, false); wall_layout_collect_strokes(w); }

void wall_layout_to_set(const wall_layout_work_t *w, const wall_layout_pair_t *pairs, int n, wall_layout_set_t *out)
{
    out->count = 0;
    for (int i = 0; i < n; ++i) {
        const wall_layout_pair_t *p = &pairs[i];
        wall_layout_seam_t s = { .a = wall_layout_scr(w, p->a)->id, .b = wall_layout_scr(w, p->b)->id, .ea = p->ea, .eb = p->eb };
        if (s.a > s.b) s = (wall_layout_seam_t) { .a = s.b, .b = s.a, .ea = s.eb, .eb = s.ea };
        out->seam[out->count++] = s;
    }
}

bool wall_layout_same_set(const wall_layout_set_t *a, const wall_layout_set_t *b)
{
    if (a->count != b->count) return false;
    for (int i = 0; i < a->count; ++i) {
        bool found = false;
        const wall_layout_seam_t *x = &a->seam[i];
        for (int j = 0; j < b->count && !found; ++j) {
            const wall_layout_seam_t *y = &b->seam[j];
            found = x->a == y->a && x->ea == y->ea && x->b == y->b && x->eb == y->eb;
        }
        if (!found) return false;
    }
    return true;
}

int wall_layout_partner_in(const wall_layout_pair_t *seams, int count, int i, int e, int *pe)
{
    for (int k = 0; k < count; ++k) {
        if (seams[k].a == i && seams[k].ea == e) { *pe = seams[k].eb; return seams[k].b; }
        if (seams[k].b == i && seams[k].eb == e) { *pe = seams[k].ea; return seams[k].a; }
    }
    *pe = 0;
    return NONE;
}

void wall_layout_analyze_bounded(const wall_layout_t *l, uint32_t now_ms, const wall_layout_evidence_t *evidence,
                                 int max_nodes, bool stoppable, wall_layout_result_t *out)
{
    wall_layout_work_t *work = &l->scratch->search_work;
    wall_layout_gather(work, l, now_ms);
    if (evidence) wall_layout_evidence_prepare(work, evidence);
    else wall_layout_prepare(work);
    wall_layout_search_bounded(work, max_nodes, stoppable);
    wall_layout_result_capture(out, work);
}

void wall_layout_analyze(const wall_layout_t *l, uint32_t now_ms, wall_layout_result_t *out) { wall_layout_analyze_bounded(l, now_ms, NULL, WALL_LAYOUT_SEARCH_NODES, false, out); }

bool wall_layout_decide(wall_layout_t *l, uint32_t now_ms, wall_layout_why_t *why)
{
    wall_layout_result_t *result = &l->scratch->sync_result;
    wall_layout_expire_timers(l, now_ms);
    wall_layout_analyze(l, now_ms, result);
    const bool changed = wall_layout_result_apply(l, result, now_ms, true);
    if (why) { *why = result->why; why->changed = changed; }
    return changed;
}

static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)(v >> 8); p[1] = (uint8_t)v; }
static uint16_t get16(const uint8_t *p) { return (uint16_t)((p[0] << 8) | p[1]); }

uint64_t wall_layout_resolve(const wall_layout_t *l, uint16_t tag, bool *shared)
{
    if (!tag) return 0;
    uint64_t result = wall_layout_tag(l->self) == tag ? l->self : 0;
    for (int i = 0; i < l->count; ++i) {
        const uint64_t id = l->screen[i].id;
        if (wall_layout_tag(id) == tag) {
            if (result && result != id) {
                if (shared) *shared = true;
                return 0;
            }
            result = id;
        }
    }
    return result;
}

bool wall_layout_send_due(bool changed, bool still, uint32_t now_ms, uint32_t sent_ms, uint32_t changed_ms)
{
    const uint32_t since = now_ms - sent_ms;
    if (changed) return since >= WALL_LAYOUT_MIN_GAP_MS;
    const bool busy = !still || now_ms - changed_ms < WALL_LAYOUT_BUSY_MS;
    return since >= (busy ? WALL_LAYOUT_EVERY_MS : WALL_LAYOUT_EVERY_STILL_MS);
}

static uint16_t ticks_ago(uint32_t now_ms, uint32_t t)
{
    if (!t) return WALL_LAYOUT_AGE_NONE;
    const uint32_t ticks = (now_ms - t) / WALL_LAYOUT_AGE_TICK_MS;
    return ticks < WALL_LAYOUT_AGE_NONE - 1U ? (uint16_t)ticks : WALL_LAYOUT_AGE_NONE;
}

static uint32_t ticks_back(uint32_t now_ms, uint16_t ticks)
{
    if (ticks == WALL_LAYOUT_AGE_NONE) return 0;
    const uint32_t t = now_ms - (uint32_t)ticks * WALL_LAYOUT_AGE_TICK_MS;
    return t ? t : 1;
}

/*
 * 'Q' state frame wire layout (WALL_LAYOUT_WIRE_SIZE = 91 bytes, big-endian 16-bit fields):
 *   [0]      magic 'Q' (0x51), [1] version (8), [2] up edge (0..3 or 0xFF flat)
 *   [3]      flags: b0 still, b1..2 bottom state, b3 top_disturbed, b4 R contact, b5 L contact, b6..7 mag_status
 *   [4..5]   handled age (ms), [6..7] bottom_ly (uT), [8..9] top_k (milli-flips)
 *   [10..21] active partners per edge e=0..3: 2B peer tag + 1B peer edge
 *   [22..25] rx_k, lx_k (milli-flips)
 *   [26..33] onset ages (10 ms ticks): R, L, TOP, BOTTOM; [34..35] reserved; [36..37] turn_deg; [38..39] reserved
 *   [40..51] remembered seams per edge e=0..3: 2B peer tag + 1B (b0..1 edge, b6 top_needs_proof on e=0, b7 proven)
 *   [52..67] swipe_out ages (e=0..3), swipe_in ages (e=0..3) in 10 ms ticks
 *   [68..86] RSSI top-N table (wall_layout_rssi_encode); [87..90] 3D yaw + tilt (wall_layout_yaw_encode)
 */
size_t wall_layout_encode(const wall_layout_screen_t *s, uint32_t now_ms, uint8_t *out)
{
    const bool hide_top = s->top_disturbed || s->top_needs_proof;
    memset(out, 0, WALL_LAYOUT_WIRE_SIZE);
    out[0] = WALL_LAYOUT_WIRE_MAGIC;
    out[1] = WIRE_VERSION;
    out[2] = s->up;
    out[3] = (uint8_t)((s->still ? 1U : 0U) | ((s->bottom & 3U) << 1) | (s->top_disturbed ? WIRE_TOP_DISTURBED : 0U) |
                       ((s->contacts >> EDGE_RIGHT) & 1U) << 4 | ((s->contacts >> EDGE_LEFT) & 1U) << 5 |
                       (s->mag_status & 3U) << WIRE_MAG_SHIFT);
    const uint32_t age = s->handled_ms ? now_ms - s->handled_ms : AGE_NEVER;
    put16(&out[4], (uint16_t)(age < AGE_NEVER ? age : AGE_NEVER));
    put16(&out[6], (uint16_t)s->bottom_ly);
    put16(&out[8], (uint16_t)s->top_k);
    put16(&out[22], (uint16_t)s->rx_k);
    put16(&out[24], (uint16_t)s->lx_k);
    put16(&out[26], ticks_ago(now_ms, s->onset_ms[0]));
    put16(&out[28], ticks_ago(now_ms, s->onset_ms[1]));
    put16(&out[30], ticks_ago(now_ms, hide_top ? 0 : s->top_change_ms));
    put16(&out[32], ticks_ago(now_ms, s->bottom_change_ms));
    put16(&out[36], (uint16_t)s->turn_deg);
    for (int e = 0; e < 4; ++e) {
        const uint64_t peer = (e & 1) ? s->side[e] : s->seam[e];
        put16(&out[10 + 3 * e], peer ? wall_layout_tag(peer) : 0);
        out[12 + 3 * e] = (e & 1) ? s->side_edge[e] : s->seam_edge[e];
        put16(&out[40 + 3 * e], s->remember[e] ? wall_layout_tag(s->remember[e]) : 0);
        out[42 + 3 * e] = (uint8_t)((s->remember_edge[e] & 3U) |
                                    (((s->remember_proven >> e) & 1U) ? WALL_LAYOUT_REMEMBER_PROVEN : 0U));
        put16(&out[52 + 2 * e], ticks_ago(now_ms, s->swipe_out_ms[e]));
        put16(&out[60 + 2 * e], ticks_ago(now_ms, s->swipe_in_ms[e]));
    }
    out[42] |= s->top_needs_proof ? WIRE_TOP_NEEDS_PROOF : 0U;
    wall_layout_rssi_encode(s, &out[WALL_LAYOUT_WIRE_RSSI_OFF]);
    wall_layout_yaw_encode(s, &out[WALL_LAYOUT_WIRE_YAW_OFF]);
    return WALL_LAYOUT_WIRE_SIZE;
}

bool wall_layout_decode(const wall_layout_t *l, const uint8_t *data, size_t len, uint64_t sender, uint32_t now_ms,
                        wall_layout_screen_t *out)
{
    if (!sender || len != WALL_LAYOUT_WIRE_SIZE || data[0] != WALL_LAYOUT_WIRE_MAGIC || data[1] != WIRE_VERSION ||
        (data[2] > 3 && data[2] != WALL_LAYOUT_UP_FLAT) || ((data[3] >> 1) & 3U) > WALL_LAYOUT_BOTTOM_F ||
        (data[3] >> WIRE_MAG_SHIFT) > WALL_LAYOUT_MAG_MISSING || data[WALL_LAYOUT_WIRE_RSSI_OFF] > WALL_LAYOUT_RSSI_MAX) {
        return false;
    }
    for (int e = 0; e < 4; ++e) {
        const uint8_t pe = data[12 + 3 * e], re = data[42 + 3 * e] & 3U;
        if (pe >= 4 || (get16(&data[10 + 3 * e]) && ((pe ^ e) & 1)) ||
            (get16(&data[40 + 3 * e]) && ((re ^ e) & 1))) return false;
    }
    memset(out, 0, sizeof(*out));
    out->id = sender; out->heard_ms = now_ms; out->up = data[2];
    out->still = (data[3] & 1U) != 0;
    out->bottom = (uint8_t)((data[3] >> 1) & 3U);
    out->contacts = (uint8_t)((((data[3] >> 4) & 1U) << EDGE_RIGHT) | (((data[3] >> 5) & 1U) << EDGE_LEFT));
    out->mag_status = data[3] >> WIRE_MAG_SHIFT;
    const uint16_t age = get16(&data[4]);
    if (age != AGE_NEVER) { out->handled_ms = now_ms - age; if (!out->handled_ms) out->handled_ms = 1; }
    out->bottom_ly = (int16_t)get16(&data[6]);
    out->top_disturbed = (data[3] & WIRE_TOP_DISTURBED) != 0;
    out->top_needs_proof = (data[42] & WIRE_TOP_NEEDS_PROOF) != 0;
    out->top_k = (int16_t)get16(&data[8]);
    out->rx_k = (int16_t)get16(&data[22]);
    out->lx_k = (int16_t)get16(&data[24]);
    out->onset_ms[0] = ticks_back(now_ms, get16(&data[26]));
    out->onset_ms[1] = ticks_back(now_ms, get16(&data[28]));
    out->top_change_ms = (out->top_disturbed || out->top_needs_proof) ? 0 : ticks_back(now_ms, get16(&data[30]));
    out->bottom_change_ms = ticks_back(now_ms, get16(&data[32]));
    out->turn_deg = (int16_t)get16(&data[36]);
    for (int e = 0; e < 4; ++e) {
        const uint64_t peer = wall_layout_resolve(l, get16(&data[10 + 3 * e]), NULL);
        if (e & 1) { out->side[e] = peer; out->side_edge[e] = data[12 + 3 * e]; }
        else { out->seam[e] = peer; out->seam_edge[e] = data[12 + 3 * e]; }
        out->swipe_out_ms[e] = ticks_back(now_ms, get16(&data[52 + 2 * e]));
        out->swipe_in_ms[e] = ticks_back(now_ms, get16(&data[60 + 2 * e]));
        out->remember[e] = wall_layout_resolve(l, get16(&data[40 + 3 * e]), NULL);
        out->remember_edge[e] = (uint8_t)(data[42 + 3 * e] & 3U);
        if (data[42 + 3 * e] & WALL_LAYOUT_REMEMBER_PROVEN) out->remember_proven |= (uint8_t)(1U << e);
    }
    wall_layout_rssi_decode(l, &data[WALL_LAYOUT_WIRE_RSSI_OFF], out);
    wall_layout_yaw_decode(&data[WALL_LAYOUT_WIRE_YAW_OFF], out);
    return true;
}

uint64_t wall_layout_leader(const wall_layout_t *l, uint32_t now_ms)
{
    uint64_t lead = l->self;
    for (int i = 0; i < l->count; ++i) {
        const wall_layout_screen_t *s = &l->screen[i];
        if (s->id < lead && (int32_t)(now_ms - s->heard_ms) < WALL_LAYOUT_MISSING_MS &&
            wall_layout_present(l, s, now_ms)) lead = s->id;
    }
    if (l->leader && (int32_t)(now_ms - l->leader_ms) <= WALL_LAYOUT_STALE_MS && l->leader < lead) lead = l->leader;
    return lead;
}

/* L v2 stores each screen tag once. Each endpoint is a node index and a two-bit edge.
 * A 3x4 wall with all 17 seams provisional needs 75 bytes, including every doubt mask. */
typedef struct {
    uint64_t id[N];
    uint8_t flags[N];
    int count;
} decision_nodes_t;

static int decision_index(decision_nodes_t *nodes, uint64_t id)
{
    for (int i = 0; i < nodes->count; ++i) {
        if (nodes->id[i] == id) return i;
    }
    if (!id || nodes->count == N) return NONE;
    nodes->id[nodes->count] = id;
    return nodes->count++;
}

size_t wall_layout_encode_decision(const wall_layout_t *l, uint8_t seq, uint8_t *out, size_t cap)
{
    const int ns = l->decided.count;
    if (ns < 0 || ns > 2 * N) return 0;
    decision_nodes_t nodes = { 0 };
    uint8_t endpoints[2 * N][2];
    for (int k = 0; k < ns; ++k) {
        const wall_layout_seam_t *s = &l->decided.seam[k];
        const int a = decision_index(&nodes, s->a), b = decision_index(&nodes, s->b);
        if (a == NONE || b == NONE || a == b || s->ea > 3 || s->eb > 3 || ((s->ea ^ s->eb) & 1)) return 0;
        endpoints[k][0] = (uint8_t)((a << 2) | s->ea);
        endpoints[k][1] = (uint8_t)((b << 2) | s->eb);
        const bool uncertain = l->decided_remote ?
            ((wall_layout_ambiguous_edges(l, s->a) & (1U << s->ea)) ||
             (wall_layout_ambiguous_edges(l, s->b) & (1U << s->eb))) : !(l->decided_confirmed & (1U << k));
        if (uncertain) {
            nodes.flags[a] |= (uint8_t)(1U << s->ea);
            nodes.flags[b] |= (uint8_t)(1U << s->eb);
        }
    }
    if (l->prompt_id && l->prompt_edge < 4) {
        const int i = decision_index(&nodes, l->prompt_id);
        if (i != NONE) nodes.flags[i] |= (uint8_t)(WALL_LAYOUT_DECISION_PROMPT | (l->prompt_edge << 4));
    }
    for (int k = 0; k < l->ambiguous_count; ++k) {
        const int i = decision_index(&nodes, l->ambiguous[k].id);
        if (i != NONE) nodes.flags[i] |= (uint8_t)(1U << l->ambiguous[k].edge);
    }
    const size_t len = DECISION_HEAD + DECISION_SEAM * (size_t)ns + DECISION_NODE * (size_t)nodes.count;
    if (cap < len) return 0;
    out[0] = WALL_LAYOUT_DECISION_MAGIC; out[1] = WALL_LAYOUT_DECISION_VERSION;
    out[2] = seq; out[3] = (uint8_t)ns; out[4] = (uint8_t)nodes.count;
    uint8_t *p = &out[DECISION_HEAD];
    for (int i = 0; i < nodes.count; ++i, p += DECISION_NODE) {
        const uint16_t tag = wall_layout_tag(nodes.id[i]);
        for (int j = 0; j < i; ++j) if (wall_layout_tag(nodes.id[j]) == tag) return 0;
        put16(p, tag);
        p[2] = nodes.flags[i];
    }
    memcpy(p, endpoints, (size_t)ns * DECISION_SEAM);
    return len;
}

static int decision_seams(const wall_layout_t *l, const uint8_t *data, size_t len,
                          wall_layout_set_t *set, decision_nodes_t *nodes)
{
    if (len < DECISION_HEAD || data[0] != WALL_LAYOUT_DECISION_MAGIC || data[1] != WALL_LAYOUT_DECISION_VERSION ||
        data[3] > 2 * N || data[4] > N ||
        len != DECISION_HEAD + DECISION_SEAM * (size_t)data[3] + DECISION_NODE * (size_t)data[4]) return -1;
    nodes->count = data[4];
    const uint8_t *p = &data[DECISION_HEAD];
    bool have_prompt = false;
    for (int i = 0; i < nodes->count; ++i, p += DECISION_NODE) {
        const uint16_t tag = get16(p);
        for (int j = 0; j < i; ++j) if (get16(&data[DECISION_HEAD + DECISION_NODE * j]) == tag) return -1;
        bool shared = false;
        nodes->id[i] = wall_layout_resolve(l, tag, &shared);
        nodes->flags[i] = p[2];
        const bool prompt = (p[2] & WALL_LAYOUT_DECISION_PROMPT) != 0;
        if (!tag || shared || (prompt && have_prompt) || (p[2] & (prompt ? 0x80U : 0xF0U))) return -1;
        have_prompt |= prompt;
    }
    int unheard = 0;
    set->count = 0;
    uint8_t used[N] = { 0 };
    uint16_t neighbors[N] = { 0 };
    for (int k = 0; k < data[3]; ++k, p += DECISION_SEAM) {
        const int i = p[0] >> 2, j = p[1] >> 2;
        const uint8_t ea = p[0] & 3U, eb = p[1] & 3U;
        if (i >= nodes->count || j >= nodes->count || i == j || ((ea ^ eb) & 1) ||
            (used[i] & (1U << ea)) || (used[j] & (1U << eb)) || (neighbors[i] & (1U << j))) return -1;
        used[i] |= (uint8_t)(1U << ea);
        used[j] |= (uint8_t)(1U << eb);
        neighbors[i] |= (uint16_t)(1U << j);
        neighbors[j] |= (uint16_t)(1U << i);
        const uint64_t a = nodes->id[i], b = nodes->id[j];
        if (!a || !b) { unheard++; continue; }
        set->seam[set->count++] = a < b ? (wall_layout_seam_t) { a, b, ea, eb }
                                        : (wall_layout_seam_t) { b, a, eb, ea };
    }
    return unheard;
}

int wall_layout_seed(wall_layout_t *l, uint64_t sender, const uint8_t *data, size_t len, uint32_t now_ms)
{
    wall_layout_set_t set = { 0 };
    decision_nodes_t nodes;
    if (!sender || sender == l->self) return WALL_LAYOUT_SEED_NONE;
    const int unheard = decision_seams(l, data, len, &set, &nodes);
    if (unheard) return unheard < 0 ? WALL_LAYOUT_SEED_NONE : WALL_LAYOUT_SEED_SHORT;
    l->decided = l->best = set;
    l->leader = sender;
    l->leader_ms = now_ms;
    wall_layout_yaw_clear(l);
    wall_layout_forget_confirmation(l);
    return WALL_LAYOUT_SEEDED;
}

bool wall_layout_adopt_received(wall_layout_t *l, uint64_t sender, const uint8_t *data, size_t len,
                                uint32_t received_ms, uint32_t now_ms)
{
    if (!sender || sender == l->self || (int32_t)(now_ms - received_ms) > WALL_LAYOUT_STALE_MS ||
        (sender == l->leader && (int32_t)(received_ms - l->leader_ms) < 0)) return false;
    wall_layout_set_t set = { 0 };
    decision_nodes_t nodes;
    if (sender > wall_layout_leader(l, now_ms) || decision_seams(l, data, len, &set, &nodes) < 0) return false;
    l->ambiguous_count = 0;
    l->prompt_id = 0;
    l->prompt_edge = WALL_LAYOUT_NO_PROMPT;
    for (int i = 0; i < nodes.count; ++i) {
        const uint64_t id = nodes.id[i];
        if (id && (nodes.flags[i] & WALL_LAYOUT_DECISION_PROMPT)) {
            l->prompt_id = id;
            l->prompt_edge = (uint8_t)((nodes.flags[i] >> 4) & 3U);
        }
        for (int e = 0; e < 4 && id; ++e) {
            if ((nodes.flags[i] >> e) & 1U) {
                l->ambiguous[l->ambiguous_count++] = (wall_layout_ambiguous_t) { .id = id, .edge = (uint8_t)e };
            }
        }
    }
    l->leader = sender;
    l->leader_ms = received_ms;
    l->have_pending = false;
    l->best = set;
    l->best_confirmed = l->pending_confirmed = l->decided_confirmed = 0;
    l->decided_remote = true;
    wall_layout_yaw_clear(l);
    const bool changed = !wall_layout_same_set(&set, &l->decided);
    l->decided = set;
    return changed;
}
