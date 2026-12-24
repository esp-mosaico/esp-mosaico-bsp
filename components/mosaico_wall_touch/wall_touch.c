/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "mosaico_wall_touch.h"

#include <math.h>
#include <string.h>

#define TOUCH_PASS_US 70000LL
#define TOUCH_SLOP_PX 24.0f
#define TOUCH_VELOCITY_US 80000LL
#define TOUCH_SPACING_US 6000LL
#define TOUCH_EDGE_BAND_PX 48.0f
#define TOUCH_EDGE_MOVE_PX 18.0f
#define TOUCH_EDGE_GUESS_US 40000LL
#define TOUCH_EDGE_GUESS_SPEED 300.0f
#define TOUCH_LOST_LIFT_US 500000LL
#define TOUCH_LOST_JUMP_PX 60.0f

_Static_assert((MOSAICO_WALL_TOUCH_HISTORY - 1) * TOUCH_SPACING_US > TOUCH_VELOCITY_US, "history < velocity window");

static inline mosaico_edge_t edge_from_index(int idx)
{
    return (idx >= 0 && idx < 4) ? (mosaico_edge_t)(MOSAICO_EDGE_TOP + idx) : MOSAICO_EDGE_NONE;
}

void mosaico_wall_touch_init(mosaico_wall_touch_t *t)
{
    if (!t) return;
    memset(t, 0, sizeof(*t));
    t->down_edge = MOSAICO_EDGE_NONE;
}

void mosaico_wall_touch_set_cell(mosaico_wall_touch_t *t, int32_t cell_x0, int32_t cell_y0, int32_t cell)
{
    if (!t) return;
    t->cell_x0 = cell_x0; t->cell_y0 = cell_y0; t->cell = cell;
}

static mosaico_edge_t edge_at(const mosaico_wall_touch_t *t, float x, float y)
{
    if (t->cell <= 0) return MOSAICO_EDGE_NONE;
    const float x0 = (float)t->cell_x0, y0 = (float)t->cell_y0, x1 = x0 + (float)t->cell, y1 = y0 + (float)t->cell;
    if (x < x0 || x > x1 || y < y0 || y > y1) {
        if (y < y0 && x >= x0 && x <= x1) return MOSAICO_EDGE_TOP;
        if (x > x1 && y >= y0 && y <= y1) return MOSAICO_EDGE_RIGHT;
        if (y > y1 && x >= x0 && x <= x1) return MOSAICO_EDGE_BOTTOM;
        if (x < x0 && y >= y0 && y <= y1) return MOSAICO_EDGE_LEFT;
        return MOSAICO_EDGE_NONE;
    }
    const float d[4] = { y - y0, x1 - x, y1 - y, x - x0 };
    float best = TOUCH_EDGE_BAND_PX;
    mosaico_edge_t e = MOSAICO_EDGE_NONE;
    for (int k = 0; k < 4; ++k) if (d[k] <= best) { best = d[k]; e = edge_from_index(k); }
    return e;
}

static float edge_dist(const mosaico_wall_touch_t *t, mosaico_edge_t e, float x, float y)
{
    const float x0 = (float)t->cell_x0, y0 = (float)t->cell_y0, x1 = x0 + (float)t->cell, y1 = y0 + (float)t->cell;
    switch (e) {
    case MOSAICO_EDGE_TOP: return y - y0;
    case MOSAICO_EDGE_RIGHT: return x1 - x;
    case MOSAICO_EDGE_BOTTOM: return y1 - y;
    case MOSAICO_EDGE_LEFT: return x - x0;
    default: return INFINITY;
    }
}

static inline bool inside_cell(const mosaico_wall_touch_t *t, float x, float y)
{
    return t->cell <= 0 ||
           (x >= (float)t->cell_x0 && x <= (float)t->cell_x0 + (float)t->cell &&
            y >= (float)t->cell_y0 && y <= (float)t->cell_y0 + (float)t->cell);
}

static inline const mosaico_wall_touch_point_t *recent(const mosaico_wall_touch_t *t, int back)
{
    return &t->hist[(t->hist_next + MOSAICO_WALL_TOUCH_HISTORY - 1 - back) % MOSAICO_WALL_TOUCH_HISTORY];
}

static void remember(mosaico_wall_touch_t *t, float x, float y, int64_t now_us)
{
    if (t->hist_count >= 2 && now_us - recent(t, 1)->t_us < TOUCH_SPACING_US) {
        t->hist[(t->hist_next + MOSAICO_WALL_TOUCH_HISTORY - 1) % MOSAICO_WALL_TOUCH_HISTORY] =
            (mosaico_wall_touch_point_t) { x, y, now_us };
        return;
    }
    t->hist[t->hist_next] = (mosaico_wall_touch_point_t) { x, y, now_us };
    t->hist_next = (uint8_t)((t->hist_next + 1) % MOSAICO_WALL_TOUCH_HISTORY);
    if (t->hist_count < MOSAICO_WALL_TOUCH_HISTORY) t->hist_count++;
}

static void last_motion(const mosaico_wall_touch_t *t, float *x, float *y, int64_t *at_us, float *vx, float *vy)
{
    const mosaico_wall_touch_point_t *last = recent(t, 0), *first = last;
    *x = last->x; *y = last->y; *at_us = last->t_us; *vx = *vy = 0.0f;
    for (int k = 1; k < t->hist_count; ++k) {
        const mosaico_wall_touch_point_t *p = recent(t, k);
        if (last->t_us - p->t_us > TOUCH_VELOCITY_US) break;
        first = p;
    }
    const float dt = (float)(last->t_us - first->t_us) * 1e-6f;
    if (dt >= 0.004f) { *vx = (last->x - first->x) / dt; *vy = (last->y - first->y) / dt; }
}

static bool edge_swipe(const mosaico_wall_touch_t *t, float x, float y, int64_t now_us, mosaico_wall_touch_event_t *ev)
{
    if (t->cell <= 0) return false;
    const float guess_s = (float)TOUCH_EDGE_GUESS_US * 1e-6f;
    float lx, ly, vx, vy;
    int64_t last_us;
    last_motion(t, &lx, &ly, &last_us, &vx, &vy);

    float ex = lx, ey = ly;
    mosaico_edge_t e_end = edge_at(t, lx, ly);
    if (e_end == MOSAICO_EDGE_NONE && now_us - last_us <= TOUCH_VELOCITY_US &&
        hypotf(vx, vy) >= TOUCH_EDGE_GUESS_SPEED) {
        const float ahead = (float)(now_us - last_us) * 1e-6f + guess_s;
        ex = lx + vx * ahead; ey = ly + vy * ahead;
        e_end = edge_at(t, ex, ey);
    }
    float ix = t->x0, iy = t->y0;
    mosaico_edge_t e_in = t->down_edge;
    if (e_in == MOSAICO_EDGE_NONE && t->have_second && t->second_us > t->down_us) {
        const float dt = (float)(t->second_us - t->down_us) * 1e-6f;
        const float ux = (t->x1 - t->x0) / dt, uy = (t->y1 - t->y0) / dt;
        if (hypotf(ux, uy) >= TOUCH_EDGE_GUESS_SPEED) {
            ix = t->x0 - ux * guess_s; iy = t->y0 - uy * guess_s;
            e_in = edge_at(t, ix, iy);
        }
    }
    const float out_move = e_end != MOSAICO_EDGE_NONE ? edge_dist(t, e_end, t->x0, t->y0) - edge_dist(t, e_end, ex, ey) : 0.0f;
    const float in_move = e_in != MOSAICO_EDGE_NONE ? edge_dist(t, e_in, lx, ly) - edge_dist(t, e_in, ix, iy) : 0.0f;
    if (e_end != MOSAICO_EDGE_NONE && e_in != MOSAICO_EDGE_NONE && e_end != e_in &&
        in_move >= TOUCH_EDGE_MOVE_PX && out_move >= TOUCH_EDGE_MOVE_PX) {
        *ev = (mosaico_wall_touch_event_t) { MOSAICO_WALL_TOUCH_EDGE_THROUGH, e_end, e_in, x, y, t->down_us };
        return true;
    }
    if (e_end != MOSAICO_EDGE_NONE &&
        ((t->moved >= TOUCH_SLOP_PX && !inside_cell(t, ex, ey)) || (out_move >= TOUCH_EDGE_MOVE_PX && out_move >= in_move))) {
        *ev = (mosaico_wall_touch_event_t) { MOSAICO_WALL_TOUCH_EDGE_OUT, e_end, MOSAICO_EDGE_NONE, x, y, 0 };
        return true;
    }
    if (e_in != MOSAICO_EDGE_NONE && in_move >= TOUCH_EDGE_MOVE_PX) {
        *ev = (mosaico_wall_touch_event_t) { MOSAICO_WALL_TOUCH_EDGE_IN, e_in, MOSAICO_EDGE_NONE, x, y, t->down_us };
        return true;
    }
    return false;
}

int mosaico_wall_touch_crossings(const mosaico_wall_touch_event_t *ev, int64_t now_us,
                                 mosaico_wall_touch_crossing_t out[MOSAICO_WALL_TOUCH_CROSSINGS_MAX])
{
    if (!ev || !out) return 0;
    const int64_t in_us = ev->in_us ? ev->in_us : now_us;
    switch (ev->kind) {
    case MOSAICO_WALL_TOUCH_EDGE_OUT:
        out[0] = (mosaico_wall_touch_crossing_t) { ev->edge, false, now_us }; return 1;
    case MOSAICO_WALL_TOUCH_EDGE_IN:
        out[0] = (mosaico_wall_touch_crossing_t) { ev->edge, true, in_us }; return 1;
    case MOSAICO_WALL_TOUCH_EDGE_THROUGH:
        out[0] = (mosaico_wall_touch_crossing_t) { ev->edge_in, true, in_us };
        out[1] = (mosaico_wall_touch_crossing_t) { ev->edge, false, now_us };
        return 2;
    case MOSAICO_WALL_TOUCH_EDGE_PASS:
        for (int e = 0; e < 4; ++e) {
            const mosaico_edge_t edge = edge_from_index(e);
            out[2 * e] = (mosaico_wall_touch_crossing_t) { edge, true, in_us };
            out[2 * e + 1] = (mosaico_wall_touch_crossing_t) { edge, false, now_us };
        }
        return 8;
    default: return 0;
    }
}

bool mosaico_wall_touch_sample(mosaico_wall_touch_t *t, float x, float y, bool pressed,
                               int64_t now_us, mosaico_wall_touch_event_t *ev)
{
    if (!t || !ev) return false;
    memset(ev, 0, sizeof(*ev));
    if (now_us < 0 || (pressed && (!isfinite(x) || !isfinite(y)))) {
        t->active = false;
        return false;
    }
    if (t->active && t->hist_count) {
        const mosaico_wall_touch_point_t *last = recent(t, 0);
        if (now_us < last->t_us || (now_us - last->t_us > TOUCH_LOST_LIFT_US &&
                                   (!pressed || hypotf(x - last->x, y - last->y) > TOUCH_LOST_JUMP_PX))) {
            t->active = false;
        }
    }
    if (!t->active) {
        if (!pressed) return false;
        t->active = true; t->done = false; t->down_us = now_us; t->x0 = x; t->y0 = y; t->moved = 0.0f;
        t->down_edge = edge_at(t, x, y); t->have_second = false; t->hist_count = t->hist_next = 0;
        remember(t, x, y, now_us);
        return false;
    }
    const mosaico_wall_touch_point_t prev = *recent(t, 0);
    if (!t->have_second && pressed && now_us > t->down_us) {
        t->have_second = true; t->x1 = x; t->y1 = y; t->second_us = now_us;
    }
    if (!pressed) {
        /* Lift coordinates may be stale or reset to (0, 0) by the driver. */
        x = prev.x;
        y = prev.y;
        const bool was_done = t->done;
        t->active = t->done = false;
        if (was_done) return false;
        if (edge_swipe(t, x, y, now_us, ev)) return true;
        if (t->moved < TOUCH_SLOP_PX && now_us - t->down_us <= TOUCH_PASS_US) {
            *ev = (mosaico_wall_touch_event_t) { MOSAICO_WALL_TOUCH_EDGE_PASS, MOSAICO_EDGE_NONE, MOSAICO_EDGE_NONE,
                                                 t->x0, t->y0, t->down_us };
            return true;
        }
        return false;
    }
    remember(t, x, y, now_us);
    t->moved = fmaxf(t->moved, hypotf(x - t->x0, y - t->y0));
    if (t->done || t->cell <= 0) return false;
    if (t->down_edge != MOSAICO_EDGE_NONE && !inside_cell(t, t->x0, t->y0) && inside_cell(t, x, y)) {
        t->done = true;
        *ev = (mosaico_wall_touch_event_t) { MOSAICO_WALL_TOUCH_EDGE_IN, t->down_edge, MOSAICO_EDGE_NONE, x, y, t->down_us };
        return true;
    }
    if (inside_cell(t, prev.x, prev.y) && !inside_cell(t, x, y)) {
        const mosaico_edge_t e = edge_at(t, x, y);
        if (e != MOSAICO_EDGE_NONE) {
            t->done = true;
            *ev = (mosaico_wall_touch_event_t) { MOSAICO_WALL_TOUCH_EDGE_OUT, e, MOSAICO_EDGE_NONE, x, y, 0 };
            return true;
        }
    }
    return false;
}
