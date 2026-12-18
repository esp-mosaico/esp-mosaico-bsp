/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "wall_touch.h"

#include <math.h>
#include <string.h>

_Static_assert((WALL_TOUCH_HISTORY - 1) * WALL_TOUCH_SPACING_US > WALL_TOUCH_VELOCITY_US,
               "history must span velocity window");

void wall_touch_init(wall_touch_t *t)
{
    memset(t, 0, sizeof(*t));
    t->down_edge = 0xFF;
}

void wall_touch_set_cell(wall_touch_t *t, int32_t cell_x0, int32_t cell_y0, int32_t cell)
{
    t->cell_x0 = cell_x0;
    t->cell_y0 = cell_y0;
    t->cell = cell;
}

static uint8_t edge_at(const wall_touch_t *t, float x, float y)
{
    if (t->cell <= 0) return 0xFF;
    const float x0 = (float)t->cell_x0, y0 = (float)t->cell_y0;
    const float x1 = x0 + (float)t->cell, y1 = y0 + (float)t->cell;
    if (x < x0 || x > x1 || y < y0 || y > y1) {
        if (y < y0 && x >= x0 && x <= x1) return 0;
        if (x > x1 && y >= y0 && y <= y1) return 1;
        if (y > y1 && x >= x0 && x <= x1) return 2;
        if (x < x0 && y >= y0 && y <= y1) return 3;
        return 0xFF;
    }
    const float d[4] = { y - y0, x1 - x, y1 - y, x - x0 };
    float best = WALL_TOUCH_EDGE_BAND_PX;
    uint8_t e = 0xFF;
    for (uint8_t k = 0; k < 4; ++k) if (d[k] <= best) { best = d[k]; e = k; }
    return e;
}

static float edge_dist(const wall_touch_t *t, uint8_t e, float x, float y)
{
    const float x0 = (float)t->cell_x0, y0 = (float)t->cell_y0;
    const float x1 = x0 + (float)t->cell, y1 = y0 + (float)t->cell;
    return e == 0 ? y - y0 : e == 1 ? x1 - x : e == 2 ? y1 - y : e == 3 ? x - x0 : INFINITY;
}

static bool inside_cell(const wall_touch_t *t, float x, float y)
{
    if (t->cell <= 0) return true;
    return x >= (float)t->cell_x0 && x <= (float)(t->cell_x0 + t->cell) &&
           y >= (float)t->cell_y0 && y <= (float)(t->cell_y0 + t->cell);
}

static const wall_touch_point_t *recent(const wall_touch_t *t, int back)
{
    return &t->hist[(t->hist_next + WALL_TOUCH_HISTORY - 1 - back) % WALL_TOUCH_HISTORY];
}

static void remember(wall_touch_t *t, float x, float y, int64_t now_us)
{
    if (t->hist_count >= 2 && now_us - recent(t, 1)->t_us < WALL_TOUCH_SPACING_US) {
        t->hist[(t->hist_next + WALL_TOUCH_HISTORY - 1) % WALL_TOUCH_HISTORY] = (wall_touch_point_t) { x, y, now_us };
        return;
    }
    t->hist[t->hist_next] = (wall_touch_point_t) { x, y, now_us };
    t->hist_next = (uint8_t)((t->hist_next + 1) % WALL_TOUCH_HISTORY);
    if (t->hist_count < WALL_TOUCH_HISTORY) t->hist_count++;
}

static void last_motion(const wall_touch_t *t, float *x, float *y, int64_t *at_us, float *vx, float *vy)
{
    const int skip = t->hist_count >= 3 ? 1 : 0;
    const wall_touch_point_t *last = recent(t, skip), *first = last;
    *x = last->x;
    *y = last->y;
    *at_us = last->t_us;
    *vx = *vy = 0.0f;
    for (int k = skip + 1; k < t->hist_count; ++k) {
        const wall_touch_point_t *p = recent(t, k);
        if (last->t_us - p->t_us > WALL_TOUCH_VELOCITY_US) break;
        first = p;
    }
    const float dt = (float)(last->t_us - first->t_us) * 1e-6f;
    if (dt >= 0.004f) {
        *vx = (last->x - first->x) / dt;
        *vy = (last->y - first->y) / dt;
    }
}

static bool edge_swipe(const wall_touch_t *t, float x, float y, int64_t now_us, wall_touch_event_t *ev)
{
    if (t->cell <= 0) return false;
    const float guess_s = (float)WALL_TOUCH_EDGE_GUESS_US * 1e-6f;
    float lx, ly, vx, vy;
    int64_t last_us;
    last_motion(t, &lx, &ly, &last_us, &vx, &vy);
    float ex = lx, ey = ly;
    uint8_t e_end = edge_at(t, lx, ly);
    if (e_end == 0xFF && hypotf(vx, vy) >= WALL_TOUCH_EDGE_GUESS_SPEED) {
        const float ahead = (float)(now_us - last_us) * 1e-6f + guess_s;
        ex = lx + vx * ahead;
        ey = ly + vy * ahead;
        e_end = edge_at(t, ex, ey);
    }
    float ix = t->x0, iy = t->y0;
    uint8_t e_in = t->down_edge;
    if (e_in == 0xFF && t->have_second && t->second_us > t->down_us) {
        const float dt = (float)(t->second_us - t->down_us) * 1e-6f;
        const float ux = (t->x1 - t->x0) / dt, uy = (t->y1 - t->y0) / dt;
        if (hypotf(ux, uy) >= WALL_TOUCH_EDGE_GUESS_SPEED) {
            ix = t->x0 - ux * guess_s;
            iy = t->y0 - uy * guess_s;
            e_in = edge_at(t, ix, iy);
        }
    }
    const float out_move = e_end != 0xFF ? edge_dist(t, e_end, t->x0, t->y0) - edge_dist(t, e_end, ex, ey) : 0.0f;
    const float in_move = e_in != 0xFF ? edge_dist(t, e_in, lx, ly) - edge_dist(t, e_in, ix, iy) : 0.0f;
    if (e_end != 0xFF && e_in != 0xFF && e_end != e_in &&
        in_move >= WALL_TOUCH_EDGE_MOVE_PX && out_move >= WALL_TOUCH_EDGE_MOVE_PX) {
        *ev = (wall_touch_event_t) {
            .kind = WALL_TOUCH_EDGE_THROUGH, .x = x, .y = y, .edge = e_end, .edge_in = e_in, .in_us = t->down_us,
        };
        return true;
    }
    if (e_end != 0xFF && ((t->moved >= WALL_TOUCH_SLOP_PX && !inside_cell(t, ex, ey)) ||
                          (out_move >= WALL_TOUCH_EDGE_MOVE_PX && out_move >= in_move))) {
        *ev = (wall_touch_event_t) { .kind = WALL_TOUCH_EDGE_OUT, .x = x, .y = y, .edge = e_end };
        return true;
    }
    if (e_in != 0xFF && in_move >= WALL_TOUCH_EDGE_MOVE_PX) {
        *ev = (wall_touch_event_t) { .kind = WALL_TOUCH_EDGE_IN, .x = x, .y = y, .edge = e_in, .in_us = t->down_us };
        return true;
    }
    return false;
}

int wall_touch_crossings(const wall_touch_event_t *ev, int64_t now_us,
                         wall_touch_crossing_t out[WALL_TOUCH_CROSSINGS_MAX])
{
    const int64_t in_us = ev->in_us ? ev->in_us : now_us;
    switch (ev->kind) {
    case WALL_TOUCH_EDGE_OUT:
        out[0] = (wall_touch_crossing_t) { .edge = ev->edge, .in = false, .at_us = now_us };
        return 1;
    case WALL_TOUCH_EDGE_IN:
        out[0] = (wall_touch_crossing_t) { .edge = ev->edge, .in = true, .at_us = in_us };
        return 1;
    case WALL_TOUCH_EDGE_THROUGH:
        out[0] = (wall_touch_crossing_t) { .edge = ev->edge_in, .in = true, .at_us = in_us };
        out[1] = (wall_touch_crossing_t) { .edge = ev->edge, .in = false, .at_us = now_us };
        return 2;
    case WALL_TOUCH_EDGE_PASS:
        for (int e = 0; e < 4; ++e) {
            out[2 * e] = (wall_touch_crossing_t) { .edge = (uint8_t)e, .in = true, .at_us = in_us };
            out[2 * e + 1] = (wall_touch_crossing_t) { .edge = (uint8_t)e, .in = false, .at_us = now_us };
        }
        return 8;
    default:
        return 0;
    }
}

bool wall_touch_sample(wall_touch_t *t, float x, float y, bool pressed, int64_t now_us, wall_touch_event_t *ev)
{
    memset(ev, 0, sizeof(*ev));
    if (t->active && pressed && t->hist_count) {
        const wall_touch_point_t *last = recent(t, 0);
        if (now_us - last->t_us > WALL_TOUCH_LOST_LIFT_US && hypotf(x - last->x, y - last->y) > WALL_TOUCH_LOST_JUMP_PX) {
            t->active = false;
        }
    }
    if (!t->active) {
        if (!pressed) return false;
        t->active = true;
        t->done = false;
        t->down_us = now_us;
        t->x0 = x;
        t->y0 = y;
        t->moved = 0.0f;
        t->down_edge = edge_at(t, x, y);
        t->have_second = false;
        t->hist_count = t->hist_next = 0;
        remember(t, x, y, now_us);
        return false;
    }
    const wall_touch_point_t prev = *recent(t, 0);
    if (!t->have_second && pressed && now_us > t->down_us) {
        t->have_second = true;
        t->x1 = x;
        t->y1 = y;
        t->second_us = now_us;
    }
    remember(t, x, y, now_us);
    t->moved = fmaxf(t->moved, hypotf(x - t->x0, y - t->y0));
    if (!pressed) {
        const bool was_done = t->done;
        t->active = t->done = false;
        if (was_done) return false;
        if (edge_swipe(t, x, y, now_us, ev)) return true;
        if (t->moved < WALL_TOUCH_SLOP_PX && now_us - t->down_us <= WALL_TOUCH_PASS_US) {
            *ev = (wall_touch_event_t) { .kind = WALL_TOUCH_EDGE_PASS, .x = t->x0, .y = t->y0, .in_us = t->down_us };
            return true;
        }
        return false;
    }
    if (t->done || t->cell <= 0) return false;
    if (t->down_edge != 0xFF && !inside_cell(t, t->x0, t->y0) && inside_cell(t, x, y)) {
        t->done = true;
        *ev = (wall_touch_event_t) { .kind = WALL_TOUCH_EDGE_IN, .x = x, .y = y, .edge = t->down_edge, .in_us = t->down_us };
        return true;
    }
    if (inside_cell(t, prev.x, prev.y) && !inside_cell(t, x, y)) {
        const uint8_t e = edge_at(t, x, y);
        if (e != 0xFF) {
            t->done = true;
            *ev = (wall_touch_event_t) { .kind = WALL_TOUCH_EDGE_OUT, .x = x, .y = y, .edge = e };
            return true;
        }
    }
    return false;
}
