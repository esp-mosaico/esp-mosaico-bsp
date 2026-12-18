/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define WALL_TOUCH_PASS_US 70000LL         /* short touch without direction -> EDGE_PASS */
#define WALL_TOUCH_SLOP_PX 24.0f           /* minimum travel for movement */
#define WALL_TOUCH_VELOCITY_US 80000LL     /* velocity lookback window */
#define WALL_TOUCH_SPACING_US 6000LL       /* coalesce tighter samples */
#define WALL_TOUCH_HISTORY 16
#define WALL_TOUCH_EDGE_BAND_PX 48.0f      /* distance from cell edge counted as edge band */
#define WALL_TOUCH_EDGE_MOVE_PX 18.0f      /* travel toward/from edge inside band */
#define WALL_TOUCH_EDGE_GUESS_US 40000LL   /* fast-swipe extrapolation beyond edge samples */
#define WALL_TOUCH_EDGE_GUESS_SPEED 300.0f /* px/s */
#define WALL_TOUCH_LOST_LIFT_US 500000LL   /* stale pressed gap with jump starts a new touch */
#define WALL_TOUCH_LOST_JUMP_PX 60.0f
#define WALL_TOUCH_CROSSINGS_MAX 8

typedef enum {
    WALL_TOUCH_NONE = 0, WALL_TOUCH_EDGE_OUT, WALL_TOUCH_EDGE_IN, WALL_TOUCH_EDGE_THROUGH, WALL_TOUCH_EDGE_PASS,
} wall_touch_kind_t;

typedef struct {
    uint8_t kind, edge, edge_in;
    float x, y;
    int64_t in_us;
} wall_touch_event_t;

typedef struct { float x, y; int64_t t_us; } wall_touch_point_t;
typedef struct { uint8_t edge; bool in; int64_t at_us; } wall_touch_crossing_t;

typedef struct {
    bool active, done, have_second;
    int64_t down_us, second_us;
    float x0, y0, x1, y1, moved;
    int32_t cell_x0, cell_y0, cell;
    uint8_t down_edge, hist_count, hist_next;
    wall_touch_point_t hist[WALL_TOUCH_HISTORY];
} wall_touch_t;

void wall_touch_init(wall_touch_t *t);
void wall_touch_set_cell(wall_touch_t *t, int32_t cell_x0, int32_t cell_y0, int32_t cell);
bool wall_touch_sample(wall_touch_t *t, float x, float y, bool pressed, int64_t now_us, wall_touch_event_t *ev);
int wall_touch_crossings(const wall_touch_event_t *ev, int64_t now_us,
                         wall_touch_crossing_t out[WALL_TOUCH_CROSSINGS_MAX]);
static inline bool wall_touch_busy(const wall_touch_t *t) { return t->active; }

#ifdef __cplusplus
}
#endif
