/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "mosaico_interaction.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MOSAICO_WALL_TOUCH_HISTORY 16
#define MOSAICO_WALL_TOUCH_CROSSINGS_MAX 8

typedef enum {
    MOSAICO_WALL_TOUCH_NONE = 0,
    MOSAICO_WALL_TOUCH_EDGE_OUT,
    MOSAICO_WALL_TOUCH_EDGE_IN,
    MOSAICO_WALL_TOUCH_EDGE_THROUGH,
    MOSAICO_WALL_TOUCH_EDGE_PASS,
} mosaico_wall_touch_kind_t;

typedef struct {
    mosaico_wall_touch_kind_t kind;
    mosaico_edge_t edge, edge_in;
    float x, y;
    int64_t in_us;
} mosaico_wall_touch_event_t;

typedef struct { float x, y; int64_t t_us; } mosaico_wall_touch_point_t;
typedef struct { mosaico_edge_t edge; bool in; int64_t at_us; } mosaico_wall_touch_crossing_t;

typedef struct {
    bool active, done, have_second;
    int64_t down_us, second_us;
    float x0, y0, x1, y1, moved;
    int32_t cell_x0, cell_y0, cell;
    mosaico_edge_t down_edge;
    uint8_t hist_count, hist_next;
    mosaico_wall_touch_point_t hist[MOSAICO_WALL_TOUCH_HISTORY];
} mosaico_wall_touch_t;

void mosaico_wall_touch_init(mosaico_wall_touch_t *t);
void mosaico_wall_touch_set_cell(mosaico_wall_touch_t *t, int32_t cell_x0, int32_t cell_y0, int32_t cell);
bool mosaico_wall_touch_sample(mosaico_wall_touch_t *t, float x, float y, bool pressed,
                               int64_t now_us, mosaico_wall_touch_event_t *ev);
int mosaico_wall_touch_crossings(const mosaico_wall_touch_event_t *ev, int64_t now_us,
                                 mosaico_wall_touch_crossing_t out[MOSAICO_WALL_TOUCH_CROSSINGS_MAX]);
static inline bool mosaico_wall_touch_busy(const mosaico_wall_touch_t *t) { return t && t->active; }

#ifdef __cplusplus
}
#endif
