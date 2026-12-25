/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once
#include <stdbool.h>
#include <math.h>
#include <stdlib.h>

enum { CX = 240, CY = 240, OUTER_R = 224, INNER_R = 172, TRACK_R = 186, FEEDBACK_R = 161 };
enum { GRAB_MIN_R = 128, GRAB_MAX_R = 234, DRAG_MIN_R = 120, DRAG_MAX_R = 245 };
// The corner controls lie outside the dial hit area.
enum { POWER_R = 93, HOME_X = 50, STOP_X = 430, CONTROL_Y = 430, CONTROL_R = 33 };
static inline bool in_control(int x, int y, int center_x)
{
    int dx = x - center_x, dy = y - CONTROL_Y;
    return dx * dx + dy * dy <= CONTROL_R * CONTROL_R;
}

typedef struct {
    float previous, value;
    int start;
    bool moving;
} dial_t;

static inline float polar(int x, int y)
{
    return atan2f((float)(x - CX), (float)(CY - y)) * 57.29577951f;
}

static inline int radius2(int x, int y)
{
    return (x - CX) * (x - CX) + (y - CY) * (y - CY);
}

static inline bool dial_grab(dial_t *d, int x, int y, int target)
{
    int r = radius2(x, y);
    if (r < GRAB_MIN_R * GRAB_MIN_R || r > GRAB_MAX_R * GRAB_MAX_R) {
        return false;
    }
    *d = (dial_t){ .previous = polar(x, y), .start = target, .value = (float)target };
    return true;
}

// Unwrap successive angles, never the full displacement. Regrabbing elsewhere
// preserves the last setpoint. A center crossing or a large gap ends tracking at the last valid angle.
static inline bool dial_drag(dial_t *d, int x, int y, int lo, int hi, int *out)
{
    int r = radius2(x, y);
    if (r < DRAG_MIN_R * DRAG_MIN_R || r > DRAG_MAX_R * DRAG_MAX_R) {
        return false;
    }
    const float next = polar(x, y);
    float delta = next - d->previous;
    if (delta > 180.f) {
        delta -= 360.f;
    }
    if (delta < -180.f) {
        delta += 360.f;
    }
    if (fabsf(delta) > 40.f) {
        return false;
    }
    d->previous = next;
    d->value += delta;
    if (d->value > hi) {
        d->value = (float)hi;
    }
    if (d->value < lo) {
        d->value = (float)lo;
    }
    if (fabsf(d->value - d->start) >= 0.85f) {
        d->moving = true;
    }
    *out = d->moving ? (int)lroundf(d->value) : d->start;
    return true;
}
