/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once
#include <stdbool.h>
#include <math.h>
#include <stdlib.h>

enum { CX = 240, CY = 240, OUTER_R = 224, INNER_R = 172, TRACK_R = 198, FEEDBACK_R = 161 };
enum { GRAB_MIN_R = 128, GRAB_MAX_R = 234, DRAG_MIN_R = 120, DRAG_MAX_R = 245 };
// The corner controls lie outside the dial hit area.
enum { POWER_R = 93, HOME_X = 50, STOP_X = 430, CONTROL_Y = 430, CONTROL_R = 33 };
static inline bool in_control(int x, int y, int center_x)
{
    int dx = x - center_x, dy = y - CONTROL_Y;
    return dx * dx + dy * dy <= CONTROL_R * CONTROL_R;
}

// Step sizes are positive tenths of a degree. The first preset is the boot default.
static const int dial_steps[] = { 1, 5, 10, 50 };
enum { STEP_COUNT = sizeof(dial_steps) / sizeof(dial_steps[0]), STEP_Y = 302, STEP_X = 76, STEP_R = 22 };
typedef enum { STEP_NONE, STEP_LESS, STEP_CYCLE, STEP_MORE } step_key_t;

static inline step_key_t step_hit(int x, int y)
{
    const int dx = abs(x - CX), dy = y - STEP_Y;
    if (abs(dy) <= STEP_R && dx <= 48) {
        return STEP_CYCLE;
    }
    if ((dx - STEP_X) * (dx - STEP_X) + dy * dy <= STEP_R * STEP_R) {
        return x < CX ? STEP_LESS : STEP_MORE;
    }
    return STEP_NONE;
}

static inline int dial_clamp(int value, int lo, int hi)
{
    return value < lo ? lo : value > hi ? hi : value;
}

static inline int dial_nudge(int target, step_key_t key, int step, int lo, int hi)
{
    const int delta = key == STEP_LESS ? -step : key == STEP_MORE ? step : 0;
    return dial_clamp(target + delta, lo, hi);
}

typedef struct {
    float previous, value; // polar degrees, accumulated target in tenths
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
static inline bool dial_drag(dial_t *d, int x, int y, int lo, int hi, int step, int *out)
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
    d->value += delta * 10.f;
    // Measure finger travel before clamping. At 719.9 degrees only 0.1 remains,
    // but a deliberate outward drag must still pass the 0.85 degree tap guard.
    if (!d->moving && fabsf(d->value - d->start) < 8.5f) {
        *out = d->start;
        return true;
    }
    d->moving = true;
    if (d->value > hi) {
        d->value = (float)hi;
    }
    if (d->value < lo) {
        d->value = (float)lo;
    }
    int snapped = d->start + (int)lroundf((d->value - d->start) / step) * step;
    if (d->value >= hi || d->value <= lo) {
        snapped = (int)d->value;
    }
    *out = dial_clamp(snapped, lo, hi);
    return true;
}
