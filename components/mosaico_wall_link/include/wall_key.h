/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define WALL_KEY_PRESS_MS 80
#define WALL_KEY_TAP_MAX_MS 500
#define WALL_KEY_GAP_MAX_MS 500

typedef enum { WALL_KEY_NONE = 0, WALL_KEY_SINGLE, WALL_KEY_DOUBLE } wall_key_event_t;

typedef struct {
    bool down, press_still, pending, pending_still;
    uint32_t down_ms, tap_end_ms;
} wall_key_t;

static inline wall_key_event_t wall_key_sample(wall_key_t *k, bool pressed, bool still, uint32_t now_ms)
{
    wall_key_event_t event = WALL_KEY_NONE;
    if (k->pending) {
        k->pending_still &= still;
        if (!k->down && now_ms - k->tap_end_ms > WALL_KEY_GAP_MAX_MS) {
            event = k->pending_still ? WALL_KEY_SINGLE : WALL_KEY_NONE;
            k->pending = false; k->tap_end_ms = 0;
        }
    }
    if (pressed && !k->down) {
        k->down = true; k->down_ms = now_ms; k->press_still = still;
    } else if (pressed) {
        k->press_still &= still;
    } else if (k->down) {
        k->down = false;
        const uint32_t held = now_ms - k->down_ms;
        if (held < WALL_KEY_PRESS_MS || held > WALL_KEY_TAP_MAX_MS) {
            k->pending = false; k->tap_end_ms = 0;
        } else if (k->pending) {
            k->pending = false; k->tap_end_ms = 0; event = WALL_KEY_DOUBLE;
        } else {
            k->pending = true; k->pending_still = k->press_still && still; k->tap_end_ms = now_ms;
        }
    }
    return event;
}
