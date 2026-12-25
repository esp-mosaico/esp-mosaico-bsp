/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <limits.h>
#include <stdint.h>
#include "dial.h"
#include "servo_control.h"

enum { ARM_MS = 1000 };
typedef enum { NONE, HOLD, HOME, DRAG, ADJUST } gesture_t;
typedef struct {
    gesture_t gesture;
    uint32_t start_ms;
    dial_t dial;
    step_key_t key;
    unsigned step_index;
} pointer_t;

static inline void pointer_down(pointer_t *p, servo_control_t *c, int x, int y, uint32_t now)
{
    p->gesture = NONE;
    const int phase = atomic_load(&c->phase);
    if (phase == SERVO_IDLE && radius2(x, y) <= POWER_R * POWER_R) {
        p->gesture = HOLD;
        p->start_ms = now;
    } else if ((phase == SERVO_CHECK || phase == SERVO_ACTIVE) && in_control(x, y, STOP_X)) {
        atomic_store(&c->stop, true);
    } else if (phase == SERVO_ACTIVE && !atomic_load(&c->stop)) {
        int target = atomic_load(&c->target);
        p->key = step_hit(x, y);
        if (p->key != STEP_NONE) {
            p->gesture = ADJUST;
        } else if (in_control(x, y, HOME_X) && atomic_load(&c->reached) == target) {
            p->gesture = HOME;
        } else if (dial_grab(&p->dial, x, y, target)) {
            p->gesture = DRAG;
        }
    }
}

static inline void pointer_move(pointer_t *p, servo_control_t *c, int x, int y)
{
    if ((p->gesture == HOLD && radius2(x, y) > POWER_R * POWER_R) ||
        (p->gesture == ADJUST && p->key != step_hit(x, y)) || (p->gesture == HOME && !in_control(x, y, HOME_X))) {
        p->gesture = NONE;
    }
    if (p->gesture != DRAG || atomic_load(&c->phase) != SERVO_ACTIVE || atomic_load(&c->stop)) {
        return;
    }
    int target;
    if (!dial_drag(&p->dial, x, y, c->low, c->high, dial_steps[p->step_index], &target)) {
        p->gesture = NONE;
    } else if (p->dial.moving && target != atomic_load(&c->target)) {
        atomic_store(&c->target, target);
    }
}

// Return true only when a long press hands a new session to the UART task.
static inline bool pointer_up(pointer_t *p, servo_control_t *c, uint32_t now)
{
    gesture_t previous = p->gesture;
    p->gesture = NONE;
    const int phase = atomic_load(&c->phase);
    if (phase == SERVO_IDLE && previous == HOLD && now - p->start_ms >= ARM_MS) {
        atomic_store(&c->stop, false);
        atomic_store(&c->target, 0);
        atomic_store(&c->reached, 0);
        atomic_store(&c->position, INT_MIN);
        atomic_store(&c->energized, false);
        atomic_store(&c->phase, SERVO_CHECK);
        return true;
    }
    if (phase == SERVO_ACTIVE && !atomic_load(&c->stop)) {
        if (previous == HOME) {
            atomic_store(&c->target, 0);
        } else if (previous == ADJUST && p->key == STEP_CYCLE) {
            p->step_index = (p->step_index + 1) % STEP_COUNT;
        } else if (previous == ADJUST) {
            int target = atomic_load(&c->target);
            atomic_store(&c->target, dial_nudge(target, p->key, dial_steps[p->step_index], c->low, c->high));
        }
    }
    return false;
}
