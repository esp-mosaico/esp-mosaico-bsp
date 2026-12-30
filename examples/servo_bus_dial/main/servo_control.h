/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once
#include <stdatomic.h>
#include <stdbool.h>

enum { ANGLE_MAX_TENTHS = 7200, IDLE_SECONDS = 30 };
typedef enum { SERVO_IDLE, SERVO_CHECK, SERVO_ACTIVE, SERVO_DONE } servo_phase_t;

// The renderer publishes requests. The worker owns the bus until DONE, and
// publishes the session origin and limits before ACTIVE. Both sides are live
// until reboot. The renderer alone re-arms the channel after reading DONE.
typedef struct servo_control {
    atomic_int phase;
    atomic_bool stop;
    atomic_int target;   // latest requested angle in tenths of a degree from zero
    atomic_int reached;  // settled tenths, INT_MIN while tracking
    atomic_int position; // signed absolute count, INT_MIN if unknown
    atomic_int remaining;
    atomic_bool energized;
    int zero;      // absolute encoder count
    int low, high; // inclusive limits in tenths of a degree
    const char *result;
} servo_control_t;

// Round the absolute displacement once. Adding rounded increments would drift.
static inline int counts_from_tenths(int tenths)
{
    return (tenths * 4096 + (tenths < 0 ? -1800 : 1800)) / 3600;
}

static inline int angle_tenths(int counts)
{
    return (counts * 3600 + (counts < 0 ? -2048 : 2048)) / 4096;
}
