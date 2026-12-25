/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once
#include <stdatomic.h>
#include <stdbool.h>

enum { ANGLE_MAX = 720, IDLE_SECONDS = 30 };
typedef enum { SERVO_IDLE, SERVO_CHECK, SERVO_ACTIVE, SERVO_DONE } servo_phase_t;

// The renderer publishes requests. The worker owns the bus until DONE, and
// publishes the session origin and limits before ACTIVE. Both sides are live
// until reboot. The renderer alone re-arms the channel after reading DONE.
typedef struct servo_control {
    atomic_int phase;
    atomic_bool stop;
    atomic_int target;   // committed on release, whole degrees relative to zero
    atomic_int reached;  // worker acknowledgement for the last settled request
    atomic_int position; // signed absolute count, INT_MIN if unknown
    atomic_int remaining;
    atomic_bool energized;
    int zero, low, high;
    const char *result;
} servo_control_t;

static inline int angle_counts(int degrees)
{
    return (degrees * 4096 + (degrees < 0 ? -180 : 180)) / 360;
}

static inline int angle_tenths(int counts)
{
    return (counts * 3600 + (counts < 0 ? -2048 : 2048)) / 4096;
}
