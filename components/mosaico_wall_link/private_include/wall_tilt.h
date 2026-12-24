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

#define WALL_TILT_UP_FLAT 255U
#ifndef WALL_TILT_TAU_S
#define WALL_TILT_TAU_S 0.20f
#endif
#define WALL_TILT_DT_MIN_S 0.001f
#define WALL_TILT_DT_MAX_S 0.050f
#define WALL_TILT_GAP_US 120000LL
#define WALL_TILT_FLAT_G 0.42f
#define WALL_TILT_LEAVE_FLAT_G 0.50f
#define WALL_TILT_ENTER_FLAT_G 0.36f
#define WALL_TILT_HINT_MIN_G 0.18f
#define WALL_TILT_STILL_DYN_G 0.23f
#define WALL_TILT_STILL_DPS 55.0f
#define WALL_TILT_NORM_MIN_G 0.68f
#define WALL_TILT_NORM_MAX_G 1.32f
#define WALL_TILT_AXIS_DEG 29.0f
#define WALL_TILT_HOLD_US 350000LL
#define WALL_TILT_MUTE_TAIL_US 150000LL

typedef struct {
    bool have_gravity;
    float g[3];
    float strength;
    int64_t last_us;
    int64_t candidate_us;
    int64_t mute_until_us;
    uint8_t up;
    uint8_t candidate;
} wall_tilt_t;

void wall_tilt_init(wall_tilt_t *tilt);
void wall_tilt_mute(wall_tilt_t *tilt, int64_t until_us);
bool wall_tilt_update(wall_tilt_t *tilt, float ax, float ay, float az, float gyro_dps, int64_t now_us);
uint8_t wall_tilt_hint(const wall_tilt_t *tilt);

#ifdef __cplusplus
}
#endif
