/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "wall_layout.h"

#ifdef __cplusplus
extern "C" {
#endif

#define WALL_ZERO_CHECK_CALM_MS 5000U
#define WALL_ZERO_CHECK_EVERY_MS 500U
#define WALL_ZERO_CHECK_REPORT_GAP_MS (2U * WALL_LAYOUT_EVERY_STILL_MS + WALL_LAYOUT_MIN_GAP_MS)
#define WALL_ZERO_CHECK_GAIN_MIN 0.40f
#define WALL_ZERO_CHECK_GAIN_MAX 1.30f
#define WALL_ZERO_CHECK_SPREAD 0.50f
#define WALL_ZERO_CHECK_RECOVERY_MARGIN 0.10f

typedef struct {
    wall_layout_set_t decided;
    uint64_t recovery_cells[8];
    uint64_t recovery_top_peer;
    int8_t recovery_turns[8];
    uint8_t recovery_up;
    uint32_t checked_ms, pending_ms, open_ms;
    bool disturbed, top_needs_proof;
    float k, expected, floor;
} wall_zero_check_t;

void wall_zero_check_init(wall_zero_check_t *c);
bool wall_zero_check_step(wall_zero_check_t *c, const wall_layout_t *l, const wall_layout_screen_t *local,
                          uint32_t now_ms);
float wall_zero_check_floor(float expected);
bool wall_zero_check_joined(int16_t k);
bool wall_zero_check_backed(const wall_layout_t *l, uint64_t id, uint32_t now_ms);

#ifdef __cplusplus
}
#endif
