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

#define WALL_STATE_AXES 6
#define WALL_STATE_STABLE_UT 40
#define WALL_STATE_STEADY_MS 120
#define WALL_STATE_Z_OVER 30000
#define WALL_STATE_RUN_SAMPLES 64
#define WALL_STATE_ZERO_STEADY_MS 400
#define WALL_STATE_ZERO_STEADY_UT 20
#define WALL_STATE_ZERO_WAIT_MS 6000
#define WALL_STATE_ZERO_JUMP_UT 175
#define WALL_STATE_ZERO_AGREE_UT 70
#define WALL_STATE_ZERO_CONFIRM_MS 20000
#define WALL_STATE_ZERO_MAX_UT 1100
#define WALL_STATE_ZERO_PAIR_MS 60000
#define WALL_STATE_ZERO_PAIR_TOL_DEG 30
#define WALL_STATE_ZERO_EXT_MAX_UT 140
#define WALL_STATE_ZERO_GRAD_MAX_UT 100
#define WALL_STATE_MAX_SAMPLE_GAP_MS 150
#define WALL_STATE_UNSTABLE_LEVEL_MS 300
#define WALL_STATE_BOTTOM_SAMPLES 2
#define WALL_STATE_BOTTOM_OFF_SAMPLES 5
#define WALL_STATE_BOTTOM_ON_UT 1150
#define WALL_STATE_LY_SAMPLES 3
#define WALL_STATE_XY_EDGE 1200
#define WALL_STATE_ZERO_VERSION 4

typedef struct {
    uint8_t version;
    bool have_x;
    float level, rx, lx;
} wall_state_zero_t;

typedef enum {
    WALL_STATE_ZERO_IDLE = 0,
    WALL_STATE_ZERO_WAITING,
    WALL_STATE_ZERO_DONE,
    WALL_STATE_ZERO_FAILED,
    WALL_STATE_ZERO_DIFFERS,
} wall_state_zero_result_t;

typedef struct {
    uint16_t n;
    uint32_t since_ms, last_ms;
    uint8_t over;
    int16_t lo[WALL_STATE_AXES], hi[WALL_STATE_AXES];
    int32_t sum[WALL_STATE_AXES];
} wall_state_run_t;

typedef struct {
    bool have_zero, have_zero_x;
    float zero, zero_rx, zero_lx;
    uint8_t up, sides;
    bool still, started, paired;
    uint32_t handled_ms;
    uint8_t bottom, bottom_candidate, bottom_run;
    bool bottom_recovering;
    int16_t ly[WALL_STATE_LY_SAMPLES];
    uint8_t ly_next, ly_count;
    wall_state_run_t settle;
    bool have_level, settled, sample_valid;
    uint32_t sample_ms, unstable_since_ms;
    uint8_t level_over;
    float level[WALL_STATE_AXES];
    uint8_t zero_state;
    uint32_t zero_asked_ms;
    wall_state_run_t zero_run;
    bool have_zero_maybe;
    uint32_t zero_maybe_ms;
    float zero_maybe, zero_maybe_rx, zero_maybe_lx;
    uint8_t yaw_epoch;
    int16_t yaw_deg;
    bool have_zero_ref;
    uint32_t zero_ref_ms;
    uint8_t zero_ref_up, zero_ref_yaw_epoch;
    int16_t zero_ref_yaw_deg;
    float zero_ref_y, zero_ref_rx, zero_ref_lx, zero_ref_rz, zero_ref_lz;
    bool zero_ref_rz_over, zero_ref_lz_over;
} wall_state_t;

void wall_state_init(wall_state_t *s);
void wall_state_sample(wall_state_t *s, const int16_t v[WALL_STATE_AXES], uint8_t up, uint8_t sides, bool still,
                       uint32_t now_ms);
void wall_state_no_sample(wall_state_t *s, uint32_t now_ms);
void wall_state_zero_request(wall_state_t *s, uint32_t now_ms);
void wall_state_set_heading(wall_state_t *s, uint8_t yaw_epoch, int16_t yaw_deg);
void wall_state_zero_request_yaw(wall_state_t *s, uint32_t now_ms, uint8_t yaw_epoch, int16_t yaw_deg);
wall_state_zero_result_t wall_state_zero_poll(wall_state_t *s);
void wall_state_set_zero(wall_state_t *s, float level);
void wall_state_set_zero_x(wall_state_t *s, float rx, float lx);
void wall_state_fill(const wall_state_t *s, wall_layout_screen_t *out);

#ifdef __cplusplus
}
#endif
