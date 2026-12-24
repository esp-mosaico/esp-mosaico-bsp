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

#define WALL_SIDE_ON_MS 100
#define WALL_SIDE_OFF_MS 100
#define WALL_SIDE_OFF_COMMITTED_MS 250
#define WALL_SIDE_XY_EDGE 1200
#define WALL_SIDE_MAX_SAMPLE_GAP_MS 150
#define WALL_SIDE_ONSET_MAX_AGE_MS 655340U

typedef struct {
    bool held[2], over[2], have_sample;
    uint32_t since_ms[2], onset_ms[2], last_sample_ms;
    uint8_t committed, recontact, recovering;
} wall_side_t;

void wall_side_init(wall_side_t *s);
void wall_side_set_committed(wall_side_t *s, uint8_t edge_mask);
uint8_t wall_side_process(wall_side_t *s, int16_t right_x, int16_t left_x, uint32_t now_ms);
uint32_t wall_side_onset_ms(const wall_side_t *s, uint8_t edge_mask);

#ifdef __cplusplus
}
#endif
