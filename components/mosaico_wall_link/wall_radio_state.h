/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "wall_layout.h"

typedef struct {
    uint64_t source;
    uint32_t boot, sequence;
    int64_t rx_us;
    uint8_t len, data[WALL_LAYOUT_DECISION_MAX];
} wall_radio_state_message_t;

typedef struct {
    uint64_t source;
    uint32_t boot;
    int64_t heard_us;
    bool seen[2], pending[2];
    wall_radio_state_message_t stream[2];
} wall_radio_state_source_t;

typedef struct {
    wall_radio_state_source_t sources[WALL_LAYOUT_SCREENS];
} wall_radio_state_t;

bool wall_radio_state_push(wall_radio_state_t *state, const wall_radio_state_message_t *message);
bool wall_radio_state_pop(wall_radio_state_t *state, wall_radio_state_message_t *message);
