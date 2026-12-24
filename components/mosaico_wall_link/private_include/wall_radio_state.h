/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "mosaico_wall_layout.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint64_t source;
    uint32_t boot;
    uint32_t sequence;
    int64_t rx_us;
    uint8_t len;
    uint8_t data[MOSAICO_WALL_WIRE_MAX];
} wall_radio_state_message_t;

typedef struct {
    uint64_t source;
    uint32_t boot;
    uint32_t previous_boot;
    int64_t heard_us;
    bool seen[2];
    bool pending[2];
    wall_radio_state_message_t stream[2];
} wall_radio_state_source_t;

typedef struct {
    wall_radio_state_source_t sources[MOSAICO_WALL_MAX_SCREENS];
} wall_radio_state_t;

bool wall_radio_state_push(wall_radio_state_t *state, const wall_radio_state_message_t *message);
bool wall_radio_state_pop(wall_radio_state_t *state, wall_radio_state_message_t *message);

#ifdef __cplusplus
}
#endif
