/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define WALL_MAX_NODES 16
#define WALL_CELL 480
#define WALL_GAP 48
#define WALL_PITCH (WALL_CELL + WALL_GAP)
#define WALL_UP_FLAT 255U

/* Physical edges; numerically identical to mosaico_edge_t. */
typedef enum {
    WALL_EDGE_NONE = 0,
    WALL_EDGE_TOP = 1,
    WALL_EDGE_RIGHT = 2,
    WALL_EDGE_BOTTOM = 3,
    WALL_EDGE_LEFT = 4,
} wall_edge_t;

#define WALL_EDGE_MASK(edge) ((uint8_t)(1U << ((edge) - WALL_EDGE_TOP)))

typedef struct {
    uint64_t id;
    int16_t x;
    int16_t y;
    uint16_t rotation;
} wall_node_t;

typedef struct {
    uint64_t local_id;
    uint64_t root_id;
    uint32_t topology_id;
    bool conflict;
    uint8_t node_count;
    wall_node_t nodes[WALL_MAX_NODES];
} wall_topology_t;

typedef enum {
    WALL_CAL_CALIBRATING = 0,
    WALL_CAL_READY,
    WALL_CAL_FAILED,
    WALL_CAL_MEASURING,
    WALL_CAL_DIFFERS,
} wall_cal_state_t;

static inline const char *wall_orient_name(uint8_t u)
{
    static const char *const NAMES[4] = { "TOP", "RIGHT", "BOTTOM", "LEFT" };
    return u == WALL_UP_FLAT ? "FLAT" : NAMES[u & 3U];
}

#ifdef __cplusplus
}
#endif
