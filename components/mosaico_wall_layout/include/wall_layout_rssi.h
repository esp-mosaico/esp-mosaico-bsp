/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include "wall_layout.h"
#include "wall_layout_priv.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define WALL_LAYOUT_RSSI_NEAR_DBM (-16)
#define WALL_LAYOUT_RSSI_FREE_DB 7.5f
#define WALL_LAYOUT_RSSI_REL_SLOPE 0.30f
#define WALL_LAYOUT_RSSI_REL_MAX 3.5f
#define WALL_LAYOUT_RSSI_FAR_DBM (-30)
#define WALL_LAYOUT_RSSI_FAR_SLOPE 11.5f
#define WALL_LAYOUT_RSSI_CAP 11.5f
#define WALL_LAYOUT_RSSI_TOP_FREE_DB 3.5f
#define WALL_LAYOUT_RSSI_TOP_SLOPE 0.50f
#define WALL_LAYOUT_RSSI_TOP_MAX 2.5f
#define WALL_LAYOUT_RSSI_TOP_TOUCH_DBM (-10)
#define WALL_LAYOUT_RSSI_TOP_TOUCH_GAP_DB 8
#define WALL_LAYOUT_RSSI_TOP_TOUCH_BONUS 2.5f
#define WALL_LAYOUT_RSSI_HYST_DB 3

float wall_layout_rssi_penalty(const wall_layout_work_t *w, int i, int j);
float wall_layout_rssi_top_penalty(const wall_layout_work_t *w, int i, int j);
float wall_layout_rssi_top_touch_bonus(const wall_layout_work_t *w, int i, int j);
float wall_layout_rssi_edge_penalty(const wall_layout_work_t *w, int i, int ei, int j, int ej);
bool wall_layout_rssi_observed(const wall_layout_screen_t *a, const wall_layout_screen_t *b);
bool wall_layout_rssi_near_seam(const wall_layout_screen_t *a, int ea, const wall_layout_screen_t *b, int eb);
void wall_layout_rssi_encode(const wall_layout_screen_t *s, uint8_t *out);
void wall_layout_rssi_decode(const wall_layout_t *l, const uint8_t *data, wall_layout_screen_t *out);
bool wall_layout_rssi_stabilize(wall_layout_screen_t *now, const wall_layout_screen_t *was, int hyst_db);

#ifdef __cplusplus
}
#endif
