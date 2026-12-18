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

int wall_layout_yaw_diff(int a, int b);
void wall_layout_yaw_encode(const wall_layout_screen_t *s, uint8_t *out);
void wall_layout_yaw_decode(const uint8_t *data, wall_layout_screen_t *out);
bool wall_layout_yaw_stabilize(wall_layout_screen_t *now, const wall_layout_screen_t *was, int hyst_deg);
void wall_layout_yaw_forget(wall_layout_t *l, uint64_t id);
void wall_layout_yaw_clear(wall_layout_t *l);
void wall_layout_yaw_heard(wall_layout_t *l, const wall_layout_screen_t *before, const wall_layout_screen_t *after);
void wall_layout_yaw_sync(wall_layout_t *l, uint32_t now_ms);
void wall_layout_yaw_purge_swiped(wall_layout_t *l, uint32_t now_ms);
float wall_layout_yaw_penalty(const wall_layout_work_t *w, int i, int ei, int j, int ej);
bool wall_layout_yaw_proves(const wall_layout_t *l, uint64_t a, int ea, uint64_t b, int eb);
bool wall_layout_seam_anchored(const wall_layout_t *l, uint64_t a, int ea, uint64_t b, int eb);
bool wall_layout_seam_can_remember(const wall_layout_t *l, uint64_t a, int ea, uint64_t b, int eb, uint32_t now_ms);
void wall_layout_tilt_unify(const wall_layout_t *l, const int *idx, int n, uint8_t *up_out);
void wall_layout_effective_ups(const wall_layout_t *l, uint32_t now_ms, uint8_t up_out[WALL_LAYOUT_SCREENS]);

#ifdef __cplusplus
}
#endif
