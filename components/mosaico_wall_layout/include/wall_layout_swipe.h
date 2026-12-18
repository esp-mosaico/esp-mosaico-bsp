/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include "wall_layout.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    const wall_layout_t *layout;
    const int *indices;
    const uint8_t *up;
    int count;
} wall_layout_swipe_view_t;

float wall_layout_swipe_bonus(const wall_layout_swipe_view_t *view, const wall_layout_screen_t *a, int ea,
                              const wall_layout_screen_t *b, int eb);
bool wall_layout_swipe_proves(const wall_layout_t *layout, uint64_t a, int ea, uint64_t b, int eb,
                              uint32_t now_ms, uint32_t keep_ms);

#ifdef __cplusplus
}
#endif
