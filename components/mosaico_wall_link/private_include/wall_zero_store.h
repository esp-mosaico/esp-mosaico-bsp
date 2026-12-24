/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>

#include "esp_err.h"

/* Vibe Mode shared information uses UTF-8 strings, not native structs. */
#define WALL_ZERO_TEXT_SIZE 64

typedef struct {
    float right_y, right_x, left_x;
} wall_zero_values_t;

bool wall_zero_encode(const wall_zero_values_t *zero, char *text, size_t capacity);
bool wall_zero_decode(const char *text, wall_zero_values_t *out);
esp_err_t wall_zero_load(wall_zero_values_t *out);
esp_err_t wall_zero_save(const wall_zero_values_t *zero);
