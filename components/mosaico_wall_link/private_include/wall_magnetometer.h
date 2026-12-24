/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <stdint.h>
#include "bmm150.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define WALL_MAGNETOMETER_COUNT 2U
#define WALL_MAGNETOMETER_RATE_HZ 20U
#define WALL_MAGNETOMETER_PERIOD_US 50000U

typedef struct {
    uint64_t read_start_us;
    uint64_t read_us;
    int16_t ut[3];
    int16_t adc[3];
    uint16_t rhall;
    uint8_t raw[8];
    uint8_t drdy;
    uint8_t adc_overflow_mask;
    uint8_t invalid_mask;
} wall_magnetometer_frame_t;

typedef struct {
    wall_magnetometer_frame_t frame[WALL_MAGNETOMETER_COUNT];
    uint64_t pair_us;
} wall_magnetometer_pair_t;

esp_err_t wall_magnetometer_init(void);
esp_err_t wall_magnetometer_deinit(void);
esp_err_t wall_magnetometer_read_pair(wall_magnetometer_pair_t *out);

#ifdef __cplusplus
}
#endif
