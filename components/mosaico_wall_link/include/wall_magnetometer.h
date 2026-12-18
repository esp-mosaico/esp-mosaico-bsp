/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <stdint.h>
#include "bmm150.h"
#include "esp_err.h"
#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#endif

#define WALL_MAGNETOMETER_COUNT 2U
#define WALL_MAGNETOMETER_RATE_HZ 20U
#define WALL_MAGNETOMETER_PERIOD_US 50000U
#define WALL_MAGNETOMETER_ROUND_LIMIT_US 10000U
#define WALL_MAGNETOMETER_PAIR_MAX_AGE_US (2U * WALL_MAGNETOMETER_PERIOD_US)

typedef struct {
    uint64_t read_start_us, read_us;
    int16_t ut[3], adc[3];
    uint16_t rhall;
    uint8_t raw[8], drdy, adc_overflow_mask, invalid_mask;
} wall_magnetometer_frame_t;

typedef struct {
    wall_magnetometer_frame_t frame[WALL_MAGNETOMETER_COUNT];
    uint64_t pair_us;
} wall_magnetometer_pair_t;

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t wall_magnetometer_init(void);
void wall_magnetometer_deinit(void);
esp_err_t wall_magnetometer_recover(void);
esp_err_t wall_magnetometer_read_pair(wall_magnetometer_pair_t *out);

#ifdef __cplusplus
}
#endif
