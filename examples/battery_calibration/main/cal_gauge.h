/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint16_t voltage_mv;
    int16_t current_ma;
    int16_t avg_current_ma;
    float temperature_c;
    uint16_t soc_pct;
    uint16_t rem_cap_mah;
    uint16_t fcc_mah;
    uint16_t battery_status;
    uint16_t operation_status;
} cal_gauge_sample_t;

/**
 * @brief Attach BQ27220 without modifying its current RAM profile.
 */
esp_err_t cal_gauge_init(void);

/**
 * @brief Detach BQ27220 handle.
 */
esp_err_t cal_gauge_deinit(void);

/**
 * @brief Read instantaneous IVT and gauging telemetry from BQ27220.
 */
esp_err_t cal_gauge_read(cal_gauge_sample_t *out);

/**
 * @brief Print current live telemetry and key Data Memory registers.
 */
esp_err_t cal_gauge_print_diagnostics(void);

#ifdef __cplusplus
}
#endif
