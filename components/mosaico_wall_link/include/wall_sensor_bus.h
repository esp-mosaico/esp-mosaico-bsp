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

#define WALL_SENSOR_BUS_GATE_MS 100U
#define WALL_SENSOR_BUS_RECOVERY_BACKOFF_MS 250U

esp_err_t wall_sensor_bus_init(void);
bool wall_sensor_bus_lock(uint32_t timeout_ms);
void wall_sensor_bus_unlock(void);
uint32_t wall_sensor_bus_generation(void);
esp_err_t wall_sensor_bus_recover(void);

#ifdef __cplusplus
}
#endif
