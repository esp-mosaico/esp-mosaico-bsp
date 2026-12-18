/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "wall_sensor_bus.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#ifdef ESP_PLATFORM
#include "bsp/esp_mosaico.h"
#include "driver/i2c_master.h"
#endif

static const char *TAG = "wall_sensor_bus";
static StaticSemaphore_t s_lock_storage;
static SemaphoreHandle_t s_lock;
static portMUX_TYPE s_init_mux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t s_generation;
static int64_t s_retry_after_us;

static void ensure_lock(void)
{
    if (__atomic_load_n(&s_lock, __ATOMIC_ACQUIRE)) return;
    portENTER_CRITICAL(&s_init_mux);
    if (!s_lock) __atomic_store_n(&s_lock, xSemaphoreCreateRecursiveMutexStatic(&s_lock_storage), __ATOMIC_RELEASE);
    portEXIT_CRITICAL(&s_init_mux);
}

esp_err_t wall_sensor_bus_init(void) { ensure_lock(); return s_lock ? ESP_OK : ESP_ERR_NO_MEM; }

bool wall_sensor_bus_lock(uint32_t timeout_ms)
{
    if (xPortInIsrContext()) return false;
    ensure_lock();
    if (!s_lock) return false;
    return xSemaphoreTakeRecursive(s_lock, timeout_ms ? pdMS_TO_TICKS(timeout_ms) : 0) == pdTRUE;
}

void wall_sensor_bus_unlock(void)
{
    if (!xPortInIsrContext() && s_lock) (void)xSemaphoreGiveRecursive(s_lock);
}

uint32_t wall_sensor_bus_generation(void) { return __atomic_load_n(&s_generation, __ATOMIC_ACQUIRE); }

esp_err_t wall_sensor_bus_recover(void)
{
    if (!wall_sensor_bus_lock(WALL_SENSOR_BUS_GATE_MS)) return ESP_ERR_TIMEOUT;
    esp_err_t err = ESP_OK;
    const int64_t now_us = esp_timer_get_time();
    if (now_us < s_retry_after_us) {
        err = ESP_ERR_NOT_FINISHED;
    } else {
        s_retry_after_us = now_us + (int64_t)WALL_SENSOR_BUS_RECOVERY_BACKOFF_MS * 1000LL;
        __atomic_add_fetch(&s_generation, 1U, __ATOMIC_ACQ_REL);
#ifdef ESP_PLATFORM
        i2c_master_bus_handle_t bus = bsp_i2c_get_handle();
        if (bus) {
            err = i2c_master_bus_reset(bus);
            if (err != ESP_OK) ESP_LOGW(TAG, "I2C bus reset failed: %s", esp_err_to_name(err));
        }
#endif
    }
    wall_sensor_bus_unlock();
    return err;
}
