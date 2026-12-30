/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CAL_LOG_DIR "/nand/batcal"

typedef enum {
    CAL_MODE_LOW_LOAD = 0,     /* Display off: extract DOD0..DOD100 and actual FCC. */
    CAL_MODE_DISPLAY_LOAD = 1, /* Fixed OLED white fill: extract working-load EDV2/1/0. */
} cal_discharge_mode_t;

typedef enum {
    CAL_STOP_USER = 0,
    CAL_STOP_CUTOFF,
    CAL_STOP_CHARGING,
    CAL_STOP_ERROR,
} cal_stop_reason_t;

typedef struct {
    cal_discharge_mode_t mode;
    uint16_t cutoff_mv;
    uint32_t interval_ms;
    uint32_t sync_every_samples;
    bool (*stop_requested)(void);
} cal_record_config_t;

/**
 * @brief Mount the board SPI NAND LittleFS volume without auto-formatting.
 */
esp_err_t cal_storage_mount(void);

/**
 * @brief Unmount the SPI NAND LittleFS volume.
 */
esp_err_t cal_storage_unmount(void);

/**
 * @brief Format and mount the SPI NAND LittleFS volume (destructive).
 */
esp_err_t cal_storage_format(void);

/**
 * @brief Check whether the NAND volume is currently mounted.
 */
bool cal_storage_is_mounted(void);

/**
 * @brief Record a discharge CSV to /nand/batcal until cutoff, charging, or stop request.
 */
esp_err_t cal_recorder_run(const cal_record_config_t *cfg, char *out_filename, size_t out_size,
                           cal_stop_reason_t *out_reason);

/**
 * @brief Print NAND usage and all recorded CSV files.
 */
esp_err_t cal_recorder_list_files(void);

/**
 * @brief Find the newest CSV filename (by sequence number) under /nand/batcal.
 */
esp_err_t cal_recorder_find_latest(char *out_filename, size_t out_size);

/**
 * @brief Print a CSV file to stdout. When gpc_only is true, emit 4 raw IVT columns only.
 */
esp_err_t cal_recorder_dump_file(const char *filename, bool gpc_only);

/**
 * @brief Compute coulomb-integrated capacity, DOD0..DOD100, and EDV2/1/0 from a CSV file.
 */
esp_err_t cal_recorder_analyze_file(const char *filename);

/**
 * @brief Analyze every CSV file stored in /nand/batcal.
 */
esp_err_t cal_recorder_analyze_all(void);

/**
 * @brief Remove one CSV file from /nand/batcal.
 */
esp_err_t cal_recorder_remove_file(const char *filename);

/**
 * @brief Remove all CSV files from /nand/batcal.
 */
esp_err_t cal_recorder_clear_all(void);

#ifdef __cplusplus
}
#endif
