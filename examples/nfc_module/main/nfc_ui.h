/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    NFC_PRESET_URL_1 = 0,
    NFC_PRESET_TEXT,
    NFC_PRESET_URL_2,
    NFC_PRESET_CLEAR,
    NFC_PRESET_COUNT,
} nfc_preset_t;

typedef struct {
    const char *badge;
    const char *title;
    const char *subtitle;
} nfc_preset_info_t;

typedef enum {
    NFC_RESULT_NEUTRAL = 0,
    NFC_RESULT_INFO,
    NFC_RESULT_SUCCESS,
    NFC_RESULT_ERROR,
} nfc_result_level_t;

/**
 * @brief Start the CO5300 display + CST9217 touch controller and create the NFC module UI
 */
esp_err_t nfc_ui_init(const nfc_preset_info_t presets[NFC_PRESET_COUNT]);

/**
 * @brief Update hardware connection status
 */
void nfc_ui_set_offline(const char *reason);
void nfc_ui_set_ready(const char *chip_name, uint8_t i2c_addr, uint8_t version, uint32_t clock_hz);

/**
 * @brief Update the live tag / operation result banner
 */
void nfc_ui_set_tag_result(const char *uid_title,
                           const char *cap_badge,
                           const char *content_line,
                           const char *status_line,
                           nfc_result_level_t level);

/**
 * @brief Read current user selection and arm state (thread-safe)
 */
void nfc_ui_get_command(nfc_preset_t *out_preset,
                        bool *out_armed,
                        uint32_t *out_arm_gen);

/**
 * @brief Disarm write mode (called automatically after a verified write)
 */
void nfc_ui_disarm(void);

#ifdef __cplusplus
}
#endif
