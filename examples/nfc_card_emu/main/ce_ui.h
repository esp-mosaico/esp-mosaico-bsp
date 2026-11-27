/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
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

#define CE_MAX_SITES 12U

typedef enum {
    CE_STATE_OFFLINE = 0,
    CE_STATE_PAUSED,
    CE_STATE_READY,
    CE_STATE_RF_FIELD,
    CE_STATE_ACTIVE_SESSION,
    CE_STATE_SERVED_OK,
    CE_STATE_ERROR,
} ce_visual_state_t;

typedef struct {
    const char *name;        /**< Dropdown label & card title (ASCII) */
    const char *detail;      /**< Detail line shown on card (URL / phone / Wi-Fi / app) */
    const char *badge;       /**< Short badge shown in card corner (e.g. WEB, PHONE, WI-FI, APP) */
    const char *ndef_label;  /**< Short NDEF type label in params line (e.g. NDEF URI, NDEF WSC) */
    const char *uid_str;     /**< Emulated 4-byte UID string (08:XX:XX:XX) */
    uint32_t accent_rgb;     /**< Accent color for card border & badge */
} ce_site_view_t;

typedef struct {
    size_t selected_index;
    bool enabled;
    uint32_t change_gen;
} ce_ui_command_t;

esp_err_t ce_ui_init(const ce_site_view_t *sites, size_t site_count);
void ce_ui_set_hardware(bool online, const char *hw_subtitle);
void ce_ui_update_status(ce_visual_state_t state,
                         const char *activity_line,
                         uint32_t tap_count);
void ce_ui_get_command(ce_ui_command_t *out_cmd);

#ifdef __cplusplus
}
#endif
