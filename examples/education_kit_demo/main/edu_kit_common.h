/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "bsp/esp_mosaico.h"
#include "esp_err.h"
#include "lvgl.h"
#include "mosaico_module_mgr.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Unified 480x480 theme palette. */
#define EDU_COL_BG                  0x08131E
#define EDU_COL_CARD                0x112436
#define EDU_COL_CARD_BORDER         0x1E3A54
#define EDU_COL_TEXT                0xF2F6FA
#define EDU_COL_MUTED               0x8AA0B4
#define EDU_COL_CYAN                0x3CC8FF
#define EDU_COL_GREEN               0x3AD29F
#define EDU_COL_AMBER               0xF5B041
#define EDU_COL_CORAL               0xFF647C
#define EDU_COL_PURPLE              0x9B7BFF
#define EDU_COL_BTN_DARK            0x1A334A

typedef enum {
    EDU_MOD_KEY_ARRAY = 0,
    EDU_MOD_ROTARY_KNOB,
    EDU_MOD_LIGHTING_CTRL_1,
    EDU_MOD_LIGHTING_CTRL_2,
    EDU_MOD_SIDE_POWER,
    EDU_MOD_TOUCH_EXP,
    EDU_MOD_MOTION_CTRL,
    EDU_MOD_IR_ENV,
    EDU_MOD_DRIVE_GEN,
    EDU_MOD_DUAL_NFC,
    EDU_MOD_COUNT,
} edu_mod_id_t;

typedef struct {
    edu_mod_id_t id;
    const char *code;
    const char *short_name;
    const char *card_sub;
    uint8_t board_type;
    uint16_t board_id;
    bool match_board_id;
    esp_err_t (*start)(mosaico_module_mgr_slot_t initial_slot, lv_obj_t *parent);
    void (*stop)(void);
} edu_module_desc_t;

/* Module registry. */
const edu_module_desc_t *edu_get_module_desc(edu_mod_id_t id);
bool edu_find_module(uint8_t board_type, uint16_t board_id, edu_mod_id_t *out_id);

/* Navigation back to Hub (safe asynchronous LVGL transition). */
void edu_request_return_to_hub(void);
/* Worker-safe. The Hub timer performs all LVGL cleanup. */
void edu_report_open_failure(esp_err_t error);
/* Preserve a failed close for a synchronous retry before the next Hub action. */
esp_err_t edu_close_driver(esp_err_t (*close_fn)(void));

/* Shared LVGL UI helpers. */
lv_obj_t *edu_ui_make_label(lv_obj_t *parent, const char *text, uint32_t hex_col,
                            const lv_font_t *font);
lv_obj_t *edu_ui_make_card(lv_obj_t *parent, int32_t x, int32_t y, int32_t w, int32_t h);
lv_obj_t *edu_ui_make_btn(lv_obj_t *parent, const char *text, uint32_t bg_hex,
                          int32_t x, int32_t y, int32_t w, int32_t h,
                          lv_event_cb_t cb, void *user_data, lv_obj_t **out_lbl);
lv_obj_t *edu_ui_add_back_btn(lv_obj_t *parent);

/* Subboard page entry declarations. Page implementations live in their own files. */
esp_err_t edu_mod_key_array_start(mosaico_module_mgr_slot_t initial_slot, lv_obj_t *parent);
void edu_mod_key_array_stop(void);

esp_err_t edu_mod_rotary_knob_start(mosaico_module_mgr_slot_t initial_slot, lv_obj_t *parent);
void edu_mod_rotary_knob_stop(void);

esp_err_t edu_mod_lighting_ctrl_1_start(mosaico_module_mgr_slot_t initial_slot, lv_obj_t *parent);
void edu_mod_lighting_ctrl_1_stop(void);

esp_err_t edu_mod_lighting_ctrl_2_start(mosaico_module_mgr_slot_t initial_slot, lv_obj_t *parent);
void edu_mod_lighting_ctrl_2_stop(void);

esp_err_t edu_mod_side_power_start(mosaico_module_mgr_slot_t initial_slot, lv_obj_t *parent);
void edu_mod_side_power_stop(void);

esp_err_t edu_mod_touch_exp_start(mosaico_module_mgr_slot_t initial_slot, lv_obj_t *parent);
void edu_mod_touch_exp_stop(void);

esp_err_t edu_mod_motion_ctrl_start(mosaico_module_mgr_slot_t initial_slot, lv_obj_t *parent);
void edu_mod_motion_ctrl_stop(void);

esp_err_t edu_mod_ir_env_start(mosaico_module_mgr_slot_t initial_slot, lv_obj_t *parent);
void edu_mod_ir_env_stop(void);

esp_err_t edu_mod_drive_gen_start(mosaico_module_mgr_slot_t initial_slot, lv_obj_t *parent);
void edu_mod_drive_gen_stop(void);

esp_err_t edu_mod_dual_nfc_start(mosaico_module_mgr_slot_t initial_slot, lv_obj_t *parent);
void edu_mod_dual_nfc_stop(void);

#ifdef __cplusplus
}
#endif
