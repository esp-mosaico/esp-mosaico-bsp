/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include "edu_kit_common.h"

static const edu_module_desc_t s_modules[EDU_MOD_COUNT] = {
    [EDU_MOD_KEY_ARRAY] = {
        .id = EDU_MOD_KEY_ARRAY,
        .code = "KEY",
        .short_name = "Key Array",
        .card_sub = "4x4 Matrix + RGB",
        .board_type = MOSAICO_BOARD_TYPE_KEY_ARRAY,
        .start = edu_mod_key_array_start,
        .stop = edu_mod_key_array_stop,
    },
    [EDU_MOD_ROTARY_KNOB] = {
        .id = EDU_MOD_ROTARY_KNOB,
        .code = "KNOB",
        .short_name = "Rotary Knob",
        .card_sub = "EC11 + LED Ring",
        .board_type = MOSAICO_BOARD_TYPE_ROTARY_KNOB,
        .start = edu_mod_rotary_knob_start,
        .stop = edu_mod_rotary_knob_stop,
    },
    [EDU_MOD_LIGHTING_CTRL_1] = {
        .id = EDU_MOD_LIGHTING_CTRL_1,
        .code = "LIGHT-1",
        .short_name = "Lighting Ctrl",
        .card_sub = "Board ID 1",
        .board_type = MOSAICO_BOARD_TYPE_LIGHTING_CTRL,
        .board_id = 1,
        .match_board_id = true,
        .start = edu_mod_lighting_ctrl_1_start,
        .stop = edu_mod_lighting_ctrl_1_stop,
    },
    [EDU_MOD_LIGHTING_CTRL_2] = {
        .id = EDU_MOD_LIGHTING_CTRL_2,
        .code = "LIGHT-2",
        .short_name = "Lighting Ctrl",
        .card_sub = "Board ID 2",
        .board_type = MOSAICO_BOARD_TYPE_LIGHTING_CTRL,
        .board_id = 2,
        .match_board_id = true,
        .start = edu_mod_lighting_ctrl_2_start,
        .stop = edu_mod_lighting_ctrl_2_stop,
    },
    [EDU_MOD_SIDE_POWER] = {
        .id = EDU_MOD_SIDE_POWER,
        .code = "POWER",
        .short_name = "Side Power",
        .card_sub = "Battery & Power",
        .board_type = MOSAICO_BOARD_TYPE_SIDE_POWER,
        .start = edu_mod_side_power_start,
        .stop = edu_mod_side_power_stop,
    },
    [EDU_MOD_TOUCH_EXP] = {
        .id = EDU_MOD_TOUCH_EXP,
        .code = "TOUCH",
        .short_name = "Touch Exp",
        .card_sub = "8ch Cap + RGB + ADC",
        .board_type = MOSAICO_BOARD_TYPE_TOUCH_EXP,
        .start = edu_mod_touch_exp_start,
        .stop = edu_mod_touch_exp_stop,
    },
    [EDU_MOD_MOTION_CTRL] = {
        .id = EDU_MOD_MOTION_CTRL,
        .code = "MOTION",
        .short_name = "Motion Ctrl",
        .card_sub = "2x DC + 4x Servo",
        .board_type = MOSAICO_BOARD_TYPE_MOTION_CTRL,
        .start = edu_mod_motion_ctrl_start,
        .stop = edu_mod_motion_ctrl_stop,
    },
    [EDU_MOD_IR_ENV] = {
        .id = EDU_MOD_IR_ENV,
        .code = "IR-ENV",
        .short_name = "IR & Env",
        .card_sub = "AHT30 + Lux + IR",
        .board_type = MOSAICO_BOARD_TYPE_IR_ENV,
        .start = edu_mod_ir_env_start,
        .stop = edu_mod_ir_env_stop,
    },
    [EDU_MOD_DRIVE_GEN] = {
        .id = EDU_MOD_DRIVE_GEN,
        .code = "DRIVE",
        .short_name = "Drive & Gen",
        .card_sub = "Motor + Generator",
        .board_type = MOSAICO_BOARD_TYPE_DRIVE_GEN,
        .start = edu_mod_drive_gen_start,
        .stop = edu_mod_drive_gen_stop,
    },
    [EDU_MOD_DUAL_NFC] = {
        .id = EDU_MOD_DUAL_NFC,
        .code = "NFC",
        .short_name = "Dual NFC",
        .card_sub = "Reader + Card",
        .board_type = MOSAICO_BOARD_TYPE_DUAL_NFC,
        .start = edu_mod_dual_nfc_start,
        .stop = edu_mod_dual_nfc_stop,
    },
};

const edu_module_desc_t *edu_get_module_desc(edu_mod_id_t id)
{
    if (id < 0 || id >= EDU_MOD_COUNT) {
        return NULL;
    }
    return &s_modules[id];
}

bool edu_find_module(uint8_t board_type, uint16_t board_id, edu_mod_id_t *out_id)
{
    for (int i = 0; i < EDU_MOD_COUNT; ++i) {
        const edu_module_desc_t *desc = &s_modules[i];
        if (desc->board_type == board_type &&
            (!desc->match_board_id || desc->board_id == board_id)) {
            if (out_id) {
                *out_id = (edu_mod_id_t)i;
            }
            return true;
        }
    }
    return false;
}

lv_obj_t *edu_ui_make_label(lv_obj_t *parent, const char *text, uint32_t hex_col,
                            const lv_font_t *font)
{
    lv_obj_t *lbl = lv_label_create(parent);
    lv_label_set_text(lbl, text);
    lv_obj_set_style_text_color(lbl, lv_color_hex(hex_col), 0);
    if (font) {
        lv_obj_set_style_text_font(lbl, font, 0);
    }
    return lbl;
}

lv_obj_t *edu_ui_make_card(lv_obj_t *parent, int32_t x, int32_t y, int32_t w, int32_t h)
{
    lv_obj_t *card = lv_obj_create(parent);
    lv_obj_set_pos(card, x, y);
    lv_obj_set_size(card, w, h);
    lv_obj_set_style_bg_color(card, lv_color_hex(EDU_COL_CARD), 0);
    lv_obj_set_style_bg_opa(card, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(card, lv_color_hex(EDU_COL_CARD_BORDER), 0);
    lv_obj_set_style_border_width(card, 1, 0);
    lv_obj_set_style_radius(card, 14, 0);
    lv_obj_set_style_pad_all(card, 10, 0);
    lv_obj_remove_flag(card, LV_OBJ_FLAG_SCROLLABLE);
    return card;
}

lv_obj_t *edu_ui_make_btn(lv_obj_t *parent, const char *text, uint32_t bg_hex,
                          int32_t x, int32_t y, int32_t w, int32_t h,
                          lv_event_cb_t cb, void *user_data, lv_obj_t **out_lbl)
{
    lv_obj_t *btn = lv_button_create(parent);
    lv_obj_set_pos(btn, x, y);
    lv_obj_set_size(btn, w, h);
    lv_obj_set_style_bg_color(btn, lv_color_hex(bg_hex), 0);
    lv_obj_set_style_bg_opa(btn, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(btn, 11, 0);
    lv_obj_set_style_shadow_width(btn, 0, 0);
    lv_obj_set_style_pad_all(btn, 2, 0);
    if (cb) {
        lv_obj_add_event_cb(btn, cb, LV_EVENT_CLICKED, user_data);
    }

    lv_obj_t *lbl = edu_ui_make_label(btn, text, EDU_COL_TEXT, &lv_font_montserrat_14);
    lv_obj_center(lbl);
    if (out_lbl) {
        *out_lbl = lbl;
    }
    return btn;
}

static void on_back_hub_clicked(lv_event_t *event)
{
    (void)event;
    edu_request_return_to_hub();
}

lv_obj_t *edu_ui_add_back_btn(lv_obj_t *parent)
{
    return edu_ui_make_btn(parent, "< HUB", 0x224360, 14, 14, 74, 34,
                           on_back_hub_clicked, NULL, NULL);
}
