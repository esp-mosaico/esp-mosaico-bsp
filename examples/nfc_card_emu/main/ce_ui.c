/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include "ce_ui.h"

#include <stdio.h>
#include <string.h>

#include "bsp/display.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"

static const char *TAG = "ce_ui";

enum {
    COLOR_BG = 0x0B1016,
    COLOR_SURFACE = 0x151D27,
    COLOR_SURFACE_DROPDOWN = 0x1A2533,
    COLOR_SURFACE_LIST = 0x141E2B,
    COLOR_SURFACE_OK = 0x102A22,
    COLOR_SURFACE_RF = 0x13273A,
    COLOR_SURFACE_ERR = 0x33191D,
    COLOR_BORDER = 0x2B3848,
    COLOR_BORDER_OK = 0x52E0A8,
    COLOR_BORDER_ERR = 0xF0717E,
    COLOR_TEXT = 0xEFF5FA,
    COLOR_MUTED = 0x8E9EAF,
    COLOR_ACCENT = 0x68E4BC,
    COLOR_CYAN = 0x5CC8FF,
    COLOR_AMBER = 0xE9B86D,
    COLOR_RED = 0xF0717E,
    COLOR_PILL_OFFLINE = 0x322620,
    COLOR_PILL_PAUSED = 0x2A2D36,
    COLOR_PILL_READY = 0x152B26,
    COLOR_PILL_RF = 0x183047,
};

typedef struct {
    bool online;
    char hw_subtitle[72];
    ce_visual_state_t visual_state;
    char activity_line[96];
    uint32_t tap_count;
    size_t selected_index;
    bool enabled;
    uint32_t change_gen;
    bool dirty;
} ce_ui_state_t;

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static ce_site_view_t s_sites[CE_MAX_SITES];
static size_t s_site_count;

static ce_ui_state_t s_state = {
    .hw_subtitle = "Probing FSV9512 on subboard I2C...",
    .visual_state = CE_STATE_OFFLINE,
    .activity_line = "Initializing FSV9512 Card Emulation...",
    .selected_index = 0,
    .enabled = true,
    .change_gen = 1,
    .dirty = true,
};

/* LVGL widgets (LVGL task only) */
static lv_obj_t *s_status_pill;
static lv_obj_t *s_status_dot;
static lv_obj_t *s_status_label;
static lv_obj_t *s_hw_subtitle;

static lv_obj_t *s_card_box;
static lv_obj_t *s_card_site_name;
static lv_obj_t *s_card_proto_pill;
static lv_obj_t *s_card_proto_label;
static lv_obj_t *s_card_url;
static lv_obj_t *s_card_params;
static lv_obj_t *s_card_taps;
static lv_obj_t *s_card_activity;

static lv_obj_t *s_site_dropdown;
static lv_obj_t *s_toggle_btn;
static lv_obj_t *s_toggle_label;

static void on_dropdown_changed(lv_event_t *e)
{
    lv_obj_t *dd = lv_event_get_target(e);
    const uint32_t idx = lv_dropdown_get_selected(dd);
    if (idx >= s_site_count) {
        return;
    }

    portENTER_CRITICAL(&s_lock);
    if (s_state.selected_index != (size_t)idx) {
        s_state.selected_index = (size_t)idx;
        ++s_state.change_gen;
        s_state.dirty = true;
    }
    portEXIT_CRITICAL(&s_lock);
}

static void on_dropdown_opened(lv_event_t *e)
{
    lv_obj_t *dd = lv_event_get_target(e);
    lv_obj_t *list = lv_dropdown_get_list(dd);
    if (!list) {
        return;
    }
    lv_obj_set_style_bg_color(list, lv_color_hex(COLOR_SURFACE_LIST), 0);
    lv_obj_set_style_bg_opa(list, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(list, lv_color_hex(COLOR_CYAN), 0);
    lv_obj_set_style_border_width(list, 2, 0);
    lv_obj_set_style_radius(list, 14, 0);
    lv_obj_set_style_text_color(list, lv_color_hex(COLOR_TEXT), 0);
    lv_obj_set_style_text_font(list, &lv_font_montserrat_16, 0);
    lv_obj_set_style_max_height(list, 250, 0);
    lv_obj_set_style_pad_ver(list, 8, 0);
    lv_obj_set_style_bg_color(list, lv_color_hex(0x1D3B4F), LV_PART_SELECTED | LV_STATE_CHECKED);
    lv_obj_set_style_text_color(list, lv_color_hex(COLOR_ACCENT), LV_PART_SELECTED | LV_STATE_CHECKED);
}

static void on_toggle_clicked(lv_event_t *e)
{
    (void)e;
    portENTER_CRITICAL(&s_lock);
    s_state.enabled = !s_state.enabled;
    ++s_state.change_gen;
    s_state.dirty = true;
    portEXIT_CRITICAL(&s_lock);
}

static void ui_refresh_timer_cb(lv_timer_t *timer)
{
    (void)timer;
    ce_ui_state_t snap;
    bool need_update = false;

    portENTER_CRITICAL(&s_lock);
    if (s_state.dirty) {
        snap = s_state;
        s_state.dirty = false;
        need_update = true;
    }
    portEXIT_CRITICAL(&s_lock);

    if (!need_update || s_site_count == 0) {
        return;
    }

    const size_t idx = (snap.selected_index < s_site_count) ? snap.selected_index : 0;
    const ce_site_view_t *site = &s_sites[idx];
    const uint32_t accent = site->accent_rgb ? site->accent_rgb : COLOR_CYAN;

    /* Top status pill */
    uint32_t pill_bg = COLOR_PILL_OFFLINE;
    uint32_t dot_col = COLOR_AMBER;
    const char *pill_text = "OFFLINE";
    if (!snap.online) {
        pill_bg = COLOR_PILL_OFFLINE;
        dot_col = COLOR_RED;
        pill_text = "OFFLINE";
    } else if (!snap.enabled || snap.visual_state == CE_STATE_PAUSED) {
        pill_bg = COLOR_PILL_PAUSED;
        dot_col = COLOR_MUTED;
        pill_text = "PAUSED";
    } else if (snap.visual_state == CE_STATE_ACTIVE_SESSION) {
        pill_bg = COLOR_PILL_RF;
        dot_col = COLOR_ACCENT;
        pill_text = "READING";
    } else if (snap.visual_state == CE_STATE_RF_FIELD) {
        pill_bg = COLOR_PILL_RF;
        dot_col = COLOR_CYAN;
        pill_text = "RF FIELD";
    } else if (snap.visual_state == CE_STATE_SERVED_OK) {
        pill_bg = COLOR_SURFACE_OK;
        dot_col = COLOR_ACCENT;
        pill_text = "SERVED";
    } else if (snap.visual_state == CE_STATE_ERROR) {
        pill_bg = COLOR_SURFACE_ERR;
        dot_col = COLOR_RED;
        pill_text = "RF ERR";
    } else {
        pill_bg = COLOR_PILL_READY;
        dot_col = COLOR_ACCENT;
        pill_text = "READY";
    }

    lv_obj_set_style_bg_color(s_status_pill, lv_color_hex(pill_bg), 0);
    lv_obj_set_style_bg_color(s_status_dot, lv_color_hex(dot_col), 0);
    lv_label_set_text(s_status_label, pill_text);
    lv_label_set_text(s_hw_subtitle, snap.hw_subtitle);

    /* Virtual card showcase box */
    uint32_t card_bg = COLOR_SURFACE;
    uint32_t card_border = accent;
    uint32_t act_color = COLOR_MUTED;
    if (!snap.online || snap.visual_state == CE_STATE_ERROR) {
        card_bg = COLOR_SURFACE_ERR;
        card_border = COLOR_BORDER_ERR;
        act_color = COLOR_RED;
    } else if (!snap.enabled || snap.visual_state == CE_STATE_PAUSED) {
        card_bg = COLOR_SURFACE;
        card_border = COLOR_BORDER;
        act_color = COLOR_MUTED;
    } else if (snap.visual_state == CE_STATE_SERVED_OK) {
        card_bg = COLOR_SURFACE_OK;
        card_border = COLOR_BORDER_OK;
        act_color = COLOR_ACCENT;
    } else if (snap.visual_state == CE_STATE_RF_FIELD || snap.visual_state == CE_STATE_ACTIVE_SESSION) {
        card_bg = COLOR_SURFACE;
        card_border = accent;
        act_color = COLOR_CYAN;
    } else {
        card_bg = COLOR_SURFACE;
        act_color = COLOR_TEXT;
    }

    lv_obj_set_style_bg_color(s_card_box, lv_color_hex(card_bg), 0);
    lv_obj_set_style_border_color(s_card_box, lv_color_hex(card_border), 0);
    lv_label_set_text(s_card_site_name, site->name);
    lv_label_set_text(s_card_proto_label, site->badge ? site->badge : "TYPE 4A");
    lv_obj_set_style_text_color(s_card_proto_label, lv_color_hex(accent), 0);
    lv_label_set_text(s_card_url, site->detail ? site->detail : "");
    lv_obj_set_style_text_color(s_card_url, lv_color_hex(accent), 0);

    char params_buf[64];
    snprintf(params_buf, sizeof(params_buf), "UID %s  |  SAK 20  |  %s",
             site->uid_str, site->ndef_label ? site->ndef_label : "NDEF");
    lv_label_set_text(s_card_params, params_buf);

    char taps_buf[24];
    snprintf(taps_buf, sizeof(taps_buf), "TAPS %lu", (unsigned long)snap.tap_count);
    lv_label_set_text(s_card_taps, taps_buf);

    lv_label_set_text(s_card_activity, snap.activity_line);
    lv_obj_set_style_text_color(s_card_activity, lv_color_hex(act_color), 0);

    /* Keep dropdown border highlighted with active site's accent */
    lv_obj_set_style_border_color(s_site_dropdown, lv_color_hex(accent), 0);

    /* Bottom enable/pause button */
    if (!snap.online) {
        lv_obj_set_style_bg_color(s_toggle_btn, lv_color_hex(0x252B33), 0);
        lv_obj_set_style_border_color(s_toggle_btn, lv_color_hex(COLOR_BORDER), 0);
        lv_obj_set_style_text_color(s_toggle_label, lv_color_hex(COLOR_MUTED), 0);
        lv_label_set_text(s_toggle_label, "FSV9512 OFFLINE");
    } else if (snap.enabled) {
        lv_obj_set_style_bg_color(s_toggle_btn, lv_color_hex(0x164E3D), 0);
        lv_obj_set_style_border_color(s_toggle_btn, lv_color_hex(COLOR_ACCENT), 0);
        lv_obj_set_style_text_color(s_toggle_label, lv_color_hex(COLOR_TEXT), 0);
        lv_label_set_text(s_toggle_label, "EMULATING  |  TAP TO PAUSE");
    } else {
        lv_obj_set_style_bg_color(s_toggle_btn, lv_color_hex(0x28323F), 0);
        lv_obj_set_style_border_color(s_toggle_btn, lv_color_hex(COLOR_AMBER), 0);
        lv_obj_set_style_text_color(s_toggle_label, lv_color_hex(COLOR_AMBER), 0);
        lv_label_set_text(s_toggle_label, "PAUSED  |  TAP TO RESUME");
    }
}

static void build_screen(void)
{
    lv_obj_t *scr = lv_scr_act();
    lv_obj_set_style_bg_color(scr, lv_color_hex(COLOR_BG), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);
    lv_obj_clear_flag(scr, LV_OBJ_FLAG_SCROLLABLE);

    /* Header title */
    lv_obj_t *title = lv_label_create(scr);
    lv_label_set_text(title, "NFC SMART CARD");
    lv_obj_set_style_text_font(title, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(title, lv_color_hex(COLOR_TEXT), 0);
    lv_obj_set_pos(title, 20, 14);

    /* Status pill (top right) */
    s_status_pill = lv_obj_create(scr);
    lv_obj_set_size(s_status_pill, 128, 30);
    lv_obj_set_pos(s_status_pill, 332, 12);
    lv_obj_set_style_radius(s_status_pill, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_border_width(s_status_pill, 0, 0);
    lv_obj_set_style_pad_all(s_status_pill, 0, 0);
    lv_obj_clear_flag(s_status_pill, LV_OBJ_FLAG_SCROLLABLE);

    s_status_dot = lv_obj_create(s_status_pill);
    lv_obj_set_size(s_status_dot, 8, 8);
    lv_obj_set_style_radius(s_status_dot, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_border_width(s_status_dot, 0, 0);
    lv_obj_align(s_status_dot, LV_ALIGN_LEFT_MID, 12, 0);

    s_status_label = lv_label_create(s_status_pill);
    lv_obj_set_style_text_font(s_status_label, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(s_status_label, lv_color_hex(COLOR_TEXT), 0);
    lv_obj_align(s_status_label, LV_ALIGN_LEFT_MID, 26, 0);

    /* Hardware subtitle */
    s_hw_subtitle = lv_label_create(scr);
    lv_obj_set_width(s_hw_subtitle, 440);
    lv_label_set_long_mode(s_hw_subtitle, LV_LABEL_LONG_DOT);
    lv_obj_set_style_text_font(s_hw_subtitle, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(s_hw_subtitle, lv_color_hex(COLOR_MUTED), 0);
    lv_obj_set_pos(s_hw_subtitle, 20, 46);

    /* Virtual NFC Card showcase (y = 70 .. 266) */
    s_card_box = lv_obj_create(scr);
    lv_obj_set_size(s_card_box, 440, 196);
    lv_obj_set_pos(s_card_box, 20, 70);
    lv_obj_set_style_radius(s_card_box, 18, 0);
    lv_obj_set_style_border_width(s_card_box, 2, 0);
    lv_obj_set_style_pad_all(s_card_box, 0, 0);
    lv_obj_clear_flag(s_card_box, LV_OBJ_FLAG_SCROLLABLE);

    s_card_site_name = lv_label_create(s_card_box);
    lv_obj_set_width(s_card_site_name, 290);
    lv_label_set_long_mode(s_card_site_name, LV_LABEL_LONG_DOT);
    lv_obj_set_style_text_font(s_card_site_name, &lv_font_montserrat_28, 0);
    lv_obj_set_style_text_color(s_card_site_name, lv_color_hex(COLOR_TEXT), 0);
    lv_obj_set_pos(s_card_site_name, 18, 16);

    s_card_proto_pill = lv_obj_create(s_card_box);
    lv_obj_set_size(s_card_proto_pill, 102, 26);
    lv_obj_set_pos(s_card_proto_pill, 320, 18);
    lv_obj_set_style_radius(s_card_proto_pill, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(s_card_proto_pill, lv_color_hex(0x0D141C), 0);
    lv_obj_set_style_border_width(s_card_proto_pill, 1, 0);
    lv_obj_set_style_border_color(s_card_proto_pill, lv_color_hex(COLOR_BORDER), 0);
    lv_obj_set_style_pad_all(s_card_proto_pill, 0, 0);
    lv_obj_clear_flag(s_card_proto_pill, LV_OBJ_FLAG_SCROLLABLE);

    s_card_proto_label = lv_label_create(s_card_proto_pill);
    lv_label_set_text(s_card_proto_label, "TYPE 4A");
    lv_obj_set_style_text_font(s_card_proto_label, &lv_font_montserrat_12, 0);
    lv_obj_center(s_card_proto_label);

    s_card_url = lv_label_create(s_card_box);
    lv_obj_set_width(s_card_url, 404);
    lv_label_set_long_mode(s_card_url, LV_LABEL_LONG_DOT);
    lv_obj_set_style_text_font(s_card_url, &lv_font_montserrat_20, 0);
    lv_obj_set_pos(s_card_url, 18, 62);

    s_card_params = lv_label_create(s_card_box);
    lv_obj_set_width(s_card_params, 310);
    lv_obj_set_style_text_font(s_card_params, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(s_card_params, lv_color_hex(COLOR_MUTED), 0);
    lv_obj_set_pos(s_card_params, 18, 102);

    s_card_taps = lv_label_create(s_card_box);
    lv_obj_set_width(s_card_taps, 94);
    lv_obj_set_style_text_align(s_card_taps, LV_TEXT_ALIGN_RIGHT, 0);
    lv_obj_set_style_text_font(s_card_taps, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(s_card_taps, lv_color_hex(COLOR_AMBER), 0);
    lv_obj_set_pos(s_card_taps, 328, 102);

    /* Divider line inside virtual card */
    lv_obj_t *div = lv_obj_create(s_card_box);
    lv_obj_set_size(div, 404, 1);
    lv_obj_set_pos(div, 18, 128);
    lv_obj_set_style_bg_color(div, lv_color_hex(COLOR_BORDER), 0);
    lv_obj_set_style_border_width(div, 0, 0);
    lv_obj_set_style_pad_all(div, 0, 0);

    s_card_activity = lv_label_create(s_card_box);
    lv_obj_set_width(s_card_activity, 404);
    lv_label_set_long_mode(s_card_activity, LV_LABEL_LONG_WRAP);
    lv_obj_set_style_text_font(s_card_activity, &lv_font_montserrat_14, 0);
    lv_obj_set_pos(s_card_activity, 18, 140);

    /* Action dropdown selector section (y = 282 .. 384) */
    lv_obj_t *dd_lbl = lv_label_create(scr);
    lv_label_set_text(dd_lbl, "NFC ACTION  (TAP TO CHOOSE)");
    lv_obj_set_style_text_font(dd_lbl, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_color(dd_lbl, lv_color_hex(COLOR_MUTED), 0);
    lv_obj_set_pos(dd_lbl, 22, 286);

    char options_buf[768] = {0};
    size_t pos = 0;
    for (size_t i = 0; i < s_site_count; ++i) {
        int written = snprintf(options_buf + pos, sizeof(options_buf) - pos,
                               "%s%s", (i > 0) ? "\n" : "", s_sites[i].name);
        if (written > 0 && pos + (size_t)written < sizeof(options_buf)) {
            pos += (size_t)written;
        }
    }

    s_site_dropdown = lv_dropdown_create(scr);
    lv_dropdown_set_options(s_site_dropdown, options_buf);
    lv_dropdown_set_selected(s_site_dropdown, 0);
    /* Open upward so the full website list stays cleanly within the 480x480 screen. */
    lv_dropdown_set_dir(s_site_dropdown, LV_DIR_TOP);
    lv_dropdown_set_symbol(s_site_dropdown, LV_SYMBOL_UP);
    lv_obj_set_size(s_site_dropdown, 440, 62);
    lv_obj_set_pos(s_site_dropdown, 20, 310);
    lv_obj_set_style_radius(s_site_dropdown, 14, 0);
    lv_obj_set_style_bg_color(s_site_dropdown, lv_color_hex(COLOR_SURFACE_DROPDOWN), 0);
    lv_obj_set_style_border_width(s_site_dropdown, 2, 0);
    lv_obj_set_style_border_color(s_site_dropdown, lv_color_hex(COLOR_CYAN), 0);
    lv_obj_set_style_text_color(s_site_dropdown, lv_color_hex(COLOR_TEXT), 0);
    lv_obj_set_style_text_font(s_site_dropdown, &lv_font_montserrat_20, 0);
    lv_obj_set_style_pad_hor(s_site_dropdown, 18, 0);
    lv_obj_set_style_pad_ver(s_site_dropdown, 16, 0);
    lv_obj_add_event_cb(s_site_dropdown, on_dropdown_changed, LV_EVENT_VALUE_CHANGED, NULL);
    lv_obj_add_event_cb(s_site_dropdown, on_dropdown_opened, LV_EVENT_READY, NULL);

    /* Bottom enable/pause toggle button (y = 398 .. 458) */
    s_toggle_btn = lv_btn_create(scr);
    lv_obj_set_size(s_toggle_btn, 440, 60);
    lv_obj_set_pos(s_toggle_btn, 20, 398);
    lv_obj_set_style_radius(s_toggle_btn, 16, 0);
    lv_obj_set_style_border_width(s_toggle_btn, 2, 0);
    lv_obj_set_style_shadow_width(s_toggle_btn, 0, 0);
    lv_obj_add_event_cb(s_toggle_btn, on_toggle_clicked, LV_EVENT_CLICKED, NULL);

    s_toggle_label = lv_label_create(s_toggle_btn);
    lv_obj_set_style_text_font(s_toggle_label, &lv_font_montserrat_16, 0);
    lv_obj_center(s_toggle_label);

    ui_refresh_timer_cb(NULL);
    lv_timer_create(ui_refresh_timer_cb, 40, NULL);
}

esp_err_t ce_ui_init(const ce_site_view_t *sites, size_t site_count)
{
    ESP_RETURN_ON_FALSE(sites && site_count > 0 && site_count <= CE_MAX_SITES,
                        ESP_ERR_INVALID_ARG, TAG, "invalid site list");
    memcpy(s_sites, sites, site_count * sizeof(ce_site_view_t));
    s_site_count = site_count;

    lv_disp_t *disp = bsp_display_start();
    ESP_RETURN_ON_FALSE(disp != NULL, ESP_FAIL, TAG, "bsp_display_start failed");

    ESP_RETURN_ON_FALSE(bsp_display_lock(-1), ESP_ERR_TIMEOUT, TAG, "display lock failed");
    build_screen();
    bsp_display_unlock();
    ESP_LOGI(TAG, "NFC Web Card UI ready (480x480, %u websites)", (unsigned)site_count);
    return ESP_OK;
}

void ce_ui_set_hardware(bool online, const char *hw_subtitle)
{
    portENTER_CRITICAL(&s_lock);
    s_state.online = online;
    if (hw_subtitle) {
        snprintf(s_state.hw_subtitle, sizeof(s_state.hw_subtitle), "%s", hw_subtitle);
    }
    s_state.dirty = true;
    portEXIT_CRITICAL(&s_lock);
}

void ce_ui_update_status(ce_visual_state_t state,
                         const char *activity_line,
                         uint32_t tap_count)
{
    portENTER_CRITICAL(&s_lock);
    s_state.visual_state = state;
    if (activity_line) {
        snprintf(s_state.activity_line, sizeof(s_state.activity_line), "%s", activity_line);
    }
    s_state.tap_count = tap_count;
    s_state.dirty = true;
    portEXIT_CRITICAL(&s_lock);
}

void ce_ui_get_command(ce_ui_command_t *out_cmd)
{
    if (!out_cmd) {
        return;
    }
    portENTER_CRITICAL(&s_lock);
    out_cmd->selected_index = s_state.selected_index;
    out_cmd->enabled = s_state.enabled;
    out_cmd->change_gen = s_state.change_gen;
    portEXIT_CRITICAL(&s_lock);
}
