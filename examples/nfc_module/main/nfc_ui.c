/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include "nfc_ui.h"

#include <stdio.h>
#include <string.h>

#include "bsp/display.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"

static const char *TAG = "nfc_ui";

enum {
    COLOR_BG = 0x0B1016,
    COLOR_SURFACE = 0x151D27,
    COLOR_SURFACE_SEL = 0x162E29,
    COLOR_SURFACE_ARM = 0x352512,
    COLOR_SURFACE_OK = 0x112822,
    COLOR_SURFACE_ERR = 0x32191C,
    COLOR_BORDER = 0x293442,
    COLOR_BORDER_SEL = 0x3D8D74,
    COLOR_BORDER_ARM = 0xE9B86D,
    COLOR_BORDER_ERR = 0xE86A78,
    COLOR_TEXT = 0xEFF5FA,
    COLOR_MUTED = 0x8E9EAF,
    COLOR_ACCENT = 0x68E4BC,
    COLOR_CYAN = 0x5CC8FF,
    COLOR_AMBER = 0xE9B86D,
    COLOR_RED = 0xF0717E,
    COLOR_PILL_OFFLINE = 0x322A20,
    COLOR_PILL_READ = 0x1A2936,
    COLOR_PILL_ARMED = 0x3A2914,
};

typedef struct {
    bool online;
    char hw_info[64];
    char uid_title[48];
    char cap_badge[24];
    char content_line[128];
    char status_line[96];
    nfc_result_level_t result_level;
    nfc_preset_t preset;
    bool armed;
    uint32_t arm_gen;
    bool dirty;
} writer_state_t;

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static writer_state_t s_state = {
    .hw_info = "Initializing NFC transceiver on subboard I2C...",
    .uid_title = "NFC CARD READER",
    .cap_badge = "14443 A/B",
    .content_line = "Tap any ISO 14443-A/B / FeliCa card to read",
    .status_line = "Default: read all cards  |  Tap WRITE below for Type 2 tags",
    .result_level = NFC_RESULT_NEUTRAL,
    .preset = NFC_PRESET_URL_1,
};

static nfc_preset_info_t s_presets[NFC_PRESET_COUNT];

/* LVGL widgets (LVGL task only) */
static lv_obj_t *s_status_pill;
static lv_obj_t *s_status_dot;
static lv_obj_t *s_status_label;
static lv_obj_t *s_hw_subtitle;

static lv_obj_t *s_tag_card;
static lv_obj_t *s_tag_uid;
static lv_obj_t *s_tag_cap_pill;
static lv_obj_t *s_tag_cap_label;
static lv_obj_t *s_tag_content;
static lv_obj_t *s_tag_status;

static lv_obj_t *s_preset_btns[NFC_PRESET_COUNT];
static lv_obj_t *s_preset_badges[NFC_PRESET_COUNT];
static lv_obj_t *s_preset_dots[NFC_PRESET_COUNT];

static lv_obj_t *s_arm_btn;
static lv_obj_t *s_arm_icon;
static lv_obj_t *s_arm_label;
static lv_obj_t *s_arm_hint;
static lv_style_transition_dsc_t s_transition;

static lv_obj_t *create_surface(lv_obj_t *parent, int x, int y, int w, int h,
                                uint32_t bg_color, int radius)
{
    lv_obj_t *obj = lv_obj_create(parent);
    lv_obj_remove_style_all(obj);
    lv_obj_remove_flag(obj, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_pos(obj, x, y);
    lv_obj_set_size(obj, w, h);
    lv_obj_set_style_bg_opa(obj, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(obj, lv_color_hex(bg_color), 0);
    lv_obj_set_style_radius(obj, radius, 0);
    return obj;
}

static lv_obj_t *create_label(lv_obj_t *parent, const char *text, int x, int y, int w,
                              const lv_font_t *font, uint32_t color, lv_text_align_t align)
{
    lv_obj_t *obj = lv_label_create(parent);
    lv_label_set_text(obj, text);
    lv_obj_set_pos(obj, x, y);
    if (w > 0) {
        lv_obj_set_width(obj, w);
    }
    lv_obj_set_style_text_font(obj, font, 0);
    lv_obj_set_style_text_color(obj, lv_color_hex(color), 0);
    lv_obj_set_style_text_align(obj, align, 0);
    lv_obj_remove_flag(obj, LV_OBJ_FLAG_CLICKABLE);
    return obj;
}

static lv_obj_t *create_button(lv_obj_t *parent, int x, int y, int w, int h, int radius,
                               lv_event_cb_t cb, void *user_data)
{
    lv_obj_t *obj = lv_button_create(parent);
    lv_obj_remove_style_all(obj);
    lv_obj_remove_flag(obj, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_pos(obj, x, y);
    lv_obj_set_size(obj, w, h);
    lv_obj_set_style_radius(obj, radius, 0);
    lv_obj_set_style_bg_opa(obj, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(obj, lv_color_hex(COLOR_SURFACE), 0);
    lv_obj_set_style_border_width(obj, 1, 0);
    lv_obj_set_style_border_color(obj, lv_color_hex(COLOR_BORDER), 0);
    lv_obj_set_style_transition(obj, &s_transition, 0);
    lv_obj_set_style_transform_pivot_x(obj, w / 2, 0);
    lv_obj_set_style_transform_pivot_y(obj, h / 2, 0);
    lv_obj_set_style_transform_scale(obj, 248, LV_STATE_PRESSED);
    lv_obj_set_style_opa(obj, LV_OPA_50, LV_STATE_DISABLED);
    lv_obj_add_event_cb(obj, cb, LV_EVENT_CLICKED, user_data);
    return obj;
}

static void render_ui(const writer_state_t *st)
{
    lv_label_set_text(s_hw_subtitle, st->hw_info);

    /* Top status pill */
    if (!st->online) {
        lv_obj_set_style_bg_color(s_status_pill, lv_color_hex(COLOR_PILL_OFFLINE), 0);
        lv_obj_set_style_bg_color(s_status_dot, lv_color_hex(COLOR_AMBER), 0);
        lv_label_set_text(s_status_label, "OFFLINE");
        lv_obj_set_style_text_color(s_status_label, lv_color_hex(COLOR_AMBER), 0);
    } else if (st->armed) {
        lv_obj_set_style_bg_color(s_status_pill, lv_color_hex(COLOR_PILL_ARMED), 0);
        lv_obj_set_style_bg_color(s_status_dot, lv_color_hex(COLOR_AMBER), 0);
        lv_label_set_text(s_status_label, "ARMED");
        lv_obj_set_style_text_color(s_status_label, lv_color_hex(COLOR_AMBER), 0);
    } else {
        lv_obj_set_style_bg_color(s_status_pill, lv_color_hex(COLOR_PILL_READ), 0);
        lv_obj_set_style_bg_color(s_status_dot, lv_color_hex(COLOR_CYAN), 0);
        lv_label_set_text(s_status_label, "READ");
        lv_obj_set_style_text_color(s_status_label, lv_color_hex(COLOR_CYAN), 0);
    }

    /* Tag inspector / result card */
    uint32_t card_bg = COLOR_SURFACE;
    uint32_t card_border = COLOR_BORDER;
    uint32_t status_color = COLOR_MUTED;
    if (st->armed && st->online) {
        card_bg = COLOR_SURFACE_ARM;
        card_border = COLOR_BORDER_ARM;
        status_color = COLOR_AMBER;
    } else if (st->result_level == NFC_RESULT_SUCCESS) {
        card_bg = COLOR_SURFACE_OK;
        card_border = COLOR_BORDER_SEL;
        status_color = COLOR_ACCENT;
    } else if (st->result_level == NFC_RESULT_ERROR) {
        card_bg = COLOR_SURFACE_ERR;
        card_border = COLOR_BORDER_ERR;
        status_color = COLOR_RED;
    } else if (st->result_level == NFC_RESULT_INFO) {
        status_color = COLOR_CYAN;
    }

    lv_obj_set_style_bg_color(s_tag_card, lv_color_hex(card_bg), 0);
    lv_obj_set_style_border_color(s_tag_card, lv_color_hex(card_border), 0);
    lv_label_set_text(s_tag_uid, st->uid_title);
    lv_label_set_text(s_tag_cap_label, st->cap_badge);
    lv_label_set_text(s_tag_content, st->content_line);
    lv_label_set_text(s_tag_status, st->status_line);
    lv_obj_set_style_text_color(s_tag_status, lv_color_hex(status_color), 0);

    /* Preset selection cards */
    for (int i = 0; i < NFC_PRESET_COUNT; ++i) {
        const bool selected = (st->preset == (nfc_preset_t)i);
        lv_obj_set_style_bg_color(s_preset_btns[i],
                                  lv_color_hex(selected ? COLOR_SURFACE_SEL : COLOR_SURFACE), 0);
        lv_obj_set_style_border_color(s_preset_btns[i],
                                      lv_color_hex(selected ? COLOR_BORDER_SEL : COLOR_BORDER), 0);
        lv_obj_set_style_text_color(s_preset_badges[i],
                                    lv_color_hex(selected ? COLOR_ACCENT : COLOR_MUTED), 0);
        lv_obj_set_style_bg_color(s_preset_dots[i],
                                  lv_color_hex(selected ? COLOR_ACCENT : COLOR_BORDER), 0);
    }

    /* Arm / Write button */
    lv_obj_set_state(s_arm_btn, LV_STATE_DISABLED, !st->online);
    if (!st->online) {
        lv_obj_set_style_bg_color(s_arm_btn, lv_color_hex(0x202B37), 0);
        lv_obj_set_style_border_color(s_arm_btn, lv_color_hex(COLOR_BORDER), 0);
        lv_label_set_text(s_arm_icon, LV_SYMBOL_WARNING);
        lv_obj_set_style_text_color(s_arm_icon, lv_color_hex(COLOR_AMBER), 0);
        lv_label_set_text(s_arm_label, "WAITING FOR NFC CHIP");
        lv_label_set_text(s_arm_hint, "OFFLINE");
        lv_obj_set_style_text_color(s_arm_hint, lv_color_hex(COLOR_AMBER), 0);
    } else if (st->armed) {
        lv_obj_set_style_bg_color(s_arm_btn, lv_color_hex(0x3D2A13), 0);
        lv_obj_set_style_border_color(s_arm_btn, lv_color_hex(COLOR_AMBER), 0);
        lv_label_set_text(s_arm_icon, LV_SYMBOL_CLOSE);
        lv_obj_set_style_text_color(s_arm_icon, lv_color_hex(COLOR_AMBER), 0);
        lv_label_set_text(s_arm_label, "TAP TYPE 2 TAG NOW");
        lv_label_set_text(s_arm_hint, "CANCEL");
        lv_obj_set_style_text_color(s_arm_hint, lv_color_hex(COLOR_AMBER), 0);
    } else {
        lv_obj_set_style_bg_color(s_arm_btn, lv_color_hex(0x16342C), 0);
        lv_obj_set_style_border_color(s_arm_btn, lv_color_hex(COLOR_BORDER_SEL), 0);
        lv_label_set_text(s_arm_icon, LV_SYMBOL_UPLOAD);
        lv_obj_set_style_text_color(s_arm_icon, lv_color_hex(COLOR_ACCENT), 0);
        lv_label_set_text_fmt(s_arm_label, "WRITE: %s", s_presets[st->preset].title);
        lv_label_set_text(s_arm_hint, "ARM");
        lv_obj_set_style_text_color(s_arm_hint, lv_color_hex(COLOR_ACCENT), 0);
    }
}

static void preset_clicked_cb(lv_event_t *event)
{
    const nfc_preset_t preset = (nfc_preset_t)(intptr_t)lv_event_get_user_data(event);
    writer_state_t snap;

    portENTER_CRITICAL(&s_lock);
    s_state.preset = preset;
    if (s_state.armed) {
        ++s_state.arm_gen;
        snprintf(s_state.status_line, sizeof(s_state.status_line),
                 "Armed [%s] - tap a Type 2 tag to write", s_presets[preset].title);
    }
    s_state.dirty = false;
    snap = s_state;
    portEXIT_CRITICAL(&s_lock);

    render_ui(&snap);
}

static void arm_clicked_cb(lv_event_t *event)
{
    (void)event;
    writer_state_t snap;

    portENTER_CRITICAL(&s_lock);
    if (s_state.online) {
        s_state.armed = !s_state.armed;
        if (s_state.armed) {
            ++s_state.arm_gen;
            snprintf(s_state.status_line, sizeof(s_state.status_line),
                     "Armed [%s] - tap a Type 2 tag to write", s_presets[s_state.preset].title);
        } else {
            snprintf(s_state.status_line, sizeof(s_state.status_line),
                     "Write cancelled - back to safe read-only mode");
            s_state.result_level = NFC_RESULT_NEUTRAL;
        }
    }
    s_state.dirty = false;
    snap = s_state;
    portEXIT_CRITICAL(&s_lock);

    render_ui(&snap);
}

static void refresh_timer_cb(lv_timer_t *timer)
{
    (void)timer;
    writer_state_t snap;
    bool dirty = false;

    portENTER_CRITICAL(&s_lock);
    dirty = s_state.dirty;
    if (dirty) {
        snap = s_state;
        s_state.dirty = false;
    }
    portEXIT_CRITICAL(&s_lock);

    if (dirty) {
        render_ui(&snap);
    }
}

esp_err_t nfc_ui_init(const nfc_preset_info_t presets[NFC_PRESET_COUNT])
{
    ESP_RETURN_ON_FALSE(presets, ESP_ERR_INVALID_ARG, TAG, "presets are null");
    memcpy(s_presets, presets, sizeof(s_presets));

    ESP_RETURN_ON_FALSE(bsp_display_start(), ESP_FAIL, TAG, "display start failed");
    ESP_RETURN_ON_ERROR(bsp_display_brightness_set(85), TAG, "set brightness failed");
    ESP_RETURN_ON_FALSE(bsp_display_lock(-1), ESP_ERR_TIMEOUT, TAG, "display lock failed");

    lv_obj_t *screen = lv_screen_active();
    lv_obj_set_style_bg_color(screen, lv_color_hex(COLOR_BG), 0);
    lv_obj_set_style_bg_opa(screen, LV_OPA_COVER, 0);
    lv_obj_set_style_pad_all(screen, 0, 0);
    lv_obj_remove_flag(screen, LV_OBJ_FLAG_SCROLLABLE);

    static const lv_style_prop_t props[] = {
        LV_STYLE_BG_COLOR, LV_STYLE_BORDER_COLOR,
        LV_STYLE_TRANSFORM_SCALE_X, LV_STYLE_TRANSFORM_SCALE_Y, LV_STYLE_PROP_INV,
    };
    lv_style_transition_dsc_init(&s_transition, props, lv_anim_path_ease_out, 120, 0, NULL);

    /* Header */
    create_surface(screen, 24, 18, 4, 12, COLOR_ACCENT, 2);
    lv_obj_t *brand = create_label(screen, "ESP-MOSAICO", 36, 16, 200,
                                   &lv_font_montserrat_14, COLOR_MUTED, LV_TEXT_ALIGN_LEFT);
    lv_obj_set_style_text_letter_space(brand, 2, 0);
    create_label(screen, "NFC Module", 24, 34, 280,
                 &lv_font_montserrat_28, COLOR_TEXT, LV_TEXT_ALIGN_LEFT);

    s_status_pill = create_surface(screen, 346, 32, 110, 30, COLOR_PILL_OFFLINE, LV_RADIUS_CIRCLE);
    s_status_dot = create_surface(s_status_pill, 12, 11, 8, 8, COLOR_AMBER, LV_RADIUS_CIRCLE);
    s_status_label = create_label(s_status_pill, "OFFLINE", 26, 7, 78,
                                  &lv_font_montserrat_14, COLOR_AMBER, LV_TEXT_ALIGN_LEFT);

    s_hw_subtitle = create_label(screen, s_state.hw_info, 24, 70, 432,
                                 &lv_font_montserrat_14, COLOR_MUTED, LV_TEXT_ALIGN_LEFT);
    lv_label_set_long_mode(s_hw_subtitle, LV_LABEL_LONG_CLIP);

    /* Live tag inspector / write result card */
    s_tag_card = create_surface(screen, 24, 96, 432, 114, COLOR_SURFACE, 16);
    lv_obj_set_style_border_width(s_tag_card, 1, 0);
    lv_obj_set_style_border_color(s_tag_card, lv_color_hex(COLOR_BORDER), 0);

    s_tag_uid = create_label(s_tag_card, s_state.uid_title, 16, 12, 300,
                             &lv_font_montserrat_12, COLOR_MUTED, LV_TEXT_ALIGN_LEFT);
    lv_obj_set_style_text_letter_space(s_tag_uid, 1, 0);
    lv_label_set_long_mode(s_tag_uid, LV_LABEL_LONG_CLIP);

    s_tag_cap_pill = create_surface(s_tag_card, 328, 9, 88, 22, 0x202D3B, LV_RADIUS_CIRCLE);
    s_tag_cap_label = create_label(s_tag_cap_pill, s_state.cap_badge, 0, 4, 88,
                                   &lv_font_montserrat_12, COLOR_CYAN, LV_TEXT_ALIGN_CENTER);

    s_tag_content = create_label(s_tag_card, s_state.content_line, 16, 38, 400,
                                 &lv_font_montserrat_16, COLOR_TEXT, LV_TEXT_ALIGN_LEFT);
    lv_label_set_long_mode(s_tag_content, LV_LABEL_LONG_DOT);

    s_tag_status = create_label(s_tag_card, s_state.status_line, 16, 76, 400,
                                &lv_font_montserrat_12, COLOR_MUTED, LV_TEXT_ALIGN_LEFT);
    lv_label_set_long_mode(s_tag_status, LV_LABEL_LONG_DOT);

    /* 2x2 Preset payload selector */
    for (int i = 0; i < NFC_PRESET_COUNT; ++i) {
        const int x = 24 + (i % 2) * 222;
        const int y = 222 + (i / 2) * 86;
        lv_obj_t *btn = create_button(screen, x, y, 210, 74, 14, preset_clicked_cb, (void *)(intptr_t)i);
        s_preset_btns[i] = btn;

        s_preset_badges[i] = create_label(btn, s_presets[i].badge, 14, 10, 140,
                                          &lv_font_montserrat_12, COLOR_MUTED, LV_TEXT_ALIGN_LEFT);
        lv_obj_set_style_text_letter_space(s_preset_badges[i], 1, 0);
        s_preset_dots[i] = create_surface(btn, 186, 12, 10, 10, COLOR_BORDER, LV_RADIUS_CIRCLE);

        lv_obj_t *title = create_label(btn, s_presets[i].title, 14, 28, 182,
                                       &lv_font_montserrat_16, COLOR_TEXT, LV_TEXT_ALIGN_LEFT);
        lv_label_set_long_mode(title, LV_LABEL_LONG_DOT);

        lv_obj_t *sub = create_label(btn, s_presets[i].subtitle, 14, 50, 182,
                                     &lv_font_montserrat_12, COLOR_MUTED, LV_TEXT_ALIGN_LEFT);
        lv_label_set_long_mode(sub, LV_LABEL_LONG_DOT);
    }

    /* Bottom arm/write action button */
    s_arm_btn = create_button(screen, 24, 402, 432, 58, 16, arm_clicked_cb, NULL);
    s_arm_icon = create_label(s_arm_btn, LV_SYMBOL_UPLOAD, 18, 18, 24,
                              &lv_font_montserrat_16, COLOR_ACCENT, LV_TEXT_ALIGN_LEFT);
    s_arm_label = create_label(s_arm_btn, "WRITE", 48, 18, 290,
                               &lv_font_montserrat_16, COLOR_TEXT, LV_TEXT_ALIGN_LEFT);
    lv_label_set_long_mode(s_arm_label, LV_LABEL_LONG_DOT);
    s_arm_hint = create_label(s_arm_btn, "ARM", 342, 20, 74,
                              &lv_font_montserrat_14, COLOR_ACCENT, LV_TEXT_ALIGN_RIGHT);

    writer_state_t initial;
    portENTER_CRITICAL(&s_lock);
    initial = s_state;
    s_state.dirty = false;
    portEXIT_CRITICAL(&s_lock);
    render_ui(&initial);

    if (!lv_timer_create(refresh_timer_cb, 50, NULL)) {
        bsp_display_unlock();
        return ESP_ERR_NO_MEM;
    }

    bsp_display_unlock();
    ESP_LOGI(TAG, "NFC Module UI ready (480x480)");
    return ESP_OK;
}

void nfc_ui_set_offline(const char *reason)
{
    portENTER_CRITICAL(&s_lock);
    s_state.online = false;
    s_state.armed = false;
    snprintf(s_state.hw_info, sizeof(s_state.hw_info), "%s",
             reason ? reason : "NFC chip not detected on subboard I2C");
    s_state.dirty = true;
    portEXIT_CRITICAL(&s_lock);
}

void nfc_ui_set_ready(const char *chip_name, uint8_t i2c_addr, uint8_t version, uint32_t clock_hz)
{
    portENTER_CRITICAL(&s_lock);
    s_state.online = true;
    snprintf(s_state.hw_info, sizeof(s_state.hw_info),
             "%s  |  I2C 0x%02X @ %lu kHz  |  VER 0x%02X",
             chip_name ? chip_name : "NFC",
             i2c_addr, (unsigned long)(clock_hz / 1000U), version);
    s_state.dirty = true;
    portEXIT_CRITICAL(&s_lock);
}

void nfc_ui_set_tag_result(const char *uid_title,
                                  const char *cap_badge,
                                  const char *content_line,
                                  const char *status_line,
                                  nfc_result_level_t level)
{
    portENTER_CRITICAL(&s_lock);
    if (uid_title) {
        snprintf(s_state.uid_title, sizeof(s_state.uid_title), "%s", uid_title);
    }
    if (cap_badge) {
        snprintf(s_state.cap_badge, sizeof(s_state.cap_badge), "%s", cap_badge);
    }
    if (content_line) {
        snprintf(s_state.content_line, sizeof(s_state.content_line), "%s", content_line);
    }
    if (status_line) {
        snprintf(s_state.status_line, sizeof(s_state.status_line), "%s", status_line);
    }
    s_state.result_level = level;
    s_state.dirty = true;
    portEXIT_CRITICAL(&s_lock);
}

void nfc_ui_get_command(nfc_preset_t *out_preset,
                               bool *out_armed,
                               uint32_t *out_arm_gen)
{
    portENTER_CRITICAL(&s_lock);
    if (out_preset) {
        *out_preset = s_state.preset;
    }
    if (out_armed) {
        *out_armed = s_state.armed;
    }
    if (out_arm_gen) {
        *out_arm_gen = s_state.arm_gen;
    }
    portEXIT_CRITICAL(&s_lock);
}

void nfc_ui_disarm(void)
{
    portENTER_CRITICAL(&s_lock);
    if (s_state.armed) {
        s_state.armed = false;
        s_state.dirty = true;
    }
    portEXIT_CRITICAL(&s_lock);
}
