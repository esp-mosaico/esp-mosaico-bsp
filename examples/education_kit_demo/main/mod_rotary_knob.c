/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include "edu_kit_common.h"

#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "mosaico_module_rotary_knob.h"

#define MAX_RING_LEDS MOSAICO_ROTARY_KNOB_MAX_LED_COUNT

typedef enum {
    RING_POINTER = 0,
    RING_VOLUME,
    RING_HUE,
    RING_RAINBOW,
    RING_MODE_COUNT,
} ring_mode_t;

typedef struct {
    mosaico_module_mgr_slot_t slot;
    int32_t position;
    int32_t raw_edges;
    bool pressed;
    uint32_t clicks;
    uint8_t pass_flags;
    uint8_t led_count;
    ring_mode_t mode;
    uint32_t colors[MAX_RING_LEDS];
} knob_snapshot_t;

static mosaico_rotary_knob_handle_t s_handle;
static SemaphoreHandle_t s_lock;
static SemaphoreHandle_t s_done;
static volatile bool s_running;
static volatile bool s_req_zero;
static volatile bool s_req_slot;
static volatile bool s_req_led_count;
static volatile int s_req_mode = -1;
static knob_snapshot_t s_snap;
static bool s_led_frame_valid;

static lv_timer_t *s_ui_timer;
static lv_obj_t *s_slot_btn_lbl;
static lv_obj_t *s_nled_btn_lbl;
static lv_obj_t *s_pass_lbl;
static lv_obj_t *s_val_lbl;
static lv_obj_t *s_sw_lbl;
static lv_obj_t *s_dial_arc;
static lv_obj_t *s_dots[MAX_RING_LEDS];
static lv_obj_t *s_mode_btns[RING_MODE_COUNT];

static const char *slot_label(mosaico_module_mgr_slot_t slot)
{
    return slot == MOSAICO_MODULE_MGR_SLOT_RIGHT ? "RIGHT (H1)" : "LEFT (H2)";
}

static void hsv_to_rgb(uint16_t hue, uint8_t sat, uint8_t val,
                       uint8_t *r, uint8_t *g, uint8_t *b)
{
    hue %= 360U;
    const uint8_t region = hue / 60U;
    const uint8_t rem = (uint8_t)((hue % 60U) * 255U / 60U);
    const uint8_t p = (uint8_t)((uint16_t)val * (255U - sat) / 255U);
    const uint8_t q = (uint8_t)((uint16_t)val *
                                (255U - (uint16_t)sat * rem / 255U) / 255U);
    const uint8_t t = (uint8_t)((uint16_t)val *
                                (255U - (uint16_t)sat * (255U - rem) / 255U) / 255U);
    switch (region) {
    case 0: *r = val; *g = t;   *b = p;   break;
    case 1: *r = q;   *g = val; *b = p;   break;
    case 2: *r = p;   *g = val; *b = t;   break;
    case 3: *r = p;   *g = q;   *b = val; break;
    case 4: *r = t;   *g = p;   *b = val; break;
    default:*r = val; *g = p;   *b = q;   break;
    }
}

static esp_err_t open_driver(mosaico_module_mgr_slot_t slot, uint8_t led_count)
{
    mosaico_rotary_knob_config_t cfg = MOSAICO_ROTARY_KNOB_DEFAULT_CONFIG();
    cfg.slot = slot;
    cfg.discovery_timeout_ms = 500;
    cfg.ring_led_count = led_count;
    return mosaico_rotary_knob_open(&cfg, &s_handle);
}

static void render_ring(knob_snapshot_t *snap, uint16_t phase)
{
    mosaico_rotary_knob_rgb_t leds[MAX_RING_LEDS] = {0};
    bool changed = !s_led_frame_valid;
    int pos = (int)(snap->position % snap->led_count);
    if (pos < 0) {
        pos += snap->led_count;
    }
    for (uint8_t i = 0; i < snap->led_count; ++i) {
        uint8_t r = 0, g = 0, b = 0;
        if (snap->pressed) {
            r = g = b = 95;
        } else if (snap->mode == RING_POINTER) {
            const int prev = (pos + snap->led_count - 1) % snap->led_count;
            if (i == pos) {
                r = 25; g = 170; b = 255;
            } else if (i == prev) {
                r = 5; g = 48; b = 78;
            } else {
                r = 2; g = 10; b = 18;
            }
        } else if (snap->mode == RING_VOLUME) {
            int level = (int)snap->position;
            if (level < 0) level = 0;
            if (level > snap->led_count) level = snap->led_count;
            if (i < level) {
                hsv_to_rgb((uint16_t)(120 - i * 110 / snap->led_count), 255, 95, &r, &g, &b);
            }
        } else if (snap->mode == RING_HUE) {
            int hue = (int)((snap->position * 15) % 360);
            if (hue < 0) hue += 360;
            hsv_to_rgb((uint16_t)hue, 255, 85, &r, &g, &b);
        } else {
            int hue = (int)((phase + i * (360 / snap->led_count) +
                             snap->position * 18) % 360);
            if (hue < 0) hue += 360;
            hsv_to_rgb((uint16_t)hue, 255, 85, &r, &g, &b);
        }
        leds[i] = (mosaico_rotary_knob_rgb_t){r, g, b};
        const uint32_t color =
            ((uint32_t)r << 16) | ((uint32_t)g << 8) | b;
        changed |= snap->colors[i] != color;
        snap->colors[i] = color;
    }
    if (changed &&
        mosaico_rotary_knob_led_write(s_handle, leds, snap->led_count) == ESP_OK) {
        s_led_frame_valid = true;
    }
}

static esp_err_t close_driver(void)
{
    if (!s_handle) return ESP_OK;
    esp_err_t ret = mosaico_rotary_knob_close(s_handle);
    if (ret == ESP_OK) s_handle = NULL;
    return ret;
}

static void worker_task(void *arg)
{
    (void)arg;
    bool long_fired = false;
    int64_t press_us = 0;
    uint16_t phase = 0;

    while (s_running) {
        if (s_req_slot) {
            s_req_slot = false;
            xSemaphoreTake(s_lock, portMAX_DELAY);
            const mosaico_module_mgr_slot_t old_slot = s_snap.slot;
            const mosaico_module_mgr_slot_t new_slot =
                old_slot == MOSAICO_MODULE_MGR_SLOT_LEFT ?
                MOSAICO_MODULE_MGR_SLOT_RIGHT : MOSAICO_MODULE_MGR_SLOT_LEFT;
            const uint8_t led_count = s_snap.led_count;
            xSemaphoreGive(s_lock);
            const esp_err_t close_err = edu_close_driver(close_driver);
            if (close_err != ESP_OK) {
                edu_report_open_failure(close_err);
                goto done;
            }
            s_led_frame_valid = false;
            if (open_driver(new_slot, led_count) == ESP_OK) {
                xSemaphoreTake(s_lock, portMAX_DELAY);
                s_snap.slot = new_slot;
                s_snap.position = s_snap.raw_edges = 0;
                xSemaphoreGive(s_lock);
            } else {
                const esp_err_t error = open_driver(old_slot, led_count);
                if (error != ESP_OK) {
                    edu_report_open_failure(error);
                    break;
                }
            }
        }
        if (s_req_led_count) {
            s_req_led_count = false;
            xSemaphoreTake(s_lock, portMAX_DELAY);
            const uint8_t count = s_snap.led_count == 8 ? 6 : 8;
            xSemaphoreGive(s_lock);
            if (mosaico_rotary_knob_set_led_count(s_handle, count) == ESP_OK) {
                xSemaphoreTake(s_lock, portMAX_DELAY);
                s_snap.led_count = count;
                xSemaphoreGive(s_lock);
                s_led_frame_valid = false;
            }
        }
        if (s_req_zero) {
            s_req_zero = false;
            (void)mosaico_rotary_knob_reset_position(s_handle, 0);
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_snap.position = s_snap.raw_edges = 0;
            s_snap.clicks = 0;
            s_snap.pass_flags = 0;
            xSemaphoreGive(s_lock);
        }
        if (s_req_mode >= 0) {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_snap.mode = (ring_mode_t)s_req_mode;
            xSemaphoreGive(s_lock);
            s_req_mode = -1;
        }

        mosaico_rotary_knob_state_t state = {0};
        if (s_handle && mosaico_rotary_knob_read(s_handle, &state) == ESP_OK) {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_snap.position = state.position;
            s_snap.raw_edges = state.raw_edges;
            s_snap.pressed = state.pressed;
            if (state.delta > 0) s_snap.pass_flags |= 0x01U;
            if (state.delta < 0) s_snap.pass_flags |= 0x02U;
            if (state.just_pressed) {
                s_snap.pass_flags |= 0x04U;
                s_snap.clicks++;
                press_us = esp_timer_get_time();
                long_fired = false;
            }
            if (state.pressed && !long_fired &&
                esp_timer_get_time() - press_us > 700000LL) {
                long_fired = true;
                s_req_zero = true;
            }
            if (state.just_released && !long_fired) {
                s_snap.mode = (ring_mode_t)((s_snap.mode + 1) % RING_MODE_COUNT);
            }
            phase = (uint16_t)((phase + 5U) % 360U);
            render_ring(&s_snap, phase);
            xSemaphoreGive(s_lock);
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    if (s_handle) {
        (void)mosaico_rotary_knob_led_clear(s_handle);
        (void)edu_close_driver(close_driver);
    }
done:
    xSemaphoreGive(s_done);
    vTaskDelete(NULL);
}

static void layout_dots(int count)
{
    for (int i = 0; i < MAX_RING_LEDS; ++i) {
        if (i >= count) {
            lv_obj_add_flag(s_dots[i], LV_OBJ_FLAG_HIDDEN);
            continue;
        }
        lv_obj_remove_flag(s_dots[i], LV_OBJ_FLAG_HIDDEN);
        const float rad = (float)i * 2.0f * 3.1415926f / count - 1.5707963f;
        lv_obj_set_pos(s_dots[i], 104 + (int)(74.0f * cosf(rad)) - 11,
                                  104 + (int)(74.0f * sinf(rad)) - 11);
    }
}

static void on_slot(lv_event_t *e) { (void)e; s_req_slot = true; }
static void on_led_count(lv_event_t *e) { (void)e; s_req_led_count = true; }
static void on_zero(lv_event_t *e) { (void)e; s_req_zero = true; }
static void on_mode(lv_event_t *e)
{
    s_req_mode = (int)(intptr_t)lv_event_get_user_data(e);
}

static void ui_timer_cb(lv_timer_t *timer)
{
    (void)timer;
    knob_snapshot_t snap;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    snap = s_snap;
    xSemaphoreGive(s_lock);

    lv_label_set_text(s_slot_btn_lbl, slot_label(snap.slot));
    lv_label_set_text(s_nled_btn_lbl, snap.led_count == 8 ? "8 LED" : "6 LED");
    layout_dots(snap.led_count);

    char text[96];
    snprintf(text, sizeof(text), "CW:%s  CCW:%s  SW:%s",
             (snap.pass_flags & 1) ? "OK" : "--",
             (snap.pass_flags & 2) ? "OK" : "--",
             (snap.pass_flags & 4) ? "OK" : "--");
    lv_label_set_text(s_pass_lbl, text);
    lv_obj_set_style_text_color(s_pass_lbl,
        lv_color_hex(snap.pass_flags == 7 ? EDU_COL_GREEN : EDU_COL_CYAN), 0);
    snprintf(text, sizeof(text), "%+" PRId32, snap.position);
    lv_label_set_text(s_val_lbl, text);
    lv_arc_set_value(s_dial_arc, (int)((snap.position % 24 + 24) % 24) * 100 / 24);
    snprintf(text, sizeof(text), "SW: %s (Clicks: %" PRIu32 ")\nHold 0.7s -> ZERO",
             snap.pressed ? "PRESSED" : "RELEASED", snap.clicks);
    lv_label_set_text(s_sw_lbl, text);
    for (int i = 0; i < snap.led_count; ++i) {
        lv_obj_set_style_bg_color(s_dots[i],
            lv_color_hex(snap.colors[i] ? snap.colors[i] : 0x1A2E42), 0);
    }
    for (int i = 0; i < RING_MODE_COUNT; ++i) {
        lv_obj_set_style_bg_color(s_mode_btns[i],
            lv_color_hex(snap.mode == i ? EDU_COL_CYAN : EDU_COL_BTN_DARK), 0);
    }
}

esp_err_t edu_mod_rotary_knob_start(mosaico_module_mgr_slot_t slot, lv_obj_t *parent)
{
    if (s_running || !parent) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!s_lock) s_lock = xSemaphoreCreateMutex();
    if (!s_done) s_done = xSemaphoreCreateBinary();
    if (!s_lock || !s_done) return ESP_ERR_NO_MEM;

    memset(&s_snap, 0, sizeof(s_snap));
    s_snap.slot = slot;
    s_snap.led_count = 6;
    s_snap.mode = RING_POINTER;
    s_led_frame_valid = false;
    s_req_zero = false;
    s_req_slot = false;
    s_req_led_count = false;
    s_req_mode = -1;
    esp_err_t ret = open_driver(slot, s_snap.led_count);
    if (ret != ESP_OK) return ret;

    edu_ui_add_back_btn(parent);
    lv_obj_t *title = edu_ui_make_label(parent, "700 ROTARY KNOB", EDU_COL_TEXT,
                                         &lv_font_montserrat_20);
    lv_obj_set_pos(title, 96, 19);
    edu_ui_make_btn(parent, slot_label(slot), EDU_COL_BTN_DARK, 260, 14, 110, 34,
                    on_slot, NULL, &s_slot_btn_lbl);
    edu_ui_make_btn(parent, "6 LED", EDU_COL_PURPLE, 378, 14, 86, 34,
                    on_led_count, NULL, &s_nled_btn_lbl);

    lv_obj_t *dial = edu_ui_make_card(parent, 16, 60, 228, 228);
    s_dial_arc = lv_arc_create(dial);
    lv_obj_set_size(s_dial_arc, 120, 120);
    lv_obj_center(s_dial_arc);
    lv_arc_set_bg_angles(s_dial_arc, 0, 360);
    lv_arc_set_rotation(s_dial_arc, 270);
    lv_arc_set_range(s_dial_arc, 0, 100);
    lv_obj_remove_style(s_dial_arc, NULL, LV_PART_KNOB);
    lv_obj_remove_flag(s_dial_arc, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_style_arc_width(s_dial_arc, 8, LV_PART_MAIN);
    lv_obj_set_style_arc_width(s_dial_arc, 8, LV_PART_INDICATOR);
    s_val_lbl = edu_ui_make_label(dial, "+0", EDU_COL_TEXT, &lv_font_montserrat_28);
    lv_obj_center(s_val_lbl);
    for (int i = 0; i < MAX_RING_LEDS; ++i) {
        s_dots[i] = lv_obj_create(dial);
        lv_obj_set_size(s_dots[i], 22, 22);
        lv_obj_set_style_radius(s_dots[i], LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_border_width(s_dots[i], 1, 0);
        lv_obj_set_style_border_color(s_dots[i], lv_color_hex(EDU_COL_TEXT), 0);
        lv_obj_remove_flag(s_dots[i], LV_OBJ_FLAG_SCROLLABLE);
    }
    layout_dots(6);

    lv_obj_t *status = edu_ui_make_card(parent, 254, 60, 210, 228);
    s_pass_lbl = edu_ui_make_label(status, "CW:--  CCW:--  SW:--", EDU_COL_CYAN,
                                   &lv_font_montserrat_16);
    lv_obj_set_pos(s_pass_lbl, 0, 4);
    s_sw_lbl = edu_ui_make_label(status, "SW: RELEASED\nHold 0.7s -> ZERO",
                                 EDU_COL_AMBER, &lv_font_montserrat_14);
    lv_obj_set_pos(s_sw_lbl, 0, 56);
    edu_ui_make_btn(status, "ZERO STEPS", EDU_COL_CORAL, 0, 150, 188, 50,
                    on_zero, NULL, NULL);

    lv_obj_t *modes = edu_ui_make_card(parent, 16, 300, 448, 162);
    edu_ui_make_label(modes, "WS2812 RING EFFECT (SHORT PRESS SHAFT OR TAP)",
                      EDU_COL_MUTED, &lv_font_montserrat_14);
    static const char *const names[] = {"POINTER", "VOLUME", "HUE", "RAINBOW"};
    for (int i = 0; i < RING_MODE_COUNT; ++i) {
        s_mode_btns[i] = edu_ui_make_btn(modes, names[i], EDU_COL_BTN_DARK,
                                         i * 108, 38, 100, 92,
                                         on_mode, (void *)(intptr_t)i, NULL);
    }

    s_running = true;
    if (xTaskCreate(worker_task, "edu_knob", 4096, NULL, 5, NULL) != pdPASS) {
        s_running = false;
        (void)edu_close_driver(close_driver);
        return ESP_ERR_NO_MEM;
    }
    s_ui_timer = lv_timer_create(ui_timer_cb, 60, NULL);
    return ESP_OK;
}

void edu_mod_rotary_knob_stop(void)
{
    if (s_ui_timer) {
        lv_timer_delete(s_ui_timer);
        s_ui_timer = NULL;
    }
    if (s_running) {
        s_running = false;
        xSemaphoreTake(s_done, portMAX_DELAY);
    }
}

esp_err_t mod_rotary_knob_start(mosaico_module_mgr_slot_t slot, lv_obj_t *parent)
{
    return edu_mod_rotary_knob_start(slot, parent);
}

void mod_rotary_knob_stop(void)
{
    edu_mod_rotary_knob_stop();
}
