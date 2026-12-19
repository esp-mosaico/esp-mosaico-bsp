/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: CC0-1.0
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "edu_kit_common.h"
#include "mosaico_module_lighting_ctrl_1.h"

#define COL_CARD        0x112436
#define COL_BORDER      0x1E3A54
#define COL_TEXT        0xF2F6FA
#define COL_MUTED       0x8AA0B4
#define COL_CYAN        0x3CC8FF
#define COL_GREEN       0x3AD29F
#define COL_CORAL       0xFF647C
#define COL_PURPLE      0x9B7BFF
#define COL_BTN_DARK    0x1A334A

#define MATRIX_PIXELS MOSAICO_LIGHTING_CTRL_1_MATRIX_PIXELS
#define EXT_PIXELS 16


typedef enum {
    PAT_PAINT = 0,
    PAT_RAINBOW,
    PAT_WAVE,
    PAT_RED,
    PAT_GREEN,
    PAT_BLUE,
    PAT_WHITE,
    PAT_COUNT,
} lighting_pattern_t;

typedef struct {
    mosaico_module_mgr_slot_t slot;
    lighting_pattern_t pattern;
    bool external_on;
    int brightness_percent;
    int brush;
    int vdd_mv;
    uint32_t canvas[MATRIX_PIXELS];
    uint32_t preview[MATRIX_PIXELS];
    esp_err_t driver_status;
} lighting_snapshot_t;

static const uint32_t s_palette[7] = {
    0xFF3B30, 0xFF9500, 0xFFCC00, 0x34C759, 0x32ADE6, 0xAF52DE, 0x000000,
};

static SemaphoreHandle_t s_lock;
static SemaphoreHandle_t s_worker_done;
static TaskHandle_t s_worker;
static volatile bool s_running;
static volatile bool s_req_slot_toggle;
static lighting_snapshot_t s_snapshot;
static mosaico_lighting_ctrl_1_handle_t s_driver;
static lv_timer_t *s_ui_timer;

static lv_obj_t *s_slot_label;
static lv_obj_t *s_external_label;
static lv_obj_t *s_vdd_label;
static lv_obj_t *s_brightness_label;
static lv_obj_t *s_pattern_label;
static lv_obj_t *s_cells[MATRIX_PIXELS];
static lv_obj_t *s_palette_buttons[7];

static lv_obj_t *make_label(lv_obj_t *parent, const char *text, uint32_t color,
                            const lv_font_t *font)
{
    lv_obj_t *label = lv_label_create(parent);
    lv_label_set_text(label, text);
    lv_obj_set_style_text_color(label, lv_color_hex(color), 0);
    if (font) lv_obj_set_style_text_font(label, font, 0);
    return label;
}

static lv_obj_t *make_card(lv_obj_t *parent, int x, int y, int w, int h)
{
    lv_obj_t *card = lv_obj_create(parent);
    lv_obj_set_pos(card, x, y);
    lv_obj_set_size(card, w, h);
    lv_obj_set_style_bg_color(card, lv_color_hex(COL_CARD), 0);
    lv_obj_set_style_bg_opa(card, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(card, lv_color_hex(COL_BORDER), 0);
    lv_obj_set_style_border_width(card, 1, 0);
    lv_obj_set_style_radius(card, 16, 0);
    lv_obj_set_style_pad_all(card, 12, 0);
    lv_obj_remove_flag(card, LV_OBJ_FLAG_SCROLLABLE);
    return card;
}

static lv_obj_t *make_button(lv_obj_t *parent, const char *text, uint32_t color,
                             int x, int y, int w, int h, lv_event_cb_t callback,
                             void *user_data, lv_obj_t **out_label)
{
    lv_obj_t *button = lv_button_create(parent);
    lv_obj_set_pos(button, x, y);
    lv_obj_set_size(button, w, h);
    lv_obj_set_style_bg_color(button, lv_color_hex(color), 0);
    lv_obj_set_style_bg_opa(button, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(button, 12, 0);
    lv_obj_set_style_shadow_width(button, 0, 0);
    if (callback) lv_obj_add_event_cb(button, callback, LV_EVENT_CLICKED, user_data);
    lv_obj_t *label = make_label(button, text, COL_TEXT, &lv_font_montserrat_14);
    lv_obj_center(label);
    if (out_label) *out_label = label;
    return button;
}

static void on_back(lv_event_t *event)
{
    (void)event;
    edu_request_return_to_hub();
}

static void add_back_button(lv_obj_t *parent)
{
    make_button(parent, "BACK", COL_BTN_DARK, 16, 14, 70, 34, on_back, NULL, NULL);
}

static uint32_t hsv_to_rgb(uint16_t hue, uint8_t value)
{
    hue %= 360U;
    const uint8_t region = hue / 60U;
    const uint8_t rem = (uint8_t)(((hue % 60U) * 255U) / 60U);
    const uint8_t q = (uint8_t)((uint16_t)value * (255U - rem) / 255U);
    const uint8_t t = (uint8_t)((uint16_t)value * rem / 255U);
    uint8_t r = 0, g = 0, b = 0;
    switch (region) {
    case 0: r = value; g = t; break;
    case 1: r = q; g = value; break;
    case 2: g = value; b = t; break;
    case 3: g = q; b = value; break;
    case 4: r = t; b = value; break;
    default:r = value; b = q; break;
    }
    return ((uint32_t)r << 16) | ((uint32_t)g << 8) | b;
}

static esp_err_t open_driver(mosaico_module_mgr_slot_t slot,
                             mosaico_module_mgr_slot_t *actual_slot)
{
    mosaico_lighting_ctrl_1_config_t config = MOSAICO_LIGHTING_CTRL_1_DEFAULT_CONFIG();
    config.slot = slot;
    config.discovery_timeout_ms = 500;
    config.matrix_brightness = (uint8_t)((s_snapshot.brightness_percent * 255) / 100);
    config.ext_strip_leds = EXT_PIXELS;
    config.ext_strip_brightness = 255;
    config.enable_pwm = true;
    config.enable_vbat_adc = true;
    config.rotate_with_slot = true;
    esp_err_t ret = mosaico_lighting_ctrl_1_open(&config, &s_driver);
    if (ret != ESP_OK && slot != MOSAICO_MODULE_MGR_SLOT_AUTO) {
        config.slot = MOSAICO_MODULE_MGR_SLOT_AUTO;
        config.discovery_timeout_ms = 800;
        ret = mosaico_lighting_ctrl_1_open(&config, &s_driver);
    }
    if (ret == ESP_OK && actual_slot) {
        if (mosaico_lighting_ctrl_1_get_slot(s_driver, actual_slot) != ESP_OK) {
            *actual_slot = slot;
        }
    }
    return ret;
}

static esp_err_t close_driver(void)
{
    if (!s_driver) return ESP_OK;
    esp_err_t ret = mosaico_lighting_ctrl_1_close(s_driver);
    if (ret == ESP_OK) s_driver = NULL;
    return ret;
}

static void clear_outputs(void)
{
    if (!s_driver) return;
    (void)mosaico_lighting_ctrl_1_matrix_clear(s_driver);
    (void)mosaico_lighting_ctrl_1_ext_strip_clear(s_driver);
    (void)mosaico_lighting_ctrl_1_pwm_set_rgb(s_driver, 0, 0, 0);
}

static void worker_task(void *arg)
{
    mosaico_module_mgr_slot_t slot = (mosaico_module_mgr_slot_t)(uintptr_t)arg;
    mosaico_module_mgr_slot_t actual_slot = slot;
    esp_err_t status = open_driver(slot, &actual_slot);
    if (status != ESP_OK) edu_report_open_failure(status);
    if (status == ESP_OK) {
        slot = actual_slot;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_snapshot.slot = slot;
    s_snapshot.driver_status = status;
    xSemaphoreGive(s_lock);

    uint32_t frame = 0;
    int last_brightness = -1;
    while (s_running) {
        if (s_req_slot_toggle) {
            s_req_slot_toggle = false;
            clear_outputs();
            const esp_err_t close_err = edu_close_driver(close_driver);
            if (close_err != ESP_OK) {
                edu_report_open_failure(close_err);
                goto done;
            }
            last_brightness = -1;
            slot = slot == MOSAICO_MODULE_MGR_SLOT_LEFT
                       ? MOSAICO_MODULE_MGR_SLOT_RIGHT
                       : MOSAICO_MODULE_MGR_SLOT_LEFT;
            actual_slot = slot;
            status = open_driver(slot, &actual_slot);
            if (status != ESP_OK) edu_report_open_failure(status);
            if (status == ESP_OK) {
                slot = actual_slot;
            }
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_snapshot.slot = slot;
            s_snapshot.driver_status = status;
            xSemaphoreGive(s_lock);
        }

        lighting_snapshot_t snapshot;
        xSemaphoreTake(s_lock, portMAX_DELAY);
        snapshot = s_snapshot;
        xSemaphoreGive(s_lock);

        uint32_t colors[MATRIX_PIXELS];
        mosaico_lighting_rgb_t pixels[MATRIX_PIXELS];
        mosaico_lighting_rgb_t external_pixels[MATRIX_PIXELS];
        for (int i = 0; i < MATRIX_PIXELS; ++i) {
            uint32_t color;
            switch (snapshot.pattern) {
            case PAT_PAINT:
                color = snapshot.canvas[i];
                break;
            case PAT_RAINBOW:
                color = hsv_to_rgb((uint16_t)(frame * 5U + (i / 4) * 35U +
                                              (i % 4) * 25U), 255);
                break;
            case PAT_WAVE:
                color = hsv_to_rgb((uint16_t)(frame * 10U + i * 22U), 255);
                break;
            case PAT_RED: color = 0xFF0000; break;
            case PAT_GREEN: color = 0x00FF00; break;
            case PAT_BLUE: color = 0x0000FF; break;
            default: color = 0xFFFFFF; break;
            }
            colors[i] = color;
            pixels[i] = (mosaico_lighting_rgb_t){
                .r = (uint8_t)(color >> 16),
                .g = (uint8_t)(color >> 8),
                .b = (uint8_t)color,
            };
            external_pixels[i] = (mosaico_lighting_rgb_t){
                .r = (uint8_t)((pixels[i].r * snapshot.brightness_percent) / 100),
                .g = (uint8_t)((pixels[i].g * snapshot.brightness_percent) / 100),
                .b = (uint8_t)((pixels[i].b * snapshot.brightness_percent) / 100),
            };
        }

        if (s_driver && status == ESP_OK) {
            const uint8_t brightness =
                (uint8_t)((snapshot.brightness_percent * 255) / 100);
            if ((int)brightness != last_brightness &&
                mosaico_lighting_ctrl_1_matrix_set_brightness(s_driver, brightness) == ESP_OK) {
                last_brightness = (int)brightness;
            }
            (void)mosaico_lighting_ctrl_1_matrix_write(s_driver, pixels, MATRIX_PIXELS);
            if (snapshot.external_on) {
                (void)mosaico_lighting_ctrl_1_ext_strip_write(
                    s_driver, external_pixels, EXT_PIXELS);
                (void)mosaico_lighting_ctrl_1_pwm_set_rgb(
                    s_driver, external_pixels[0].r,
                    external_pixels[0].g, external_pixels[0].b);
            } else {
                (void)mosaico_lighting_ctrl_1_ext_strip_clear(s_driver);
                (void)mosaico_lighting_ctrl_1_pwm_set_rgb(s_driver, 0, 0, 0);
            }
            if ((frame % 10U) == 0U) {
                int mv = 0;
                if (mosaico_lighting_ctrl_1_read_vbat_mv(s_driver, &mv) == ESP_OK) {
                    snapshot.vdd_mv = mv;
                }
            }
        }

        xSemaphoreTake(s_lock, portMAX_DELAY);
        memcpy(s_snapshot.preview, colors, sizeof(colors));
        s_snapshot.vdd_mv = snapshot.vdd_mv;
        xSemaphoreGive(s_lock);
        ++frame;
        vTaskDelay(pdMS_TO_TICKS(35));
    }

    clear_outputs();
    (void)edu_close_driver(close_driver);
done:
    s_worker = NULL;
    xSemaphoreGive(s_worker_done);
    vTaskDelete(NULL);
}

static void on_slot(lv_event_t *event) { (void)event; s_req_slot_toggle = true; }

static void on_external(lv_event_t *event)
{
    (void)event;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_snapshot.external_on = !s_snapshot.external_on;
    xSemaphoreGive(s_lock);
}

static void on_brightness(lv_event_t *event)
{
    const int delta = (int)(intptr_t)lv_event_get_user_data(event);
    xSemaphoreTake(s_lock, portMAX_DELAY);
    int value = s_snapshot.brightness_percent + delta;
    if (value < 5) value = 5;
    if (value > 80) value = 80;
    s_snapshot.brightness_percent = value;
    xSemaphoreGive(s_lock);
}

static void on_pattern(lv_event_t *event)
{
    (void)event;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_snapshot.pattern = (lighting_pattern_t)((s_snapshot.pattern + 1) % PAT_COUNT);
    xSemaphoreGive(s_lock);
}

static void on_clear(lv_event_t *event)
{
    (void)event;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    memset(s_snapshot.canvas, 0, sizeof(s_snapshot.canvas));
    s_snapshot.pattern = PAT_PAINT;
    xSemaphoreGive(s_lock);
}

static void on_palette(lv_event_t *event)
{
    const int index = (int)(intptr_t)lv_event_get_user_data(event);
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_snapshot.brush = index;
    s_snapshot.pattern = PAT_PAINT;
    xSemaphoreGive(s_lock);
}

static void on_cell(lv_event_t *event)
{
    const int index = (int)(intptr_t)lv_event_get_user_data(event);
    xSemaphoreTake(s_lock, portMAX_DELAY);
    const uint32_t color = s_palette[s_snapshot.brush];
    s_snapshot.canvas[index] =
        s_snapshot.pattern == PAT_PAINT && s_snapshot.canvas[index] == color ? 0 : color;
    s_snapshot.pattern = PAT_PAINT;
    xSemaphoreGive(s_lock);
}

static void ui_timer_cb(lv_timer_t *timer)
{
    (void)timer;
    lighting_snapshot_t snapshot;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    snapshot = s_snapshot;
    xSemaphoreGive(s_lock);

    lv_label_set_text(s_slot_label,
        snapshot.slot == MOSAICO_MODULE_MGR_SLOT_LEFT ? "LEFT (H2)" : "RIGHT (H1)");
    lv_label_set_text(s_external_label, snapshot.external_on ? "EXT:ON" : "EXT:OFF");

    char buffer[64];
    snprintf(buffer, sizeof(buffer), "VDD %d.%02dV",
             snapshot.vdd_mv / 1000, abs(snapshot.vdd_mv % 1000) / 10);
    lv_label_set_text(s_vdd_label, buffer);
    snprintf(buffer, sizeof(buffer), "BRI %d%%", snapshot.brightness_percent);
    lv_label_set_text(s_brightness_label, buffer);

    static const char *const names[PAT_COUNT] = {
        "MODE: PAINT", "MODE: RAINBOW", "MODE: WAVE",
        "TEST: RED", "TEST: GREEN", "TEST: BLUE", "TEST: WHITE",
    };
    lv_label_set_text(s_pattern_label, names[snapshot.pattern]);
    for (int i = 0; i < MATRIX_PIXELS; ++i) {
        lv_obj_set_style_bg_color(s_cells[i],
            lv_color_hex(snapshot.preview[i] ? snapshot.preview[i] : 0x16293B), 0);
    }
    for (int i = 0; i < 7; ++i) {
        lv_obj_set_style_border_width(s_palette_buttons[i],
                                      i == snapshot.brush ? 3 : 1, 0);
        lv_obj_set_style_border_color(s_palette_buttons[i],
            lv_color_hex(i == snapshot.brush ? 0xFFFFFF : COL_BORDER), 0);
    }
}

esp_err_t edu_mod_lighting_ctrl_1_start(mosaico_module_mgr_slot_t slot, lv_obj_t *parent)
{
    if (!parent || slot >= MOSAICO_MODULE_MGR_SLOT_COUNT || s_running) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!s_lock) s_lock = xSemaphoreCreateMutex();
    if (!s_worker_done) s_worker_done = xSemaphoreCreateBinary();
    if (!s_lock || !s_worker_done) return ESP_ERR_NO_MEM;

    memset(&s_snapshot, 0, sizeof(s_snapshot));
    s_snapshot.slot = slot;
    s_snapshot.pattern = PAT_RAINBOW;
    s_snapshot.brightness_percent = 25;
    s_req_slot_toggle = false;

    add_back_button(parent);
    lv_obj_t *title = make_label(parent, "600 RGB 4x4", COL_TEXT, &lv_font_montserrat_20);
    lv_obj_set_pos(title, 96, 19);
    make_button(parent, slot == MOSAICO_MODULE_MGR_SLOT_LEFT ? "LEFT (H2)" : "RIGHT (H1)",
                COL_BTN_DARK, 258, 14, 108, 34, on_slot, NULL, &s_slot_label);
    make_button(parent, "EXT:OFF", COL_PURPLE, 374, 14, 90, 34,
                on_external, NULL, &s_external_label);

    lv_obj_t *matrix = make_card(parent, 16, 58, 256, 256);
    for (int i = 0; i < MATRIX_PIXELS; ++i) {
        lv_obj_t *cell = lv_button_create(matrix);
        lv_obj_set_pos(cell, (i % 4) * 59, (i / 4) * 59);
        lv_obj_set_size(cell, 53, 53);
        lv_obj_set_style_radius(cell, 10, 0);
        lv_obj_set_style_bg_color(cell, lv_color_hex(0x16293B), 0);
        lv_obj_set_style_shadow_width(cell, 0, 0);
        lv_obj_add_event_cb(cell, on_cell, LV_EVENT_CLICKED, (void *)(intptr_t)i);
        s_cells[i] = cell;
    }

    lv_obj_t *side = make_card(parent, 282, 58, 182, 256);
    s_vdd_label = make_label(side, "VDD --.--V", COL_GREEN, &lv_font_montserrat_16);
    lv_obj_set_pos(s_vdd_label, 0, 0);
    s_brightness_label = make_label(side, "BRI 25%", COL_TEXT, &lv_font_montserrat_16);
    lv_obj_set_pos(s_brightness_label, 0, 28);
    make_button(side, "BRI -", COL_BTN_DARK, 0, 56, 76, 38,
                on_brightness, (void *)(intptr_t)-10, NULL);
    make_button(side, "BRI +", COL_BTN_DARK, 84, 56, 76, 38,
                on_brightness, (void *)(intptr_t)10, NULL);
    make_button(side, "MODE: RAINBOW", COL_CYAN, 0, 106, 160, 48,
                on_pattern, NULL, &s_pattern_label);
    make_button(side, "CLEAR CANVAS", COL_CORAL, 0, 166, 160, 48,
                on_clear, NULL, NULL);

    lv_obj_t *palette = make_card(parent, 16, 326, 448, 136);
    make_label(palette, "TOUCH PALETTE (TAP CELL TO PAINT / ERASE)",
               COL_MUTED, &lv_font_montserrat_14);
    for (int i = 0; i < 7; ++i) {
        lv_obj_t *button = lv_button_create(palette);
        lv_obj_set_pos(button, i * 61, 30);
        lv_obj_set_size(button, 54, 72);
        lv_obj_set_style_radius(button, 12, 0);
        lv_obj_set_style_bg_color(button,
                                  lv_color_hex(i == 6 ? 0x1E2D3D : s_palette[i]), 0);
        lv_obj_set_style_shadow_width(button, 0, 0);
        lv_obj_add_event_cb(button, on_palette, LV_EVENT_CLICKED,
                            (void *)(intptr_t)i);
        if (i == 6) {
            lv_obj_t *off = make_label(button, "OFF", COL_TEXT, &lv_font_montserrat_14);
            lv_obj_center(off);
        }
        s_palette_buttons[i] = button;
    }

    s_running = true;
    if (xTaskCreate(worker_task, "edu_light1", 4096, (void *)(uintptr_t)slot,
                    5, &s_worker) != pdPASS) {
        s_running = false;
        return ESP_ERR_NO_MEM;
    }
    s_ui_timer = lv_timer_create(ui_timer_cb, 70, NULL);
    return ESP_OK;
}

void edu_mod_lighting_ctrl_1_stop(void)
{
    if (s_ui_timer) {
        lv_timer_delete(s_ui_timer);
        s_ui_timer = NULL;
    }
    if (s_running) {
        s_running = false;
        if (xTaskGetCurrentTaskHandle() != s_worker) {
            xSemaphoreTake(s_worker_done, portMAX_DELAY);
        }
    }
}
