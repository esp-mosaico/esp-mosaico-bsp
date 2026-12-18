/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: CC0-1.0
 */

#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "edu_kit_common.h"
#include "mosaico_module_key_array.h"

static const char *TAG = "edu_key_array";

#define COL_CARD        0x112436
#define COL_BORDER      0x1E3A54
#define COL_TEXT        0xF2F6FA
#define COL_MUTED       0x8AA0B4
#define COL_CYAN        0x3CC8FF
#define COL_GREEN       0x3AD29F
#define COL_AMBER       0xF5B041
#define COL_CORAL       0xFF647C
#define COL_PURPLE      0x9B7BFF
#define COL_BTN_DARK    0x1A334A

#define MAX_KEYS 16


typedef enum {
    HW_3X3 = 0,
    HW_4X4_RGB,
} key_hw_t;

typedef struct {
    mosaico_module_mgr_slot_t slot;
    key_hw_t hw;
    uint16_t pressed_mask;
    uint16_t visited_mask;
    uint32_t total_presses;
    int last_key;
    char history[40];
} key_snapshot_t;

static const char *const s_labels_3x3[9] = {
    "1", "2", "3", "4", "5", "6", "7", "8", "9",
};
static const char *const s_labels_4x4[16] = {
    "1", "2", "3", "A", "4", "5", "6", "B",
    "7", "8", "9", "C", "*", "0", "#", "D",
};

static SemaphoreHandle_t s_lock;
static SemaphoreHandle_t s_worker_done;
static TaskHandle_t s_worker;
static volatile bool s_running;
static volatile bool s_req_slot_toggle;
static volatile bool s_req_clear;
static key_snapshot_t s_snapshot;
static mosaico_key_array_handle_t s_driver;
static lv_timer_t *s_ui_timer;

static lv_obj_t *s_slot_btn_label;
static lv_obj_t *s_pass_label;
static lv_obj_t *s_stat_label;
static lv_obj_t *s_history_label;
static lv_obj_t *s_grid_card;
static lv_obj_t *s_key_objs[MAX_KEYS];
static lv_obj_t *s_key_labels[MAX_KEYS];
static key_hw_t s_rendered_hw = (key_hw_t)-1;

static lv_obj_t *make_label(lv_obj_t *parent, const char *text, uint32_t color,
                            const lv_font_t *font)
{
    lv_obj_t *label = lv_label_create(parent);
    lv_label_set_text(label, text);
    lv_obj_set_style_text_color(label, lv_color_hex(color), 0);
    if (font) {
        lv_obj_set_style_text_font(label, font, 0);
    }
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
    if (callback) {
        lv_obj_add_event_cb(button, callback, LV_EVENT_CLICKED, user_data);
    }
    lv_obj_t *label = make_label(button, text, COL_TEXT, &lv_font_montserrat_14);
    lv_obj_center(label);
    if (out_label) {
        *out_label = label;
    }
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

static void hsv_to_rgb(uint16_t hue, uint8_t value, mosaico_key_array_rgb_t *out)
{
    hue %= 360U;
    const uint8_t region = hue / 60U;
    const uint8_t rem = (uint8_t)(((hue % 60U) * 255U) / 60U);
    const uint8_t q = (uint8_t)((uint16_t)value * (255U - rem) / 255U);
    const uint8_t t = (uint8_t)((uint16_t)value * rem / 255U);
    switch (region) {
    case 0: *out = (mosaico_key_array_rgb_t){value, t, 0}; break;
    case 1: *out = (mosaico_key_array_rgb_t){q, value, 0}; break;
    case 2: *out = (mosaico_key_array_rgb_t){0, value, t}; break;
    case 3: *out = (mosaico_key_array_rgb_t){0, q, value}; break;
    case 4: *out = (mosaico_key_array_rgb_t){t, 0, value}; break;
    default:*out = (mosaico_key_array_rgb_t){value, 0, q}; break;
    }
}

static void append_history(char *history, const char *name)
{
    if (strncmp(history, "Press", 5) == 0 || strncmp(history, "Clear", 5) == 0) {
        history[0] = '\0';
    }
    const size_t len = strlen(history);
    if (len + 3 >= sizeof(s_snapshot.history)) {
        memmove(history, history + 4, len - 3);
        history[len - 3] = '\0';
    }
    if (history[0]) {
        strncat(history, " ", sizeof(s_snapshot.history) - strlen(history) - 1);
    }
    strncat(history, name, sizeof(s_snapshot.history) - strlen(history) - 1);
}

static esp_err_t open_driver(mosaico_module_mgr_slot_t slot, key_hw_t hw)
{
    mosaico_key_array_config_t config = MOSAICO_KEY_ARRAY_DEFAULT_CONFIG();
    config.slot = slot;
    config.discovery_timeout_ms = 500;
    config.rotate_with_slot = true;
    config.variant = hw == HW_3X3 ? MOSAICO_KEY_ARRAY_VARIANT_3X3
                                  : MOSAICO_KEY_ARRAY_VARIANT_4X4_RGB;
    config.enable_leds = hw == HW_4X4_RGB;
    return mosaico_key_array_open(&config, &s_driver);
}

static esp_err_t close_driver(void)
{
    if (!s_driver) return ESP_OK;
    esp_err_t ret = mosaico_key_array_close(s_driver);
    if (ret == ESP_OK) s_driver = NULL;
    return ret;
}

static void worker_task(void *arg)
{
    mosaico_module_mgr_slot_t slot = (mosaico_module_mgr_slot_t)(uintptr_t)arg;
    key_hw_t hw = HW_4X4_RGB;
    esp_err_t err = open_driver(slot, hw);
    if (err != ESP_OK) {
        edu_report_open_failure(err);
        ESP_LOGE(TAG, "open failed: %s", esp_err_to_name(err));
    }

    uint16_t previous = 0;
    uint32_t tick = 0;
    while (s_running) {
        if (s_req_slot_toggle) {
            s_req_slot_toggle = false;
            if (s_driver) {
                const esp_err_t close_err = edu_close_driver(close_driver);
                if (close_err != ESP_OK) {
                    edu_report_open_failure(close_err);
                    goto done;
                }
            }
            slot = slot == MOSAICO_MODULE_MGR_SLOT_LEFT
                       ? MOSAICO_MODULE_MGR_SLOT_RIGHT
                       : MOSAICO_MODULE_MGR_SLOT_LEFT;
            err = open_driver(slot, hw);
            if (err != ESP_OK) edu_report_open_failure(err);
            previous = 0;
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_snapshot.slot = slot;
            s_snapshot.pressed_mask = 0;
            xSemaphoreGive(s_lock);
        }
        if (s_req_clear) {
            s_req_clear = false;
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_snapshot.visited_mask = 0;
            s_snapshot.total_presses = 0;
            s_snapshot.last_key = -1;
            strcpy(s_snapshot.history, "Cleared");
            xSemaphoreGive(s_lock);
        }

        if (s_driver && err == ESP_OK) {
            mosaico_key_array_state_t state = {0};
            if (mosaico_key_array_scan(s_driver, &state) == ESP_OK) {
                const uint16_t newly = (uint16_t)(state.pressed_mask & ~previous);
                previous = state.pressed_mask;
                const int count = hw == HW_3X3 ? 9 : 16;
                const char *const *labels = hw == HW_3X3 ? s_labels_3x3 : s_labels_4x4;

                xSemaphoreTake(s_lock, portMAX_DELAY);
                s_snapshot.pressed_mask = state.pressed_mask;
                s_snapshot.visited_mask |= state.pressed_mask;
                for (int i = 0; i < count; ++i) {
                    if (newly & (1U << i)) {
                        ++s_snapshot.total_presses;
                        s_snapshot.last_key = i;
                        append_history(s_snapshot.history, labels[i]);
                    }
                }
                const uint16_t visited = s_snapshot.visited_mask;
                xSemaphoreGive(s_lock);

                if (hw == HW_4X4_RGB && (tick % 3U) == 0U) {
                    mosaico_key_array_rgb_t colors[MOSAICO_KEY_ARRAY_LED_COUNT];
                    for (int i = 0; i < MOSAICO_KEY_ARRAY_LED_COUNT; ++i) {
                        if (state.pressed_mask & (1U << i)) {
                            colors[i] = (mosaico_key_array_rgb_t){30, 90, 110};
                        } else if (visited & (1U << i)) {
                            colors[i] = (mosaico_key_array_rgb_t){4, 28, 14};
                        } else {
                            hsv_to_rgb((uint16_t)(tick * 4U + i * 22U), 14, &colors[i]);
                        }
                    }
                    (void)mosaico_key_array_led_write(s_driver, colors,
                                                     MOSAICO_KEY_ARRAY_LED_COUNT);
                }
            }
        }
        ++tick;
        vTaskDelay(pdMS_TO_TICKS(15));
    }

    if (s_driver) {
        (void)mosaico_key_array_led_clear(s_driver);
        (void)edu_close_driver(close_driver);
    }
done:
    s_worker = NULL;
    xSemaphoreGive(s_worker_done);
    vTaskDelete(NULL);
}

static void rebuild_grid(key_hw_t hw)
{
    lv_obj_clean(s_grid_card);
    memset(s_key_objs, 0, sizeof(s_key_objs));
    const int n = hw == HW_3X3 ? 3 : 4;
    const int gap = hw == HW_3X3 ? 10 : 8;
    const int cell_w = (412 - gap * (n - 1)) / n;
    const int cell_h = (252 - gap * (n - 1)) / n;
    const char *const *labels = hw == HW_3X3 ? s_labels_3x3 : s_labels_4x4;

    for (int row = 0; row < n; ++row) {
        for (int col = 0; col < n; ++col) {
            const int index = row * n + col;
            lv_obj_t *cell = lv_obj_create(s_grid_card);
            lv_obj_set_pos(cell, col * (cell_w + gap), row * (cell_h + gap));
            lv_obj_set_size(cell, cell_w, cell_h);
            lv_obj_set_style_radius(cell, 12, 0);
            lv_obj_set_style_border_width(cell, 2, 0);
            lv_obj_set_style_bg_color(cell, lv_color_hex(COL_BTN_DARK), 0);
            lv_obj_set_style_border_color(cell, lv_color_hex(COL_BORDER), 0);
            lv_obj_remove_flag(cell, LV_OBJ_FLAG_SCROLLABLE);
            s_key_objs[index] = cell;
            s_key_labels[index] = make_label(cell, labels[index], COL_TEXT,
                                             hw == HW_3X3 ? &lv_font_montserrat_28
                                                          : &lv_font_montserrat_20);
            lv_obj_center(s_key_labels[index]);
        }
    }
    s_rendered_hw = hw;
}

static void on_slot(lv_event_t *event) { (void)event; s_req_slot_toggle = true; }
static void on_clear(lv_event_t *event) { (void)event; s_req_clear = true; }

static void ui_timer_cb(lv_timer_t *timer)
{
    (void)timer;
    key_snapshot_t snapshot;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    snapshot = s_snapshot;
    xSemaphoreGive(s_lock);

    if (snapshot.hw != s_rendered_hw) {
        rebuild_grid(snapshot.hw);
    }
    lv_label_set_text(s_slot_btn_label,
        snapshot.slot == MOSAICO_MODULE_MGR_SLOT_LEFT ? "LEFT (H2)" : "RIGHT (H1)");

    const int total = snapshot.hw == HW_3X3 ? 9 : 16;
    int visited = 0;
    int active = 0;
    for (int i = 0; i < total; ++i) {
        const bool pressed = (snapshot.pressed_mask & (1U << i)) != 0;
        const bool seen = (snapshot.visited_mask & (1U << i)) != 0;
        active += pressed;
        visited += seen;
        lv_obj_set_style_bg_color(s_key_objs[i],
            lv_color_hex(pressed ? COL_GREEN : (seen ? 0x16382E : COL_BTN_DARK)), 0);
        lv_obj_set_style_border_color(s_key_objs[i],
            lv_color_hex(pressed ? COL_TEXT : (seen ? COL_GREEN : COL_BORDER)), 0);
    }

    char buffer[96];
    snprintf(buffer, sizeof(buffer), "%s %d/%d",
             visited == total ? "ALL PASS" : "TESTED", visited, total);
    lv_label_set_text(s_pass_label, buffer);
    lv_obj_set_style_text_color(s_pass_label,
                                lv_color_hex(visited == total ? COL_GREEN : COL_CYAN), 0);

    const char *const *labels = snapshot.hw == HW_3X3 ? s_labels_3x3 : s_labels_4x4;
    snprintf(buffer, sizeof(buffer), "Active:%d | Last:%s | Hits:%" PRIu32,
             active,
             snapshot.last_key >= 0 && snapshot.last_key < total
                 ? labels[snapshot.last_key] : "-",
             snapshot.total_presses);
    lv_label_set_text(s_stat_label, buffer);
    lv_label_set_text(s_history_label, snapshot.history);
}

esp_err_t edu_mod_key_array_start(mosaico_module_mgr_slot_t slot, lv_obj_t *parent)
{
    if (!parent || slot >= MOSAICO_MODULE_MGR_SLOT_COUNT || s_running) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!s_lock) {
        s_lock = xSemaphoreCreateMutex();
    }
    if (!s_worker_done) {
        s_worker_done = xSemaphoreCreateBinary();
    }
    if (!s_lock || !s_worker_done) {
        return ESP_ERR_NO_MEM;
    }

    memset(&s_snapshot, 0, sizeof(s_snapshot));
    s_snapshot.slot = slot;
    s_snapshot.hw = HW_4X4_RGB;
    s_snapshot.last_key = -1;
    strcpy(s_snapshot.history, "Press keys...");
    s_rendered_hw = (key_hw_t)-1;
    s_req_slot_toggle = false;
    s_req_clear = false;

    add_back_button(parent);
    lv_obj_t *title = make_label(parent, "300 KEYPAD", COL_TEXT, &lv_font_montserrat_20);
    lv_obj_set_pos(title, 98, 19);

    make_button(parent, slot == MOSAICO_MODULE_MGR_SLOT_LEFT ? "LEFT (H2)" : "RIGHT (H1)",
                COL_BTN_DARK, 246, 14, 112, 34, on_slot, NULL, &s_slot_btn_label);
    make_button(parent, "HW: 4x4", COL_PURPLE, 366, 14, 98, 34,
                NULL, NULL, NULL);

    lv_obj_t *info = make_card(parent, 16, 58, 448, 120);
    s_pass_label = make_label(info, "TESTED 0/16", COL_CYAN, &lv_font_montserrat_20);
    lv_obj_set_pos(s_pass_label, 0, 0);
    make_button(info, "CLEAR", COL_CORAL, 346, -2, 78, 30, on_clear, NULL, NULL);
    s_stat_label = make_label(info, "Active:0 | Last:- | Hits:0",
                              COL_MUTED, &lv_font_montserrat_14);
    lv_obj_set_pos(s_stat_label, 0, 34);
    s_history_label = make_label(info, "Press keys...", COL_AMBER, &lv_font_montserrat_20);
    lv_obj_set_width(s_history_label, 420);
    lv_label_set_long_mode(s_history_label, LV_LABEL_LONG_CLIP);
    lv_obj_set_pos(s_history_label, 0, 64);

    s_grid_card = make_card(parent, 16, 188, 448, 276);
    lv_obj_set_style_pad_all(s_grid_card, 16, 0);
    rebuild_grid(HW_4X4_RGB);

    s_running = true;
    if (xTaskCreate(worker_task, "edu_key", 4096, (void *)(uintptr_t)slot,
                    5, &s_worker) != pdPASS) {
        s_running = false;
        return ESP_ERR_NO_MEM;
    }
    s_ui_timer = lv_timer_create(ui_timer_cb, 60, NULL);
    return ESP_OK;
}

void edu_mod_key_array_stop(void)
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
