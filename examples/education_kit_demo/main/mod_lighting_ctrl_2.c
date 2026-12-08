/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include "edu_kit_common.h"

#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "mosaico_module_lighting_ctrl_2.h"

#define MATRIX_W 16
#define MATRIX_H 16
#define CELL_PITCH 14
#define CELL_SIZE  11

typedef enum {
    PATTERN_PAINT = 0,
    PATTERN_WAVE,
    PATTERN_CHECKER,
    PATTERN_RADAR,
    PATTERN_COUNT,
} pattern_t;

typedef struct {
    uint8_t pixels[MOSAICO_LIGHTING_CTRL_2_MATRIX_PIXELS];
    uint8_t gcc;
    uint8_t pwm[3];
    pattern_t pattern;
    uint32_t frame;
    esp_err_t last_error;
} lighting_snapshot_t;

static mosaico_lighting_ctrl_2_handle_t s_handle;
static SemaphoreHandle_t s_lock;
static SemaphoreHandle_t s_done;
static volatile bool s_running;
static volatile bool s_matrix_dirty;
static volatile bool s_ctrl_dirty;
static volatile bool s_req_clear;
static volatile int s_req_pattern = -1;
static lighting_snapshot_t s_snap;

static lv_timer_t *s_ui_timer;
static lv_obj_t *s_cells[MOSAICO_LIGHTING_CTRL_2_MATRIX_PIXELS];
static lv_obj_t *s_pattern_btns[PATTERN_COUNT];
static lv_obj_t *s_gcc_lbl;
static lv_obj_t *s_pwm_lbl[3];
static lv_obj_t *s_pwm_sliders[3];
static lv_obj_t *s_status_lbl;

static void generate_pattern(pattern_t pattern, uint32_t frame, uint8_t *pixels)
{
    if (pattern == PATTERN_PAINT) return;
    for (unsigned y = 0; y < MATRIX_H; ++y) {
        for (unsigned x = 0; x < MATRIX_W; ++x) {
            uint8_t value = 0;
            if (pattern == PATTERN_WAVE) {
                const unsigned phase = (x + frame / 2U) & 15U;
                value = ((y + phase) & 15U) < 4U ? 220 : 8;
            } else if (pattern == PATTERN_CHECKER) {
                value = (((x / 2U + y / 2U + frame / 8U) & 1U) != 0U) ? 190 : 8;
            } else {
                const int dx = (int)x - 7;
                const int dy = (int)y - 7;
                const unsigned spoke = (frame / 3U) & 15U;
                const unsigned angle = (unsigned)((dx + dy * 3 + 32) & 15);
                value = (angle == spoke || dx * dx + dy * dy < 10) ? 230 : 5;
            }
            pixels[y * MATRIX_W + x] = value;
        }
    }
}

static void worker_task(void *arg)
{
    (void)arg;
    while (s_running) {
        if (s_req_clear) {
            s_req_clear = false;
            xSemaphoreTake(s_lock, portMAX_DELAY);
            memset(s_snap.pixels, 0, sizeof(s_snap.pixels));
            s_snap.pattern = PATTERN_PAINT;
            xSemaphoreGive(s_lock);
            s_matrix_dirty = true;
        }
        if (s_req_pattern >= 0) {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_snap.pattern = (pattern_t)s_req_pattern;
            xSemaphoreGive(s_lock);
            s_req_pattern = -1;
            s_matrix_dirty = true;
        }

        xSemaphoreTake(s_lock, portMAX_DELAY);
        const pattern_t pattern = s_snap.pattern;
        const uint32_t frame = s_snap.frame++;
        if (pattern != PATTERN_PAINT) {
            generate_pattern(pattern, frame, s_snap.pixels);
            s_matrix_dirty = true;
        }
        uint8_t pixels[sizeof(s_snap.pixels)];
        memcpy(pixels, s_snap.pixels, sizeof(pixels));
        const uint8_t gcc = s_snap.gcc;
        const uint8_t p0 = s_snap.pwm[0];
        const uint8_t p1 = s_snap.pwm[1];
        const uint8_t p2 = s_snap.pwm[2];
        xSemaphoreGive(s_lock);

        esp_err_t ret = ESP_OK;
        if (s_matrix_dirty) {
            s_matrix_dirty = false;
            ret = mosaico_lighting_ctrl_2_matrix_write(s_handle, pixels, sizeof(pixels));
        }
        if (s_ctrl_dirty) {
            s_ctrl_dirty = false;
            if (mosaico_lighting_ctrl_2_set_global_current(s_handle, gcc) != ESP_OK) {
                ret = ESP_FAIL;
            }
            if (mosaico_lighting_ctrl_2_pwm_set_rgb(s_handle, p0, p1, p2) != ESP_OK) {
                ret = ESP_FAIL;
            }
        }
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_snap.last_error = ret;
        xSemaphoreGive(s_lock);
        vTaskDelay(pdMS_TO_TICKS(pattern == PATTERN_PAINT ? 50 : 80));
    }

    if (s_handle) {
        (void)mosaico_lighting_ctrl_2_matrix_clear(s_handle);
        (void)mosaico_lighting_ctrl_2_pwm_set_rgb(s_handle, 0, 0, 0);
        (void)mosaico_lighting_ctrl_2_close(s_handle);
        s_handle = NULL;
    }
    xSemaphoreGive(s_done);
    vTaskDelete(NULL);
}

static void on_cell(lv_event_t *event)
{
    const unsigned index = (unsigned)(uintptr_t)lv_event_get_user_data(event);
    if (index >= MOSAICO_LIGHTING_CTRL_2_MATRIX_PIXELS) return;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_snap.pattern = PATTERN_PAINT;
    const uint8_t old = s_snap.pixels[index];
    s_snap.pixels[index] = old == 0 ? 255 : (old > 170 ? 96 : 0);
    xSemaphoreGive(s_lock);
    s_matrix_dirty = true;
}

static void on_pattern(lv_event_t *event)
{
    s_req_pattern = (int)(intptr_t)lv_event_get_user_data(event);
}

static void on_clear(lv_event_t *event)
{
    (void)event;
    s_req_clear = true;
}

static void on_gcc(lv_event_t *event)
{
    const int delta = (int)(intptr_t)lv_event_get_user_data(event);
    xSemaphoreTake(s_lock, portMAX_DELAY);
    int gcc = (int)s_snap.gcc + delta;
    if (gcc < 1) gcc = 1;
    if (gcc > 64) gcc = 64;
    s_snap.gcc = (uint8_t)gcc;
    xSemaphoreGive(s_lock);
    s_ctrl_dirty = true;
}

static void on_pwm(lv_event_t *event)
{
    const unsigned channel = (unsigned)(uintptr_t)lv_event_get_user_data(event);
    if (channel >= 3) return;
    const int value = lv_slider_get_value(s_pwm_sliders[channel]);
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_snap.pwm[channel] = (uint8_t)value;
    xSemaphoreGive(s_lock);
    s_ctrl_dirty = true;
}

static void ui_timer_cb(lv_timer_t *timer)
{
    (void)timer;
    lighting_snapshot_t snap;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    snap = s_snap;
    xSemaphoreGive(s_lock);

    for (unsigned i = 0; i < MOSAICO_LIGHTING_CTRL_2_MATRIX_PIXELS; ++i) {
        const uint8_t value = snap.pixels[i];
        const uint32_t color = value == 0 ? 0x091722 :
                               value < 128 ? 0x175170 : EDU_COL_CYAN;
        lv_obj_set_style_bg_color(s_cells[i], lv_color_hex(color), 0);
    }
    for (int i = 0; i < PATTERN_COUNT; ++i) {
        lv_obj_set_style_bg_color(s_pattern_btns[i],
            lv_color_hex(snap.pattern == i ? EDU_COL_CYAN : EDU_COL_BTN_DARK), 0);
    }
    char text[48];
    snprintf(text, sizeof(text), "GCC %u / 64", snap.gcc);
    lv_label_set_text(s_gcc_lbl, text);
    for (int i = 0; i < 3; ++i) {
        snprintf(text, sizeof(text), "PWM%d  %3u", i, snap.pwm[i]);
        lv_label_set_text(s_pwm_lbl[i], text);
        if (!lv_obj_has_state(s_pwm_sliders[i], LV_STATE_PRESSED)) {
            lv_slider_set_value(s_pwm_sliders[i], snap.pwm[i], LV_ANIM_OFF);
        }
    }
    lv_label_set_text(s_status_lbl,
        snap.last_error == ESP_OK ? "HTR3229 0x34 + 0x37  ONLINE" : "DRIVER I/O ERROR");
    lv_obj_set_style_text_color(s_status_lbl,
        lv_color_hex(snap.last_error == ESP_OK ? EDU_COL_GREEN : EDU_COL_CORAL), 0);
}

esp_err_t edu_mod_lighting_ctrl_2_start(mosaico_module_mgr_slot_t slot, lv_obj_t *parent)
{
    if (s_running || !parent) return ESP_ERR_INVALID_STATE;
    if (!s_lock) s_lock = xSemaphoreCreateMutex();
    if (!s_done) s_done = xSemaphoreCreateBinary();
    if (!s_lock || !s_done) return ESP_ERR_NO_MEM;

    mosaico_lighting_ctrl_2_config_t cfg = MOSAICO_LIGHTING_CTRL_2_DEFAULT_CONFIG();
    cfg.slot = slot;
    cfg.discovery_timeout_ms = 500;
    cfg.global_current = 32;
    cfg.enable_pwm = true;
    esp_err_t ret = mosaico_lighting_ctrl_2_open(&cfg, &s_handle);
    if (ret != ESP_OK) return ret;

    memset(&s_snap, 0, sizeof(s_snap));
    s_snap.gcc = 32;
    s_snap.pattern = PATTERN_PAINT;
    s_snap.last_error = ESP_OK;

    edu_ui_add_back_btn(parent);
    lv_obj_t *title = edu_ui_make_label(parent, "LIGHTING 2 / 16x16 LAB", EDU_COL_TEXT,
                                         &lv_font_montserrat_20);
    lv_obj_set_pos(title, 96, 19);
    s_status_lbl = edu_ui_make_label(parent, "HTR3229 0x34 + 0x37  ONLINE",
                                     EDU_COL_GREEN, &lv_font_montserrat_12);
    lv_obj_set_pos(s_status_lbl, 276, 45);

    lv_obj_t *paint = edu_ui_make_card(parent, 16, 68, 250, 250);
    edu_ui_make_label(paint, "16 x 16 TOUCH PAINTER", EDU_COL_MUTED,
                      &lv_font_montserrat_12);
    for (unsigned y = 0; y < MATRIX_H; ++y) {
        for (unsigned x = 0; x < MATRIX_W; ++x) {
            const unsigned index = y * MATRIX_W + x;
            lv_obj_t *cell = lv_obj_create(paint);
            lv_obj_remove_style_all(cell);
            lv_obj_set_pos(cell, 1 + x * CELL_PITCH, 22 + y * CELL_PITCH);
            lv_obj_set_size(cell, CELL_SIZE, CELL_SIZE);
            lv_obj_set_style_radius(cell, 2, 0);
            lv_obj_set_style_bg_opa(cell, LV_OPA_COVER, 0);
            lv_obj_set_style_bg_color(cell, lv_color_hex(0x091722), 0);
            lv_obj_set_style_bg_color(cell, lv_color_hex(EDU_COL_CYAN), LV_STATE_PRESSED);
            lv_obj_add_flag(cell, LV_OBJ_FLAG_CLICKABLE);
            lv_obj_add_event_cb(cell, on_cell, LV_EVENT_CLICKED, (void *)(uintptr_t)index);
            s_cells[index] = cell;
        }
    }

    lv_obj_t *control = edu_ui_make_card(parent, 278, 68, 186, 250);
    edu_ui_make_label(control, "OUTPUT CONTROL", EDU_COL_MUTED, &lv_font_montserrat_12);
    edu_ui_make_btn(control, "-", EDU_COL_BTN_DARK, 0, 28, 38, 34,
                    on_gcc, (void *)(intptr_t)-4, NULL);
    s_gcc_lbl = edu_ui_make_label(control, "GCC 32 / 64", EDU_COL_TEXT,
                                  &lv_font_montserrat_14);
    lv_obj_set_pos(s_gcc_lbl, 45, 37);
    edu_ui_make_btn(control, "+", EDU_COL_BTN_DARK, 130, 28, 34, 34,
                    on_gcc, (void *)(intptr_t)4, NULL);
    static const uint32_t slider_colors[] = {EDU_COL_CORAL, EDU_COL_GREEN, EDU_COL_CYAN};
    for (int i = 0; i < 3; ++i) {
        s_pwm_lbl[i] = edu_ui_make_label(control, i == 0 ? "PWM0    0" :
                                                  i == 1 ? "PWM1    0" : "PWM2    0",
                                         EDU_COL_TEXT, &lv_font_montserrat_12);
        lv_obj_set_pos(s_pwm_lbl[i], 0, 76 + i * 50);
        s_pwm_sliders[i] = lv_slider_create(control);
        lv_obj_set_pos(s_pwm_sliders[i], 0, 96 + i * 50);
        lv_obj_set_size(s_pwm_sliders[i], 164, 10);
        lv_slider_set_range(s_pwm_sliders[i], 0, 255);
        lv_obj_set_style_bg_color(s_pwm_sliders[i], lv_color_hex(0x1C354C), LV_PART_MAIN);
        lv_obj_set_style_bg_color(s_pwm_sliders[i], lv_color_hex(slider_colors[i]),
                                  LV_PART_INDICATOR);
        lv_obj_add_event_cb(s_pwm_sliders[i], on_pwm, LV_EVENT_VALUE_CHANGED,
                            (void *)(uintptr_t)i);
    }

    lv_obj_t *modes = edu_ui_make_card(parent, 16, 330, 448, 134);
    edu_ui_make_label(modes, "MATRIX MODE / PAINT + ANIMATION", EDU_COL_MUTED,
                      &lv_font_montserrat_12);
    static const char *const names[] = {"PAINT", "WAVE", "CHECKER", "RADAR"};
    for (int i = 0; i < PATTERN_COUNT; ++i) {
        s_pattern_btns[i] = edu_ui_make_btn(modes, names[i], EDU_COL_BTN_DARK,
                                            i * 106, 28, 98, 42,
                                            on_pattern, (void *)(intptr_t)i, NULL);
    }
    edu_ui_make_btn(modes, "CLEAR MATRIX", EDU_COL_CORAL, 0, 78, 424, 34,
                    on_clear, NULL, NULL);

    s_matrix_dirty = true;
    s_ctrl_dirty = true;
    s_running = true;
    if (xTaskCreate(worker_task, "edu_light2", 4096, NULL, 5, NULL) != pdPASS) {
        s_running = false;
        (void)mosaico_lighting_ctrl_2_close(s_handle);
        s_handle = NULL;
        return ESP_ERR_NO_MEM;
    }
    s_ui_timer = lv_timer_create(ui_timer_cb, 80, NULL);
    return ESP_OK;
}

void edu_mod_lighting_ctrl_2_stop(void)
{
    if (s_ui_timer) {
        lv_timer_delete(s_ui_timer);
        s_ui_timer = NULL;
    }
    if (s_running) {
        s_running = false;
        (void)xSemaphoreTake(s_done, pdMS_TO_TICKS(1200));
    }
}

esp_err_t mod_lighting_ctrl_2_start(mosaico_module_mgr_slot_t slot, lv_obj_t *parent)
{
    return edu_mod_lighting_ctrl_2_start(slot, parent);
}

void mod_lighting_ctrl_2_stop(void)
{
    edu_mod_lighting_ctrl_2_stop();
}
