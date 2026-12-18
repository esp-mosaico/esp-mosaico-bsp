/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include "edu_kit_common.h"

#include <stdio.h>
#include <string.h>

#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "mosaico_module_side_power.h"

#define HISTORY_CAPACITY 720U
#define CHART_POINTS     120U

typedef struct {
    mosaico_side_power_data_t data;
    mosaico_side_power_chemistry_t selected_chem;
    uint8_t window_minutes;
    int history_mv[HISTORY_CAPACITY];
    uint16_t history_head;
    uint16_t history_count;
    esp_err_t last_error;
} power_snapshot_t;

static mosaico_side_power_handle_t s_handle;
static SemaphoreHandle_t s_lock;
static SemaphoreHandle_t s_done;
static TaskHandle_t s_worker;
static volatile bool s_req_range;
static volatile int s_req_chem = -1;
static power_snapshot_t s_snap;

static lv_timer_t *s_ui_timer;
static lv_obj_t *s_voltage_lbl;
static lv_obj_t *s_level_lbl;
static lv_obj_t *s_level_bar;
static lv_obj_t *s_type_lbl;
static lv_obj_t *s_state_lbl;
static lv_obj_t *s_slope_lbl;
static lv_obj_t *s_adc_lbl;
static lv_obj_t *s_range_btn_lbl;
static lv_obj_t *s_range_lbl;
static lv_obj_t *s_chem_btns[3];
static lv_obj_t *s_chart;
static lv_chart_series_t *s_series;

static void store_history_locked(int battery_mv)
{
    s_snap.history_mv[s_snap.history_head] = battery_mv;
    s_snap.history_head = (uint16_t)((s_snap.history_head + 1U) % HISTORY_CAPACITY);
    if (s_snap.history_count < HISTORY_CAPACITY) s_snap.history_count++;
}

static esp_err_t close_driver(void)
{
    if (!s_handle) return ESP_OK;
    esp_err_t ret = mosaico_side_power_close(s_handle);
    if (ret == ESP_OK) s_handle = NULL;
    return ret;
}

static void worker_task(void *arg)
{
    (void)arg;
    int64_t last_store_us = 0;
    for (;;) {
        if (s_req_range) {
            s_req_range = false;
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_snap.window_minutes = s_snap.window_minutes == 10 ? 30 :
                                    s_snap.window_minutes == 30 ? 60 : 10;
            xSemaphoreGive(s_lock);
        }
        if (s_req_chem >= 0) {
            const mosaico_side_power_chemistry_t chemistry =
                (mosaico_side_power_chemistry_t)s_req_chem;
            s_req_chem = -1;
            const esp_err_t ret = mosaico_side_power_set_chemistry(s_handle, chemistry);
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_snap.last_error = ret;
            if (ret == ESP_OK) s_snap.selected_chem = chemistry;
            xSemaphoreGive(s_lock);
        }

        mosaico_side_power_data_t data = {0};
        const esp_err_t ret = mosaico_side_power_read(s_handle, &data);
        const int64_t now = esp_timer_get_time();
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_snap.last_error = ret;
        if (ret == ESP_OK) {
            s_snap.data = data;
            if (!last_store_us || now - last_store_us >= 5000000LL) {
                store_history_locked(data.battery_mv);
                last_store_us = now;
            }
        }
        xSemaphoreGive(s_lock);
        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1000))) break;
    }

    (void)edu_close_driver(close_driver);
    xSemaphoreGive(s_done);
    vTaskDelete(NULL);
}

static void on_range(lv_event_t *event) { (void)event; s_req_range = true; }
static void on_chem(lv_event_t *event)
{
    s_req_chem = (int)(intptr_t)lv_event_get_user_data(event);
}

static uint32_t state_color(mosaico_side_power_charge_state_t state)
{
    switch (state) {
    case MOSAICO_SIDE_POWER_STATE_CHARGING: return EDU_COL_GREEN;
    case MOSAICO_SIDE_POWER_STATE_DISCHARGING: return EDU_COL_AMBER;
    case MOSAICO_SIDE_POWER_STATE_FULL: return EDU_COL_CYAN;
    case MOSAICO_SIDE_POWER_STATE_NO_BATTERY: return EDU_COL_CORAL;
    default: return EDU_COL_MUTED;
    }
}

static void draw_chart(const power_snapshot_t *snap)
{
    static int32_t points[CHART_POINTS];
    for (unsigned i = 0; i < CHART_POINTS; ++i) points[i] = LV_CHART_POINT_NONE;
    const uint16_t desired = (uint16_t)snap->window_minutes * 12U;
    const uint16_t available = snap->history_count < desired ?
                               snap->history_count : desired;
    const uint16_t oldest = (uint16_t)((snap->history_head + HISTORY_CAPACITY - available) %
                                      HISTORY_CAPACITY);
    for (uint16_t i = 0; i < available; ++i) {
        const uint32_t window_pos = (uint32_t)(desired - available) + i;
        const uint16_t dst = (uint16_t)((window_pos * CHART_POINTS) / desired);
        if (dst < CHART_POINTS) {
            points[dst] = snap->history_mv[(oldest + i) % HISTORY_CAPACITY];
        }
    }
    lv_chart_set_series_values(s_chart, s_series, points, CHART_POINTS);
    if (snap->window_minutes == 10) {
        lv_label_set_text(s_range_lbl, "-10m                 -5m                  NOW");
    } else if (snap->window_minutes == 30) {
        lv_label_set_text(s_range_lbl, "-30m                -15m                  NOW");
    } else {
        lv_label_set_text(s_range_lbl, "-60m                -30m                  NOW");
    }
}

static void ui_timer_cb(lv_timer_t *timer)
{
    (void)timer;
    static power_snapshot_t snap;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    snap = s_snap;
    xSemaphoreGive(s_lock);

    char text[96];
    snprintf(text, sizeof(text), "%d.%03d V", snap.data.battery_mv / 1000,
             snap.data.battery_mv % 1000);
    lv_label_set_text(s_voltage_lbl, text);
    snprintf(text, sizeof(text), "%u%%", snap.data.level_percent);
    lv_label_set_text(s_level_lbl, text);
    lv_bar_set_value(s_level_bar, snap.data.level_percent, LV_ANIM_OFF);

    const char *chem = snap.data.battery_present ?
        mosaico_side_power_detected_chem_to_str(snap.data.detected_chemistry) : "NO BATTERY";
    lv_label_set_text(s_type_lbl, chem);
    const char *flow = mosaico_side_power_charge_state_to_str(snap.data.charge_state);
    lv_label_set_text(s_state_lbl, flow);
    lv_obj_set_style_text_color(s_state_lbl,
        lv_color_hex(state_color(snap.data.charge_state)), 0);
    snprintf(text, sizeof(text), "Slope  %+d mV/min", snap.data.slope_mv_per_min);
    lv_label_set_text(s_slope_lbl, text);
    snprintf(text, sizeof(text), "ADC %d mV  |  raw %d",
             snap.data.adc_mv, snap.data.adc_raw);
    lv_label_set_text(s_adc_lbl, text);
    snprintf(text, sizeof(text), "RANGE %u MIN", snap.window_minutes);
    lv_label_set_text(s_range_btn_lbl, text);
    for (int i = 0; i < 3; ++i) {
        lv_obj_set_style_bg_color(s_chem_btns[i],
            lv_color_hex(snap.selected_chem == i ? EDU_COL_CYAN : EDU_COL_BTN_DARK), 0);
    }
    draw_chart(&snap);
}

esp_err_t edu_mod_side_power_start(mosaico_module_mgr_slot_t slot, lv_obj_t *parent)
{
    if (s_worker || !parent) return ESP_ERR_INVALID_STATE;
    if (!s_lock) s_lock = xSemaphoreCreateMutex();
    if (!s_done) s_done = xSemaphoreCreateBinary();
    if (!s_lock || !s_done) return ESP_ERR_NO_MEM;

    mosaico_side_power_config_t cfg = MOSAICO_SIDE_POWER_DEFAULT_CONFIG();
    cfg.slot = slot;
    cfg.discovery_timeout_ms = 500;
    cfg.chemistry = MOSAICO_SIDE_POWER_CHEM_AUTO;
    esp_err_t ret = mosaico_side_power_open(&cfg, &s_handle);
    if (ret != ESP_OK) return ret;

    memset(&s_snap, 0, sizeof(s_snap));
    s_snap.selected_chem = MOSAICO_SIDE_POWER_CHEM_AUTO;
    s_snap.window_minutes = 10;
    s_req_range = false;
    s_req_chem = -1;

    edu_ui_add_back_btn(parent);
    lv_obj_t *title = edu_ui_make_label(parent, "SIDE POWER / BATTERY LAB", EDU_COL_TEXT,
                                         &lv_font_montserrat_20);
    lv_obj_set_pos(title, 96, 19);
    lv_obj_t *slot_lbl = edu_ui_make_label(parent,
        slot == MOSAICO_MODULE_MGR_SLOT_RIGHT ? "RIGHT / H1" : "LEFT / H2",
        EDU_COL_CYAN, &lv_font_montserrat_12);
    lv_obj_set_pos(slot_lbl, 388, 46);

    lv_obj_t *summary = edu_ui_make_card(parent, 16, 66, 218, 150);
    edu_ui_make_label(summary, "BATTERY TELEMETRY", EDU_COL_MUTED,
                      &lv_font_montserrat_12);
    s_voltage_lbl = edu_ui_make_label(summary, "0.000 V", EDU_COL_TEXT,
                                      &lv_font_montserrat_28);
    lv_obj_set_pos(s_voltage_lbl, 0, 30);
    s_level_lbl = edu_ui_make_label(summary, "0%", EDU_COL_CYAN,
                                    &lv_font_montserrat_20);
    lv_obj_align(s_level_lbl, LV_ALIGN_TOP_RIGHT, 0, 36);
    s_level_bar = lv_bar_create(summary);
    lv_obj_set_size(s_level_bar, 194, 14);
    lv_bar_set_range(s_level_bar, 0, 100);
    lv_obj_set_style_bg_color(s_level_bar, lv_color_hex(0x1C354C), LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_level_bar, lv_color_hex(EDU_COL_CYAN), LV_PART_INDICATOR);
    lv_obj_set_pos(s_level_bar, 0, 76);
    s_adc_lbl = edu_ui_make_label(summary, "ADC 0 mV | raw 0", EDU_COL_MUTED,
                                  &lv_font_montserrat_12);
    lv_obj_align(s_adc_lbl, LV_ALIGN_BOTTOM_LEFT, 0, 0);

    lv_obj_t *identify = edu_ui_make_card(parent, 246, 66, 218, 150);
    edu_ui_make_label(identify, "AUTO TYPE + POWER FLOW", EDU_COL_MUTED,
                      &lv_font_montserrat_12);
    s_type_lbl = edu_ui_make_label(identify, "DETECTING...", EDU_COL_TEXT,
                                   &lv_font_montserrat_16);
    lv_obj_set_pos(s_type_lbl, 0, 30);
    s_state_lbl = edu_ui_make_label(identify, "STANDBY", EDU_COL_AMBER,
                                    &lv_font_montserrat_20);
    lv_obj_set_pos(s_state_lbl, 0, 58);
    s_slope_lbl = edu_ui_make_label(identify, "Slope  +0 mV/min", EDU_COL_MUTED,
                                    &lv_font_montserrat_12);
    lv_obj_align(s_slope_lbl, LV_ALIGN_BOTTOM_LEFT, 0, 0);

    lv_obj_t *chart_card = edu_ui_make_card(parent, 16, 228, 448, 160);
    edu_ui_make_label(chart_card, "VOLTAGE HISTORY", EDU_COL_MUTED,
                      &lv_font_montserrat_12);
    edu_ui_make_btn(chart_card, "RANGE 10 MIN", EDU_COL_BTN_DARK,
                    300, -4, 124, 28, on_range, NULL, &s_range_btn_lbl);
    s_chart = lv_chart_create(chart_card);
    lv_obj_set_pos(s_chart, 0, 28);
    lv_obj_set_size(s_chart, 424, 92);
    lv_chart_set_type(s_chart, LV_CHART_TYPE_LINE);
    lv_chart_set_point_count(s_chart, CHART_POINTS);
    lv_chart_set_axis_range(s_chart, LV_CHART_AXIS_PRIMARY_Y, 1000, 4300);
    lv_chart_set_div_line_count(s_chart, 4, 6);
    lv_obj_set_style_bg_color(s_chart, lv_color_hex(EDU_COL_BG), 0);
    lv_obj_set_style_border_color(s_chart, lv_color_hex(EDU_COL_CARD_BORDER), 0);
    s_series = lv_chart_add_series(s_chart, lv_color_hex(EDU_COL_CYAN),
                                   LV_CHART_AXIS_PRIMARY_Y);
    lv_chart_set_all_values(s_chart, s_series, LV_CHART_POINT_NONE);
    s_range_lbl = edu_ui_make_label(chart_card,
        "-10m                 -5m                  NOW",
        EDU_COL_MUTED, &lv_font_montserrat_12);
    lv_obj_align(s_range_lbl, LV_ALIGN_BOTTOM_LEFT, 0, 0);

    lv_obj_t *modes = edu_ui_make_card(parent, 16, 400, 448, 64);
    edu_ui_make_label(modes, "CHEMISTRY", EDU_COL_MUTED, &lv_font_montserrat_12);
    static const char *const labels[] = {"AUTO", "LI-ION", "2x AA"};
    for (int i = 0; i < 3; ++i) {
        s_chem_btns[i] = edu_ui_make_btn(modes, labels[i],
                                         i == 0 ? EDU_COL_CYAN : EDU_COL_BTN_DARK,
                                         104 + i * 106, 0, 98, 42,
                                         on_chem, (void *)(intptr_t)i, NULL);
    }

    if (xTaskCreate(worker_task, "edu_side_pwr", 4096, NULL, 5, &s_worker) != pdPASS) {
        s_worker = NULL;
        (void)edu_close_driver(close_driver);
        return ESP_ERR_NO_MEM;
    }
    s_ui_timer = lv_timer_create(ui_timer_cb, 500, NULL);
    return ESP_OK;
}

void edu_mod_side_power_stop(void)
{
    if (s_ui_timer) {
        lv_timer_delete(s_ui_timer);
        s_ui_timer = NULL;
    }
    if (s_worker) {
        xTaskNotifyGive(s_worker);
        xSemaphoreTake(s_done, portMAX_DELAY);
        s_worker = NULL;
    }
}

esp_err_t mod_side_power_start(mosaico_module_mgr_slot_t slot, lv_obj_t *parent)
{
    return edu_mod_side_power_start(slot, parent);
}

void mod_side_power_stop(void)
{
    edu_mod_side_power_stop();
}
