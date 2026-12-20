/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include "edu_kit_common.h"

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "mosaico_module_ir_env.h"

typedef enum {
    LOOP_IDLE = 0,
    LOOP_WAIT,
    LOOP_PASS,
    LOOP_FAIL,
} loop_state_t;

typedef struct {
    mosaico_module_mgr_slot_t slot;
    mosaico_ir_env_data_t env;
    bool sensor_ok;
    loop_state_t loop;
    uint32_t tx_count;
    uint32_t rx_count;
    uint16_t learned_pulses;
    char rx_text[64];
    char tx_text[64];
    esp_err_t last_error;
} ir_snapshot_t;

typedef struct {
    const char *name;
    uint8_t address;
    uint8_t command;
} ir_preset_t;

static const ir_preset_t s_presets[] = {
    {"AC PWR",  0x10, 0x01},
    {"TMP 24C", 0x10, 0x18},
    {"TMP 26C", 0x10, 0x1A},
    {"FAN HI",  0x10, 0x22},
};

static mosaico_ir_env_handle_t s_handle;
static SemaphoreHandle_t s_lock;
static SemaphoreHandle_t s_done;
static volatile bool s_running;
static volatile bool s_req_slot;
static volatile bool s_req_loop;
static volatile bool s_req_send;
static volatile bool s_req_replay;
static ir_snapshot_t s_snap;
static mosaico_ir_env_learned_code_t s_learned;
static uint8_t s_preset_index;

static lv_timer_t *s_ui_timer;
static lv_obj_t *s_slot_btn_lbl;
static lv_obj_t *s_aht_lbl;
static lv_obj_t *s_temp_lbl;
static lv_obj_t *s_hum_lbl;
static lv_obj_t *s_light_lbl;
static lv_obj_t *s_light_bar;
static lv_obj_t *s_light_mv_lbl;
static lv_obj_t *s_loop_lbl;
static lv_obj_t *s_rx_lbl;
static lv_obj_t *s_tx_lbl;
static lv_obj_t *s_send_btn_lbl;
static lv_obj_t *s_replay_btn;

static const char *slot_label(mosaico_module_mgr_slot_t slot)
{
    return slot == MOSAICO_MODULE_MGR_SLOT_RIGHT ? "RIGHT (H1)" : "LEFT (H2)";
}

static esp_err_t open_driver(mosaico_module_mgr_slot_t slot)
{
    mosaico_ir_env_config_t cfg = MOSAICO_IR_ENV_DEFAULT_CONFIG();
    cfg.slot = slot;
    cfg.discovery_timeout_ms = 500;
    cfg.allow_rx_during_tx = true;
    esp_err_t ret = mosaico_ir_env_open(&cfg, &s_handle);
    if (ret == ESP_OK) {
        (void)mosaico_ir_env_learn_start(s_handle);
    }
    return ret;
}

static void receive_frames(void)
{
    mosaico_ir_env_nec_frame_t frame = {0};
    while (mosaico_ir_env_receive_nec(s_handle, &frame, 0) == ESP_OK) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_snap.rx_count++;
        if (frame.is_repeat) {
            snprintf(s_snap.rx_text, sizeof(s_snap.rx_text), "RX NEC REPEAT");
        } else {
            snprintf(s_snap.rx_text, sizeof(s_snap.rx_text),
                     "RX NEC 0x%04X Cmd 0x%02X", frame.address, frame.command);
        }
        xSemaphoreGive(s_lock);
    }

    mosaico_ir_env_learned_code_t learned = {0};
    if (mosaico_ir_env_learn_poll(s_handle, &learned) == ESP_OK) {
        s_learned = learned;
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_snap.learned_pulses = learned.pulse_count;
        if (!learned.has_nec) {
            snprintf(s_snap.rx_text, sizeof(s_snap.rx_text),
                     "RX RAW %u pulses", learned.pulse_count);
            s_snap.rx_count++;
        }
        xSemaphoreGive(s_lock);
        (void)mosaico_ir_env_learn_start(s_handle);
    }
}

static esp_err_t close_driver(void)
{
    if (!s_handle) return ESP_OK;
    esp_err_t ret = mosaico_ir_env_close(s_handle);
    if (ret == ESP_OK) s_handle = NULL;
    return ret;
}

static void worker_task(void *arg)
{
    (void)arg;
    uint32_t tick = 0;
    uint8_t loop_sequence = 0x11;

    while (s_running) {
        if (s_req_slot) {
            s_req_slot = false;
            xSemaphoreTake(s_lock, portMAX_DELAY);
            const mosaico_module_mgr_slot_t old_slot = s_snap.slot;
            const mosaico_module_mgr_slot_t new_slot =
                old_slot == MOSAICO_MODULE_MGR_SLOT_LEFT ?
                MOSAICO_MODULE_MGR_SLOT_RIGHT : MOSAICO_MODULE_MGR_SLOT_LEFT;
            xSemaphoreGive(s_lock);
            const esp_err_t close_err = edu_close_driver(close_driver);
            if (close_err != ESP_OK) {
                edu_report_open_failure(close_err);
                goto done;
            }
            if (open_driver(new_slot) == ESP_OK) {
                xSemaphoreTake(s_lock, portMAX_DELAY);
                s_snap.slot = new_slot;
                xSemaphoreGive(s_lock);
            } else {
                const esp_err_t error = open_driver(old_slot);
                if (error != ESP_OK) {
                    edu_report_open_failure(error);
                    break;
                }
            }
        }

        if (s_req_loop) {
            s_req_loop = false;
            loop_sequence = (uint8_t)((loop_sequence + 1U) & 0x7FU);
            if (!loop_sequence) loop_sequence = 1;
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_snap.loop = LOOP_WAIT;
            snprintf(s_snap.tx_text, sizeof(s_snap.tx_text),
                     "TX Loop NEC 0xA5/0x%02X", loop_sequence);
            xSemaphoreGive(s_lock);
            mosaico_ir_env_loopback_result_t result = {0};
            (void)mosaico_ir_env_learn_cancel(s_handle);
            const esp_err_t ret = mosaico_ir_env_loopback_test(
                s_handle, 0xA5, loop_sequence, false, 250, &result);
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_snap.tx_count++;
            if (result.rx_received) s_snap.rx_count++;
            s_snap.loop = (ret == ESP_OK && result.rx_matched) ? LOOP_PASS : LOOP_FAIL;
            s_snap.last_error = ret;
            xSemaphoreGive(s_lock);
            (void)mosaico_ir_env_learn_start(s_handle);
        }

        if (s_req_send) {
            s_req_send = false;
            const ir_preset_t preset = s_presets[s_preset_index];
            s_preset_index = (uint8_t)((s_preset_index + 1U) %
                                      (sizeof(s_presets) / sizeof(s_presets[0])));
            const esp_err_t ret = mosaico_ir_env_send_nec(
                s_handle, preset.address, preset.command);
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_snap.last_error = ret;
            if (ret == ESP_OK) {
                s_snap.tx_count++;
                snprintf(s_snap.tx_text, sizeof(s_snap.tx_text),
                         "Sent %s (0x%02X)", preset.name, preset.command);
            }
            xSemaphoreGive(s_lock);
        }

        if (s_req_replay) {
            s_req_replay = false;
            const esp_err_t ret = s_learned.valid ?
                mosaico_ir_env_send_learned(s_handle, &s_learned) : ESP_ERR_INVALID_STATE;
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_snap.last_error = ret;
            if (ret == ESP_OK) {
                s_snap.tx_count++;
                snprintf(s_snap.tx_text, sizeof(s_snap.tx_text),
                         "Replayed %u pulses", s_learned.pulse_count);
            }
            xSemaphoreGive(s_lock);
        }

        receive_frames();
        if ((tick % 14U) == 0U) {
            mosaico_ir_env_data_t data = {0};
            const esp_err_t ret = mosaico_ir_env_read_sensors(s_handle, &data);
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_snap.last_error = ret;
            s_snap.sensor_ok = ret == ESP_OK;
            if (ret == ESP_OK) {
                s_snap.env = data;
            }
            xSemaphoreGive(s_lock);
        } else if ((tick % 2U) == 0U) {
            int mv = 0;
            uint8_t percent = 0;
            if (mosaico_ir_env_read_light(s_handle, &mv, &percent) == ESP_OK) {
                xSemaphoreTake(s_lock, portMAX_DELAY);
                s_snap.env.light_mv = mv;
                s_snap.env.light_percent = percent;
                xSemaphoreGive(s_lock);
            }
        }
        ++tick;
        vTaskDelay(pdMS_TO_TICKS(40));
    }

    if (s_handle) {
        (void)mosaico_ir_env_learn_cancel(s_handle);
        (void)edu_close_driver(close_driver);
    }
done:
    xSemaphoreGive(s_done);
    vTaskDelete(NULL);
}

static void on_slot(lv_event_t *e) { (void)e; s_req_slot = true; }
static void on_loop(lv_event_t *e) { (void)e; s_req_loop = true; }
static void on_send(lv_event_t *e) { (void)e; s_req_send = true; }
static void on_replay(lv_event_t *e) { (void)e; s_req_replay = true; }

static void ui_timer_cb(lv_timer_t *timer)
{
    (void)timer;
    ir_snapshot_t snap;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    snap = s_snap;
    xSemaphoreGive(s_lock);

    lv_label_set_text(s_slot_btn_lbl, slot_label(snap.slot));
    char text[112];
    if (snap.sensor_ok) {
        lv_label_set_text(s_aht_lbl, "AHT30 0x38 OK");
        lv_obj_set_style_text_color(s_aht_lbl, lv_color_hex(EDU_COL_GREEN), 0);
        const int temperature = (int)(snap.env.temperature_c * 10.0f);
        const int humidity = (int)(snap.env.humidity_rh * 10.0f);
        snprintf(text, sizeof(text), "%s%d.%d C", temperature < 0 ? "-" : "",
                 abs(temperature / 10), abs(temperature % 10));
        lv_label_set_text(s_temp_lbl, text);
        snprintf(text, sizeof(text), "RH %d.%d%%", humidity / 10, humidity % 10);
        lv_label_set_text(s_hum_lbl, text);
    } else {
        lv_label_set_text(s_aht_lbl, "AHT30 OFFLINE / CRC");
        lv_obj_set_style_text_color(s_aht_lbl, lv_color_hex(EDU_COL_CORAL), 0);
        lv_label_set_text(s_temp_lbl, "--.- C");
        lv_label_set_text(s_hum_lbl, "RH --.-%");
    }
    snprintf(text, sizeof(text), "%u%%", snap.env.light_percent);
    lv_label_set_text(s_light_lbl, text);
    lv_bar_set_value(s_light_bar, snap.env.light_percent, LV_ANIM_OFF);
    snprintf(text, sizeof(text), "%d mV | %.1f lx", snap.env.light_mv,
             (double)snap.env.light_lux_approx);
    lv_label_set_text(s_light_mv_lbl, text);

    static const char *const loop_text[] = {
        "LOOP: IDLE", "LOOP: WAIT", "LOOP: PASS", "LOOP: FAIL"
    };
    static const uint32_t loop_color[] = {
        EDU_COL_MUTED, EDU_COL_CYAN, EDU_COL_GREEN, EDU_COL_CORAL
    };
    lv_label_set_text(s_loop_lbl, loop_text[snap.loop]);
    lv_obj_set_style_text_color(s_loop_lbl, lv_color_hex(loop_color[snap.loop]), 0);
    lv_label_set_text(s_rx_lbl, snap.rx_text);
    snprintf(text, sizeof(text), "%s | TX:%" PRIu32 " RX:%" PRIu32,
             snap.tx_text, snap.tx_count, snap.rx_count);
    lv_label_set_text(s_tx_lbl, text);
    snprintf(text, sizeof(text), "SEND NEC\n(%s)", s_presets[s_preset_index].name);
    lv_label_set_text(s_send_btn_lbl, text);
    lv_obj_set_style_text_align(s_send_btn_lbl, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_bg_color(s_replay_btn,
        lv_color_hex(snap.learned_pulses ? EDU_COL_PURPLE : EDU_COL_BTN_DARK), 0);
}

esp_err_t edu_mod_ir_env_start(mosaico_module_mgr_slot_t slot, lv_obj_t *parent)
{
    if (s_running || !parent) return ESP_ERR_INVALID_STATE;
    if (!s_lock) s_lock = xSemaphoreCreateMutex();
    if (!s_done) s_done = xSemaphoreCreateBinary();
    if (!s_lock || !s_done) return ESP_ERR_NO_MEM;

    memset(&s_snap, 0, sizeof(s_snap));
    memset(&s_learned, 0, sizeof(s_learned));
    s_snap.slot = slot;
    strcpy(s_snap.rx_text, "Waiting for 38 kHz IR...");
    strcpy(s_snap.tx_text, "Ready");
    s_preset_index = 0;
    s_req_slot = false;
    s_req_loop = false;
    s_req_send = false;
    s_req_replay = false;
    esp_err_t ret = open_driver(slot);
    if (ret != ESP_OK) return ret;

    edu_ui_add_back_btn(parent);
    lv_obj_t *title = edu_ui_make_label(parent, "1000 IR & ENVIRONMENT", EDU_COL_TEXT,
                                         &lv_font_montserrat_20);
    lv_obj_set_pos(title, 96, 19);
    edu_ui_make_btn(parent, slot_label(slot), EDU_COL_BTN_DARK, 344, 14, 120, 34,
                    on_slot, NULL, &s_slot_btn_lbl);

    lv_obj_t *climate = edu_ui_make_card(parent, 16, 58, 218, 162);
    s_aht_lbl = edu_ui_make_label(climate, "PROBING AHT30...", EDU_COL_MUTED,
                                  &lv_font_montserrat_14);
    s_temp_lbl = edu_ui_make_label(climate, "--.- C", EDU_COL_TEXT,
                                   &lv_font_montserrat_28);
    lv_obj_set_pos(s_temp_lbl, 0, 44);
    s_hum_lbl = edu_ui_make_label(climate, "RH --.-%", EDU_COL_CYAN,
                                  &lv_font_montserrat_20);
    lv_obj_align(s_hum_lbl, LV_ALIGN_BOTTOM_LEFT, 0, 0);

    lv_obj_t *light = edu_ui_make_card(parent, 246, 58, 218, 162);
    edu_ui_make_label(light, "AMBIENT LIGHT", EDU_COL_MUTED, &lv_font_montserrat_14);
    s_light_lbl = edu_ui_make_label(light, "0%", EDU_COL_TEXT,
                                    &lv_font_montserrat_28);
    lv_obj_set_pos(s_light_lbl, 0, 40);
    s_light_bar = lv_bar_create(light);
    lv_obj_set_size(s_light_bar, 194, 12);
    lv_bar_set_range(s_light_bar, 0, 100);
    lv_obj_set_style_bg_color(s_light_bar, lv_color_hex(0x1C354C), LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_light_bar, lv_color_hex(EDU_COL_AMBER), LV_PART_INDICATOR);
    lv_obj_align(s_light_bar, LV_ALIGN_BOTTOM_LEFT, 0, -24);
    s_light_mv_lbl = edu_ui_make_label(light, "0 mV", EDU_COL_MUTED,
                                       &lv_font_montserrat_14);
    lv_obj_align(s_light_mv_lbl, LV_ALIGN_BOTTOM_LEFT, 0, 0);

    lv_obj_t *ir = edu_ui_make_card(parent, 16, 232, 448, 146);
    edu_ui_make_label(ir, "38 KHZ IR TRANSCEIVER", EDU_COL_MUTED,
                      &lv_font_montserrat_14);
    s_loop_lbl = edu_ui_make_label(ir, "LOOP: IDLE", EDU_COL_MUTED,
                                   &lv_font_montserrat_16);
    lv_obj_align(s_loop_lbl, LV_ALIGN_TOP_RIGHT, 0, 0);
    s_rx_lbl = edu_ui_make_label(ir, "Waiting for 38 kHz IR...", EDU_COL_TEXT,
                                 &lv_font_montserrat_20);
    lv_obj_set_pos(s_rx_lbl, 0, 36);
    lv_obj_set_width(s_rx_lbl, 424);
    lv_label_set_long_mode(s_rx_lbl, LV_LABEL_LONG_DOT);
    s_tx_lbl = edu_ui_make_label(ir, "Ready | TX:0 RX:0", EDU_COL_CYAN,
                                 &lv_font_montserrat_14);
    lv_obj_align(s_tx_lbl, LV_ALIGN_BOTTOM_LEFT, 0, 0);
    lv_obj_set_width(s_tx_lbl, 424);
    lv_label_set_long_mode(s_tx_lbl, LV_LABEL_LONG_DOT);

    edu_ui_make_btn(parent, "LOOPBACK", EDU_COL_GREEN, 16, 392, 140, 68,
                    on_loop, NULL, NULL);
    edu_ui_make_btn(parent, "SEND NEC\n(AC PWR)", EDU_COL_CYAN, 170, 392, 140, 68,
                    on_send, NULL, &s_send_btn_lbl);
    s_replay_btn = edu_ui_make_btn(parent, "REPLAY\nLEARNED", EDU_COL_BTN_DARK,
                                   324, 392, 140, 68, on_replay, NULL, NULL);

    s_running = true;
    if (xTaskCreate(worker_task, "edu_ir_env", 5120, NULL, 5, NULL) != pdPASS) {
        s_running = false;
        (void)edu_close_driver(close_driver);
        return ESP_ERR_NO_MEM;
    }
    s_ui_timer = lv_timer_create(ui_timer_cb, 90, NULL);
    return ESP_OK;
}

void edu_mod_ir_env_stop(void)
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

esp_err_t mod_ir_env_start(mosaico_module_mgr_slot_t slot, lv_obj_t *parent)
{
    return edu_mod_ir_env_start(slot, parent);
}

void mod_ir_env_stop(void)
{
    edu_mod_ir_env_stop();
}
