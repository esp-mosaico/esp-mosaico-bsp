/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include "edu_kit_common.h"

#include <inttypes.h>
#include <math.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "mosaico_module_drive_gen.h"

typedef enum {
    ACT_COAST = 0,
    ACT_FWD,
    ACT_REV,
    ACT_BRAKE,
} drive_action_t;

typedef struct {
    mosaico_module_mgr_slot_t slot;
    mosaico_drive_gen_telemetry_t telemetry;
    drive_action_t action;
    int duty_pct;
    esp_err_t last_error;
} drive_snapshot_t;

static mosaico_drive_gen_handle_t s_handle;
static SemaphoreHandle_t s_lock;
static SemaphoreHandle_t s_done;
static atomic_bool s_running;
static volatile bool s_req_slot;
static volatile bool s_req_zero;
static volatile bool s_req_apply;
static volatile int s_target_mode = MOSAICO_DRIVE_GEN_MODE_HARVEST;
static volatile int s_target_action = ACT_COAST;
static volatile int s_target_duty = 60;
static drive_snapshot_t s_snap;

static lv_timer_t *s_ui_timer;
static lv_obj_t *s_slot_btn_lbl;
static lv_obj_t *s_harv_lbl;
static lv_obj_t *s_vbuf_lbl;
static lv_obj_t *s_energy_lbl;
static lv_obj_t *s_vbuf_bar;
static lv_obj_t *s_charge_lbl;
static lv_obj_t *s_cps_lbl;
static lv_obj_t *s_cnt_lbl;
static lv_obj_t *s_btn_harv;
static lv_obj_t *s_btn_drive;
static lv_obj_t *s_duty_lbl;
static lv_obj_t *s_action_btns[4];

static const char *slot_label(mosaico_module_mgr_slot_t slot)
{
    return slot == MOSAICO_MODULE_MGR_SLOT_RIGHT ? "RIGHT (H1)" : "LEFT (H2)";
}

static esp_err_t open_driver(mosaico_module_mgr_slot_t slot)
{
    mosaico_drive_gen_config_t cfg = MOSAICO_DRIVE_GEN_DEFAULT_CONFIG();
    cfg.slot = slot;
    cfg.discovery_timeout_ms = 500;
    return mosaico_drive_gen_open(&cfg, &s_handle);
}

static esp_err_t apply_output(void)
{
    const mosaico_drive_gen_mode_t mode = (mosaico_drive_gen_mode_t)s_target_mode;
    const drive_action_t action = (drive_action_t)s_target_action;
    const int duty = s_target_duty;
    esp_err_t ret;

    if (mode == MOSAICO_DRIVE_GEN_MODE_HARVEST) {
        ret = mosaico_drive_gen_set_mode(s_handle, MOSAICO_DRIVE_GEN_MODE_HARVEST);
    } else if (action == ACT_BRAKE) {
        ret = mosaico_drive_gen_brake(s_handle, true);
    } else {
        (void)mosaico_drive_gen_brake(s_handle, false);
        const int16_t permille = action == ACT_FWD ? duty * 10 :
                                 action == ACT_REV ? -duty * 10 : 0;
        ret = mosaico_drive_gen_set_drive(s_handle, permille);
    }
    return ret;
}

static esp_err_t close_driver(void)
{
    if (!s_handle) return ESP_OK;
    esp_err_t ret = mosaico_drive_gen_close(s_handle);
    if (ret == ESP_OK) s_handle = NULL;
    return ret;
}

static void worker_task(void *arg)
{
    (void)arg;
    while (s_running) {
        if (s_req_slot) {
            s_req_slot = false;
            xSemaphoreTake(s_lock, portMAX_DELAY);
            const mosaico_module_mgr_slot_t old_slot = s_snap.slot;
            const mosaico_module_mgr_slot_t new_slot =
                old_slot == MOSAICO_MODULE_MGR_SLOT_LEFT ?
                MOSAICO_MODULE_MGR_SLOT_RIGHT : MOSAICO_MODULE_MGR_SLOT_LEFT;
            xSemaphoreGive(s_lock);
            s_target_mode = MOSAICO_DRIVE_GEN_MODE_HARVEST;
            s_target_action = ACT_COAST;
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
        if (s_req_zero) {
            s_req_zero = false;
            (void)mosaico_drive_gen_reset_encoder(s_handle);
        }
        if (s_req_apply) {
            s_req_apply = false;
            const esp_err_t ret = apply_output();
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_snap.last_error = ret;
            s_snap.action = (drive_action_t)s_target_action;
            s_snap.duty_pct = s_target_duty;
            xSemaphoreGive(s_lock);
        }

        mosaico_drive_gen_telemetry_t data = {0};
        const esp_err_t ret = s_handle ? mosaico_drive_gen_read(s_handle, &data) :
                                        ESP_ERR_INVALID_STATE;
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_snap.last_error = ret;
        if (ret == ESP_OK) {
            s_snap.telemetry = data;
        }
        xSemaphoreGive(s_lock);
        vTaskDelay(pdMS_TO_TICKS(80));
    }

    (void)edu_close_driver(close_driver);
done:
    xSemaphoreGive(s_done);
    vTaskDelete(NULL);
}

static void on_slot(lv_event_t *e) { (void)e; s_req_slot = true; }
static void on_zero(lv_event_t *e) { (void)e; s_req_zero = true; }
static void on_mode(lv_event_t *e)
{
    s_target_mode = (int)(intptr_t)lv_event_get_user_data(e);
    if (s_target_mode == MOSAICO_DRIVE_GEN_MODE_HARVEST) s_target_action = ACT_COAST;
    s_req_apply = true;
}
static void on_duty(lv_event_t *e)
{
    int duty = s_target_duty + (int)(intptr_t)lv_event_get_user_data(e);
    if (duty < 20) duty = 20;
    if (duty > 100) duty = 100;
    s_target_duty = duty;
    s_req_apply = true;
}
static void on_action(lv_event_t *e)
{
    s_target_action = (int)(intptr_t)lv_event_get_user_data(e);
    if (s_target_action != ACT_COAST) {
        s_target_mode = MOSAICO_DRIVE_GEN_MODE_DRIVE;
    }
    s_req_apply = true;
}

static void ui_timer_cb(lv_timer_t *timer)
{
    (void)timer;
    drive_snapshot_t snap;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    snap = s_snap;
    xSemaphoreGive(s_lock);

    lv_label_set_text(s_slot_btn_lbl, slot_label(snap.slot));
    const mosaico_drive_gen_telemetry_t *t = &snap.telemetry;
    char text[96];
    snprintf(text, sizeof(text), "%d.%02d V", t->vbuf_mv / 1000,
             (t->vbuf_mv % 1000) / 10);
    lv_label_set_text(s_vbuf_lbl, text);
    snprintf(text, sizeof(text), "%lu.%03lu J", (unsigned long)(t->stored_energy_mj / 1000U),
             (unsigned long)(t->stored_energy_mj % 1000U));
    lv_label_set_text(s_energy_lbl, text);
    lv_bar_set_value(s_vbuf_bar, t->vbuf_mv > 5300 ? 5300 : t->vbuf_mv, LV_ANIM_OFF);

    uint32_t color = EDU_COL_CYAN;
    const char *state = "DRIVE ISOLATED";
    if (t->mode == MOSAICO_DRIVE_GEN_MODE_HARVEST) {
        if (t->vbuf_mv >= 5150) {
            color = EDU_COL_CORAL; state = "CLAMP ~5.25V";
        } else if (t->vbuf_mv >= 2000) {
            color = EDU_COL_GREEN; state = "5.1V BOOST ON";
        } else {
            color = EDU_COL_AMBER; state = "CHARGING <2.0V";
        }
    }
    lv_label_set_text(s_harv_lbl, state);
    lv_obj_set_style_text_color(s_harv_lbl, lv_color_hex(color), 0);
    lv_obj_set_style_bg_color(s_vbuf_bar, lv_color_hex(color), LV_PART_INDICATOR);
    snprintf(text, sizeof(text), "CAP %u%%  |  %.1f RPM",
             t->cap_charge_percent, (double)t->shaft_rpm);
    lv_label_set_text(s_charge_lbl, text);
    snprintf(text, sizeof(text), "%.0f cps", fabsf(t->speed_cps));
    lv_label_set_text(s_cps_lbl, text);
    snprintf(text, sizeof(text), "Cnt:%+" PRId64 "  AB:%u%u",
             t->encoder_count, t->hall_a_level, t->hall_b_level);
    lv_label_set_text(s_cnt_lbl, text);

    const bool harvest = t->mode == MOSAICO_DRIVE_GEN_MODE_HARVEST;
    lv_obj_set_style_bg_color(s_btn_harv,
        lv_color_hex(harvest ? EDU_COL_GREEN : EDU_COL_BTN_DARK), 0);
    lv_obj_set_style_bg_color(s_btn_drive,
        lv_color_hex(!harvest ? EDU_COL_AMBER : EDU_COL_BTN_DARK), 0);
    snprintf(text, sizeof(text), "PWM Duty %d%%", snap.duty_pct);
    lv_label_set_text(s_duty_lbl, text);
    static const drive_action_t order[] = {ACT_REV, ACT_COAST, ACT_BRAKE, ACT_FWD};
    for (int i = 0; i < 4; ++i) {
        const bool active = (!harvest && snap.action == order[i]) ||
                            (harvest && order[i] == ACT_COAST);
        lv_obj_set_style_bg_color(s_action_btns[i],
            lv_color_hex(active ? EDU_COL_CYAN : EDU_COL_BTN_DARK), 0);
    }
}

esp_err_t edu_mod_drive_gen_start(mosaico_module_mgr_slot_t slot, lv_obj_t *parent)
{
    if (s_running || !parent) return ESP_ERR_INVALID_STATE;
    if (!s_lock) s_lock = xSemaphoreCreateMutex();
    if (!s_done) s_done = xSemaphoreCreateBinary();
    if (!s_lock || !s_done) return ESP_ERR_NO_MEM;

    memset(&s_snap, 0, sizeof(s_snap));
    s_snap.slot = slot;
    s_snap.action = ACT_COAST;
    s_snap.duty_pct = 60;
    s_target_mode = MOSAICO_DRIVE_GEN_MODE_HARVEST;
    s_target_action = ACT_COAST;
    s_target_duty = 60;
    s_req_slot = false;
    s_req_zero = false;
    s_req_apply = false;
    esp_err_t ret = open_driver(slot);
    if (ret != ESP_OK) return ret;

    edu_ui_add_back_btn(parent);
    lv_obj_t *title = edu_ui_make_label(parent, "900 DRIVE & GENERATE", EDU_COL_TEXT,
                                         &lv_font_montserrat_20);
    lv_obj_set_pos(title, 96, 19);
    edu_ui_make_btn(parent, slot_label(slot), EDU_COL_BTN_DARK, 344, 14, 120, 34,
                    on_slot, NULL, &s_slot_btn_lbl);

    lv_obj_t *cap = edu_ui_make_card(parent, 16, 58, 218, 174);
    edu_ui_make_label(cap, "0.47F SUPERCAP", EDU_COL_MUTED, &lv_font_montserrat_14);
    s_harv_lbl = edu_ui_make_label(cap, "CHARGING <2.0V", EDU_COL_AMBER,
                                   &lv_font_montserrat_14);
    lv_obj_set_pos(s_harv_lbl, 0, 20);
    s_vbuf_lbl = edu_ui_make_label(cap, "0.00 V", EDU_COL_TEXT, &lv_font_montserrat_28);
    lv_obj_set_pos(s_vbuf_lbl, 0, 44);
    s_energy_lbl = edu_ui_make_label(cap, "0.000 J", EDU_COL_CYAN,
                                     &lv_font_montserrat_16);
    lv_obj_set_pos(s_energy_lbl, 0, 82);
    s_vbuf_bar = lv_bar_create(cap);
    lv_obj_set_size(s_vbuf_bar, 194, 12);
    lv_bar_set_range(s_vbuf_bar, 0, 5300);
    lv_obj_set_style_bg_color(s_vbuf_bar, lv_color_hex(0x1C354C), LV_PART_MAIN);
    lv_obj_align(s_vbuf_bar, LV_ALIGN_BOTTOM_LEFT, 0, -22);
    s_charge_lbl = edu_ui_make_label(cap, "CAP 0%", EDU_COL_MUTED,
                                     &lv_font_montserrat_14);
    lv_obj_align(s_charge_lbl, LV_ALIGN_BOTTOM_LEFT, 0, 0);

    lv_obj_t *enc = edu_ui_make_card(parent, 246, 58, 218, 174);
    edu_ui_make_label(enc, "HALL ENCODER", EDU_COL_MUTED, &lv_font_montserrat_14);
    edu_ui_make_btn(enc, "ZERO", EDU_COL_CORAL, 134, -2, 62, 28,
                    on_zero, NULL, NULL);
    s_cps_lbl = edu_ui_make_label(enc, "0 cps", EDU_COL_TEXT, &lv_font_montserrat_28);
    lv_obj_set_pos(s_cps_lbl, 0, 48);
    s_cnt_lbl = edu_ui_make_label(enc, "Cnt: +0", EDU_COL_CYAN,
                                  &lv_font_montserrat_20);
    lv_obj_align(s_cnt_lbl, LV_ALIGN_BOTTOM_LEFT, 0, 0);

    lv_obj_t *ctrl = edu_ui_make_card(parent, 16, 244, 448, 220);
    s_btn_harv = edu_ui_make_btn(ctrl, "HARVEST (GEN 5V)", EDU_COL_GREEN,
                                 0, 0, 206, 48, on_mode,
                                 (void *)(intptr_t)MOSAICO_DRIVE_GEN_MODE_HARVEST, NULL);
    s_btn_drive = edu_ui_make_btn(ctrl, "DRIVE (H-BRIDGE)", EDU_COL_BTN_DARK,
                                  218, 0, 206, 48, on_mode,
                                  (void *)(intptr_t)MOSAICO_DRIVE_GEN_MODE_DRIVE, NULL);
    edu_ui_make_btn(ctrl, "-10%", EDU_COL_BTN_DARK, 0, 62, 72, 42,
                    on_duty, (void *)(intptr_t)-10, NULL);
    s_duty_lbl = edu_ui_make_label(ctrl, "PWM Duty 60%", EDU_COL_TEXT,
                                   &lv_font_montserrat_16);
    lv_obj_align(s_duty_lbl, LV_ALIGN_TOP_MID, 0, 72);
    edu_ui_make_btn(ctrl, "+10%", EDU_COL_BTN_DARK, 352, 62, 72, 42,
                    on_duty, (void *)(intptr_t)10, NULL);
    static const char *const labels[] = {"<< REV", "COAST", "BRAKE", "FWD >>"};
    static const drive_action_t actions[] = {ACT_REV, ACT_COAST, ACT_BRAKE, ACT_FWD};
    for (int i = 0; i < 4; ++i) {
        s_action_btns[i] = edu_ui_make_btn(ctrl, labels[i], EDU_COL_BTN_DARK,
                                           i * 108, 120, 100, 68,
                                           on_action, (void *)(intptr_t)actions[i], NULL);
    }

    s_running = true;
    if (xTaskCreate(worker_task, "edu_drive", 4096, NULL, 5, NULL) != pdPASS) {
        s_running = false;
        (void)edu_close_driver(close_driver);
        return ESP_ERR_NO_MEM;
    }
    s_ui_timer = lv_timer_create(ui_timer_cb, 90, NULL);
    return ESP_OK;
}

void edu_mod_drive_gen_stop(void)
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

esp_err_t mod_drive_gen_start(mosaico_module_mgr_slot_t slot, lv_obj_t *parent)
{
    return edu_mod_drive_gen_start(slot, parent);
}

void mod_drive_gen_stop(void)
{
    edu_mod_drive_gen_stop();
}
