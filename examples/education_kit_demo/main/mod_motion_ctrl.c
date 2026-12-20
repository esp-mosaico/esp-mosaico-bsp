/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: CC0-1.0
 */

#include <inttypes.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "edu_kit_common.h"
#include "mosaico_module_motion_ctrl.h"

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

#define SERVO_COUNT 4
#define MOTOR_COUNT 2


typedef enum {
    MOTOR_COAST = 0,
    MOTOR_FWD,
    MOTOR_REV,
    MOTOR_BRAKE,
} motor_action_t;

typedef enum {
    MOTOR_MA = 0,
    MOTOR_MB,
    MOTOR_BOTH,
} motor_selection_t;

typedef enum {
    SERVO_1 = 0,
    SERVO_2,
    SERVO_3,
    SERVO_4,
    SERVO_ALL,
} servo_selection_t;

typedef enum {
    SLOT_AUTO = 0,
    SLOT_LEFT,
    SLOT_RIGHT,
} slot_mode_t;

typedef struct {
    mosaico_module_mgr_slot_t slot;
    slot_mode_t slot_mode;
    motor_selection_t motor_selection;
    motor_action_t motor_action[MOTOR_COUNT];
    int motor_duty[MOTOR_COUNT];
    servo_selection_t servo_selection;
    int servo_angle[SERVO_COUNT];
    unsigned servo_output_mask;
    bool sweep;
    esp_err_t driver_status;
} motion_snapshot_t;

static SemaphoreHandle_t s_lock;
static SemaphoreHandle_t s_worker_done;
static atomic_bool s_running;
static atomic_bool s_req_slot_toggle;
static bool s_req_apply;
static bool s_req_stop_all;
static motion_snapshot_t s_snapshot;
static mosaico_motion_ctrl_handle_t s_driver;
static lv_timer_t *s_ui_timer;

static lv_obj_t *s_slot_label;
static lv_obj_t *s_motor_select_label;
static lv_obj_t *s_motor_info_label;
static lv_obj_t *s_servo_select_label;
static lv_obj_t *s_servo_slider;
static lv_obj_t *s_servo_us_label;
static lv_obj_t *s_sweep_button;
static lv_obj_t *s_sweep_label;
static lv_obj_t *s_preset_buttons[5];
static bool s_slider_dragging;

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
    lv_obj_set_style_radius(button, 11, 0);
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

static esp_err_t open_driver(mosaico_module_mgr_slot_t slot)
{
    mosaico_motion_ctrl_config_t config = MOSAICO_MOTION_CTRL_DEFAULT_CONFIG();
    config.slot = slot;
    /* This four-servo demo intentionally uses the two console-shared pins. */
    config.servo_enable_mask = MOSAICO_MOTION_CTRL_SERVO_ALL;
    config.discovery_timeout_ms = 500;
    esp_err_t err = mosaico_motion_ctrl_open(&config, &s_driver);
    if (err == ESP_OK) {
        mosaico_module_mgr_slot_t actual_slot = slot;
        if (mosaico_motion_ctrl_get_slot(s_driver, &actual_slot) == ESP_OK) {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_snapshot.slot = actual_slot;
            xSemaphoreGive(s_lock);
        }
        (void)mosaico_motion_ctrl_motor_stop_all(s_driver);
        xSemaphoreTake(s_lock, portMAX_DELAY);
        for (int i = 0; i < SERVO_COUNT; ++i) {
            if (!s_req_stop_all && (s_snapshot.servo_output_mask & (1U << i))) {
                (void)mosaico_motion_ctrl_servo_set_angle(s_driver, i, 90.0f);
                s_snapshot.servo_angle[i] = 90;
            }
        }
        xSemaphoreGive(s_lock);
    }
    return err;
}

static void stop_outputs(void)
{
    if (!s_driver) {
        return;
    }
    (void)mosaico_motion_ctrl_motor_stop_all(s_driver);
    for (int i = 0; i < SERVO_COUNT; ++i) {
        (void)mosaico_motion_ctrl_servo_set_pulse_us(s_driver, i, 0);
    }
}

static esp_err_t close_driver(void)
{
    if (!s_driver) return ESP_OK;
    esp_err_t ret = mosaico_motion_ctrl_close(s_driver);
    if (ret == ESP_OK) s_driver = NULL;
    return ret;
}

static void set_servo_targets(int angle)
{
    const unsigned mask = s_snapshot.servo_selection == SERVO_ALL ?
                          MOSAICO_MOTION_CTRL_SERVO_ALL : (1U << s_snapshot.servo_selection);
    for (int i = 0; i < SERVO_COUNT; ++i) {
        if (mask & (1U << i)) {
            s_snapshot.servo_angle[i] = angle;
        }
    }
    s_snapshot.servo_output_mask |= mask;
    s_req_apply = true;
}

static void apply_outputs(const motion_snapshot_t *snapshot)
{
    if (!s_driver) {
        return;
    }
    for (int i = 0; i < MOTOR_COUNT; ++i) {
        switch (snapshot->motor_action[i]) {
        case MOTOR_FWD:
            (void)mosaico_motion_ctrl_motor_set_speed(
                s_driver, (mosaico_motion_motor_t)i,
                (int16_t)(snapshot->motor_duty[i] * 10));
            break;
        case MOTOR_REV:
            (void)mosaico_motion_ctrl_motor_set_speed(
                s_driver, (mosaico_motion_motor_t)i,
                (int16_t)(-snapshot->motor_duty[i] * 10));
            break;
        case MOTOR_BRAKE:
            (void)mosaico_motion_ctrl_motor_brake(
                s_driver, (mosaico_motion_motor_t)i, true);
            break;
        case MOTOR_COAST:
        default:
            (void)mosaico_motion_ctrl_motor_brake(
                s_driver, (mosaico_motion_motor_t)i, false);
            break;
        }
    }
    for (int i = 0; i < SERVO_COUNT; ++i) {
        if (snapshot->servo_output_mask & (1U << i)) {
            (void)mosaico_motion_ctrl_servo_set_angle(
                s_driver, i, (float)snapshot->servo_angle[i]);
        }
    }
}

static void worker_task(void *arg)
{
    mosaico_module_mgr_slot_t slot = (mosaico_module_mgr_slot_t)(uintptr_t)arg;
    esp_err_t status = open_driver(slot);
    if (status != ESP_OK) edu_report_open_failure(status);
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (status != ESP_OK) {
        s_snapshot.slot = slot;
    }
    s_snapshot.driver_status = status;
    xSemaphoreGive(s_lock);

    int sweep_angle = 90;
    int sweep_direction = 3;
    while (s_running) {
        if (atomic_exchange(&s_req_slot_toggle, false)) {
            stop_outputs();
            const esp_err_t close_err = edu_close_driver(close_driver);
            if (close_err != ESP_OK) {
                edu_report_open_failure(close_err);
                goto done;
            }
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_snapshot.slot_mode = (slot_mode_t)((s_snapshot.slot_mode + 1) % 3);
            const slot_mode_t mode = s_snapshot.slot_mode;
            s_snapshot.motor_action[0] = MOTOR_COAST;
            s_snapshot.motor_action[1] = MOTOR_COAST;
            s_snapshot.sweep = false;
            for (int i = 0; i < SERVO_COUNT; ++i) {
                s_snapshot.servo_angle[i] = 90;
            }
            s_req_apply = false;
            sweep_angle = 90;
            sweep_direction = 3;
            xSemaphoreGive(s_lock);
            const mosaico_module_mgr_slot_t requested =
                mode == SLOT_LEFT ? MOSAICO_MODULE_MGR_SLOT_LEFT
                                  : (mode == SLOT_RIGHT
                                         ? MOSAICO_MODULE_MGR_SLOT_RIGHT
                                         : MOSAICO_MODULE_MGR_SLOT_AUTO);
            status = open_driver(requested);
            if (status != ESP_OK) edu_report_open_failure(status);
            xSemaphoreTake(s_lock, portMAX_DELAY);
            if (status != ESP_OK && requested != MOSAICO_MODULE_MGR_SLOT_AUTO) {
                s_snapshot.slot = requested;
            }
            s_snapshot.driver_status = status;
            xSemaphoreGive(s_lock);
        }

        xSemaphoreTake(s_lock, portMAX_DELAY);
        if (s_req_stop_all) {
            s_req_stop_all = false;
            s_req_apply = false;
            s_snapshot.motor_action[0] = MOTOR_COAST;
            s_snapshot.motor_action[1] = MOTOR_COAST;
            s_snapshot.sweep = false;
            s_snapshot.servo_output_mask = 0;
            stop_outputs();
        }
        if (s_snapshot.sweep) {
            sweep_angle += sweep_direction;
            if (sweep_angle >= 175) {
                sweep_angle = 175;
                sweep_direction = -3;
            } else if (sweep_angle <= 5) {
                sweep_angle = 5;
                sweep_direction = 3;
            }
            set_servo_targets(sweep_angle);
        }
        if (s_req_apply) {
            s_req_apply = false;
            apply_outputs(&s_snapshot);
        }
        xSemaphoreGive(s_lock);
        vTaskDelay(pdMS_TO_TICKS(30));
    }

    stop_outputs();
    (void)edu_close_driver(close_driver);
done:
    xSemaphoreGive(s_worker_done);
    vTaskDelete(NULL);
}

static void on_slot(lv_event_t *event) { (void)event; s_req_slot_toggle = true; }
static void on_stop_all(lv_event_t *event)
{
    (void)event;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_req_stop_all = true;
    xSemaphoreGive(s_lock);
}

static void on_motor_select(lv_event_t *event)
{
    (void)event;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_snapshot.motor_selection =
        (motor_selection_t)((s_snapshot.motor_selection + 1) % 3);
    xSemaphoreGive(s_lock);
}

static void on_motor_duty(lv_event_t *event)
{
    const int delta = (int)(intptr_t)lv_event_get_user_data(event);
    xSemaphoreTake(s_lock, portMAX_DELAY);
    int duty = s_snapshot.motor_duty[0] + delta;
    if (duty < 20) duty = 20;
    if (duty > 100) duty = 100;
    s_snapshot.motor_duty[0] = duty;
    s_snapshot.motor_duty[1] = duty;
    s_req_apply = true;
    xSemaphoreGive(s_lock);
}

static void on_motor_action(lv_event_t *event)
{
    const motor_action_t action =
        (motor_action_t)(uintptr_t)lv_event_get_user_data(event);
    xSemaphoreTake(s_lock, portMAX_DELAY);
    for (int i = 0; i < MOTOR_COUNT; ++i) {
        if (s_snapshot.motor_selection == MOTOR_BOTH ||
            (int)s_snapshot.motor_selection == i) {
            s_snapshot.motor_action[i] = action;
        }
    }
    s_req_apply = true;
    xSemaphoreGive(s_lock);
}

static void on_servo_select(lv_event_t *event)
{
    (void)event;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_snapshot.servo_selection =
        (servo_selection_t)((s_snapshot.servo_selection + 1) % 5);
    xSemaphoreGive(s_lock);
}

static void set_selected_servo_angle(int angle)
{
    if (angle < 0) angle = 0;
    if (angle > 180) angle = 180;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_snapshot.sweep = false;
    set_servo_targets(angle);
    xSemaphoreGive(s_lock);
}

static void on_servo_preset(lv_event_t *event)
{
    const int angle = (int)(intptr_t)lv_event_get_user_data(event);
    set_selected_servo_angle(angle);
    lv_slider_set_value(s_servo_slider, angle, LV_ANIM_OFF);
}

static void on_servo_slider(lv_event_t *event)
{
    const lv_event_code_t code = lv_event_get_code(event);
    if (code == LV_EVENT_PRESSED || code == LV_EVENT_PRESSING) {
        s_slider_dragging = true;
    } else if (code == LV_EVENT_RELEASED || code == LV_EVENT_PRESS_LOST) {
        s_slider_dragging = false;
    }
    if (code == LV_EVENT_VALUE_CHANGED || code == LV_EVENT_RELEASED) {
        set_selected_servo_angle((int)lv_slider_get_value(s_servo_slider));
    }
}

static void on_sweep(lv_event_t *event)
{
    (void)event;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_snapshot.sweep = !s_snapshot.sweep;
    xSemaphoreGive(s_lock);
}

static const char *action_name(motor_action_t action)
{
    switch (action) {
    case MOTOR_FWD: return "FWD";
    case MOTOR_REV: return "REV";
    case MOTOR_BRAKE: return "BRK";
    default: return "COAST";
    }
}

static void ui_timer_cb(lv_timer_t *timer)
{
    (void)timer;
    motion_snapshot_t snapshot;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    snapshot = s_snapshot;
    xSemaphoreGive(s_lock);

    char slot_text[20];
    snprintf(slot_text, sizeof(slot_text), "%s%s",
             snapshot.slot_mode == SLOT_AUTO ? "A:" : "",
             snapshot.slot == MOSAICO_MODULE_MGR_SLOT_LEFT
                 ? "LEFT(H2)" : "RIGHT(H1)");
    lv_label_set_text(s_slot_label, slot_text);

    char buffer[128];
    static const char *const motor_names[] = {"MOT: MA", "MOT: MB", "MOT: BOTH"};
    lv_label_set_text(s_motor_select_label, motor_names[snapshot.motor_selection]);
    snprintf(buffer, sizeof(buffer), "Duty %d%%  |  MA:%s  MB:%s",
             snapshot.motor_duty[0],
             action_name(snapshot.motor_action[0]),
             action_name(snapshot.motor_action[1]));
    lv_label_set_text(s_motor_info_label, buffer);

    static const char *const servo_names[] = {
        "SRV: S1", "SRV: S2", "SRV: S3", "SRV: S4", "SRV: ALL",
    };
    lv_label_set_text(s_servo_select_label, servo_names[snapshot.servo_selection]);

    const int selected_servo =
        snapshot.servo_selection == SERVO_ALL ? 0 : (int)snapshot.servo_selection;
    const int angle = snapshot.servo_angle[selected_servo];
    if (!s_slider_dragging) {
        lv_slider_set_value(s_servo_slider, angle, LV_ANIM_OFF);
    }
    const uint32_t pulse = 500U + ((uint32_t)angle * 2000U) / 180U;
    snprintf(buffer, sizeof(buffer), "%3d deg (%4" PRIu32 "us)  S1:%d S2:%d S3:%d S4:%d",
             angle, pulse, snapshot.servo_angle[0], snapshot.servo_angle[1],
             snapshot.servo_angle[2], snapshot.servo_angle[3]);
    lv_label_set_text(s_servo_us_label, buffer);
    static const int presets[5] = {0, 45, 90, 135, 180};
    for (int i = 0; i < 5; ++i) {
        lv_obj_set_style_bg_color(s_preset_buttons[i],
            lv_color_hex(!snapshot.sweep && angle == presets[i]
                         ? COL_CYAN : COL_BTN_DARK), 0);
    }
    lv_obj_set_style_bg_color(s_sweep_button,
        lv_color_hex(snapshot.sweep ? COL_GREEN : COL_BTN_DARK), 0);
    lv_label_set_text(s_sweep_label, snapshot.sweep ? "SWEEP ON" : "SWEEP");
}

esp_err_t edu_mod_motion_ctrl_start(mosaico_module_mgr_slot_t slot, lv_obj_t *parent)
{
    if (!parent || slot >= MOSAICO_MODULE_MGR_SLOT_COUNT || s_running) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!s_lock) s_lock = xSemaphoreCreateMutex();
    if (!s_worker_done) s_worker_done = xSemaphoreCreateBinary();
    if (!s_lock || !s_worker_done) return ESP_ERR_NO_MEM;

    memset(&s_snapshot, 0, sizeof(s_snapshot));
    s_snapshot.slot = slot;
    s_snapshot.slot_mode = SLOT_AUTO;
    s_snapshot.motor_selection = MOTOR_BOTH;
    s_snapshot.motor_duty[0] = 60;
    s_snapshot.motor_duty[1] = 60;
    s_snapshot.servo_selection = SERVO_ALL;
    s_snapshot.servo_output_mask = MOSAICO_MOTION_CTRL_SERVO_ALL;
    for (int i = 0; i < SERVO_COUNT; ++i) s_snapshot.servo_angle[i] = 90;
    s_slider_dragging = false;
    s_req_slot_toggle = s_req_apply = s_req_stop_all = false;

    add_back_button(parent);
    lv_obj_t *title = make_label(parent, "500 MOTOR/SERVO", COL_TEXT, &lv_font_montserrat_20);
    lv_obj_set_pos(title, 94, 19);
    make_button(parent, slot == MOSAICO_MODULE_MGR_SLOT_LEFT ? "A:LEFT(H2)" : "A:RIGHT(H1)",
                COL_BTN_DARK, 266, 14, 108, 34, on_slot, NULL, &s_slot_label);
    make_button(parent, "STOP!", COL_CORAL, 382, 14, 82, 34,
                on_stop_all, NULL, NULL);

    lv_obj_t *dc = make_card(parent, 16, 58, 448, 178);
    make_button(dc, "MOT: BOTH", COL_CYAN, 0, 0, 118, 34,
                on_motor_select, NULL, &s_motor_select_label);
    make_button(dc, "-15%", COL_BTN_DARK, 290, 0, 62, 34,
                on_motor_duty, (void *)(intptr_t)-15, NULL);
    make_button(dc, "+15%", COL_BTN_DARK, 360, 0, 62, 34,
                on_motor_duty, (void *)(intptr_t)15, NULL);
    s_motor_info_label = make_label(dc, "Duty 60%  |  MA:IDLE  MB:IDLE",
                                    COL_AMBER, &lv_font_montserrat_16);
    lv_obj_set_pos(s_motor_info_label, 0, 46);

    make_button(dc, "<< REV", COL_AMBER, 0, 84, 100, 62,
        on_motor_action, (void *)(uintptr_t)MOTOR_REV, NULL);
    make_button(dc, "COAST", COL_BTN_DARK, 108, 84, 100, 62,
        on_motor_action, (void *)(uintptr_t)MOTOR_COAST, NULL);
    make_button(dc, "BRAKE", COL_CORAL, 216, 84, 100, 62,
        on_motor_action, (void *)(uintptr_t)MOTOR_BRAKE, NULL);
    make_button(dc, "FWD >>", COL_GREEN, 324, 84, 100, 62,
        on_motor_action, (void *)(uintptr_t)MOTOR_FWD, NULL);

    lv_obj_t *servo = make_card(parent, 16, 246, 448, 218);
    make_button(servo, "SRV: ALL", COL_CYAN, 0, 0, 110, 34,
                on_servo_select, NULL, &s_servo_select_label);
    s_sweep_button = make_button(servo, "SWEEP", COL_PURPLE, 322, 0, 102, 34,
                                 on_sweep, NULL, &s_sweep_label);
    s_servo_us_label = make_label(
        servo, " 90 deg (1500us)  S1:90 S2:90 S3:90 S4:90",
        COL_TEXT, &lv_font_montserrat_14);
    lv_obj_set_pos(s_servo_us_label, 0, 46);
    s_servo_slider = lv_slider_create(servo);
    lv_obj_set_pos(s_servo_slider, 8, 82);
    lv_obj_set_size(s_servo_slider, 408, 20);
    lv_obj_set_ext_click_area(s_servo_slider, 16);
    lv_slider_set_range(s_servo_slider, 0, 180);
    lv_slider_set_value(s_servo_slider, 90, LV_ANIM_OFF);
    lv_obj_set_style_bg_color(s_servo_slider, lv_color_hex(0x1C354C), LV_PART_MAIN);
    lv_obj_set_style_bg_color(s_servo_slider, lv_color_hex(COL_CYAN), LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(s_servo_slider, lv_color_hex(COL_TEXT), LV_PART_KNOB);
    lv_obj_add_event_cb(s_servo_slider, on_servo_slider, LV_EVENT_ALL, NULL);
    static const int presets[5] = {0, 45, 90, 135, 180};
    static const char *const preset_labels[5] = {"0", "45", "90", "135", "180"};
    for (int i = 0; i < 5; ++i) {
        s_preset_buttons[i] = make_button(
            servo, preset_labels[i], i == 2 ? COL_CYAN : COL_BTN_DARK,
            i * 86, 128, 78, 54, on_servo_preset,
            (void *)(intptr_t)presets[i], NULL);
    }

    s_running = true;
    if (xTaskCreate(worker_task, "edu_motion", 4096, (void *)(uintptr_t)slot,
                    5, NULL) != pdPASS) {
        s_running = false;
        return ESP_ERR_NO_MEM;
    }
    s_ui_timer = lv_timer_create(ui_timer_cb, 80, NULL);
    return ESP_OK;
}

void edu_mod_motion_ctrl_stop(void)
{
    if (s_ui_timer) {
        lv_timer_delete(s_ui_timer);
        s_ui_timer = NULL;
    }
    if (s_running) {
        s_running = false;
        xSemaphoreTake(s_worker_done, portMAX_DELAY);
    }
}
