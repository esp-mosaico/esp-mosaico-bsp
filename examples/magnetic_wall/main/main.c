/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include <inttypes.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "bsp/button.h"
#include "bsp/esp_mosaico.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "mosaico_wall_link.h"
#include "mosaico_wall_touch.h"
#include "nvs_flash.h"
#include "sdkconfig.h"

#define ESPNOW_CHANNEL CONFIG_MAGNETIC_WALL_ESPNOW_CHANNEL
#define TICK_MS 10
#define PULSE_MS 1200
#define CAL_NOTICE_US 3500000LL
#define BUZZ_PERCENT 60
#define BUZZ_ATTACH_MS 40
#define BUZZ_CAL_OK_MS 120
#define BUZZ_CAL_FAIL_MS 450
#define BOOT_DOUBLE_WINDOW_MS 450U
#define SNAPSHOT_INTERVAL_US 250000LL
#define CORNER 64
#define GLOW 10
#define TEXT_INSET 28
#define COLOR_PAPER 0xF2EAD8
#define COLOR_INK 0x2B2622
#define COLOR_TOUCHING 0xE8A33A
#define COLOR_JOINED 0x3FA34D
#define COLOR_PROMPT 0x2F6FD6

static const char *TAG = "magnetic_wall";
enum { GLOW_OFF = 0, GLOW_TOUCHING, GLOW_JOINED };

typedef struct {
    mosaico_wall_link_handle_t link;
    mosaico_wall_touch_t touch;
    lv_indev_t *indev;
    esp_timer_handle_t motor_off;
    bool motor_ok, cal_notice_active;
    int64_t next_snapshot_us;
    uint8_t joined, touching, screens, glow_mode[4];
    mosaico_wall_cal_state_t calibration, cal_notice;
    int64_t cal_notice_until_us;
    mosaico_edge_t prompt;
    lv_opa_t glow_opa[4];
    lv_obj_t *glow[4], *id_label, *status, *prompt_label;
} app_t;

static app_t s_app;

static void motor_off_cb(void *arg) { (void)arg; (void)bsp_motor_set(false); }

static void app_buzz(app_t *a, uint8_t pct, uint32_t ms)
{
    if (!a->motor_ok || !ms) return;
    mosaico_wall_link_mute_tilt(a->link, ms);
    if (bsp_motor_set_strength(pct) == ESP_OK) {
        const uint64_t us = (uint64_t)ms * 1000ULL;
        esp_err_t err = esp_timer_restart(a->motor_off, us);
        if (err == ESP_ERR_INVALID_STATE) err = esp_timer_start_once(a->motor_off, us);
        if (err != ESP_OK) (void)bsp_motor_set(false);
    }
}

static void boot_double_click(void *button, void *context)
{
    (void)button;
    /* The button timer runs independently of LVGL. Only wake the sampler here. */
    (void)mosaico_wall_link_start_zero_calibration(context);
}

static esp_err_t start_boot_button(mosaico_wall_link_handle_t link)
{
    const button_config_t cfg = { .short_press_time = BOOT_DOUBLE_WINDOW_MS, .long_press_time = 1000 };
    const button_gpio_config_t gpio = { .gpio_num = BSP_BUTTON_BOOT_GPIO, .active_level = BSP_BUTTON_ACTIVE_LEVEL };
    button_handle_t button = NULL;
    esp_err_t err = iot_button_new_gpio_device(&cfg, &gpio, &button);
    if (err != ESP_OK) return err;
    err = iot_button_register_cb(button, BUTTON_DOUBLE_CLICK, NULL, boot_double_click, link);
    if (err != ESP_OK) (void)iot_button_delete(button);
    return err;
}

static lv_obj_t *make_glow(lv_obj_t *parent, int idx)
{
    static const lv_align_t k_align[4] = { LV_ALIGN_TOP_MID, LV_ALIGN_RIGHT_MID, LV_ALIGN_BOTTOM_MID, LV_ALIGN_LEFT_MID };
    lv_obj_t *bar = lv_obj_create(parent);
    lv_obj_remove_style_all(bar);
    lv_obj_set_style_bg_opa(bar, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(bar, GLOW / 2, 0);
    const bool across = idx == 0 || idx == 2;
    lv_obj_set_size(bar, across ? BSP_LCD_H_RES - 2 * CORNER : GLOW, across ? GLOW : BSP_LCD_V_RES - 2 * CORNER);
    lv_obj_align(bar, k_align[idx], 0, 0);
    lv_obj_add_flag(bar, LV_OBJ_FLAG_HIDDEN);
    return bar;
}

static void ui_create(app_t *a, uint16_t id)
{
    lv_obj_t *scr = lv_screen_active();
    lv_obj_set_style_bg_color(scr, lv_color_hex(COLOR_PAPER), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);
    lv_obj_remove_flag(scr, LV_OBJ_FLAG_SCROLLABLE);
    for (int e = 0; e < 4; ++e) a->glow[e] = make_glow(scr, e);

    a->id_label = lv_label_create(scr);
    lv_obj_set_style_text_font(a->id_label, &lv_font_montserrat_48, 0);
    lv_obj_set_style_text_color(a->id_label, lv_color_hex(COLOR_INK), 0);
    lv_label_set_text_fmt(a->id_label, "%04X", (unsigned)id);
    lv_obj_align(a->id_label, LV_ALIGN_CENTER, 0, -24);

    a->status = lv_label_create(scr);
    lv_obj_set_width(a->status, BSP_LCD_H_RES - 2 * CORNER);
    lv_obj_set_style_text_align(a->status, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(a->status, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(a->status, lv_color_hex(COLOR_INK), 0);
    lv_label_set_long_mode(a->status, LV_LABEL_LONG_WRAP);
    lv_obj_align(a->status, LV_ALIGN_CENTER, 0, 48);

    a->prompt_label = lv_label_create(scr);
    lv_obj_set_style_text_font(a->prompt_label, &lv_font_montserrat_28, 0);
    lv_obj_set_style_text_color(a->prompt_label, lv_color_hex(COLOR_PROMPT), 0);
    lv_obj_add_flag(a->prompt_label, LV_OBJ_FLAG_HIDDEN);
}

static void ui_status(app_t *a)
{
    if (a->cal_notice_active && a->cal_notice == MOSAICO_WALL_CAL_READY) {
        lv_label_set_text(a->status, "Zero point saved");
    } else if (a->cal_notice_active && a->cal_notice == MOSAICO_WALL_CAL_FAILED) {
        lv_label_set_text(a->status, "Zero point not saved. Check that the screen is alone and still, and shared storage has space.");
    } else if (a->cal_notice_active && a->cal_notice == MOSAICO_WALL_CAL_DIFFERS) {
        lv_label_set_text(a->status, "If this screen is alone, double-click BOOT again to confirm.");
    } else if (a->calibration == MOSAICO_WALL_CAL_MEASURING) {
        lv_label_set_text(a->status, "Calibrating... Separate screens and keep still.");
    } else if (a->calibration == MOSAICO_WALL_CAL_CALIBRATING) {
        lv_label_set_text(a->status, "No zero point: lay this screen down alone, then double-click BOOT");
    } else if (a->screens > 1) {
        lv_label_set_text_fmt(a->status, "%u screens in this wall", (unsigned)a->screens);
    } else {
        lv_label_set_text(a->status, "1 screen. Double-click BOOT to calibrate.");
    }
}

static void ui_prompt(app_t *a, mosaico_edge_t edge)
{
    if (edge == a->prompt) return;
    a->prompt = edge;
    if (edge < MOSAICO_EDGE_TOP || edge > MOSAICO_EDGE_LEFT) { lv_obj_add_flag(a->prompt_label, LV_OBJ_FLAG_HIDDEN); return; }
    static const char *const k_text[4] = { LV_SYMBOL_UP " swipe", "swipe " LV_SYMBOL_RIGHT, LV_SYMBOL_DOWN " swipe", LV_SYMBOL_LEFT " swipe" };
    static const lv_align_t k_align[4] = { LV_ALIGN_TOP_MID, LV_ALIGN_RIGHT_MID, LV_ALIGN_BOTTOM_MID, LV_ALIGN_LEFT_MID };
    static const int8_t k_dx[4] = { 0, -TEXT_INSET, 0, TEXT_INSET }, k_dy[4] = { TEXT_INSET, 0, -TEXT_INSET, 0 };
    const int idx = (int)edge - (int)MOSAICO_EDGE_TOP;
    lv_label_set_text(a->prompt_label, k_text[idx]);
    lv_obj_align(a->prompt_label, k_align[idx], k_dx[idx], k_dy[idx]);
    lv_obj_remove_flag(a->prompt_label, LV_OBJ_FLAG_HIDDEN);
}

static void ui_glow(app_t *a, int64_t now_us)
{
    const uint32_t t = (uint32_t)(now_us / 1000 % PULSE_MS), tri = t < PULSE_MS / 2 ? t : PULSE_MS - t;
    const lv_opa_t pulse = (lv_opa_t)(64U + 191U * tri / (PULSE_MS / 2));
    for (int e = 0; e < 4; ++e) {
        const uint8_t bit = MOSAICO_WALL_EDGE_MASK((mosaico_edge_t)(MOSAICO_EDGE_TOP + e));
        const uint8_t mode = (a->joined & bit) ? GLOW_JOINED : (a->touching & bit) ? GLOW_TOUCHING : GLOW_OFF;
        const lv_opa_t opa = mode == GLOW_JOINED ? LV_OPA_COVER : mode == GLOW_TOUCHING ? pulse : LV_OPA_TRANSP;
        if (mode == a->glow_mode[e] && opa == a->glow_opa[e]) continue;
        if (mode != a->glow_mode[e]) {
            if (mode == GLOW_OFF) lv_obj_add_flag(a->glow[e], LV_OBJ_FLAG_HIDDEN);
            else {
                lv_obj_set_style_bg_color(a->glow[e], lv_color_hex(mode == GLOW_JOINED ? COLOR_JOINED : COLOR_TOUCHING), 0);
                lv_obj_remove_flag(a->glow[e], LV_OBJ_FLAG_HIDDEN);
            }
            a->glow_mode[e] = mode;
        }
        if (mode != GLOW_OFF && opa != a->glow_opa[e]) lv_obj_set_style_opa(a->glow[e], opa, 0);
        a->glow_opa[e] = opa;
    }
}

static void drain_link(app_t *a, int64_t now_us)
{
    mosaico_wall_event_t evt;
    bool status = false, topology = false;
    while (mosaico_wall_link_receive(a->link, &evt, 0)) {
        switch (evt.type) {
        case MOSAICO_WALL_EVENT_ATTACHED:
            if (evt.data.neighbor.local_edge >= MOSAICO_EDGE_TOP && evt.data.neighbor.local_edge <= MOSAICO_EDGE_LEFT) {
                ESP_LOGI(TAG, "joined on %s to %012" PRIx64,
                         mosaico_edge_to_string(evt.data.neighbor.local_edge), evt.data.neighbor.peer_id);
                if (a->calibration != MOSAICO_WALL_CAL_MEASURING) app_buzz(a, BUZZ_PERCENT, BUZZ_ATTACH_MS);
            }
            break;
        case MOSAICO_WALL_EVENT_DETACHED:
            if (evt.data.neighbor.local_edge >= MOSAICO_EDGE_TOP && evt.data.neighbor.local_edge <= MOSAICO_EDGE_LEFT) {
                ESP_LOGI(TAG, "left on %s by %012" PRIx64,
                         mosaico_edge_to_string(evt.data.neighbor.local_edge), evt.data.neighbor.peer_id);
            }
            break;
        case MOSAICO_WALL_EVENT_TOPOLOGY:
            topology = true;
            break;
        case MOSAICO_WALL_EVENT_CALIBRATION: {
            const mosaico_wall_cal_state_t st = evt.data.calibration.state;
            if (st == MOSAICO_WALL_CAL_FAILED || st == MOSAICO_WALL_CAL_DIFFERS) {
                a->cal_notice_active = true;
                a->cal_notice = st;
                a->cal_notice_until_us = now_us + (st == MOSAICO_WALL_CAL_DIFFERS ? 15000000LL : CAL_NOTICE_US);
                app_buzz(a, BUZZ_PERCENT, BUZZ_CAL_FAIL_MS);
            } else {
                if (!a->cal_notice_active && a->calibration == MOSAICO_WALL_CAL_MEASURING && st == MOSAICO_WALL_CAL_READY) {
                    a->cal_notice_active = true;
                    a->cal_notice = st;
                    a->cal_notice_until_us = now_us + CAL_NOTICE_US;
                    app_buzz(a, BUZZ_PERCENT, BUZZ_CAL_OK_MS);
                }
                a->calibration = st;
                if (st == MOSAICO_WALL_CAL_MEASURING) a->cal_notice_active = false;
            }
            status = true;
            break;
        }
        default: break;
        }
    }
    /* Read live contact bits even if a notification was dropped. A remote
     * topology update can arrive after the last physical edge has gone. */
    const uint8_t previous = a->joined;
    mosaico_wall_link_get_edges(a->link, &a->touching, &a->joined);
    if (topology || previous != a->joined || now_us >= a->next_snapshot_us) {
        a->next_snapshot_us = now_us + SNAPSHOT_INTERVAL_US;
        mosaico_network_snapshot_t snap;
        if (mosaico_wall_link_get_snapshot(a->link, &snap) == ESP_OK) {
            const uint8_t count = a->joined && snap.node_count ? snap.node_count : 1;
            if (topology || count != a->screens) {
                ESP_LOGI(TAG, "wall %08" PRIx32 ": %u screens, root %012" PRIx64,
                         snap.topology_id, (unsigned)count, snap.root_id);
            }
            if (a->screens != count) { a->screens = count; status = true; }
        }
    }
    if (a->cal_notice_active && (now_us >= a->cal_notice_until_us ||
                                 (a->joined && a->cal_notice == MOSAICO_WALL_CAL_DIFFERS))) {
        a->cal_notice_active = false;
        status = true;
    }
    if (status) ui_status(a);
}

static void tick(lv_timer_t *timer)
{
    app_t *a = (app_t *)lv_timer_get_user_data(timer);
    const int64_t now = esp_timer_get_time();
    drain_link(a, now);
    mosaico_wall_touch_event_t ev;
    if (a->indev) {
        lv_point_t p;
        lv_indev_get_point(a->indev, &p);
        const bool pressed = lv_indev_get_state(a->indev) == LV_INDEV_STATE_PRESSED;
        if (mosaico_wall_touch_sample(&a->touch, (float)p.x, (float)p.y, pressed, now, &ev)) {
            mosaico_wall_touch_crossing_t crossed[MOSAICO_WALL_TOUCH_CROSSINGS_MAX];
            const int n = mosaico_wall_touch_crossings(&ev, now, crossed);
            for (int k = 0; k < n; ++k) {
                (void)mosaico_wall_link_edge_swipe(a->link, crossed[k].edge,
                                                   crossed[k].in ? MOSAICO_WALL_SWIPE_IN : MOSAICO_WALL_SWIPE_OUT,
                                                   (uint32_t)(crossed[k].at_us / 1000));
            }
        }
    }
    ui_prompt(a, mosaico_wall_touch_busy(&a->touch) ? MOSAICO_EDGE_NONE : mosaico_wall_link_prompt_edge(a->link));
    ui_glow(a, now);
}

static void log_heap(const char *stage)
{
    const uint32_t internal = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
    ESP_LOGI(TAG, "%s: internal free=%zu largest=%zu, PSRAM free=%zu bytes", stage,
             heap_caps_get_free_size(internal), heap_caps_get_largest_free_block(internal),
             heap_caps_get_free_size(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
}

void app_main(void)
{
    /* Preserve calibration and unrelated keys if the shared NVS partition needs repair. */
    const esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err != ESP_OK) {
        ESP_LOGE(TAG, "NVS initialization failed, partition preserved: %s", esp_err_to_name(nvs_err));
        return;
    }
    if (!bsp_display_start()) { ESP_LOGE(TAG, "start display failed"); return; }

    if (bsp_motor_init() == ESP_OK) {
        const esp_timer_create_args_t tcfg = { .callback = motor_off_cb, .name = "mw_buzz" };
        s_app.motor_ok = esp_timer_create(&tcfg, &s_app.motor_off) == ESP_OK;
    }

    mosaico_wall_link_config_t cfg = MOSAICO_WALL_LINK_CONFIG_DEFAULT();
    cfg.channel = ESPNOW_CHANNEL;
    if (ESPNOW_CHANNEL > 11) memcpy(cfg.country, "CN", 3);
    log_heap("before wall start");
    const esp_err_t start_err = mosaico_wall_link_start(&cfg, &s_app.link);
    if (start_err != ESP_OK) {
        ESP_LOGE(TAG, "wall start failed: %s", esp_err_to_name(start_err));
        goto fail;
    }

    const uint64_t id = mosaico_wall_link_local_id(s_app.link);
    s_app.prompt = MOSAICO_EDGE_UNKNOWN;
    s_app.screens = 1;
    mosaico_wall_touch_init(&s_app.touch);
    mosaico_wall_touch_set_cell(&s_app.touch, 0, 0, BSP_LCD_H_RES);
    if (!bsp_display_lock(-1)) {
        ESP_LOGE(TAG, "lock display failed");
        goto fail;
    }
    s_app.indev = bsp_display_get_input_dev();
    ui_create(&s_app, (uint16_t)id);
    ui_prompt(&s_app, MOSAICO_EDGE_NONE);
    ui_status(&s_app);
    lv_timer_t *timer = lv_timer_create(tick, TICK_MS, &s_app);
    bsp_display_unlock();
    if (!timer) {
        ESP_LOGE(TAG, "create UI timer failed");
        goto fail;
    }
    const esp_err_t button_err = start_boot_button(s_app.link);
    if (button_err != ESP_OK) ESP_LOGE(TAG, "BOOT button unavailable: %s", esp_err_to_name(button_err));
    log_heap("wall ready");
    ESP_LOGI(TAG, "ready: device %012" PRIx64 ", network 0x%08" PRIx32 " channel %u", id, cfg.network_id, (unsigned)ESPNOW_CHANNEL);
    return;

fail:
    if (s_app.link) (void)mosaico_wall_link_stop(s_app.link);
    s_app.link = NULL;
    if (s_app.motor_ok) (void)esp_timer_delete(s_app.motor_off);
}
