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

#include "bsp/esp_mosaico.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "sdkconfig.h"
#include "wall_layout.h"
#include "wall_link.h"
#include "wall_sensor_bus.h"
#include "wall_touch.h"

#define NETWORK_ID 0x57414C4DU
#define ESPNOW_CHANNEL CONFIG_MAGNETIC_WALL_ESPNOW_CHANNEL
#define SERVICE_ID 0x574D
#define TICK_MS 10
#define PULSE_MS 1200
#define CAL_NOTICE_US 3500000LL
#define BUZZ_PERCENT 60
#define BUZZ_MS 40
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
    wall_link_handle_t link;
    wall_touch_t touch;
    lv_indev_t *indev;
    uint8_t joined, touching, calibration, cal_notice, screens, prompt;
    int64_t cal_notice_until_us;
    uint8_t glow_mode[4];
    lv_opa_t glow_opa[4];
    lv_obj_t *glow[4], *id_label, *status, *prompt_label;
} app_t;

static app_t s_app;

static lv_obj_t *make_glow(lv_obj_t *parent, int edge)
{
    static const lv_align_t k_align[4] = { LV_ALIGN_TOP_MID, LV_ALIGN_RIGHT_MID, LV_ALIGN_BOTTOM_MID, LV_ALIGN_LEFT_MID };
    lv_obj_t *bar = lv_obj_create(parent);
    lv_obj_remove_style_all(bar);
    lv_obj_set_style_bg_opa(bar, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(bar, GLOW / 2, 0);
    const bool across = edge == 0 || edge == 2;
    lv_obj_set_size(bar, across ? BSP_LCD_H_RES - 2 * CORNER : GLOW, across ? GLOW : BSP_LCD_V_RES - 2 * CORNER);
    lv_obj_align(bar, k_align[edge], 0, 0);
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
    if (a->cal_notice == WALL_CAL_FAILED) {
        lv_label_set_text(a->status, "Not taken: lay this screen still, alone, away from metal");
    } else if (a->cal_notice == WALL_CAL_DIFFERS) {
        lv_label_set_text(a->status, "Zero point differs: double-click BOOT again to confirm");
    } else if (a->calibration == WALL_CAL_MEASURING) {
        lv_label_set_text(a->status, "Taking the zero point: keep it still, alone");
    } else if (a->calibration == WALL_CAL_CALIBRATING) {
        lv_label_set_text(a->status, "No zero point: lay this screen down alone, then double-click BOOT");
    } else if (a->screens > 1) {
        lv_label_set_text_fmt(a->status, "%u screens in this wall", (unsigned)a->screens);
    } else {
        lv_label_set_text(a->status, "Alone: snap another screen to an edge");
    }
}

static void ui_prompt(app_t *a, uint8_t edge)
{
    if (edge == a->prompt) return;
    a->prompt = edge;
    if (edge > 3) { lv_obj_add_flag(a->prompt_label, LV_OBJ_FLAG_HIDDEN); return; }
    static const char *const k_text[4] = { LV_SYMBOL_UP " swipe", "swipe " LV_SYMBOL_RIGHT,
                                           LV_SYMBOL_DOWN " swipe", LV_SYMBOL_LEFT " swipe" };
    static const lv_align_t k_align[4] = { LV_ALIGN_TOP_MID, LV_ALIGN_RIGHT_MID, LV_ALIGN_BOTTOM_MID, LV_ALIGN_LEFT_MID };
    static const int8_t k_dx[4] = { 0, -TEXT_INSET, 0, TEXT_INSET }, k_dy[4] = { TEXT_INSET, 0, -TEXT_INSET, 0 };
    lv_label_set_text(a->prompt_label, k_text[edge]);
    lv_obj_align(a->prompt_label, k_align[edge], k_dx[edge], k_dy[edge]);
    lv_obj_remove_flag(a->prompt_label, LV_OBJ_FLAG_HIDDEN);
}

static void ui_glow(app_t *a, int64_t now_us)
{
    const uint32_t t = (uint32_t)(now_us / 1000 % PULSE_MS);
    const uint32_t tri = t < PULSE_MS / 2 ? t : PULSE_MS - t;
    const lv_opa_t pulse = (lv_opa_t)(64U + 191U * tri / (PULSE_MS / 2));
    for (int e = 0; e < 4; ++e) {
        const uint8_t bit = WALL_EDGE_MASK(WALL_EDGE_TOP + e);
        const uint8_t mode = (a->joined & bit) ? GLOW_JOINED : (a->touching & bit) ? GLOW_TOUCHING : GLOW_OFF;
        const lv_opa_t opa = mode == GLOW_JOINED ? LV_OPA_COVER : mode == GLOW_TOUCHING ? pulse : LV_OPA_TRANSP;
        if (mode == a->glow_mode[e] && opa == a->glow_opa[e]) continue;
        if (mode != a->glow_mode[e]) {
            if (mode == GLOW_OFF) {
                lv_obj_add_flag(a->glow[e], LV_OBJ_FLAG_HIDDEN);
            } else {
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
    wall_link_evt_t evt;
    bool status = false;
    while (wall_link_receive(a->link, &evt)) {
        switch (evt.type) {
        case WALL_LINK_EVT_ATTACHED:
            if (evt.edge >= WALL_EDGE_TOP && evt.edge <= WALL_EDGE_LEFT) {
                ESP_LOGI(TAG, "joined on edge %u to %012" PRIx64, evt.edge, evt.peer);
                a->joined |= WALL_EDGE_MASK(evt.edge);
                wall_link_buzz(a->link, BUZZ_PERCENT, BUZZ_MS);
            }
            break;
        case WALL_LINK_EVT_DETACHED:
            if (evt.edge >= WALL_EDGE_TOP && evt.edge <= WALL_EDGE_LEFT) {
                ESP_LOGI(TAG, "left on edge %u by %012" PRIx64, evt.edge, evt.peer);
                a->joined &= (uint8_t)~WALL_EDGE_MASK(evt.edge);
            }
            break;
        case WALL_LINK_EVT_CONTACTS:
            a->touching = evt.value;
            break;
        case WALL_LINK_EVT_TOPOLOGY: {
            wall_topology_t topo;
            if (wall_link_get_topology(a->link, &topo) == ESP_OK) {
                a->screens = topo.node_count ? topo.node_count : 1;
                ESP_LOGI(TAG, "wall %08" PRIx32 ": %u screens, root %012" PRIx64, topo.topology_id, topo.node_count, topo.root_id);
            }
            status = true;
            break;
        }
        case WALL_LINK_EVT_CALIBRATION:
            if (evt.value == WALL_CAL_FAILED || evt.value == WALL_CAL_DIFFERS) {
                a->cal_notice = evt.value;
                a->cal_notice_until_us = now_us + CAL_NOTICE_US;
            } else {
                a->calibration = evt.value;
                if (evt.value == WALL_CAL_MEASURING) a->cal_notice = 0;
            }
            status = true;
            break;
        default:
            break;
        }
    }
    if (a->cal_notice && now_us >= a->cal_notice_until_us) { a->cal_notice = 0; status = true; }
    if (status) ui_status(a);
}

static void tick(lv_timer_t *timer)
{
    app_t *a = lv_timer_get_user_data(timer);
    const int64_t now = esp_timer_get_time();
    drain_link(a, now);
    wall_touch_event_t ev;
    if (a->indev) {
        lv_point_t p;
        lv_indev_get_point(a->indev, &p);
        const bool pressed = lv_indev_get_state(a->indev) == LV_INDEV_STATE_PRESSED;
        if (wall_touch_sample(&a->touch, (float)p.x, (float)p.y, pressed, now, &ev)) {
            wall_touch_crossing_t crossed[WALL_TOUCH_CROSSINGS_MAX];
            const int n = wall_touch_crossings(&ev, now, crossed);
            for (int k = 0; k < n; ++k) {
                wall_link_edge_swipe(a->link, crossed[k].edge, crossed[k].in ? WALL_LAYOUT_SWIPE_IN : WALL_LAYOUT_SWIPE_OUT,
                                     (uint32_t)(crossed[k].at_us / 1000));
            }
        }
    }
    ui_prompt(a, wall_touch_busy(&a->touch) ? WALL_LAYOUT_NO_PROMPT : wall_link_prompt_edge(a->link));
    ui_glow(a, now);
}

void app_main(void)
{
    ESP_ERROR_CHECK(wall_sensor_bus_init());
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
    if (!bsp_display_start()) { ESP_LOGE(TAG, "start display failed"); return; }

    wall_link_config_t link_cfg = {
        .network_id = NETWORK_ID, .channel = ESPNOW_CHANNEL, .service_id = SERVICE_ID,
        .use_sensors = true, .prefer_upright_flat = true,
    };
    if (ESPNOW_CHANNEL > 11) memcpy(link_cfg.country, "CN", 3);
    ESP_ERROR_CHECK(wall_link_start(&link_cfg, &s_app.link));

    const uint64_t id = wall_link_local_id(s_app.link);
    s_app.prompt = 0xFF;
    s_app.screens = 1;
    wall_touch_init(&s_app.touch);
    wall_touch_set_cell(&s_app.touch, 0, 0, WALL_CELL);

    if (!bsp_display_lock(-1)) { ESP_LOGE(TAG, "lock display failed"); return; }
    s_app.indev = bsp_display_get_input_dev();
    ui_create(&s_app, (uint16_t)id);
    ui_prompt(&s_app, WALL_LAYOUT_NO_PROMPT);
    ui_status(&s_app);
    lv_timer_create(tick, TICK_MS, &s_app);
    bsp_display_unlock();
    ESP_LOGI(TAG, "ready: device %012" PRIx64 ", network 0x%08" PRIx32 " channel %u", id, (uint32_t)NETWORK_ID, ESPNOW_CHANNEL);
}
