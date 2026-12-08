/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file main.c
 * @brief ESP-Mosaico Education Kit read-only module Hub
 *
 * The Hub preserves the original 480x480 dual-slot UI and automatically opens
 * a registered page only when mosaico_module_mgr reports a valid EEPROM
 * descriptor. EEPROM programming, self-test and force-open paths are
 * intentionally not provided.
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "edu_kit_common.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static const char *TAG = "edu_kit_hub";

typedef struct {
    bool recognized;
    edu_mod_id_t mod_id;
    mosaico_module_mgr_info_t mgr;
} slot_probe_info_t;

typedef struct {
    edu_mod_id_t mod_id;
    mosaico_module_mgr_slot_t slot;
} launch_req_t;

static SemaphoreHandle_t s_state_lock;
static volatile bool s_in_hub = true;
static bool s_auto_open = true;
static edu_mod_id_t s_running_mod = (edu_mod_id_t)-1;
static mosaico_module_mgr_slot_t s_running_slot = MOSAICO_MODULE_MGR_SLOT_AUTO;

static slot_probe_info_t s_slots[MOSAICO_MODULE_MGR_SLOT_COUNT];
static bool s_latched_present[MOSAICO_MODULE_MGR_SLOT_COUNT];
static uint8_t s_latched_type[MOSAICO_MODULE_MGR_SLOT_COUNT];
static uint16_t s_latched_id[MOSAICO_MODULE_MGR_SLOT_COUNT];
static bool s_auto_suppressed[MOSAICO_MODULE_MGR_SLOT_COUNT];
static bool s_pending_auto_launch;
static edu_mod_id_t s_auto_mod;
static mosaico_module_mgr_slot_t s_auto_slot;

static char s_status_text[96] = "Insert a programmed module; valid EEPROM opens automatically";
static uint32_t s_status_col = EDU_COL_MUTED;

static lv_timer_t *s_hub_timer;
static lv_obj_t *s_auto_btn;
static lv_obj_t *s_auto_btn_lbl;
static lv_obj_t *s_slot_cards[MOSAICO_MODULE_MGR_SLOT_COUNT];
static lv_obj_t *s_slot_state_lbls[MOSAICO_MODULE_MGR_SLOT_COUNT];
static lv_obj_t *s_mod_cards[EDU_MOD_COUNT];
static lv_obj_t *s_mod_badges[EDU_MOD_COUNT];
static lv_obj_t *s_status_lbl;

static void build_hub_ui(void);

static bool info_to_module(const mosaico_module_mgr_info_t *info, edu_mod_id_t *out_id)
{
    return info &&
           info->presence == MOSAICO_MODULE_PRESENCE_PRESENT &&
           info->descriptor_state == MOSAICO_MODULE_DESCRIPTOR_VALID &&
           edu_find_module(info->eeprom.board_type, info->eeprom.board_id, out_id);
}

static void set_status_locked(const char *text, uint32_t color)
{
    strlcpy(s_status_text, text, sizeof(s_status_text));
    s_status_col = color;
}

static void launch_module_async(void *arg)
{
    launch_req_t *req = (launch_req_t *)arg;
    const edu_mod_id_t mod_id = req->mod_id;
    const mosaico_module_mgr_slot_t slot = req->slot;
    free(req);

    if (!s_in_hub) {
        return;
    }

    mosaico_module_mgr_info_t current = {0};
    edu_mod_id_t current_id = (edu_mod_id_t)-1;
    if (mosaico_module_mgr_get_info(slot, &current) != ESP_OK ||
        !info_to_module(&current, &current_id) || current_id != mod_id) {
        xSemaphoreTake(s_state_lock, portMAX_DELAY);
        set_status_locked("Module changed before opening; waiting for a valid descriptor",
                          EDU_COL_AMBER);
        xSemaphoreGive(s_state_lock);
        (void)mosaico_module_mgr_request_rescan(slot);
        return;
    }

    const edu_module_desc_t *desc = edu_get_module_desc(mod_id);
    if (!desc || !desc->start) {
        return;
    }

    if (s_hub_timer) {
        lv_timer_delete(s_hub_timer);
        s_hub_timer = NULL;
    }
    s_in_hub = false;
    s_pending_auto_launch = false;
    s_auto_suppressed[slot] = true;

    lv_obj_t *screen = lv_screen_active();
    lv_obj_clean(screen);
    lv_obj_set_style_bg_color(screen, lv_color_hex(EDU_COL_BG), 0);

    s_running_mod = mod_id;
    s_running_slot = slot;
    ESP_LOGI(TAG, "Opening %s %s on %s slot from EEPROM type=0x%02X id=%u",
             desc->code, desc->short_name, mosaico_module_mgr_slot_to_name(slot),
             current.eeprom.board_type, current.eeprom.board_id);

    const esp_err_t ret = desc->start(slot, screen);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "%s start failed: %s", desc->short_name, esp_err_to_name(ret));
        s_running_mod = (edu_mod_id_t)-1;
        s_running_slot = MOSAICO_MODULE_MGR_SLOT_AUTO;
        lv_obj_clean(screen);
        xSemaphoreTake(s_state_lock, portMAX_DELAY);
        snprintf(s_status_text, sizeof(s_status_text), "%s open failed: %s",
                 desc->short_name, esp_err_to_name(ret));
        s_status_col = EDU_COL_CORAL;
        xSemaphoreGive(s_state_lock);
        build_hub_ui();
        s_in_hub = true;
        (void)mosaico_module_mgr_request_rescan(slot);
    }
}

static void return_to_hub_async(void *arg)
{
    (void)arg;
    if (s_in_hub) {
        return;
    }

    const edu_module_desc_t *desc = edu_get_module_desc(s_running_mod);
    if (desc && desc->stop) {
        ESP_LOGI(TAG, "Stopping %s and returning to Hub", desc->short_name);
        desc->stop();
    }

    const mosaico_module_mgr_slot_t old_slot = s_running_slot;
    s_running_mod = (edu_mod_id_t)-1;
    s_running_slot = MOSAICO_MODULE_MGR_SLOT_AUTO;
    s_pending_auto_launch = false;

    lv_obj_t *screen = lv_screen_active();
    lv_obj_clean(screen);
    xSemaphoreTake(s_state_lock, portMAX_DELAY);
    set_status_locked("Returned to Hub. Remove or swap a module to auto-open again",
                      EDU_COL_CYAN);
    xSemaphoreGive(s_state_lock);
    build_hub_ui();
    s_in_hub = true;

    (void)mosaico_module_mgr_request_rescan(old_slot);
    ESP_LOGI(TAG, "Returned to Hub (free_int=%u, heap_ok=%d)",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (int)heap_caps_check_integrity_all(true));
}

void edu_request_return_to_hub(void)
{
    lv_async_call(return_to_hub_async, NULL);
}

static void schedule_launch(edu_mod_id_t mod_id, mosaico_module_mgr_slot_t slot)
{
    launch_req_t *req = calloc(1, sizeof(*req));
    if (!req) {
        return;
    }
    req->mod_id = mod_id;
    req->slot = slot;
    lv_async_call(launch_module_async, req);
}

static void hub_scan_task(void *arg)
{
    (void)arg;
    bool first_scan = true;

    while (true) {
        if (s_in_hub) {
            for (int i = 0; i < MOSAICO_MODULE_MGR_SLOT_COUNT; ++i) {
                mosaico_module_mgr_info_t mgr = {0};
                if (mosaico_module_mgr_get_info((mosaico_module_mgr_slot_t)i, &mgr) != ESP_OK) {
                    continue;
                }

                slot_probe_info_t info = {
                    .mgr = mgr,
                    .mod_id = (edu_mod_id_t)-1,
                };
                info.recognized = info_to_module(&mgr, &info.mod_id);

                const bool present = mgr.presence == MOSAICO_MODULE_PRESENCE_PRESENT;
                const bool valid = present &&
                                   mgr.descriptor_state == MOSAICO_MODULE_DESCRIPTOR_VALID;
                const uint8_t type = valid ? mgr.eeprom.board_type : 0;
                const uint16_t board_id = valid ? mgr.eeprom.board_id : 0;

                xSemaphoreTake(s_state_lock, portMAX_DELAY);
                const bool changed = !s_latched_present[i] ||
                                     s_latched_type[i] != type ||
                                     s_latched_id[i] != board_id;
                s_slots[i] = info;

                if (!present) {
                    s_auto_suppressed[i] = false;
                }
                if (info.recognized && changed && !s_auto_suppressed[i] &&
                    s_auto_open && !s_pending_auto_launch) {
                    s_pending_auto_launch = true;
                    s_auto_mod = info.mod_id;
                    s_auto_slot = (mosaico_module_mgr_slot_t)i;
                }

                s_latched_present[i] = present;
                s_latched_type[i] = type;
                s_latched_id[i] = board_id;
                xSemaphoreGive(s_state_lock);
            }

            if (first_scan) {
                (void)mosaico_module_mgr_request_rescan(MOSAICO_MODULE_MGR_SLOT_AUTO);
                first_scan = false;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(350));
    }
}

static void on_auto_open_toggle(lv_event_t *event)
{
    (void)event;
    xSemaphoreTake(s_state_lock, portMAX_DELAY);
    s_auto_open = !s_auto_open;
    set_status_locked(s_auto_open ? "Auto-open enabled" : "Auto-open disabled",
                      s_auto_open ? EDU_COL_GREEN : EDU_COL_AMBER);
    xSemaphoreGive(s_state_lock);
}

static void on_slot_card_clicked(lv_event_t *event)
{
    const mosaico_module_mgr_slot_t slot =
        (mosaico_module_mgr_slot_t)(uintptr_t)lv_event_get_user_data(event);
    slot_probe_info_t info = {0};

    xSemaphoreTake(s_state_lock, portMAX_DELAY);
    info = s_slots[slot];
    xSemaphoreGive(s_state_lock);

    if (info.recognized) {
        schedule_launch(info.mod_id, slot);
    } else {
        xSemaphoreTake(s_state_lock, portMAX_DELAY);
        set_status_locked("Only a valid, registered EEPROM descriptor can be opened",
                          EDU_COL_AMBER);
        xSemaphoreGive(s_state_lock);
        (void)mosaico_module_mgr_request_rescan(slot);
    }
}

static void hub_timer_cb(lv_timer_t *timer)
{
    (void)timer;
    if (!s_in_hub) {
        return;
    }

    slot_probe_info_t slots[MOSAICO_MODULE_MGR_SLOT_COUNT];
    char status_text[sizeof(s_status_text)];
    uint32_t status_col;
    bool auto_open;
    bool do_auto = false;
    edu_mod_id_t auto_mod = EDU_MOD_KEY_ARRAY;
    mosaico_module_mgr_slot_t auto_slot = MOSAICO_MODULE_MGR_SLOT_LEFT;

    xSemaphoreTake(s_state_lock, portMAX_DELAY);
    memcpy(slots, s_slots, sizeof(slots));
    strlcpy(status_text, s_status_text, sizeof(status_text));
    status_col = s_status_col;
    auto_open = s_auto_open;
    if (s_pending_auto_launch) {
        s_pending_auto_launch = false;
        if (s_auto_open) {
            do_auto = true;
            auto_mod = s_auto_mod;
            auto_slot = s_auto_slot;
        }
    }
    xSemaphoreGive(s_state_lock);

    if (do_auto) {
        schedule_launch(auto_mod, auto_slot);
        return;
    }

    lv_label_set_text(s_auto_btn_lbl, auto_open ? "AUTO-OPEN: ON" : "AUTO-OPEN: OFF");
    lv_obj_set_style_bg_color(s_auto_btn,
                              lv_color_hex(auto_open ? EDU_COL_GREEN : EDU_COL_BTN_DARK), 0);

    for (int i = 0; i < MOSAICO_MODULE_MGR_SLOT_COUNT; ++i) {
        char text[72];
        uint32_t border_col = EDU_COL_CARD_BORDER;
        uint32_t text_col = EDU_COL_MUTED;
        const mosaico_module_mgr_info_t *mgr = &slots[i].mgr;

        if (mgr->presence != MOSAICO_MODULE_PRESENCE_PRESENT) {
            snprintf(text, sizeof(text), "EMPTY (No EEPROM)");
        } else if (mgr->descriptor_state != MOSAICO_MODULE_DESCRIPTOR_VALID) {
            snprintf(text, sizeof(text), "EEPROM INVALID (%s)",
                     esp_err_to_name(mgr->last_error));
            border_col = EDU_COL_CORAL;
            text_col = EDU_COL_CORAL;
        } else if (slots[i].recognized) {
            const edu_module_desc_t *desc = edu_get_module_desc(slots[i].mod_id);
            snprintf(text, sizeof(text), "[0x%02X:%u] %s %s (TAP)",
                     mgr->eeprom.board_type, mgr->eeprom.board_id,
                     desc->code, desc->short_name);
            border_col = EDU_COL_GREEN;
            text_col = EDU_COL_GREEN;
        } else {
            snprintf(text, sizeof(text), "UNSUPPORTED [0x%02X:%u]",
                     mgr->eeprom.board_type, mgr->eeprom.board_id);
            border_col = EDU_COL_AMBER;
            text_col = EDU_COL_AMBER;
        }

        lv_label_set_text(s_slot_state_lbls[i], text);
        lv_obj_set_style_text_color(s_slot_state_lbls[i], lv_color_hex(text_col), 0);
        lv_obj_set_style_border_color(s_slot_cards[i], lv_color_hex(border_col), 0);
    }

    for (int m = 0; m < EDU_MOD_COUNT; ++m) {
        const bool in_left = slots[MOSAICO_MODULE_MGR_SLOT_LEFT].recognized &&
                             slots[MOSAICO_MODULE_MGR_SLOT_LEFT].mod_id == (edu_mod_id_t)m;
        const bool in_right = slots[MOSAICO_MODULE_MGR_SLOT_RIGHT].recognized &&
                              slots[MOSAICO_MODULE_MGR_SLOT_RIGHT].mod_id == (edu_mod_id_t)m;
        lv_obj_set_style_bg_color(s_mod_cards[m], lv_color_hex(EDU_COL_CARD), 0);
        if (in_left || in_right) {
            lv_label_set_text(s_mod_badges[m],
                              (in_left && in_right) ? "L+R" : (in_left ? "L" : "R"));
            lv_obj_remove_flag(s_mod_badges[m], LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(s_mod_badges[m], LV_OBJ_FLAG_HIDDEN);
        }
    }

    lv_label_set_text(s_status_lbl, status_text);
    lv_obj_set_style_text_color(s_status_lbl, lv_color_hex(status_col), 0);
}

static void build_hub_ui(void)
{
    lv_obj_t *screen = lv_screen_active();
    lv_obj_set_style_bg_color(screen, lv_color_hex(EDU_COL_BG), 0);
    lv_obj_set_style_bg_opa(screen, LV_OPA_COVER, 0);
    lv_obj_set_style_pad_all(screen, 0, 0);
    lv_obj_remove_flag(screen, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *title =
        edu_ui_make_label(screen, "EDUCATION KIT TEST", EDU_COL_TEXT, &lv_font_montserrat_20);
    lv_obj_set_pos(title, 16, 15);

    s_auto_btn = edu_ui_make_btn(screen, "AUTO-OPEN: ON", EDU_COL_GREEN,
                                 314, 10, 150, 34,
                                 on_auto_open_toggle, NULL, &s_auto_btn_lbl);

    static const char *const slot_titles[MOSAICO_MODULE_MGR_SLOT_COUNT] = {
        "LEFT SLOT (H2 · 0x50)",
        "RIGHT SLOT (H1 · 0x51)",
    };
    for (int i = 0; i < MOSAICO_MODULE_MGR_SLOT_COUNT; ++i) {
        lv_obj_t *card = lv_button_create(screen);
        lv_obj_set_pos(card, 16 + i * 228, 50);
        lv_obj_set_size(card, 220, 68);
        lv_obj_set_style_bg_color(card, lv_color_hex(EDU_COL_CARD), 0);
        lv_obj_set_style_border_width(card, 2, 0);
        lv_obj_set_style_border_color(card, lv_color_hex(EDU_COL_CARD_BORDER), 0);
        lv_obj_set_style_radius(card, 13, 0);
        lv_obj_set_style_pad_all(card, 8, 0);
        lv_obj_set_style_shadow_width(card, 0, 0);
        lv_obj_add_event_cb(card, on_slot_card_clicked, LV_EVENT_CLICKED,
                            (void *)(uintptr_t)i);
        s_slot_cards[i] = card;

        lv_obj_t *slot_title =
            edu_ui_make_label(card, slot_titles[i], EDU_COL_CYAN, &lv_font_montserrat_14);
        lv_obj_align(slot_title, LV_ALIGN_TOP_LEFT, 2, 0);

        s_slot_state_lbls[i] =
            edu_ui_make_label(card, "Scanning...", EDU_COL_MUTED, &lv_font_montserrat_14);
        lv_obj_set_width(s_slot_state_lbls[i], 200);
        lv_label_set_long_mode(s_slot_state_lbls[i], LV_LABEL_LONG_DOT);
        lv_obj_align(s_slot_state_lbls[i], LV_ALIGN_BOTTOM_LEFT, 2, -2);
    }

    /* Original two-column cards, extended to five compact rows for ten pages. */
    for (int m = 0; m < EDU_MOD_COUNT; ++m) {
        const edu_module_desc_t *desc = edu_get_module_desc((edu_mod_id_t)m);
        const int col = m % 2;
        const int row = m / 2;

        lv_obj_t *card = lv_obj_create(screen);
        lv_obj_set_pos(card, 16 + col * 228, 126 + row * 54);
        lv_obj_set_size(card, 220, 49);
        lv_obj_set_style_bg_color(card, lv_color_hex(EDU_COL_CARD), 0);
        lv_obj_set_style_border_width(card, 1, 0);
        lv_obj_set_style_border_color(card, lv_color_hex(EDU_COL_CARD_BORDER), 0);
        lv_obj_set_style_radius(card, 12, 0);
        lv_obj_set_style_pad_all(card, 6, 0);
        lv_obj_remove_flag(card, LV_OBJ_FLAG_SCROLLABLE);
        s_mod_cards[m] = card;

        char line1[48];
        snprintf(line1, sizeof(line1), "%s %s", desc->code, desc->short_name);
        lv_obj_t *name =
            edu_ui_make_label(card, line1, EDU_COL_TEXT, &lv_font_montserrat_14);
        lv_obj_align(name, LV_ALIGN_TOP_LEFT, 2, -2);

        char line2[48];
        if (desc->match_board_id) {
            snprintf(line2, sizeof(line2), "0x%02X:%u · %s",
                     desc->board_type, desc->board_id, desc->card_sub);
        } else {
            snprintf(line2, sizeof(line2), "0x%02X · %s",
                     desc->board_type, desc->card_sub);
        }
        lv_obj_t *detail =
            edu_ui_make_label(card, line2, EDU_COL_MUTED, &lv_font_montserrat_12);
        lv_obj_align(detail, LV_ALIGN_BOTTOM_LEFT, 2, 1);

        s_mod_badges[m] =
            edu_ui_make_label(card, "L", EDU_COL_GREEN, &lv_font_montserrat_14);
        lv_obj_align(s_mod_badges[m], LV_ALIGN_TOP_RIGHT, -2, -1);
        lv_obj_add_flag(s_mod_badges[m], LV_OBJ_FLAG_HIDDEN);
    }

    s_status_lbl =
        edu_ui_make_label(screen, s_status_text, s_status_col, &lv_font_montserrat_14);
    lv_obj_set_width(s_status_lbl, 448);
    lv_label_set_long_mode(s_status_lbl, LV_LABEL_LONG_DOT);
    lv_obj_set_pos(s_status_lbl, 16, 441);

    hub_timer_cb(NULL);
    s_hub_timer = lv_timer_create(hub_timer_cb, 150, NULL);
}

void app_main(void)
{
    ESP_LOGI(TAG, "Starting ESP-Mosaico Education Kit Hub");
    s_state_lock = xSemaphoreCreateMutex();
    ESP_ERROR_CHECK(s_state_lock ? ESP_OK : ESP_ERR_NO_MEM);

    ESP_ERROR_CHECK(mosaico_module_mgr_init(NULL));

    bsp_display_config_t display_config = BSP_DISPLAY_DEFAULT_CONFIG();
    display_config.enable_touch = true;
    ESP_ERROR_CHECK(bsp_display_start_with_config(&display_config) ? ESP_OK : ESP_FAIL);
    ESP_ERROR_CHECK(bsp_display_brightness_set(80));

    if (bsp_display_lock(-1)) {
        build_hub_ui();
        bsp_display_unlock();
    }

    BaseType_t task_ret = xTaskCreate(hub_scan_task, "edu_hub_scan", 6144, NULL, 5, NULL);
    ESP_ERROR_CHECK(task_ret == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
}
