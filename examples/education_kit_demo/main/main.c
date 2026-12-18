/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file main.c
 * @brief ESP-Mosaico Education Kit module Hub and EEPROM programmer
 *
 * The Hub preserves the original 480x480 dual-slot UI and automatically opens
 * a registered page only when mosaico_module_mgr reports a valid EEPROM
 * descriptor. The Hub also provides an explicit, verified EEPROM programming
 * page for the registered Education module profiles.
 */

#include <stdbool.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bsp/subboard.h"
#include "edu_kit_common.h"
#include "eeprom_program.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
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

static bool s_in_hub = true;
static atomic_int s_open_error;
static bool s_auto_open = true;
static edu_mod_id_t s_running_mod = (edu_mod_id_t)-1;
static mosaico_module_mgr_slot_t s_running_slot = MOSAICO_MODULE_MGR_SLOT_AUTO;

static slot_probe_info_t s_slots[MOSAICO_MODULE_MGR_SLOT_COUNT];
static bool s_latched_present[MOSAICO_MODULE_MGR_SLOT_COUNT];
static uint8_t s_latched_type[MOSAICO_MODULE_MGR_SLOT_COUNT];
static uint16_t s_latched_id[MOSAICO_MODULE_MGR_SLOT_COUNT];
static bool s_auto_suppressed[MOSAICO_MODULE_MGR_SLOT_COUNT];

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
static void build_programmer_ui(void);

static lv_timer_t *s_program_timer;
static lv_obj_t *s_program_slot_lbl;
static lv_obj_t *s_program_type_lbl;
static lv_obj_t *s_program_status_lbl;
static lv_obj_t *s_program_write_btn;
static lv_obj_t *s_program_back_btn;
static atomic_bool s_program_busy;
static mosaico_module_mgr_slot_t s_program_slot = MOSAICO_MODULE_MGR_SLOT_LEFT;
static edu_mod_id_t s_program_module = EDU_MOD_KEY_ARRAY;
static char s_program_status[128] = "Select slot and module, then press PROGRAM";
static uint32_t s_program_status_color = EDU_COL_MUTED;
static portMUX_TYPE s_program_lock = portMUX_INITIALIZER_UNLOCKED;

static bool info_to_module(const mosaico_module_mgr_info_t *info, edu_mod_id_t *out_id)
{
    return info &&
           info->presence == MOSAICO_MODULE_PRESENCE_PRESENT &&
           info->descriptor_state == MOSAICO_MODULE_DESCRIPTOR_VALID &&
           edu_find_module(info->eeprom.board_type, info->eeprom.board_id, out_id);
}

static void set_status(const char *text, uint32_t color)
{
    strlcpy(s_status_text, text, sizeof(s_status_text));
    s_status_col = color;
}

/* Only one page runs at a time. The Hub joins its worker before navigating. */
static esp_err_t (*s_pending_close)(void);

esp_err_t edu_close_driver(esp_err_t (*close_fn)(void))
{
    const esp_err_t err = close_fn();
    s_pending_close = err == ESP_OK ? NULL : close_fn;
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Module close failed: %s", esp_err_to_name(err));
    }
    return err;
}

static bool finish_pending_close(void)
{
    if (s_pending_close && edu_close_driver(s_pending_close) != ESP_OK) {
        set_status("Module close failed. Tap again to retry.", EDU_COL_CORAL);
        return false;
    }
    return true;
}

static void launch_module(edu_mod_id_t mod_id, mosaico_module_mgr_slot_t slot)
{
    if (!s_in_hub || !finish_pending_close()) {
        return;
    }

    mosaico_module_mgr_info_t current = {0};
    edu_mod_id_t current_id = (edu_mod_id_t)-1;
    if (mosaico_module_mgr_get_info(slot, &current) != ESP_OK ||
        !info_to_module(&current, &current_id) || current_id != mod_id) {
        set_status("Module changed before opening; waiting for a valid descriptor",
                   EDU_COL_AMBER);
        (void)mosaico_module_mgr_request_rescan(slot);
        return;
    }

    const edu_module_desc_t *desc = edu_get_module_desc(mod_id);
    if (!desc || !desc->start) {
        return;
    }

    s_in_hub = false;
    s_auto_suppressed[slot] = true;

    lv_obj_t *screen = lv_screen_active();
    lv_obj_clean(screen);
    lv_obj_set_style_bg_color(screen, lv_color_hex(EDU_COL_BG), 0);

    s_open_error = ESP_OK;
    s_running_mod = mod_id;
    s_running_slot = slot;
    ESP_LOGI(TAG, "Opening %s %s on %s slot from EEPROM type=0x%02X id=%u",
             desc->code, desc->short_name, mosaico_module_mgr_slot_to_name(slot),
             current.eeprom.board_type, current.eeprom.board_id);

    const esp_err_t ret = desc->start(slot, screen);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "%s start failed: %s", desc->short_name, esp_err_to_name(ret));
        if (desc->stop) {
            desc->stop();
        }
        s_running_mod = (edu_mod_id_t)-1;
        s_running_slot = MOSAICO_MODULE_MGR_SLOT_AUTO;
        lv_obj_clean(screen);
        snprintf(s_status_text, sizeof(s_status_text), "%s open failed: %s",
                 desc->short_name, esp_err_to_name(ret));
        s_status_col = EDU_COL_CORAL;
        build_hub_ui();
        s_in_hub = true;
        lv_timer_ready(s_hub_timer);
        (void)mosaico_module_mgr_request_rescan(slot);
    }
}

static void return_to_hub(bool module_detached)
{
    if (s_in_hub || s_running_slot == MOSAICO_MODULE_MGR_SLOT_AUTO) {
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
    s_auto_suppressed[old_slot] = !module_detached;
    if (module_detached) {
        s_latched_present[old_slot] = false;
    }

    lv_obj_clean(lv_screen_active());
    set_status(module_detached ? "Module removed or changed" :
               "Returned to Hub. Remove or swap a module to auto-open again",
               module_detached ? EDU_COL_AMBER : EDU_COL_CYAN);
    build_hub_ui();
    s_in_hub = true;
    lv_timer_ready(s_hub_timer);

    (void)mosaico_module_mgr_request_rescan(old_slot);
    ESP_LOGI(TAG, "Returned to Hub (free_int=%u, heap_ok=%d)",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (int)heap_caps_check_integrity_all(true));
}

static void return_to_hub_async(void *arg)
{
    (void)arg;
    return_to_hub(false);
}

void edu_request_return_to_hub(void)
{
    (void)lv_async_call(return_to_hub_async, NULL);
}

static void launch_module_async(void *arg)
{
    launch_req_t request = *(launch_req_t *)arg;
    free(arg);
    launch_module(request.mod_id, request.slot);
}

static void schedule_launch(edu_mod_id_t mod_id, mosaico_module_mgr_slot_t slot)
{
    launch_req_t *request = malloc(sizeof(*request));
    if (request) {
        *request = (launch_req_t){ .mod_id = mod_id, .slot = slot };
        if (lv_async_call(launch_module_async, request) == LV_RESULT_OK) {
            return;
        }
        free(request);
    }
    set_status("Unable to open module: out of memory", EDU_COL_CORAL);
}

static void refresh_slots(void)
{
    for (int i = 0; i < MOSAICO_MODULE_MGR_SLOT_COUNT; ++i) {
        slot_probe_info_t *info = &s_slots[i];
        if (mosaico_module_mgr_get_info((mosaico_module_mgr_slot_t)i, &info->mgr) == ESP_OK) {
            info->recognized = info_to_module(&info->mgr, &info->mod_id);
        }
    }
}

void edu_report_open_failure(esp_err_t error)
{
    s_open_error = error;
}

static void monitor_open_module(void)
{
    const esp_err_t error = atomic_exchange(&s_open_error, ESP_OK);
    if (error != ESP_OK) {
        return_to_hub(false);
        snprintf(s_status_text, sizeof(s_status_text), "Module open failed: %s", esp_err_to_name(error));
        s_status_col = EDU_COL_CORAL;
        return;
    }
    /* The open page is the only slot owner. Its controls may move the lease. */
    for (int i = 0; i < MOSAICO_MODULE_MGR_SLOT_COUNT; ++i) {
        const mosaico_module_mgr_slot_t slot = (mosaico_module_mgr_slot_t)i;
        if (slot != s_running_slot && s_slots[i].mgr.owner_state == MOSAICO_MODULE_OWNER_CLAIMED) {
            s_running_slot = slot;
            break;
        }
    }

    const slot_probe_info_t *info = &s_slots[s_running_slot];
    if (!info->recognized || info->mod_id != s_running_mod) {
        return_to_hub(true);
    }
}

static void on_auto_open_toggle(lv_event_t *event)
{
    (void)event;
    s_auto_open = !s_auto_open;
    set_status(s_auto_open ? "Auto-open enabled" : "Auto-open disabled",
               s_auto_open ? EDU_COL_GREEN : EDU_COL_AMBER);
}

static void on_slot_card_clicked(lv_event_t *event)
{
    const mosaico_module_mgr_slot_t slot =
        (mosaico_module_mgr_slot_t)(uintptr_t)lv_event_get_user_data(event);
    const slot_probe_info_t *info = &s_slots[slot];

    if (info->recognized) {
        schedule_launch(info->mod_id, slot);
    } else {
        set_status("Only a valid, registered EEPROM descriptor can be opened", EDU_COL_AMBER);
        (void)mosaico_module_mgr_request_rescan(slot);
    }
}

static int selected_program_profile(void)
{
    const edu_module_desc_t *desc = edu_get_module_desc(s_program_module);
    if (!desc) {
        return -1;
    }
    return eeprom_program_find_profile(
        (mosaico_board_type_t)desc->board_type,
        desc->match_board_id ? desc->board_id : 1);
}

static void program_progress(int percent, const char *status)
{
    portENTER_CRITICAL(&s_program_lock);
    snprintf(s_program_status, sizeof(s_program_status),
             "%s (%d%%)", status ? status : "Programming", percent);
    portEXIT_CRITICAL(&s_program_lock);
}

static void program_worker(void *arg)
{
    (void)arg;
    eeprom_program_result_t result = {0};
    esp_err_t err = mosaico_module_mgr_deinit();
    if (err == ESP_OK) {
        err = eeprom_program_init(bsp_subboard_get_i2c_bus());
    }
    const int profile = selected_program_profile();
    if (err == ESP_OK && profile >= 0) {
        err = eeprom_program_run_slot((size_t)profile, s_program_slot,
                                      program_progress, &result);
    } else if (err == ESP_OK) {
        err = ESP_ERR_NOT_FOUND;
    }

    const esp_err_t deinit_err = eeprom_program_deinit();
    if (err == ESP_OK && deinit_err != ESP_OK) {
        err = deinit_err;
    }
    const esp_err_t manager_err = mosaico_module_mgr_init(NULL);
    if (manager_err == ESP_OK) {
        (void)mosaico_module_mgr_request_rescan(s_program_slot);
    } else if (err == ESP_OK) {
        err = manager_err;
    }

    if (err == ESP_OK && result.success) {
        portENTER_CRITICAL(&s_program_lock);
        snprintf(s_program_status, sizeof(s_program_status),
                 "%s slot: write + verify OK",
                 mosaico_module_mgr_slot_to_name(s_program_slot));
        s_program_status_color = EDU_COL_GREEN;
        portEXIT_CRITICAL(&s_program_lock);
    } else {
        portENTER_CRITICAL(&s_program_lock);
        snprintf(s_program_status, sizeof(s_program_status),
                 "PROGRAM FAILED: %s", esp_err_to_name(err));
        s_program_status_color = EDU_COL_CORAL;
        portEXIT_CRITICAL(&s_program_lock);
    }
    s_program_busy = false;
    vTaskDelete(NULL);
}

static void program_timer_cb(lv_timer_t *timer)
{
    (void)timer;
    const edu_module_desc_t *desc = edu_get_module_desc(s_program_module);
    char text[96];
    snprintf(text, sizeof(text), "SLOT: %s (EEPROM 0x%02X)",
             s_program_slot == MOSAICO_MODULE_MGR_SLOT_LEFT ? "LEFT" : "RIGHT",
             s_program_slot == MOSAICO_MODULE_MGR_SLOT_LEFT ? 0x50 : 0x51);
    lv_label_set_text(s_program_slot_lbl, text);
    if (desc) {
        snprintf(text, sizeof(text), "%s %s  type=0x%02X  board_id=%u",
                 desc->code, desc->short_name, desc->board_type,
                 desc->match_board_id ? desc->board_id : 1);
        lv_label_set_text(s_program_type_lbl, text);
    }
    char status[sizeof(s_program_status)];
    uint32_t status_color;
    portENTER_CRITICAL(&s_program_lock);
    strlcpy(status, s_program_status, sizeof(status));
    status_color = s_program_status_color;
    portEXIT_CRITICAL(&s_program_lock);
    lv_label_set_text(s_program_status_lbl, status);
    lv_obj_set_style_text_color(s_program_status_lbl,
                                lv_color_hex(s_program_busy
                                                 ? EDU_COL_AMBER
                                                 : status_color), 0);
    if (s_program_busy) {
        lv_obj_add_state(s_program_write_btn, LV_STATE_DISABLED);
        lv_obj_add_state(s_program_back_btn, LV_STATE_DISABLED);
    } else {
        lv_obj_remove_state(s_program_write_btn, LV_STATE_DISABLED);
        lv_obj_remove_state(s_program_back_btn, LV_STATE_DISABLED);
    }
}

static void on_program_slot(lv_event_t *event)
{
    (void)event;
    if (!s_program_busy) {
        s_program_slot =
            s_program_slot == MOSAICO_MODULE_MGR_SLOT_LEFT
                ? MOSAICO_MODULE_MGR_SLOT_RIGHT
                : MOSAICO_MODULE_MGR_SLOT_LEFT;
    }
}

static void on_program_module(lv_event_t *event)
{
    if (s_program_busy) {
        return;
    }
    const int direction = (int)(intptr_t)lv_event_get_user_data(event);
    int next = ((int)s_program_module + direction) % EDU_MOD_COUNT;
    if (next < 0) next += EDU_MOD_COUNT;
    s_program_module = (edu_mod_id_t)next;
}

static void on_program_write(lv_event_t *event)
{
    (void)event;
    if (s_program_busy) {
        return;
    }
    if (selected_program_profile() < 0) {
        portENTER_CRITICAL(&s_program_lock);
        strlcpy(s_program_status, "No matching programmer profile",
                sizeof(s_program_status));
        s_program_status_color = EDU_COL_CORAL;
        portEXIT_CRITICAL(&s_program_lock);
        return;
    }
    s_program_busy = true;
    portENTER_CRITICAL(&s_program_lock);
    s_program_status_color = EDU_COL_AMBER;
    strlcpy(s_program_status, "Stopping module scan safely...",
            sizeof(s_program_status));
    portEXIT_CRITICAL(&s_program_lock);
    if (xTaskCreate(program_worker, "edu_eeprom_program", 6144, NULL, 5,
                    NULL) != pdPASS) {
        s_program_busy = false;
        portENTER_CRITICAL(&s_program_lock);
        strlcpy(s_program_status, "Unable to create programmer task",
                sizeof(s_program_status));
        s_program_status_color = EDU_COL_CORAL;
        portEXIT_CRITICAL(&s_program_lock);
    }
}

static void leave_programmer_async(void *arg)
{
    (void)arg;
    if (s_program_busy || s_in_hub || s_running_slot != MOSAICO_MODULE_MGR_SLOT_AUTO) {
        return;
    }
    if (s_program_timer) {
        lv_timer_delete(s_program_timer);
        s_program_timer = NULL;
    }
    lv_obj_clean(lv_screen_active());
    build_hub_ui();
    s_in_hub = true;
    lv_timer_resume(s_hub_timer);
    lv_timer_ready(s_hub_timer);
    (void)mosaico_module_mgr_request_rescan(MOSAICO_MODULE_MGR_SLOT_AUTO);
}

static void leave_programmer(lv_event_t *event)
{
    (void)event;
    if (!s_program_busy) {
        (void)lv_async_call(leave_programmer_async, NULL);
    }
}

static void open_programmer_async(void *arg)
{
    (void)arg;
    if (!s_in_hub || !finish_pending_close()) {
        return;
    }
    s_in_hub = false;
    lv_timer_pause(s_hub_timer);
    lv_obj_clean(lv_screen_active());
    build_programmer_ui();
}

static void open_programmer(lv_event_t *event)
{
    (void)event;
    (void)lv_async_call(open_programmer_async, NULL);
}

static void hub_timer_cb(lv_timer_t *timer)
{
    (void)timer;
    refresh_slots();
    if (!s_in_hub) {
        monitor_open_module();
        return;
    }

    mosaico_module_mgr_slot_t auto_slot = MOSAICO_MODULE_MGR_SLOT_AUTO;
    for (int i = 0; i < MOSAICO_MODULE_MGR_SLOT_COUNT; ++i) {
        const slot_probe_info_t *info = &s_slots[i];
        const bool present = info->mgr.presence == MOSAICO_MODULE_PRESENCE_PRESENT;
        const bool valid = present && info->mgr.descriptor_state == MOSAICO_MODULE_DESCRIPTOR_VALID;
        const uint8_t type = valid ? info->mgr.eeprom.board_type : 0;
        const uint16_t board_id = valid ? info->mgr.eeprom.board_id : 0;
        const bool changed = !s_latched_present[i] ||
                             s_latched_type[i] != type ||
                             s_latched_id[i] != board_id;
        if (!present || s_latched_type[i] != type || s_latched_id[i] != board_id) {
            s_auto_suppressed[i] = false;
        }
        if (s_auto_open && auto_slot == MOSAICO_MODULE_MGR_SLOT_AUTO &&
            info->recognized && changed && !s_auto_suppressed[i]) {
            auto_slot = (mosaico_module_mgr_slot_t)i;
        }
        s_latched_present[i] = present;
        s_latched_type[i] = type;
        s_latched_id[i] = board_id;
    }

    if (auto_slot != MOSAICO_MODULE_MGR_SLOT_AUTO) {
        launch_module(s_slots[auto_slot].mod_id, auto_slot);
        return;
    }

    lv_label_set_text(s_auto_btn_lbl, s_auto_open ? "AUTO-OPEN: ON" : "AUTO-OPEN: OFF");
    lv_obj_set_style_bg_color(s_auto_btn,
                              lv_color_hex(s_auto_open ? EDU_COL_GREEN : EDU_COL_BTN_DARK), 0);

    for (int i = 0; i < MOSAICO_MODULE_MGR_SLOT_COUNT; ++i) {
        char text[72];
        uint32_t border_col = EDU_COL_CARD_BORDER;
        uint32_t text_col = EDU_COL_MUTED;
        const mosaico_module_mgr_info_t *mgr = &s_slots[i].mgr;

        if (mgr->presence != MOSAICO_MODULE_PRESENCE_PRESENT) {
            snprintf(text, sizeof(text), "EMPTY (No EEPROM)");
        } else if (mgr->descriptor_state != MOSAICO_MODULE_DESCRIPTOR_VALID) {
            snprintf(text, sizeof(text), "EEPROM INVALID (%s)",
                     esp_err_to_name(mgr->last_error));
            border_col = EDU_COL_CORAL;
            text_col = EDU_COL_CORAL;
        } else if (s_slots[i].recognized) {
            const edu_module_desc_t *desc = edu_get_module_desc(s_slots[i].mod_id);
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
        const bool in_left = s_slots[MOSAICO_MODULE_MGR_SLOT_LEFT].recognized &&
                             s_slots[MOSAICO_MODULE_MGR_SLOT_LEFT].mod_id == (edu_mod_id_t)m;
        const bool in_right = s_slots[MOSAICO_MODULE_MGR_SLOT_RIGHT].recognized &&
                              s_slots[MOSAICO_MODULE_MGR_SLOT_RIGHT].mod_id == (edu_mod_id_t)m;
        lv_obj_set_style_bg_color(s_mod_cards[m], lv_color_hex(EDU_COL_CARD), 0);
        if (in_left || in_right) {
            lv_label_set_text(s_mod_badges[m],
                              (in_left && in_right) ? "L+R" : (in_left ? "L" : "R"));
            lv_obj_remove_flag(s_mod_badges[m], LV_OBJ_FLAG_HIDDEN);
        } else {
            lv_obj_add_flag(s_mod_badges[m], LV_OBJ_FLAG_HIDDEN);
        }
    }

    lv_label_set_text(s_status_lbl, s_status_text);
    lv_obj_set_style_text_color(s_status_lbl, lv_color_hex(s_status_col), 0);
}

static void build_programmer_ui(void)
{
    lv_obj_t *screen = lv_screen_active();
    lv_obj_set_style_bg_color(screen, lv_color_hex(EDU_COL_BG), 0);
    lv_obj_set_style_bg_opa(screen, LV_OPA_COVER, 0);
    lv_obj_set_style_pad_all(screen, 0, 0);
    lv_obj_remove_flag(screen, LV_OBJ_FLAG_SCROLLABLE);

    s_program_back_btn = edu_ui_make_btn(
        screen, "< HUB", EDU_COL_BTN_DARK, 14, 14, 74, 36,
        leave_programmer, NULL, NULL);
    lv_obj_t *title = edu_ui_make_label(
        screen, "EEPROM PROGRAM", EDU_COL_TEXT, &lv_font_montserrat_20);
    lv_obj_set_pos(title, 106, 20);
    lv_obj_t *warning = edu_ui_make_label(
        screen, "Writes the selected descriptor and verifies all bytes",
        EDU_COL_AMBER, &lv_font_montserrat_14);
    lv_obj_set_pos(warning, 16, 62);

    lv_obj_t *slot_card = edu_ui_make_card(screen, 16, 92, 448, 82);
    edu_ui_make_label(slot_card, "TARGET SLOT", EDU_COL_CYAN,
                      &lv_font_montserrat_14);
    s_program_slot_lbl = edu_ui_make_label(
        slot_card, "", EDU_COL_TEXT, &lv_font_montserrat_16);
    lv_obj_set_pos(s_program_slot_lbl, 10, 34);
    edu_ui_make_btn(slot_card, "CHANGE", EDU_COL_BTN_DARK,
                    326, 20, 98, 42, on_program_slot, NULL, NULL);

    lv_obj_t *type_card = edu_ui_make_card(screen, 16, 184, 448, 112);
    edu_ui_make_label(type_card, "EDUCATION MODULE PROFILE", EDU_COL_CYAN,
                      &lv_font_montserrat_14);
    s_program_type_lbl = edu_ui_make_label(
        type_card, "", EDU_COL_TEXT, &lv_font_montserrat_16);
    lv_obj_set_width(s_program_type_lbl, 420);
    lv_obj_set_pos(s_program_type_lbl, 10, 38);
    edu_ui_make_btn(type_card, "<", EDU_COL_BTN_DARK,
                    10, 70, 56, 32, on_program_module,
                    (void *)(intptr_t)-1, NULL);
    edu_ui_make_btn(type_card, ">", EDU_COL_BTN_DARK,
                    368, 70, 56, 32, on_program_module,
                    (void *)(intptr_t)1, NULL);

    lv_obj_t *status_card = edu_ui_make_card(screen, 16, 306, 448, 82);
    s_program_status_lbl = edu_ui_make_label(
        status_card, s_program_status, EDU_COL_MUTED,
        &lv_font_montserrat_16);
    lv_obj_set_width(s_program_status_lbl, 424);
    lv_label_set_long_mode(s_program_status_lbl, LV_LABEL_LONG_WRAP);
    lv_obj_center(s_program_status_lbl);

    s_program_write_btn = edu_ui_make_btn(
        screen, "PROGRAM + VERIFY", EDU_COL_CORAL,
        112, 404, 256, 52, on_program_write, NULL, NULL);
    s_program_busy = false;
    portENTER_CRITICAL(&s_program_lock);
    strlcpy(s_program_status,
            "Select slot and module, then press PROGRAM",
            sizeof(s_program_status));
    s_program_status_color = EDU_COL_MUTED;
    portEXIT_CRITICAL(&s_program_lock);
    s_program_timer = lv_timer_create(program_timer_cb, 100, NULL);
    program_timer_cb(s_program_timer);
}

static void build_hub_ui(void)
{
    lv_obj_t *screen = lv_screen_active();
    lv_obj_set_style_bg_color(screen, lv_color_hex(EDU_COL_BG), 0);
    lv_obj_set_style_bg_opa(screen, LV_OPA_COVER, 0);
    lv_obj_set_style_pad_all(screen, 0, 0);
    lv_obj_remove_flag(screen, LV_OBJ_FLAG_SCROLLABLE);

    lv_obj_t *title =
        edu_ui_make_label(screen, "EDU KIT", EDU_COL_TEXT, &lv_font_montserrat_20);
    lv_obj_set_pos(title, 16, 15);

    edu_ui_make_btn(screen, "EEPROM PROGRAM", EDU_COL_CORAL,
                    166, 10, 140, 34, open_programmer, NULL, NULL);
    s_auto_btn = edu_ui_make_btn(screen, "AUTO-OPEN: ON", EDU_COL_GREEN,
                                 314, 10, 150, 34,
                                 on_auto_open_toggle, NULL, &s_auto_btn_lbl);

    static const char *const slot_titles[MOSAICO_MODULE_MGR_SLOT_COUNT] = {
        "LEFT SLOT (H2 | 0x50)",
        "RIGHT SLOT (H1 | 0x51)",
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
            snprintf(line2, sizeof(line2), "0x%02X:%u | %s",
                     desc->board_type, desc->board_id, desc->card_sub);
        } else {
            snprintf(line2, sizeof(line2), "0x%02X | %s",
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
}

void app_main(void)
{
    ESP_LOGI(TAG, "Starting ESP-Mosaico Education Kit Hub");
    ESP_ERROR_CHECK(mosaico_module_mgr_init(NULL));

    bsp_display_config_t display_config = BSP_DISPLAY_DEFAULT_CONFIG();
    display_config.enable_touch = true;
    ESP_ERROR_CHECK(bsp_display_start_with_config(&display_config) ? ESP_OK : ESP_FAIL);
    ESP_ERROR_CHECK(bsp_display_brightness_set(80));

    ESP_ERROR_CHECK(bsp_display_lock(-1) ? ESP_OK : ESP_FAIL);
    build_hub_ui();
    s_hub_timer = lv_timer_create(hub_timer_cb, 150, NULL);
    bsp_display_unlock();
    ESP_ERROR_CHECK(s_hub_timer ? ESP_OK : ESP_ERR_NO_MEM);
    (void)mosaico_module_mgr_request_rescan(MOSAICO_MODULE_MGR_SLOT_AUTO);
}
