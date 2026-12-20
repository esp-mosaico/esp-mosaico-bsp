/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include "edu_kit_common.h"

#include <inttypes.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "mosaico_module_dual_nfc.h"

typedef enum {
    PAGE_READER = 0,
    PAGE_EMULATION,
} nfc_page_t;

typedef struct {
    nfc_page_t page;
    uint8_t version;
    bool tag_present;
    mosaico_dual_nfc_tag_t tag;
    uint8_t page_data[16];
    bool page_valid;
    uint32_t poll_count;
    uint32_t read_count;
    uint32_t write_count;
    uint32_t emulation_hits;
    char status[80];
    esp_err_t last_error;
} nfc_snapshot_t;

static mosaico_dual_nfc_handle_t s_handle;
static SemaphoreHandle_t s_lock;
static SemaphoreHandle_t s_done;
static atomic_bool s_running;
/* A mode change supersedes any pending I/O. Never defer writes across modes. */
enum { REQ_NONE = -1, REQ_READER = PAGE_READER, REQ_EMULATION = PAGE_EMULATION, REQ_READ, REQ_WRITE };
static atomic_int s_request = REQ_NONE;
static nfc_snapshot_t s_snap;

static lv_timer_t *s_ui_timer;
static lv_obj_t *s_reader_btn;
static lv_obj_t *s_emulation_btn;
static lv_obj_t *s_mode_lbl;
static lv_obj_t *s_version_lbl;
static lv_obj_t *s_uid_lbl;
static lv_obj_t *s_tag_meta_lbl;
static lv_obj_t *s_page_lbl;
static lv_obj_t *s_status_lbl;
static lv_obj_t *s_count_lbl;
static lv_obj_t *s_read_btn;
static lv_obj_t *s_write_btn;

static bool activate_tag(mosaico_dual_nfc_tag_t *tag)
{
    const esp_err_t ret = mosaico_dual_nfc_poll_tag(s_handle, tag);
    return ret == ESP_OK;
}

static void set_reader_mode(void)
{
    const esp_err_t ret = mosaico_dual_nfc_start_reader(s_handle);
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_snap.last_error = ret;
    if (ret == ESP_OK) {
        s_snap.page = PAGE_READER;
        s_snap.tag_present = false;
        s_snap.page_valid = false;
        snprintf(s_snap.status, sizeof(s_snap.status), "RF field on - waiting for ISO14443A");
    }
    xSemaphoreGive(s_lock);
    (void)mosaico_dual_nfc_set_led(s_handle, 0, 40, 100);
}

static void set_emulation_mode(void)
{
    esp_err_t ret = mosaico_dual_nfc_stop_rf(s_handle);
    if (ret == ESP_OK) {
        ret = mosaico_dual_nfc_emulate_set_ndef_uri(
            s_handle, 0x04, "espressif.com/esp-mosaico");
    }
    if (ret == ESP_OK) {
        const mosaico_dual_nfc_card_config_t card = {
            .uid_tail = {0x45, 0x44, 0x55},
            .atqa = 0x0004,
            .sak = 0x00,
        };
        ret = mosaico_dual_nfc_start_card_emulation(s_handle, &card);
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_snap.last_error = ret;
    if (ret == ESP_OK) {
        s_snap.page = PAGE_EMULATION;
        s_snap.tag_present = false;
        s_snap.page_valid = false;
        snprintf(s_snap.status, sizeof(s_snap.status), "Emulating Type 2 Tag / NDEF URI");
    }
    xSemaphoreGive(s_lock);
    (void)mosaico_dual_nfc_set_led(s_handle, 80, 0, 100);
}

static void read_page4(void)
{
    mosaico_dual_nfc_tag_t tag = {0};
    esp_err_t ret = activate_tag(&tag) ? ESP_OK : ESP_ERR_NOT_FOUND;
    uint8_t data[16] = {0};
    if (ret == ESP_OK) {
        ret = mosaico_dual_nfc_tag_read_pages(s_handle, 4, data);
        (void)mosaico_dual_nfc_tag_halt(s_handle);
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_snap.last_error = ret;
    s_snap.page_valid = ret == ESP_OK;
    if (ret == ESP_OK) {
        s_snap.tag = tag;
        s_snap.tag_present = true;
        memcpy(s_snap.page_data, data, sizeof(data));
        s_snap.read_count++;
        snprintf(s_snap.status, sizeof(s_snap.status), "Read pages 4..7 OK");
    } else {
        snprintf(s_snap.status, sizeof(s_snap.status), "Read failed: %s", esp_err_to_name(ret));
    }
    xSemaphoreGive(s_lock);
}

static void write_page4(void)
{
    mosaico_dual_nfc_tag_t tag = {0};
    esp_err_t ret = activate_tag(&tag) ? ESP_OK : ESP_ERR_NOT_FOUND;
    const uint8_t payload[4] = {'E', 'D', 'U', '2'};
    if (ret == ESP_OK) {
        const int pending = atomic_load(&s_request);
        if (!s_running || pending == REQ_EMULATION || pending == REQ_READER) {
            ret = ESP_ERR_INVALID_STATE;
        } else {
            ret = mosaico_dual_nfc_tag_write_page(s_handle, 4, payload);
        }
        (void)mosaico_dual_nfc_tag_halt(s_handle);
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_snap.last_error = ret;
    if (ret == ESP_OK) {
        s_snap.page_valid = false;
        s_snap.write_count++;
        snprintf(s_snap.status, sizeof(s_snap.status), "Wrote page 4: 45 44 55 32");
    } else {
        snprintf(s_snap.status, sizeof(s_snap.status), "Write failed: %s", esp_err_to_name(ret));
    }
    xSemaphoreGive(s_lock);
}

static esp_err_t close_driver(void)
{
    if (!s_handle) return ESP_OK;
    esp_err_t ret = mosaico_dual_nfc_close(s_handle);
    if (ret == ESP_OK) s_handle = NULL;
    return ret;
}

static void worker_task(void *arg)
{
    (void)arg;
    set_reader_mode();
    uint32_t tick = 0;
    while (s_running) {
        const int request = atomic_exchange(&s_request, REQ_NONE);
        if (request == REQ_READER) set_reader_mode();
        if (request == REQ_EMULATION) set_emulation_mode();

        xSemaphoreTake(s_lock, portMAX_DELAY);
        const nfc_page_t page = s_snap.page;
        xSemaphoreGive(s_lock);
        if (page == PAGE_READER) {
            if (s_running && request == REQ_READ) {
                read_page4();
            }
            if (s_running && request == REQ_WRITE) {
                write_page4();
            }
            if ((tick % 4U) == 0U) {
                mosaico_dual_nfc_tag_t tag = {0};
                const esp_err_t ret = mosaico_dual_nfc_poll_tag(s_handle, &tag);
                xSemaphoreTake(s_lock, portMAX_DELAY);
                s_snap.poll_count++;
                s_snap.tag_present = ret == ESP_OK;
                if (ret == ESP_OK) {
                    const bool uid_changed =
                        s_snap.tag.uid_len != tag.uid_len ||
                        memcmp(s_snap.tag.uid, tag.uid, tag.uid_len) != 0;
                    s_snap.tag = tag;
                    if (uid_changed) {
                        s_snap.page_valid = false;
                        memset(s_snap.page_data, 0, sizeof(s_snap.page_data));
                    }
                } else {
                    s_snap.tag.uid_len = 0;
                    s_snap.page_valid = false;
                    memset(s_snap.page_data, 0, sizeof(s_snap.page_data));
                }
                xSemaphoreGive(s_lock);
                if (ret == ESP_OK) {
                    (void)mosaico_dual_nfc_tag_halt(s_handle);
                    (void)mosaico_dual_nfc_set_led(s_handle, 0, 120, 25);
                }
            }
        } else {
            bool interacted = false;
            const esp_err_t ret = mosaico_dual_nfc_emulate_step(s_handle, 40, &interacted);
            xSemaphoreTake(s_lock, portMAX_DELAY);
            if (ret != ESP_OK) {
                s_snap.last_error = ret;
            } else if (interacted) {
                s_snap.last_error = ESP_OK;
            }
            if (interacted) {
                s_snap.emulation_hits++;
                snprintf(s_snap.status, sizeof(s_snap.status),
                         "Phone/reader exchanged Type 2 commands");
            }
            xSemaphoreGive(s_lock);
            if (interacted) (void)mosaico_dual_nfc_set_led(s_handle, 100, 25, 100);
            if (ret != ESP_OK) vTaskDelay(1);
        }
        ++tick;
        if (page == PAGE_READER) vTaskDelay(pdMS_TO_TICKS(50));
    }

    if (s_handle) {
        (void)mosaico_dual_nfc_stop_rf(s_handle);
        (void)mosaico_dual_nfc_set_led(s_handle, 0, 0, 0);
        (void)edu_close_driver(close_driver);
    }
    xSemaphoreGive(s_done);
    vTaskDelete(NULL);
}

static void on_mode(lv_event_t *event)
{
    s_request = (int)(intptr_t)lv_event_get_user_data(event);
}

static void request_io(int request)
{
    int idle = REQ_NONE;
    atomic_compare_exchange_strong(&s_request, &idle, request);
}

static void on_read(lv_event_t *event) { (void)event; request_io(REQ_READ); }
static void on_write(lv_event_t *event) { (void)event; request_io(REQ_WRITE); }

static void uid_to_string(const mosaico_dual_nfc_tag_t *tag, char *out, size_t out_size)
{
    size_t used = 0;
    out[0] = '\0';
    for (uint8_t i = 0; i < tag->uid_len && used + 3 < out_size; ++i) {
        used += (size_t)snprintf(out + used, out_size - used, "%02X%s",
            tag->uid[i], i + 1U == tag->uid_len ? "" : ":");
    }
}

static void ui_timer_cb(lv_timer_t *timer)
{
    (void)timer;
    nfc_snapshot_t snap;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    snap = s_snap;
    xSemaphoreGive(s_lock);

    const bool reader = snap.page == PAGE_READER;
    lv_obj_set_style_bg_color(s_reader_btn,
        lv_color_hex(reader ? EDU_COL_CYAN : EDU_COL_BTN_DARK), 0);
    lv_obj_set_style_bg_color(s_emulation_btn,
        lv_color_hex(!reader ? EDU_COL_PURPLE : EDU_COL_BTN_DARK), 0);
    lv_label_set_text(s_mode_lbl, reader ? "READER / WRITER" : "CARD EMULATION");
    lv_obj_set_style_text_color(s_mode_lbl,
        lv_color_hex(reader ? EDU_COL_CYAN : EDU_COL_PURPLE), 0);
    char text[160];
    snprintf(text, sizeof(text), "FSV9512 VERSION 0x%02X", snap.version);
    lv_label_set_text(s_version_lbl, text);

    if (reader) {
        if (snap.tag_present) {
            char uid[40];
            uid_to_string(&snap.tag, uid, sizeof(uid));
            snprintf(text, sizeof(text), "UID  %s", uid);
            lv_label_set_text(s_uid_lbl, text);
            lv_obj_set_style_text_color(s_uid_lbl, lv_color_hex(EDU_COL_GREEN), 0);
            snprintf(text, sizeof(text), "ATQA 0x%04X    SAK 0x%02X",
                     snap.tag.atqa, snap.tag.sak);
            lv_label_set_text(s_tag_meta_lbl, text);
        } else {
            lv_label_set_text(s_uid_lbl, "WAITING FOR ISO14443A TAG");
            lv_obj_set_style_text_color(s_uid_lbl, lv_color_hex(EDU_COL_AMBER), 0);
            lv_label_set_text(s_tag_meta_lbl, "Bring card/phone near antenna");
        }
        if (snap.page_valid) {
            snprintf(text, sizeof(text),
                "P4..P7  %02X %02X %02X %02X  %02X %02X %02X %02X\n"
                "         %02X %02X %02X %02X  %02X %02X %02X %02X",
                snap.page_data[0], snap.page_data[1], snap.page_data[2], snap.page_data[3],
                snap.page_data[4], snap.page_data[5], snap.page_data[6], snap.page_data[7],
                snap.page_data[8], snap.page_data[9], snap.page_data[10], snap.page_data[11],
                snap.page_data[12], snap.page_data[13], snap.page_data[14], snap.page_data[15]);
            lv_label_set_text(s_page_lbl, text);
        } else {
            lv_label_set_text(s_page_lbl, "P4..P7  -- tap READ P4");
        }
        lv_obj_clear_state(s_read_btn, LV_STATE_DISABLED);
        lv_obj_clear_state(s_write_btn, LV_STATE_DISABLED);
    } else {
        lv_label_set_text(s_uid_lbl, "EMULATED UID  08:45:44:55");
        lv_obj_set_style_text_color(s_uid_lbl, lv_color_hex(EDU_COL_PURPLE), 0);
        lv_label_set_text(s_tag_meta_lbl, "TYPE 2 TAG  |  ATQA 0004  |  SAK 00");
        lv_label_set_text(s_page_lbl,
            "NDEF URI\nhttps://espressif.com/esp-mosaico\n\nHold a phone over the antenna.");
        lv_obj_add_state(s_read_btn, LV_STATE_DISABLED);
        lv_obj_add_state(s_write_btn, LV_STATE_DISABLED);
    }
    lv_label_set_text(s_status_lbl, snap.status);
    lv_obj_set_style_text_color(s_status_lbl,
        lv_color_hex(snap.last_error == ESP_OK ? EDU_COL_GREEN : EDU_COL_CORAL), 0);
    snprintf(text, sizeof(text), "POLL %" PRIu32 "  READ %" PRIu32
             "  WRITE %" PRIu32 "  EMU HIT %" PRIu32,
             snap.poll_count, snap.read_count, snap.write_count, snap.emulation_hits);
    lv_label_set_text(s_count_lbl, text);
}

esp_err_t edu_mod_dual_nfc_start(mosaico_module_mgr_slot_t slot, lv_obj_t *parent)
{
    if (s_running || !parent) return ESP_ERR_INVALID_STATE;
    if (!s_lock) s_lock = xSemaphoreCreateMutex();
    if (!s_done) s_done = xSemaphoreCreateBinary();
    if (!s_lock || !s_done) return ESP_ERR_NO_MEM;

    mosaico_dual_nfc_config_t cfg = MOSAICO_DUAL_NFC_DEFAULT_CONFIG();
    cfg.slot = slot;
    cfg.discovery_timeout_ms = 500;
    esp_err_t ret = mosaico_dual_nfc_open(&cfg, &s_handle);
    if (ret != ESP_OK) return ret;

    memset(&s_snap, 0, sizeof(s_snap));
    s_snap.page = PAGE_READER;
    strcpy(s_snap.status, "Opening Reader/Writer...");
    (void)mosaico_dual_nfc_get_chip_version(s_handle, &s_snap.version);

    edu_ui_add_back_btn(parent);
    lv_obj_t *title = edu_ui_make_label(parent, "DUAL-MODE NFC", EDU_COL_TEXT,
                                         &lv_font_montserrat_20);
    lv_obj_set_pos(title, 96, 19);
    s_version_lbl = edu_ui_make_label(parent, "FSV9512 VERSION --", EDU_COL_MUTED,
                                      &lv_font_montserrat_12);
    lv_obj_set_pos(s_version_lbl, 320, 45);

    s_reader_btn = edu_ui_make_btn(parent, "READER / WRITER", EDU_COL_CYAN,
                                   16, 64, 218, 48, on_mode,
                                   (void *)(intptr_t)PAGE_READER, NULL);
    s_emulation_btn = edu_ui_make_btn(parent, "CARD EMULATION", EDU_COL_BTN_DARK,
                                      246, 64, 218, 48, on_mode,
                                      (void *)(intptr_t)PAGE_EMULATION, NULL);

    lv_obj_t *card = edu_ui_make_card(parent, 16, 124, 448, 214);
    s_mode_lbl = edu_ui_make_label(card, "READER / WRITER", EDU_COL_CYAN,
                                   &lv_font_montserrat_14);
    s_uid_lbl = edu_ui_make_label(card, "WAITING FOR ISO14443A TAG", EDU_COL_AMBER,
                                  &lv_font_montserrat_20);
    lv_obj_set_pos(s_uid_lbl, 0, 34);
    lv_obj_set_width(s_uid_lbl, 424);
    lv_label_set_long_mode(s_uid_lbl, LV_LABEL_LONG_DOT);
    s_tag_meta_lbl = edu_ui_make_label(card, "Bring card/phone near antenna",
                                       EDU_COL_MUTED, &lv_font_montserrat_14);
    lv_obj_set_pos(s_tag_meta_lbl, 0, 68);
    s_page_lbl = edu_ui_make_label(card, "P4..P7  -- tap READ P4",
                                   EDU_COL_TEXT, &lv_font_montserrat_14);
    lv_obj_set_pos(s_page_lbl, 0, 102);
    s_status_lbl = edu_ui_make_label(card, "RF field starting...", EDU_COL_GREEN,
                                     &lv_font_montserrat_12);
    lv_obj_align(s_status_lbl, LV_ALIGN_BOTTOM_LEFT, 0, 0);

    s_read_btn = edu_ui_make_btn(parent, "READ P4..P7", EDU_COL_GREEN,
                                 16, 352, 218, 54, on_read, NULL, NULL);
    s_write_btn = edu_ui_make_btn(parent, "WRITE P4 = EDU2", EDU_COL_CORAL,
                                  246, 352, 218, 54, on_write, NULL, NULL);
    lv_obj_t *footer = edu_ui_make_card(parent, 16, 418, 448, 46);
    s_count_lbl = edu_ui_make_label(footer, "POLL 0  READ 0  WRITE 0  EMU HIT 0",
                                    EDU_COL_MUTED, &lv_font_montserrat_12);
    lv_obj_center(s_count_lbl);

    s_request = REQ_NONE;
    s_running = true;
    if (xTaskCreate(worker_task, "edu_dual_nfc", 5120, NULL, 5, NULL) != pdPASS) {
        s_running = false;
        (void)edu_close_driver(close_driver);
        return ESP_ERR_NO_MEM;
    }
    s_ui_timer = lv_timer_create(ui_timer_cb, 100, NULL);
    return ESP_OK;
}

void edu_mod_dual_nfc_stop(void)
{
    if (s_ui_timer) {
        lv_timer_delete(s_ui_timer);
        s_ui_timer = NULL;
    }
    if (s_running) {
        s_running = false;
        xSemaphoreTake(s_done, portMAX_DELAY);
    }
    s_request = REQ_NONE;
}

esp_err_t mod_dual_nfc_start(mosaico_module_mgr_slot_t slot, lv_obj_t *parent)
{
    return edu_mod_dual_nfc_start(slot, parent);
}

void mod_dual_nfc_stop(void)
{
    edu_mod_dual_nfc_stop();
}
