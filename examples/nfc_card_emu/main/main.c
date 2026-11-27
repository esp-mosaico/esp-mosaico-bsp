/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file main.c
 * @brief Passive NFC Forum Type 4A Smart Card Emulation using FSV9512 on ESP-Mosaico.
 *
 * Tap a smartphone to play Christmas classic "Jingle Bells":
 *   1. Bilibili Web Play (default, no app needed, Android & iOS browser player)
 *   2. QQ Music App (URI + Android AAR auto-play)
 *   3. NetEase Cloud Music App (URI + Android AAR auto-play)
 */

#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "bsp/esp_mosaico.h"
#include "ce_ui.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "fsv9512_ce.h"
#include "sdkconfig.h"
#include "t4t_emu.h"

static const char *TAG = "nfc_card_emu";

#define POWER_SETTLE_MS         25
#define RETRY_INTERVAL_MS       1000
#define LISTEN_POLL_MS          2
#define SESSION_RX_TIMEOUT_MS   180
#define SERVED_BANNER_HOLD_US   2200000LL
#define HAPTIC_COOLDOWN_US      1500000LL
#define RF_FIELD_HOLD_US        750000LL
#define MAX_CONSECUTIVE_ERRS    6

typedef enum {
    CARD_KIND_URI = 0,
    CARD_KIND_WIFI_WSC,
    CARD_KIND_APP_LAUNCH,
} nfc_card_kind_t;

typedef struct {
    nfc_card_kind_t kind;
    const char *arg1;        /**< URI / Wi-Fi SSID / App URI scheme */
    const char *arg2;        /**< Wi-Fi password / Android AAR package name */
    const char *ready_hint;  /**< Hint shown while waiting for smartphone tap */
    ce_site_view_t view;
    fsv9512_ce_card_params_t hw_params;
} nfc_card_def_t;

/* Bilibili clean embedded HTML5 web player (no app required, works in mobile browser). */
#define BILIBILI_WEB_PLAY_URI \
    "https://player.bilibili.com/player.html?bvid=" CONFIG_NFC_CE_BILIBILI_BVID "&autoplay=1"

/* QQ Music deep link (auto-play on both Android and iOS when QQ Music is installed). */
#define QQMUSIC_PLAY_URI \
    "qqmusic://qq.com/media/playSonglist?p=" \
    "%7B%22song%22%3A%5B%7B%22type%22%3A%220%22%2C%22songmid%22%3A%22" \
    CONFIG_NFC_CE_QQMUSIC_SONGMID \
    "%22%7D%5D%2C%22action%22%3A%22play%22%7D"

/* NetEase Cloud Music deep link (auto-play on both Android and iOS when NetEase is installed). */
#define NETEASE_PLAY_URI \
    "orpheus://song/" CONFIG_NFC_CE_NETEASE_SONGID "/?autoplay=1"

/* 3 music cards (Android & iOS compatible):
 *   1. Bilibili Web Play (no app needed)
 *   2. QQ Music App (auto-play)
 *   3. NetEase Cloud Music App (auto-play)
 * Each uses a distinct UID tail (08:E5:73:01..03) so phones immediately trigger on card switch.
 */
static const nfc_card_def_t s_cards[] = {
    {
        .kind = CARD_KIND_URI,
        .arg1 = BILIBILI_WEB_PLAY_URI,
        .ready_hint = "No app needed - tap phone to open Bilibili Web player",
        .view = {
            .name = "Bilibili Web Play",
            .detail = "Jingle Bells (HD Lyrics) - No App",
            .badge = "WEB PLAY",
            .ndef_label = "NDEF URI",
            .uid_str = "08:E5:73:01",
            .accent_rgb = 0xFB7299,
        },
        .hw_params = {.sens_res = {0x04, 0x00}, .uid_tail = {0xE5, 0x73, 0x01}, .sel_res = 0x20},
    },
    {
        .kind = CARD_KIND_APP_LAUNCH,
        .arg1 = QQMUSIC_PLAY_URI,
        .arg2 = "com.tencent.qqmusic",
        .ready_hint = "Tap phone to auto-play Jingle Bells in QQ Music App",
        .view = {
            .name = "QQ Music: Jingle Bells",
            .detail = "Children's Christmas Favorites",
            .badge = "QQ MUSIC",
            .ndef_label = "URI + AAR",
            .uid_str = "08:E5:73:02",
            .accent_rgb = 0x31C27C,
        },
        .hw_params = {.sens_res = {0x04, 0x00}, .uid_tail = {0xE5, 0x73, 0x02}, .sel_res = 0x20},
    },
    {
        .kind = CARD_KIND_APP_LAUNCH,
        .arg1 = NETEASE_PLAY_URI,
        .arg2 = "com.netease.cloudmusic",
        .ready_hint = "Tap phone to auto-play Jingle Bells in NetEase Music App",
        .view = {
            .name = "NetEase: Jingle Bells",
            .detail = "Children's Christmas Favorites",
            .badge = "NETEASE",
            .ndef_label = "URI + AAR",
            .uid_str = "08:E5:73:03",
            .accent_rgb = 0xE60026,
        },
        .hw_params = {.sens_res = {0x04, 0x00}, .uid_tail = {0xE5, 0x73, 0x03}, .sel_res = 0x20},
    },
};

#define CARD_COUNT (sizeof(s_cards) / sizeof(s_cards[0]))

static bool s_led_available;
static bool s_motor_available;
static esp_timer_handle_t s_feedback_timer;

static void feedback_off_cb(void *arg)
{
    (void)arg;
    if (s_led_available) {
        (void)bsp_led_set(false);
    }
    if (s_motor_available) {
        (void)bsp_motor_set(false);
    }
}

static void init_feedback(void)
{
    bsp_board_variant_t variant = BSP_BOARD_VARIANT_V1_0;
    if (bsp_board_variant_get(&variant) == ESP_OK && variant == BSP_BOARD_VARIANT_V1_0) {
        if (bsp_led_init() == ESP_OK) {
            (void)bsp_led_set(false);
            s_led_available = true;
        }
    }
    if (bsp_motor_init() == ESP_OK) {
        s_motor_available = true;
    }

    const esp_timer_create_args_t timer_args = {
        .callback = feedback_off_cb,
        .name = "ce_haptic",
    };
    (void)esp_timer_create(&timer_args, &s_feedback_timer);
}

/* Non-blocking single haptic/LED pulse so AutoColl listening is never delayed. */
static void trigger_feedback_async(unsigned duration_ms)
{
    if (s_led_available) {
        (void)bsp_led_set(true);
    }
    if (s_motor_available) {
        (void)bsp_motor_set(true);
    }
    if (s_feedback_timer) {
        (void)esp_timer_stop(s_feedback_timer);
        (void)esp_timer_start_once(s_feedback_timer, (uint64_t)duration_ms * 1000ULL);
    }
}

static esp_err_t probe_fsv9512(i2c_master_bus_handle_t bus,
                               fsv9512_ce_handle_t *out_ce,
                               uint8_t *out_addr,
                               uint8_t *out_ver,
                               bool *out_is_ws1850s)
{
    *out_is_ws1850s = false;
    uint8_t candidates[9];
    size_t count = 0;
    candidates[count++] = CONFIG_NFC_CE_I2C_ADDR;
#if CONFIG_NFC_CE_I2C_AUTO_DETECT
    for (uint8_t addr = FSV9512_CE_I2C_ADDR_MIN_EA0; addr <= FSV9512_CE_I2C_ADDR_MAX_EA0; ++addr) {
        if (addr != CONFIG_NFC_CE_I2C_ADDR) {
            candidates[count++] = addr;
        }
    }
#endif

    esp_err_t last_err = ESP_ERR_NOT_FOUND;
    for (size_t i = 0; i < count; ++i) {
        const uint8_t addr = candidates[i];
        if (i2c_master_probe(bus, addr, 50) != ESP_OK) {
            continue;
        }
        const fsv9512_ce_config_t cfg = {
            .i2c_bus = bus,
            .i2c_addr = addr,
            .scl_speed_hz = CONFIG_NFC_CE_I2C_CLOCK_HZ,
            .gsnoff_reg = CONFIG_NFC_CE_GSNOFF_REG,
        };
        fsv9512_ce_handle_t ce = NULL;
        esp_err_t ret = fsv9512_ce_new(&cfg, &ce);
        if (ret == ESP_OK) {
            uint8_t ver = 0;
            (void)fsv9512_ce_read_version(ce, &ver);
            *out_ce = ce;
            *out_addr = addr;
            *out_ver = ver;
            return ESP_OK;
        }
        if (ret == ESP_ERR_NOT_SUPPORTED) {
            *out_is_ws1850s = true;
            return ret;
        }
        last_err = ret;
    }
    return last_err;
}

static esp_err_t apply_card(fsv9512_ce_handle_t ce,
                            t4t_emu_ctx_t *t4t,
                            const nfc_card_def_t *card,
                            bool enable_listen)
{
    switch (card->kind) {
    case CARD_KIND_URI:
        ESP_ERROR_CHECK(t4t_emu_init_uri(t4t, card->arg1));
        break;
    case CARD_KIND_WIFI_WSC:
        ESP_ERROR_CHECK(t4t_emu_init_wifi_wsc(t4t, card->arg1, card->arg2));
        break;
    case CARD_KIND_APP_LAUNCH:
        ESP_ERROR_CHECK(t4t_emu_init_app_launch(t4t, card->arg1, card->arg2));
        break;
    }

    esp_err_t ret = fsv9512_ce_set_card_params(ce, &card->hw_params);
    if (ret != ESP_OK) {
        return ret;
    }

    if (enable_listen) {
        return fsv9512_ce_start_listen(ce);
    }
    return fsv9512_ce_stop_listen(ce);
}

typedef struct {
    bool served;
    unsigned frames;
    uint32_t duration_us;
    esp_err_t end_err;
    uint8_t first_rx[8];
    uint8_t first_rx_len;
    uint8_t last_rx[8];
    uint8_t last_rx_len;
    fsv9512_ce_diag_t fail_diag;
    char summary[96];
} t4t_session_stats_t;

typedef struct {
    bool in_window;
    int64_t start_us;
    bool prev_raw_rf;
    unsigned rf_edges;
    unsigned uid_selected_cnt;
    unsigned rf_err_cnt;
    unsigned t4t_cnt;
    unsigned served_cnt;
    fsv9512_ce_diag_t last_uid_diag;
    fsv9512_ce_diag_t last_err_diag;
} rf_window_diag_t;

static void format_hex_short(const uint8_t *buf, size_t len, char *out, size_t out_size)
{
    size_t pos = 0;
    for (size_t i = 0; i < len && pos + 3 < out_size; ++i) {
        pos += (size_t)snprintf(out + pos, out_size - pos, "%s%02X", i ? " " : "", buf[i]);
    }
    if (pos == 0 && out_size > 0) {
        out[0] = '\0';
    }
}

static void run_t4t_session(fsv9512_ce_handle_t ce,
                            t4t_emu_ctx_t *t4t,
                            const nfc_card_def_t *card,
                            const uint8_t *first_rx,
                            size_t first_rx_len,
                            t4t_session_stats_t *out_stats)
{
    /* Keep UART logging & UI updates completely OUT of the RF loop and AFTER re-arming AutoColl!
     * ISO/IEC 14443-4 FWT_activation (RATS -> ATS) is 4.833 ms, and phones often issue a
     * follow-up WUPA/REQA milliseconds after DESELECT.
     */
    memset(out_stats, 0, sizeof(*out_stats));
    snprintf(out_stats->summary, sizeof(out_stats->summary), "Phone detected (%s)", card->view.uid_str);

    uint8_t rx_buf[FSV9512_CE_MAX_FRAME_BYTES];
    uint8_t tx_buf[T4T_MAX_FRAME_SIZE];
    size_t rx_len = first_rx_len;
    if (rx_len > sizeof(rx_buf)) {
        rx_len = sizeof(rx_buf);
    }
    memcpy(rx_buf, first_rx, rx_len);
    out_stats->first_rx_len = (uint8_t)((rx_len < sizeof(out_stats->first_rx)) ? rx_len : sizeof(out_stats->first_rx));
    memcpy(out_stats->first_rx, rx_buf, out_stats->first_rx_len);

    const int64_t t_start = esp_timer_get_time();

    for (unsigned step = 0; step < 32; ++step) {
        out_stats->last_rx_len = (uint8_t)((rx_len < sizeof(out_stats->last_rx)) ? rx_len : sizeof(out_stats->last_rx));
        memcpy(out_stats->last_rx, rx_buf, out_stats->last_rx_len);

        size_t tx_len = 0;
        t4t_step_result_t step_res;
        t4t_emu_process_frame(t4t, rx_buf, rx_len, tx_buf, sizeof(tx_buf), &tx_len, &step_res);
        out_stats->frames = step + 1;

        if (step_res.summary[0] != '\0') {
            snprintf(out_stats->summary, sizeof(out_stats->summary), "%s", step_res.summary);
        }
        if (step_res.ndef_read_complete) {
            out_stats->served = true;
        }

        if (!step_res.send_response) {
            break;
        }

        if (step_res.end_session) {
            (void)fsv9512_ce_target_transceive(ce, tx_buf, tx_len, NULL, NULL, 0);
            break;
        }

        size_t next_rx_len = sizeof(rx_buf);
        out_stats->end_err = fsv9512_ce_target_transceive(ce, tx_buf, tx_len,
                                                          rx_buf, &next_rx_len,
                                                          SESSION_RX_TIMEOUT_MS);
        if (out_stats->end_err != ESP_OK) {
            fsv9512_ce_get_last_diag(ce, &out_stats->fail_diag);
            break;
        }
        rx_len = next_rx_len;
    }

    out_stats->duration_us = (uint32_t)(esp_timer_get_time() - t_start);
    if (out_stats->served) {
        snprintf(out_stats->summary, sizeof(out_stats->summary), "Triggered: %s", card->view.name);
    }
}

void app_main(void)
{
    ce_site_view_t views[CARD_COUNT];
    for (size_t i = 0; i < CARD_COUNT; ++i) {
        views[i] = s_cards[i].view;
    }

    ESP_ERROR_CHECK(ce_ui_init(views, CARD_COUNT));
    init_feedback();

    ESP_ERROR_CHECK(bsp_subboard_init());
    i2c_master_bus_handle_t i2c_bus = bsp_subboard_get_i2c_bus();
    if (!i2c_bus) {
        ESP_LOGE(TAG, "Subboard I2C bus unavailable");
        ce_ui_set_hardware(false, "Subboard I2C bus unavailable");
        ce_ui_update_status(CE_STATE_OFFLINE, "Hardware initialization failed", 0);
        return;
    }
    vTaskDelay(pdMS_TO_TICKS(POWER_SETTLE_MS));

    fsv9512_ce_handle_t ce = NULL;
    t4t_emu_ctx_t t4t = {0};
    ce_ui_command_t applied_cmd = {.selected_index = 0, .enabled = true, .change_gen = 0};
    uint32_t tap_count = 0;
    unsigned consecutive_errs = 0;
    bool last_ext_rf = false;
    int64_t served_banner_until_us = 0;
    int64_t haptic_cooldown_until_us = 0;
    int64_t rf_field_hold_until_us = 0;
    unsigned fast_poll_ticks = 0;
    rf_window_diag_t rf_diag = {0};
    char last_summary[96] = "Tap smartphone near antenna to trigger";

    while (true) {
        if (!ce) {
            uint8_t addr = 0;
            uint8_t ver = 0;
            bool is_ws1850s = false;
            esp_err_t ret = probe_fsv9512(i2c_bus, &ce, &addr, &ver, &is_ws1850s);
            if (ret != ESP_OK) {
                if (is_ws1850s) {
                    ce_ui_set_hardware(false, "WS1850S detected (v0x15) - Card Emulation needs FSV9512");
                    ce_ui_update_status(CE_STATE_OFFLINE, "Swap to FSV9512 subboard for Card Emulation", tap_count);
                } else {
                    ce_ui_set_hardware(false, "Waiting for FSV9512 on subboard I2C (0x28..0x2F)...");
                    ce_ui_update_status(CE_STATE_OFFLINE, "Attach FSV9512 NFC subboard", tap_count);
                }
                vTaskDelay(pdMS_TO_TICKS(RETRY_INTERVAL_MS));
                continue;
            }

            char hw_line[72];
            snprintf(hw_line, sizeof(hw_line), "FSV9512  I2C 0x%02X  v0x%02X  %lukHz  GsN 0x%02X",
                     addr, ver, (unsigned long)(CONFIG_NFC_CE_I2C_CLOCK_HZ / 1000U),
                     (unsigned)CONFIG_NFC_CE_GSNOFF_REG);
            ESP_LOGI(TAG, "%s", hw_line);
            char rf_regs_line[160];
            if (fsv9512_ce_dump_rf_regs(ce, rf_regs_line, sizeof(rf_regs_line)) == ESP_OK) {
                ESP_LOGI(TAG, "RF regs: %s", rf_regs_line);
            }
            ce_ui_set_hardware(true, hw_line);
            applied_cmd.change_gen = 0;
            consecutive_errs = 0;
        }

        /* Apply any card switch from dropdown or pause/resume toggle. */
        ce_ui_command_t req_cmd;
        ce_ui_get_command(&req_cmd);
        if (req_cmd.change_gen != applied_cmd.change_gen) {
            const size_t idx = (req_cmd.selected_index < CARD_COUNT) ? req_cmd.selected_index : 0;
            const nfc_card_def_t *card = &s_cards[idx];
            esp_err_t ret = apply_card(ce, &t4t, card, req_cmd.enabled);
            if (ret != ESP_OK) {
                ESP_LOGW(TAG, "apply_card failed (%s)", esp_err_to_name(ret));
                ++consecutive_errs;
            } else {
                applied_cmd = req_cmd;
                applied_cmd.selected_index = idx;
                consecutive_errs = 0;
                served_banner_until_us = 0;
                last_ext_rf = false;
                ESP_LOGI(TAG, "Card active: [%s] %s  UID=%s  NDEF=%uB (%s)",
                         card->view.name, card->view.detail, card->view.uid_str,
                         (unsigned)t4t.ndef_file_len,
                         req_cmd.enabled ? "EMULATING" : "PAUSED");
                if (req_cmd.enabled) {
                    snprintf(last_summary, sizeof(last_summary), "%s", card->ready_hint);
                    ce_ui_update_status(CE_STATE_READY, last_summary, tap_count);
                } else {
                    ce_ui_update_status(CE_STATE_PAUSED, "Card emulation paused", tap_count);
                }
            }
        }

        if (!applied_cmd.enabled) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        fsv9512_ce_event_t evt = FSV9512_CE_EVT_NONE;
        bool ext_rf = false;
        uint8_t first_rx[FSV9512_CE_MAX_FRAME_BYTES];
        size_t first_rx_len = sizeof(first_rx);

        esp_err_t ret = fsv9512_ce_poll_listen(ce, &evt, &ext_rf, first_rx, &first_rx_len);
        if (ret != ESP_OK) {
            if (++consecutive_errs >= MAX_CONSECUTIVE_ERRS) {
                ESP_LOGW(TAG, "FSV9512 I2C lost (%s) - re-probing", esp_err_to_name(ret));
                (void)fsv9512_ce_del(ce);
                ce = NULL;
            }
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        consecutive_errs = 0;

        const nfc_card_def_t *card = &s_cards[applied_cmd.selected_index];
        if (evt == FSV9512_CE_EVT_ACTIVATED_RX) {
            t4t_session_stats_t stats;
            run_t4t_session(ce, &t4t, card, first_rx, first_rx_len, &stats);

            /* Re-arm AutoColl FIRST (zero blind window before any UART logging or UI work!). */
            if (fsv9512_ce_start_listen(ce) != ESP_OK) {
                ++consecutive_errs;
            }

            ++rf_diag.t4t_cnt;
            if (stats.served) {
                ++rf_diag.served_cnt;
                const int64_t now_us = esp_timer_get_time();
                ++tap_count;
                served_banner_until_us = now_us + SERVED_BANNER_HOLD_US;
                snprintf(last_summary, sizeof(last_summary), "%s", stats.summary);
                ce_ui_update_status(CE_STATE_SERVED_OK, last_summary, tap_count);
                if (now_us >= haptic_cooldown_until_us) {
                    haptic_cooldown_until_us = now_us + HAPTIC_COOLDOWN_US;
                    trigger_feedback_async(50);
                }
                ESP_LOGI(TAG, "Action sent: [%s] %s (%u frames, %lums, taps=%lu)",
                         card->view.name, card->view.detail, stats.frames,
                         (unsigned long)(stats.duration_us / 1000U), (unsigned long)tap_count);
            } else {
                char rx0_hex[28];
                char rxn_hex[28];
                format_hex_short(stats.first_rx, stats.first_rx_len, rx0_hex, sizeof(rx0_hex));
                format_hex_short(stats.last_rx, stats.last_rx_len, rxn_hex, sizeof(rxn_hex));
                if (stats.end_err != ESP_OK) {
                    const fsv9512_ce_diag_t *d = &stats.fail_diag;
                    ESP_LOGI(TAG,
                             "T4T fail (%u fr, %lums, %s) rx0=[%s] rxN=[%s] diag(Cmd=%02X S1=%02X S2=%02X CI=%02X DI=%02X Err=%02X Fifo=%02X Mif=%02X)",
                             stats.frames, (unsigned long)(stats.duration_us / 1000U),
                             esp_err_to_name(stats.end_err), rx0_hex, rxn_hex,
                             d->cmd, d->status1, d->status2, d->com_irq, d->div_irq,
                             d->err, d->fifo_level, d->mif_nfc);
                } else {
                    ESP_LOGI(TAG, "T4T probe (%u fr, %lums) rx0=[%s] rxN=[%s] (%s)",
                             stats.frames, (unsigned long)(stats.duration_us / 1000U),
                             rx0_hex, rxn_hex, stats.summary);
                }
            }
            fast_poll_ticks = 0;
            continue;
        }

        if (evt == FSV9512_CE_EVT_UID_SELECTED) {
            fsv9512_ce_get_last_diag(ce, &rf_diag.last_uid_diag);
            ++rf_diag.uid_selected_cnt;
            (void)fsv9512_ce_start_listen(ce);
            fast_poll_ticks = 0;
            continue;
        }

        if (evt == FSV9512_CE_EVT_RF_ERROR) {
            fsv9512_ce_get_last_diag(ce, &rf_diag.last_err_diag);
            ++rf_diag.rf_err_cnt;
            (void)fsv9512_ce_start_listen(ce);
            fast_poll_ticks = 0;
            continue;
        }

        const int64_t now_us = esp_timer_get_time();
        if (ext_rf != rf_diag.prev_raw_rf) {
            rf_diag.prev_raw_rf = ext_rf;
            if (rf_diag.in_window) {
                ++rf_diag.rf_edges;
            }
        }
        if (ext_rf) {
            rf_field_hold_until_us = now_us + RF_FIELD_HOLD_US;
        }
        const bool rf_debounced = ext_rf || (now_us < rf_field_hold_until_us);

        /* Track phone proximity window and dump low-level AutoColl summary when phone leaves (or every 2s). */
        if (rf_debounced && !rf_diag.in_window) {
            memset(&rf_diag, 0, sizeof(rf_diag));
            rf_diag.in_window = true;
            rf_diag.start_us = now_us;
            rf_diag.prev_raw_rf = ext_rf;
            ESP_LOGI(TAG, "RF FIELD ON (phone approaching)");
        } else if (rf_diag.in_window && (!rf_debounced || (now_us - rf_diag.start_us) >= 2000000LL)) {
            const uint32_t win_ms = (uint32_t)((now_us - rf_diag.start_us) / 1000LL);
            const bool has_activity = (rf_diag.rf_edges > 0) || (rf_diag.t4t_cnt > 0) ||
                                      (rf_diag.served_cnt > 0) || (rf_diag.uid_selected_cnt > 0) ||
                                      (rf_diag.rf_err_cnt > 0);
            if (!rf_debounced || has_activity) {
                ESP_LOGI(TAG,
                         "RF window %lums: edges=%u t4t=%u served=%u uid_only=%u rf_err=%u",
                         (unsigned long)win_ms, rf_diag.rf_edges, rf_diag.t4t_cnt,
                         rf_diag.served_cnt, rf_diag.uid_selected_cnt, rf_diag.rf_err_cnt);
            } else {
                ESP_LOGD(TAG,
                         "RF window %lums: edges=0 t4t=0 served=0 uid_only=0 rf_err=0",
                         (unsigned long)win_ms);
            }
            if (rf_diag.uid_selected_cnt > 0) {
                const fsv9512_ce_diag_t *d = &rf_diag.last_uid_diag;
                ESP_LOGI(TAG, "  last UID_ONLY diag: Cmd=%02X S1=%02X S2=%02X CI=%02X DI=%02X Err=%02X Fifo=%02X Mif=%02X",
                         d->cmd, d->status1, d->status2, d->com_irq, d->div_irq,
                         d->err, d->fifo_level, d->mif_nfc);
            }
            if (rf_diag.rf_err_cnt > 0) {
                const fsv9512_ce_diag_t *d = &rf_diag.last_err_diag;
                ESP_LOGI(TAG, "  last RF_ERROR diag: Cmd=%02X S1=%02X S2=%02X CI=%02X DI=%02X Err=%02X Fifo=%02X Mif=%02X",
                         d->cmd, d->status1, d->status2, d->com_irq, d->div_irq,
                         d->err, d->fifo_level, d->mif_nfc);
            }
            if (rf_debounced) {
                /* Phone still held over antenna: start next 2s stats window. */
                rf_diag.start_us = now_us;
                rf_diag.rf_edges = 0;
                rf_diag.uid_selected_cnt = 0;
                rf_diag.rf_err_cnt = 0;
                rf_diag.t4t_cnt = 0;
                rf_diag.served_cnt = 0;
            } else {
                rf_diag.in_window = false;
            }
        }

        if (served_banner_until_us != 0 && now_us >= served_banner_until_us) {
            served_banner_until_us = 0;
            snprintf(last_summary, sizeof(last_summary), "%s", card->ready_hint);
            ce_ui_update_status(rf_debounced ? CE_STATE_RF_FIELD : CE_STATE_READY, last_summary, tap_count);
            last_ext_rf = rf_debounced;
        } else if (rf_debounced != last_ext_rf && served_banner_until_us == 0) {
            last_ext_rf = rf_debounced;
            if (rf_debounced) {
                ce_ui_update_status(CE_STATE_RF_FIELD, "Phone detected - hold steady briefly", tap_count);
            } else {
                ce_ui_update_status(CE_STATE_READY, card->ready_hint, tap_count);
            }
        }

        /* When an external 13.56 MHz phone RF field is present, poll every ~150 us
         * so RATS -> ATS responds well within the 4.833 ms ISO/IEC 14443-4 FWT_activation limit!
         */
        if (ext_rf) {
            esp_rom_delay_us(150);
            if (++fast_poll_ticks >= 25) {
                fast_poll_ticks = 0;
                vTaskDelay(1);
            }
        } else {
            fast_poll_ticks = 0;
            vTaskDelay(pdMS_TO_TICKS(LISTEN_POLL_MS));
        }
    }
}
