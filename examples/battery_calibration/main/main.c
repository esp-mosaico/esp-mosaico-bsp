/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file main.c
 * @brief Room-temperature BQ27220 discharge logger and analyzer on SPI NAND.
 */

#include <ctype.h>
#include <inttypes.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "bsp/esp_mosaico.h"
#include "cal_gauge.h"
#include "cal_recorder.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_lcd_panel_ops.h"
#include "esp_log.h"
#include "esp_pm.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "mosaico_nand_storage.h"
#include "sdkconfig.h"

#define CMD_MAX_LEN         96
#define CMD_QUEUE_DEPTH     4
#define STRIP_LINES         16
#define SELECT_WINDOW_MS    3000

typedef enum {
    APP_PHASE_SELECT = 0,
    APP_PHASE_RECORDING,
    APP_PHASE_MAINTENANCE,
} app_phase_t;

typedef struct {
    char text[CMD_MAX_LEN];
} cmd_msg_t;

static const char *TAG = "bat_cal";
static QueueHandle_t s_cmd_queue;
static atomic_int s_phase = APP_PHASE_SELECT;
static atomic_bool s_stop_recording;
static atomic_bool s_mode_toggle_req;
static bool s_led_available;
static bool s_motor_available;
static esp_lcd_panel_handle_t s_display_panel;
static bool s_display_on;

static void feedback_pulse(int count)
{
    for (int i = 0; i < count; ++i) {
        if (s_led_available) {
            (void)bsp_led_set(true);
        }
        if (s_motor_available) {
            (void)bsp_motor_set_strength(60);
        }
        vTaskDelay(pdMS_TO_TICKS(70));
        if (s_motor_available) {
            (void)bsp_motor_set_strength(0);
        }
        if (s_led_available) {
            (void)bsp_led_set(false);
        }
        if (i + 1 < count) {
            vTaskDelay(pdMS_TO_TICKS(120));
        }
    }
}

static bool stop_requested_cb(void)
{
    return atomic_load(&s_stop_recording);
}

static void enqueue_cmd(const char *text)
{
    if (!s_cmd_queue || !text) {
        return;
    }
    cmd_msg_t msg = {0};
    strlcpy(msg.text, text, sizeof(msg.text));
    (void)xQueueSend(s_cmd_queue, &msg, 0);
}

static void ai_button_cb(void *button_handle, void *user_data)
{
    (void)user_data;
    const button_event_t ev = iot_button_get_event(button_handle);
    const app_phase_t phase = (app_phase_t)atomic_load(&s_phase);

    if (phase == APP_PHASE_SELECT) {
        if (ev == BUTTON_SINGLE_CLICK) {
            atomic_store(&s_mode_toggle_req, true);
        }
        return;
    }
    if (phase == APP_PHASE_RECORDING) {
        if (ev == BUTTON_LONG_PRESS_START) {
            atomic_store(&s_stop_recording, true);
        }
        return;
    }

    /* Maintenance mode button shortcuts (usable without a UART0 input connection). */
    if (ev == BUTTON_SINGLE_CLICK) {
        enqueue_cmd("dump_latest");
    } else if (ev == BUTTON_DOUBLE_CLICK) {
        enqueue_cmd("analyze_all");
    } else if (ev == BUTTON_LONG_PRESS_START) {
        enqueue_cmd("format_if_needed");
    }
}

static esp_err_t init_button(void)
{
    button_handle_t buttons[BSP_BUTTON_NUM] = {0};
    int count = 0;
    ESP_RETURN_ON_ERROR(bsp_iot_button_create(buttons, &count, BSP_BUTTON_NUM), TAG, "create button failed");
    ESP_RETURN_ON_ERROR(iot_button_register_cb(buttons[BSP_BUTTON_AI], BUTTON_SINGLE_CLICK, NULL, ai_button_cb, NULL),
                        TAG, "register single click failed");
    ESP_RETURN_ON_ERROR(iot_button_register_cb(buttons[BSP_BUTTON_AI], BUTTON_DOUBLE_CLICK, NULL, ai_button_cb, NULL),
                        TAG, "register double click failed");
    ESP_RETURN_ON_ERROR(iot_button_register_cb(buttons[BSP_BUTTON_AI], BUTTON_LONG_PRESS_START, NULL, ai_button_cb, NULL),
                        TAG, "register long press failed");
    return ESP_OK;
}

static esp_err_t enable_display_load(void)
{
    if (!s_display_panel) {
        ESP_RETURN_ON_ERROR(bsp_display_new(NULL, &s_display_panel), TAG, "display init failed");
    } else if (!s_display_on) {
        ESP_RETURN_ON_ERROR(bsp_display_on(), TAG, "display wake failed");
    }
    s_display_on = true;

    const size_t strip_bytes = (size_t)BSP_LCD_H_RES * STRIP_LINES * sizeof(uint16_t);
    uint16_t *strip = (uint16_t *)heap_caps_malloc(strip_bytes, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    if (!strip) {
        strip = (uint16_t *)malloc(strip_bytes);
    }
    ESP_RETURN_ON_FALSE(strip != NULL, ESP_ERR_NO_MEM, TAG, "allocate display strip failed");
    memset(strip, 0xFF, strip_bytes);

    esp_err_t ret = ESP_OK;
    for (int y = 0; y < BSP_LCD_V_RES; y += STRIP_LINES) {
        int y_end = y + STRIP_LINES;
        if (y_end > BSP_LCD_V_RES) {
            y_end = BSP_LCD_V_RES;
        }
        ret = esp_lcd_panel_draw_bitmap(s_display_panel, 0, y, BSP_LCD_H_RES, y_end, strip);
        if (ret != ESP_OK) {
            break;
        }
    }

    /* Issue a synchronous SPI param command before freeing strip to drain inflight DMA. */
    if (ret == ESP_OK) {
        ret = bsp_display_brightness_set(CONFIG_BATCAL_LOAD_BRIGHTNESS);
    } else {
        (void)esp_lcd_panel_disp_on_off(s_display_panel, false);
        s_display_on = false;
    }

    free(strip);
    strip = NULL;
    ESP_RETURN_ON_ERROR(ret, TAG, "enable display load failed");
    return ESP_OK;
}

static void disable_display_load(void)
{
    if (s_display_panel && s_display_on) {
        (void)bsp_display_off();
        s_display_on = false;
    } else if (!s_display_panel) {
        (void)bsp_display_isolate_cs();
    }
}

static void shutdown_board(void)
{
    ESP_LOGI(TAG, "Unmounting NAND and shutting down safely");
    esp_err_t umount_ret = cal_storage_unmount();
    if (umount_ret != ESP_OK) {
        ESP_LOGE(TAG, "NAND unmount before shutdown failed: %s", esp_err_to_name(umount_ret));
    }
    if (s_display_panel) {
        (void)bsp_display_enter_deep_standby();
        s_display_on = false;
    } else {
        (void)bsp_display_isolate_cs();
    }
    (void)cal_gauge_deinit();
    (void)bsp_power_set_codec_3v3(false);
    (void)bsp_power_set_vcc_3v3(false);
    vTaskDelay(pdMS_TO_TICKS(50));

    /* Assert open-drain PWR_SW to cut battery rail; fall back to deep sleep if external power remains. */
    (void)bsp_power_set_shutdown(true);
    vTaskDelay(pdMS_TO_TICKS(500));
    bsp_power_enter_deep_sleep();
}

static bool detect_battery_discharge(int16_t *out_avg_ma)
{
    int32_t sum = 0;
    int valid = 0;
    for (int i = 0; i < 3; ++i) {
        cal_gauge_sample_t s = {0};
        if (cal_gauge_read(&s) == ESP_OK) {
            sum += s.current_ma;
            valid++;
        }
        vTaskDelay(pdMS_TO_TICKS(500));
    }
    const int16_t avg = valid > 0 ? (int16_t)(sum / valid) : 0;
    if (out_avg_ma) {
        *out_avg_ma = avg;
    }
    return avg <= -CONFIG_BATCAL_DISCHARGE_DETECT_MA;
}

static esp_err_t run_capture_session(cal_discharge_mode_t mode, bool shutdown_after)
{
    esp_err_t ret = ESP_OK;
    cal_stop_reason_t reason = CAL_STOP_ERROR;

    /* Switch phase up front so button/console input during display init cannot race with recording. */
    atomic_store(&s_stop_recording, false);
    atomic_store(&s_phase, APP_PHASE_RECORDING);

    if (!cal_storage_is_mounted()) {
        ESP_LOGE(TAG, "Cannot record: NAND storage is not mounted");
        ret = ESP_ERR_INVALID_STATE;
        goto finish;
    }

    if (mode == CAL_MODE_DISPLAY_LOAD) {
        ret = enable_display_load();
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "enable display load failed: %s", esp_err_to_name(ret));
            goto finish;
        }
    } else {
        disable_display_load();
    }

    /* Let load current settle before recording t=0. */
    vTaskDelay(pdMS_TO_TICKS(1000));

    const cal_record_config_t cfg = {
        .mode = mode,
        .cutoff_mv = CONFIG_BATCAL_CUTOFF_MV,
        .interval_ms = CONFIG_BATCAL_SAMPLE_INTERVAL_MS,
        .sync_every_samples = CONFIG_BATCAL_SYNC_EVERY_SAMPLES,
        .stop_requested = stop_requested_cb,
    };
    char filename[48] = {0};
    ret = cal_recorder_run(&cfg, filename, sizeof(filename), &reason);
    if (ret == ESP_OK && filename[0] != '\0') {
        ESP_LOGI(TAG, "Saved discharge log: %s/%s", CAL_LOG_DIR, filename);
    }

finish:
    /* If external 5 V power was plugged in, drop into maintenance mode instead of shutting down. */
    if (shutdown_after && reason != CAL_STOP_CHARGING) {
        shutdown_board();
    }

    disable_display_load();
    atomic_store(&s_phase, APP_PHASE_MAINTENANCE);
    return ret;
}

static void print_help(void)
{
    printf("\n=== Battery Calibration Console (UART0) ===\n");
    printf("Commands (UART0 stdin):\n");
    printf("  help                  Show this help\n");
    printf("  status                Show BQ27220 telemetry & Data Memory snapshot\n");
    printf("  list                  List CSV files in %s\n", CAL_LOG_DIR);
    printf("  dump <file>           Print full CSV file\n");
    printf("  dump_gpc <file>       Print 4-column CSV (ElapsedTime,Voltage,Current,Temperature)\n");
    printf("  analyze <file>        Integrate capacity and extract DOD0..DOD100 & EDV2/1/0\n");
    printf("  analyze_all           Analyze all stored CSV files\n");
    printf("  start [low|load]      Start recording manually (default: low; type 'stop' to abort)\n");
    printf("  apply                 Run bsp_battery_init() to apply & verify BSP profile\n");
    printf("  rm <file>             Delete one CSV file\n");
    printf("  clear                 Delete all CSV files\n");
    printf("  format confirm        Format NAND LittleFS volume (erases all NAND files)\n");
    printf("AI button shortcuts:\n");
    printf("  Single click: dump latest CSV | Double click: analyze all | Long press: format if unformatted\n\n");
}

static void handle_command(char *line)
{
    char *cmd = line;
    while (*cmd && isspace((unsigned char)*cmd)) {
        cmd++;
    }
    size_t len = strlen(cmd);
    while (len > 0 && isspace((unsigned char)cmd[len - 1])) {
        cmd[--len] = '\0';
    }
    if (len == 0) {
        return;
    }

    char *arg = NULL;
    char *sp = strchr(cmd, ' ');
    if (sp) {
        *sp = '\0';
        arg = sp + 1;
        while (*arg && isspace((unsigned char)*arg)) {
            arg++;
        }
        if (*arg == '\0') {
            arg = NULL;
        }
    }

    if (strcmp(cmd, "help") == 0) {
        print_help();
    } else if (strcmp(cmd, "status") == 0) {
        (void)cal_gauge_print_diagnostics();
    } else if (strcmp(cmd, "list") == 0) {
        (void)cal_recorder_list_files();
    } else if (strcmp(cmd, "dump_latest") == 0) {
        char latest[64] = {0};
        if (cal_recorder_find_latest(latest, sizeof(latest)) == ESP_OK) {
            (void)cal_recorder_dump_file(latest, false);
        } else {
            printf("No CSV files found in %s\n", CAL_LOG_DIR);
        }
    } else if (strcmp(cmd, "dump") == 0 && arg) {
        (void)cal_recorder_dump_file(arg, false);
    } else if (strcmp(cmd, "dump_gpc") == 0 && arg) {
        (void)cal_recorder_dump_file(arg, true);
    } else if (strcmp(cmd, "analyze") == 0 && arg) {
        (void)cal_recorder_analyze_file(arg);
    } else if (strcmp(cmd, "analyze_all") == 0) {
        (void)cal_recorder_analyze_all();
    } else if (strcmp(cmd, "rm") == 0 && arg) {
        (void)cal_recorder_remove_file(arg);
    } else if (strcmp(cmd, "clear") == 0) {
        (void)cal_recorder_clear_all();
    } else if (strcmp(cmd, "start") == 0) {
        cal_discharge_mode_t mode = CAL_MODE_LOW_LOAD;
        if (arg == NULL || strcmp(arg, "low") == 0) {
            mode = CAL_MODE_LOW_LOAD;
        } else if (strcmp(arg, "load") == 0) {
            mode = CAL_MODE_DISPLAY_LOAD;
        } else {
            printf("Invalid mode '%s'. Usage: start [low|load]\n", arg);
            return;
        }
        (void)run_capture_session(mode, false);
    } else if (strcmp(cmd, "apply") == 0) {
        printf("Applying BSP calibrated battery profile via bsp_battery_init()...\n");
        esp_err_t ret = cal_gauge_deinit();
        if (ret != ESP_OK) {
            printf("cal_gauge_deinit() failed: %s\n", esp_err_to_name(ret));
        }
        esp_err_t bret = bsp_battery_init();
        printf("bsp_battery_init() -> %s\n", esp_err_to_name(bret));
        if (bret == ESP_OK) {
            bsp_battery_status_t bst = {0};
            if (bsp_battery_read(&bst) == ESP_OK) {
                printf("bsp_battery_read(): V=%d mV I=%d mA AvgI=%d mA P=%d mW T=%.1f C "
                       "SOC=%u%% SOH=%u%% RM=%u mAh FCC=%u mAh TTE=%u min TTF=%u min Flags=0x%04X\n",
                       bst.voltage_mv, bst.current_ma, bst.average_current_ma, bst.average_power_mw,
                       bst.temperature_c, bst.state_of_charge, bst.state_of_health,
                       bst.remaining_capacity_mah, bst.full_charge_capacity_mah,
                       bst.time_to_empty_min, bst.time_to_full_min, bst.status_flags);
            }
            esp_err_t dret = bsp_battery_deinit();
            if (dret != ESP_OK) {
                printf("bsp_battery_deinit() failed: %s\n", esp_err_to_name(dret));
            }
        }
        ret = cal_gauge_init();
        if (ret != ESP_OK) {
            printf("cal_gauge_init() failed: %s\n", esp_err_to_name(ret));
        } else {
            (void)cal_gauge_print_diagnostics();
        }
    } else if (strcmp(cmd, "format") == 0 && arg && strcmp(arg, "confirm") == 0) {
        printf("Formatting NAND LittleFS...\n");
        if (cal_storage_format() == ESP_OK) {
            printf("NAND formatted and mounted at /nand\n");
        }
    } else if (strcmp(cmd, "format_if_needed") == 0) {
        if (cal_storage_is_mounted()) {
            printf("NAND is already mounted; use 'format confirm' over UART to erase it.\n");
        } else if (mosaico_nand_storage_recoverability() == MOSAICO_NAND_STORAGE_RECOVERABLE_FORMAT) {
            printf("Formatting uninitialized NAND via AI long-press...\n");
            if (cal_storage_format() == ESP_OK) {
                feedback_pulse(2);
                printf("NAND formatted and mounted at /nand\n");
            }
        } else {
            printf("NAND mount error is not recoverable by formatting.\n");
        }
    } else {
        printf("Unknown command '%s'. Type 'help' for usage.\n", cmd);
    }
}

static void console_reader_task(void *arg)
{
    (void)arg;
    char line[CMD_MAX_LEN];
    size_t pos = 0;
    bool overflow = false;

    /* Accumulate complete lines byte-by-byte because default UART0 stdin is non-blocking. */
    while (true) {
        int ch = fgetc(stdin);
        if (ch == EOF) {
            clearerr(stdin);
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }
        if (ch == '\b' || ch == 0x7F) {
            if (!overflow && pos > 0) {
                pos--;
            }
            continue;
        }
        if (ch == '\r' || ch == '\n') {
            if (overflow) {
                printf("Command too long (max %d chars), ignored.\n", CMD_MAX_LEN - 1);
            } else if (pos > 0) {
                line[pos] = '\0';
                char *trimmed = line;
                while (*trimmed && isspace((unsigned char)*trimmed)) {
                    trimmed++;
                }
                size_t tlen = strlen(trimmed);
                while (tlen > 0 && isspace((unsigned char)trimmed[tlen - 1])) {
                    trimmed[--tlen] = '\0';
                }
                if (tlen > 0) {
                    const app_phase_t phase = (app_phase_t)atomic_load(&s_phase);
                    if (phase == APP_PHASE_RECORDING) {
                        if (strcmp(trimmed, "stop") == 0) {
                            atomic_store(&s_stop_recording, true);
                        }
                    } else if (phase == APP_PHASE_MAINTENANCE) {
                        enqueue_cmd(trimmed);
                    }
                }
            }
            pos = 0;
            overflow = false;
            continue;
        }
        if (pos + 1 < sizeof(line)) {
            line[pos++] = (char)ch;
        } else {
            overflow = true;
        }
    }
}

static void configure_low_power(void)
{
#ifdef CONFIG_PM_ENABLE
    const esp_pm_config_t pm_cfg = {
        .max_freq_mhz = 80,
        .min_freq_mhz = 40,
        .light_sleep_enable = false,
    };
    esp_err_t ret = esp_pm_configure(&pm_cfg);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "esp_pm_configure(80/40 MHz) failed: %s", esp_err_to_name(ret));
    }
#endif
}

void app_main(void)
{
    configure_low_power();
    ESP_ERROR_CHECK(bsp_power_init());
    /* Keep VCC_3V3 powered so SPI NAND remains accessible throughout logging. */
    ESP_ERROR_CHECK(bsp_power_set_vcc_3v3(true));
    (void)bsp_display_isolate_cs();

    if (bsp_led_init() == ESP_OK) {
        s_led_available = true;
        (void)bsp_led_set(false);
    }
    if (bsp_motor_init() == ESP_OK) {
        s_motor_available = true;
        (void)bsp_motor_set_strength(0);
    }

    s_cmd_queue = xQueueCreate(CMD_QUEUE_DEPTH, sizeof(cmd_msg_t));
    ESP_ERROR_CHECK(s_cmd_queue != NULL ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(init_button());
    ESP_ERROR_CHECK(cal_gauge_init());
    /* Start UART0 reader before battery-only branch so "stop" works during offline capture. */
    ESP_ERROR_CHECK(xTaskCreate(console_reader_task, "cal_console", 4096, NULL, 3, NULL) == pdPASS
                    ? ESP_OK : ESP_ERR_NO_MEM);

    esp_err_t mount_ret = cal_storage_mount();
    int16_t boot_avg_ma = 0;
    const bool battery_only = detect_battery_discharge(&boot_avg_ma);
    ESP_LOGI(TAG, "Boot current=%d mA -> %s", boot_avg_ma,
             battery_only ? "offline discharge capture" : "USB maintenance mode");

    if (battery_only) {
        if (mount_ret != ESP_OK) {
            ESP_LOGE(TAG, "Battery-only boot without mounted NAND (%s); shutting down to protect cell",
                     esp_err_to_name(mount_ret));
            feedback_pulse(3);
            shutdown_board();
        }
#ifdef CONFIG_BATCAL_DEFAULT_LOAD_MODE
        cal_discharge_mode_t mode = CAL_MODE_DISPLAY_LOAD;
#else
        cal_discharge_mode_t mode = CAL_MODE_LOW_LOAD;
#endif
        atomic_store(&s_mode_toggle_req, false);
        atomic_store(&s_phase, APP_PHASE_SELECT);
        feedback_pulse(mode == CAL_MODE_DISPLAY_LOAD ? 2 : 1);

        ESP_LOGI(TAG, "Press AI within %d ms to toggle mode (current=%s)",
                 SELECT_WINDOW_MS, mode == CAL_MODE_DISPLAY_LOAD ? "load" : "low");
        for (int elapsed = 0; elapsed < SELECT_WINDOW_MS; elapsed += 100) {
            if (atomic_exchange(&s_mode_toggle_req, false)) {
                mode = (mode == CAL_MODE_LOW_LOAD) ? CAL_MODE_DISPLAY_LOAD : CAL_MODE_LOW_LOAD;
                feedback_pulse(mode == CAL_MODE_DISPLAY_LOAD ? 2 : 1);
                ESP_LOGI(TAG, "Mode switched to %s", mode == CAL_MODE_DISPLAY_LOAD ? "load" : "low");
            }
            vTaskDelay(pdMS_TO_TICKS(100));
        }

        (void)run_capture_session(mode, true);
    }

    /* USB-powered or unformatted-NAND maintenance loop. */
    atomic_store(&s_phase, APP_PHASE_MAINTENANCE);
    (void)cal_gauge_print_diagnostics();
    if (mount_ret != ESP_OK) {
        printf("\n[WARN] NAND mount failed (%s). If this is a fresh NAND, long-press AI or type 'format confirm'.\n",
               esp_err_to_name(mount_ret));
    } else {
        (void)cal_recorder_list_files();
        char latest[64] = {0};
        if (cal_recorder_find_latest(latest, sizeof(latest)) == ESP_OK) {
            (void)cal_recorder_analyze_file(latest);
        }
    }
    print_help();

    cmd_msg_t msg = {0};
    while (true) {
        if (xQueueReceive(s_cmd_queue, &msg, portMAX_DELAY) == pdTRUE) {
            handle_command(msg.text);
        }
    }
}
