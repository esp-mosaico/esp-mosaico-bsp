/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include "mosaico_module_touch_exp.h"

#include <inttypes.h>
#include <stdatomic.h>
#include <stdlib.h>
#include <string.h>

#include "bsp/subboard.h"
#include "driver/gpio.h"
#include "driver/touch_sens.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "hal/touch_sensor_channel.h"
#include "led_strip.h"
#include "soc/soc_caps.h"

static const char *TAG = "mosaico_touch_exp";

/* Left-slot GPIOs from Module Touch Expansion V1.0 schematic (J602):
 *   TOUCH1..4 (ROW1..4): pins 3, 6, 5, 8   -> GPIO19, GPIO13, GPIO18, GPIO12
 *   TOUCH5..8 (COL1..4): pins 7, 10, 9, 11 -> GPIO17, GPIO14, GPIO16, GPIO15
 *   ADC1 high-side bridge output: pin 2 -> GPIO53
 *   ADC2 low-side bridge output:  pin 1 -> GPIO55
 *   RGB_DATA:                pin 4 -> GPIO48
 */
static const gpio_num_t s_touch_gpios[MOSAICO_TOUCH_EXP_CHANNEL_COUNT] = {
    GPIO_NUM_19, /* TOUCH1 / ROW1 */
    GPIO_NUM_13, /* TOUCH2 / ROW2 */
    GPIO_NUM_18, /* TOUCH3 / ROW3 */
    GPIO_NUM_12, /* TOUCH4 / ROW4 */
    GPIO_NUM_17, /* TOUCH5 / COL1 */
    GPIO_NUM_14, /* TOUCH6 / COL2 (shared with left EEPROM address select; U400 A0=GND) */
    GPIO_NUM_16, /* TOUCH7 / COL3 */
    GPIO_NUM_15, /* TOUCH8 / COL4 */
};
static const int s_touch_channels[MOSAICO_TOUCH_EXP_CHANNEL_COUNT] = {
    TOUCH_PAD_GPIO19_CHANNEL,
    TOUCH_PAD_GPIO13_CHANNEL,
    TOUCH_PAD_GPIO18_CHANNEL,
    TOUCH_PAD_GPIO12_CHANNEL,
    TOUCH_PAD_GPIO17_CHANNEL,
    TOUCH_PAD_GPIO14_CHANNEL,
    TOUCH_PAD_GPIO16_CHANNEL,
    TOUCH_PAD_GPIO15_CHANNEL,
};
#define TOUCH_EXP_ADC1_GPIO      GPIO_NUM_53
#define TOUCH_EXP_ADC2_GPIO      GPIO_NUM_55
#define TOUCH_EXP_RGB_GPIO       GPIO_NUM_48
#define TOUCH_EXP_SAMPLE_CONFIGS TOUCH_SAMPLE_CFG_NUM
#define TOUCH_EXP_DEBOUNCE_FRAMES 2U
#define TOUCH_EXP_ADC_WINDOW_US  20000U
#define TOUCH_EXP_IDLE_D1_MV     30
#define TOUCH_EXP_IDLE_D2_MV     35
#define TOUCH_EXP_MIN_D2_THRESHOLD_MV 8
#define TOUCH_EXP_SINGLE_D2_THRESHOLD_MV 40
#define TOUCH_EXP_SPAN_ADJ_MAX_MV 150
#define TOUCH_EXP_SPAN_GAP_MAX_MV 360
#define TOUCH_EXP_MEDIAN_SAMPLES 5U
#define TOUCH_EXP_ADC_SETTLE_READS 32U
#define TOUCH_EXP_WINDOW_FILTER_SAMPLES 5U
#define TOUCH_EXP_BASELINE_WINDOWS 50U
#define TOUCH_EXP_BASE1_MIN_MV   1650
#define TOUCH_EXP_BASE1_MAX_MV   1950
#define TOUCH_EXP_BASE2_MIN_MV   350
#define TOUCH_EXP_BASE2_MAX_MV   550
#define TOUCH_EXP_BASE_RATIO_TOL_MV 220

#if SOC_ADC_ATTEN_NUM <= 1
#define TOUCH_EXP_ADC_ATTEN      ADC_ATTEN_DB_0
#else
#define TOUCH_EXP_ADC_ATTEN      ADC_ATTEN_DB_12
#endif

#if CONFIG_IDF_TARGET_ESP32S31
#define S31_ADC_ZERO_CODE        2196
#define S31_ADC_HIGH_CODE        4393
#define S31_ADC_FULL_SCALE_MV    2000
#endif

struct mosaico_touch_exp_t {
    mosaico_touch_exp_config_t config;
    mosaico_module_lease_t lease;
    bool subboard_claimed;
    touch_sensor_handle_t touch_sensor;
    touch_channel_handle_t touch_channels[MOSAICO_TOUCH_EXP_CHANNEL_COUNT];
    bool touch_enabled;
    bool touch_scanning;
    uint32_t soft_base[MOSAICO_TOUCH_EXP_CHANNEL_COUNT][TOUCH_EXP_SAMPLE_CONFIGS];
    uint8_t rise_count[MOSAICO_TOUCH_EXP_CHANNEL_COUNT];
    uint8_t latched_mask;
    uint16_t max_noise_permille;
    uint32_t cal_count;
    adc_unit_t unit_1;
    adc_unit_t unit_2;
    adc_channel_t chan_1;
    adc_channel_t chan_2;
    adc_oneshot_unit_handle_t adc_1;
    adc_oneshot_unit_handle_t adc_2;
    adc_cali_handle_t cali_1;
    adc_cali_handle_t cali_2;
    bool baseline_valid;
    int32_t base_adc1_mv_q16;
    int32_t base_adc2_mv_q16;
    uint8_t body_valid_count;
    uint8_t body_idle_count;
    bool body_active;
    bool body_self_test_ok;
    int64_t adc1_sum;
    int64_t adc2_sum;
    uint8_t adc_sample_count;
    int64_t adc_window_start_us;
    int adc1_history[TOUCH_EXP_MEDIAN_SAMPLES];
    int adc2_history[TOUCH_EXP_MEDIAN_SAMPLES];
    uint8_t adc_history_count;
    uint8_t adc_history_index;
    int window_adc1[TOUCH_EXP_WINDOW_FILTER_SAMPLES];
    int window_adc2[TOUCH_EXP_WINDOW_FILTER_SAMPLES];
    int64_t window_adc1_sum;
    int64_t window_adc2_sum;
    uint8_t window_filter_count;
    uint8_t window_filter_index;
    int64_t baseline1_sum_mv;
    int64_t baseline2_sum_mv;
    uint8_t baseline_window_count;
    int body_adc1_mv;
    int body_adc2_mv;
    int body_adc1_raw;
    int body_adc2_raw;
    int body_adc1_base_mv;
    int body_adc2_base_mv;
    int body_d1_mv;
    int body_d2_mv;
    uint16_t body_ratio_permille;
    int body_balance_error_mv;
    mosaico_touch_exp_body_state_t body_state;
    mosaico_touch_exp_body_span_t body_span;
    led_strip_handle_t strip;
    mosaico_touch_exp_rgb_t colors[MOSAICO_TOUCH_EXP_LED_COUNT];
    SemaphoreHandle_t lock;
    SemaphoreHandle_t body_lock;
    SemaphoreHandle_t adc_task_done;
    TaskHandle_t adc_task;
    atomic_bool adc_task_running;
};

static uint8_t scale_u8(uint8_t value, uint8_t brightness)
{
    return (uint8_t)(((uint16_t)value * brightness) / 255U);
}

static int median3(int a, int b, int c)
{
    if (a > b) { int t = a; a = b; b = t; }
    if (b > c) { int t = b; b = c; c = t; }
    if (a > b) { int t = a; a = b; b = t; }
    return b;
}

static int median5(const int values[TOUCH_EXP_MEDIAN_SAMPLES])
{
    int sorted[TOUCH_EXP_MEDIAN_SAMPLES];
    memcpy(sorted, values, sizeof(sorted));
    for (size_t i = 1; i < TOUCH_EXP_MEDIAN_SAMPLES; ++i) {
        const int value = sorted[i];
        size_t j = i;
        while (j > 0 && sorted[j - 1] > value) {
            sorted[j] = sorted[j - 1];
            --j;
        }
        sorted[j] = value;
    }
    return sorted[TOUCH_EXP_MEDIAN_SAMPLES / 2U];
}

static esp_err_t read_settled_adc(adc_oneshot_unit_handle_t unit,
                                  adc_channel_t channel,
                                  int *out_raw)
{
    int raw = 0;
    int stable[TOUCH_EXP_MEDIAN_SAMPLES];

    /* The bridge is a high-impedance source. Discard the first conversions
     * after changing channels so the ADC sampling capacitor can settle. */
    for (size_t i = 0; i < TOUCH_EXP_ADC_SETTLE_READS; ++i) {
        esp_err_t ret = adc_oneshot_read(unit, channel, &raw);
        if (ret != ESP_OK) {
            return ret;
        }
    }
    for (size_t i = 0; i < TOUCH_EXP_MEDIAN_SAMPLES; ++i) {
        esp_err_t ret = adc_oneshot_read(unit, channel, &stable[i]);
        if (ret != ESP_OK) {
            return ret;
        }
    }
    *out_raw = median5(stable);
    return ESP_OK;
}

static int raw_to_mv(adc_cali_handle_t cali, adc_channel_t channel, int raw)
{
#if CONFIG_IDF_TARGET_ESP32S31
    const bool is_n = ((channel & 1U) == 0U);
    const int span = is_n ? S31_ADC_ZERO_CODE : (S31_ADC_HIGH_CODE - S31_ADC_ZERO_CODE);
    const int code = is_n ? (S31_ADC_ZERO_CODE - raw) : (raw - S31_ADC_ZERO_CODE);
    int fallback_mv = (code * S31_ADC_FULL_SCALE_MV + span / 2) / span;
    if (fallback_mv < 0) {
        fallback_mv = 0;
    } else if (fallback_mv > S31_ADC_FULL_SCALE_MV) {
        fallback_mv = S31_ADC_FULL_SCALE_MV;
    }

    /* S31 raw data is offset-binary (0 V is around code 2196), not a
     * conventional zero-based ADC code. Reject a calibration result that
     * disagrees materially with that documented transfer function. */
    int calibrated_mv = -1;
    if (cali &&
        adc_cali_raw_to_voltage(cali, raw, &calibrated_mv) == ESP_OK &&
        calibrated_mv >= 0 &&
        abs(calibrated_mv - fallback_mv) <= 150) {
        return calibrated_mv;
    }
    return fallback_mv;
#else
    int mv = -1;
    if (cali && adc_cali_raw_to_voltage(cali, raw, &mv) == ESP_OK && mv >= 0) {
        return mv;
    }
    (void)channel;
    mv = (raw * 3300) / ((1 << SOC_ADC_DIGI_MAX_BITWIDTH) - 1);
    return mv < 0 ? 0 : mv;
#endif
}

static void log_body_sample_locked(mosaico_touch_exp_handle_t handle)
{
    if (!handle->config.log_body_samples) {
        return;
    }
    ESP_LOGI(TAG,
             "TOUCH_CSV,%" PRId64 ",%d,%d,%d,%d,%d,%d,%d,%u,%d,%u,%u",
             esp_timer_get_time(),
             handle->body_adc1_mv, handle->body_adc2_mv,
             handle->body_adc1_base_mv, handle->body_adc2_base_mv,
             handle->body_d1_mv, handle->body_d2_mv,
             handle->body_balance_error_mv,
             (unsigned)handle->body_ratio_permille,
             (int)handle->body_state,
             (unsigned)handle->body_valid_count,
             (unsigned)handle->body_idle_count);
}

static void process_body_window_locked(mosaico_touch_exp_handle_t handle,
                                       int raw_1, int raw_2)
{
    const int adc1_mv = raw_to_mv(handle->cali_1, handle->chan_1, raw_1);
    const int adc2_mv = raw_to_mv(handle->cali_2, handle->chan_2, raw_2);
    handle->body_adc1_mv = adc1_mv;
    handle->body_adc2_mv = adc2_mv;
    handle->body_adc1_raw = raw_1;
    handle->body_adc2_raw = raw_2;

    if (!handle->baseline_valid) {
        handle->baseline1_sum_mv += adc1_mv;
        handle->baseline2_sum_mv += adc2_mv;
        handle->baseline_window_count++;
        handle->body_state = MOSAICO_TOUCH_EXP_BODY_BOOT_CALIBRATION;
        if (handle->baseline_window_count < TOUCH_EXP_BASELINE_WINDOWS) {
            log_body_sample_locked(handle);
            return;
        }
        const int base_adc1 =
            (int)(handle->baseline1_sum_mv / handle->baseline_window_count);
        const int base_adc2 =
            (int)(handle->baseline2_sum_mv / handle->baseline_window_count);
        handle->base_adc1_mv_q16 = base_adc1 * 65536;
        handle->base_adc2_mv_q16 = base_adc2 * 65536;
        handle->body_adc1_base_mv = base_adc1;
        handle->body_adc2_base_mv = base_adc2;
        handle->baseline_valid = true;
        handle->body_self_test_ok =
            base_adc1 > TOUCH_EXP_BASE1_MIN_MV &&
            base_adc1 < TOUCH_EXP_BASE1_MAX_MV &&
            base_adc2 > TOUCH_EXP_BASE2_MIN_MV &&
            base_adc2 < TOUCH_EXP_BASE2_MAX_MV &&
            abs(base_adc1 - 4 * base_adc2) < TOUCH_EXP_BASE_RATIO_TOL_MV;
        if (!handle->body_self_test_ok) {
            handle->body_state = MOSAICO_TOUCH_EXP_BODY_FAULT;
            ESP_LOGE(TAG,
                     "Body self-test failed: ADC1=%d mV ADC2=%d mV ratio_error=%d mV",
                     base_adc1, base_adc2, base_adc1 - 4 * base_adc2);
            log_body_sample_locked(handle);
            return;
        }
        handle->body_state = MOSAICO_TOUCH_EXP_BODY_IDLE;
        ESP_LOGI(TAG, "Body baseline ready: ADC1=%d mV ADC2=%d mV", base_adc1, base_adc2);
        log_body_sample_locked(handle);
        return;
    }

    const int base_adc1 = (handle->base_adc1_mv_q16 + 32768) / 65536;
    const int base_adc2 = (handle->base_adc2_mv_q16 + 32768) / 65536;
    const int d1 = adc1_mv - base_adc1;
    const int d2 = adc2_mv - base_adc2;
    const int abs_d1 = abs(d1);
    const int abs_d2 = abs(d2);
    const uint32_t ratio_calc =
        d2 > 0 ? ((uint32_t)abs_d1 * 1000U) / (uint32_t)d2 : 0;
    const uint16_t ratio_permille =
        ratio_calc > UINT16_MAX ? UINT16_MAX : (uint16_t)ratio_calc;
    const int balance_error_x10 = d1 * 10 + 33 * d2;
    const int balance_error_mv =
        balance_error_x10 >= 0
            ? (balance_error_x10 + 5) / 10
            : (balance_error_x10 - 5) / 10;
    int balance_tolerance_mv = (6 * abs_d1 + 9) / 10;
    if (balance_tolerance_mv < 50) {
        balance_tolerance_mv = 50;
    }
    const bool valid_balance =
        abs(balance_error_x10) < balance_tolerance_mv * 10;
    const bool idle_candidate =
        abs_d1 < TOUCH_EXP_IDLE_D1_MV && abs_d2 < TOUCH_EXP_IDLE_D2_MV;
    const bool valid_candidate =
        d1 < -handle->config.body_d1_threshold_mv &&
        d2 > handle->config.body_d2_threshold_mv &&
        valid_balance;

    mosaico_touch_exp_body_state_t raw_state = MOSAICO_TOUCH_EXP_BODY_AMBIGUOUS;
    if (!handle->body_self_test_ok || adc1_mv >= 1980 || adc2_mv >= 1980) {
        raw_state = MOSAICO_TOUCH_EXP_BODY_FAULT;
    } else if (idle_candidate) {
        raw_state = MOSAICO_TOUCH_EXP_BODY_IDLE;
    } else if (valid_candidate) {
        raw_state = MOSAICO_TOUCH_EXP_BODY_DUAL_CANDIDATE;
    } else if (d1 < -handle->config.body_d1_threshold_mv &&
               d2 < -TOUCH_EXP_SINGLE_D2_THRESHOLD_MV) {
        raw_state = MOSAICO_TOUCH_EXP_BODY_SINGLE_OR_GROUND;
    }

    if (raw_state == MOSAICO_TOUCH_EXP_BODY_DUAL_CANDIDATE) {
        if (handle->body_valid_count < handle->config.body_confirm_count) {
            handle->body_valid_count++;
        }
        handle->body_idle_count = 0;
        if (handle->body_valid_count >= handle->config.body_confirm_count) {
            handle->body_active = true;
            handle->body_state = MOSAICO_TOUCH_EXP_BODY_DUAL_ACTIVE;
        } else {
            handle->body_state = MOSAICO_TOUCH_EXP_BODY_DUAL_CANDIDATE;
        }
    } else if (raw_state == MOSAICO_TOUCH_EXP_BODY_IDLE) {
        handle->body_valid_count = 0;
        if (handle->body_idle_count < handle->config.body_release_count) {
            handle->body_idle_count++;
        }
        if (handle->body_active &&
            handle->body_idle_count < handle->config.body_release_count) {
            handle->body_state = MOSAICO_TOUCH_EXP_BODY_DUAL_ACTIVE;
        } else {
            handle->body_active = false;
            handle->body_state = MOSAICO_TOUCH_EXP_BODY_IDLE;
        }
    } else if (raw_state == MOSAICO_TOUCH_EXP_BODY_AMBIGUOUS &&
               handle->body_active) {
        /* ADC noise may briefly violate the bridge ratio while both points
         * remain held. Keep the confirmed state until stable idle, a
         * single/ground signature, or a fault explicitly releases it. */
        handle->body_valid_count = handle->config.body_confirm_count;
        handle->body_idle_count = 0;
        handle->body_state = MOSAICO_TOUCH_EXP_BODY_DUAL_ACTIVE;
    } else {
        handle->body_valid_count = 0;
        handle->body_idle_count = 0;
        handle->body_active = false;
        handle->body_state = raw_state;
    }

    mosaico_touch_exp_body_span_t body_span = handle->body_span;
    if (valid_candidate) {
        if (abs_d1 < TOUCH_EXP_SPAN_ADJ_MAX_MV) {
            body_span = MOSAICO_TOUCH_EXP_SPAN_ADJACENT;
        } else if (abs_d1 < TOUCH_EXP_SPAN_GAP_MAX_MV) {
            body_span = MOSAICO_TOUCH_EXP_SPAN_ONE_APART;
        } else {
            body_span = MOSAICO_TOUCH_EXP_SPAN_P1_P4;
        }
    } else if (!handle->body_active) {
        body_span = MOSAICO_TOUCH_EXP_SPAN_UNKNOWN;
    }

    handle->body_adc1_base_mv = base_adc1;
    handle->body_adc2_base_mv = base_adc2;
    handle->body_d1_mv = d1;
    handle->body_d2_mv = d2;
    handle->body_ratio_permille = ratio_permille;
    handle->body_balance_error_mv = balance_error_mv;
    handle->body_span = body_span;

    if (handle->body_state == MOSAICO_TOUCH_EXP_BODY_IDLE &&
        handle->body_idle_count >= handle->config.body_release_count) {
        handle->base_adc1_mv_q16 +=
            (adc1_mv * 65536 - handle->base_adc1_mv_q16) / 1024;
        handle->base_adc2_mv_q16 +=
            (adc2_mv * 65536 - handle->base_adc2_mv_q16) / 1024;
    }
    log_body_sample_locked(handle);
}

static void reset_body_processing_locked(mosaico_touch_exp_handle_t handle)
{
    handle->baseline_valid = false;
    handle->body_self_test_ok = false;
    handle->body_valid_count = 0;
    handle->body_idle_count = 0;
    handle->body_active = false;
    handle->adc1_sum = 0;
    handle->adc2_sum = 0;
    handle->adc_sample_count = 0;
    handle->adc_window_start_us = 0;
    memset(handle->adc1_history, 0, sizeof(handle->adc1_history));
    memset(handle->adc2_history, 0, sizeof(handle->adc2_history));
    handle->adc_history_count = 0;
    handle->adc_history_index = 0;
    memset(handle->window_adc1, 0, sizeof(handle->window_adc1));
    memset(handle->window_adc2, 0, sizeof(handle->window_adc2));
    handle->window_adc1_sum = 0;
    handle->window_adc2_sum = 0;
    handle->window_filter_count = 0;
    handle->window_filter_index = 0;
    handle->baseline1_sum_mv = 0;
    handle->baseline2_sum_mv = 0;
    handle->baseline_window_count = 0;
    handle->body_adc1_mv = 0;
    handle->body_adc2_mv = 0;
    handle->body_adc1_raw = 0;
    handle->body_adc2_raw = 0;
    handle->body_adc1_base_mv = 0;
    handle->body_adc2_base_mv = 0;
    handle->body_d1_mv = 0;
    handle->body_d2_mv = 0;
    handle->body_ratio_permille = 0;
    handle->body_balance_error_mv = 0;
    handle->body_span = MOSAICO_TOUCH_EXP_SPAN_UNKNOWN;
    handle->body_state = MOSAICO_TOUCH_EXP_BODY_BOOT_CALIBRATION;
}

static void body_adc_task(void *arg)
{
    mosaico_touch_exp_handle_t handle = arg;
    TickType_t last_wake = xTaskGetTickCount();
    /* Spread conversions over the window and never request a zero-tick delay. */
    const uint32_t window_ms = TOUCH_EXP_ADC_WINDOW_US / 1000U;
    const TickType_t ticks = pdMS_TO_TICKS(window_ms) / handle->config.adc_oversample;
    const TickType_t period = ticks ? ticks : 1;
    while (handle->adc_task_running) {
        int raw_1 = 0;
        int raw_2 = 0;
        if (read_settled_adc(handle->adc_1, handle->chan_1, &raw_1) == ESP_OK &&
            read_settled_adc(handle->adc_2, handle->chan_2, &raw_2) == ESP_OK) {
            const int64_t now_us = esp_timer_get_time();
            xSemaphoreTake(handle->body_lock, portMAX_DELAY);
            if (handle->adc_window_start_us == 0) {
                handle->adc_window_start_us = now_us;
            }
            handle->adc1_history[handle->adc_history_index] = raw_1;
            handle->adc2_history[handle->adc_history_index] = raw_2;
            handle->adc_history_index =
                (uint8_t)((handle->adc_history_index + 1U) % TOUCH_EXP_MEDIAN_SAMPLES);
            if (handle->adc_history_count < TOUCH_EXP_MEDIAN_SAMPLES) {
                handle->adc_history_count++;
            }
            if (handle->adc_history_count == TOUCH_EXP_MEDIAN_SAMPLES &&
                handle->adc_sample_count < handle->config.adc_oversample) {
                handle->adc1_sum += median5(handle->adc1_history);
                handle->adc2_sum += median5(handle->adc2_history);
                handle->adc_sample_count++;
            }
            if (now_us - handle->adc_window_start_us >= TOUCH_EXP_ADC_WINDOW_US &&
                handle->adc_sample_count > 0) {
                const int filtered_1 =
                    (int)(handle->adc1_sum / handle->adc_sample_count);
                const int filtered_2 =
                    (int)(handle->adc2_sum / handle->adc_sample_count);
                if (handle->window_filter_count == TOUCH_EXP_WINDOW_FILTER_SAMPLES) {
                    handle->window_adc1_sum -=
                        handle->window_adc1[handle->window_filter_index];
                    handle->window_adc2_sum -=
                        handle->window_adc2[handle->window_filter_index];
                } else {
                    handle->window_filter_count++;
                }
                handle->window_adc1[handle->window_filter_index] = filtered_1;
                handle->window_adc2[handle->window_filter_index] = filtered_2;
                handle->window_adc1_sum += filtered_1;
                handle->window_adc2_sum += filtered_2;
                handle->window_filter_index = (uint8_t)(
                    (handle->window_filter_index + 1U) %
                    TOUCH_EXP_WINDOW_FILTER_SAMPLES);
                process_body_window_locked(
                    handle,
                    (int)(handle->window_adc1_sum / handle->window_filter_count),
                    (int)(handle->window_adc2_sum / handle->window_filter_count));
                handle->adc1_sum = 0;
                handle->adc2_sum = 0;
                handle->adc_sample_count = 0;
                handle->adc_window_start_us = now_us;
            }
            xSemaphoreGive(handle->body_lock);
        }
        if (xTaskDelayUntil(&last_wake, period) == pdFALSE) {
            /* Do not busy-loop to catch up after a slow ADC conversion. */
            vTaskDelay(1);
            last_wake = xTaskGetTickCount();
        }
    }
    xSemaphoreGive(handle->adc_task_done);
    vTaskDelete(NULL);
}

static void create_cali(adc_unit_t unit, adc_channel_t chan, adc_cali_handle_t *out)
{
    *out = NULL;
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    const adc_cali_curve_fitting_config_t cfg = {
        .unit_id = unit,
        .chan = chan,
        .atten = TOUCH_EXP_ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_cali_create_scheme_curve_fitting(&cfg, out) != ESP_OK) {
        *out = NULL;
    }
#elif ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    (void)chan;
    const adc_cali_line_fitting_config_t cfg = {
        .unit_id = unit,
        .atten = TOUCH_EXP_ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_cali_create_scheme_line_fitting(&cfg, out) != ESP_OK) {
        *out = NULL;
    }
#else
    (void)unit;
    (void)chan;
#endif
}

static void delete_cali(adc_cali_handle_t *cali)
{
    if (!cali || !*cali) {
        return;
    }
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    (void)adc_cali_delete_scheme_curve_fitting(*cali);
#elif ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    (void)adc_cali_delete_scheme_line_fitting(*cali);
#endif
    *cali = NULL;
}

static esp_err_t push_leds_locked(mosaico_touch_exp_handle_t handle,
                                  const mosaico_touch_exp_rgb_t *colors)
{
    ESP_RETURN_ON_FALSE(handle->strip, ESP_ERR_INVALID_STATE, TAG, "LED strip is disabled");
    for (uint8_t i = 0; i < MOSAICO_TOUCH_EXP_LED_COUNT; ++i) {
        ESP_RETURN_ON_ERROR(
            led_strip_set_pixel(handle->strip, i,
                                scale_u8(colors[i].r, handle->config.led_brightness),
                                scale_u8(colors[i].g, handle->config.led_brightness),
                                scale_u8(colors[i].b, handle->config.led_brightness)),
            TAG, "set LED %u failed", i);
    }
    ESP_RETURN_ON_ERROR(led_strip_refresh(handle->strip), TAG, "refresh LEDs failed");
    if (colors != handle->colors) {
        memcpy(handle->colors, colors, sizeof(handle->colors));
    }
    return ESP_OK;
}

static esp_err_t configure_touch_channels(mosaico_touch_exp_handle_t handle)
{
    for (size_t i = 0; i < MOSAICO_TOUCH_EXP_CHANNEL_COUNT; ++i) {
        (void)gpio_hold_dis(s_touch_gpios[i]);
        (void)gpio_reset_pin(s_touch_gpios[i]);
    }
    static touch_sensor_sample_config_t sample_cfg[TOUCH_EXP_SAMPLE_CONFIGS] = {
        TOUCH_SENSOR_V3_DEFAULT_SAMPLE_CONFIG2(3, 29, 8, 3),
        TOUCH_SENSOR_V3_DEFAULT_SAMPLE_CONFIG2(2, 88, 31, 7),
        TOUCH_SENSOR_V3_DEFAULT_SAMPLE_CONFIG2(3, 10, 31, 7),
    };
    touch_sensor_config_t sensor_cfg =
        TOUCH_SENSOR_DEFAULT_BASIC_CONFIG(TOUCH_EXP_SAMPLE_CONFIGS, sample_cfg);
    sensor_cfg.trigger_rise_cnt = TOUCH_EXP_DEBOUNCE_FRAMES;
    ESP_RETURN_ON_ERROR(touch_sensor_new_controller(&sensor_cfg, &handle->touch_sensor),
                        TAG, "create Touch V3 controller failed");

    touch_channel_config_t channel_cfg = {0};
    for (size_t f = 0; f < TOUCH_EXP_SAMPLE_CONFIGS; ++f) {
        channel_cfg.active_thresh[f] = 1000;
    }
    for (size_t i = 0; i < MOSAICO_TOUCH_EXP_CHANNEL_COUNT; ++i) {
        ESP_RETURN_ON_ERROR(touch_sensor_new_channel(handle->touch_sensor, s_touch_channels[i],
                                                     &channel_cfg, &handle->touch_channels[i]),
                            TAG, "create Touch V3 channel %u failed", (unsigned)i);
    }
    const touch_sensor_filter_config_t filter_cfg = TOUCH_SENSOR_DEFAULT_FILTER_CONFIG();
    return touch_sensor_config_filter(handle->touch_sensor, &filter_cfg);
}

static esp_err_t apply_touch_thresholds_locked(mosaico_touch_exp_handle_t handle,
                                               uint16_t permille)
{
    if (handle->touch_scanning) {
        (void)touch_sensor_stop_continuous_scanning(handle->touch_sensor);
        handle->touch_scanning = false;
    }
    if (handle->touch_enabled) {
        (void)touch_sensor_disable(handle->touch_sensor);
        handle->touch_enabled = false;
    }
    for (size_t i = 0; i < MOSAICO_TOUCH_EXP_CHANNEL_COUNT; ++i) {
        touch_channel_config_t cfg = {0};
        for (size_t f = 0; f < TOUCH_EXP_SAMPLE_CONFIGS; ++f) {
            const uint32_t base = handle->soft_base[i][f] ? handle->soft_base[i][f] : 1U;
            cfg.active_thresh[f] = (uint32_t)(((uint64_t)base * permille) / 1000ULL);
            if (cfg.active_thresh[f] == 0) {
                cfg.active_thresh[f] = 1;
            }
        }
        ESP_RETURN_ON_ERROR(touch_sensor_reconfig_channel(handle->touch_channels[i], &cfg),
                            TAG, "set channel %u threshold failed", (unsigned)i);
    }
    ESP_RETURN_ON_ERROR(touch_sensor_enable(handle->touch_sensor), TAG, "enable touch sensor failed");
    handle->touch_enabled = true;
    ESP_RETURN_ON_ERROR(touch_sensor_start_continuous_scanning(handle->touch_sensor),
                        TAG, "start touch scanning failed");
    handle->touch_scanning = true;
    return ESP_OK;
}

static esp_err_t calibrate_touch_locked(mosaico_touch_exp_handle_t handle)
{
    if (handle->touch_scanning) {
        (void)touch_sensor_stop_continuous_scanning(handle->touch_sensor);
        handle->touch_scanning = false;
    }
    if (handle->touch_enabled) {
        (void)touch_sensor_disable(handle->touch_sensor);
        handle->touch_enabled = false;
    }
    ESP_RETURN_ON_ERROR(touch_sensor_enable(handle->touch_sensor), TAG, "enable for calibration failed");
    handle->touch_enabled = true;
    for (int i = 0; i < 4; ++i) {
        ESP_RETURN_ON_ERROR(touch_sensor_trigger_oneshot_scanning(handle->touch_sensor, 500),
                            TAG, "touch warm-up scan failed");
    }
    const touch_chan_benchmark_config_t reset_cfg = {.do_reset = true};
    for (size_t i = 0; i < MOSAICO_TOUCH_EXP_CHANNEL_COUNT; ++i) {
        ESP_RETURN_ON_ERROR(touch_channel_config_benchmark(handle->touch_channels[i], &reset_cfg),
                            TAG, "reset channel %u benchmark failed", (unsigned)i);
    }
    for (int i = 0; i < 2; ++i) {
        ESP_RETURN_ON_ERROR(touch_sensor_trigger_oneshot_scanning(handle->touch_sensor, 500),
                            TAG, "touch benchmark scan failed");
    }

    uint32_t hw_base[MOSAICO_TOUCH_EXP_CHANNEL_COUNT][TOUCH_EXP_SAMPLE_CONFIGS] = {{0}};
    for (size_t i = 0; i < MOSAICO_TOUCH_EXP_CHANNEL_COUNT; ++i) {
        ESP_RETURN_ON_ERROR(touch_channel_read_data(handle->touch_channels[i],
                                                    TOUCH_CHAN_DATA_TYPE_BENCHMARK,
                                                    hw_base[i]),
                            TAG, "read channel %u benchmark failed", (unsigned)i);
        memcpy(handle->soft_base[i], hw_base[i], sizeof(handle->soft_base[i]));
    }
    ESP_RETURN_ON_ERROR(apply_touch_thresholds_locked(handle, handle->config.threshold_permille),
                        TAG, "apply calibrated thresholds failed");
    vTaskDelay(pdMS_TO_TICKS(40));

    uint64_t sums[MOSAICO_TOUCH_EXP_CHANNEL_COUNT][TOUCH_EXP_SAMPLE_CONFIGS] = {{0}};
    for (int frame = 0; frame < 8; ++frame) {
        for (size_t i = 0; i < MOSAICO_TOUCH_EXP_CHANNEL_COUNT; ++i) {
            uint32_t smooth[TOUCH_EXP_SAMPLE_CONFIGS] = {0};
            if (touch_channel_read_data(handle->touch_channels[i],
                                        TOUCH_CHAN_DATA_TYPE_SMOOTH, smooth) == ESP_OK) {
                for (size_t f = 0; f < TOUCH_EXP_SAMPLE_CONFIGS; ++f) {
                    sums[i][f] += smooth[f];
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(15));
    }
    for (size_t i = 0; i < MOSAICO_TOUCH_EXP_CHANNEL_COUNT; ++i) {
        for (size_t f = 0; f < TOUCH_EXP_SAMPLE_CONFIGS; ++f) {
            handle->soft_base[i][f] = (uint32_t)(sums[i][f] / 8ULL);
            if (handle->soft_base[i][f] == 0) {
                handle->soft_base[i][f] = hw_base[i][f] ? hw_base[i][f] : 1U;
            }
        }
    }

    uint16_t max_noise = 0;
    for (int frame = 0; frame < 4; ++frame) {
        for (size_t i = 0; i < MOSAICO_TOUCH_EXP_CHANNEL_COUNT; ++i) {
            uint32_t smooth[TOUCH_EXP_SAMPLE_CONFIGS] = {0};
            if (touch_channel_read_data(handle->touch_channels[i],
                                        TOUCH_CHAN_DATA_TYPE_SMOOTH, smooth) == ESP_OK) {
                int pm[TOUCH_EXP_SAMPLE_CONFIGS] = {0};
                for (size_t f = 0; f < TOUCH_EXP_SAMPLE_CONFIGS; ++f) {
                    if (smooth[f] > handle->soft_base[i][f]) {
                        pm[f] = (int)(((uint64_t)(smooth[f] - handle->soft_base[i][f]) * 1000ULL) /
                                      handle->soft_base[i][f]);
                    }
                }
                const int noise = median3(pm[0], pm[1], pm[2]);
                if (noise > max_noise) {
                    max_noise = (uint16_t)noise;
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(12));
    }
    handle->max_noise_permille = max_noise;
    handle->latched_mask = 0;
    memset(handle->rise_count, 0, sizeof(handle->rise_count));
    xSemaphoreTake(handle->body_lock, portMAX_DELAY);
    reset_body_processing_locked(handle);
    xSemaphoreGive(handle->body_lock);
    handle->cal_count++;
    return ESP_OK;
}

static esp_err_t configure_screw_adc(mosaico_touch_exp_handle_t handle)
{
    (void)gpio_reset_pin(TOUCH_EXP_ADC1_GPIO);
    (void)gpio_reset_pin(TOUCH_EXP_ADC2_GPIO);

    ESP_RETURN_ON_ERROR(
        adc_oneshot_io_to_channel(TOUCH_EXP_ADC1_GPIO, &handle->unit_1, &handle->chan_1),
        TAG, "map P1 ADC GPIO failed");
    ESP_RETURN_ON_ERROR(
        adc_oneshot_io_to_channel(TOUCH_EXP_ADC2_GPIO, &handle->unit_2, &handle->chan_2),
        TAG, "map P2 ADC GPIO failed");

    const adc_oneshot_unit_init_cfg_t u1_cfg = {
        .unit_id = handle->unit_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_RETURN_ON_ERROR(adc_oneshot_new_unit(&u1_cfg, &handle->adc_1), TAG, "create ADC1 failed");

    if (handle->unit_2 == handle->unit_1) {
        handle->adc_2 = handle->adc_1;
    } else {
        const adc_oneshot_unit_init_cfg_t u2_cfg = {
            .unit_id = handle->unit_2,
            .ulp_mode = ADC_ULP_MODE_DISABLE,
        };
        ESP_RETURN_ON_ERROR(adc_oneshot_new_unit(&u2_cfg, &handle->adc_2), TAG, "create ADC2 failed");
    }

    const adc_oneshot_chan_cfg_t ch_cfg = {
        .atten = TOUCH_EXP_ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ESP_RETURN_ON_ERROR(adc_oneshot_config_channel(handle->adc_1, handle->chan_1, &ch_cfg),
                        TAG, "configure P1 ADC channel failed");
    ESP_RETURN_ON_ERROR(adc_oneshot_config_channel(handle->adc_2, handle->chan_2, &ch_cfg),
                        TAG, "configure P2 ADC channel failed");

    create_cali(handle->unit_1, handle->chan_1, &handle->cali_1);
    create_cali(handle->unit_2, handle->chan_2, &handle->cali_2);
    return ESP_OK;
}

static esp_err_t release_resources(mosaico_touch_exp_handle_t handle)
{
    if (!handle) {
        return ESP_OK;
    }

    if (handle->adc_task_running || handle->adc_task) {
        handle->adc_task_running = false;
        if (xTaskGetCurrentTaskHandle() == handle->adc_task) {
            return ESP_ERR_INVALID_STATE;
        }
        if (handle->adc_task) {
            /*
             * Do not release ADC handles, locks, or the parent object until
             * the sampling task has definitively stopped using them.
             */
            xSemaphoreTake(handle->adc_task_done, portMAX_DELAY);
            handle->adc_task = NULL;
        }
    }

    if (handle->touch_scanning) {
        (void)touch_sensor_stop_continuous_scanning(handle->touch_sensor);
        handle->touch_scanning = false;
    }
    if (handle->touch_enabled) {
        (void)touch_sensor_disable(handle->touch_sensor);
        handle->touch_enabled = false;
    }
    for (size_t i = 0; i < MOSAICO_TOUCH_EXP_CHANNEL_COUNT; ++i) {
        if (handle->touch_channels[i]) {
            (void)touch_sensor_del_channel(handle->touch_channels[i]);
            handle->touch_channels[i] = NULL;
        }
    }
    if (handle->touch_sensor) {
        (void)touch_sensor_del_controller(handle->touch_sensor);
        handle->touch_sensor = NULL;
        for (size_t i = 0; i < MOSAICO_TOUCH_EXP_CHANNEL_COUNT; ++i) {
            if (s_touch_gpios[i] != GPIO_NUM_14) {
                (void)gpio_reset_pin(s_touch_gpios[i]);
            }
        }
    }

    if (handle->strip) {
        (void)led_strip_clear(handle->strip);
        (void)led_strip_del(handle->strip);
        handle->strip = NULL;
        (void)bsp_subboard_release_output(TOUCH_EXP_RGB_GPIO);
    }

    delete_cali(&handle->cali_1);
    delete_cali(&handle->cali_2);
    if (handle->adc_2 && handle->adc_2 != handle->adc_1) {
        (void)adc_oneshot_del_unit(handle->adc_2);
        handle->adc_2 = NULL;
    }
    if (handle->adc_1) {
        (void)adc_oneshot_del_unit(handle->adc_1);
        handle->adc_1 = NULL;
        handle->adc_2 = NULL;
        (void)gpio_reset_pin(TOUCH_EXP_ADC1_GPIO);
        (void)gpio_reset_pin(TOUCH_EXP_ADC2_GPIO);
    }

    if (handle->subboard_claimed) {
        /* Releasing a USE_SLOT_CONTROL_GPIO lease automatically restores GPIO14=0. */
        esp_err_t ret = mosaico_module_mgr_release(&handle->lease);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Release left slot failed: %s", esp_err_to_name(ret));
            return ret;
        }
        handle->subboard_claimed = false;
        handle->lease = (mosaico_module_lease_t) {0};
    }
    return ESP_OK;
}

static esp_err_t retry_failed_open(void *ctx)
{
    return mosaico_touch_exp_close(ctx);
}

esp_err_t mosaico_touch_exp_open(const mosaico_touch_exp_config_t *config,
                                 mosaico_touch_exp_handle_t *out_handle)
{
    ESP_RETURN_ON_FALSE(out_handle, ESP_ERR_INVALID_ARG, TAG, "output handle is null");
    *out_handle = NULL;

    mosaico_touch_exp_config_t active =
        config ? *config : (mosaico_touch_exp_config_t)MOSAICO_TOUCH_EXP_DEFAULT_CONFIG();
    ESP_RETURN_ON_FALSE(
        active.discovery_timeout_ms > 0 &&
            active.threshold_permille >= 5 && active.threshold_permille <= 80 &&
            active.adc_oversample >= 4 && active.adc_oversample <= 64 &&
            active.body_d1_threshold_mv > TOUCH_EXP_IDLE_D1_MV &&
            active.body_d2_threshold_mv >= TOUCH_EXP_MIN_D2_THRESHOLD_MV &&
            active.body_confirm_count >= 3 && active.body_confirm_count <= 5 &&
            active.body_release_count >= 3 && active.body_release_count <= 8,
        ESP_ERR_INVALID_ARG, TAG, "invalid touch expansion configuration");

    ESP_RETURN_ON_ERROR(mosaico_module_mgr_init(NULL), TAG, "initialize module manager failed");

    mosaico_touch_exp_handle_t handle =
        heap_caps_calloc(1, sizeof(*handle), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_NO_MEM, TAG, "allocate touch expansion handle failed");
    handle->config = active;
    handle->lock = xSemaphoreCreateMutex();
    handle->body_lock = xSemaphoreCreateMutex();
    handle->adc_task_done = xSemaphoreCreateBinary();
    if (!handle->lock || !handle->body_lock || !handle->adc_task_done) {
        if (handle->lock) vSemaphoreDelete(handle->lock);
        if (handle->body_lock) vSemaphoreDelete(handle->body_lock);
        if (handle->adc_task_done) vSemaphoreDelete(handle->adc_task_done);
        heap_caps_free(handle);
        return ESP_ERR_NO_MEM;
    }

    uint32_t claim_flags =
        MOSAICO_MODULE_CLAIM_USE_SLOT_CONTROL_GPIO | MOSAICO_MODULE_CLAIM_PROBE_WHILE_CLAIMED;
    if (active.allow_invalid_descriptor) {
        claim_flags |= MOSAICO_MODULE_CLAIM_ALLOW_INVALID_DESCRIPTOR;
    }
    const mosaico_module_mgr_claim_config_t claim_cfg = {
        .expected_type = MOSAICO_BOARD_TYPE_TOUCH_EXP,
        .slot = MOSAICO_MODULE_MGR_SLOT_LEFT,
        .timeout_ms = active.discovery_timeout_ms,
        .flags = claim_flags,
    };
    esp_err_t ret = mosaico_module_mgr_claim(&claim_cfg, &handle->lease);
    if (ret != ESP_OK) {
        goto fail;
    }
    handle->subboard_claimed = true;

    ret = configure_touch_channels(handle);
    if (ret != ESP_OK) {
        goto fail;
    }

    ret = configure_screw_adc(handle);
    if (ret != ESP_OK) {
        goto fail;
    }
    ret = calibrate_touch_locked(handle);
    if (ret != ESP_OK) {
        goto fail;
    }

    if (active.enable_leds) {
        (void)gpio_reset_pin(TOUCH_EXP_RGB_GPIO);
        const led_strip_config_t strip_cfg = {
            .strip_gpio_num = TOUCH_EXP_RGB_GPIO,
            .max_leds = MOSAICO_TOUCH_EXP_LED_COUNT,
            .led_model = LED_MODEL_WS2812,
            .color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB,
        };
        const led_strip_rmt_config_t rmt_cfg = {
            .clk_src = RMT_CLK_SRC_DEFAULT,
            .resolution_hz = 10 * 1000 * 1000,
            .mem_block_symbols = 48,
            .flags.with_dma = false,
        };
        ret = led_strip_new_rmt_device(&strip_cfg, &rmt_cfg, &handle->strip);
        if (ret != ESP_OK) {
            goto fail;
        }
        ret = led_strip_clear(handle->strip);
        if (ret != ESP_OK) {
            goto fail;
        }
    }

    handle->adc_task_running = true;
    if (xTaskCreate(body_adc_task, "touch_body_adc", 4096, handle, 5,
                    &handle->adc_task) != pdPASS) {
        handle->adc_task_running = false;
        ret = ESP_ERR_NO_MEM;
        goto fail;
    }
    if (active.log_body_samples) {
        ESP_LOGI(TAG,
                 "TOUCH_CSV_HEADER,us,adc1_mv,adc2_mv,base1_mv,base2_mv,"
                 "d1_mv,d2_mv,balance_error_mv,ratio_permille,state,valid_count,idle_count");
    }
    ESP_LOGI(TAG, "Touch Expansion ready on left slot (8ch touch + 4-screw bridge + %s)",
             handle->strip ? "8x WS2812B" : "LEDs off");
    *out_handle = handle;
    return ESP_OK;

fail:
    if (release_resources(handle) != ESP_OK) {
        /* Keep ownership of the lease until all resources are detached. */
        ESP_ERROR_CHECK_WITHOUT_ABORT(mosaico_module_mgr_defer_cleanup(
            &handle->lease, retry_failed_open, handle));
        return ret;
    }
    vSemaphoreDelete(handle->lock);
    vSemaphoreDelete(handle->body_lock);
    vSemaphoreDelete(handle->adc_task_done);
    heap_caps_free(handle);
    return ret;
}

esp_err_t mosaico_touch_exp_read(mosaico_touch_exp_handle_t handle,
                                 mosaico_touch_exp_state_t *out_state)
{
    ESP_RETURN_ON_FALSE(handle && out_state, ESP_ERR_INVALID_ARG, TAG, "invalid read arguments");

    xSemaphoreTake(handle->lock, portMAX_DELAY);
    mosaico_module_mgr_info_t info = {0};
    esp_err_t ret = mosaico_module_mgr_get_info(MOSAICO_MODULE_MGR_SLOT_LEFT, &info);
    if (ret != ESP_OK || info.presence != MOSAICO_MODULE_PRESENCE_PRESENT ||
        info.owner_state != MOSAICO_MODULE_OWNER_CLAIMED) {
        xSemaphoreGive(handle->lock);
        return ret != ESP_OK ? ret : ESP_ERR_NOT_FOUND;
    }

    uint8_t mask = handle->latched_mask;
    int8_t first_row = -1;
    int8_t first_col = -1;
    uint8_t row_mask = 0;
    uint8_t col_mask = 0;
    bool ch_state[MOSAICO_TOUCH_EXP_CHANNEL_COUNT] = {0};
    uint16_t deltas[MOSAICO_TOUCH_EXP_CHANNEL_COUNT] = {0};
    const uint16_t threshold_on = handle->config.threshold_permille;
    const uint16_t threshold_off = (uint16_t)((threshold_on * 65U) / 100U);
    for (size_t i = 0; i < MOSAICO_TOUCH_EXP_CHANNEL_COUNT; ++i) {
        uint32_t smooth[TOUCH_EXP_SAMPLE_CONFIGS] = {0};
        uint32_t benchmark[TOUCH_EXP_SAMPLE_CONFIGS] = {0};
        if (touch_channel_read_data(handle->touch_channels[i],
                                    TOUCH_CHAN_DATA_TYPE_SMOOTH, smooth) == ESP_OK &&
            touch_channel_read_data(handle->touch_channels[i],
                                    TOUCH_CHAN_DATA_TYPE_BENCHMARK, benchmark) == ESP_OK) {
            int pm[TOUCH_EXP_SAMPLE_CONFIGS] = {0};
            for (size_t f = 0; f < TOUCH_EXP_SAMPLE_CONFIGS; ++f) {
                const uint32_t reference =
                    benchmark[f] ? benchmark[f] : handle->soft_base[i][f];
                if (reference > 0 && smooth[f] > reference) {
                    uint32_t delta =
                        (uint32_t)(((uint64_t)(smooth[f] - reference) * 1000ULL) / reference);
                    pm[f] = delta > 999U ? 999 : (int)delta;
                }
            }
            deltas[i] = (uint16_t)median3(pm[0], pm[1], pm[2]);
            if ((handle->latched_mask & (1U << i)) == 0) {
                if (deltas[i] >= threshold_on) {
                    if (handle->rise_count[i] < TOUCH_EXP_DEBOUNCE_FRAMES) {
                        handle->rise_count[i]++;
                    }
                    if (handle->rise_count[i] >= TOUCH_EXP_DEBOUNCE_FRAMES) {
                        mask |= (uint8_t)(1U << i);
                    }
                } else {
                    handle->rise_count[i] = 0;
                }
            } else if (deltas[i] <= threshold_off) {
                mask &= (uint8_t)~(1U << i);
                handle->rise_count[i] = 0;
            }
        }
        ch_state[i] = (mask & (1U << i)) != 0;
        if (ch_state[i]) {
            if (i < MOSAICO_TOUCH_EXP_PAD_ROWS) {
                row_mask |= (uint8_t)(1U << i);
                if (first_row < 0) {
                    first_row = (int8_t)i;
                }
            } else {
                const size_t col = i - MOSAICO_TOUCH_EXP_PAD_ROWS;
                col_mask |= (uint8_t)(1U << col);
                if (first_col < 0) {
                    first_col = (int8_t)col;
                }
            }
        }
    }
    handle->latched_mask = mask;

    uint16_t cell_mask = 0;
    for (uint8_t row = 0; row < MOSAICO_TOUCH_EXP_PAD_ROWS; ++row) {
        if ((row_mask & (1U << row)) == 0) {
            continue;
        }
        for (uint8_t col = 0; col < MOSAICO_TOUCH_EXP_PAD_COLS; ++col) {
            if (col_mask & (1U << col)) {
                cell_mask |= (uint16_t)(1U << (row * MOSAICO_TOUCH_EXP_PAD_COLS + col));
            }
        }
    }

    uint16_t analog_floor = (uint16_t)(handle->max_noise_permille + 2U);
    if (analog_floor > threshold_on / 2U) {
        analog_floor = threshold_on / 2U;
    }
    uint32_t row_strength = 0;
    uint32_t col_strength = 0;
    uint32_t row_weighted = 0;
    uint32_t col_weighted = 0;
    for (uint8_t i = 0; i < MOSAICO_TOUCH_EXP_PAD_ROWS; ++i) {
        const uint32_t weight =
            deltas[i] > analog_floor ? deltas[i] - analog_floor : 0;
        row_strength += weight;
        row_weighted += weight * i;
    }
    for (uint8_t i = 0; i < MOSAICO_TOUCH_EXP_PAD_COLS; ++i) {
        const uint32_t weight =
            deltas[MOSAICO_TOUCH_EXP_PAD_ROWS + i] > analog_floor
                ? deltas[MOSAICO_TOUCH_EXP_PAD_ROWS + i] - analog_floor : 0;
        col_strength += weight;
        col_weighted += weight * i;
    }
    const uint16_t row_position =
        row_strength > 0
            ? (uint16_t)((row_weighted * 1000U) /
                         (row_strength * (MOSAICO_TOUCH_EXP_PAD_ROWS - 1U)))
            : (first_row >= 0
                   ? (uint16_t)((uint32_t)first_row * 1000U /
                                (MOSAICO_TOUCH_EXP_PAD_ROWS - 1U))
                   : 0);
    const uint16_t col_position =
        col_strength > 0
            ? (uint16_t)((col_weighted * 1000U) /
                         (col_strength * (MOSAICO_TOUCH_EXP_PAD_COLS - 1U)))
            : (first_col >= 0
                   ? (uint16_t)((uint32_t)first_col * 1000U /
                                (MOSAICO_TOUCH_EXP_PAD_COLS - 1U))
                   : 0);
    const uint32_t weaker_strength =
        row_strength < col_strength ? row_strength : col_strength;
    const uint16_t pad_strength =
        weaker_strength > UINT16_MAX ? UINT16_MAX : (uint16_t)weaker_strength;

    const bool pad_active = (first_row >= 0 && first_col >= 0);
    mosaico_touch_exp_state_t state = {
        .touch_mask = mask,
        .thresh_permille = handle->config.threshold_permille,
        .max_noise_permille = handle->max_noise_permille,
        .cal_count = handle->cal_count,
        .pad_active = pad_active,
        .pad_row_mask = row_mask,
        .pad_col_mask = col_mask,
        .pad_cell_mask = cell_mask,
        .pad_row = pad_active ? first_row : -1,
        .pad_col = pad_active ? first_col : -1,
        .pad_row_position_permille = row_position,
        .pad_col_position_permille = col_position,
        .pad_strength_permille = pad_strength,
    };
    xSemaphoreTake(handle->body_lock, portMAX_DELAY);
    state.adc1_mv = handle->body_adc1_mv;
    state.adc2_mv = handle->body_adc2_mv;
    state.adc1_raw = handle->body_adc1_raw;
    state.adc2_raw = handle->body_adc2_raw;
    state.adc1_base_mv = handle->body_adc1_base_mv;
    state.adc2_base_mv = handle->body_adc2_base_mv;
    state.d1_mv = handle->body_d1_mv;
    state.d2_mv = handle->body_d2_mv;
    state.body_ratio_permille = handle->body_ratio_permille;
    state.body_balance_error_mv = handle->body_balance_error_mv;
    state.body_valid_count = handle->body_valid_count;
    state.body_idle_count = handle->body_idle_count;
    state.body_state = handle->body_state;
    state.body_span = handle->body_span;
    state.body_conduction_active = handle->body_active;
    xSemaphoreGive(handle->body_lock);
    memcpy(state.channels, ch_state, sizeof(state.channels));
    memcpy(state.delta_permille, deltas, sizeof(state.delta_permille));
    *out_state = state;
    xSemaphoreGive(handle->lock);
    return ESP_OK;
}

esp_err_t mosaico_touch_exp_calibrate(mosaico_touch_exp_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    esp_err_t ret = calibrate_touch_locked(handle);
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_touch_exp_set_threshold_permille(mosaico_touch_exp_handle_t handle,
                                                   uint16_t permille)
{
    ESP_RETURN_ON_FALSE(handle && permille >= 5U && permille <= 80U,
                        ESP_ERR_INVALID_ARG, TAG, "threshold must be 5..80 permille");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    esp_err_t ret = apply_touch_thresholds_locked(handle, permille);
    if (ret == ESP_OK) {
        handle->config.threshold_permille = permille;
        handle->latched_mask = 0;
        memset(handle->rise_count, 0, sizeof(handle->rise_count));
    }
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_touch_exp_recalibrate_screws(mosaico_touch_exp_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    xSemaphoreTake(handle->body_lock, portMAX_DELAY);
    reset_body_processing_locked(handle);
    xSemaphoreGive(handle->body_lock);
    xSemaphoreGive(handle->lock);
    return ESP_OK;
}

esp_err_t mosaico_touch_exp_set_brightness(mosaico_touch_exp_handle_t handle,
                                           uint8_t brightness)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    handle->config.led_brightness = brightness;
    esp_err_t ret = handle->strip ? push_leds_locked(handle, handle->colors) : ESP_OK;
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_touch_exp_led_set(mosaico_touch_exp_handle_t handle,
                                    uint8_t index,
                                    mosaico_touch_exp_rgb_t color)
{
    ESP_RETURN_ON_FALSE(handle && index < MOSAICO_TOUCH_EXP_LED_COUNT,
                        ESP_ERR_INVALID_ARG, TAG, "invalid LED index");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    mosaico_touch_exp_rgb_t next[MOSAICO_TOUCH_EXP_LED_COUNT];
    memcpy(next, handle->colors, sizeof(next));
    next[index] = color;
    esp_err_t ret = push_leds_locked(handle, next);
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_touch_exp_led_write(mosaico_touch_exp_handle_t handle,
                                      const mosaico_touch_exp_rgb_t *colors,
                                      size_t count)
{
    ESP_RETURN_ON_FALSE(handle && colors && count == MOSAICO_TOUCH_EXP_LED_COUNT,
                        ESP_ERR_INVALID_ARG, TAG, "invalid LED frame");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    esp_err_t ret = push_leds_locked(handle, colors);
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_touch_exp_led_fill(mosaico_touch_exp_handle_t handle,
                                     mosaico_touch_exp_rgb_t color)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    mosaico_touch_exp_rgb_t next[MOSAICO_TOUCH_EXP_LED_COUNT];
    for (size_t i = 0; i < MOSAICO_TOUCH_EXP_LED_COUNT; ++i) {
        next[i] = color;
    }
    esp_err_t ret = push_leds_locked(handle, next);
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_touch_exp_led_clear(mosaico_touch_exp_handle_t handle)
{
    const mosaico_touch_exp_rgb_t off = {0, 0, 0};
    return mosaico_touch_exp_led_fill(handle, off);
}

esp_err_t mosaico_touch_exp_close(mosaico_touch_exp_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    esp_err_t ret = release_resources(handle);
    if (ret != ESP_OK) {
        xSemaphoreGive(handle->lock);
        return ret;
    }
    xSemaphoreGive(handle->lock);
    vSemaphoreDelete(handle->lock);
    vSemaphoreDelete(handle->body_lock);
    vSemaphoreDelete(handle->adc_task_done);
    heap_caps_free(handle);
    ESP_LOGI(TAG, "Touch Expansion closed; left slot discovery resumed");
    return ESP_OK;
}
