/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include "mosaico_module_side_power.h"

#include <stdlib.h>
#include <string.h>

#include "bsp/subboard.h"
#include "driver/gpio.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "soc/soc_caps.h"

static const char *TAG = "mosaico_side_power";

/* CN1200 pin 2 (VBAT_ADC): left GPIO53, right GPIO46 via bsp_subboard_map_gpio(). */
#define SIDE_POWER_VBAT_LEFT_GPIO   GPIO_NUM_53
#define SIDE_POWER_PRESENT_MIN_MV   1000
#define SIDE_POWER_AA_MAX_MV        3030
#define SIDE_POWER_LI_MIN_MV        3100
#define SIDE_POWER_LI_FULL_MV       4175
#define SIDE_POWER_HISTORY_POINTS   60U

#if SOC_ADC_ATTEN_NUM <= 1
#define SIDE_POWER_ADC_ATTEN        ADC_ATTEN_DB_0
#else
#define SIDE_POWER_ADC_ATTEN        ADC_ATTEN_DB_12
#endif

#if CONFIG_IDF_TARGET_ESP32S31
#define S31_ADC_ZERO_CODE           2196
#define S31_ADC_HIGH_CODE           4393
#define S31_ADC_FULL_SCALE_MV       2000
#endif

typedef struct {
    adc_unit_t unit;
    adc_oneshot_unit_handle_t handle;
    size_t refs;
} shared_adc_unit_t;

struct mosaico_side_power_t {
    mosaico_side_power_config_t config;
    mosaico_module_mgr_slot_t slot;
    mosaico_module_lease_t lease;
    bool subboard_claimed;
    gpio_num_t vbat_io;
    adc_unit_t adc_unit;
    adc_channel_t adc_channel;
    adc_oneshot_unit_handle_t adc_handle;
    adc_cali_handle_t cali_handle;
    bool adc_acquired;
    bool filter_valid;
    int filtered_vbat_mv;
    int last_instant_mv;
    int64_t last_sample_us;
    int history_mv[SIDE_POWER_HISTORY_POINTS];
    int64_t history_us[SIDE_POWER_HISTORY_POINTS];
    uint8_t history_head;
    uint8_t history_count;
    bool alkaline_latched;
    mosaico_side_power_detected_chem_t detected_chemistry;
    SemaphoreHandle_t lock;
};

static shared_adc_unit_t s_adc_units[] = {
    {.unit = ADC_UNIT_1},
    {.unit = ADC_UNIT_2},
};
static StaticSemaphore_t s_adc_lock_storage;
static SemaphoreHandle_t s_adc_lock;
static portMUX_TYPE s_adc_lock_mux = portMUX_INITIALIZER_UNLOCKED;

static SemaphoreHandle_t get_adc_lock(void)
{
    portENTER_CRITICAL(&s_adc_lock_mux);
    if (!s_adc_lock) {
        s_adc_lock = xSemaphoreCreateMutexStatic(&s_adc_lock_storage);
    }
    SemaphoreHandle_t lock = s_adc_lock;
    portEXIT_CRITICAL(&s_adc_lock_mux);
    return lock;
}

static shared_adc_unit_t *find_adc_unit(adc_unit_t unit)
{
    for (size_t i = 0; i < sizeof(s_adc_units) / sizeof(s_adc_units[0]); ++i) {
        if (s_adc_units[i].unit == unit) {
            return &s_adc_units[i];
        }
    }
    return NULL;
}

static esp_err_t acquire_adc_unit(adc_unit_t unit, adc_oneshot_unit_handle_t *out_handle)
{
    shared_adc_unit_t *shared = find_adc_unit(unit);
    ESP_RETURN_ON_FALSE(shared && out_handle, ESP_ERR_INVALID_ARG, TAG, "unsupported ADC unit");

    SemaphoreHandle_t lock = get_adc_lock();
    xSemaphoreTake(lock, portMAX_DELAY);
    esp_err_t ret = ESP_OK;
    if (!shared->handle) {
        const adc_oneshot_unit_init_cfg_t cfg = {
            .unit_id = unit,
            .ulp_mode = ADC_ULP_MODE_DISABLE,
        };
        ret = adc_oneshot_new_unit(&cfg, &shared->handle);
    }
    if (ret == ESP_OK) {
        shared->refs++;
        *out_handle = shared->handle;
    }
    xSemaphoreGive(lock);
    return ret;
}

static void release_adc_unit(adc_unit_t unit)
{
    shared_adc_unit_t *shared = find_adc_unit(unit);
    SemaphoreHandle_t lock = get_adc_lock();
    if (!shared || !lock) {
        return;
    }

    xSemaphoreTake(lock, portMAX_DELAY);
    if (shared->refs > 0) {
        shared->refs--;
    }
    if (shared->refs == 0 && shared->handle) {
        if (adc_oneshot_del_unit(shared->handle) == ESP_OK) {
            shared->handle = NULL;
        }
    }
    xSemaphoreGive(lock);
}

static void create_adc_cali(adc_unit_t unit, adc_channel_t channel, adc_cali_handle_t *out_cali)
{
    *out_cali = NULL;
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    const adc_cali_curve_fitting_config_t cal_cfg = {
        .unit_id = unit,
        .chan = channel,
        .atten = SIDE_POWER_ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_cali_create_scheme_curve_fitting(&cal_cfg, out_cali) != ESP_OK) {
        *out_cali = NULL;
    }
#elif ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    (void)channel;
    const adc_cali_line_fitting_config_t cal_cfg = {
        .unit_id = unit,
        .atten = SIDE_POWER_ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_cali_create_scheme_line_fitting(&cal_cfg, out_cali) != ESP_OK) {
        *out_cali = NULL;
    }
#else
    (void)unit;
    (void)channel;
#endif
}

static void delete_adc_cali(adc_cali_handle_t *cali)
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

static int raw_to_mv_fallback(adc_channel_t channel, int raw)
{
#if CONFIG_IDF_TARGET_ESP32S31
    const bool is_n = ((channel & 1U) == 0U);
    const int span = is_n ? S31_ADC_ZERO_CODE : (S31_ADC_HIGH_CODE - S31_ADC_ZERO_CODE);
    const int code = is_n ? (S31_ADC_ZERO_CODE - raw) : (raw - S31_ADC_ZERO_CODE);
    int mv = (code * S31_ADC_FULL_SCALE_MV + span / 2) / span;
    if (mv < 0) {
        mv = 0;
    } else if (mv > S31_ADC_FULL_SCALE_MV) {
        mv = S31_ADC_FULL_SCALE_MV;
    }
    return mv;
#else
    (void)channel;
    const int max_code = (1 << SOC_ADC_DIGI_MAX_BITWIDTH) - 1;
    int mv = (raw * 3300) / max_code;
    return mv < 0 ? 0 : mv;
#endif
}

static uint8_t estimate_level_percent(int vbat_mv, mosaico_side_power_chemistry_t chemistry)
{
    if (vbat_mv < SIDE_POWER_PRESENT_MIN_MV) {
        return 0;
    }

    if (chemistry == MOSAICO_SIDE_POWER_CHEM_ALKALINE_2AA) {
        /* 2x AA alkaline after DSK24 Schottky drop (~0.3 V): 1800 mV (empty) .. 2950 mV (fresh). */
        if (vbat_mv <= 1800) {
            return 0;
        }
        if (vbat_mv >= 2950) {
            return 100;
        }
        return (uint8_t)(((vbat_mv - 1800) * 100 + 575) / 1150);
    }

    /* Piecewise 1S Li-ion open/light-load curve: 3000..4200 mV. */
    static const struct {
        int mv;
        uint8_t pct;
    } s_li_curve[] = {
        {3000, 0},
        {3300, 5},
        {3500, 15},
        {3680, 35},
        {3800, 60},
        {3950, 80},
        {4100, 94},
        {4200, 100},
    };

    if (vbat_mv <= s_li_curve[0].mv) {
        return 0;
    }
    const size_t last = sizeof(s_li_curve) / sizeof(s_li_curve[0]) - 1U;
    if (vbat_mv >= s_li_curve[last].mv) {
        return 100;
    }
    for (size_t i = 0; i < last; ++i) {
        if (vbat_mv >= s_li_curve[i].mv && vbat_mv <= s_li_curve[i + 1].mv) {
            const int dv = s_li_curve[i + 1].mv - s_li_curve[i].mv;
            const int dp = (int)s_li_curve[i + 1].pct - (int)s_li_curve[i].pct;
            return (uint8_t)(s_li_curve[i].pct + ((vbat_mv - s_li_curve[i].mv) * dp + dv / 2) / dv);
        }
    }
    return 0;
}

static void history_push(mosaico_side_power_handle_t handle, int mv, int64_t now_us)
{
    if (handle->history_count > 0) {
        const uint8_t newest =
            (uint8_t)((handle->history_head + SIDE_POWER_HISTORY_POINTS - 1U) % SIDE_POWER_HISTORY_POINTS);
        if (now_us - handle->history_us[newest] < 1000000LL) {
            handle->history_mv[newest] = mv;
            /* Keep the bucket start fixed even when polled faster than 1 Hz. */
            return;
        }
    }

    handle->history_mv[handle->history_head] = mv;
    handle->history_us[handle->history_head] = now_us;
    handle->history_head = (uint8_t)((handle->history_head + 1U) % SIDE_POWER_HISTORY_POINTS);
    if (handle->history_count < SIDE_POWER_HISTORY_POINTS) {
        handle->history_count++;
    }
}

static int16_t history_slope_mv_per_min(const mosaico_side_power_handle_t handle)
{
    if (handle->history_count < 2U) {
        return 0;
    }

    const uint8_t oldest =
        (uint8_t)((handle->history_head + SIDE_POWER_HISTORY_POINTS - handle->history_count) %
                  SIDE_POWER_HISTORY_POINTS);
    const int64_t t0 = handle->history_us[oldest];
    int64_t sum_t = 0;
    int64_t sum_v = 0;
    int64_t sum_tt = 0;
    int64_t sum_tv = 0;
    for (uint8_t i = 0; i < handle->history_count; ++i) {
        const uint8_t idx = (uint8_t)((oldest + i) % SIDE_POWER_HISTORY_POINTS);
        const int64_t t_ms = (handle->history_us[idx] - t0) / 1000LL;
        const int64_t v = handle->history_mv[idx];
        sum_t += t_ms;
        sum_v += v;
        sum_tt += t_ms * t_ms;
        sum_tv += t_ms * v;
    }

    const int64_t n = handle->history_count;
    const int64_t denominator = n * sum_tt - sum_t * sum_t;
    if (denominator <= 0) {
        return 0;
    }
    int64_t slope = ((n * sum_tv - sum_t * sum_v) * 60000LL) / denominator;
    if (slope > INT16_MAX) {
        slope = INT16_MAX;
    } else if (slope < INT16_MIN) {
        slope = INT16_MIN;
    }
    return (int16_t)slope;
}

static mosaico_side_power_detected_chem_t detect_chemistry_locked(
    mosaico_side_power_handle_t handle, int battery_mv)
{
    if (battery_mv < SIDE_POWER_PRESENT_MIN_MV) {
        handle->alkaline_latched = false;
        return MOSAICO_SIDE_POWER_DETECTED_NONE;
    }
    if (handle->config.chemistry == MOSAICO_SIDE_POWER_CHEM_LI_ION) {
        return MOSAICO_SIDE_POWER_DETECTED_LI_ION;
    }
    if (handle->config.chemistry == MOSAICO_SIDE_POWER_CHEM_ALKALINE_2AA) {
        return MOSAICO_SIDE_POWER_DETECTED_ALKALINE_2AA;
    }

    if (battery_mv <= SIDE_POWER_AA_MAX_MV) {
        handle->alkaline_latched = true;
        return MOSAICO_SIDE_POWER_DETECTED_ALKALINE_2AA;
    }
    /* A previously observed AA pack remains an AA pack when external 5 V raises the
     * diode-isolated BAT+ sense node. It cannot physically turn into a Li-ion cell. */
    if (handle->alkaline_latched) {
        return MOSAICO_SIDE_POWER_DETECTED_ALKALINE_2AA;
    }
    if (battery_mv >= SIDE_POWER_LI_MIN_MV) {
        return MOSAICO_SIDE_POWER_DETECTED_LI_ION;
    }
    /* 3030..3100 mV is the chemistry hysteresis band. */
    return handle->detected_chemistry != MOSAICO_SIDE_POWER_DETECTED_NONE
               ? handle->detected_chemistry
               : MOSAICO_SIDE_POWER_DETECTED_LI_ION;
}

static esp_err_t check_present_locked(mosaico_side_power_handle_t handle)
{
    mosaico_module_mgr_info_t info = {0};
    ESP_RETURN_ON_ERROR(mosaico_module_mgr_get_info(handle->slot, &info), TAG, "query slot info failed");
    if (info.presence != MOSAICO_MODULE_PRESENCE_PRESENT ||
        info.owner_state != MOSAICO_MODULE_OWNER_CLAIMED) {
        return ESP_ERR_NOT_FOUND;
    }
    if (!handle->config.allow_invalid_descriptor &&
        (info.descriptor_state != MOSAICO_MODULE_DESCRIPTOR_VALID ||
         info.eeprom.board_type != MOSAICO_BOARD_TYPE_SIDE_POWER)) {
        return ESP_ERR_NOT_FOUND;
    }
    return ESP_OK;
}

static esp_err_t release_resources(mosaico_side_power_handle_t handle)
{
    if (!handle) {
        return ESP_OK;
    }
    delete_adc_cali(&handle->cali_handle);
    if (handle->adc_acquired) {
        release_adc_unit(handle->adc_unit);
        handle->adc_acquired = false;
        handle->adc_handle = NULL;
        (void)gpio_reset_pin(handle->vbat_io);
    }
    if (handle->subboard_claimed) {
        esp_err_t ret = mosaico_module_mgr_release(&handle->lease);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Release slot %s failed: %s",
                     mosaico_module_mgr_slot_to_name(handle->slot), esp_err_to_name(ret));
            return ret;
        }
        handle->subboard_claimed = false;
        handle->lease = (mosaico_module_lease_t) {0};
    }
    return ESP_OK;
}

static esp_err_t retry_failed_open(void *ctx)
{
    return mosaico_side_power_close(ctx);
}

esp_err_t mosaico_side_power_open(const mosaico_side_power_config_t *config,
                                  mosaico_side_power_handle_t *out_handle)
{
    ESP_RETURN_ON_FALSE(out_handle, ESP_ERR_INVALID_ARG, TAG, "output handle is null");
    *out_handle = NULL;

    mosaico_side_power_config_t active =
        config ? *config : (mosaico_side_power_config_t)MOSAICO_SIDE_POWER_DEFAULT_CONFIG();
    ESP_RETURN_ON_FALSE(
        (active.slot == MOSAICO_MODULE_MGR_SLOT_AUTO ||
         (active.slot >= MOSAICO_MODULE_MGR_SLOT_LEFT && active.slot < MOSAICO_MODULE_MGR_SLOT_COUNT)) &&
            active.discovery_timeout_ms > 0 &&
            active.oversample >= 1 && active.oversample <= 64 &&
            (active.chemistry == MOSAICO_SIDE_POWER_CHEM_AUTO ||
             active.chemistry == MOSAICO_SIDE_POWER_CHEM_LI_ION ||
             active.chemistry == MOSAICO_SIDE_POWER_CHEM_ALKALINE_2AA) &&
            (!active.allow_invalid_descriptor || active.slot != MOSAICO_MODULE_MGR_SLOT_AUTO),
        ESP_ERR_INVALID_ARG, TAG, "invalid side power configuration");

    ESP_RETURN_ON_ERROR(mosaico_module_mgr_init(NULL), TAG, "initialize module manager failed");

    mosaico_side_power_handle_t handle =
        heap_caps_calloc(1, sizeof(*handle), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_NO_MEM, TAG, "allocate side power handle failed");
    handle->config = active;
    handle->lock = xSemaphoreCreateMutex();
    if (!handle->lock) {
        heap_caps_free(handle);
        return ESP_ERR_NO_MEM;
    }

    const mosaico_module_mgr_claim_config_t claim_cfg = {
        .expected_type = MOSAICO_BOARD_TYPE_SIDE_POWER,
        .slot = active.slot,
        .timeout_ms = active.discovery_timeout_ms,
        .flags = active.allow_invalid_descriptor ? MOSAICO_MODULE_CLAIM_ALLOW_INVALID_DESCRIPTOR : 0U,
    };
    esp_err_t ret = mosaico_module_mgr_claim(&claim_cfg, &handle->lease);
    if (ret != ESP_OK) {
        goto fail;
    }
    handle->slot = handle->lease.slot;
    handle->subboard_claimed = true;

    handle->vbat_io = bsp_subboard_map_gpio((bsp_subboard_slot_t)handle->slot, SIDE_POWER_VBAT_LEFT_GPIO);
    (void)gpio_reset_pin(handle->vbat_io);

    ret = adc_oneshot_io_to_channel(handle->vbat_io, &handle->adc_unit, &handle->adc_channel);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "VBAT GPIO%d is not an ADC channel: %s", handle->vbat_io, esp_err_to_name(ret));
        goto fail;
    }

    ret = acquire_adc_unit(handle->adc_unit, &handle->adc_handle);
    if (ret != ESP_OK) {
        goto fail;
    }
    handle->adc_acquired = true;

    const adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = SIDE_POWER_ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    SemaphoreHandle_t adc_lock = get_adc_lock();
    xSemaphoreTake(adc_lock, portMAX_DELAY);
    ret = adc_oneshot_config_channel(handle->adc_handle, handle->adc_channel, &chan_cfg);
    xSemaphoreGive(adc_lock);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Configure ADC channel failed: %s", esp_err_to_name(ret));
        goto fail;
    }

    create_adc_cali(handle->adc_unit, handle->adc_channel, &handle->cali_handle);

    ESP_LOGI(TAG, "Side Power ready: slot=%s VBAT_ADC=GPIO%d(unit=%d,ch=%d)",
             mosaico_module_mgr_slot_to_name(handle->slot), handle->vbat_io,
             handle->adc_unit, handle->adc_channel);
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
    heap_caps_free(handle);
    return ret;
}

esp_err_t mosaico_side_power_read(mosaico_side_power_handle_t handle,
                                  mosaico_side_power_data_t *out_data)
{
    ESP_RETURN_ON_FALSE(handle && out_data, ESP_ERR_INVALID_ARG, TAG, "invalid read arguments");

    xSemaphoreTake(handle->lock, portMAX_DELAY);
    esp_err_t ret = check_present_locked(handle);
    if (ret != ESP_OK) {
        xSemaphoreGive(handle->lock);
        return ret;
    }

    int64_t raw_sum = 0;
    SemaphoreHandle_t adc_lock = get_adc_lock();
    xSemaphoreTake(adc_lock, portMAX_DELAY);
    for (uint8_t i = 0; i < handle->config.oversample; ++i) {
        int raw = 0;
        ret = adc_oneshot_read(handle->adc_handle, handle->adc_channel, &raw);
        if (ret != ESP_OK) {
            break;
        }
        raw_sum += raw;
    }
    xSemaphoreGive(adc_lock);

    if (ret != ESP_OK) {
        xSemaphoreGive(handle->lock);
        ESP_LOGE(TAG, "Read VBAT_ADC failed on slot %s: %s",
                 mosaico_module_mgr_slot_to_name(handle->slot), esp_err_to_name(ret));
        return ret;
    }

    const int avg_raw = (int)(raw_sum / handle->config.oversample);
    int adc_mv = -1;
    if (handle->cali_handle) {
        if (adc_cali_raw_to_voltage(handle->cali_handle, avg_raw, &adc_mv) != ESP_OK) {
            adc_mv = -1;
        }
    }
    if (adc_mv < 0) {
        adc_mv = raw_to_mv_fallback(handle->adc_channel, avg_raw);
    }

    const int instant_vbat_mv =
        (adc_mv * MOSAICO_SIDE_POWER_DIVIDER_NUM + MOSAICO_SIDE_POWER_DIVIDER_DEN / 2) /
        MOSAICO_SIDE_POWER_DIVIDER_DEN;
    const int64_t now_us = esp_timer_get_time();
    const int step_mv =
        handle->filter_valid && now_us - handle->last_sample_us <= 2000000LL
            ? instant_vbat_mv - handle->last_instant_mv
            : 0;
    if (!handle->filter_valid) {
        handle->filtered_vbat_mv = instant_vbat_mv;
        handle->filter_valid = true;
    } else {
        handle->filtered_vbat_mv = (handle->filtered_vbat_mv * 3 + instant_vbat_mv + 2) / 4;
    }
    handle->last_instant_mv = instant_vbat_mv;
    handle->last_sample_us = now_us;
    history_push(handle, handle->filtered_vbat_mv, now_us);
    const int16_t slope_mv_per_min = history_slope_mv_per_min(handle);
    handle->detected_chemistry = detect_chemistry_locked(handle, handle->filtered_vbat_mv);

    mosaico_side_power_charge_state_t charge_state = MOSAICO_SIDE_POWER_STATE_NO_BATTERY;
    if (handle->detected_chemistry == MOSAICO_SIDE_POWER_DETECTED_ALKALINE_2AA) {
        charge_state = (handle->filtered_vbat_mv > SIDE_POWER_AA_MAX_MV || step_mv >= 900)
                           ? MOSAICO_SIDE_POWER_STATE_STANDBY
                           : MOSAICO_SIDE_POWER_STATE_DISCHARGING;
    } else if (handle->detected_chemistry == MOSAICO_SIDE_POWER_DETECTED_LI_ION) {
        if (handle->filtered_vbat_mv >= SIDE_POWER_LI_FULL_MV && slope_mv_per_min <= 5) {
            charge_state = MOSAICO_SIDE_POWER_STATE_FULL;
        } else if (step_mv >= 25 || slope_mv_per_min >= 6) {
            charge_state = MOSAICO_SIDE_POWER_STATE_CHARGING;
        } else {
            charge_state = MOSAICO_SIDE_POWER_STATE_DISCHARGING;
        }
    }

    const mosaico_side_power_chemistry_t level_chem =
        handle->detected_chemistry == MOSAICO_SIDE_POWER_DETECTED_ALKALINE_2AA
            ? MOSAICO_SIDE_POWER_CHEM_ALKALINE_2AA
            : MOSAICO_SIDE_POWER_CHEM_LI_ION;

    *out_data = (mosaico_side_power_data_t) {
        .slot = handle->slot,
        .adc_raw = avg_raw,
        .adc_mv = adc_mv,
        .battery_mv = handle->filtered_vbat_mv,
        .level_percent = estimate_level_percent(handle->filtered_vbat_mv, level_chem),
        .battery_present = handle->filtered_vbat_mv >= SIDE_POWER_PRESENT_MIN_MV,
        .detected_chemistry = handle->detected_chemistry,
        .charge_state = charge_state,
        .slope_mv_per_min = slope_mv_per_min,
    };
    xSemaphoreGive(handle->lock);
    return ESP_OK;
}

esp_err_t mosaico_side_power_set_chemistry(mosaico_side_power_handle_t handle,
                                           mosaico_side_power_chemistry_t chemistry)
{
    ESP_RETURN_ON_FALSE(handle &&
                            (chemistry == MOSAICO_SIDE_POWER_CHEM_AUTO ||
                             chemistry == MOSAICO_SIDE_POWER_CHEM_LI_ION ||
                             chemistry == MOSAICO_SIDE_POWER_CHEM_ALKALINE_2AA),
                        ESP_ERR_INVALID_ARG, TAG, "invalid chemistry");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    handle->config.chemistry = chemistry;
    if (chemistry != MOSAICO_SIDE_POWER_CHEM_AUTO) {
        handle->alkaline_latched = false;
    }
    xSemaphoreGive(handle->lock);
    return ESP_OK;
}

esp_err_t mosaico_side_power_get_slot(mosaico_side_power_handle_t handle,
                                      mosaico_module_mgr_slot_t *out_slot)
{
    ESP_RETURN_ON_FALSE(handle && out_slot, ESP_ERR_INVALID_ARG, TAG, "invalid slot query");
    *out_slot = handle->slot;
    return ESP_OK;
}

const char *mosaico_side_power_detected_chem_to_str(mosaico_side_power_detected_chem_t chemistry)
{
    switch (chemistry) {
    case MOSAICO_SIDE_POWER_DETECTED_ALKALINE_2AA:
        return "2x AA ALKALINE";
    case MOSAICO_SIDE_POWER_DETECTED_LI_ION:
        return "1S LI-ION";
    case MOSAICO_SIDE_POWER_DETECTED_NONE:
    default:
        return "NO BATTERY";
    }
}

const char *mosaico_side_power_charge_state_to_str(mosaico_side_power_charge_state_t state)
{
    switch (state) {
    case MOSAICO_SIDE_POWER_STATE_DISCHARGING:
        return "DISCHARGING";
    case MOSAICO_SIDE_POWER_STATE_CHARGING:
        return "CHARGING";
    case MOSAICO_SIDE_POWER_STATE_FULL:
        return "FULL";
    case MOSAICO_SIDE_POWER_STATE_STANDBY:
        return "STANDBY";
    case MOSAICO_SIDE_POWER_STATE_NO_BATTERY:
    default:
        return "NO BATTERY";
    }
}

esp_err_t mosaico_side_power_close(mosaico_side_power_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    const mosaico_module_mgr_slot_t slot = handle->slot;
    esp_err_t ret = release_resources(handle);
    if (ret != ESP_OK) {
        xSemaphoreGive(handle->lock);
        return ret;
    }
    xSemaphoreGive(handle->lock);
    vSemaphoreDelete(handle->lock);
    heap_caps_free(handle);
    ESP_LOGI(TAG, "Side Power closed: slot=%s", mosaico_module_mgr_slot_to_name(slot));
    return ESP_OK;
}
