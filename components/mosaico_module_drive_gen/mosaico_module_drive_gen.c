/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include "mosaico_module_drive_gen.h"

#include <stdlib.h>
#include <string.h>

#include "bsp/subboard.h"
#include "driver/gpio.h"
#include "driver/mcpwm_prelude.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_attr.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "soc/soc_caps.h"

static const char *TAG = "mosaico_drive_gen";

/* Canonical left-slot GPIOs from Module Drive Generate V1.0 schematic (J901):
 *   VBUF_ADC  = pin 2  (GPIO53 -> right GPIO46)
 *   DRIVE_CMD = pin 4  (GPIO48 -> right GPIO47)
 *   PWM1(IN1) = pin 6  (GPIO13 -> right GPIO11)
 *   PWM2(IN2) = pin 8  (GPIO12 -> right GPIO10)
 *   ENC_A     = pin 11 (GPIO15 -> right GPIO38)
 *   ENC_B     = pin 12 (GPIO4  -> right GPIO5)
 */
#define DRIVE_GEN_LEFT_VBUF_GPIO      GPIO_NUM_53
#define DRIVE_GEN_LEFT_DRIVE_CMD_GPIO GPIO_NUM_48
#define DRIVE_GEN_LEFT_PWM1_GPIO      GPIO_NUM_13
#define DRIVE_GEN_LEFT_PWM2_GPIO      GPIO_NUM_12
#define DRIVE_GEN_LEFT_ENC_A_GPIO     GPIO_NUM_15
#define DRIVE_GEN_LEFT_ENC_B_GPIO     GPIO_NUM_4

#define MCPWM_RES_HZ                  1000000U
#define VBUF_CLAMP_MV                 5250

#if SOC_ADC_ATTEN_NUM <= 1
#define DRIVE_GEN_ADC_ATTEN           ADC_ATTEN_DB_0
#else
#define DRIVE_GEN_ADC_ATTEN           ADC_ATTEN_DB_12
#endif

#if CONFIG_IDF_TARGET_ESP32S31
#define S31_ADC_ZERO_CODE             2196
#define S31_ADC_HIGH_CODE             4393
#define S31_ADC_FULL_SCALE_MV         2000
#endif

static const int8_t DRAM_ATTR s_quad_table[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0,
};

struct mosaico_drive_gen_t {
    mosaico_drive_gen_config_t config;
    mosaico_module_mgr_slot_t slot;
    mosaico_module_lease_t lease;
    bool subboard_claimed;
    bool cmd_gpio_configured;
    bool enc_gpios_configured;
    bool isr_a_attached;
    bool isr_b_attached;
    gpio_num_t vbuf_io;
    gpio_num_t drive_cmd_io;
    gpio_num_t pwm_io[2];
    gpio_num_t enc_a_io;
    gpio_num_t enc_b_io;
    mosaico_drive_gen_mode_t mode;
    int16_t drive_permille;
    uint32_t period_ticks;
    mcpwm_timer_handle_t mcpwm_timer;
    mcpwm_oper_handle_t mcpwm_oper;
    mcpwm_cmpr_handle_t mcpwm_cmpr[2];
    mcpwm_gen_handle_t mcpwm_gen[2];
    bool mcpwm_started;
    adc_unit_t adc_unit;
    adc_channel_t adc_channel;
    adc_oneshot_unit_handle_t adc_handle;
    adc_cali_handle_t cali_handle;
    bool vbuf_filter_valid;
    int filtered_vbuf_mv;
    portMUX_TYPE enc_mux;
    uint8_t prev_ab;
    int64_t enc_count;
    int64_t prev_sample_count;
    int64_t prev_sample_time_us;
    float last_speed_cps;
    SemaphoreHandle_t lock;
};

static void park_output_low(gpio_num_t io)
{
    (void)gpio_set_level(io, 0);
    const gpio_config_t cfg = {
        .pin_bit_mask = BIT64(io),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    (void)gpio_config(&cfg);
    (void)gpio_set_level(io, 0);
}

static void IRAM_ATTR enc_gpio_isr(void *arg)
{
    mosaico_drive_gen_handle_t h = (mosaico_drive_gen_handle_t)arg;
    const uint8_t a = (uint8_t)gpio_get_level(h->enc_a_io);
    const uint8_t b = (uint8_t)gpio_get_level(h->enc_b_io);
    const uint8_t curr_ab = (uint8_t)((a << 1) | b);

    portENTER_CRITICAL_ISR(&h->enc_mux);
    const uint8_t idx = (uint8_t)(((h->prev_ab & 0x03U) << 2) | curr_ab);
    int8_t step = s_quad_table[idx];
    if (h->config.invert_encoder) {
        step = (int8_t)-step;
    }
    h->enc_count += step;
    h->prev_ab = curr_ab;
    portEXIT_CRITICAL_ISR(&h->enc_mux);
}

static esp_err_t set_pwm_ticks_locked(mosaico_drive_gen_handle_t handle, uint32_t t1, uint32_t t2)
{
    ESP_RETURN_ON_ERROR(mcpwm_comparator_set_compare_value(handle->mcpwm_cmpr[0], t1),
                        TAG, "set PWM1 compare failed");
    return mcpwm_comparator_set_compare_value(handle->mcpwm_cmpr[1], t2);
}

static esp_err_t configure_mcpwm(mosaico_drive_gen_handle_t handle)
{
    handle->period_ticks = MCPWM_RES_HZ / handle->config.pwm_freq_hz;
    ESP_RETURN_ON_FALSE(handle->period_ticks >= 20, ESP_ERR_INVALID_ARG, TAG, "pwm_freq_hz too high");

    const mcpwm_timer_config_t t_cfg = {
        .group_id = handle->config.mcpwm_group_id,
        .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz = MCPWM_RES_HZ,
        .period_ticks = handle->period_ticks,
        .count_mode = MCPWM_TIMER_COUNT_MODE_UP,
    };
    ESP_RETURN_ON_ERROR(mcpwm_new_timer(&t_cfg, &handle->mcpwm_timer), TAG, "create MCPWM timer failed");

    const mcpwm_operator_config_t o_cfg = {.group_id = handle->config.mcpwm_group_id};
    ESP_RETURN_ON_ERROR(mcpwm_new_operator(&o_cfg, &handle->mcpwm_oper), TAG, "create MCPWM oper failed");
    ESP_RETURN_ON_ERROR(mcpwm_operator_connect_timer(handle->mcpwm_oper, handle->mcpwm_timer),
                        TAG, "connect MCPWM timer failed");

    const mcpwm_comparator_config_t c_cfg = {.flags.update_cmp_on_tez = true};
    for (size_t i = 0; i < 2U; ++i) {
        (void)gpio_reset_pin(handle->pwm_io[i]);
        ESP_RETURN_ON_ERROR(mcpwm_new_comparator(handle->mcpwm_oper, &c_cfg, &handle->mcpwm_cmpr[i]),
                            TAG, "create MCPWM comparator failed");
        ESP_RETURN_ON_ERROR(mcpwm_comparator_set_compare_value(handle->mcpwm_cmpr[i], 0),
                            TAG, "zero MCPWM comparator failed");
        const mcpwm_generator_config_t g_cfg = {.gen_gpio_num = handle->pwm_io[i]};
        ESP_RETURN_ON_ERROR(mcpwm_new_generator(handle->mcpwm_oper, &g_cfg, &handle->mcpwm_gen[i]),
                            TAG, "create MCPWM generator failed");
        ESP_RETURN_ON_ERROR(
            mcpwm_generator_set_action_on_timer_event(
                handle->mcpwm_gen[i],
                MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP,
                                             MCPWM_TIMER_EVENT_EMPTY,
                                             MCPWM_GEN_ACTION_HIGH)),
            TAG, "set generator timer action failed");
        ESP_RETURN_ON_ERROR(
            mcpwm_generator_set_action_on_compare_event(
                handle->mcpwm_gen[i],
                MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP,
                                               handle->mcpwm_cmpr[i],
                                               MCPWM_GEN_ACTION_LOW)),
            TAG, "set generator compare action failed");
    }

    ESP_RETURN_ON_ERROR(mcpwm_timer_enable(handle->mcpwm_timer), TAG, "enable MCPWM timer failed");
    ESP_RETURN_ON_ERROR(mcpwm_timer_start_stop(handle->mcpwm_timer, MCPWM_TIMER_START_NO_STOP),
                        TAG, "start MCPWM timer failed");
    handle->mcpwm_started = true;
    return ESP_OK;
}

static esp_err_t configure_encoder(mosaico_drive_gen_handle_t handle)
{
    (void)gpio_reset_pin(handle->enc_a_io);
    (void)gpio_reset_pin(handle->enc_b_io);
    const gpio_config_t enc_cfg = {
        .pin_bit_mask = BIT64(handle->enc_a_io) | BIT64(handle->enc_b_io),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_ANYEDGE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&enc_cfg), TAG, "configure encoder GPIOs failed");
    handle->enc_gpios_configured = true;

    const uint8_t a = (uint8_t)gpio_get_level(handle->enc_a_io);
    const uint8_t b = (uint8_t)gpio_get_level(handle->enc_b_io);
    handle->prev_ab = (uint8_t)((a << 1) | b);
    handle->prev_sample_time_us = esp_timer_get_time();

    esp_err_t isr_ret = gpio_install_isr_service(0);
    if (isr_ret != ESP_OK && isr_ret != ESP_ERR_INVALID_STATE) {
        return isr_ret;
    }
    ESP_RETURN_ON_ERROR(gpio_isr_handler_add(handle->enc_a_io, enc_gpio_isr, handle),
                        TAG, "attach ENC_A ISR failed");
    handle->isr_a_attached = true;
    ESP_RETURN_ON_ERROR(gpio_isr_handler_add(handle->enc_b_io, enc_gpio_isr, handle),
                        TAG, "attach ENC_B ISR failed");
    handle->isr_b_attached = true;
    return ESP_OK;
}

static esp_err_t release_resources(mosaico_drive_gen_handle_t handle)
{
    if (!handle) {
        return ESP_OK;
    }

    if (handle->mcpwm_started && handle->mcpwm_timer) {
        (void)set_pwm_ticks_locked(handle, 0, 0);
        (void)mcpwm_timer_start_stop(handle->mcpwm_timer, MCPWM_TIMER_STOP_EMPTY);
        (void)mcpwm_timer_disable(handle->mcpwm_timer);
        handle->mcpwm_started = false;
    }
    if (handle->cmd_gpio_configured) {
        (void)gpio_set_level(handle->drive_cmd_io, 0);
        park_output_low(handle->drive_cmd_io);
        handle->cmd_gpio_configured = false;
    }
    for (size_t i = 0; i < 2U; ++i) {
        if (handle->mcpwm_gen[i]) {
            (void)mcpwm_del_generator(handle->mcpwm_gen[i]);
            handle->mcpwm_gen[i] = NULL;
            park_output_low(handle->pwm_io[i]);
        }
        if (handle->mcpwm_cmpr[i]) {
            (void)mcpwm_del_comparator(handle->mcpwm_cmpr[i]);
            handle->mcpwm_cmpr[i] = NULL;
        }
    }
    if (handle->mcpwm_oper) {
        (void)mcpwm_del_operator(handle->mcpwm_oper);
        handle->mcpwm_oper = NULL;
    }
    if (handle->mcpwm_timer) {
        (void)mcpwm_del_timer(handle->mcpwm_timer);
        handle->mcpwm_timer = NULL;
    }

    if (handle->isr_a_attached) {
        (void)gpio_isr_handler_remove(handle->enc_a_io);
        handle->isr_a_attached = false;
    }
    if (handle->isr_b_attached) {
        (void)gpio_isr_handler_remove(handle->enc_b_io);
        handle->isr_b_attached = false;
    }
    if (handle->enc_gpios_configured) {
        (void)gpio_reset_pin(handle->enc_a_io);
        (void)gpio_reset_pin(handle->enc_b_io);
        handle->enc_gpios_configured = false;
    }

    if (handle->cali_handle) {
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
        (void)adc_cali_delete_scheme_curve_fitting(handle->cali_handle);
#elif ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
        (void)adc_cali_delete_scheme_line_fitting(handle->cali_handle);
#endif
        handle->cali_handle = NULL;
    }
    if (handle->adc_handle) {
        (void)adc_oneshot_del_unit(handle->adc_handle);
        handle->adc_handle = NULL;
        (void)gpio_reset_pin(handle->vbuf_io);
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

esp_err_t mosaico_drive_gen_open(const mosaico_drive_gen_config_t *config,
                                 mosaico_drive_gen_handle_t *out_handle)
{
    ESP_RETURN_ON_FALSE(out_handle, ESP_ERR_INVALID_ARG, TAG, "output handle is null");
    *out_handle = NULL;

    mosaico_drive_gen_config_t active =
        config ? *config : (mosaico_drive_gen_config_t)MOSAICO_DRIVE_GEN_DEFAULT_CONFIG();
    ESP_RETURN_ON_FALSE(
        (active.slot == MOSAICO_MODULE_MGR_SLOT_AUTO ||
         (active.slot >= MOSAICO_MODULE_MGR_SLOT_LEFT && active.slot < MOSAICO_MODULE_MGR_SLOT_COUNT)) &&
            active.discovery_timeout_ms > 0 &&
            active.pwm_freq_hz >= 100 && active.pwm_freq_hz <= 50000 &&
            active.counts_per_rev > 0 &&
            active.adc_oversample >= 1 && active.adc_oversample <= 64 &&
            (!active.allow_invalid_descriptor || active.slot != MOSAICO_MODULE_MGR_SLOT_AUTO),
        ESP_ERR_INVALID_ARG, TAG, "invalid drive & generate configuration");

    ESP_RETURN_ON_ERROR(mosaico_module_mgr_init(NULL), TAG, "initialize module manager failed");

    mosaico_drive_gen_handle_t handle =
        heap_caps_calloc(1, sizeof(*handle), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_NO_MEM, TAG, "allocate drive & generate handle failed");
    handle->config = active;
    handle->mode = MOSAICO_DRIVE_GEN_MODE_HARVEST;
    handle->enc_mux = (portMUX_TYPE)portMUX_INITIALIZER_UNLOCKED;
    handle->lock = xSemaphoreCreateMutex();
    if (!handle->lock) {
        heap_caps_free(handle);
        return ESP_ERR_NO_MEM;
    }

    const mosaico_module_mgr_claim_config_t claim_cfg = {
        .expected_type = MOSAICO_BOARD_TYPE_DRIVE_GEN,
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

    const bsp_subboard_slot_t bsp_slot = (bsp_subboard_slot_t)handle->slot;
    handle->vbuf_io = bsp_subboard_map_gpio(bsp_slot, DRIVE_GEN_LEFT_VBUF_GPIO);
    handle->drive_cmd_io = bsp_subboard_map_gpio(bsp_slot, DRIVE_GEN_LEFT_DRIVE_CMD_GPIO);
    handle->pwm_io[0] = bsp_subboard_map_gpio(bsp_slot, DRIVE_GEN_LEFT_PWM1_GPIO);
    handle->pwm_io[1] = bsp_subboard_map_gpio(bsp_slot, DRIVE_GEN_LEFT_PWM2_GPIO);
    handle->enc_a_io = bsp_subboard_map_gpio(bsp_slot, DRIVE_GEN_LEFT_ENC_A_GPIO);
    handle->enc_b_io = bsp_subboard_map_gpio(bsp_slot, DRIVE_GEN_LEFT_ENC_B_GPIO);

    /* Start safely in HARVEST mode (DRIVE_CMD = 0 -> TMI8837 disabled, supercap enabled). */
    (void)gpio_reset_pin(handle->drive_cmd_io);
    ret = gpio_set_level(handle->drive_cmd_io, 0);
    if (ret == ESP_OK) {
        const gpio_config_t cmd_cfg = {
            .pin_bit_mask = BIT64(handle->drive_cmd_io),
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_ENABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        ret = gpio_config(&cmd_cfg);
    }
    if (ret != ESP_OK) {
        goto fail;
    }
    handle->cmd_gpio_configured = true;

    ret = configure_mcpwm(handle);
    if (ret != ESP_OK) {
        goto fail;
    }

    ret = configure_encoder(handle);
    if (ret != ESP_OK) {
        goto fail;
    }

    (void)gpio_reset_pin(handle->vbuf_io);
    ret = adc_oneshot_io_to_channel(handle->vbuf_io, &handle->adc_unit, &handle->adc_channel);
    if (ret == ESP_OK) {
        const adc_oneshot_unit_init_cfg_t u_cfg = {
            .unit_id = handle->adc_unit,
            .ulp_mode = ADC_ULP_MODE_DISABLE,
        };
        ret = adc_oneshot_new_unit(&u_cfg, &handle->adc_handle);
    }
    if (ret == ESP_OK) {
        const adc_oneshot_chan_cfg_t ch_cfg = {
            .atten = DRIVE_GEN_ADC_ATTEN,
            .bitwidth = ADC_BITWIDTH_DEFAULT,
        };
        ret = adc_oneshot_config_channel(handle->adc_handle, handle->adc_channel, &ch_cfg);
    }
    if (ret != ESP_OK) {
        goto fail;
    }

#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    const adc_cali_curve_fitting_config_t cal_cfg = {
        .unit_id = handle->adc_unit,
        .chan = handle->adc_channel,
        .atten = DRIVE_GEN_ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_cali_create_scheme_curve_fitting(&cal_cfg, &handle->cali_handle) != ESP_OK) {
        handle->cali_handle = NULL;
    }
#elif ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    const adc_cali_line_fitting_config_t cal_cfg = {
        .unit_id = handle->adc_unit,
        .atten = DRIVE_GEN_ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_cali_create_scheme_line_fitting(&cal_cfg, &handle->cali_handle) != ESP_OK) {
        handle->cali_handle = NULL;
    }
#endif

    ESP_LOGI(TAG, "Drive & Generate ready: slot=%s CMD=%d PWM=[%d,%d] ENC=[%d,%d] VBUF=%d",
             mosaico_module_mgr_slot_to_name(handle->slot),
             handle->drive_cmd_io, handle->pwm_io[0], handle->pwm_io[1],
             handle->enc_a_io, handle->enc_b_io, handle->vbuf_io);
    *out_handle = handle;
    return ESP_OK;

fail:
    if (release_resources(handle) != ESP_OK) {
        *out_handle = handle;
        return ret;
    }
    vSemaphoreDelete(handle->lock);
    heap_caps_free(handle);
    return ret;
}

esp_err_t mosaico_drive_gen_set_mode(mosaico_drive_gen_handle_t handle,
                                     mosaico_drive_gen_mode_t mode)
{
    ESP_RETURN_ON_FALSE(handle &&
                            (mode == MOSAICO_DRIVE_GEN_MODE_HARVEST ||
                             mode == MOSAICO_DRIVE_GEN_MODE_DRIVE),
                        ESP_ERR_INVALID_ARG, TAG, "invalid mode");

    xSemaphoreTake(handle->lock, portMAX_DELAY);
    esp_err_t ret = set_pwm_ticks_locked(handle, 0, 0);
    if (ret == ESP_OK && handle->mode != mode) {
        if (mode == MOSAICO_DRIVE_GEN_MODE_HARVEST) {
            /* Let both H-bridge legs settle low before reconnecting motor back-EMF to the harvester. */
            esp_rom_delay_us(15000);
            ret = gpio_set_level(handle->drive_cmd_io, 0);
        } else {
            ret = gpio_set_level(handle->drive_cmd_io, 1);
            /* Isolate the rectifier/supercap path before allowing H-bridge PWM. */
            if (ret == ESP_OK) {
                esp_rom_delay_us(5000);
            }
        }
    }
    if (ret == ESP_OK) {
        handle->mode = mode;
        handle->drive_permille = 0;
    }
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_drive_gen_set_drive(mosaico_drive_gen_handle_t handle,
                                      int16_t speed_permille)
{
    ESP_RETURN_ON_FALSE(handle && speed_permille >= -1000 && speed_permille <= 1000,
                        ESP_ERR_INVALID_ARG, TAG, "speed_permille must be -1000..+1000");

    xSemaphoreTake(handle->lock, portMAX_DELAY);
    esp_err_t ret = ESP_OK;
    if (handle->mode != MOSAICO_DRIVE_GEN_MODE_DRIVE) {
        (void)set_pwm_ticks_locked(handle, 0, 0);
        ret = gpio_set_level(handle->drive_cmd_io, 1);
        if (ret == ESP_OK) {
            esp_rom_delay_us(5000);
            handle->mode = MOSAICO_DRIVE_GEN_MODE_DRIVE;
        }
    }
    if (ret == ESP_OK) {
        const uint32_t mag = (uint32_t)(speed_permille < 0 ? -speed_permille : speed_permille);
        const uint32_t ticks = (handle->period_ticks * mag + 500U) / 1000U;
        ret = set_pwm_ticks_locked(handle,
                                   speed_permille > 0 ? ticks : 0U,
                                   speed_permille < 0 ? ticks : 0U);
        if (ret == ESP_OK) {
            handle->drive_permille = speed_permille;
        }
    }
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_drive_gen_brake(mosaico_drive_gen_handle_t handle,
                                  bool active_brake)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    esp_err_t ret = gpio_set_level(handle->drive_cmd_io, 1);
    if (ret == ESP_OK) {
        if (handle->mode != MOSAICO_DRIVE_GEN_MODE_DRIVE) {
            esp_rom_delay_us(5000);
        }
        handle->mode = MOSAICO_DRIVE_GEN_MODE_DRIVE;
        const uint32_t ticks = active_brake ? handle->period_ticks : 0U;
        ret = set_pwm_ticks_locked(handle, ticks, ticks);
        handle->drive_permille = 0;
    }
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_drive_gen_read(mosaico_drive_gen_handle_t handle,
                                 mosaico_drive_gen_telemetry_t *out_telemetry)
{
    ESP_RETURN_ON_FALSE(handle && out_telemetry, ESP_ERR_INVALID_ARG, TAG, "invalid read arguments");

    xSemaphoreTake(handle->lock, portMAX_DELAY);
    mosaico_module_mgr_info_t info = {0};
    esp_err_t ret = mosaico_module_mgr_get_info(handle->slot, &info);
    if (ret != ESP_OK || info.presence != MOSAICO_MODULE_PRESENCE_PRESENT ||
        info.owner_state != MOSAICO_MODULE_OWNER_CLAIMED) {
        xSemaphoreGive(handle->lock);
        return ret != ESP_OK ? ret : ESP_ERR_NOT_FOUND;
    }

    int64_t raw_sum = 0;
    for (uint8_t i = 0; i < handle->config.adc_oversample; ++i) {
        int raw = 0;
        ret = adc_oneshot_read(handle->adc_handle, handle->adc_channel, &raw);
        if (ret != ESP_OK) {
            xSemaphoreGive(handle->lock);
            return ret;
        }
        raw_sum += raw;
    }
    const int avg_raw = (int)(raw_sum / handle->config.adc_oversample);
    int adc_mv = -1;
    if (handle->cali_handle && adc_cali_raw_to_voltage(handle->cali_handle, avg_raw, &adc_mv) != ESP_OK) {
        adc_mv = -1;
    }
    if (adc_mv < 0) {
#if CONFIG_IDF_TARGET_ESP32S31
        const bool is_n = ((handle->adc_channel & 1U) == 0U);
        const int span = is_n ? S31_ADC_ZERO_CODE : (S31_ADC_HIGH_CODE - S31_ADC_ZERO_CODE);
        const int code = is_n ? (S31_ADC_ZERO_CODE - avg_raw) : (avg_raw - S31_ADC_ZERO_CODE);
        adc_mv = (code * S31_ADC_FULL_SCALE_MV + span / 2) / span;
        if (adc_mv < 0) {
            adc_mv = 0;
        }
#else
        adc_mv = (avg_raw * 3300) / ((1 << SOC_ADC_DIGI_MAX_BITWIDTH) - 1);
#endif
    }

    const int instant_vbuf_mv =
        (adc_mv * MOSAICO_DRIVE_GEN_VBUF_DIV_NUM + MOSAICO_DRIVE_GEN_VBUF_DIV_DEN / 2) /
        MOSAICO_DRIVE_GEN_VBUF_DIV_DEN;
    if (!handle->vbuf_filter_valid) {
        handle->filtered_vbuf_mv = instant_vbuf_mv;
        handle->vbuf_filter_valid = true;
    } else {
        handle->filtered_vbuf_mv = (handle->filtered_vbuf_mv * 3 + instant_vbuf_mv + 2) / 4;
    }

    const float v_volts = (float)handle->filtered_vbuf_mv / 1000.0f;
    const uint32_t energy_mj = (uint32_t)(0.5f * MOSAICO_DRIVE_GEN_SUPERCAP_F * v_volts * v_volts * 1000.0f + 0.5f);
    int pct = (handle->filtered_vbuf_mv * 100 + VBUF_CLAMP_MV / 2) / VBUF_CLAMP_MV;
    if (pct < 0) {
        pct = 0;
    } else if (pct > 100) {
        pct = 100;
    }

    int64_t curr_count = 0;
    portENTER_CRITICAL(&handle->enc_mux);
    curr_count = handle->enc_count;
    portEXIT_CRITICAL(&handle->enc_mux);

    const int64_t now_us = esp_timer_get_time();
    const int64_t dt_us = now_us - handle->prev_sample_time_us;
    if (dt_us >= 10000LL) {
        const int64_t dc = curr_count - handle->prev_sample_count;
        const float inst_cps = ((float)dc * 1000000.0f) / (float)dt_us;
        handle->last_speed_cps = handle->last_speed_cps * 0.4f + inst_cps * 0.6f;
        handle->prev_sample_count = curr_count;
        handle->prev_sample_time_us = now_us;
    }

    *out_telemetry = (mosaico_drive_gen_telemetry_t) {
        .slot = handle->slot,
        .mode = handle->mode,
        .drive_permille = handle->drive_permille,
        .vbuf_mv = handle->filtered_vbuf_mv,
        .stored_energy_mj = energy_mj,
        .cap_charge_percent = (uint8_t)pct,
        .encoder_count = curr_count,
        .speed_cps = handle->last_speed_cps,
        .shaft_rpm = (handle->last_speed_cps * 60.0f) / (float)handle->config.counts_per_rev,
    };
    xSemaphoreGive(handle->lock);
    return ESP_OK;
}

esp_err_t mosaico_drive_gen_reset_encoder(mosaico_drive_gen_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    portENTER_CRITICAL(&handle->enc_mux);
    handle->enc_count = 0;
    portEXIT_CRITICAL(&handle->enc_mux);
    handle->prev_sample_count = 0;
    handle->prev_sample_time_us = esp_timer_get_time();
    handle->last_speed_cps = 0.0f;
    xSemaphoreGive(handle->lock);
    return ESP_OK;
}

esp_err_t mosaico_drive_gen_get_slot(mosaico_drive_gen_handle_t handle,
                                     mosaico_module_mgr_slot_t *out_slot)
{
    ESP_RETURN_ON_FALSE(handle && out_slot, ESP_ERR_INVALID_ARG, TAG, "invalid slot query");
    *out_slot = handle->slot;
    return ESP_OK;
}

esp_err_t mosaico_drive_gen_close(mosaico_drive_gen_handle_t handle)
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
    ESP_LOGI(TAG, "Drive & Generate closed: slot=%s", mosaico_module_mgr_slot_to_name(slot));
    return ESP_OK;
}
