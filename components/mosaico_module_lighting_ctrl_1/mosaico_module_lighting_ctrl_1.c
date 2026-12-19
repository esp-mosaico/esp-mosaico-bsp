/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include "mosaico_module_lighting_ctrl_1.h"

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
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "led_strip.h"
#include "soc/soc_caps.h"

static const char *TAG = "mosaico_lighting_1";

/* Canonical left-slot GPIOs from Module Lighting Control_1 V1.0 schematic (J602):
 *   VBAT_ADC  = pin 2  (GPIO53 -> right GPIO46)
 *   RGB_DATA0 = pin 4  (GPIO48 -> right GPIO47) - 4x4 matrix
 *   RGB_DATA1 = pin 6  (GPIO13 -> right GPIO11) - SN74AHCT1G125 -> J1 strip
 *   RGB_PWM0  = pin 11 (GPIO15 -> right GPIO38) - Q602 MOSFET
 *   RGB_PWM1  = pin 8  (GPIO12 -> right GPIO10) - Q603 MOSFET
 *   RGB_PWM2  = pin 12 (GPIO4  -> right GPIO5)  - Q604 MOSFET
 */
#define LIGHT1_LEFT_VBAT_GPIO      GPIO_NUM_53
#define LIGHT1_LEFT_MATRIX_GPIO    GPIO_NUM_48
#define LIGHT1_LEFT_EXT_STRIP_GPIO GPIO_NUM_13
static const gpio_num_t s_left_pwm_pins[MOSAICO_LIGHTING_CTRL_1_PWM_CHANNELS] = {
    GPIO_NUM_15,
    GPIO_NUM_12,
    GPIO_NUM_4,
};

#define LIGHT1_VBAT_DIVIDER_NUM    250
#define LIGHT1_VBAT_DIVIDER_DEN    100

#if SOC_ADC_ATTEN_NUM <= 1
#define LIGHT1_ADC_ATTEN           ADC_ATTEN_DB_0
#else
#define LIGHT1_ADC_ATTEN           ADC_ATTEN_DB_12
#endif

#if CONFIG_IDF_TARGET_ESP32S31
#define S31_ADC_ZERO_CODE          2196
#define S31_ADC_HIGH_CODE          4393
#define S31_ADC_FULL_SCALE_MV      2000
#endif

struct mosaico_lighting_ctrl_1_t {
    mosaico_lighting_ctrl_1_config_t config;
    mosaico_module_mgr_slot_t slot;
    mosaico_module_lease_t lease;
    bool subboard_claimed;
    uint8_t pwm_configured_count;
    uint32_t ledc_channel_mask;
    bool ledc_timer_configured;
    bool rotated;
    gpio_num_t matrix_io;
    gpio_num_t ext_strip_io;
    bool ext_strip_held;
    gpio_num_t pwm_io[MOSAICO_LIGHTING_CTRL_1_PWM_CHANNELS];
    gpio_num_t vbat_io;
    led_strip_handle_t matrix_strip;
    led_strip_handle_t ext_strip;
    mosaico_lighting_rgb_t matrix_colors[MOSAICO_LIGHTING_CTRL_1_MATRIX_PIXELS];
    adc_unit_t adc_unit;
    adc_channel_t adc_channel;
    adc_oneshot_unit_handle_t adc_handle;
    adc_cali_handle_t cali_handle;
    SemaphoreHandle_t lock;
};

static uint8_t scale_u8(uint8_t value, uint8_t brightness)
{
    return (uint8_t)(((uint16_t)value * brightness) / 255U);
}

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

static esp_err_t push_matrix_locked(mosaico_lighting_ctrl_1_handle_t handle,
                                    const mosaico_lighting_rgb_t *colors)
{
    ESP_RETURN_ON_FALSE(handle->matrix_strip, ESP_ERR_INVALID_STATE, TAG, "matrix strip is disabled");
    for (size_t i = 0; i < MOSAICO_LIGHTING_CTRL_1_MATRIX_PIXELS; ++i) {
        /* Rotate logical coordinates before applying the serpentine wiring. */
        const size_t logical = handle->rotated ? MOSAICO_LIGHTING_CTRL_1_MATRIX_PIXELS - 1U - i : i;
        const size_t width = MOSAICO_LIGHTING_CTRL_1_MATRIX_WIDTH;
        const size_t row = logical / width;
        const size_t x = logical % width;
        const size_t physical = row * width + ((row & 1U) ? width - 1U - x : x);
        ESP_RETURN_ON_ERROR(
            led_strip_set_pixel(handle->matrix_strip, physical,
                                scale_u8(colors[i].r, handle->config.matrix_brightness),
                                scale_u8(colors[i].g, handle->config.matrix_brightness),
                                scale_u8(colors[i].b, handle->config.matrix_brightness)),
            TAG, "set matrix pixel %u failed", (unsigned)i);
    }
    ESP_RETURN_ON_ERROR(led_strip_refresh(handle->matrix_strip), TAG, "refresh matrix failed");
    if (colors != handle->matrix_colors) {
        memcpy(handle->matrix_colors, colors, sizeof(handle->matrix_colors));
    }
    return ESP_OK;
}

static esp_err_t create_rmt_strip(gpio_num_t io, uint32_t max_leds, bool with_dma,
                                  led_strip_handle_t *out_strip)
{
    park_output_low(io);
    const led_strip_config_t strip_cfg = {
        .strip_gpio_num = io,
        .max_leds = max_leds,
        .led_model = LED_MODEL_WS2812,
        .color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB,
    };
    led_strip_rmt_config_t rmt_cfg = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 10 * 1000 * 1000,
        .mem_block_symbols = with_dma ? 64 : 48,
        .flags.with_dma = with_dma,
    };
    esp_err_t ret = led_strip_new_rmt_device(&strip_cfg, &rmt_cfg, out_strip);
    if (ret == ESP_ERR_NOT_FOUND && with_dma) {
        rmt_cfg.flags.with_dma = false;
        rmt_cfg.mem_block_symbols = 48;
        ret = led_strip_new_rmt_device(&strip_cfg, &rmt_cfg, out_strip);
    }
    if (ret != ESP_OK) {
        (void)bsp_subboard_release_output(io);
        return ret;
    }
    return led_strip_clear(*out_strip);
}

static esp_err_t configure_pwm(mosaico_lighting_ctrl_1_handle_t handle)
{
    const uint32_t channel_mask = ((1U << MOSAICO_LIGHTING_CTRL_1_PWM_CHANNELS) - 1U) <<
                                  (unsigned)handle->config.ledc_channel_base;
    ESP_RETURN_ON_ERROR(bsp_subboard_claim_ledc(handle->config.ledc_timer, channel_mask),
                        TAG, "reserve lighting LEDC resources failed");
    handle->ledc_channel_mask = channel_mask;

    const ledc_timer_config_t timer_cfg = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_8_BIT,
        .timer_num = handle->config.ledc_timer,
        .freq_hz = handle->config.pwm_freq_hz,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_RETURN_ON_ERROR(ledc_timer_config(&timer_cfg), TAG, "configure LEDC timer failed");
    handle->ledc_timer_configured = true;

    for (size_t i = 0; i < MOSAICO_LIGHTING_CTRL_1_PWM_CHANNELS; ++i) {
        (void)gpio_reset_pin(handle->pwm_io[i]);
        const ledc_channel_config_t ch_cfg = {
            .gpio_num = handle->pwm_io[i],
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = (ledc_channel_t)((int)handle->config.ledc_channel_base + (int)i),
            .intr_type = LEDC_INTR_DISABLE,
            .timer_sel = handle->config.ledc_timer,
            .duty = 0,
            .hpoint = 0,
        };
        ESP_RETURN_ON_ERROR(ledc_channel_config(&ch_cfg), TAG,
                            "configure PWM%u on GPIO%d failed", (unsigned)i, handle->pwm_io[i]);
        ++handle->pwm_configured_count;
    }
    return ESP_OK;
}

static esp_err_t configure_vbat_adc(mosaico_lighting_ctrl_1_handle_t handle)
{
    (void)gpio_reset_pin(handle->vbat_io);
    ESP_RETURN_ON_ERROR(
        adc_oneshot_io_to_channel(handle->vbat_io, &handle->adc_unit, &handle->adc_channel),
        TAG, "VBAT GPIO%d is not an ADC channel", handle->vbat_io);

    const adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = handle->adc_unit,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_RETURN_ON_ERROR(adc_oneshot_new_unit(&unit_cfg, &handle->adc_handle),
                        TAG, "create VBAT ADC unit failed");

    const adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = LIGHT1_ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    ESP_RETURN_ON_ERROR(adc_oneshot_config_channel(handle->adc_handle, handle->adc_channel, &chan_cfg),
                        TAG, "configure VBAT ADC channel failed");

#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    const adc_cali_curve_fitting_config_t cal_cfg = {
        .unit_id = handle->adc_unit,
        .chan = handle->adc_channel,
        .atten = LIGHT1_ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_cali_create_scheme_curve_fitting(&cal_cfg, &handle->cali_handle) != ESP_OK) {
        handle->cali_handle = NULL;
    }
#elif ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    const adc_cali_line_fitting_config_t cal_cfg = {
        .unit_id = handle->adc_unit,
        .atten = LIGHT1_ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_cali_create_scheme_line_fitting(&cal_cfg, &handle->cali_handle) != ESP_OK) {
        handle->cali_handle = NULL;
    }
#endif
    return ESP_OK;
}

static esp_err_t release_resources(mosaico_lighting_ctrl_1_handle_t handle)
{
    if (!handle) {
        return ESP_OK;
    }
    if (handle->matrix_strip) {
        (void)led_strip_clear(handle->matrix_strip);
        (void)led_strip_del(handle->matrix_strip);
        handle->matrix_strip = NULL;
        (void)bsp_subboard_release_output(handle->matrix_io);
    }
    if (handle->ext_strip) {
        (void)led_strip_clear(handle->ext_strip);
        (void)led_strip_del(handle->ext_strip);
        handle->ext_strip = NULL;
    }
    if (handle->ext_strip_held) {
        (void)bsp_subboard_release_output(handle->ext_strip_io);
        handle->ext_strip_held = false;
    }
    for (size_t i = 0; i < handle->pwm_configured_count; ++i) {
        const ledc_channel_t ch = (ledc_channel_t)((int)handle->config.ledc_channel_base + (int)i);
        (void)ledc_stop(LEDC_LOW_SPEED_MODE, ch, 0);
        const ledc_channel_config_t release = {
            .speed_mode = LEDC_LOW_SPEED_MODE, .channel = ch, .deconfigure = true,
        };
        (void)ledc_channel_config(&release);
        (void)bsp_subboard_release_output(handle->pwm_io[i]);
    }
    handle->pwm_configured_count = 0;
    if (handle->ledc_timer_configured) {
        const ledc_timer_config_t release = {
            .speed_mode = LEDC_LOW_SPEED_MODE, .timer_num = handle->config.ledc_timer, .deconfigure = true,
        };
        (void)ledc_timer_pause(release.speed_mode, release.timer_num);
        (void)ledc_timer_config(&release);
        handle->ledc_timer_configured = false;
    }
    if (handle->ledc_channel_mask != 0) {
        bsp_subboard_release_ledc(handle->config.ledc_timer, handle->ledc_channel_mask);
        handle->ledc_channel_mask = 0;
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
    return mosaico_lighting_ctrl_1_close(ctx);
}

esp_err_t mosaico_lighting_ctrl_1_open(const mosaico_lighting_ctrl_1_config_t *config,
                                       mosaico_lighting_ctrl_1_handle_t *out_handle)
{
    ESP_RETURN_ON_FALSE(out_handle, ESP_ERR_INVALID_ARG, TAG, "output handle is null");
    *out_handle = NULL;

    mosaico_lighting_ctrl_1_config_t active =
        config ? *config
               : (mosaico_lighting_ctrl_1_config_t)MOSAICO_LIGHTING_CTRL_1_DEFAULT_CONFIG();
    ESP_RETURN_ON_FALSE(
        (active.slot == MOSAICO_MODULE_MGR_SLOT_AUTO ||
         (active.slot >= MOSAICO_MODULE_MGR_SLOT_LEFT && active.slot < MOSAICO_MODULE_MGR_SLOT_COUNT)) &&
            active.discovery_timeout_ms > 0 &&
            (!active.enable_pwm ||
             (active.pwm_freq_hz > 0 &&
              (unsigned)active.ledc_channel_base <= LEDC_CHANNEL_MAX - MOSAICO_LIGHTING_CTRL_1_PWM_CHANNELS)) &&
            (!active.allow_invalid_descriptor || active.slot != MOSAICO_MODULE_MGR_SLOT_AUTO),
        ESP_ERR_INVALID_ARG, TAG, "invalid lighting control 1 configuration");

    ESP_RETURN_ON_ERROR(mosaico_module_mgr_init(NULL), TAG, "initialize module manager failed");

    mosaico_lighting_ctrl_1_handle_t handle =
        heap_caps_calloc(1, sizeof(*handle), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_NO_MEM, TAG, "allocate lighting control 1 handle failed");
    handle->config = active;
    handle->lock = xSemaphoreCreateMutex();
    if (!handle->lock) {
        heap_caps_free(handle);
        return ESP_ERR_NO_MEM;
    }

    const mosaico_module_mgr_claim_config_t claim_cfg = {
        .expected_type = MOSAICO_BOARD_TYPE_LIGHTING_CTRL,
        .expected_board_id = MOSAICO_LIGHTING_CTRL_1_BOARD_ID,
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
    bsp_subboard_slot_config_t slot_cfg = {0};
    ret = bsp_subboard_get_slot_config(bsp_slot, &slot_cfg);
    if (ret != ESP_OK) {
        goto fail;
    }
    handle->rotated = active.rotate_with_slot && slot_cfg.rotated_180;
    handle->matrix_io = bsp_subboard_map_gpio(bsp_slot, LIGHT1_LEFT_MATRIX_GPIO);
    handle->ext_strip_io = bsp_subboard_map_gpio(bsp_slot, LIGHT1_LEFT_EXT_STRIP_GPIO);
    park_output_low(handle->ext_strip_io);
    handle->ext_strip_held = true;
    handle->vbat_io = bsp_subboard_map_gpio(bsp_slot, LIGHT1_LEFT_VBAT_GPIO);
    for (size_t i = 0; i < MOSAICO_LIGHTING_CTRL_1_PWM_CHANNELS; ++i) {
        handle->pwm_io[i] = bsp_subboard_map_gpio(bsp_slot, s_left_pwm_pins[i]);
    }

    if (active.enable_matrix) {
        ret = create_rmt_strip(handle->matrix_io, MOSAICO_LIGHTING_CTRL_1_MATRIX_PIXELS,
                               false, &handle->matrix_strip);
        if (ret != ESP_OK) {
            goto fail;
        }
    }
    if (active.ext_strip_leds > 0) {
        ret = create_rmt_strip(handle->ext_strip_io, active.ext_strip_leds,
                               active.ext_strip_leds > 16U, &handle->ext_strip);
        if (ret != ESP_OK) {
            goto fail;
        }
    }
    if (active.enable_pwm) {
        ret = configure_pwm(handle);
        if (ret != ESP_OK) {
            goto fail;
        }
    }
    if (active.enable_vbat_adc) {
        ret = configure_vbat_adc(handle);
        if (ret != ESP_OK) {
            goto fail;
        }
    }

    ESP_LOGI(TAG, "Lighting Control 1 ready: slot=%s matrix=%d ext=%d(%u) PWM=[%d,%d,%d]",
             mosaico_module_mgr_slot_to_name(handle->slot),
             handle->matrix_io, handle->ext_strip_io, (unsigned)active.ext_strip_leds,
             handle->pwm_io[0], handle->pwm_io[1], handle->pwm_io[2]);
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

esp_err_t mosaico_lighting_ctrl_1_matrix_set(mosaico_lighting_ctrl_1_handle_t handle,
                                             uint8_t index,
                                             mosaico_lighting_rgb_t color)
{
    ESP_RETURN_ON_FALSE(handle && index < MOSAICO_LIGHTING_CTRL_1_MATRIX_PIXELS,
                        ESP_ERR_INVALID_ARG, TAG, "invalid matrix pixel index");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    mosaico_lighting_rgb_t next[MOSAICO_LIGHTING_CTRL_1_MATRIX_PIXELS];
    memcpy(next, handle->matrix_colors, sizeof(next));
    next[index] = color;
    esp_err_t ret = push_matrix_locked(handle, next);
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_lighting_ctrl_1_matrix_set_xy(mosaico_lighting_ctrl_1_handle_t handle,
                                                uint8_t x,
                                                uint8_t y,
                                                mosaico_lighting_rgb_t color)
{
    ESP_RETURN_ON_FALSE(x < MOSAICO_LIGHTING_CTRL_1_MATRIX_WIDTH &&
                            y < MOSAICO_LIGHTING_CTRL_1_MATRIX_HEIGHT,
                        ESP_ERR_INVALID_ARG, TAG, "matrix coordinates out of range");
    return mosaico_lighting_ctrl_1_matrix_set(
        handle, (uint8_t)(y * MOSAICO_LIGHTING_CTRL_1_MATRIX_WIDTH + x), color);
}

esp_err_t mosaico_lighting_ctrl_1_matrix_write(mosaico_lighting_ctrl_1_handle_t handle,
                                               const mosaico_lighting_rgb_t *colors,
                                               size_t count)
{
    ESP_RETURN_ON_FALSE(handle && colors && count == MOSAICO_LIGHTING_CTRL_1_MATRIX_PIXELS,
                        ESP_ERR_INVALID_ARG, TAG, "invalid matrix frame");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    esp_err_t ret = push_matrix_locked(handle, colors);
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_lighting_ctrl_1_matrix_fill(mosaico_lighting_ctrl_1_handle_t handle,
                                              mosaico_lighting_rgb_t color)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    mosaico_lighting_rgb_t next[MOSAICO_LIGHTING_CTRL_1_MATRIX_PIXELS];
    for (size_t i = 0; i < MOSAICO_LIGHTING_CTRL_1_MATRIX_PIXELS; ++i) {
        next[i] = color;
    }
    esp_err_t ret = push_matrix_locked(handle, next);
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_lighting_ctrl_1_matrix_clear(mosaico_lighting_ctrl_1_handle_t handle)
{
    const mosaico_lighting_rgb_t off = {0, 0, 0};
    return mosaico_lighting_ctrl_1_matrix_fill(handle, off);
}

esp_err_t mosaico_lighting_ctrl_1_matrix_set_brightness(mosaico_lighting_ctrl_1_handle_t handle,
                                                        uint8_t brightness)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    handle->config.matrix_brightness = brightness;
    esp_err_t ret = handle->matrix_strip ? push_matrix_locked(handle, handle->matrix_colors) : ESP_OK;
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_lighting_ctrl_1_ext_strip_write(mosaico_lighting_ctrl_1_handle_t handle,
                                                  const mosaico_lighting_rgb_t *colors,
                                                  size_t count)
{
    ESP_RETURN_ON_FALSE(handle && colors, ESP_ERR_INVALID_ARG, TAG, "invalid ext strip arguments");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    if (!handle->ext_strip || count == 0 || count > handle->config.ext_strip_leds) {
        xSemaphoreGive(handle->lock);
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t ret = ESP_OK;
    for (size_t i = 0; i < count && ret == ESP_OK; ++i) {
        ret = led_strip_set_pixel(handle->ext_strip, i,
                                  scale_u8(colors[i].r, handle->config.ext_strip_brightness),
                                  scale_u8(colors[i].g, handle->config.ext_strip_brightness),
                                  scale_u8(colors[i].b, handle->config.ext_strip_brightness));
    }
    if (ret == ESP_OK) {
        ret = led_strip_refresh(handle->ext_strip);
    }
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_lighting_ctrl_1_ext_strip_fill(mosaico_lighting_ctrl_1_handle_t handle,
                                                 mosaico_lighting_rgb_t color)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    if (!handle->ext_strip) {
        xSemaphoreGive(handle->lock);
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t ret = ESP_OK;
    for (size_t i = 0; i < handle->config.ext_strip_leds && ret == ESP_OK; ++i) {
        ret = led_strip_set_pixel(handle->ext_strip, i,
                                  scale_u8(color.r, handle->config.ext_strip_brightness),
                                  scale_u8(color.g, handle->config.ext_strip_brightness),
                                  scale_u8(color.b, handle->config.ext_strip_brightness));
    }
    if (ret == ESP_OK) {
        ret = led_strip_refresh(handle->ext_strip);
    }
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_lighting_ctrl_1_ext_strip_clear(mosaico_lighting_ctrl_1_handle_t handle)
{
    const mosaico_lighting_rgb_t off = {0, 0, 0};
    return mosaico_lighting_ctrl_1_ext_strip_fill(handle, off);
}

esp_err_t mosaico_lighting_ctrl_1_pwm_set_channel(mosaico_lighting_ctrl_1_handle_t handle,
                                                  uint8_t channel,
                                                  uint8_t duty)
{
    ESP_RETURN_ON_FALSE(handle && channel < MOSAICO_LIGHTING_CTRL_1_PWM_CHANNELS,
                        ESP_ERR_INVALID_ARG, TAG, "invalid PWM channel");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    if (handle->pwm_configured_count != MOSAICO_LIGHTING_CTRL_1_PWM_CHANNELS) {
        xSemaphoreGive(handle->lock);
        return ESP_ERR_INVALID_STATE;
    }
    const ledc_channel_t ledc_ch =
        (ledc_channel_t)((int)handle->config.ledc_channel_base + (int)channel);
    esp_err_t ret = ledc_set_duty(LEDC_LOW_SPEED_MODE, ledc_ch, duty);
    if (ret == ESP_OK) {
        ret = ledc_update_duty(LEDC_LOW_SPEED_MODE, ledc_ch);
    }
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_lighting_ctrl_1_pwm_set_rgb(mosaico_lighting_ctrl_1_handle_t handle,
                                              uint8_t pwm0,
                                              uint8_t pwm1,
                                              uint8_t pwm2)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    const uint8_t duties[3] = {pwm0, pwm1, pwm2};
    for (uint8_t i = 0; i < 3U; ++i) {
        ESP_RETURN_ON_ERROR(mosaico_lighting_ctrl_1_pwm_set_channel(handle, i, duties[i]),
                            TAG, "set PWM%u failed", i);
    }
    return ESP_OK;
}

esp_err_t mosaico_lighting_ctrl_1_read_vbat_mv(mosaico_lighting_ctrl_1_handle_t handle,
                                               int *out_vbat_mv)
{
    ESP_RETURN_ON_FALSE(handle && out_vbat_mv, ESP_ERR_INVALID_ARG, TAG, "invalid VBAT arguments");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    if (!handle->adc_handle) {
        xSemaphoreGive(handle->lock);
        return ESP_ERR_INVALID_STATE;
    }
    int raw = 0;
    esp_err_t ret = adc_oneshot_read(handle->adc_handle, handle->adc_channel, &raw);
    if (ret != ESP_OK) {
        xSemaphoreGive(handle->lock);
        return ret;
    }
    int adc_mv = -1;
    if (handle->cali_handle && adc_cali_raw_to_voltage(handle->cali_handle, raw, &adc_mv) != ESP_OK) {
        adc_mv = -1;
    }
    if (adc_mv < 0) {
#if CONFIG_IDF_TARGET_ESP32S31
        const bool is_n = ((handle->adc_channel & 1U) == 0U);
        const int span = is_n ? S31_ADC_ZERO_CODE : (S31_ADC_HIGH_CODE - S31_ADC_ZERO_CODE);
        const int code = is_n ? (S31_ADC_ZERO_CODE - raw) : (raw - S31_ADC_ZERO_CODE);
        adc_mv = (code * S31_ADC_FULL_SCALE_MV + span / 2) / span;
        if (adc_mv < 0) {
            adc_mv = 0;
        }
#else
        adc_mv = (raw * 3300) / ((1 << SOC_ADC_DIGI_MAX_BITWIDTH) - 1);
#endif
    }
    *out_vbat_mv = (adc_mv * LIGHT1_VBAT_DIVIDER_NUM + LIGHT1_VBAT_DIVIDER_DEN / 2) / LIGHT1_VBAT_DIVIDER_DEN;
    xSemaphoreGive(handle->lock);
    return ESP_OK;
}

esp_err_t mosaico_lighting_ctrl_1_get_slot(mosaico_lighting_ctrl_1_handle_t handle,
                                           mosaico_module_mgr_slot_t *out_slot)
{
    ESP_RETURN_ON_FALSE(handle && out_slot, ESP_ERR_INVALID_ARG, TAG, "invalid slot query");
    *out_slot = handle->slot;
    return ESP_OK;
}

esp_err_t mosaico_lighting_ctrl_1_close(mosaico_lighting_ctrl_1_handle_t handle)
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
    ESP_LOGI(TAG, "Lighting Control 1 closed: slot=%s", mosaico_module_mgr_slot_to_name(slot));
    return ESP_OK;
}
