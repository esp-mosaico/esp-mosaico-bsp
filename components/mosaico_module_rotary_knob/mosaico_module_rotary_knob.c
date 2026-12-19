/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include "mosaico_module_rotary_knob.h"

#include <stdlib.h>
#include <string.h>

#include "bsp/subboard.h"
#include "driver/gpio.h"
#include "esp_attr.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "led_strip.h"
#include "soc/soc_caps.h"

static const char *TAG = "mosaico_rotary_knob";

/* Canonical left-slot GPIOs from Module Rotary Knob V1.0 schematic (J700):
 *   ENC_A    = pin 2  (GPIO53 -> right GPIO46)
 *   ENC_B    = pin 4  (GPIO48 -> right GPIO47)
 *   ENC_SW   = pin 6  (GPIO13 -> right GPIO11)
 *   RGB_DATA = pin 11 (GPIO15 -> right GPIO38)
 */
#define ROTARY_LEFT_ENC_A_GPIO   GPIO_NUM_53
#define ROTARY_LEFT_ENC_B_GPIO   GPIO_NUM_48
#define ROTARY_LEFT_ENC_SW_GPIO  GPIO_NUM_13
#define ROTARY_LEFT_RGB_GPIO     GPIO_NUM_15

/* Gray-code quadrature lookup table indexed by ((prev_ab << 2) | curr_ab).
 * Contact bounce oscillates +1/-1 between adjacent states with zero net drift.
 */
static const int8_t DRAM_ATTR s_quad_table[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0,
};

struct mosaico_rotary_knob_t {
    mosaico_rotary_knob_config_t config;
    mosaico_module_mgr_slot_t slot;
    mosaico_module_lease_t lease;
    bool subboard_claimed;
    bool gpios_configured;
    bool isr_attached_a;
    bool isr_attached_b;
    gpio_num_t enc_a_io;
    gpio_num_t enc_b_io;
    gpio_num_t enc_sw_io;
    gpio_num_t rgb_io;
    portMUX_TYPE isr_mux;
    uint8_t prev_ab;
    int32_t raw_edges;
    int32_t pending_edges;
    int32_t detent_position;
    int32_t last_read_position;
    bool stable_pressed;
    bool candidate_pressed;
    int64_t candidate_since_us;
    bool button_primed;
    led_strip_handle_t strip;
    mosaico_rotary_knob_rgb_t colors[MOSAICO_ROTARY_KNOB_MAX_LED_COUNT];
    SemaphoreHandle_t lock;
};

static uint8_t scale_channel(uint8_t value, uint8_t brightness)
{
    return (uint8_t)(((uint16_t)value * brightness) / 255U);
}

static void IRAM_ATTR encoder_gpio_isr(void *arg)
{
    mosaico_rotary_knob_handle_t handle = (mosaico_rotary_knob_handle_t)arg;
    const uint8_t a = (uint8_t)gpio_get_level(handle->enc_a_io);
    const uint8_t b = (uint8_t)gpio_get_level(handle->enc_b_io);
    const uint8_t curr_ab = (uint8_t)((a << 1) | b);

    portENTER_CRITICAL_ISR(&handle->isr_mux);
    const uint8_t idx = (uint8_t)(((handle->prev_ab & 0x03U) << 2) | curr_ab);
    int8_t step = s_quad_table[idx];
    if (handle->config.invert_direction) {
        step = (int8_t)-step;
    }
    handle->raw_edges += step;
    handle->pending_edges += step;
    const int32_t edges_per_detent = handle->config.edges_per_detent;
    if (handle->pending_edges >= edges_per_detent) {
        handle->pending_edges -= edges_per_detent;
        handle->detent_position++;
    } else if (handle->pending_edges <= -edges_per_detent) {
        handle->pending_edges += edges_per_detent;
        handle->detent_position--;
    }
    handle->prev_ab = curr_ab;
    portEXIT_CRITICAL_ISR(&handle->isr_mux);
}

static esp_err_t check_present_locked(mosaico_rotary_knob_handle_t handle)
{
    mosaico_module_mgr_info_t info = {0};
    ESP_RETURN_ON_ERROR(mosaico_module_mgr_get_info(handle->slot, &info), TAG, "query slot info failed");
    if (info.presence != MOSAICO_MODULE_PRESENCE_PRESENT ||
        info.owner_state != MOSAICO_MODULE_OWNER_CLAIMED) {
        return ESP_ERR_NOT_FOUND;
    }
    if (!handle->config.allow_invalid_descriptor &&
        (info.descriptor_state != MOSAICO_MODULE_DESCRIPTOR_VALID ||
         info.eeprom.board_type != MOSAICO_BOARD_TYPE_ROTARY_KNOB)) {
        return ESP_ERR_NOT_FOUND;
    }
    return ESP_OK;
}

static esp_err_t push_leds_locked(mosaico_rotary_knob_handle_t handle,
                                  const mosaico_rotary_knob_rgb_t *colors)
{
    ESP_RETURN_ON_FALSE(handle->strip, ESP_ERR_INVALID_STATE, TAG, "LED ring is disabled");
    for (uint8_t i = 0; i < handle->config.ring_led_count; ++i) {
        ESP_RETURN_ON_ERROR(
            led_strip_set_pixel(handle->strip, i,
                                scale_channel(colors[i].r, handle->config.led_brightness),
                                scale_channel(colors[i].g, handle->config.led_brightness),
                                scale_channel(colors[i].b, handle->config.led_brightness)),
            TAG, "set ring LED %u failed", i);
    }
    ESP_RETURN_ON_ERROR(led_strip_refresh(handle->strip), TAG, "refresh ring LEDs failed");
    if (colors != handle->colors) {
        memcpy(handle->colors, colors, handle->config.ring_led_count * sizeof(*colors));
    }
    return ESP_OK;
}

static esp_err_t configure_encoder_gpios(mosaico_rotary_knob_handle_t handle)
{
    (void)gpio_reset_pin(handle->enc_a_io);
    (void)gpio_reset_pin(handle->enc_b_io);
    (void)gpio_reset_pin(handle->enc_sw_io);

    const gpio_config_t sw_cfg = {
        .pin_bit_mask = BIT64(handle->enc_sw_io),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&sw_cfg), TAG, "configure ENC_SW GPIO failed");

    const gpio_config_t ab_cfg = {
        .pin_bit_mask = BIT64(handle->enc_a_io) | BIT64(handle->enc_b_io),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_ANYEDGE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&ab_cfg), TAG, "configure ENC_A/ENC_B GPIOs failed");
    handle->gpios_configured = true;

    const uint8_t a = (uint8_t)gpio_get_level(handle->enc_a_io);
    const uint8_t b = (uint8_t)gpio_get_level(handle->enc_b_io);
    handle->prev_ab = (uint8_t)((a << 1) | b);

    esp_err_t isr_ret = gpio_install_isr_service(0);
    if (isr_ret != ESP_OK && isr_ret != ESP_ERR_INVALID_STATE) {
        return isr_ret;
    }
    ESP_RETURN_ON_ERROR(gpio_isr_handler_add(handle->enc_a_io, encoder_gpio_isr, handle),
                        TAG, "attach ENC_A ISR failed");
    handle->isr_attached_a = true;
    ESP_RETURN_ON_ERROR(gpio_isr_handler_add(handle->enc_b_io, encoder_gpio_isr, handle),
                        TAG, "attach ENC_B ISR failed");
    handle->isr_attached_b = true;
    return ESP_OK;
}

static esp_err_t create_led_strip(mosaico_rotary_knob_handle_t handle, uint8_t led_count)
{
    (void)gpio_reset_pin(handle->rgb_io);
    const led_strip_config_t strip_cfg = {
        .strip_gpio_num = handle->rgb_io,
        .max_leds = led_count,
        .led_model = LED_MODEL_WS2812,
        .color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB,
    };
    const led_strip_rmt_config_t rmt_cfg = {
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 10 * 1000 * 1000,
        .mem_block_symbols = 48,
        .flags.with_dma = false,
    };
    ESP_RETURN_ON_ERROR(led_strip_new_rmt_device(&strip_cfg, &rmt_cfg, &handle->strip),
                        TAG, "create WS2812B ring on GPIO%d failed", handle->rgb_io);
    esp_err_t ret = led_strip_clear(handle->strip);
    if (ret != ESP_OK) {
        (void)led_strip_del(handle->strip);
        handle->strip = NULL;
        (void)bsp_subboard_release_output(handle->rgb_io);
    }
    return ret;
}

static esp_err_t release_resources(mosaico_rotary_knob_handle_t handle)
{
    if (!handle) {
        return ESP_OK;
    }
    if (handle->isr_attached_a) {
        ESP_RETURN_ON_ERROR(bsp_subboard_remove_gpio_isr(handle->enc_a_io), TAG, "remove enc_a_io ISR failed");
        handle->isr_attached_a = false;
    }
    if (handle->isr_attached_b) {
        ESP_RETURN_ON_ERROR(bsp_subboard_remove_gpio_isr(handle->enc_b_io), TAG, "remove enc_b_io ISR failed");
        handle->isr_attached_b = false;
    }
    if (handle->gpios_configured) {
        (void)gpio_reset_pin(handle->enc_a_io);
        (void)gpio_reset_pin(handle->enc_b_io);
        (void)gpio_reset_pin(handle->enc_sw_io);
        handle->gpios_configured = false;
    }
    if (handle->strip) {
        (void)led_strip_clear(handle->strip);
        (void)led_strip_del(handle->strip);
        handle->strip = NULL;
        (void)bsp_subboard_release_output(handle->rgb_io);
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
    return mosaico_rotary_knob_close(ctx);
}

esp_err_t mosaico_rotary_knob_open(const mosaico_rotary_knob_config_t *config,
                                   mosaico_rotary_knob_handle_t *out_handle)
{
    ESP_RETURN_ON_FALSE(out_handle, ESP_ERR_INVALID_ARG, TAG, "output handle is null");
    *out_handle = NULL;

    mosaico_rotary_knob_config_t active =
        config ? *config : (mosaico_rotary_knob_config_t)MOSAICO_ROTARY_KNOB_DEFAULT_CONFIG();
    ESP_RETURN_ON_FALSE(
        (active.slot == MOSAICO_MODULE_MGR_SLOT_AUTO ||
         (active.slot >= MOSAICO_MODULE_MGR_SLOT_LEFT && active.slot < MOSAICO_MODULE_MGR_SLOT_COUNT)) &&
            active.discovery_timeout_ms > 0 &&
            (active.edges_per_detent == 1 || active.edges_per_detent == 2 || active.edges_per_detent == 4) &&
            (active.ring_led_count == 6U || active.ring_led_count == 8U) &&
            (!active.allow_invalid_descriptor || active.slot != MOSAICO_MODULE_MGR_SLOT_AUTO),
        ESP_ERR_INVALID_ARG, TAG, "invalid rotary knob configuration");

    ESP_RETURN_ON_ERROR(mosaico_module_mgr_init(NULL), TAG, "initialize module manager failed");

    mosaico_rotary_knob_handle_t handle =
        heap_caps_calloc(1, sizeof(*handle), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_NO_MEM, TAG, "allocate rotary knob handle failed");
    handle->config = active;
    handle->isr_mux = (portMUX_TYPE)portMUX_INITIALIZER_UNLOCKED;
    handle->lock = xSemaphoreCreateMutex();
    if (!handle->lock) {
        heap_caps_free(handle);
        return ESP_ERR_NO_MEM;
    }

    const mosaico_module_mgr_claim_config_t claim_cfg = {
        .expected_type = MOSAICO_BOARD_TYPE_ROTARY_KNOB,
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
    handle->enc_a_io = bsp_subboard_map_gpio(bsp_slot, ROTARY_LEFT_ENC_A_GPIO);
    handle->enc_b_io = bsp_subboard_map_gpio(bsp_slot, ROTARY_LEFT_ENC_B_GPIO);
    handle->enc_sw_io = bsp_subboard_map_gpio(bsp_slot, ROTARY_LEFT_ENC_SW_GPIO);
    handle->rgb_io = bsp_subboard_map_gpio(bsp_slot, ROTARY_LEFT_RGB_GPIO);

    ret = configure_encoder_gpios(handle);
    if (ret != ESP_OK) {
        goto fail;
    }

    if (active.enable_leds) {
        ret = create_led_strip(handle, active.ring_led_count);
        if (ret != ESP_OK) {
            goto fail;
        }
    }

    ESP_LOGI(TAG, "Rotary Knob ready: slot=%s A=%d B=%d SW=%d RGB=%d(%s)",
             mosaico_module_mgr_slot_to_name(handle->slot),
             handle->enc_a_io, handle->enc_b_io, handle->enc_sw_io,
             handle->rgb_io, handle->strip ? "on" : "off");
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

esp_err_t mosaico_rotary_knob_read(mosaico_rotary_knob_handle_t handle,
                                   mosaico_rotary_knob_state_t *out_state)
{
    ESP_RETURN_ON_FALSE(handle && out_state, ESP_ERR_INVALID_ARG, TAG, "invalid read arguments");

    xSemaphoreTake(handle->lock, portMAX_DELAY);
    esp_err_t ret = check_present_locked(handle);
    if (ret != ESP_OK) {
        xSemaphoreGive(handle->lock);
        return ret;
    }

    int32_t raw_edges = 0;
    int32_t detents = 0;
    portENTER_CRITICAL(&handle->isr_mux);
    raw_edges = handle->raw_edges;
    detents = handle->detent_position;
    portEXIT_CRITICAL(&handle->isr_mux);

    const int32_t delta = detents - handle->last_read_position;
    handle->last_read_position = detents;

    const bool raw_pressed = gpio_get_level(handle->enc_sw_io) == 0;
    const int64_t now_us = esp_timer_get_time();
    const bool prev_pressed = handle->stable_pressed;

    if (!handle->button_primed || handle->config.button_debounce_ms == 0) {
        handle->stable_pressed = raw_pressed;
        handle->candidate_pressed = raw_pressed;
        handle->candidate_since_us = now_us;
        handle->button_primed = true;
    } else {
        if (raw_pressed != handle->candidate_pressed) {
            handle->candidate_pressed = raw_pressed;
            handle->candidate_since_us = now_us;
        } else if ((now_us - handle->candidate_since_us) >=
                   (int64_t)handle->config.button_debounce_ms * 1000LL) {
            handle->stable_pressed = raw_pressed;
        }
    }

    *out_state = (mosaico_rotary_knob_state_t) {
        .slot = handle->slot,
        .position = detents,
        .delta = delta,
        .raw_edges = raw_edges,
        .pressed = handle->stable_pressed,
        .just_pressed = handle->stable_pressed && !prev_pressed,
        .just_released = !handle->stable_pressed && prev_pressed,
    };
    xSemaphoreGive(handle->lock);
    return ESP_OK;
}

esp_err_t mosaico_rotary_knob_reset_position(mosaico_rotary_knob_handle_t handle,
                                             int32_t position)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    const int32_t scaled = position * (int32_t)handle->config.edges_per_detent;
    portENTER_CRITICAL(&handle->isr_mux);
    handle->raw_edges = scaled;
    handle->pending_edges = 0;
    handle->detent_position = position;
    portEXIT_CRITICAL(&handle->isr_mux);
    handle->last_read_position = position;
    xSemaphoreGive(handle->lock);
    return ESP_OK;
}

esp_err_t mosaico_rotary_knob_set_brightness(mosaico_rotary_knob_handle_t handle,
                                             uint8_t brightness)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    handle->config.led_brightness = brightness;
    esp_err_t ret = handle->strip ? push_leds_locked(handle, handle->colors) : ESP_OK;
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_rotary_knob_led_set(mosaico_rotary_knob_handle_t handle,
                                      uint8_t index,
                                      mosaico_rotary_knob_rgb_t color)
{
    ESP_RETURN_ON_FALSE(handle,
                        ESP_ERR_INVALID_ARG, TAG, "invalid handle or LED index");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    if (index >= handle->config.ring_led_count) {
        xSemaphoreGive(handle->lock);
        return ESP_ERR_INVALID_ARG;
    }
    mosaico_rotary_knob_rgb_t next[MOSAICO_ROTARY_KNOB_MAX_LED_COUNT];
    memcpy(next, handle->colors, sizeof(next));
    next[index] = color;
    esp_err_t ret = push_leds_locked(handle, next);
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_rotary_knob_led_write(mosaico_rotary_knob_handle_t handle,
                                        const mosaico_rotary_knob_rgb_t *colors,
                                        size_t count)
{
    ESP_RETURN_ON_FALSE(handle && colors,
                        ESP_ERR_INVALID_ARG, TAG, "invalid LED frame");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    if (count != handle->config.ring_led_count) {
        xSemaphoreGive(handle->lock);
        return ESP_ERR_INVALID_ARG;
    }
    esp_err_t ret = push_leds_locked(handle, colors);
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_rotary_knob_led_fill(mosaico_rotary_knob_handle_t handle,
                                       mosaico_rotary_knob_rgb_t color)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    mosaico_rotary_knob_rgb_t next[MOSAICO_ROTARY_KNOB_MAX_LED_COUNT] = {0};
    for (size_t i = 0; i < handle->config.ring_led_count; ++i) {
        next[i] = color;
    }
    esp_err_t ret = push_leds_locked(handle, next);
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_rotary_knob_led_clear(mosaico_rotary_knob_handle_t handle)
{
    const mosaico_rotary_knob_rgb_t off = {0, 0, 0};
    return mosaico_rotary_knob_led_fill(handle, off);
}

esp_err_t mosaico_rotary_knob_set_led_count(mosaico_rotary_knob_handle_t handle,
                                            uint8_t led_count)
{
    ESP_RETURN_ON_FALSE(handle && (led_count == 6U || led_count == 8U),
                        ESP_ERR_INVALID_ARG, TAG, "ring LED count must be 6 or 8");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    esp_err_t ret = ESP_OK;
    if (handle->config.ring_led_count != led_count ||
        (handle->config.enable_leds && !handle->strip)) {
        if (handle->strip) {
            (void)led_strip_clear(handle->strip);
            (void)led_strip_del(handle->strip);
            handle->strip = NULL;
            (void)bsp_subboard_release_output(handle->rgb_io);
        }
        memset(handle->colors, 0, sizeof(handle->colors));
        if (handle->config.enable_leds) {
            ret = create_led_strip(handle, led_count);
        }
        if (ret == ESP_OK) {
            handle->config.ring_led_count = led_count;
        }
    }
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_rotary_knob_get_slot(mosaico_rotary_knob_handle_t handle,
                                       mosaico_module_mgr_slot_t *out_slot)
{
    ESP_RETURN_ON_FALSE(handle && out_slot, ESP_ERR_INVALID_ARG, TAG, "invalid slot query");
    *out_slot = handle->slot;
    return ESP_OK;
}

esp_err_t mosaico_rotary_knob_close(mosaico_rotary_knob_handle_t handle)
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
    ESP_LOGI(TAG, "Rotary Knob closed: slot=%s", mosaico_module_mgr_slot_to_name(slot));
    return ESP_OK;
}
