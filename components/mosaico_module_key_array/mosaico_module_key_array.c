/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include "mosaico_module_key_array.h"

#include <stdlib.h>
#include <string.h>

#include "bsp/subboard.h"
#include "driver/gpio.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "led_strip.h"
#include "soc/soc_caps.h"

static const char *TAG = "mosaico_key_array";

/* Canonical left-slot GPIOs from Module Key Array V1.0 schematic (J300):
 *   COL_A0 = pin 12 (GPIO4), COL_A1 = pin 8 (GPIO12)
 *   ROW0..ROW3 = pins 2, 4, 6, 11 (GPIO53, GPIO48, GPIO13, GPIO15)
 *   RGB_DATA = pin 13 (GPIO33 -> right GPIO59)
 */
static const gpio_num_t s_left_row_pins[MOSAICO_KEY_ARRAY_ROWS] = {
    GPIO_NUM_53,
    GPIO_NUM_48,
    GPIO_NUM_13,
    GPIO_NUM_15,
};
#define KEY_ARRAY_LEFT_COL_A0_GPIO   GPIO_NUM_4
#define KEY_ARRAY_LEFT_COL_A1_GPIO   GPIO_NUM_12
#define KEY_ARRAY_LEFT_RGB_GPIO      GPIO_NUM_33

struct mosaico_key_array_t {
    mosaico_key_array_config_t config;
    mosaico_module_mgr_slot_t slot;
    mosaico_module_lease_t lease;
    bool subboard_claimed;
    bool pins_configured;
    bool rotated;
    gpio_num_t col_a0_io;
    gpio_num_t col_a1_io;
    gpio_num_t direct_col_io[3];
    gpio_num_t row_io[MOSAICO_KEY_ARRAY_ROWS];
    gpio_num_t rgb_io;
    led_strip_handle_t strip;
    mosaico_key_array_rgb_t colors[MOSAICO_KEY_ARRAY_LED_COUNT];
    uint16_t stable_mask;
    uint16_t candidate_mask;
    uint8_t candidate_count[MOSAICO_KEY_ARRAY_KEY_COUNT];
    bool debounce_primed;
    SemaphoreHandle_t lock;
};

static uint8_t scale_channel(uint8_t value, uint8_t brightness)
{
    return (uint8_t)(((uint16_t)value * brightness) / 255U);
}

static esp_err_t check_present_locked(mosaico_key_array_handle_t handle)
{
    mosaico_module_mgr_info_t info = {0};
    ESP_RETURN_ON_ERROR(mosaico_module_mgr_get_info(handle->slot, &info), TAG, "query slot info failed");
    if (info.presence != MOSAICO_MODULE_PRESENCE_PRESENT ||
        info.owner_state != MOSAICO_MODULE_OWNER_CLAIMED) {
        return ESP_ERR_NOT_FOUND;
    }
    if (!handle->config.allow_invalid_descriptor &&
        (info.descriptor_state != MOSAICO_MODULE_DESCRIPTOR_VALID ||
         info.eeprom.board_type != MOSAICO_BOARD_TYPE_KEY_ARRAY)) {
        return ESP_ERR_NOT_FOUND;
    }
    return ESP_OK;
}

static esp_err_t push_leds_locked(mosaico_key_array_handle_t handle,
                                  const mosaico_key_array_rgb_t *colors)
{
    ESP_RETURN_ON_FALSE(handle->strip, ESP_ERR_INVALID_STATE, TAG, "LED strip is disabled");
    for (uint8_t i = 0; i < MOSAICO_KEY_ARRAY_LED_COUNT; ++i) {
        const uint8_t physical = handle->rotated ? (MOSAICO_KEY_ARRAY_LED_COUNT - 1U - i) : i;
        ESP_RETURN_ON_ERROR(
            led_strip_set_pixel(handle->strip, physical,
                                scale_channel(colors[i].r, handle->config.led_brightness),
                                scale_channel(colors[i].g, handle->config.led_brightness),
                                scale_channel(colors[i].b, handle->config.led_brightness)),
            TAG, "set LED %u failed", i);
    }
    ESP_RETURN_ON_ERROR(led_strip_refresh(handle->strip), TAG, "refresh LEDs failed");
    if (colors != handle->colors) {
        memcpy(handle->colors, colors, sizeof(handle->colors));
    }
    return ESP_OK;
}

static esp_err_t configure_matrix_gpios(mosaico_key_array_handle_t handle)
{
    if (handle->config.variant == MOSAICO_KEY_ARRAY_VARIANT_3X3) {
        uint64_t row_mask = 0;
        uint64_t col_mask = 0;
        for (size_t i = 0; i < 3U; ++i) {
            (void)gpio_reset_pin(handle->row_io[i]);
            (void)gpio_reset_pin(handle->direct_col_io[i]);
            row_mask |= BIT64(handle->row_io[i]);
            col_mask |= BIT64(handle->direct_col_io[i]);
            (void)gpio_set_level(handle->direct_col_io[i], 1);
        }
        const gpio_config_t row_cfg = {
            .pin_bit_mask = row_mask,
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = GPIO_PULLUP_ENABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        ESP_RETURN_ON_ERROR(gpio_config(&row_cfg), TAG, "configure 3x3 rows failed");
        const gpio_config_t col_cfg = {
            .pin_bit_mask = col_mask,
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        ESP_RETURN_ON_ERROR(gpio_config(&col_cfg), TAG, "configure 3x3 columns failed");
        for (size_t i = 0; i < 3U; ++i) {
            (void)gpio_set_level(handle->direct_col_io[i], 1);
        }
        handle->pins_configured = true;
        return ESP_OK;
    }

    (void)gpio_reset_pin(handle->col_a0_io);
    (void)gpio_reset_pin(handle->col_a1_io);
    ESP_RETURN_ON_ERROR(gpio_set_level(handle->col_a0_io, 0), TAG, "preset COL_A0 failed");
    ESP_RETURN_ON_ERROR(gpio_set_level(handle->col_a1_io, 0), TAG, "preset COL_A1 failed");

    const gpio_config_t out_cfg = {
        .pin_bit_mask = BIT64(handle->col_a0_io) | BIT64(handle->col_a1_io),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&out_cfg), TAG, "configure column decoder GPIOs failed");

    uint64_t row_mask = 0;
    for (size_t r = 0; r < MOSAICO_KEY_ARRAY_ROWS; ++r) {
        (void)gpio_reset_pin(handle->row_io[r]);
        row_mask |= BIT64(handle->row_io[r]);
    }
    const gpio_config_t in_cfg = {
        .pin_bit_mask = row_mask,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&in_cfg), TAG, "configure row GPIOs failed");
    handle->pins_configured = true;
    return ESP_OK;
}

static esp_err_t create_led_strip(mosaico_key_array_handle_t handle)
{
    (void)gpio_reset_pin(handle->rgb_io);
    const led_strip_config_t strip_cfg = {
        .strip_gpio_num = handle->rgb_io,
        .max_leds = MOSAICO_KEY_ARRAY_LED_COUNT,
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
                        TAG, "create WS2812B RMT strip on GPIO%d failed", handle->rgb_io);
    return led_strip_clear(handle->strip);
}

static esp_err_t release_resources(mosaico_key_array_handle_t handle)
{
    if (!handle) {
        return ESP_OK;
    }
    if (handle->strip) {
        (void)led_strip_clear(handle->strip);
        (void)led_strip_del(handle->strip);
        handle->strip = NULL;
        (void)bsp_subboard_release_output(handle->rgb_io);
    }
    if (handle->pins_configured) {
        (void)gpio_reset_pin(handle->col_a0_io);
        (void)gpio_reset_pin(handle->col_a1_io);
        for (size_t r = 0; r < MOSAICO_KEY_ARRAY_ROWS; ++r) {
            (void)gpio_reset_pin(handle->row_io[r]);
        }
        for (size_t c = 0; c < 3U; ++c) {
            (void)gpio_reset_pin(handle->direct_col_io[c]);
        }
        handle->pins_configured = false;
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
    return mosaico_key_array_close(ctx);
}

esp_err_t mosaico_key_array_open(const mosaico_key_array_config_t *config,
                                 mosaico_key_array_handle_t *out_handle)
{
    ESP_RETURN_ON_FALSE(out_handle, ESP_ERR_INVALID_ARG, TAG, "output handle is null");
    *out_handle = NULL;

    mosaico_key_array_config_t active =
        config ? *config : (mosaico_key_array_config_t)MOSAICO_KEY_ARRAY_DEFAULT_CONFIG();
    ESP_RETURN_ON_FALSE(
        (active.slot == MOSAICO_MODULE_MGR_SLOT_AUTO ||
         (active.slot >= MOSAICO_MODULE_MGR_SLOT_LEFT && active.slot < MOSAICO_MODULE_MGR_SLOT_COUNT)) &&
            active.discovery_timeout_ms > 0 &&
            active.col_settle_us >= 5 && active.col_settle_us <= 1000 &&
            active.debounce_scans >= 1 &&
            (active.variant == MOSAICO_KEY_ARRAY_VARIANT_4X4_RGB ||
             active.variant == MOSAICO_KEY_ARRAY_VARIANT_3X3) &&
            (!active.allow_invalid_descriptor || active.slot != MOSAICO_MODULE_MGR_SLOT_AUTO),
        ESP_ERR_INVALID_ARG, TAG, "invalid key array configuration");

    ESP_RETURN_ON_ERROR(mosaico_module_mgr_init(NULL), TAG, "initialize module manager failed");

    mosaico_key_array_handle_t handle =
        heap_caps_calloc(1, sizeof(*handle), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_NO_MEM, TAG, "allocate key array handle failed");
    handle->config = active;
    handle->lock = xSemaphoreCreateMutex();
    if (!handle->lock) {
        heap_caps_free(handle);
        return ESP_ERR_NO_MEM;
    }

    const mosaico_module_mgr_claim_config_t claim_cfg = {
        .expected_type = MOSAICO_BOARD_TYPE_KEY_ARRAY,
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
    handle->col_a0_io = bsp_subboard_map_gpio(bsp_slot, KEY_ARRAY_LEFT_COL_A0_GPIO);
    handle->col_a1_io = bsp_subboard_map_gpio(bsp_slot, KEY_ARRAY_LEFT_COL_A1_GPIO);
    for (size_t r = 0; r < MOSAICO_KEY_ARRAY_ROWS; ++r) {
        handle->row_io[r] = bsp_subboard_map_gpio(bsp_slot, s_left_row_pins[r]);
    }
    handle->rgb_io = bsp_subboard_map_gpio(bsp_slot, KEY_ARRAY_LEFT_RGB_GPIO);
    handle->direct_col_io[0] = bsp_subboard_map_gpio(bsp_slot, GPIO_NUM_12);
    handle->direct_col_io[1] = bsp_subboard_map_gpio(bsp_slot, GPIO_NUM_4);
    handle->direct_col_io[2] = bsp_subboard_map_gpio(bsp_slot, GPIO_NUM_15);

    ret = configure_matrix_gpios(handle);
    if (ret != ESP_OK) {
        goto fail;
    }

    if (active.enable_leds && active.variant == MOSAICO_KEY_ARRAY_VARIANT_4X4_RGB) {
        ret = create_led_strip(handle);
        if (ret != ESP_OK) {
            goto fail;
        }
    }

    ESP_LOGI(TAG, "Key Array ready: slot=%s COL_A0=%d COL_A1=%d ROW=[%d,%d,%d,%d] RGB=%d(%s)",
             mosaico_module_mgr_slot_to_name(handle->slot),
             handle->col_a0_io, handle->col_a1_io,
             handle->row_io[0], handle->row_io[1], handle->row_io[2], handle->row_io[3],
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

esp_err_t mosaico_key_array_scan(mosaico_key_array_handle_t handle,
                                 mosaico_key_array_state_t *out_state)
{
    ESP_RETURN_ON_FALSE(handle && out_state, ESP_ERR_INVALID_ARG, TAG, "invalid scan arguments");

    xSemaphoreTake(handle->lock, portMAX_DELAY);
    esp_err_t ret = check_present_locked(handle);
    if (ret != ESP_OK) {
        xSemaphoreGive(handle->lock);
        return ret;
    }

    uint16_t raw_mask = 0;
    if (handle->config.variant == MOSAICO_KEY_ARRAY_VARIANT_3X3) {
        for (uint8_t col = 0; col < 3U; ++col) {
            for (uint8_t c = 0; c < 3U; ++c) {
                (void)gpio_set_level(handle->direct_col_io[c], c == col ? 0 : 1);
            }
            esp_rom_delay_us(handle->config.col_settle_us);
            for (uint8_t row = 0; row < 3U; ++row) {
                if (gpio_get_level(handle->row_io[row]) == 0) {
                    uint8_t index = (uint8_t)(row * 3U + col);
                    if (handle->rotated) {
                        index = (uint8_t)(8U - index);
                    }
                    raw_mask |= (uint16_t)(1U << index);
                }
            }
        }
        for (uint8_t c = 0; c < 3U; ++c) {
            (void)gpio_set_level(handle->direct_col_io[c], 1);
        }
    } else {
        for (uint8_t col = 0; col < MOSAICO_KEY_ARRAY_COLS; ++col) {
            (void)gpio_set_level(handle->col_a0_io, col & 0x1U);
            (void)gpio_set_level(handle->col_a1_io, (col >> 1) & 0x1U);
            esp_rom_delay_us(handle->config.col_settle_us);

            for (uint8_t row = 0; row < MOSAICO_KEY_ARRAY_ROWS; ++row) {
                if (gpio_get_level(handle->row_io[row]) == 0) {
                    const uint8_t mr = handle->rotated ? (MOSAICO_KEY_ARRAY_ROWS - 1U - row) : row;
                    const uint8_t mc = handle->rotated ? (MOSAICO_KEY_ARRAY_COLS - 1U - col) : col;
                    raw_mask |= (uint16_t)(1U << (mr * MOSAICO_KEY_ARRAY_COLS + mc));
                }
            }
        }
    }

    const uint16_t prev_stable = handle->stable_mask;
    if (!handle->debounce_primed || handle->config.debounce_scans <= 1) {
        handle->stable_mask = raw_mask;
        handle->candidate_mask = raw_mask;
        handle->debounce_primed = true;
    } else {
        for (uint8_t bit = 0; bit < MOSAICO_KEY_ARRAY_KEY_COUNT; ++bit) {
            const uint16_t mask = (uint16_t)(1U << bit);
            const bool raw_on = (raw_mask & mask) != 0;
            const bool cand_on = (handle->candidate_mask & mask) != 0;
            if (raw_on != cand_on) {
                if (raw_on) {
                    handle->candidate_mask |= mask;
                } else {
                    handle->candidate_mask &= (uint16_t)~mask;
                }
                handle->candidate_count[bit] = 1;
            } else if (handle->candidate_count[bit] < handle->config.debounce_scans) {
                handle->candidate_count[bit]++;
            }
            if (handle->candidate_count[bit] >= handle->config.debounce_scans) {
                if (raw_on) {
                    handle->stable_mask |= mask;
                } else {
                    handle->stable_mask &= (uint16_t)~mask;
                }
            }
        }
    }

    const uint16_t stable = handle->stable_mask;
    mosaico_key_array_state_t state = {
        .slot = handle->slot,
        .raw_mask = raw_mask,
        .pressed_mask = stable,
        .just_pressed_mask = (uint16_t)(stable & ~prev_stable),
        .just_released_mask = (uint16_t)(~stable & prev_stable),
    };
    for (uint8_t r = 0; r < MOSAICO_KEY_ARRAY_ROWS; ++r) {
        for (uint8_t c = 0; c < MOSAICO_KEY_ARRAY_COLS; ++c) {
            const uint8_t bit = handle->config.variant == MOSAICO_KEY_ARRAY_VARIANT_3X3
                                    ? (uint8_t)(r * 3U + c)
                                    : (uint8_t)(r * MOSAICO_KEY_ARRAY_COLS + c);
            state.keys[r][c] =
                r < (handle->config.variant == MOSAICO_KEY_ARRAY_VARIANT_3X3 ? 3U : 4U) &&
                c < (handle->config.variant == MOSAICO_KEY_ARRAY_VARIANT_3X3 ? 3U : 4U) &&
                (stable & (1U << bit)) != 0;
        }
    }
    *out_state = state;
    xSemaphoreGive(handle->lock);
    return ESP_OK;
}

esp_err_t mosaico_key_array_set_brightness(mosaico_key_array_handle_t handle,
                                           uint8_t brightness)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    handle->config.led_brightness = brightness;
    esp_err_t ret = handle->strip ? push_leds_locked(handle, handle->colors) : ESP_OK;
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_key_array_led_set(mosaico_key_array_handle_t handle,
                                    uint8_t index,
                                    mosaico_key_array_rgb_t color)
{
    ESP_RETURN_ON_FALSE(handle && index < MOSAICO_KEY_ARRAY_LED_COUNT,
                        ESP_ERR_INVALID_ARG, TAG, "invalid handle or LED index");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    mosaico_key_array_rgb_t next[MOSAICO_KEY_ARRAY_LED_COUNT];
    memcpy(next, handle->colors, sizeof(next));
    next[index] = color;
    esp_err_t ret = push_leds_locked(handle, next);
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_key_array_led_write(mosaico_key_array_handle_t handle,
                                      const mosaico_key_array_rgb_t *colors,
                                      size_t count)
{
    ESP_RETURN_ON_FALSE(handle && colors && count == MOSAICO_KEY_ARRAY_LED_COUNT,
                        ESP_ERR_INVALID_ARG, TAG, "invalid LED frame");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    esp_err_t ret = push_leds_locked(handle, colors);
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_key_array_led_fill(mosaico_key_array_handle_t handle,
                                     mosaico_key_array_rgb_t color)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    mosaico_key_array_rgb_t next[MOSAICO_KEY_ARRAY_LED_COUNT];
    for (size_t i = 0; i < MOSAICO_KEY_ARRAY_LED_COUNT; ++i) {
        next[i] = color;
    }
    esp_err_t ret = push_leds_locked(handle, next);
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_key_array_led_clear(mosaico_key_array_handle_t handle)
{
    const mosaico_key_array_rgb_t off = {0, 0, 0};
    return mosaico_key_array_led_fill(handle, off);
}

esp_err_t mosaico_key_array_set_variant(mosaico_key_array_handle_t handle,
                                        mosaico_key_array_variant_t variant)
{
    ESP_RETURN_ON_FALSE(handle &&
                            (variant == MOSAICO_KEY_ARRAY_VARIANT_4X4_RGB ||
                             variant == MOSAICO_KEY_ARRAY_VARIANT_3X3),
                        ESP_ERR_INVALID_ARG, TAG, "invalid key array variant");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    esp_err_t ret = ESP_OK;
    if (handle->config.variant != variant) {
        if (handle->strip && variant == MOSAICO_KEY_ARRAY_VARIANT_3X3) {
            (void)led_strip_clear(handle->strip);
            (void)led_strip_del(handle->strip);
            handle->strip = NULL;
            (void)gpio_reset_pin(handle->rgb_io);
        }
        (void)gpio_reset_pin(handle->col_a0_io);
        (void)gpio_reset_pin(handle->col_a1_io);
        for (size_t i = 0; i < MOSAICO_KEY_ARRAY_ROWS; ++i) {
            (void)gpio_reset_pin(handle->row_io[i]);
        }
        for (size_t i = 0; i < 3U; ++i) {
            (void)gpio_reset_pin(handle->direct_col_io[i]);
        }
        handle->pins_configured = false;
        handle->config.variant = variant;
        handle->stable_mask = 0;
        handle->candidate_mask = 0;
        memset(handle->candidate_count, 0, sizeof(handle->candidate_count));
        handle->debounce_primed = false;
        ret = configure_matrix_gpios(handle);
        if (ret == ESP_OK && variant == MOSAICO_KEY_ARRAY_VARIANT_4X4_RGB &&
            handle->config.enable_leds && !handle->strip) {
            ret = create_led_strip(handle);
        }
    }
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_key_array_get_slot(mosaico_key_array_handle_t handle,
                                     mosaico_module_mgr_slot_t *out_slot)
{
    ESP_RETURN_ON_FALSE(handle && out_slot, ESP_ERR_INVALID_ARG, TAG, "invalid slot query");
    *out_slot = handle->slot;
    return ESP_OK;
}

esp_err_t mosaico_key_array_close(mosaico_key_array_handle_t handle)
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
    ESP_LOGI(TAG, "Key Array closed: slot=%s", mosaico_module_mgr_slot_to_name(slot));
    return ESP_OK;
}
