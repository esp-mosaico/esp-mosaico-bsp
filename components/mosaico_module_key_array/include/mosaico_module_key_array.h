/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "mosaico_module_mgr.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MOSAICO_KEY_ARRAY_ROWS       4U
#define MOSAICO_KEY_ARRAY_COLS       4U
#define MOSAICO_KEY_ARRAY_KEY_COUNT  (MOSAICO_KEY_ARRAY_ROWS * MOSAICO_KEY_ARRAY_COLS)
#define MOSAICO_KEY_ARRAY_LED_COUNT  16U

#define MOSAICO_KEY_ARRAY_DEFAULT_CONFIG() {  \
    .slot = MOSAICO_MODULE_MGR_SLOT_AUTO,     \
    .discovery_timeout_ms = 1500,             \
    .col_settle_us = 20,                      \
    .debounce_scans = 2,                      \
    .enable_leds = true,                      \
    .led_brightness = 48,                     \
    .rotate_with_slot = true,                 \
    .variant = MOSAICO_KEY_ARRAY_VARIANT_4X4_RGB, \
    .allow_invalid_descriptor = false,        \
}

typedef struct mosaico_key_array_t *mosaico_key_array_handle_t;

typedef enum {
    MOSAICO_KEY_ARRAY_VARIANT_4X4_RGB = 0, /*!< 74HC138-selected 4x4 matrix plus 16 WS2812B LEDs. */
    MOSAICO_KEY_ARRAY_VARIANT_3X3,          /*!< Direct 3x3 diode matrix, no onboard RGB LEDs. */
} mosaico_key_array_variant_t;

/** @brief RGB color value for per-key WS2812B LEDs. */
typedef struct {
    uint8_t r;
    uint8_t g;
    uint8_t b;
} mosaico_key_array_rgb_t;

/** @brief Key Array module configuration. */
typedef struct {
    mosaico_module_mgr_slot_t slot;    /*!< Target slot or MOSAICO_MODULE_MGR_SLOT_AUTO. */
    uint32_t discovery_timeout_ms;     /*!< Claim wait timeout in milliseconds. */
    uint16_t col_settle_us;            /*!< Column address settle delay in microseconds (5..1000). */
    uint8_t debounce_scans;            /*!< Consecutive matching scans required to update debounced state (>=1). */
    bool enable_leds;                  /*!< Initialize WS2812B backlight on connector pin 13 (GPIO33/GPIO59). */
    uint8_t led_brightness;            /*!< Global LED brightness scale (0..255). */
    bool rotate_with_slot;             /*!< Mirror row/col by 180 degrees when mounted in the right slot. */
    mosaico_key_array_variant_t variant; /*!< Physical key-array hardware revision. */
    bool allow_invalid_descriptor;     /*!< Allow claiming an explicit slot with an unprogrammed EEPROM. */
} mosaico_key_array_config_t;

/** @brief Snapshot of a 4x4 key matrix scan. */
typedef struct {
    mosaico_module_mgr_slot_t slot;                             /*!< Claimed module slot. */
    uint16_t raw_mask;                                          /*!< Unfiltered bitmask, bit (row * 4 + col). */
    uint16_t pressed_mask;                                      /*!< Debounced pressed bitmask, bit (row * 4 + col). */
    uint16_t just_pressed_mask;                                 /*!< Keys that transitioned to pressed on this scan. */
    uint16_t just_released_mask;                                /*!< Keys that transitioned to released on this scan. */
    bool keys[MOSAICO_KEY_ARRAY_ROWS][MOSAICO_KEY_ARRAY_COLS];  /*!< Debounced per-key state. */
} mosaico_key_array_state_t;

/**
 * @brief Discover, claim, and initialize a Module Key Array subboard.
 *
 * Pass NULL to use @ref MOSAICO_KEY_ARRAY_DEFAULT_CONFIG.
 */
esp_err_t mosaico_key_array_open(const mosaico_key_array_config_t *config,
                                 mosaico_key_array_handle_t *out_handle);

/**
 * @brief Scan all four 74HC138 columns and return debounced key states and edge masks.
 */
esp_err_t mosaico_key_array_scan(mosaico_key_array_handle_t handle,
                                 mosaico_key_array_state_t *out_state);

/**
 * @brief Update global backlight brightness (0..255) and refresh LEDs.
 */
esp_err_t mosaico_key_array_set_brightness(mosaico_key_array_handle_t handle,
                                           uint8_t brightness);

/**
 * @brief Set one zero-based WS2812B LED (0..15) and refresh immediately.
 */
esp_err_t mosaico_key_array_led_set(mosaico_key_array_handle_t handle,
                                    uint8_t index,
                                    mosaico_key_array_rgb_t color);

/**
 * @brief Write all 16 WS2812B LEDs in one frame.
 */
esp_err_t mosaico_key_array_led_write(mosaico_key_array_handle_t handle,
                                      const mosaico_key_array_rgb_t *colors,
                                      size_t count);

/**
 * @brief Fill all 16 WS2812B LEDs with a uniform color.
 */
esp_err_t mosaico_key_array_led_fill(mosaico_key_array_handle_t handle,
                                     mosaico_key_array_rgb_t color);

/**
 * @brief Turn off all 16 WS2812B LEDs.
 */
esp_err_t mosaico_key_array_led_clear(mosaico_key_array_handle_t handle);

/** @brief Switch between 4x4+RGB and direct 3x3 hardware variants. */
esp_err_t mosaico_key_array_set_variant(mosaico_key_array_handle_t handle,
                                        mosaico_key_array_variant_t variant);

/** @brief Query the slot owned by this handle. */
esp_err_t mosaico_key_array_get_slot(mosaico_key_array_handle_t handle,
                                     mosaico_module_mgr_slot_t *out_slot);

/**
 * @brief Release GPIO/RMT resources and return the module slot to discovery.
 */
esp_err_t mosaico_key_array_close(mosaico_key_array_handle_t handle);

#ifdef __cplusplus
}
#endif
