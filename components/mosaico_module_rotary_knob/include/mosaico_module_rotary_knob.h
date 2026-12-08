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

#define MOSAICO_ROTARY_KNOB_LED_COUNT      6U
#define MOSAICO_ROTARY_KNOB_MAX_LED_COUNT  8U

/* EC11E15244G1 has 15 pulses and 30 detents per revolution (2 quadrature edges per detent). */
#define MOSAICO_ROTARY_KNOB_DEFAULT_CONFIG() { \
    .slot = MOSAICO_MODULE_MGR_SLOT_AUTO,      \
    .discovery_timeout_ms = 1500,              \
    .edges_per_detent = 2,                     \
    .button_debounce_ms = 20,                  \
    .invert_direction = false,                 \
    .enable_leds = true,                       \
    .led_brightness = 48,                      \
    .ring_led_count = MOSAICO_ROTARY_KNOB_LED_COUNT, \
    .allow_invalid_descriptor = false,         \
}

typedef struct mosaico_rotary_knob_t *mosaico_rotary_knob_handle_t;

/** @brief RGB color value for the 6-LED ring. */
typedef struct {
    uint8_t r;
    uint8_t g;
    uint8_t b;
} mosaico_rotary_knob_rgb_t;

/** @brief Rotary Knob module configuration. */
typedef struct {
    mosaico_module_mgr_slot_t slot; /*!< Target slot or MOSAICO_MODULE_MGR_SLOT_AUTO. */
    uint32_t discovery_timeout_ms;  /*!< Claim wait timeout in milliseconds. */
    uint8_t edges_per_detent;       /*!< Quadrature transitions per detent (2 for EC11E15244G1, 4 for full-cycle). */
    uint16_t button_debounce_ms;    /*!< Push-switch debounce window in milliseconds. */
    bool invert_direction;          /*!< Invert clockwise/counter-clockwise sign. */
    bool enable_leds;               /*!< Initialize 6-LED WS2812B ring on connector pin 11. */
    uint8_t led_brightness;         /*!< Global LED brightness scale (0..255). */
    uint8_t ring_led_count;         /*!< Hardware variant: 6 (_1 board) or 8 (standard board) LEDs. */
    bool allow_invalid_descriptor;  /*!< Allow claiming an explicit slot with an unprogrammed EEPROM. */
} mosaico_rotary_knob_config_t;

/** @brief Snapshot of rotary encoder position and push button state. */
typedef struct {
    mosaico_module_mgr_slot_t slot; /*!< Claimed module slot. */
    int32_t position;               /*!< Accumulated detent count since open or reset. */
    int32_t delta;                  /*!< Detent change since the previous read call. */
    int32_t raw_edges;              /*!< Raw quadrature edge accumulator. */
    bool pressed;                   /*!< Debounced center push-button state. */
    bool just_pressed;              /*!< True if button transitioned to pressed since previous read. */
    bool just_released;             /*!< True if button transitioned to released since previous read. */
} mosaico_rotary_knob_state_t;

/**
 * @brief Discover, claim, and initialize a Module Rotary Knob subboard.
 *
 * Pass NULL to use @ref MOSAICO_ROTARY_KNOB_DEFAULT_CONFIG.
 */
esp_err_t mosaico_rotary_knob_open(const mosaico_rotary_knob_config_t *config,
                                   mosaico_rotary_knob_handle_t *out_handle);

/**
 * @brief Read current encoder detent count, incremental delta, and debounced button state.
 */
esp_err_t mosaico_rotary_knob_read(mosaico_rotary_knob_handle_t handle,
                                   mosaico_rotary_knob_state_t *out_state);

/**
 * @brief Reset accumulated detent position to a specified value (typically 0).
 */
esp_err_t mosaico_rotary_knob_reset_position(mosaico_rotary_knob_handle_t handle,
                                             int32_t position);

/**
 * @brief Update global ring brightness (0..255) and refresh LEDs.
 */
esp_err_t mosaico_rotary_knob_set_brightness(mosaico_rotary_knob_handle_t handle,
                                             uint8_t brightness);

/**
 * @brief Set one LED on the 6-LED ring (0..5) and refresh immediately.
 */
esp_err_t mosaico_rotary_knob_led_set(mosaico_rotary_knob_handle_t handle,
                                      uint8_t index,
                                      mosaico_rotary_knob_rgb_t color);

/**
 * @brief Write all configured ring LEDs (6 or 8) in one frame.
 */
esp_err_t mosaico_rotary_knob_led_write(mosaico_rotary_knob_handle_t handle,
                                        const mosaico_rotary_knob_rgb_t *colors,
                                        size_t count);

/**
 * @brief Fill all 6 ring LEDs with a uniform color.
 */
esp_err_t mosaico_rotary_knob_led_fill(mosaico_rotary_knob_handle_t handle,
                                       mosaico_rotary_knob_rgb_t color);

/**
 * @brief Turn off all 6 ring LEDs.
 */
esp_err_t mosaico_rotary_knob_led_clear(mosaico_rotary_knob_handle_t handle);

/** @brief Select the physical 6- or 8-LED hardware variant. */
esp_err_t mosaico_rotary_knob_set_led_count(mosaico_rotary_knob_handle_t handle,
                                            uint8_t led_count);

/** @brief Query the slot owned by this handle. */
esp_err_t mosaico_rotary_knob_get_slot(mosaico_rotary_knob_handle_t handle,
                                       mosaico_module_mgr_slot_t *out_slot);

/**
 * @brief Release GPIO/ISR/RMT resources and return the module slot to discovery.
 */
esp_err_t mosaico_rotary_knob_close(mosaico_rotary_knob_handle_t handle);

#ifdef __cplusplus
}
#endif
