/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "driver/ledc.h"
#include "esp_err.h"
#include "mosaico_module_mgr.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MOSAICO_LIGHTING_CTRL_1_BOARD_ID       1U
#define MOSAICO_LIGHTING_CTRL_1_MATRIX_WIDTH   4U
#define MOSAICO_LIGHTING_CTRL_1_MATRIX_HEIGHT  4U
#define MOSAICO_LIGHTING_CTRL_1_MATRIX_PIXELS  16U
#define MOSAICO_LIGHTING_CTRL_1_PWM_CHANNELS   3U

#define MOSAICO_LIGHTING_CTRL_1_DEFAULT_CONFIG() { \
    .slot = MOSAICO_MODULE_MGR_SLOT_AUTO,          \
    .discovery_timeout_ms = 1500,                  \
    .enable_matrix = true,                         \
    .matrix_brightness = 48,                       \
    .ext_strip_leds = 0,                           \
    .ext_strip_brightness = 64,                    \
    .enable_pwm = true,                            \
    .pwm_freq_hz = 4000,                           \
    .ledc_timer = LEDC_TIMER_2,                    \
    .ledc_channel_base = LEDC_CHANNEL_2,           \
    .enable_vbat_adc = false,                      \
    .rotate_with_slot = true,                      \
    .allow_invalid_descriptor = false,             \
}

typedef struct mosaico_lighting_ctrl_1_t *mosaico_lighting_ctrl_1_handle_t;

/** @brief 24-bit RGB color. */
typedef struct {
    uint8_t r;
    uint8_t g;
    uint8_t b;
} mosaico_lighting_rgb_t;

/** @brief Lighting Control (variant 1, board_id=1) configuration. */
typedef struct {
    mosaico_module_mgr_slot_t slot;   /*!< Target slot or MOSAICO_MODULE_MGR_SLOT_AUTO. */
    uint32_t discovery_timeout_ms;    /*!< Claim wait timeout in milliseconds. */
    bool enable_matrix;               /*!< Enable onboard 4x4 WS2812B matrix on pin 4. */
    uint8_t matrix_brightness;        /*!< Onboard matrix brightness scale (0..255). */
    uint16_t ext_strip_leds;          /*!< External J1 addressable strip length (0 disables RMT channel). */
    uint8_t ext_strip_brightness;     /*!< External strip brightness scale (0..255). */
    bool enable_pwm;                  /*!< Enable 3-channel MOSFET PWM outputs on J601. */
    uint32_t pwm_freq_hz;             /*!< PWM carrier frequency in Hz. */
    ledc_timer_t ledc_timer;          /*!< LEDC timer for PWM outputs (avoid LEDC_TIMER_0 used by motor). */
    ledc_channel_t ledc_channel_base; /*!< First of three consecutive LEDC channels for PWM0..PWM2. */
    bool enable_vbat_adc;             /*!< Enable pass-through VBAT_ADC sampling on pin 2. */
    bool rotate_with_slot;             /*!< Rotate the 4x4 logical matrix 180 degrees in the right slot. */
    bool allow_invalid_descriptor;    /*!< Allow claiming an explicit slot with an unprogrammed EEPROM. */
} mosaico_lighting_ctrl_1_config_t;

/**
 * @brief Discover, claim, and initialize Module Lighting Control (board_id = 1).
 *
 * Pass NULL to use @ref MOSAICO_LIGHTING_CTRL_1_DEFAULT_CONFIG.
 */
esp_err_t mosaico_lighting_ctrl_1_open(const mosaico_lighting_ctrl_1_config_t *config,
                                       mosaico_lighting_ctrl_1_handle_t *out_handle);

/** @brief Set one pixel on the 4x4 matrix by row-major index (0..15) and refresh. */
esp_err_t mosaico_lighting_ctrl_1_matrix_set(mosaico_lighting_ctrl_1_handle_t handle,
                                             uint8_t index,
                                             mosaico_lighting_rgb_t color);

/** @brief Set one pixel on the 4x4 matrix by (x, y) in 0..3 and refresh. */
esp_err_t mosaico_lighting_ctrl_1_matrix_set_xy(mosaico_lighting_ctrl_1_handle_t handle,
                                                uint8_t x,
                                                uint8_t y,
                                                mosaico_lighting_rgb_t color);

/** @brief Write all 16 row-major pixels of the 4x4 matrix and refresh. */
esp_err_t mosaico_lighting_ctrl_1_matrix_write(mosaico_lighting_ctrl_1_handle_t handle,
                                               const mosaico_lighting_rgb_t *colors,
                                               size_t count);

/** @brief Fill the 4x4 matrix with a uniform color. */
esp_err_t mosaico_lighting_ctrl_1_matrix_fill(mosaico_lighting_ctrl_1_handle_t handle,
                                              mosaico_lighting_rgb_t color);

/** @brief Clear all 16 pixels of the 4x4 matrix. */
esp_err_t mosaico_lighting_ctrl_1_matrix_clear(mosaico_lighting_ctrl_1_handle_t handle);

/** @brief Update global brightness of the 4x4 matrix (0..255). */
esp_err_t mosaico_lighting_ctrl_1_matrix_set_brightness(mosaico_lighting_ctrl_1_handle_t handle,
                                                        uint8_t brightness);

/** @brief Write colors to the external J1 addressable strip and refresh. */
esp_err_t mosaico_lighting_ctrl_1_ext_strip_write(mosaico_lighting_ctrl_1_handle_t handle,
                                                  const mosaico_lighting_rgb_t *colors,
                                                  size_t count);

/** @brief Fill the external J1 addressable strip with one color. */
esp_err_t mosaico_lighting_ctrl_1_ext_strip_fill(mosaico_lighting_ctrl_1_handle_t handle,
                                                 mosaico_lighting_rgb_t color);

/** @brief Clear the external J1 addressable strip. */
esp_err_t mosaico_lighting_ctrl_1_ext_strip_clear(mosaico_lighting_ctrl_1_handle_t handle);

/** @brief Set 8-bit duty cycle (0..255) on one MOSFET PWM channel (0..2). */
esp_err_t mosaico_lighting_ctrl_1_pwm_set_channel(mosaico_lighting_ctrl_1_handle_t handle,
                                                  uint8_t channel,
                                                  uint8_t duty);

/** @brief Set all three MOSFET PWM channels (PWM0, PWM1, PWM2) in 0..255. */
esp_err_t mosaico_lighting_ctrl_1_pwm_set_rgb(mosaico_lighting_ctrl_1_handle_t handle,
                                              uint8_t pwm0,
                                              uint8_t pwm1,
                                              uint8_t pwm2);

/**
 * @brief Read pass-through Side Power battery voltage in mV (requires enable_vbat_adc).
 */
esp_err_t mosaico_lighting_ctrl_1_read_vbat_mv(mosaico_lighting_ctrl_1_handle_t handle,
                                               int *out_vbat_mv);

/** @brief Query the slot owned by this handle. */
esp_err_t mosaico_lighting_ctrl_1_get_slot(mosaico_lighting_ctrl_1_handle_t handle,
                                           mosaico_module_mgr_slot_t *out_slot);

/** @brief Turn off all outputs, release RMT/LEDC/ADC resources, and release the slot. */
esp_err_t mosaico_lighting_ctrl_1_close(mosaico_lighting_ctrl_1_handle_t handle);

#ifdef __cplusplus
}
#endif
