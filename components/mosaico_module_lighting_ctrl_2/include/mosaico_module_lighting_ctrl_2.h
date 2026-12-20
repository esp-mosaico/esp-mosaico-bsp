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

#define MOSAICO_LIGHTING_CTRL_2_BOARD_ID       2U
#define MOSAICO_LIGHTING_CTRL_2_MATRIX_WIDTH   16U
#define MOSAICO_LIGHTING_CTRL_2_MATRIX_HEIGHT  16U
#define MOSAICO_LIGHTING_CTRL_2_MATRIX_PIXELS  256U
#define MOSAICO_LIGHTING_CTRL_2_PWM_CHANNELS   3U
#define MOSAICO_LIGHTING_CTRL_2_I2C_ADDR_LEFT  0x34U /* U2 (AD=GND) */
#define MOSAICO_LIGHTING_CTRL_2_I2C_ADDR_RIGHT 0x37U /* U3 (AD=VCC_3V3) */

#define MOSAICO_LIGHTING_CTRL_2_DEFAULT_CONFIG() { \
    .slot = MOSAICO_MODULE_MGR_SLOT_AUTO,          \
    .discovery_timeout_ms = 1500,                  \
    .i2c_freq_hz = 400000,                         \
    .global_current = 32,                          \
    .cs_scaling = 0xFF,                            \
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

typedef struct mosaico_lighting_ctrl_2_t *mosaico_lighting_ctrl_2_handle_t;

/** @brief 24-bit RGB color for the external J1 addressable strip. */
typedef struct {
    uint8_t r;
    uint8_t g;
    uint8_t b;
} mosaico_lighting_ctrl_2_rgb_t;

/** @brief Lighting Control (variant 2, board_id=2) configuration. */
typedef struct {
    mosaico_module_mgr_slot_t slot;   /*!< Target slot or MOSAICO_MODULE_MGR_SLOT_AUTO. */
    uint32_t discovery_timeout_ms;    /*!< Claim wait timeout in milliseconds. */
    uint32_t i2c_freq_hz;             /*!< HTR3229 I2C clock speed in Hz (up to 1 MHz). */
    uint8_t global_current;           /*!< HTR3229 Global Current Control GCC (0..64). */
    uint8_t cs_scaling;               /*!< Per-CS scaling register value (0..255). */
    uint16_t ext_strip_leds;          /*!< External J1 addressable strip length (0 disables RMT channel). */
    uint8_t ext_strip_brightness;     /*!< External strip brightness scale (0..255). */
    bool enable_pwm;                  /*!< Enable 3-channel MOSFET PWM outputs on J601. */
    uint32_t pwm_freq_hz;             /*!< PWM carrier frequency in Hz. */
    ledc_timer_t ledc_timer;          /*!< LEDC timer for PWM outputs. */
    ledc_channel_t ledc_channel_base; /*!< First of three consecutive LEDC channels for PWM0..PWM2. */
    bool enable_vbat_adc;             /*!< Enable pass-through VBAT_ADC sampling on pin 2. */
    bool rotate_with_slot;             /*!< Rotate logical 16x16 coordinates 180 degrees in the right slot. */
    bool allow_invalid_descriptor;    /*!< Allow claiming an explicit slot with an unprogrammed EEPROM. */
} mosaico_lighting_ctrl_2_config_t;

/**
 * @brief Discover, claim, and initialize Module Lighting Control (board_id = 2).
 *
 * Pass NULL to use @ref MOSAICO_LIGHTING_CTRL_2_DEFAULT_CONFIG.
 */
esp_err_t mosaico_lighting_ctrl_2_open(const mosaico_lighting_ctrl_2_config_t *config,
                                       mosaico_lighting_ctrl_2_handle_t *out_handle);

/**
 * @brief Set one pixel in the 16x16 buffered framebuffer (x: 0..15, y: 0..15) without I2C transfer.
 *
 * Call @ref mosaico_lighting_ctrl_2_matrix_refresh to flush the framebuffer to both HTR3229 drivers.
 */
esp_err_t mosaico_lighting_ctrl_2_matrix_set_pixel(mosaico_lighting_ctrl_2_handle_t handle,
                                                   uint8_t x,
                                                   uint8_t y,
                                                   uint8_t pwm);

/**
 * @brief Write a full 16x16 row-major 8-bit brightness image (256 bytes) and flush immediately.
 */
esp_err_t mosaico_lighting_ctrl_2_matrix_write(mosaico_lighting_ctrl_2_handle_t handle,
                                               const uint8_t *pixels,
                                               size_t count);

/**
 * @brief Flush the buffered 16x16 framebuffer to both HTR3229 drivers.
 */
esp_err_t mosaico_lighting_ctrl_2_matrix_refresh(mosaico_lighting_ctrl_2_handle_t handle);

/**
 * @brief Fill all 256 LEDs with a uniform 8-bit PWM brightness and flush immediately.
 */
esp_err_t mosaico_lighting_ctrl_2_matrix_fill(mosaico_lighting_ctrl_2_handle_t handle,
                                              uint8_t pwm);

/**
 * @brief Blank all 256 LEDs on the 16x16 matrix.
 */
esp_err_t mosaico_lighting_ctrl_2_matrix_clear(mosaico_lighting_ctrl_2_handle_t handle);

/**
 * @brief Adjust HTR3229 Global Current Control register (0..64) on both drivers.
 */
esp_err_t mosaico_lighting_ctrl_2_set_global_current(mosaico_lighting_ctrl_2_handle_t handle,
                                                     uint8_t gcc);

/** @brief Set external J1 strip brightness scale (0..255); applied on next write/fill. */
esp_err_t mosaico_lighting_ctrl_2_set_ext_strip_brightness(mosaico_lighting_ctrl_2_handle_t handle,
                                                           uint8_t brightness);

/** @brief Write colors to the external J1 addressable strip and refresh. */
esp_err_t mosaico_lighting_ctrl_2_ext_strip_write(mosaico_lighting_ctrl_2_handle_t handle,
                                                  const mosaico_lighting_ctrl_2_rgb_t *colors,
                                                  size_t count);

/** @brief Fill the external J1 addressable strip with one color. */
esp_err_t mosaico_lighting_ctrl_2_ext_strip_fill(mosaico_lighting_ctrl_2_handle_t handle,
                                                 mosaico_lighting_ctrl_2_rgb_t color);

/** @brief Clear the external J1 addressable strip. */
esp_err_t mosaico_lighting_ctrl_2_ext_strip_clear(mosaico_lighting_ctrl_2_handle_t handle);

/** @brief Set 8-bit duty cycle (0..255) on one MOSFET PWM channel (0..2). */
esp_err_t mosaico_lighting_ctrl_2_pwm_set_channel(mosaico_lighting_ctrl_2_handle_t handle,
                                                  uint8_t channel,
                                                  uint8_t duty);

/** @brief Set all three MOSFET PWM channels (PWM0, PWM1, PWM2) in 0..255. */
esp_err_t mosaico_lighting_ctrl_2_pwm_set_rgb(mosaico_lighting_ctrl_2_handle_t handle,
                                              uint8_t pwm0,
                                              uint8_t pwm1,
                                              uint8_t pwm2);

/** @brief Read pass-through Side Power battery voltage in mV (requires enable_vbat_adc). */
esp_err_t mosaico_lighting_ctrl_2_read_vbat_mv(mosaico_lighting_ctrl_2_handle_t handle,
                                               int *out_vbat_mv);

/** @brief Query the slot owned by this handle. */
esp_err_t mosaico_lighting_ctrl_2_get_slot(mosaico_lighting_ctrl_2_handle_t handle,
                                           mosaico_module_mgr_slot_t *out_slot);

/** @brief Enter hardware shutdown, turn off PWM/strip outputs, and release the slot. */
esp_err_t mosaico_lighting_ctrl_2_close(mosaico_lighting_ctrl_2_handle_t handle);

#ifdef __cplusplus
}
#endif
