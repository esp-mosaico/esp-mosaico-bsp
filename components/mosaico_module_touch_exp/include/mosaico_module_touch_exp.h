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

#define MOSAICO_TOUCH_EXP_CHANNEL_COUNT 8U
#define MOSAICO_TOUCH_EXP_PAD_ROWS      4U /* TOUCH1..4 -> ROW1..4 */
#define MOSAICO_TOUCH_EXP_PAD_COLS      4U /* TOUCH5..8 -> COL1..4 */
#define MOSAICO_TOUCH_EXP_LED_COUNT     8U

#define MOSAICO_TOUCH_EXP_DEFAULT_CONFIG() {  \
    .discovery_timeout_ms = 1500,             \
    .threshold_permille = 15,                 \
    .adc_oversample = 16,                     \
    .bridge_diff_threshold_mv = 70,           \
    .bridge_min_branch_mv = 20,               \
    .enable_leds = true,                      \
    .led_brightness = 48,                     \
    .allow_invalid_descriptor = false,        \
}

typedef struct mosaico_touch_exp_t *mosaico_touch_exp_handle_t;

/** @brief RGB color value for the 8 onboard WS2812B LEDs. */
typedef struct {
    uint8_t r;
    uint8_t g;
    uint8_t b;
} mosaico_touch_exp_rgb_t;

/** @brief Touch Expansion module configuration (supported in the left slot only). */
typedef struct {
    uint32_t discovery_timeout_ms;  /*!< Left-slot claim wait timeout in milliseconds. */
    uint16_t threshold_permille;    /*!< Three-frequency median trigger threshold in permille (5..80). */
    uint8_t adc_oversample;         /*!< ADC samples averaged per read to suppress 50/60 Hz hum (1..64). */
    int bridge_diff_threshold_mv;   /*!< Minimum (dV2 - dV1) excursion in mV for two-hand screw touch. */
    int bridge_min_branch_mv;       /*!< Minimum opposite-sign excursion on each branch (-dV1 and +dV2). */
    bool enable_leds;               /*!< Enable the 8-LED WS2812B strip on GPIO48. */
    uint8_t led_brightness;         /*!< Global LED brightness scale (0..255). */
    bool allow_invalid_descriptor;  /*!< Allow claiming the left slot when EEPROM is unprogrammed. */
} mosaico_touch_exp_config_t;

/** @brief Snapshot of capacitive touch channels, 4x4 cross-pad, and dual-hand screw bridge. */
typedef struct {
    uint8_t touch_mask;                             /*!< Bitmask of TOUCH1..TOUCH8 (bit 0 = TOUCH1). */
    bool channels[MOSAICO_TOUCH_EXP_CHANNEL_COUNT]; /*!< Individual channel state for TOUCH1..TOUCH8. */
    uint16_t delta_permille[MOSAICO_TOUCH_EXP_CHANNEL_COUNT]; /*!< Median three-frequency delta per channel. */
    uint16_t thresh_permille;                       /*!< Current trigger threshold. */
    uint16_t max_noise_permille;                    /*!< Maximum idle noise measured at calibration. */
    uint32_t cal_count;                             /*!< Number of completed full calibrations. */
    bool pad_active;                                /*!< True when at least one ROW (1..4) and COL (5..8) intersect. */
    int8_t pad_row;                                 /*!< Active 4x4 touchpad row (0..3), or -1 if inactive. */
    int8_t pad_col;                                 /*!< Active 4x4 touchpad column (0..3), or -1 if inactive. */
    int screw_top_mv;                               /*!< Buffered SCREW_P1 ladder voltage (ADC_BUTTON1) in mV. */
    int screw_bottom_mv;                            /*!< Buffered SCREW_P4 ladder voltage (ADC_BUTTON2) in mV. */
    int screw_top_base_mv;                          /*!< Calibrated idle top voltage. */
    int screw_bottom_base_mv;                       /*!< Calibrated idle bottom voltage. */
    int screw_diff_delta_mv;                        /*!< Differential convergence (dV_bottom - dV_top) relative to baseline. */
    bool screw_two_hand_touched;                    /*!< True when opposite-polarity KCL criterion is satisfied. */
    bool screw_touched;                             /*!< Either screw ADC differs from baseline by at least 180 mV. */
} mosaico_touch_exp_state_t;

/**
 * @brief Discover, claim (left slot only), and initialize a Module Touch Expansion subboard.
 *
 * Pass NULL to use @ref MOSAICO_TOUCH_EXP_DEFAULT_CONFIG.
 */
esp_err_t mosaico_touch_exp_open(const mosaico_touch_exp_config_t *config,
                                 mosaico_touch_exp_handle_t *out_handle);

/**
 * @brief Sample the 8 capacitive channels, 4x4 pad intersection, and 4-screw resistor bridge.
 */
esp_err_t mosaico_touch_exp_read(mosaico_touch_exp_handle_t handle,
                                 mosaico_touch_exp_state_t *out_state);

/** @brief Reset hardware benchmark and recapture touch and screw idle baselines. */
esp_err_t mosaico_touch_exp_calibrate(mosaico_touch_exp_handle_t handle);

/** @brief Set the three-frequency median trigger threshold in permille (5..80). */
esp_err_t mosaico_touch_exp_set_threshold_permille(mosaico_touch_exp_handle_t handle,
                                                   uint16_t permille);

/**
 * @brief Recapture the idle voltage baseline for the 4-screw resistor ladder.
 */
esp_err_t mosaico_touch_exp_recalibrate_screws(mosaico_touch_exp_handle_t handle);

/** @brief Update global brightness (0..255) of the 8 WS2812B LEDs. */
esp_err_t mosaico_touch_exp_set_brightness(mosaico_touch_exp_handle_t handle,
                                           uint8_t brightness);

/** @brief Set one WS2812B LED (0..7) and refresh immediately. */
esp_err_t mosaico_touch_exp_led_set(mosaico_touch_exp_handle_t handle,
                                    uint8_t index,
                                    mosaico_touch_exp_rgb_t color);

/** @brief Write all 8 WS2812B LEDs in one frame. */
esp_err_t mosaico_touch_exp_led_write(mosaico_touch_exp_handle_t handle,
                                      const mosaico_touch_exp_rgb_t *colors,
                                      size_t count);

/** @brief Fill all 8 WS2812B LEDs with a uniform color. */
esp_err_t mosaico_touch_exp_led_fill(mosaico_touch_exp_handle_t handle,
                                     mosaico_touch_exp_rgb_t color);

/** @brief Turn off all 8 WS2812B LEDs. */
esp_err_t mosaico_touch_exp_led_clear(mosaico_touch_exp_handle_t handle);

/** @brief Release touch, ADC, and RMT resources and restore left-slot discovery. */
esp_err_t mosaico_touch_exp_close(mosaico_touch_exp_handle_t handle);

#ifdef __cplusplus
}
#endif
