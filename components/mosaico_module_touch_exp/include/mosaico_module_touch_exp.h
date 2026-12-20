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
#define MOSAICO_TOUCH_EXP_PAD_CELL_COUNT \
    (MOSAICO_TOUCH_EXP_PAD_ROWS * MOSAICO_TOUCH_EXP_PAD_COLS)
#define MOSAICO_TOUCH_EXP_BODY_POINT_COUNT 4U
#define MOSAICO_TOUCH_EXP_LED_COUNT     8U

#define MOSAICO_TOUCH_EXP_DEFAULT_CONFIG() {  \
    .discovery_timeout_ms = 1500,             \
    .threshold_permille = 15,                 \
    .adc_oversample = 10,                     \
    .body_d1_threshold_mv = 35,                \
    .body_d2_threshold_mv = 8,                 \
    .body_confirm_count = 3,                   \
    .body_release_count = 5,                   \
    .log_body_samples = false,                 \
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

typedef enum {
    MOSAICO_TOUCH_EXP_BODY_BOOT_CALIBRATION = 0,
    MOSAICO_TOUCH_EXP_BODY_IDLE,
    MOSAICO_TOUCH_EXP_BODY_DUAL_CANDIDATE,
    MOSAICO_TOUCH_EXP_BODY_DUAL_ACTIVE,
    MOSAICO_TOUCH_EXP_BODY_SINGLE_OR_GROUND,
    MOSAICO_TOUCH_EXP_BODY_AMBIGUOUS,
    MOSAICO_TOUCH_EXP_BODY_FAULT,
} mosaico_touch_exp_body_state_t;

typedef enum {
    MOSAICO_TOUCH_EXP_SPAN_UNKNOWN = 0,
    MOSAICO_TOUCH_EXP_SPAN_ADJACENT,
    MOSAICO_TOUCH_EXP_SPAN_ONE_APART,
    MOSAICO_TOUCH_EXP_SPAN_P1_P4,
} mosaico_touch_exp_body_span_t;

/** @brief Touch Expansion module configuration (supported in the left slot only). */
typedef struct {
    uint32_t discovery_timeout_ms;  /*!< Left-slot claim wait timeout in milliseconds. */
    uint16_t threshold_permille;    /*!< Three-frequency median trigger threshold in permille (5..80). */
    uint8_t adc_oversample;         /*!< ADC samples distributed across a 20 ms averaging window (4..64). */
    int body_d1_threshold_mv;       /*!< Valid touch requires d1 < -threshold (default 35 mV). */
    int body_d2_threshold_mv;       /*!< Valid touch requires d2 > threshold (default 8 mV). */
    uint8_t body_confirm_count;     /*!< Consecutive valid windows required to assert touch (3..5). */
    uint8_t body_release_count;     /*!< Consecutive idle windows required to release touch (default 5). */
    bool log_body_samples;          /*!< Emit one TOUCH_CSV diagnostic line per completed ADC window. */
    bool enable_leds;               /*!< Enable the 8-LED WS2812B strip on GPIO48. */
    uint8_t led_brightness;         /*!< Global LED brightness scale (0..255). */
    bool allow_invalid_descriptor;  /*!< Allow claiming the left slot when EEPROM is unprogrammed. */
} mosaico_touch_exp_config_t;

/** @brief Snapshot of 8 conductive standoffs, 4x4 cross-pad, and 4-point body bridge. */
typedef struct {
    uint8_t touch_mask;                             /*!< Bitmask of TOUCH1..TOUCH8 (bit 0 = TOUCH1). */
    bool channels[MOSAICO_TOUCH_EXP_CHANNEL_COUNT]; /*!< Individual channel state for TOUCH1..TOUCH8. */
    uint16_t delta_permille[MOSAICO_TOUCH_EXP_CHANNEL_COUNT]; /*!< Median three-frequency delta per channel. */
    uint16_t thresh_permille;                       /*!< Current trigger threshold. */
    uint16_t max_noise_permille;                    /*!< Maximum idle noise measured at calibration. */
    uint32_t cal_count;                             /*!< Number of completed full calibrations. */
    uint8_t pad_row_mask;                           /*!< Active ROW1..ROW4 bits from TOUCH1..TOUCH4. */
    uint8_t pad_col_mask;                           /*!< Active COL1..COL4 bits from TOUCH5..TOUCH8. */
    uint16_t pad_cell_mask;                         /*!< Active 4x4 cells; bit (row * 4 + col). */
    bool pad_active;                                /*!< True when at least one ROW (1..4) and COL (5..8) intersect. */
    int8_t pad_row;                                 /*!< Active 4x4 touchpad row (0..3), or -1 if inactive. */
    int8_t pad_col;                                 /*!< Active 4x4 touchpad column (0..3), or -1 if inactive. */
    uint16_t pad_row_position_permille;             /*!< Strength-weighted row position, 0..1000. */
    uint16_t pad_col_position_permille;             /*!< Strength-weighted column position, 0..1000. */
    uint16_t pad_strength_permille;                 /*!< Weaker of summed row/column touch strengths. */
    int adc1_mv;                                    /*!< ADC1 / GPIO53 filtered voltage in mV. */
    int adc2_mv;                                    /*!< ADC2 / GPIO55 filtered voltage in mV. */
    int adc1_raw;                                   /*!< ADC1 averaged raw code. */
    int adc2_raw;                                   /*!< ADC2 averaged raw code. */
    int adc1_base_mv;                               /*!< Slowly tracked no-touch ADC1 baseline. */
    int adc2_base_mv;                               /*!< Slowly tracked no-touch ADC2 baseline. */
    int d1_mv;                                      /*!< adc1_mv - adc1_base_mv. */
    int d2_mv;                                      /*!< adc2_mv - adc2_base_mv. */
    uint16_t body_ratio_permille;                   /*!< Measured |d1| / |d2| ratio. */
    int body_balance_error_mv;                      /*!< d1 + 3.3*d2 balance error in mV. */
    uint8_t body_valid_count;                       /*!< Current consecutive-valid window count. */
    uint8_t body_idle_count;                        /*!< Current consecutive-idle window count. */
    mosaico_touch_exp_body_state_t body_state;      /*!< Current raw classification. */
    mosaico_touch_exp_body_span_t body_span;        /*!< Approximate point spacing when touch is valid. */
    bool body_conduction_active;                    /*!< Debounced valid two-point human conduction. */
} mosaico_touch_exp_state_t;

/**
 * @brief Discover, claim (left slot only), and initialize a Module Touch Expansion subboard.
 *
 * Pass NULL to use @ref MOSAICO_TOUCH_EXP_DEFAULT_CONFIG.
 */
esp_err_t mosaico_touch_exp_open(const mosaico_touch_exp_config_t *config,
                                 mosaico_touch_exp_handle_t *out_handle);

/**
 * @brief Sample the 8 copper-standoff channels, 4x4 pad matrix, and 4-point body bridge.
 *
 * The 4x4 pad shares the same eight touch lines: TOUCH1..4 are rows and
 * TOUCH5..8 are columns. pad_cell_mask therefore reports the row/column
 * intersections seen in the current sample.
 */
esp_err_t mosaico_touch_exp_read(mosaico_touch_exp_handle_t handle,
                                 mosaico_touch_exp_state_t *out_state);

/** @brief Reset hardware benchmark and recapture capacitive and body-bridge baselines. */
esp_err_t mosaico_touch_exp_calibrate(mosaico_touch_exp_handle_t handle);

/** @brief Set the three-frequency median trigger threshold in permille (5..80). */
esp_err_t mosaico_touch_exp_set_threshold_permille(mosaico_touch_exp_handle_t handle,
                                                   uint16_t permille);

/**
 * @brief Recapture the idle voltage baseline for the 4-point resistor ladder.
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
