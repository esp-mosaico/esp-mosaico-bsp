/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "mosaico_module_mgr.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Divider ratio numerator/denominator: R1209=150k, R1210=100k -> Vbat = Vadc * 250 / 100. */
#define MOSAICO_SIDE_POWER_DIVIDER_NUM  250
#define MOSAICO_SIDE_POWER_DIVIDER_DEN  100

#define MOSAICO_SIDE_POWER_DEFAULT_CONFIG() {             \
    .slot = MOSAICO_MODULE_MGR_SLOT_AUTO,                 \
    .discovery_timeout_ms = 1500,                         \
    .oversample = 8,                                      \
    .chemistry = MOSAICO_SIDE_POWER_CHEM_AUTO,            \
    .allow_invalid_descriptor = false,                    \
}

typedef struct mosaico_side_power_t *mosaico_side_power_handle_t;

/** @brief Battery chemistry selection mode. */
typedef enum {
    MOSAICO_SIDE_POWER_CHEM_AUTO = 0,     /*!< Identify chemistry from voltage and transient history. */
    MOSAICO_SIDE_POWER_CHEM_LI_ION,       /*!< 1S Li-ion / LiPo battery (3000..4200 mV). */
    MOSAICO_SIDE_POWER_CHEM_ALKALINE_2AA, /*!< 2x AA alkaline pack after Schottky diode (1800..3000 mV). */
} mosaico_side_power_chemistry_t;

/** @brief Battery chemistry resolved by the driver. */
typedef enum {
    MOSAICO_SIDE_POWER_DETECTED_NONE = 0,
    MOSAICO_SIDE_POWER_DETECTED_ALKALINE_2AA,
    MOSAICO_SIDE_POWER_DETECTED_LI_ION,
} mosaico_side_power_detected_chem_t;

/** @brief Current battery power-flow state inferred from voltage history. */
typedef enum {
    MOSAICO_SIDE_POWER_STATE_NO_BATTERY = 0,
    MOSAICO_SIDE_POWER_STATE_DISCHARGING,
    MOSAICO_SIDE_POWER_STATE_CHARGING,
    MOSAICO_SIDE_POWER_STATE_FULL,
    MOSAICO_SIDE_POWER_STATE_STANDBY,
} mosaico_side_power_charge_state_t;

/** @brief Side Power module configuration. */
typedef struct {
    mosaico_module_mgr_slot_t slot;           /*!< Target slot or MOSAICO_MODULE_MGR_SLOT_AUTO. */
    uint32_t discovery_timeout_ms;            /*!< Claim wait timeout in milliseconds. */
    uint8_t oversample;                       /*!< ADC samples averaged per read (1..64). */
    mosaico_side_power_chemistry_t chemistry; /*!< Battery chemistry for percentage estimation. */
    bool allow_invalid_descriptor;            /*!< Allow claiming an explicit slot with an unprogrammed EEPROM. */
} mosaico_side_power_config_t;

/** @brief Sampled Side Power battery telemetry. */
typedef struct {
    mosaico_module_mgr_slot_t slot; /*!< Claimed module slot. */
    int adc_raw;                    /*!< Averaged raw ADC code on VBAT_ADC. */
    int adc_mv;                     /*!< Voltage at VBAT_ADC divider node in millivolts. */
    int battery_mv;                 /*!< Filtered BAT+ voltage in millivolts. */
    uint8_t level_percent;          /*!< Estimated remaining capacity (0..100%). */
    bool battery_present;           /*!< True when BAT+ voltage indicates an attached battery. */
    mosaico_side_power_detected_chem_t detected_chemistry; /*!< Auto-detected battery type. */
    mosaico_side_power_charge_state_t charge_state;        /*!< Charging/discharging state. */
    int16_t slope_mv_per_min;                              /*!< Least-squares voltage slope. */
} mosaico_side_power_data_t;

/**
 * @brief Discover, claim, and initialize a Module Side Power subboard.
 *
 * Pass NULL to use @ref MOSAICO_SIDE_POWER_DEFAULT_CONFIG.
 */
esp_err_t mosaico_side_power_open(const mosaico_side_power_config_t *config,
                                  mosaico_side_power_handle_t *out_handle);

/**
 * @brief Sample battery voltage and update filtered state-of-charge telemetry.
 *
 * Returns ESP_ERR_NOT_FOUND if the claimed module has been removed.
 */
esp_err_t mosaico_side_power_read(mosaico_side_power_handle_t handle,
                                  mosaico_side_power_data_t *out_data);

/**
 * @brief Change battery chemistry mode (AUTO, LI_ION, or ALKALINE_2AA).
 */
esp_err_t mosaico_side_power_set_chemistry(mosaico_side_power_handle_t handle,
                                           mosaico_side_power_chemistry_t chemistry);

/**
 * @brief Query the slot owned by this handle.
 */
esp_err_t mosaico_side_power_get_slot(mosaico_side_power_handle_t handle,
                                      mosaico_module_mgr_slot_t *out_slot);

const char *mosaico_side_power_detected_chem_to_str(mosaico_side_power_detected_chem_t chemistry);
const char *mosaico_side_power_charge_state_to_str(mosaico_side_power_charge_state_t state);

/**
 * @brief Release ADC resources and return the module slot to discovery.
 */
esp_err_t mosaico_side_power_close(mosaico_side_power_handle_t handle);

#ifdef __cplusplus
}
#endif
