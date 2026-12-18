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

/** @brief VBUF divider: R910=220k, R912=100k -> Vbuf = Vadc * 320 / 100. */
#define MOSAICO_DRIVE_GEN_VBUF_DIV_NUM   320
#define MOSAICO_DRIVE_GEN_VBUF_DIV_DEN   100
#define MOSAICO_DRIVE_GEN_SUPERCAP_F     0.47f

#define MOSAICO_DRIVE_GEN_DEFAULT_CONFIG() {  \
    .slot = MOSAICO_MODULE_MGR_SLOT_AUTO,     \
    .discovery_timeout_ms = 1500,             \
    .mcpwm_group_id = 0,                      \
    .pwm_freq_hz = 20000,                     \
    .counts_per_rev = 840,                    \
    .adc_oversample = 8,                      \
    .invert_encoder = false,                  \
    .allow_invalid_descriptor = false,        \
}

typedef struct mosaico_drive_gen_t *mosaico_drive_gen_handle_t;

/** @brief Operating mode controlled by the hardware DRIVE_CMD interlock. */
typedef enum {
    MOSAICO_DRIVE_GEN_MODE_HARVEST = 0, /*!< H-bridge Hi-Z; motor back-EMF charges 0.47 F supercap. */
    MOSAICO_DRIVE_GEN_MODE_DRIVE,       /*!< Supercap isolated; TMI8837 drives N20 motor via PWM1/PWM2. */
} mosaico_drive_gen_mode_t;

/** @brief Drive & Generate module configuration. */
typedef struct {
    mosaico_module_mgr_slot_t slot; /*!< Target slot or MOSAICO_MODULE_MGR_SLOT_AUTO. */
    uint32_t discovery_timeout_ms;  /*!< Claim wait timeout in milliseconds. */
    int mcpwm_group_id;             /*!< MCPWM group ID for TMI8837 PWM1/PWM2 generation. */
    uint32_t pwm_freq_hz;           /*!< Motor PWM frequency in Hz (typically 20000). */
    uint32_t counts_per_rev;        /*!< Quadrature edges per output shaft revolution (for RPM calculation). */
    uint8_t adc_oversample;         /*!< VBUF_ADC oversampling count (1..64). */
    bool invert_encoder;            /*!< Invert encoder count sign. */
    bool allow_invalid_descriptor;  /*!< Allow claiming an explicit slot with an unprogrammed EEPROM. */
} mosaico_drive_gen_config_t;

/** @brief Telemetry snapshot for supercapacitor energy and N20 shaft motion. */
typedef struct {
    mosaico_module_mgr_slot_t slot; /*!< Claimed module slot. */
    mosaico_drive_gen_mode_t mode;  /*!< Active hardware interlock mode. */
    int16_t drive_permille;         /*!< Current commanded drive duty (-1000..+1000) in DRIVE mode. */
    int vbuf_mv;                    /*!< Filtered 0.47 F supercapacitor voltage in millivolts. */
    uint32_t stored_energy_mj;      /*!< Stored supercapacitor energy 0.5 * C * V^2 in millijoules. */
    uint8_t cap_charge_percent;     /*!< Relative charge percentage up to 5250 mV clamp (0..100%). */
    int64_t encoder_count;          /*!< Cumulative quadrature edge count. */
    float speed_cps;                /*!< Measured quadrature edge rate in counts per second. */
    float shaft_rpm;                /*!< Output shaft speed in RPM based on counts_per_rev. */
    uint8_t hall_a_level;           /*!< Live ENC_A GPIO level (0/1) for diagnostics. */
    uint8_t hall_b_level;           /*!< Live ENC_B GPIO level (0/1) for diagnostics. */
} mosaico_drive_gen_telemetry_t;

/**
 * @brief Discover, claim, and initialize a Module Drive & Generate subboard in HARVEST mode.
 *
 * Pass NULL to use @ref MOSAICO_DRIVE_GEN_DEFAULT_CONFIG.
 */
esp_err_t mosaico_drive_gen_open(const mosaico_drive_gen_config_t *config,
                                 mosaico_drive_gen_handle_t *out_handle);

/**
 * @brief Switch between HARVEST (generator) and DRIVE (motor) interlock modes.
 *
 * Switching to HARVEST immediately zeroes PWM outputs and drops DRIVE_CMD low.
 */
esp_err_t mosaico_drive_gen_set_mode(mosaico_drive_gen_handle_t handle,
                                     mosaico_drive_gen_mode_t mode);

/**
 * @brief Drive the N20 motor at signed permille duty (-1000..+1000).
 *
 * Automatically asserts DRIVE mode if not already active; 0 coasts the motor while keeping DRIVE mode.
 */
esp_err_t mosaico_drive_gen_set_drive(mosaico_drive_gen_handle_t handle,
                                      int16_t speed_permille);

/**
 * @brief Apply active low-side braking (IN1=1, IN2=1) or coasting (IN1=0, IN2=0) in DRIVE mode.
 */
esp_err_t mosaico_drive_gen_brake(mosaico_drive_gen_handle_t handle,
                                  bool active_brake);

/**
 * @brief Read supercapacitor voltage, stored energy, encoder position, and shaft RPM.
 */
esp_err_t mosaico_drive_gen_read(mosaico_drive_gen_handle_t handle,
                                 mosaico_drive_gen_telemetry_t *out_telemetry);

/** @brief Reset cumulative encoder count to zero. */
esp_err_t mosaico_drive_gen_reset_encoder(mosaico_drive_gen_handle_t handle);

/** @brief Query the slot owned by this handle. */
esp_err_t mosaico_drive_gen_get_slot(mosaico_drive_gen_handle_t handle,
                                     mosaico_module_mgr_slot_t *out_slot);

/** @brief Return hardware to safe HARVEST mode, release peripherals, and release the slot. */
esp_err_t mosaico_drive_gen_close(mosaico_drive_gen_handle_t handle);

#ifdef __cplusplus
}
#endif
