/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/uart.h"
#include "esp_err.h"
#include "mosaico_module_mgr.h"
#include "servo_ff.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MOSAICO_MOTION_CTRL_MOTOR_COUNT  2U
#define MOSAICO_MOTION_CTRL_SERVO_COUNT  4U
#define MOSAICO_MOTION_CTRL_SERVO_ALL    0x0FU

#define MOSAICO_MOTION_CTRL_DEFAULT_CONFIG() { \
    .slot = MOSAICO_MODULE_MGR_SLOT_AUTO,      \
    .discovery_timeout_ms = 1500,              \
    .mcpwm_group_id = 0,                       \
    .motor_pwm_freq_hz = 20000,                \
    .servo_enable_mask = 0x03,                 \
    .servo_min_pulse_us = 500,                 \
    .servo_max_pulse_us = 2500,                \
    .servo_max_angle_deg = 180.0f,             \
    .servo_ledc_timer = LEDC_TIMER_2,          \
    .servo_ledc_channel_base = LEDC_CHANNEL_2, \
    .allow_invalid_descriptor = false,         \
    .servo_ports = {{MOSAICO_MOTION_SERVO_DEFAULT, UART_NUM_0, 0, false}}, \
}

typedef struct mosaico_motion_ctrl_t *mosaico_motion_ctrl_handle_t;

/** @brief DC motor index. */
typedef enum {
    MOSAICO_MOTION_MOTOR_A = 0, /*!< CN2 (MA+ / MA-) */
    MOSAICO_MOTION_MOTOR_B = 1, /*!< CN1 (MB+ / MB-) */
} mosaico_motion_motor_t;

/** @brief A header has exactly one mode for the lifetime of the board handle. */
typedef enum {
    MOSAICO_MOTION_SERVO_DEFAULT = 0, /*!< Inherit the PWM bit in servo_enable_mask. */
    MOSAICO_MOTION_SERVO_DISABLED,    /*!< Leave the header free for the application. */
    MOSAICO_MOTION_SERVO_PWM,         /*!< 50 Hz LEDC output. */
    MOSAICO_MOTION_SERVO_UART,        /*!< Single-wire half-duplex UART, 8N1. */
} mosaico_motion_servo_mode_t;

/** @brief Per-header registration. UART fields apply only in UART mode. */
typedef struct {
    mosaico_motion_servo_mode_t mode;
    uart_port_t uart; /*!< Dedicated, available high-performance UART. */
    int baud_rate;    /*!< Bits per second, e.g. 1000000. */
    bool drive_tx;    /*!< Drive TX during a request. False keeps the line open drain. */
} mosaico_motion_servo_port_config_t;

/** @brief Motion Control module configuration. */
typedef struct {
    mosaico_module_mgr_slot_t slot;        /*!< Target slot or MOSAICO_MODULE_MGR_SLOT_AUTO. */
    uint32_t discovery_timeout_ms;         /*!< Claim wait timeout in milliseconds. */
    int mcpwm_group_id;                    /*!< MCPWM group ID used for the two DC motors. */
    uint32_t motor_pwm_freq_hz;            /*!< H-bridge PWM frequency in Hz (typically 15000..25000). */
    uint8_t servo_enable_mask;             /*!< PWM defaults for ports without an explicit mode (bits 0..3). */
    uint16_t servo_min_pulse_us;           /*!< Pulse width for 0 degrees in microseconds (e.g. 500). */
    uint16_t servo_max_pulse_us;           /*!< Pulse width for max angle in microseconds (e.g. 2500). */
    float servo_max_angle_deg;             /*!< Full-scale servo angle in degrees (e.g. 180.0f). */
    ledc_timer_t servo_ledc_timer;         /*!< LEDC timer for 50 Hz servo outputs. */
    ledc_channel_t servo_ledc_channel_base;/*!< Base LEDC channel (uses up to 4 consecutive channels). */
    bool allow_invalid_descriptor;         /*!< Allow claiming an explicit slot with an unprogrammed EEPROM. */
    /** Index 0..3 = SERVO1..SERVO4. Each explicit mode overrides the corresponding mask bit. */
    mosaico_motion_servo_port_config_t servo_ports[MOSAICO_MOTION_CTRL_SERVO_COUNT];
} mosaico_motion_ctrl_config_t;

/**
 * @brief Discover, claim, and initialize a Module Motion Control subboard.
 *
 * Pass NULL to use @ref MOSAICO_MOTION_CTRL_DEFAULT_CONFIG.
 * Registers all four headers at open. UART ports must use distinct controllers.
 * Opening a UART port sends no commands to the servo.
 */
esp_err_t mosaico_motion_ctrl_open(const mosaico_motion_ctrl_config_t *config,
                                   mosaico_motion_ctrl_handle_t *out_handle);

/**
 * @brief Set signed DC motor speed in permille (-1000..+1000); 0 coasts the bridge.
 */
esp_err_t mosaico_motion_ctrl_motor_set_speed(mosaico_motion_ctrl_handle_t handle,
                                              mosaico_motion_motor_t motor,
                                              int16_t speed_permille);

/**
 * @brief Actively brake (slow-decay short) or coast a DC motor bridge.
 */
esp_err_t mosaico_motion_ctrl_motor_brake(mosaico_motion_ctrl_handle_t handle,
                                          mosaico_motion_motor_t motor,
                                          bool active_brake);

/**
 * @brief Coast both DC motors immediately.
 */
esp_err_t mosaico_motion_ctrl_motor_stop_all(mosaico_motion_ctrl_handle_t handle);

/**
 * @brief Set raw servo pulse width in microseconds (500..2500 us; 0 disables pulses).
 */
esp_err_t mosaico_motion_ctrl_servo_set_pulse_us(mosaico_motion_ctrl_handle_t handle,
                                                 uint8_t servo_index,
                                                 uint16_t pulse_us);

/**
 * @brief Set servo angle in degrees (0..servo_max_angle_deg).
 */
esp_err_t mosaico_motion_ctrl_servo_set_angle(mosaico_motion_ctrl_handle_t handle,
                                              uint8_t servo_index,
                                              float angle_deg);

/**
 * @brief Query the effective mode, with DEFAULT resolved to PWM or DISABLED.
 */
esp_err_t mosaico_motion_ctrl_get_servo_mode(mosaico_motion_ctrl_handle_t handle,
                                            uint8_t servo_index, mosaico_motion_servo_mode_t *out_mode);

/**
 * @brief Borrow the bus of a registered UART header (0 = SERVO1).
 *
 * One task at a time per bus. Finish all transactions before closing the board.
 * Never free the bus or change its transport. The board owns the UART and GPIO.
 * Returns ESP_ERR_INVALID_STATE for PWM and disabled headers.
 */
esp_err_t mosaico_motion_ctrl_get_servo_bus(mosaico_motion_ctrl_handle_t handle,
                                           uint8_t servo_index, servo_ff_t **out_bus);

/**
 * @brief Resolve a disabled servo header for an application-owned peripheral.
 *
 * servo_index is zero-based (0 = SERVO1). The handle owns the whole slot.
 * The application owns any alternate peripheral attached to this GPIO, must
 * serialize access to it and must detach it before closing the handle.
 * This query does not reserve a peripheral or change the pin configuration.
 *
 * @return ESP_ERR_INVALID_STATE for UART or PWM, even with duty set to zero.
 *         ESP_ERR_INVALID_ARG for a null argument or out-of-range index.
 *         On failure, out_gpio is unchanged.
 */
esp_err_t mosaico_motion_ctrl_get_servo_gpio(mosaico_motion_ctrl_handle_t handle,
                                            uint8_t servo_index, gpio_num_t *out_gpio);

/** @brief Query the slot owned by this handle. */
esp_err_t mosaico_motion_ctrl_get_slot(mosaico_motion_ctrl_handle_t handle,
                                       mosaico_module_mgr_slot_t *out_slot);

/**
 * @brief Stop the DC motors and PWM, detach UART ports and release the slot.
 * Release serial servo torque in the application before closing. No packets
 * are transmitted by close. On cleanup failure retain the handle and retry close.
 */
esp_err_t mosaico_motion_ctrl_close(mosaico_motion_ctrl_handle_t handle);

#ifdef __cplusplus
}
#endif
