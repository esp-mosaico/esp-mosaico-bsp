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

#define MOSAICO_IR_ENV_AHT30_I2C_ADDR   0x38U
#define MOSAICO_IR_ENV_MAX_RAW_PULSES   512U /*!< Up to 256 mark/space pairs for AC & TV 38 kHz remotes. */

#define MOSAICO_IR_ENV_DEFAULT_CONFIG() { \
    .slot = MOSAICO_MODULE_MGR_SLOT_AUTO, \
    .discovery_timeout_ms = 1500,         \
    .i2c_freq_hz = 400000,                \
    .adc_oversample = 8,                  \
    .enable_ir_rx = true,                 \
    .allow_rx_during_tx = false,          \
    .rx_queue_depth = 8,                  \
    .allow_invalid_descriptor = false,    \
}

typedef struct mosaico_ir_env_t *mosaico_ir_env_handle_t;

/** @brief IR & Environmental Sensing module configuration. */
typedef struct {
    mosaico_module_mgr_slot_t slot; /*!< Target slot or MOSAICO_MODULE_MGR_SLOT_AUTO. */
    uint32_t discovery_timeout_ms;  /*!< Claim wait timeout in milliseconds. */
    uint32_t i2c_freq_hz;           /*!< AHT30 I2C clock frequency in Hz. */
    uint8_t adc_oversample;         /*!< Ambient light ADC oversampling count (1..64). */
    bool enable_ir_rx;              /*!< Enable background 38 kHz receiver ISR on IR_RX. */
    bool allow_rx_during_tx;        /*!< Keep IR_RX active while IR_TX transmits (self-receive mode). */
    uint8_t rx_queue_depth;         /*!< Buffered NEC frames held in RX queue (1..32). */
    bool allow_invalid_descriptor;  /*!< Allow claiming an explicit slot with an unprogrammed EEPROM. */
} mosaico_ir_env_config_t;

/** @brief Environmental sensor measurement snapshot. */
typedef struct {
    mosaico_module_mgr_slot_t slot; /*!< Claimed module slot. */
    float temperature_c;            /*!< Ambient temperature in degrees Celsius (-40..+85). */
    float humidity_rh;              /*!< Relative humidity in percent (0..100%). */
    int light_mv;                   /*!< ALS-PT243 emitter voltage across 22 kOhm in millivolts. */
    float light_lux_approx;         /*!< Approximate illuminance in lux derived from photocurrent. */
    uint8_t light_percent;          /*!< Relative ambient light level (0..100%). */
} mosaico_ir_env_data_t;

/** @brief Decoded NEC infrared frame. */
typedef struct {
    uint16_t address; /*!< 8-bit standard address (low byte) or 16-bit extended NEC address. */
    uint8_t command;  /*!< 8-bit NEC command byte. */
    bool extended;    /*!< True if address did not carry an inverted high byte. */
    bool is_repeat;   /*!< True if this event is a 9 ms + 2.25 ms NEC repeat pulse. */
} mosaico_ir_env_nec_frame_t;

/**
 * @brief Serializable learned 38 kHz infrared frame (supports both NEC and arbitrary raw remotes).
 *
 * Plain-old-data layout suitable for direct storage in NVS blobs or files.
 */
typedef struct {
    bool valid;                                        /*!< True when this structure contains a valid code. */
    bool has_nec;                                      /*!< True when decoded NEC fields in @c nec are valid. */
    mosaico_ir_env_nec_frame_t nec;                    /*!< Decoded NEC address/command when @c has_nec is true. */
    uint16_t pulse_count;                              /*!< Odd count of alternating Mark, Space, ..., Mark durations. */
    uint16_t pulses_us[MOSAICO_IR_ENV_MAX_RAW_PULSES]; /*!< Pulse durations in microseconds starting with a Mark. */
} mosaico_ir_env_learned_code_t;

/** @brief Diagnostic report from an optical TX -> RX self-loopback test. */
typedef struct {
    uint16_t tx_address;                 /*!< Transmitted NEC address (when testing NEC). */
    uint8_t tx_command;                  /*!< Transmitted NEC command (when testing NEC). */
    bool tx_extended;                    /*!< True if extended 16-bit NEC frame was transmitted. */
    bool rx_received;                    /*!< True if optical carrier edges/frames were detected on IR_RX. */
    bool rx_matched;                     /*!< True if decoded RX payload matched the transmitted frame. */
    mosaico_ir_env_nec_frame_t rx_frame; /*!< Decoded NEC frame captured during loopback (when available). */
    uint16_t tx_pulses;                  /*!< Number of raw pulses transmitted. */
    uint16_t rx_pulses;                  /*!< Number of raw pulses captured on IR_RX during loopback. */
    uint32_t latency_us;                 /*!< End-to-end TX start to RX completion latency in microseconds. */
} mosaico_ir_env_loopback_result_t;

/**
 * @brief Discover, claim, and initialize a Module IR & Environmental Sensing subboard.
 *
 * Pass NULL to use @ref MOSAICO_IR_ENV_DEFAULT_CONFIG.
 */
esp_err_t mosaico_ir_env_open(const mosaico_ir_env_config_t *config,
                              mosaico_ir_env_handle_t *out_handle);

/**
 * @brief Trigger an AHT30 measurement (~85 ms) and sample ambient light.
 */
esp_err_t mosaico_ir_env_read_sensors(mosaico_ir_env_handle_t handle,
                                      mosaico_ir_env_data_t *out_data);

/**
 * @brief Sample only the ALS-PT243 ambient light channel without waiting on AHT30.
 */
esp_err_t mosaico_ir_env_read_light(mosaico_ir_env_handle_t handle,
                                    int *out_mv,
                                    uint8_t *out_percent);

/**
 * @brief Enable or disable keeping IR_RX active during IR_TX transmissions.
 */
esp_err_t mosaico_ir_env_set_rx_during_tx(mosaico_ir_env_handle_t handle,
                                          bool enable);

/**
 * @brief Transmit a standard 8-bit address/command NEC frame at 38 kHz.
 */
esp_err_t mosaico_ir_env_send_nec(mosaico_ir_env_handle_t handle,
                                  uint8_t address,
                                  uint8_t command);

/**
 * @brief Transmit an extended 16-bit address + 8-bit command NEC frame at 38 kHz.
 */
esp_err_t mosaico_ir_env_send_nec_ext(mosaico_ir_env_handle_t handle,
                                      uint16_t address,
                                      uint8_t command);

/**
 * @brief Pop one decoded NEC frame from the receiver queue.
 *
 * Pass timeout_ms = 0 for non-blocking polling; returns ESP_ERR_TIMEOUT when empty.
 */
esp_err_t mosaico_ir_env_receive_nec(mosaico_ir_env_handle_t handle,
                                     mosaico_ir_env_nec_frame_t *out_frame,
                                     uint32_t timeout_ms);

/** @brief Flush any unread frames from the IR receiver queue. */
esp_err_t mosaico_ir_env_clear_rx_queue(mosaico_ir_env_handle_t handle);

/**
 * @brief Arm non-blocking infrared learning to capture the next incoming 38 kHz remote frame.
 */
esp_err_t mosaico_ir_env_learn_start(mosaico_ir_env_handle_t handle);

/**
 * @brief Cancel an active non-blocking infrared learning session.
 */
esp_err_t mosaico_ir_env_learn_cancel(mosaico_ir_env_handle_t handle);

/**
 * @brief Poll whether a complete infrared frame has been learned.
 *
 * Returns ESP_OK when a frame has been captured and finalized, ESP_ERR_TIMEOUT while still waiting,
 * or ESP_ERR_INVALID_STATE if @ref mosaico_ir_env_learn_start has not been called.
 */
esp_err_t mosaico_ir_env_learn_poll(mosaico_ir_env_handle_t handle,
                                    mosaico_ir_env_learned_code_t *out_code);

/**
 * @brief Blocking helper to capture one learned infrared frame within @p timeout_ms.
 */
esp_err_t mosaico_ir_env_learn_wait(mosaico_ir_env_handle_t handle,
                                    uint32_t timeout_ms,
                                    mosaico_ir_env_learned_code_t *out_code);

/**
 * @brief Replay a previously learned (or synthesized) infrared code at 38 kHz.
 */
esp_err_t mosaico_ir_env_send_learned(mosaico_ir_env_handle_t handle,
                                      const mosaico_ir_env_learned_code_t *code);

/**
 * @brief Run an optical self-loopback test (8x 940 nm IR LEDs -> onboard XL-IRM0038Q receiver).
 *
 * Temporarily enables simultaneous RX during TX, transmits the specified NEC frame, and verifies
 * that the onboard receiver decodes the exact same address, command, and frame format.
 *
 * Pass timeout_ms = 0 to use the default 200 ms optical window.
 * Returns ESP_OK on exact match, ESP_ERR_TIMEOUT if no frame was received, or
 * ESP_ERR_INVALID_RESPONSE if the received frame differed from what was transmitted.
 */
esp_err_t mosaico_ir_env_loopback_test(mosaico_ir_env_handle_t handle,
                                       uint16_t address,
                                       uint8_t command,
                                       bool extended,
                                       uint32_t timeout_ms,
                                       mosaico_ir_env_loopback_result_t *out_result);

/**
 * @brief Run an optical self-loopback test using a learned IR code (NEC or raw pulse sequence).
 */
esp_err_t mosaico_ir_env_loopback_learned(mosaico_ir_env_handle_t handle,
                                          const mosaico_ir_env_learned_code_t *code,
                                          uint32_t timeout_ms,
                                          mosaico_ir_env_loopback_result_t *out_result);

/** @brief Query the slot owned by this handle. */
esp_err_t mosaico_ir_env_get_slot(mosaico_ir_env_handle_t handle,
                                  mosaico_module_mgr_slot_t *out_slot);

/**
 * @brief Release resources and return the slot to discovery.
 * Stop starting operations and join client tasks before closing the handle.
 * An outstanding sensor read, receive or blocking learn returns ESP_ERR_INVALID_STATE
 * from close. Cancel learning or wait for the receive to finish, then retry.
 */
esp_err_t mosaico_ir_env_close(mosaico_ir_env_handle_t handle);

#ifdef __cplusplus
}
#endif
