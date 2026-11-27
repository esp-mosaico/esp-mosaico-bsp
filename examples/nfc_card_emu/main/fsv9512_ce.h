/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "driver/i2c_master.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define FSV9512_CE_I2C_ADDR_MIN_EA0  0x28U
#define FSV9512_CE_I2C_ADDR_MAX_EA0  0x2FU
#define FSV9512_CE_DEFAULT_I2C_HZ    400000U
#define FSV9512_CE_MAX_FRAME_BYTES   64U

typedef struct fsv9512_ce_dev *fsv9512_ce_handle_t;

typedef struct {
    i2c_master_bus_handle_t i2c_bus;
    uint8_t i2c_addr;        /**< 7-bit I2C address (0x28..0x2F when EA=0) */
    uint32_t scl_speed_hz;   /**< I2C clock speed in Hz (0 -> 400 kHz default) */
    uint8_t gsnoff_reg;      /**< Load modulation conductance GsNOffReg (0x23), default 0xF2 */
} fsv9512_ce_config_t;

typedef struct {
    uint8_t sens_res[2];     /**< ATQA / SENS_RES (e.g. {0x04, 0x00}) */
    uint8_t uid_tail[3];     /**< NFCID1 bytes 1..3 (byte 0 is hardware-fixed to 0x08) */
    uint8_t sel_res;         /**< SAK / SEL_RES (0x20 = ISO 14443-4 Type 4A, 0x08 = M1 UID) */
} fsv9512_ce_card_params_t;

typedef struct {
    uint8_t cmd;
    uint8_t status1;
    uint8_t status2;
    uint8_t com_irq;
    uint8_t div_irq;
    uint8_t err;
    uint8_t fifo_level;
    uint8_t mif_nfc;
} fsv9512_ce_diag_t;

typedef enum {
    FSV9512_CE_EVT_NONE = 0,
    FSV9512_CE_EVT_ACTIVATED_RX,  /**< Target activated and first post-SELECT frame received */
    FSV9512_CE_EVT_UID_SELECTED,  /**< Target was selected (e.g. UID-only reader) then released */
    FSV9512_CE_EVT_RF_ERROR,      /**< External RF field lost or protocol error; restart AutoColl */
} fsv9512_ce_event_t;

esp_err_t fsv9512_ce_new(const fsv9512_ce_config_t *config, fsv9512_ce_handle_t *out_handle);
esp_err_t fsv9512_ce_del(fsv9512_ce_handle_t handle);
esp_err_t fsv9512_ce_read_version(fsv9512_ce_handle_t handle, uint8_t *out_version);

/** Write 25-byte Target identity (SENS_RES, NFCID1[1..3], SEL_RES, FeliCa/NFCID3) via Config (0x01). */
esp_err_t fsv9512_ce_set_card_params(fsv9512_ce_handle_t handle,
                                     const fsv9512_ce_card_params_t *params);

/** Enter passive AutoColl listening mode (ControlReg.Initiator=0, active RF drivers OFF). */
esp_err_t fsv9512_ce_start_listen(fsv9512_ce_handle_t handle);

/** Stop AutoColl and return chip to IDLE (paused emulation). */
esp_err_t fsv9512_ce_stop_listen(fsv9512_ce_handle_t handle);

/**
 * @brief Non-blocking poll of AutoColl listen state.
 *
 * Updates @p out_ext_rf with live external 13.56 MHz RF field presence (Status1Reg.RFOn).
 * When returning FSV9512_CE_EVT_ACTIVATED_RX, @p rx_buf / @p io_rx_len holds the first
 * frame received after ISO/IEC 14443-3A SELECT (e.g. RATS 0xE0 0x80).
 */
esp_err_t fsv9512_ce_poll_listen(fsv9512_ce_handle_t handle,
                                 fsv9512_ce_event_t *out_event,
                                 bool *out_ext_rf,
                                 uint8_t *rx_buf,
                                 size_t *io_rx_len);

/**
 * @brief Transmit a passive load-modulated response and optionally receive the next reader frame.
 *
 * If @p rx_buf is NULL, only transmits @p tx_data (e.g. for S(DESELECT) response).
 * Returns ESP_ERR_INVALID_STATE when external RF field drops or target is deactivated,
 * and ESP_ERR_TIMEOUT if no next frame arrives within @p rx_timeout_ms.
 */
esp_err_t fsv9512_ce_target_transceive(fsv9512_ce_handle_t handle,
                                       const uint8_t *tx_data,
                                       size_t tx_len,
                                       uint8_t *rx_buf,
                                       size_t *io_rx_len,
                                       uint32_t rx_timeout_ms);

/** Get last captured register snapshot (from error, UID_SELECTED, or target_transceive). */
void fsv9512_ce_get_last_diag(fsv9512_ce_handle_t handle, fsv9512_ce_diag_t *out_diag);

/** Read current key RF/Card-Emulation configuration registers into a printable string. */
esp_err_t fsv9512_ce_dump_rf_regs(fsv9512_ce_handle_t handle, char *out_buf, size_t out_size);

#ifdef __cplusplus
}
#endif
