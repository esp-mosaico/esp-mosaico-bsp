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

/** Default 7-bit I2C address when I2C=1, EA=0, and ADR_0..ADR_2=0 (0b0101000). */
#define WS1850S_I2C_ADDR_DEFAULT      0x28U
#define WS1850S_I2C_ADDR_MIN_EA0      0x28U
#define WS1850S_I2C_ADDR_MAX_EA0      0x2FU
#define WS1850S_DEFAULT_I2C_HZ        100000U
#define WS1850S_MAX_UID_LEN           10U
#define WS1850S_TYPE2_FIRST_USER_PAGE 4U

typedef struct ws1850s_dev *ws1850s_handle_t;

typedef struct {
    i2c_master_bus_handle_t i2c_bus;
    uint8_t i2c_addr;       /**< 7-bit I2C address (0x28..0x2F when EA=0) */
    uint32_t scl_speed_hz;  /**< I2C clock speed in Hz (0 -> 100 kHz default) */
} ws1850s_config_t;

typedef enum {
    WS1850S_PROTO_NONE = 0,
    WS1850S_PROTO_TYPE_A,
    WS1850S_PROTO_TYPE_B,
} ws1850s_proto_t;

typedef struct {
    ws1850s_proto_t proto;
    uint8_t uid[WS1850S_MAX_UID_LEN]; /**< Type A: 4/7/10-byte UID; Type B: 4-byte PUPI */
    uint8_t uid_len;                  /**< Valid bytes in uid[] */
    /* ISO/IEC 14443-3A fields */
    uint8_t atqa[2];
    uint8_t sak;
    /* ISO/IEC 14443-3B ATQB fields */
    uint8_t app_data[4];
    uint8_t proto_info[3];
} ws1850s_card_info_t;

typedef struct {
    uint8_t magic;          /**< Expected 0xE1 for NFC Forum Type 2 NDEF */
    uint8_t version;        /**< Mapping version (e.g. 0x10 = v1.0) */
    uint8_t mlen;           /**< Raw MLEN byte (user capacity = mlen * 8 bytes) */
    uint8_t access;         /**< High nibble read access, low nibble write access */
    uint16_t user_bytes;    /**< Total Type 2 NDEF user data area in bytes */
    bool ndef_formatted;    /**< true when magic == 0xE1 and mlen > 0 */
    bool writable;          /**< true when low nibble of access == 0x0 */
} ws1850s_type2_cc_t;

esp_err_t ws1850s_new(const ws1850s_config_t *config, ws1850s_handle_t *out_handle);
esp_err_t ws1850s_del(ws1850s_handle_t handle);
esp_err_t ws1850s_read_version(ws1850s_handle_t handle, uint8_t *out_version);
esp_err_t ws1850s_set_antenna(ws1850s_handle_t handle, bool enable);
esp_err_t ws1850s_rf_reset(ws1850s_handle_t handle);
esp_err_t ws1850s_prepare_irq_sleep(ws1850s_handle_t handle);
esp_err_t ws1850s_measure_signal(ws1850s_handle_t handle, ws1850s_proto_t proto, uint8_t *out_strength);
bool ws1850s_type_b_supported(ws1850s_handle_t handle);

/* ISO/IEC 14443 Type A */
esp_err_t ws1850s_poll_type_a(ws1850s_handle_t handle,
                              ws1850s_card_info_t *card,
                              bool use_wupa);
esp_err_t ws1850s_halt_a(ws1850s_handle_t handle);

/* ISO/IEC 14443 Type B */
esp_err_t ws1850s_poll_type_b(ws1850s_handle_t handle,
                              ws1850s_card_info_t *card,
                              bool use_wupb);
esp_err_t ws1850s_halt_b(ws1850s_handle_t handle, const uint8_t pupi[4]);

/* NFC Forum Type 2 (NTAG21x / MIFARE Ultralight) */
esp_err_t ws1850s_read_type2_pages(ws1850s_handle_t handle,
                                   uint8_t start_page,
                                   uint8_t out_data[16]);
esp_err_t ws1850s_read_type2_cc(ws1850s_handle_t handle,
                                ws1850s_type2_cc_t *out_cc);
esp_err_t ws1850s_write_type2_page(ws1850s_handle_t handle,
                                   uint8_t page,
                                   const uint8_t data[4]);

/* MIFARE Classic (Crypto1 hardware MFAUTHENT + 16-byte block read) */
esp_err_t ws1850s_mifare_auth(ws1850s_handle_t handle,
                              bool use_key_b,
                              uint8_t block_addr,
                              const uint8_t key[6],
                              const uint8_t uid_last4[4]);
esp_err_t ws1850s_mifare_read_block(ws1850s_handle_t handle,
                                    uint8_t block_addr,
                                    uint8_t out_data[16]);
esp_err_t ws1850s_mifare_stop_crypto(ws1850s_handle_t handle);

/* ISO/IEC 14443-4 (Type 4A RATS / DESELECT) */
esp_err_t ws1850s_rats_type_a(ws1850s_handle_t handle,
                              uint8_t *out_ats,
                              size_t *io_len);
esp_err_t ws1850s_deselect_type_a(ws1850s_handle_t handle);

/* Card classification helpers */
const char *ws1850s_card_type_name(uint8_t sak);
const char *ws1850s_card_short_badge(const ws1850s_card_info_t *card);

#ifdef __cplusplus
}
#endif
