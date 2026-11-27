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
#define FSV9512_I2C_ADDR_DEFAULT      0x28U
#define FSV9512_I2C_ADDR_MIN_EA0      0x28U
#define FSV9512_I2C_ADDR_MAX_EA0      0x2FU
#define FSV9512_DEFAULT_I2C_HZ        100000U
#define FSV9512_MAX_UID_LEN           10U
#define FSV9512_TYPE2_FIRST_USER_PAGE 4U
#define FSV9512_VERSION_V2_0          0x82U

typedef struct fsv9512_dev *fsv9512_handle_t;

typedef struct {
    i2c_master_bus_handle_t i2c_bus;
    uint8_t i2c_addr;       /**< 7-bit I2C address (0x28..0x2F when EA=0) */
    uint32_t scl_speed_hz;  /**< I2C clock speed in Hz (0 -> 100 kHz default; supports up to 400 kHz Fast mode) */
} fsv9512_config_t;

typedef enum {
    FSV9512_PROTO_NONE = 0,
    FSV9512_PROTO_TYPE_A,
    FSV9512_PROTO_TYPE_B,
    FSV9512_PROTO_FELICA,
} fsv9512_proto_t;

typedef struct {
    fsv9512_proto_t proto;
    uint8_t uid[FSV9512_MAX_UID_LEN]; /**< Type A: 4/7/10B UID; Type B: 4B PUPI; FeliCa: 8B IDm */
    uint8_t uid_len;
    /* ISO/IEC 14443-3A fields */
    uint8_t atqa[2];
    uint8_t sak;
    /* ISO/IEC 14443-3B ATQB fields */
    uint8_t app_data[4];
    uint8_t proto_info[3];
    /* FeliCa SENSF_RES fields */
    uint8_t pmm[8];
    uint8_t sys_code[2];
} fsv9512_card_info_t;

typedef struct {
    uint8_t magic;          /**< Expected 0xE1 for NFC Forum Type 2 NDEF */
    uint8_t version;        /**< Mapping version (e.g. 0x10 = v1.0) */
    uint8_t mlen;           /**< Raw MLEN byte (user capacity = mlen * 8 bytes) */
    uint8_t access;         /**< High nibble read access, low nibble write access */
    uint16_t user_bytes;    /**< Total Type 2 NDEF user data area in bytes */
    bool ndef_formatted;    /**< true when magic == 0xE1 and mlen > 0 */
    bool writable;          /**< true when low nibble of access == 0x0 */
} fsv9512_type2_cc_t;

esp_err_t fsv9512_new(const fsv9512_config_t *config, fsv9512_handle_t *out_handle);
esp_err_t fsv9512_del(fsv9512_handle_t handle);
esp_err_t fsv9512_read_version(fsv9512_handle_t handle, uint8_t *out_version);
esp_err_t fsv9512_set_antenna(fsv9512_handle_t handle, bool enable);
esp_err_t fsv9512_rf_reset(fsv9512_handle_t handle);
esp_err_t fsv9512_prepare_irq_sleep(fsv9512_handle_t handle);
esp_err_t fsv9512_measure_signal(fsv9512_handle_t handle, fsv9512_proto_t proto, uint8_t *out_strength);
bool fsv9512_type_b_supported(fsv9512_handle_t handle);

/* ISO/IEC 14443 Type A */
esp_err_t fsv9512_poll_type_a(fsv9512_handle_t handle,
                              fsv9512_card_info_t *card,
                              bool use_wupa);
esp_err_t fsv9512_halt_a(fsv9512_handle_t handle);

/* ISO/IEC 14443 Type B */
esp_err_t fsv9512_poll_type_b(fsv9512_handle_t handle,
                              fsv9512_card_info_t *card,
                              bool use_wupb);
esp_err_t fsv9512_halt_b(fsv9512_handle_t handle, const uint8_t pupi[4]);

/* FeliCa 212 kbps (JIS X 6319-4) */
esp_err_t fsv9512_poll_felica(fsv9512_handle_t handle,
                              fsv9512_card_info_t *card);

/* NFC Forum Type 2 (NTAG21x / MIFARE Ultralight) */
esp_err_t fsv9512_read_type2_pages(fsv9512_handle_t handle,
                                   uint8_t start_page,
                                   uint8_t out_data[16]);
esp_err_t fsv9512_read_type2_cc(fsv9512_handle_t handle,
                                fsv9512_type2_cc_t *out_cc);
esp_err_t fsv9512_write_type2_page(fsv9512_handle_t handle,
                                   uint8_t page,
                                   const uint8_t data[4]);

/* MIFARE Classic (Crypto1 hardware MFAUTHENT + 16-byte block read) */
esp_err_t fsv9512_mifare_auth(fsv9512_handle_t handle,
                              bool use_key_b,
                              uint8_t block_addr,
                              const uint8_t key[6],
                              const uint8_t uid_last4[4]);
esp_err_t fsv9512_mifare_read_block(fsv9512_handle_t handle,
                                    uint8_t block_addr,
                                    uint8_t out_data[16]);
esp_err_t fsv9512_mifare_stop_crypto(fsv9512_handle_t handle);

/* ISO/IEC 14443-4 (Type 4A RATS / DESELECT) */
esp_err_t fsv9512_rats_type_a(fsv9512_handle_t handle,
                              uint8_t *out_ats,
                              size_t *io_len);
esp_err_t fsv9512_deselect_type_a(fsv9512_handle_t handle);

/* Card Emulation helper (Config command 0x01: stores 25-byte SENS_RES/NFCID1/SEL_RES/FeliCa/NFCID3) */
esp_err_t fsv9512_config_target(fsv9512_handle_t handle, const uint8_t config_25b[25]);

/* Card classification helpers */
const char *fsv9512_card_type_name(uint8_t sak);
const char *fsv9512_card_short_badge(const fsv9512_card_info_t *card);

#ifdef __cplusplus
}
#endif
