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

#define NFC_I2C_ADDR_MIN_EA0      0x28U
#define NFC_I2C_ADDR_MAX_EA0      0x2FU
#define NFC_MAX_UID_LEN           10U
#define NFC_TYPE2_FIRST_USER_PAGE 4U

typedef struct nfc_dev *nfc_dev_handle_t;

typedef struct {
    i2c_master_bus_handle_t i2c_bus;
    uint8_t i2c_addr;
    uint32_t scl_speed_hz;
} nfc_dev_config_t;

typedef enum {
    NFC_PROTO_NONE = 0,
    NFC_PROTO_TYPE_A,
    NFC_PROTO_TYPE_B,
    NFC_PROTO_FELICA,
} nfc_proto_t;

typedef struct {
    nfc_proto_t proto;
    uint8_t uid[NFC_MAX_UID_LEN]; /**< Type A: 4/7/10B UID; Type B: 4B PUPI; FeliCa: 8B IDm */
    uint8_t uid_len;
    /* ISO/IEC 14443-3A */
    uint8_t atqa[2];
    uint8_t sak;
    /* ISO/IEC 14443-3B */
    uint8_t app_data[4];
    uint8_t proto_info[3];
    /* FeliCa 212 kbps */
    uint8_t pmm[8];
    uint8_t sys_code[2];
} nfc_card_info_t;

typedef struct {
    uint8_t magic;
    uint8_t version;
    uint8_t mlen;
    uint8_t access;
    uint16_t user_bytes;
    bool ndef_formatted;
    bool writable;
} nfc_type2_cc_t;

/** Return the active transceiver name selected in menuconfig ("FSV9512" or "WS1850S"). */
const char *nfc_driver_chip_name(void);

esp_err_t nfc_driver_new(const nfc_dev_config_t *config, nfc_dev_handle_t *out_handle);
esp_err_t nfc_driver_del(nfc_dev_handle_t handle);
esp_err_t nfc_driver_read_version(nfc_dev_handle_t handle, uint8_t *out_version);
esp_err_t nfc_driver_rf_reset(nfc_dev_handle_t handle);
esp_err_t nfc_driver_prepare_irq_sleep(nfc_dev_handle_t handle);
esp_err_t nfc_driver_measure_signal(nfc_dev_handle_t handle, nfc_proto_t proto, uint8_t *out_strength);
bool nfc_driver_type_b_supported(nfc_dev_handle_t handle);
bool nfc_driver_felica_supported(nfc_dev_handle_t handle);

esp_err_t nfc_driver_poll_type_a(nfc_dev_handle_t handle, nfc_card_info_t *card, bool use_wupa);
esp_err_t nfc_driver_halt_a(nfc_dev_handle_t handle);

esp_err_t nfc_driver_poll_type_b(nfc_dev_handle_t handle, nfc_card_info_t *card, bool use_wupb);
esp_err_t nfc_driver_halt_b(nfc_dev_handle_t handle, const uint8_t pupi[4]);

esp_err_t nfc_driver_poll_felica(nfc_dev_handle_t handle, nfc_card_info_t *card);

esp_err_t nfc_driver_read_type2_pages(nfc_dev_handle_t handle, uint8_t start_page, uint8_t out_data[16]);
esp_err_t nfc_driver_read_type2_cc(nfc_dev_handle_t handle, nfc_type2_cc_t *out_cc);
esp_err_t nfc_driver_write_type2_page(nfc_dev_handle_t handle, uint8_t page, const uint8_t data[4]);

esp_err_t nfc_driver_mifare_auth(nfc_dev_handle_t handle,
                                 bool use_key_b,
                                 uint8_t block_addr,
                                 const uint8_t key[6],
                                 const uint8_t uid_last4[4]);
esp_err_t nfc_driver_mifare_read_block(nfc_dev_handle_t handle, uint8_t block_addr, uint8_t out_data[16]);
esp_err_t nfc_driver_mifare_stop_crypto(nfc_dev_handle_t handle);

esp_err_t nfc_driver_rats_type_a(nfc_dev_handle_t handle, uint8_t *out_ats, size_t *io_len);
esp_err_t nfc_driver_deselect_type_a(nfc_dev_handle_t handle);

const char *nfc_driver_card_type_name(uint8_t sak);
const char *nfc_driver_card_short_badge(const nfc_card_info_t *card);

#ifdef __cplusplus
}
#endif
