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

#define MOSAICO_DUAL_NFC_DEFAULT_I2C_ADDR  0x28U
#define MOSAICO_DUAL_NFC_NDEF_TEXT         0xFFU
#define MOSAICO_DUAL_NFC_MAX_UID_LEN       10U
#define MOSAICO_DUAL_NFC_T2T_MEM_PAGES     40U
#define MOSAICO_DUAL_NFC_T2T_PAGE_SIZE     4U

#define MOSAICO_DUAL_NFC_DEFAULT_CONFIG() {             \
    .slot = MOSAICO_MODULE_MGR_SLOT_AUTO,               \
    .discovery_timeout_ms = 1500,                       \
    .i2c_addr = 0,                                      \
    .i2c_freq_hz = 400000,                              \
    .enable_led = true,                                 \
    .led_brightness = 48,                               \
    .allow_invalid_descriptor = false,                  \
}

typedef struct mosaico_dual_nfc_t *mosaico_dual_nfc_handle_t;

/** @brief Active operating mode of the FSV9512 transceiver. */
typedef enum {
    MOSAICO_DUAL_NFC_MODE_IDLE = 0,       /*!< RF field off, transceiver idle. */
    MOSAICO_DUAL_NFC_MODE_READER,         /*!< ISO14443A 106 kbps Initiator (Reader/Writer). */
    MOSAICO_DUAL_NFC_MODE_CARD_EMULATION, /*!< ISO14443A Passive Target (AutoColl Card Emulation). */
} mosaico_dual_nfc_mode_t;

/** @brief Dual-Mode NFC module configuration. */
typedef struct {
    mosaico_module_mgr_slot_t slot; /*!< Target slot or MOSAICO_MODULE_MGR_SLOT_AUTO. */
    uint32_t discovery_timeout_ms;  /*!< Claim wait timeout in milliseconds. */
    uint8_t i2c_addr;               /*!< Explicit 7-bit FSV9512 address, or 0 to auto-probe 0x28..0x2F. */
    uint32_t i2c_freq_hz;           /*!< I2C clock frequency in Hz (up to 400 kHz in Fast Mode). */
    bool enable_led;                /*!< Enable onboard WS2812B status LED on pin 8. */
    uint8_t led_brightness;         /*!< Status LED brightness scale (0..255). */
    bool allow_invalid_descriptor;  /*!< Allow claiming an explicit slot with an unprogrammed EEPROM. */
} mosaico_dual_nfc_config_t;

/** @brief Discovered ISO/IEC 14443A tag summary. */
typedef struct {
    uint8_t uid[MOSAICO_DUAL_NFC_MAX_UID_LEN]; /*!< Tag UID bytes (4, 7 or 10 bytes). */
    uint8_t uid_len;                           /*!< Valid length of uid. */
    uint16_t atqa;                             /*!< Answer To Request Type A. */
    uint8_t sak;                               /*!< Final Select Acknowledge byte. */
} mosaico_dual_nfc_tag_t;

/** @brief Card emulation identity parameters (4-byte random-ID PICC, first byte fixed to 0x08 by hardware). */
typedef struct {
    uint8_t uid_tail[3]; /*!< Bytes 1..3 of the emulated 4-byte UID ([0] is fixed to 0x08 by PN512/FSV9512). */
    uint16_t atqa;       /*!< SENS_RES (e.g. 0x0004 for a single-size UID). */
    uint8_t sak;         /*!< SEL_RES (e.g. 0x00 for Type 2 Tag / NTAG, 0x20 for ISO14443-4). */
} mosaico_dual_nfc_card_config_t;

/**
 * @brief Discover, claim, and initialize a Module Dual-Mode NFC subboard.
 *
 * Pass NULL to use @ref MOSAICO_DUAL_NFC_DEFAULT_CONFIG. Starts in READER mode.
 * Both slots share the subboard I2C bus without per-slot address isolation, so
 * only one Dual-Mode NFC module is supported by default. When auto-probing
 * (`i2c_addr == 0`), rejecting a second NFC module detected by `mosaico_module_mgr`
 * is a best-effort diagnostic only; with an explicit `i2c_addr`, the caller must
 * ensure that address matches the module in the claimed slot.
 */
esp_err_t mosaico_dual_nfc_open(const mosaico_dual_nfc_config_t *config,
                                mosaico_dual_nfc_handle_t *out_handle);

/** @brief Read the FSV9512 silicon VersionReg (0x37), e.g. 0x82 for v2.0. */
esp_err_t mosaico_dual_nfc_get_chip_version(mosaico_dual_nfc_handle_t handle,
                                            uint8_t *out_version);

/** @brief Configure the transceiver for ISO14443A 106 kbps Reader/Writer mode and enable RF field. */
esp_err_t mosaico_dual_nfc_start_reader(mosaico_dual_nfc_handle_t handle);

/**
 * @brief Poll once for an ISO14443A tag in the RF field (WUPA + CL1/CL2 anticollision & select).
 *
 * Returns ESP_ERR_NOT_FOUND when no tag responds.
 */
esp_err_t mosaico_dual_nfc_poll_tag(mosaico_dual_nfc_handle_t handle,
                                    mosaico_dual_nfc_tag_t *out_tag);

/**
 * @brief Read 4 pages (16 bytes) starting at page_addr from an activated Type 2 / Ultralight / NTAG tag.
 */
esp_err_t mosaico_dual_nfc_tag_read_pages(mosaico_dual_nfc_handle_t handle,
                                          uint8_t page_addr,
                                          uint8_t out_16bytes[16]);

/**
 * @brief Write one 4-byte page to an activated Type 2 / Ultralight / NTAG tag.
 */
esp_err_t mosaico_dual_nfc_tag_write_page(mosaico_dual_nfc_handle_t handle,
                                          uint8_t page_addr,
                                          const uint8_t page_data[4]);

/** @brief Send HLTA (0x50 0x00) to halt the currently selected tag. */
esp_err_t mosaico_dual_nfc_tag_halt(mosaico_dual_nfc_handle_t handle);

/**
 * @brief Load an NDEF URI or UTF-8 text record into the emulated Type 2 Tag memory image.
 *
 * Pass MOSAICO_DUAL_NFC_NDEF_TEXT for UTF-8 text. URI code 0x00 means no prefix.
 */
esp_err_t mosaico_dual_nfc_emulate_set_ndef_uri(mosaico_dual_nfc_handle_t handle,
                                                uint8_t uri_prefix_code,
                                                const char *payload);

/**
 * @brief Switch FSV9512 into Passive Target Card Emulation (AutoColl) mode.
 *
 * Pass NULL card_cfg to use default Type 2 Tag identity (ATQA=0x0004, SAK=0x00).
 */
esp_err_t mosaico_dual_nfc_start_card_emulation(mosaico_dual_nfc_handle_t handle,
                                                const mosaico_dual_nfc_card_config_t *card_cfg);

/**
 * @brief Service incoming Type 2 Tag READ/WRITE commands from an external NFC reader/phone.
 *
 * Call periodically or from a task while in CARD_EMULATION mode. Sets *out_interacted = true
 * when an external reader activated the emulated card and exchanged at least one command.
 */
esp_err_t mosaico_dual_nfc_emulate_step(mosaico_dual_nfc_handle_t handle,
                                        uint32_t timeout_ms,
                                        bool *out_interacted);

/** @brief Turn off the 13.56 MHz RF field and place FSV9512 in idle mode. */
esp_err_t mosaico_dual_nfc_stop_rf(mosaico_dual_nfc_handle_t handle);

/** @brief Set the onboard WS2812B status LED color. */
esp_err_t mosaico_dual_nfc_set_led(mosaico_dual_nfc_handle_t handle,
                                   uint8_t r,
                                   uint8_t g,
                                   uint8_t b);

/** @brief Query the slot owned by this handle. */
esp_err_t mosaico_dual_nfc_get_slot(mosaico_dual_nfc_handle_t handle,
                                    mosaico_module_mgr_slot_t *out_slot);

/**
 * @brief Stop RF, clear LED, detach I2C device, and return the module slot to discovery.
 *
 * On the shared subboard I2C bus, close skips shutdown register writes on a
 * best-effort basis using `mosaico_module_mgr`'s cached slot state (and checks
 * `VersionReg` when `allow_invalid_descriptor` is enabled). Stop RF and close
 * the driver before physically hot-swapping modules.
 */
esp_err_t mosaico_dual_nfc_close(mosaico_dual_nfc_handle_t handle);

#ifdef __cplusplus
}
#endif
