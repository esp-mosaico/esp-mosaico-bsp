/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "nfc_driver.h"

#ifdef __cplusplus
extern "C" {
#endif

#define NDEF_TYPE2_MAX_IO_BYTES 128U

typedef enum {
    NDEF_KIND_EMPTY = 0,
    NDEF_KIND_URI,
    NDEF_KIND_TEXT,
    NDEF_KIND_OTHER,
    NDEF_KIND_RAW,
} ndef_kind_t;

typedef struct {
    ndef_kind_t kind;
    char text[128];
} ndef_decoded_t;

/** Encode a single NDEF URI record into a 4-byte-aligned Type 2 TLV buffer. */
esp_err_t ndef_type2_encode_uri(const char *uri,
                                uint8_t *out_buf,
                                size_t buf_size,
                                size_t *out_len);

/** Encode a single NDEF UTF-8 Text record into a 4-byte-aligned Type 2 TLV buffer. */
esp_err_t ndef_type2_encode_text(const char *lang,
                                 const char *text,
                                 uint8_t *out_buf,
                                 size_t buf_size,
                                 size_t *out_len);

/** Encode an empty Type 2 NDEF TLV (03 00 FE 00). */
esp_err_t ndef_type2_encode_empty(uint8_t *out_buf,
                                  size_t buf_size,
                                  size_t *out_len);

/** Decode Type 2 user memory (starting from page 4) into a summary string. */
void ndef_type2_decode(const uint8_t *data, size_t len, ndef_decoded_t *out);

/** Read CC (page 3) and decode current NDEF content from an active Type 2 tag. */
esp_err_t ndef_type2_read_tag(nfc_dev_handle_t nfc,
                              nfc_type2_cc_t *out_cc,
                              ndef_decoded_t *out_decoded);

/**
 * @brief Write a 4-byte-aligned Type 2 TLV buffer starting at page 4 and verify by read-back.
 *
 * Checks Capability Container (page 3) for NDEF magic (0xE1), write permission,
 * and sufficient user memory before issuing any page writes.
 */
esp_err_t ndef_type2_write_and_verify(nfc_dev_handle_t nfc,
                                      const uint8_t *tlv_buf,
                                      size_t tlv_len,
                                      nfc_type2_cc_t *out_cc);

#ifdef __cplusplus
}
#endif
