/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include "ndef_type2.h"

#include <ctype.h>
#include <stdio.h>
#include <string.h>

#include "esp_check.h"
#include "esp_log.h"

static const char *TAG = "ndef_type2";

/* NFC Forum URI Record Type Definition (RTD-URI) prefix table (common subset). */
static const char *const s_uri_prefixes[] = {
    "",              /* 0x00 */
    "http://www.",   /* 0x01 */
    "https://www.",  /* 0x02 */
    "http://",       /* 0x03 */
    "https://",      /* 0x04 */
    "tel:",          /* 0x05 */
    "mailto:",       /* 0x06 */
};

static uint8_t match_uri_prefix(const char *uri, size_t *out_prefix_len)
{
    /* Check longer prefixes first (e.g. https://www. before https://). */
    static const uint8_t order[] = {0x02, 0x01, 0x04, 0x03, 0x05, 0x06};
    for (size_t i = 0; i < sizeof(order); ++i) {
        const uint8_t code = order[i];
        const size_t plen = strlen(s_uri_prefixes[code]);
        if (strncmp(uri, s_uri_prefixes[code], plen) == 0) {
            *out_prefix_len = plen;
            return code;
        }
    }
    *out_prefix_len = 0;
    return 0x00U;
}

static esp_err_t wrap_type2_tlv(const uint8_t *ndef, size_t ndef_len,
                                uint8_t *out_buf, size_t buf_size, size_t *out_len)
{
    ESP_RETURN_ON_FALSE(ndef_len < 255, ESP_ERR_INVALID_SIZE, TAG, "NDEF payload too long");
    const size_t raw_len = 2 + ndef_len + 1; /* 0x03, len, ndef..., 0xFE */
    const size_t padded_len = (raw_len + 3U) & ~3U;
    ESP_RETURN_ON_FALSE(padded_len <= buf_size, ESP_ERR_NO_MEM, TAG, "TLV buffer too small");

    memset(out_buf, 0, padded_len);
    out_buf[0] = 0x03U;
    out_buf[1] = (uint8_t)ndef_len;
    if (ndef_len > 0) {
        memcpy(&out_buf[2], ndef, ndef_len);
    }
    out_buf[2 + ndef_len] = 0xFEU;
    *out_len = padded_len;
    return ESP_OK;
}

esp_err_t ndef_type2_encode_uri(const char *uri,
                                uint8_t *out_buf,
                                size_t buf_size,
                                size_t *out_len)
{
    ESP_RETURN_ON_FALSE(uri && out_buf && out_len, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");

    size_t prefix_len = 0;
    const uint8_t prefix_code = match_uri_prefix(uri, &prefix_len);
    const char *body = uri + prefix_len;
    const size_t body_len = strlen(body);
    const size_t payload_len = 1 + body_len;
    ESP_RETURN_ON_FALSE(payload_len <= 250, ESP_ERR_INVALID_SIZE, TAG, "URI too long");

    uint8_t ndef[4 + 251];
    ndef[0] = 0xD1U; /* MB=1, ME=1, CF=0, SR=1, IL=0, TNF=0x01 (Well-Known) */
    ndef[1] = 0x01U; /* Type length = 1 */
    ndef[2] = (uint8_t)payload_len;
    ndef[3] = 'U';
    ndef[4] = prefix_code;
    memcpy(&ndef[5], body, body_len);

    return wrap_type2_tlv(ndef, 4 + payload_len, out_buf, buf_size, out_len);
}

esp_err_t ndef_type2_encode_text(const char *lang,
                                 const char *text,
                                 uint8_t *out_buf,
                                 size_t buf_size,
                                 size_t *out_len)
{
    ESP_RETURN_ON_FALSE(lang && text && out_buf && out_len, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");

    const size_t lang_len = strlen(lang);
    const size_t text_len = strlen(text);
    const size_t payload_len = 1 + lang_len + text_len;
    ESP_RETURN_ON_FALSE(lang_len > 0 && lang_len <= 63 && payload_len <= 250,
                        ESP_ERR_INVALID_SIZE, TAG, "Text record too long");

    uint8_t ndef[4 + 251];
    ndef[0] = 0xD1U; /* MB=1, ME=1, CF=0, SR=1, IL=0, TNF=0x01 (Well-Known) */
    ndef[1] = 0x01U; /* Type length = 1 */
    ndef[2] = (uint8_t)payload_len;
    ndef[3] = 'T';
    ndef[4] = (uint8_t)(lang_len & 0x3FU); /* Bit 7 = 0 -> UTF-8 */
    memcpy(&ndef[5], lang, lang_len);
    memcpy(&ndef[5 + lang_len], text, text_len);

    return wrap_type2_tlv(ndef, 4 + payload_len, out_buf, buf_size, out_len);
}

esp_err_t ndef_type2_encode_empty(uint8_t *out_buf, size_t buf_size, size_t *out_len)
{
    ESP_RETURN_ON_FALSE(out_buf && out_len, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
    return wrap_type2_tlv(NULL, 0, out_buf, buf_size, out_len);
}

static void copy_printable(char *dst, size_t dst_size, const uint8_t *src, size_t src_len)
{
    size_t n = src_len < dst_size - 1 ? src_len : dst_size - 1;
    for (size_t i = 0; i < n; ++i) {
        dst[i] = (src[i] >= 0x20U && src[i] < 0x7FU) ? (char)src[i] : '.';
    }
    dst[n] = '\0';
}

void ndef_type2_decode(const uint8_t *data, size_t len, ndef_decoded_t *out)
{
    memset(out, 0, sizeof(*out));
    out->kind = NDEF_KIND_RAW;
    snprintf(out->text, sizeof(out->text), "No NDEF TLV found");

    size_t pos = 0;
    while (pos < len) {
        const uint8_t tag = data[pos++];
        if (tag == 0x00U) {
            continue; /* NULL TLV */
        }
        if (tag == 0xFEU) {
            break; /* Terminator TLV */
        }
        if (pos >= len) {
            break;
        }

        size_t tlv_len = data[pos++];
        if (tlv_len == 0xFFU) {
            if (pos + 2 > len) {
                break;
            }
            tlv_len = ((size_t)data[pos] << 8) | data[pos + 1];
            pos += 2;
        }

        if (tag != 0x03U) {
            pos += tlv_len;
            continue;
        }

        if (tlv_len == 0) {
            out->kind = NDEF_KIND_EMPTY;
            snprintf(out->text, sizeof(out->text), "Empty NDEF tag (03 00 FE)");
            return;
        }

        const size_t avail = pos < len ? (len - pos) : 0;
        const size_t ndef_len = tlv_len <= avail ? tlv_len : avail;
        if (ndef_len < 3) {
            out->kind = NDEF_KIND_OTHER;
            snprintf(out->text, sizeof(out->text), "Truncated NDEF (%u bytes)", (unsigned)tlv_len);
            return;
        }

        const uint8_t *rec = &data[pos];
        const uint8_t hdr = rec[0];
        const uint8_t tnf = hdr & 0x07U;
        const bool sr = (hdr & 0x10U) != 0;
        const bool il = (hdr & 0x08U) != 0;
        const uint8_t type_len = rec[1];

        size_t idx = 2;
        uint32_t payload_len = 0;
        if (sr) {
            if (idx >= ndef_len) {
                return;
            }
            payload_len = rec[idx++];
        } else {
            if (idx + 4 > ndef_len) {
                return;
            }
            payload_len = ((uint32_t)rec[idx] << 24) | ((uint32_t)rec[idx + 1] << 16) |
                          ((uint32_t)rec[idx + 2] << 8) | rec[idx + 3];
            idx += 4;
        }

        uint8_t id_len = 0;
        if (il) {
            if (idx >= ndef_len) {
                return;
            }
            id_len = rec[idx++];
        }

        if (idx + type_len + id_len > ndef_len) {
            out->kind = NDEF_KIND_OTHER;
            snprintf(out->text, sizeof(out->text), "NDEF record (%u bytes)", (unsigned)tlv_len);
            return;
        }

        const uint8_t *type_ptr = &rec[idx];
        const uint8_t *payload = &rec[idx + type_len + id_len];
        const size_t payload_avail = ndef_len - (idx + type_len + id_len);
        const size_t plen = payload_len <= payload_avail ? payload_len : payload_avail;

        if (tnf == 0x01U && type_len == 1 && type_ptr[0] == 'U' && plen >= 1) {
            out->kind = NDEF_KIND_URI;
            const uint8_t prefix_code = payload[0];
            const char *prefix = (prefix_code < (sizeof(s_uri_prefixes) / sizeof(s_uri_prefixes[0])))
                                     ? s_uri_prefixes[prefix_code]
                                     : "";
            char body[96] = {0};
            copy_printable(body, sizeof(body), &payload[1], plen - 1);
            snprintf(out->text, sizeof(out->text), "%s%s", prefix, body);
            return;
        }

        if (tnf == 0x01U && type_len == 1 && type_ptr[0] == 'T' && plen >= 1) {
            out->kind = NDEF_KIND_TEXT;
            const size_t lang_len = payload[0] & 0x3FU;
            if (1 + lang_len <= plen) {
                copy_printable(out->text, sizeof(out->text), &payload[1 + lang_len], plen - 1 - lang_len);
            } else {
                snprintf(out->text, sizeof(out->text), "(empty text)");
            }
            return;
        }

        out->kind = NDEF_KIND_OTHER;
        snprintf(out->text, sizeof(out->text), "NDEF TNF=%u (%u bytes)", (unsigned)tnf, (unsigned)tlv_len);
        return;
    }
}

static esp_err_t read_4pages_with_retry(nfc_dev_handle_t nfc, uint8_t start_page, uint8_t chunk[16])
{
    esp_err_t ret = nfc_driver_read_type2_pages(nfc, start_page, chunk);
    if (ret == ESP_OK) {
        return ESP_OK;
    }
    if (ret != ESP_ERR_NOT_FOUND && ret != ESP_ERR_INVALID_RESPONSE) {
        return ret;
    }

    /* Tag may have briefly lost RF coupling; re-select once and retry the same 4 pages. */
    nfc_card_info_t reselected = {0};
    if (nfc_driver_poll_type_a(nfc, &reselected, true) != ESP_OK) {
        return ret;
    }
    return nfc_driver_read_type2_pages(nfc, start_page, chunk);
}

static esp_err_t read_user_area(nfc_dev_handle_t nfc, uint8_t *buf, size_t bytes_to_read)
{
    size_t offset = 0;
    uint8_t page = NFC_TYPE2_FIRST_USER_PAGE;
    while (offset < bytes_to_read) {
        uint8_t chunk[16] = {0};
        ESP_RETURN_ON_ERROR(read_4pages_with_retry(nfc, page, chunk), TAG,
                            "read Type 2 pages %u..%u failed", (unsigned)page, (unsigned)(page + 3));
        const size_t copy = (bytes_to_read - offset) < sizeof(chunk) ? (bytes_to_read - offset) : sizeof(chunk);
        memcpy(&buf[offset], chunk, copy);
        offset += copy;
        page = (uint8_t)(page + 4U);
    }
    return ESP_OK;
}

static size_t estimate_needed_bytes(const uint8_t first16[16], size_t max_bytes)
{
    /* Inspect initial TLV(s) in pages 4..7 so we avoid reading unused pages on large tags (e.g. NTAG215). */
    size_t pos = 0;
    while (pos < 16) {
        const uint8_t tag = first16[pos++];
        if (tag == 0x00U) {
            continue;
        }
        if (tag == 0xFEU) {
            return 16U;
        }
        if (pos >= 16) {
            break;
        }
        size_t tlv_len = first16[pos++];
        if (tlv_len == 0xFFU) {
            if (pos + 2 > 16) {
                break;
            }
            tlv_len = ((size_t)first16[pos] << 8) | first16[pos + 1];
            pos += 2;
        }
        if (tag == 0x03U) {
            size_t total = pos + tlv_len + 1U; /* include 0xFE terminator */
            if (total < 16U) {
                total = 16U;
            }
            if (total > max_bytes) {
                total = max_bytes;
            }
            return (total + 3U) & ~3U;
        }
        pos += tlv_len;
    }
    return max_bytes < 32U ? max_bytes : 32U;
}

esp_err_t ndef_type2_read_tag(nfc_dev_handle_t nfc,
                              nfc_type2_cc_t *out_cc,
                              ndef_decoded_t *out_decoded)
{
    ESP_RETURN_ON_FALSE(nfc && out_cc && out_decoded, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");

    ESP_RETURN_ON_ERROR(nfc_driver_read_type2_cc(nfc, out_cc), TAG, "read Capability Container failed");

    size_t max_read = out_cc->ndef_formatted ? out_cc->user_bytes : 48U;
    if (max_read > NDEF_TYPE2_MAX_IO_BYTES) {
        max_read = NDEF_TYPE2_MAX_IO_BYTES;
    }
    if (max_read < 16U) {
        max_read = 16U;
    }

    uint8_t data[NDEF_TYPE2_MAX_IO_BYTES] = {0};
    ESP_RETURN_ON_ERROR(read_4pages_with_retry(nfc, NFC_TYPE2_FIRST_USER_PAGE, data),
                        TAG, "read Type 2 pages 4..7 failed");

    const size_t needed = estimate_needed_bytes(data, max_read);
    size_t offset = 16U;
    uint8_t page = (uint8_t)(NFC_TYPE2_FIRST_USER_PAGE + 4U);
    while (offset < needed) {
        uint8_t chunk[16] = {0};
        ESP_RETURN_ON_ERROR(read_4pages_with_retry(nfc, page, chunk), TAG,
                            "read Type 2 pages %u..%u failed", (unsigned)page, (unsigned)(page + 3));
        const size_t copy = (needed - offset) < sizeof(chunk) ? (needed - offset) : sizeof(chunk);
        memcpy(&data[offset], chunk, copy);
        offset += copy;
        page = (uint8_t)(page + 4U);
    }

    ndef_type2_decode(data, needed, out_decoded);
    return ESP_OK;
}

static esp_err_t write_page_with_retry(nfc_dev_handle_t nfc, uint8_t page, const uint8_t data[4])
{
    esp_err_t ret = nfc_driver_write_type2_page(nfc, page, data);
    if (ret == ESP_OK) {
        return ESP_OK;
    }
    if (ret != ESP_ERR_NOT_FOUND && ret != ESP_ERR_INVALID_RESPONSE) {
        return ret;
    }

    nfc_card_info_t reselected = {0};
    if (nfc_driver_poll_type_a(nfc, &reselected, true) != ESP_OK) {
        return ret;
    }
    return nfc_driver_write_type2_page(nfc, page, data);
}

esp_err_t ndef_type2_write_and_verify(nfc_dev_handle_t nfc,
                                      const uint8_t *tlv_buf,
                                      size_t tlv_len,
                                      nfc_type2_cc_t *out_cc)
{
    ESP_RETURN_ON_FALSE(nfc && tlv_buf && tlv_len >= 4 && (tlv_len % 4U) == 0 &&
                            tlv_len <= NDEF_TYPE2_MAX_IO_BYTES,
                        ESP_ERR_INVALID_ARG, TAG, "invalid TLV write buffer");

    nfc_type2_cc_t cc = {0};
    ESP_RETURN_ON_ERROR(nfc_driver_read_type2_cc(nfc, &cc), TAG, "read CC before write failed");
    if (out_cc) {
        *out_cc = cc;
    }

    ESP_RETURN_ON_FALSE(cc.ndef_formatted, ESP_ERR_NOT_SUPPORTED, TAG,
                        "tag CC magic=0x%02X is not NDEF-formatted Type 2", cc.magic);
    ESP_RETURN_ON_FALSE(cc.writable, ESP_ERR_INVALID_STATE, TAG,
                        "tag is write-protected (CC access=0x%02X)", cc.access);
    ESP_RETURN_ON_FALSE(tlv_len <= cc.user_bytes, ESP_ERR_INVALID_SIZE, TAG,
                        "payload (%uB) exceeds tag capacity (%uB)",
                        (unsigned)tlv_len, (unsigned)cc.user_bytes);

    const size_t num_pages = tlv_len / 4U;
    for (size_t i = 0; i < num_pages; ++i) {
        const uint8_t page = (uint8_t)(NFC_TYPE2_FIRST_USER_PAGE + i);
        ESP_RETURN_ON_ERROR(write_page_with_retry(nfc, page, &tlv_buf[i * 4U]), TAG,
                            "write page %u failed", (unsigned)page);
    }

    uint8_t verify_buf[NDEF_TYPE2_MAX_IO_BYTES] = {0};
    ESP_RETURN_ON_ERROR(read_user_area(nfc, verify_buf, tlv_len), TAG, "read-back verify failed");
    if (memcmp(verify_buf, tlv_buf, tlv_len) != 0) {
        ESP_LOGE(TAG, "Type 2 write verification mismatch (%u bytes)", (unsigned)tlv_len);
        return ESP_ERR_INVALID_CRC;
    }

    return ESP_OK;
}
