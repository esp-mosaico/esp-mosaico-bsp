/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include "t4t_emu.h"

#include <stdio.h>
#include <string.h>

#include "esp_check.h"
#include "esp_log.h"

static const char *TAG = "t4t_emu";

/* NFC Forum Type 4 Tag v2.0 Application Identifier (AID) */
static const uint8_t s_ndef_aid_v2[7] = {0xD2, 0x76, 0x00, 0x00, 0x85, 0x01, 0x01};
static const uint8_t s_ndef_aid_v1[7] = {0xD2, 0x76, 0x00, 0x00, 0x85, 0x01, 0x00};

/* ISO/IEC 14443-4 Answer To Select (ATS):
 *   TL = 0x05 (5 bytes total)
 *   T0 = 0x75 (TA, TB, TC present; FSCI=5 -> 64-byte max frame matching FSV9512 FIFO)
 *   TA = 0x80 (106 kbps only, symmetric)
 *   TB = 0x82 (FWI=8 -> ~77 ms frame waiting time; SFGI=2 -> ~1.2 ms turnaround for I2C)
 *   TC = 0x02 (CID supported, NAD not supported)
 */
static const uint8_t s_ats_resp[5] = {0x05U, 0x75U, 0x80U, 0x82U, 0x02U};

/* NFC Forum Type 4 Tag Capability Container (File E103, 15 bytes):
 *   CCLEN = 0x000F (15 bytes)
 *   Mapping Version = 0x20 (v2.0)
 *   MLe = 0x0030 (48 bytes max READ BINARY -> fits comfortably inside 64-byte FSV9512 FIFO!)
 *   MLc = 0x0030 (48 bytes)
 *   NDEF File Control TLV: T=0x04, L=0x06, FID=0xE104, MaxSize=T4T_MAX_NDEF_FILE_SIZE,
 *                          Read=0x00 (free), Write=0xFF (read-only)
 */
static const uint8_t s_cc_file[15] = {
    0x00U, 0x0FU,
    0x20U,
    0x00U, 0x30U,
    0x00U, 0x30U,
    0x04U, 0x06U,
    0xE1U, 0x04U,
    (uint8_t)(T4T_MAX_NDEF_FILE_SIZE >> 8), (uint8_t)(T4T_MAX_NDEF_FILE_SIZE & 0xFFU),
    0x00U,
    0xFFU,
};

enum {
    FILE_NONE = 0,
    FILE_CC = 1,
    FILE_NDEF = 2,
};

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

esp_err_t t4t_emu_init_uri(t4t_emu_ctx_t *ctx, const char *uri)
{
    ESP_RETURN_ON_FALSE(ctx && uri, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
    memset(ctx, 0, sizeof(*ctx));

    size_t prefix_len = 0;
    const uint8_t prefix_code = match_uri_prefix(uri, &prefix_len);
    const char *body = uri + prefix_len;
    const size_t body_len = strlen(body);
    const size_t payload_len = 1U + body_len;
    const bool short_rec = (payload_len <= 255U);
    const size_t hdr_len = short_rec ? 4U : 7U; /* flags + type_len + payload_len(1 or 4) + 'U' */
    const size_t ndef_len = hdr_len + payload_len;
    ESP_RETURN_ON_FALSE((2U + ndef_len) <= sizeof(ctx->ndef_file),
                        ESP_ERR_INVALID_SIZE, TAG, "URI too long for T4T buffer");

    size_t pos = 0;
    ctx->ndef_file[pos++] = (uint8_t)(ndef_len >> 8);
    ctx->ndef_file[pos++] = (uint8_t)(ndef_len & 0xFFU);
    ctx->ndef_file[pos++] = short_rec ? 0xD1U : 0xC1U; /* MB=1, ME=1, SR=1/0, TNF=Well-Known */
    ctx->ndef_file[pos++] = 0x01U;                     /* Type length = 1 */
    if (short_rec) {
        ctx->ndef_file[pos++] = (uint8_t)payload_len;
    } else {
        ctx->ndef_file[pos++] = (uint8_t)((payload_len >> 24) & 0xFFU);
        ctx->ndef_file[pos++] = (uint8_t)((payload_len >> 16) & 0xFFU);
        ctx->ndef_file[pos++] = (uint8_t)((payload_len >> 8) & 0xFFU);
        ctx->ndef_file[pos++] = (uint8_t)(payload_len & 0xFFU);
    }
    ctx->ndef_file[pos++] = 'U';
    ctx->ndef_file[pos++] = prefix_code;
    memcpy(&ctx->ndef_file[pos], body, body_len);
    pos += body_len;
    ctx->ndef_file_len = pos;
    return ESP_OK;
}

esp_err_t t4t_emu_init_text(t4t_emu_ctx_t *ctx, const char *lang, const char *text)
{
    ESP_RETURN_ON_FALSE(ctx && lang && text, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
    memset(ctx, 0, sizeof(*ctx));

    const size_t lang_len = strlen(lang);
    const size_t text_len = strlen(text);
    const size_t payload_len = 1 + lang_len + text_len;
    const size_t ndef_len = 4 + payload_len;
    ESP_RETURN_ON_FALSE(lang_len > 0 && lang_len <= 16 && payload_len <= 230 &&
                            (2 + ndef_len) <= sizeof(ctx->ndef_file),
                        ESP_ERR_INVALID_SIZE, TAG, "Text too long for T4T buffer");

    ctx->ndef_file[0] = (uint8_t)(ndef_len >> 8);
    ctx->ndef_file[1] = (uint8_t)(ndef_len & 0xFFU);
    ctx->ndef_file[2] = 0xD1U;
    ctx->ndef_file[3] = 0x01U;
    ctx->ndef_file[4] = (uint8_t)payload_len;
    ctx->ndef_file[5] = 'T';
    ctx->ndef_file[6] = (uint8_t)(lang_len & 0x3FU); /* UTF-8 */
    memcpy(&ctx->ndef_file[7], lang, lang_len);
    memcpy(&ctx->ndef_file[7 + lang_len], text, text_len);
    ctx->ndef_file_len = 2 + ndef_len;
    return ESP_OK;
}

static size_t append_wsc_tlv(uint8_t *dst, uint16_t type, const void *val, uint16_t len)
{
    dst[0] = (uint8_t)(type >> 8);
    dst[1] = (uint8_t)(type & 0xFFU);
    dst[2] = (uint8_t)(len >> 8);
    dst[3] = (uint8_t)(len & 0xFFU);
    if (len > 0 && val) {
        memcpy(&dst[4], val, len);
    }
    return (size_t)(4U + len);
}

esp_err_t t4t_emu_init_wifi_wsc(t4t_emu_ctx_t *ctx, const char *ssid, const char *password)
{
    ESP_RETURN_ON_FALSE(ctx && ssid && ssid[0] != '\0', ESP_ERR_INVALID_ARG, TAG, "invalid Wi-Fi SSID");
    memset(ctx, 0, sizeof(*ctx));

    static const char s_mime_type[] = "application/vnd.wfa.wsc";
    const size_t type_len = sizeof(s_mime_type) - 1U;
    const size_t ssid_len = strlen(ssid);
    const size_t pass_len = password ? strlen(password) : 0U;
    ESP_RETURN_ON_FALSE(ssid_len <= 32U && pass_len <= 64U,
                        ESP_ERR_INVALID_SIZE, TAG, "Wi-Fi SSID or password too long");

    /* Build inner WSC Credential TLVs (Big-Endian: 2B Type + 2B Length + Value). */
    uint8_t cred[144];
    size_t cred_len = 0;

    const uint8_t net_idx = 0x01U;
    cred_len += append_wsc_tlv(&cred[cred_len], 0x1026U, &net_idx, 1U); /* Network Index */
    cred_len += append_wsc_tlv(&cred[cred_len], 0x1045U, ssid, (uint16_t)ssid_len); /* SSID */

    /* Authentication Type: WPA2-Personal (0x0020) when password is set, else Open (0x0001). */
    const uint8_t auth_type[2] = {0x00U, (pass_len > 0U) ? 0x20U : 0x01U};
    cred_len += append_wsc_tlv(&cred[cred_len], 0x1003U, auth_type, 2U);

    /* Encryption Type: AES (0x0008) for WPA2-Personal, else None (0x0001). */
    const uint8_t enc_type[2] = {0x00U, (pass_len > 0U) ? 0x08U : 0x01U};
    cred_len += append_wsc_tlv(&cred[cred_len], 0x100FU, enc_type, 2U);

    if (pass_len > 0U) {
        cred_len += append_wsc_tlv(&cred[cred_len], 0x1027U, password, (uint16_t)pass_len); /* Network Key */
    }

    static const uint8_t wildcard_mac[6] = {0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU};
    cred_len += append_wsc_tlv(&cred[cred_len], 0x1020U, wildcard_mac, sizeof(wildcard_mac)); /* MAC Address */

    const size_t payload_len = 4U + cred_len; /* Outer 0x100E Credential header + sub-TLVs */
    const size_t ndef_len = 3U + type_len + payload_len;
    ESP_RETURN_ON_FALSE(payload_len <= 200U && (2U + ndef_len) <= sizeof(ctx->ndef_file),
                        ESP_ERR_INVALID_SIZE, TAG, "Wi-Fi WSC record exceeds T4T buffer");

    size_t pos = 0;
    ctx->ndef_file[pos++] = (uint8_t)(ndef_len >> 8);
    ctx->ndef_file[pos++] = (uint8_t)(ndef_len & 0xFFU);
    ctx->ndef_file[pos++] = 0xD2U; /* MB=1, ME=1, SR=1, TNF=0x02 (Media-type / MIME) */
    ctx->ndef_file[pos++] = (uint8_t)type_len;
    ctx->ndef_file[pos++] = (uint8_t)payload_len;
    memcpy(&ctx->ndef_file[pos], s_mime_type, type_len);
    pos += type_len;
    pos += append_wsc_tlv(&ctx->ndef_file[pos], 0x100EU, cred, (uint16_t)cred_len); /* Credential */

    ctx->ndef_file_len = pos;
    return ESP_OK;
}

esp_err_t t4t_emu_init_app_launch(t4t_emu_ctx_t *ctx, const char *uri, const char *android_pkg)
{
    const bool has_uri = (uri && uri[0] != '\0');
    const bool has_pkg = (android_pkg && android_pkg[0] != '\0');
    ESP_RETURN_ON_FALSE(ctx && (has_uri || has_pkg), ESP_ERR_INVALID_ARG, TAG, "invalid app launch args");
    memset(ctx, 0, sizeof(*ctx));

    static const char s_aar_type[] = "android.com:pkg";
    const size_t aar_type_len = sizeof(s_aar_type) - 1U;

    size_t pos = 2U; /* Reserve 2 bytes for NLEN */

    if (has_uri) {
        size_t prefix_len = 0;
        const uint8_t prefix_code = match_uri_prefix(uri, &prefix_len);
        const char *body = uri + prefix_len;
        const size_t body_len = strlen(body);
        const size_t payload_len = 1U + body_len;
        ESP_RETURN_ON_FALSE(payload_len <= 200U && (pos + 4U + payload_len) <= sizeof(ctx->ndef_file),
                            ESP_ERR_INVALID_SIZE, TAG, "App URI too long");

        /* MB=1, ME=!has_pkg, SR=1, TNF=0x01 (Well-Known) */
        ctx->ndef_file[pos++] = has_pkg ? 0x91U : 0xD1U;
        ctx->ndef_file[pos++] = 0x01U;
        ctx->ndef_file[pos++] = (uint8_t)payload_len;
        ctx->ndef_file[pos++] = 'U';
        ctx->ndef_file[pos++] = prefix_code;
        memcpy(&ctx->ndef_file[pos], body, body_len);
        pos += body_len;
    }

    if (has_pkg) {
        const size_t pkg_len = strlen(android_pkg);
        ESP_RETURN_ON_FALSE(pkg_len <= 128U && (pos + 3U + aar_type_len + pkg_len) <= sizeof(ctx->ndef_file),
                            ESP_ERR_INVALID_SIZE, TAG, "Android AAR record too long");

        /* MB=!has_uri, ME=1, SR=1, TNF=0x04 (NFC Forum External Type) */
        ctx->ndef_file[pos++] = has_uri ? 0x54U : 0xD4U;
        ctx->ndef_file[pos++] = (uint8_t)aar_type_len;
        ctx->ndef_file[pos++] = (uint8_t)pkg_len;
        memcpy(&ctx->ndef_file[pos], s_aar_type, aar_type_len);
        pos += aar_type_len;
        memcpy(&ctx->ndef_file[pos], android_pkg, pkg_len);
        pos += pkg_len;
    }

    const size_t ndef_len = pos - 2U;
    ctx->ndef_file[0] = (uint8_t)(ndef_len >> 8);
    ctx->ndef_file[1] = (uint8_t)(ndef_len & 0xFFU);
    ctx->ndef_file_len = pos;
    return ESP_OK;
}

void t4t_emu_reset_session(t4t_emu_ctx_t *ctx)
{
    if (!ctx) {
        return;
    }
    ctx->selected_file = FILE_NONE;
    ctx->app_selected = false;
    ctx->last_tx_len = 0;
}

static size_t handle_iso7816_apdu(t4t_emu_ctx_t *ctx,
                                  const uint8_t *apdu,
                                  size_t apdu_len,
                                  uint8_t *out_rapdu,
                                  size_t out_max,
                                  t4t_step_result_t *res)
{
    if (apdu_len < 4 || out_max < 2) {
        if (out_max >= 2) {
            out_rapdu[0] = 0x67U;
            out_rapdu[1] = 0x00U;
            return 2;
        }
        return 0;
    }

    const uint8_t ins = apdu[1];
    const uint8_t p1 = apdu[2];
    const uint8_t p2 = apdu[3];

    /* SELECT (INS = 0xA4) */
    if (ins == 0xA4U) {
        const size_t lc = (apdu_len >= 5) ? apdu[4] : 0;
        if (p1 == 0x04U && lc == 7 && apdu_len >= 5 + 7) {
            if (memcmp(&apdu[5], s_ndef_aid_v2, 7) == 0 ||
                memcmp(&apdu[5], s_ndef_aid_v1, 7) == 0) {
                ctx->app_selected = true;
                ctx->selected_file = FILE_NONE;
                snprintf(res->summary, sizeof(res->summary), "SELECT NDEF App -> 9000");
                out_rapdu[0] = 0x90U;
                out_rapdu[1] = 0x00U;
                return 2;
            }
            snprintf(res->summary, sizeof(res->summary), "SELECT unknown AID -> 6A82");
            out_rapdu[0] = 0x6AU;
            out_rapdu[1] = 0x82U;
            return 2;
        }

        if (p1 == 0x00U && lc == 2 && apdu_len >= 5 + 2) {
            const uint16_t fid = (uint16_t)(((uint16_t)apdu[5] << 8) | apdu[6]);
            if (fid == 0xE103U) {
                ctx->selected_file = FILE_CC;
                snprintf(res->summary, sizeof(res->summary), "SELECT CC (E103) -> 9000");
                out_rapdu[0] = 0x90U;
                out_rapdu[1] = 0x00U;
                return 2;
            }
            if (fid == 0xE104U) {
                ctx->selected_file = FILE_NDEF;
                snprintf(res->summary, sizeof(res->summary), "SELECT NDEF (E104) -> 9000");
                out_rapdu[0] = 0x90U;
                out_rapdu[1] = 0x00U;
                return 2;
            }
        }

        snprintf(res->summary, sizeof(res->summary), "SELECT file not found -> 6A82");
        out_rapdu[0] = 0x6AU;
        out_rapdu[1] = 0x82U;
        return 2;
    }

    /* READ BINARY (INS = 0xB0) */
    if (ins == 0xB0U) {
        const uint8_t *file_buf = NULL;
        size_t file_len = 0;
        const char *file_name = "NONE";
        if (ctx->selected_file == FILE_CC) {
            file_buf = s_cc_file;
            file_len = sizeof(s_cc_file);
            file_name = "CC";
        } else if (ctx->selected_file == FILE_NDEF) {
            file_buf = ctx->ndef_file;
            file_len = ctx->ndef_file_len;
            file_name = "NDEF";
        }

        if (!file_buf) {
            snprintf(res->summary, sizeof(res->summary), "READ BINARY no file -> 6A82");
            out_rapdu[0] = 0x6AU;
            out_rapdu[1] = 0x82U;
            return 2;
        }

        const size_t offset = ((size_t)p1 << 8) | p2;
        size_t le = (apdu_len >= 5) ? apdu[4] : 0;
        if (le == 0 || le > 48U) {
            le = 48U;
        }
        if (offset > file_len) {
            snprintf(res->summary, sizeof(res->summary), "READ %s bad offset -> 6B00", file_name);
            out_rapdu[0] = 0x6BU;
            out_rapdu[1] = 0x00U;
            return 2;
        }

        size_t avail = file_len - offset;
        size_t copy = (le < avail) ? le : avail;
        if (copy + 2 > out_max) {
            copy = out_max - 2;
        }
        if (copy > 0) {
            memcpy(out_rapdu, &file_buf[offset], copy);
        }
        out_rapdu[copy] = 0x90U;
        out_rapdu[copy + 1] = 0x00U;

        if (ctx->selected_file == FILE_NDEF && offset + copy >= file_len && file_len > 2) {
            res->ndef_read_complete = true;
            snprintf(res->summary, sizeof(res->summary), "NDEF served (%u bytes) -> 9000", (unsigned)file_len);
        } else {
            snprintf(res->summary, sizeof(res->summary), "READ %s +%u (%uB) -> 9000",
                     file_name, (unsigned)offset, (unsigned)copy);
        }
        return copy + 2;
    }

    /* UPDATE BINARY (INS = 0xD6): virtual card is read-only */
    if (ins == 0xD6U) {
        snprintf(res->summary, sizeof(res->summary), "UPDATE rejected (read-only) -> 6982");
        out_rapdu[0] = 0x69U;
        out_rapdu[1] = 0x82U;
        return 2;
    }

    snprintf(res->summary, sizeof(res->summary), "Unsupported INS 0x%02X -> 6D00", ins);
    out_rapdu[0] = 0x6DU;
    out_rapdu[1] = 0x00U;
    return 2;
}

void t4t_emu_process_frame(t4t_emu_ctx_t *ctx,
                           const uint8_t *rx_data,
                           size_t rx_len,
                           uint8_t *tx_buf,
                           size_t tx_buf_size,
                           size_t *out_tx_len,
                           t4t_step_result_t *out_res)
{
    memset(out_res, 0, sizeof(*out_res));
    *out_tx_len = 0;

    if (!ctx || !rx_data || rx_len == 0 || !tx_buf || tx_buf_size < 8) {
        out_res->end_session = true;
        return;
    }

    /* 1. ISO/IEC 14443-3A HLTA (50 00) -> silent halt, end session. */
    if (rx_len >= 2 && rx_data[0] == 0x50U && rx_data[1] == 0x00U) {
        snprintf(out_res->summary, sizeof(out_res->summary), "HLTA received");
        out_res->end_session = true;
        return;
    }

    /* 2. ISO/IEC 14443-4 RATS (E0 xx [optional 2B CRC from AutoColl]) -> reply ATS. */
    if (rx_len >= 2 && rx_data[0] == 0xE0U) {
        t4t_emu_reset_session(ctx);
        memcpy(tx_buf, s_ats_resp, sizeof(s_ats_resp));
        *out_tx_len = sizeof(s_ats_resp);
        memcpy(ctx->last_tx, tx_buf, *out_tx_len);
        ctx->last_tx_len = *out_tx_len;
        out_res->send_response = true;
        snprintf(out_res->summary, sizeof(out_res->summary), "RATS -> ATS sent");
        return;
    }

    /* 2b. ISO/IEC 14443-4 PPS (D0..DF) -> confirm 106 kbps by echoing PPSS byte. */
    if (rx_len >= 2 && (rx_data[0] & 0xF0U) == 0xD0U) {
        tx_buf[0] = rx_data[0];
        *out_tx_len = 1;
        ctx->last_tx[0] = rx_data[0];
        ctx->last_tx_len = 1;
        out_res->send_response = true;
        snprintf(out_res->summary, sizeof(out_res->summary), "PPS -> confirmed (106k)");
        return;
    }

    /* 3. ISO/IEC 14443-4 S(DESELECT) (C2 or CA with CID) -> echo DESELECT and end session. */
    const uint8_t pcb = rx_data[0];
    if ((pcb & 0xF7U) == 0xC2U) {
        size_t len = 1;
        tx_buf[0] = pcb;
        if ((pcb & 0x08U) && rx_len >= 2) {
            tx_buf[1] = rx_data[1];
            len = 2;
        }
        *out_tx_len = len;
        out_res->send_response = true;
        out_res->end_session = true;
        snprintf(out_res->summary, sizeof(out_res->summary), "DESELECT -> session closed");
        return;
    }

    /* 4. ISO/IEC 14443-4 R-Block (ACK/NAK): bits 7..5=101, bit 2=0, bit 1=1 */
    if ((pcb & 0xE6U) == 0xA2U) {
        const bool is_nak = (pcb & 0x10U) != 0;
        if (is_nak && ctx->last_tx_len > 0 && ctx->last_tx_len <= tx_buf_size) {
            memcpy(tx_buf, ctx->last_tx, ctx->last_tx_len);
            *out_tx_len = ctx->last_tx_len;
            out_res->send_response = true;
            snprintf(out_res->summary, sizeof(out_res->summary), "R(NAK) -> retransmitted");
        } else {
            size_t len = 1;
            tx_buf[0] = (uint8_t)(0xA2U | (pcb & 0x09U)); /* R(ACK) preserving block# and CID */
            if ((pcb & 0x08U) && rx_len >= 2) {
                tx_buf[1] = rx_data[1];
                len = 2;
            }
            *out_tx_len = len;
            out_res->send_response = true;
            snprintf(out_res->summary, sizeof(out_res->summary), "R(ACK)");
        }
        return;
    }

    /* 5. ISO/IEC 14443-4 I-Block (02/03, optional CID bit3, optional NAD bit2) */
    if ((pcb & 0xE2U) == 0x02U) {
        size_t hdr_len = 1;
        const bool has_cid = (pcb & 0x08U) != 0;
        const bool has_nad = (pcb & 0x04U) != 0;
        if (has_cid) {
            ++hdr_len;
        }
        if (has_nad) {
            ++hdr_len;
        }
        if (rx_len <= hdr_len) {
            out_res->end_session = true;
            return;
        }

        /* Echo PCB (with chaining bit4 cleared) and optional CID/NAD. */
        size_t tx_hdr = 0;
        tx_buf[tx_hdr++] = (uint8_t)(0x02U | (pcb & 0x0DU));
        if (has_cid) {
            tx_buf[tx_hdr++] = rx_data[1];
        }
        if (has_nad) {
            tx_buf[tx_hdr++] = rx_data[has_cid ? 2 : 1];
        }

        const size_t rapdu_len = handle_iso7816_apdu(ctx,
                                                     &rx_data[hdr_len],
                                                     rx_len - hdr_len,
                                                     &tx_buf[tx_hdr],
                                                     tx_buf_size - tx_hdr,
                                                     out_res);
        if (rapdu_len > 0) {
            *out_tx_len = tx_hdr + rapdu_len;
            if (*out_tx_len <= sizeof(ctx->last_tx)) {
                memcpy(ctx->last_tx, tx_buf, *out_tx_len);
                ctx->last_tx_len = *out_tx_len;
            }
            out_res->send_response = true;
        }
        return;
    }

    /* Unknown / non-T4T frame (e.g. reader sending MIFARE AUTH to UID-only card). */
    snprintf(out_res->summary, sizeof(out_res->summary), "Reader cmd 0x%02X (%uB)", rx_data[0], (unsigned)rx_len);
    out_res->end_session = true;
}
