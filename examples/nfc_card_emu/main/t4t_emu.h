/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define T4T_MAX_NDEF_FILE_SIZE 512U
#define T4T_MAX_FRAME_SIZE     60U

typedef struct {
    uint8_t ndef_file[T4T_MAX_NDEF_FILE_SIZE]; /**< [NLEN_MSB, NLEN_LSB, NDEF_MSG...] */
    size_t ndef_file_len;
    uint8_t selected_file;                     /**< 0=none, 1=CC(E103), 2=NDEF(E104) */
    bool app_selected;
    uint8_t last_tx[T4T_MAX_FRAME_SIZE];
    size_t last_tx_len;
} t4t_emu_ctx_t;

typedef struct {
    bool send_response;
    bool end_session;
    bool ndef_read_complete;
    char summary[64];
} t4t_step_result_t;

/** Initialize Type 4 Tag emulator context with an NDEF URI record. */
esp_err_t t4t_emu_init_uri(t4t_emu_ctx_t *ctx, const char *uri);

/** Initialize Type 4 Tag emulator context with an NDEF UTF-8 Text record. */
esp_err_t t4t_emu_init_text(t4t_emu_ctx_t *ctx, const char *lang, const char *text);

/**
 * @brief Initialize Type 4 Tag emulator context with a Wi-Fi Simple Configuration (WSC) NDEF record.
 *
 * Encodes an `application/vnd.wfa.wsc` Media-type record (WPA2-Personal AES when password is
 * non-empty, or Open when password is empty) so smartphones prompt to connect to the Wi-Fi network.
 */
esp_err_t t4t_emu_init_wifi_wsc(t4t_emu_ctx_t *ctx, const char *ssid, const char *password);

/**
 * @brief Initialize Type 4 Tag emulator context to launch a mobile app.
 *
 * Encodes a URI Scheme record (when @p uri is non-empty) followed by an Android Application
 * Record (AAR, `android.com:pkg`, when @p android_pkg is non-empty).
 */
esp_err_t t4t_emu_init_app_launch(t4t_emu_ctx_t *ctx, const char *uri, const char *android_pkg);

/** Reset per-session ISO 14443-4 / ISO 7816-4 selection state before a new reader tap. */
void t4t_emu_reset_session(t4t_emu_ctx_t *ctx);

/**
 * @brief Process one ISO/IEC 14443-4 frame (RATS, I-Block APDU, R-Block, S(DESELECT), HLTA).
 *
 * Writes the response frame (without CRC; FSV9512 hardware appends CRC_A) into
 * @p tx_buf / @p out_tx_len when @p out_res->send_response is true.
 */
void t4t_emu_process_frame(t4t_emu_ctx_t *ctx,
                           const uint8_t *rx_data,
                           size_t rx_len,
                           uint8_t *tx_buf,
                           size_t tx_buf_size,
                           size_t *out_tx_len,
                           t4t_step_result_t *out_res);

#ifdef __cplusplus
}
#endif
