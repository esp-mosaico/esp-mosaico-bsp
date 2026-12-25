/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once
#include "servo_ff.h"

#ifdef __cplusplus
extern "C" {
#endif

// Optional read-only adapter for 16-bit position registers. The model must
// explicitly specify byte order, sign convention, and full-turn resolution.
typedef enum { SERVO_LE, SERVO_BE } servo_order_t;
typedef enum { SERVO_UNSIGNED, SERVO_SIGN_MAGNITUDE, SERVO_TWOS_COMPLEMENT } servo_sign_t;
typedef struct {
    uint8_t address;
    servo_order_t order;
    servo_sign_t sign;
    uint32_t counts_per_turn;
} servo_encoder_t;

static inline int servo_decode_count(uint16_t bits, servo_sign_t sign)
{
    if (sign == SERVO_SIGN_MAGNITUDE && (bits & 0x8000)) {
        return -(int)(bits & 0x7fff);
    }
    if (sign == SERVO_TWOS_COMPLEMENT && (bits & 0x8000)) {
        return (int)bits - 65536;
    }
    return (int)bits;
}

// Relative tenths of a degree, rounded to nearest. No wrapping or turn inference.
// Output values are unchanged on failure.
static inline servo_ff_result_t servo_encoder_read(servo_ff_t *bus, unsigned id, const servo_encoder_t *encoder,
                                                   int zero, int *counts, int *tenths)
{
    if (!encoder || !counts || !tenths || counts == tenths || (unsigned)encoder->order > SERVO_BE ||
        (unsigned)encoder->sign > SERVO_TWOS_COMPLEMENT || !encoder->counts_per_turn || zero < -32768 ||
        zero > 65535) {
        return SERVO_FF_INVALID;
    }
    uint8_t bytes[2];
    servo_ff_result_t result = servo_ff_read(bus, id, encoder->address, bytes, 2);
    if (result != SERVO_FF_OK) {
        return result;
    }
    const unsigned lo = encoder->order == SERVO_BE ? 1 : 0;
    const int count = servo_decode_count(bytes[lo] | (bytes[1 - lo] << 8), encoder->sign);
    const int64_t delta = (int64_t)(count - zero) * 3600;
    const int64_t scale = encoder->counts_per_turn;
    *counts = count;
    *tenths = (int)((delta + (delta < 0 ? -scale : scale) / 2) / scale);
    return SERVO_FF_OK;
}
#ifdef __cplusplus
}
#endif
