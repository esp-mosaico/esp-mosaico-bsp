/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// One caller at a time. Return the byte count captured (including local echo
// if present), or a negative value on I/O failure. rx_capacity may be zero.
typedef int (*servo_exchange_fn)(void *context, const uint8_t *tx, size_t tx_len, uint8_t *rx, size_t rx_capacity,
                                 unsigned timeout_ms);

enum {
    SERVO_FF_FRAME = 6,
    SERVO_FF_MAX_READ = 32,
    SERVO_FF_MAX_WRITE = 16,
    SERVO_FF_CAPTURE = 48,
    SERVO_FF_DISCOVERY = 254
};

typedef enum {
    SERVO_FF_OK,   // validated status packet
    SERVO_FF_SENT, // no write acknowledgement requested
    SERVO_FF_INVALID,
    SERVO_FF_IO,
    SERVO_FF_ECHO,
    SERVO_FF_REPLY,
    SERVO_FF_ALERT // validated status packet with nonzero error
} servo_ff_result_t;

typedef struct {
    servo_exchange_fn exchange;
    void *context;
    bool echo;           // require exact local echo before the reply
    unsigned timeout_ms; // zero selects 10 ms, 15 ms for ping
    // Diagnostics below are overwritten on each transaction.
    uint8_t tx[7 + SERVO_FF_MAX_WRITE];
    uint8_t rx[SERVO_FF_CAPTURE];
    size_t rx_len;
    bool echo_seen;
    int reply_offset; // -1 until a validated frame arrives
    uint8_t status;
} servo_ff_t;

// ID 0..253. Discovery ID 254 is allowed for PING only on an isolated device.
// Reads commit to out only after complete validation. Byte order is model-specific.
// Each call performs at most one transmission. Writes never retry automatically.
servo_ff_result_t servo_ff_ping(servo_ff_t *bus, unsigned id);
servo_ff_result_t servo_ff_read(servo_ff_t *bus, unsigned id, unsigned addr, uint8_t *out, size_t count);
servo_ff_result_t servo_ff_write(servo_ff_t *bus, unsigned id, unsigned addr, const uint8_t *data, size_t count,
                                 bool expect_ack);
#ifdef __cplusplus
}
#endif
