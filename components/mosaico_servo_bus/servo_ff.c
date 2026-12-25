/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include "servo_ff.h"
#include <string.h>

enum { PING = 1, READ_REG = 2, WRITE_REG = 3 };
_Static_assert(8 + SERVO_FF_FRAME + SERVO_FF_MAX_READ <= SERVO_FF_CAPTURE, "read capture");
_Static_assert(7 + SERVO_FF_FRAME + SERVO_FF_MAX_WRITE <= SERVO_FF_CAPTURE, "write capture");

static uint8_t checksum(const uint8_t *frame, size_t n)
{
    uint8_t sum = 0;
    for (size_t i = 2; i < n; ++i) {
        sum += frame[i];
    }
    return (uint8_t)~sum;
}

static bool prepare(servo_ff_t *bus, unsigned id, uint8_t opcode)
{
    if (!bus) {
        return false;
    }
    bus->rx_len = 0;
    bus->reply_offset = -1;
    bus->echo_seen = false;
    bus->status = 0;
    if (!bus->exchange || id > SERVO_FF_DISCOVERY || (id == SERVO_FF_DISCOVERY && opcode != PING)) {
        return false;
    }
    bus->tx[0] = bus->tx[1] = 0xff;
    bus->tx[2] = (uint8_t)id;
    bus->tx[4] = opcode;
    return true;
}

static servo_ff_result_t transact(servo_ff_t *bus, size_t n, uint8_t *out, size_t count, bool expect_reply)
{
    uint8_t *tx = bus->tx;
    const bool ping = tx[4] == PING;
    tx[3] = (uint8_t)(n - 4);
    tx[n - 1] = checksum(tx, n - 1);
    const size_t prefix = bus->echo ? n : 0;
    const size_t reply = expect_reply ? SERVO_FF_FRAME + count : 0;
    const size_t capacity = ping ? sizeof(bus->rx) : prefix + reply;
    const unsigned timeout = bus->timeout_ms ? bus->timeout_ms : (ping ? 15 : 10);
    int got = bus->exchange(bus->context, tx, n, bus->rx, capacity, timeout);
    if (got < 0 || (size_t)got > capacity) {
        return SERVO_FF_IO;
    }
    bus->rx_len = (size_t)got;
    if (bus->echo) {
        if (bus->rx_len < n || memcmp(bus->rx, tx, n)) {
            return SERVO_FF_ECHO;
        }
        bus->echo_seen = true;
    }
    if (!expect_reply) {
        return SERVO_FF_SENT;
    }
    if (!ping && bus->rx_len != prefix + reply) {
        return SERVO_FF_REPLY;
    }
    // Only PING tolerates extra bytes between echo and response.
    for (size_t i = prefix; i + reply <= bus->rx_len; ++i) {
        const uint8_t *r = bus->rx + i;
        if (r[0] != 255 || r[1] != 255 || r[2] >= SERVO_FF_DISCOVERY ||
            (tx[2] != SERVO_FF_DISCOVERY && r[2] != tx[2]) || r[3] != count + 2 ||
            checksum(r, reply - 1) != r[reply - 1]) {
            continue;
        }
        if (reply == n && !memcmp(tx, r, n)) {
            continue;
        }
        bus->reply_offset = (int)i;
        bus->status = r[4];
        if (bus->status) {
            return SERVO_FF_ALERT;
        }
        if (count) {
            memcpy(out, r + 5, count);
        }
        return SERVO_FF_OK;
    }
    return SERVO_FF_REPLY;
}

servo_ff_result_t servo_ff_ping(servo_ff_t *bus, unsigned id)
{
    if (!prepare(bus, id, PING)) {
        return SERVO_FF_INVALID;
    }
    return transact(bus, SERVO_FF_FRAME, NULL, 0, true);
}

servo_ff_result_t servo_ff_read(servo_ff_t *bus, unsigned id, unsigned addr, uint8_t *out, size_t count)
{
    if (!prepare(bus, id, READ_REG) || !out || !count || count > SERVO_FF_MAX_READ || addr > 256 - count) {
        return SERVO_FF_INVALID;
    }
    bus->tx[5] = (uint8_t)addr;
    bus->tx[6] = (uint8_t)count;
    return transact(bus, 8, out, count, true);
}

servo_ff_result_t servo_ff_write(servo_ff_t *bus, unsigned id, unsigned addr, const uint8_t *data, size_t count,
                                 bool expect_ack)
{
    if (!prepare(bus, id, WRITE_REG) || !data || !count || count > SERVO_FF_MAX_WRITE || addr > 256 - count) {
        return SERVO_FF_INVALID;
    }
    bus->tx[5] = (uint8_t)addr;
    memcpy(bus->tx + 6, data, count);
    return transact(bus, 7 + count, NULL, 0, expect_ack);
}
