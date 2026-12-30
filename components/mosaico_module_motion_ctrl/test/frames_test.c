/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include "servo_hd1910.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

// A test transport holds a captured trace or generates an independent reply.
typedef struct {
    uint8_t bytes[64], last[32];
    int size, calls;
    size_t sent;
    unsigned timeout;
} fixture_t;

static int replay(void *ctx, const uint8_t *tx, size_t n, uint8_t *rx, size_t cap, unsigned timeout)
{
    fixture_t *f = ctx;
    assert(n <= sizeof(f->last));
    f->calls++;
    f->sent = n;
    f->timeout = timeout;
    memcpy(f->last, tx, n);
    if (f->size > 0 && (size_t)f->size <= cap) {
        memcpy(rx, f->bytes, f->size);
    }
    return f->size;
}

static void ping_tests(void)
{
    fixture_t f = { .size = 12, .bytes = { 255, 255, 1, 2, 1, 251, 255, 255, 1, 2, 0, 252 } };
    servo_ff_t bus = { .context = &f, .exchange = replay, .echo = true };
    for (f.size = 0; f.size < 12; f.size++) {
        assert(servo_ff_ping(&bus, 1) != SERVO_FF_OK);
    }
    assert(servo_ff_ping(&bus, 1) == SERVO_FF_OK && bus.reply_offset == 6 && bus.echo_seen);
    assert(f.sent == 6 && f.timeout == 15 && !memcmp(f.last, f.bytes, 6));
    for (int i = 0; i < 12; i++) {
        f.bytes[i] ^= 2;
        assert(servo_ff_ping(&bus, 1) != SERVO_FF_OK);
        f.bytes[i] ^= 2;
    }
    f.bytes[8] = 2;
    f.bytes[11] = 251;
    assert(servo_ff_ping(&bus, 1) == SERVO_FF_REPLY);
    f.bytes[2] = 254;
    f.bytes[5] = 254;
    assert(servo_ff_ping(&bus, 254) == SERVO_FF_OK && bus.rx[bus.reply_offset + 2] == 2);
    memcpy(f.bytes + 6, f.bytes, 6);
    assert(servo_ff_ping(&bus, 254) == SERVO_FF_REPLY);
    f.bytes[2] = f.bytes[8] = 1;
    f.bytes[5] = f.bytes[11] = 251;
    assert(servo_ff_ping(&bus, 1) == SERVO_FF_REPLY);
    f.bytes[10] = 4;
    f.bytes[11] = 248;
    assert(servo_ff_ping(&bus, 1) == SERVO_FF_ALERT && bus.status == 4);
    f.size = -1;
    assert(servo_ff_ping(&bus, 1) == SERVO_FF_IO && !bus.status && bus.reply_offset == -1);
    f.size = 49;
    assert(servo_ff_ping(&bus, 1) == SERVO_FF_IO);
}

static void registers(void)
{
    fixture_t f = { .size = 16, .bytes = { 255, 255, 1, 4, 2, 56, 2, 190, 255, 255, 1, 4, 0, 192, 7, 51 } };
    servo_ff_t bus = { .context = &f, .exchange = replay, .echo = true };
    servo_hd1910_t m = { .id = 1 };
    for (f.size = 0; f.size < 16; f.size++) {
        assert(hd1910_read(&bus, &m, 56, 2) != SERVO_FF_OK);
    }
    assert(hd1910_read(&bus, &m, 56, 2) == SERVO_FF_OK);
    assert(f.sent == 8 && !memcmp(f.bytes, f.last, 8) && f.timeout == 10);
    assert(hd1910_word(&m, 56) == 1984);
    for (int i = 0; i < 16; i++) {
        f.bytes[i] ^= 1;
        assert(hd1910_read(&bus, &m, 56, 2) != SERVO_FF_OK);
        f.bytes[i] ^= 1;
    }
    f.bytes[12] = 4;
    f.bytes[13] = 191;
    f.bytes[15] = 48;
    assert(hd1910_read(&bus, &m, 56, 2) == SERVO_FF_ALERT);
    assert(hd1910_word(&m, 56) == 1984);
    int calls = f.calls;
    assert(hd1910_read(&bus, &m, 70, 2) == SERVO_FF_INVALID);
    assert(hd1910_write(&bus, &m, 42, 100) == SERVO_FF_INVALID);
    assert(servo_ff_read(&bus, 1, 255, m.reg, 2) == SERVO_FF_INVALID);
    assert(servo_ff_read(&bus, 1, 0, m.reg, 33) == SERVO_FF_INVALID);
    assert(servo_ff_read(&bus, 1, 0, NULL, 1) == SERVO_FF_INVALID);
    assert(servo_ff_read(&bus, 254, 0, m.reg, 1) == SERVO_FF_INVALID);
    assert(servo_ff_write(&bus, 254, 42, m.reg, 1, false) == SERVO_FF_INVALID);
    assert(servo_ff_write(&bus, 1, 42, m.reg, 0, true) == SERVO_FF_INVALID);
    assert(servo_ff_write(&bus, 1, 42, m.reg, 17, true) == SERVO_FF_INVALID);
    assert(servo_ff_ping(&bus, 255) == SERVO_FF_INVALID);
    assert(f.calls == calls);
    m = (servo_hd1910_t){
        .id = 1, .reg = { [3] = 10, [4] = 31, [5] = 1, [8] = 1, [11] = 255, [12] = 15, [33] = 4, [55] = 1 }
    };
    assert(hd1910_write(&bus, &m, 33, 1) == SERVO_FF_INVALID);
    assert(hd1910_write(&bus, &m, 55, 0) == SERVO_FF_INVALID);
    assert(hd1910_write(&bus, &m, 42, 4096) == SERVO_FF_INVALID);
    assert(hd1910_write(&bus, &m, 40, 2) == SERVO_FF_INVALID);
    m.reg[11] = 0;
    assert(hd1910_write(&bus, &m, 11, 0) == SERVO_FF_INVALID);
    m.reg[11] = 255;
    m.reg[40] = 1;
    assert(hd1910_write(&bus, &m, 11, 0) == SERVO_FF_INVALID);
    m.reg[40] = 0;
    m.reg[55] = 0;
    assert(hd1910_write(&bus, &m, 11, 0) == SERVO_FF_INVALID);
    m.reg[55] = 1;
    m.reg[5] = 2;
    assert(hd1910_write(&bus, &m, 42, 1984) == SERVO_FF_INVALID);
    m.reg[5] = 1;
    m.reg[3] = 11;
    assert(hd1910_write(&bus, &m, 40, 1) == SERVO_FF_INVALID);
    m.reg[3] = 10;
    assert(f.calls == calls);
    const uint8_t ack[] = { 255, 255, 1, 5, 3, 42, 192, 7, 5, 255, 255, 1, 2, 0, 252 };
    memcpy(f.bytes, ack, sizeof(ack));
    f.size = sizeof(ack);
    assert(hd1910_write(&bus, &m, 42, 1984) == SERVO_FF_OK);
    assert(f.sent == 9 && !memcmp(f.last, ack, 9));
    f.size = 9;
    assert(hd1910_write(&bus, &m, 42, 1984) == SERVO_FF_REPLY && f.calls == calls + 2);
    m.reg[8] = 0;
    assert(hd1910_write(&bus, &m, 42, 1984) == SERVO_FF_SENT);
    f.bytes[1] = 0;
    assert(hd1910_write(&bus, &m, 42, 1984) == SERVO_FF_ECHO);
    assert(f.calls == calls + 4);
}

static void different_model(void)
{
    // Fictional ID 7, address 0x20, big-endian signed position, no local echo.
    fixture_t f = { .size = 8, .bytes = { 255, 255, 7, 4, 0, 0xff, 0x00, 0xf5 } };
    servo_ff_t bus = { .context = &f, .exchange = replay, .timeout_ms = 36 };
    servo_encoder_t e = {
        .address = 0x20, .order = SERVO_BE, .sign = SERVO_TWOS_COMPLEMENT, .counts_per_turn = 1024
    };
    int count = 0, angle = 0;
    assert(servo_encoder_read(&bus, 7, &e, 0, &count, &angle) == SERVO_FF_OK);
    assert(count == -256 && angle == -900 && f.timeout == 36 && bus.reply_offset == 0);
    const uint8_t expected[] = { 255, 255, 7, 4, 2, 32, 2, 208 };
    assert(f.sent == 8 && !memcmp(f.last, expected, 8));
    assert(servo_encoder_read(&bus, 8, &e, 0, &count, &angle) == SERVO_FF_REPLY);
    assert(count == -256 && angle == -900);
    f.bytes[5] = 0x81;
    f.bytes[6] = 0;
    f.bytes[7] = 0x73;
    e.sign = SERVO_SIGN_MAGNITUDE;
    assert(servo_encoder_read(&bus, 7, &e, 256, &count, &angle) == SERVO_FF_OK);
    assert(count == -256 && angle == -1800);
    e.order = SERVO_LE;
    e.sign = SERVO_UNSIGNED;
    e.counts_per_turn = 4096;
    assert(servo_encoder_read(&bus, 7, &e, 1, &count, &angle) == SERVO_FF_OK);
    assert(count == 129 && angle == 113);
    e.counts_per_turn = 0;
    assert(servo_encoder_read(&bus, 7, &e, 0, &count, &angle) == SERVO_FF_INVALID);
    assert(f.calls == 4);
    f.size = 0;
    assert(servo_ff_write(&bus, 7, 42, expected, 2, false) == SERVO_FF_SENT);
}

int main(void)
{
    ping_tests();
    registers();
    different_model();
    puts("OK: echo, PING, read, write, ACK policy, HD guards, alternate ID/order/scale/sign");
}
