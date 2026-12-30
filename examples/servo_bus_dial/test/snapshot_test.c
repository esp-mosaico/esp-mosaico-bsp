/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include "session.h"
#include <assert.h>
#include <stdio.h>

// Register bytes from the earlier HD-1910-C001 read-only capture (position 256).
// UART framing and echo are synthesized. No writes are implemented.
static const uint8_t snapshot[71] = { 0x03,     0x2e, 0,    0x0a, 0x1f,     1, 0,    0xfd, 1,        0, 0, 0xff,
                                      0x0f,     0x50, 0x64, 0x28, [30] = 1, 0, 0,    4,    [40] = 0, 0, 1, 1,
                                      0xf4,     1,    0,    0,    0xe8,     3, 0x20, 0x28, 0,        0, 0, 1,
                                      [56] = 0, 1,    0,    0,    0,        0, 0x33, 0x1d, 0,        0, 0, 0,
                                      1,        3,    0 };

typedef struct {
    motor_state_t state;
    servo_ff_t bus;
    int requests;
    int model;
} snapshot_t;

static int reply(void *ctx, const uint8_t *tx, size_t n, uint8_t *rx, size_t cap, unsigned timeout)
{
    snapshot_t *f = ctx;
    assert(timeout == 10 && n == 8 && tx[2] == 1 && tx[4] == 2);
    const unsigned addr = tx[5], count = tx[6];
    assert(addr + count <= sizeof(snapshot) && n + count + 6 == cap);
    ++f->requests;
    memcpy(rx, tx, n);
    uint8_t *r = rx + n;
    r[0] = r[1] = 255;
    r[2] = 1;
    r[3] = count + 2;
    r[4] = 0;
    memcpy(r + 5, snapshot + addr, count);
    if (addr == 0) {
        r[5 + 3] = f->model;
    }
    uint8_t sum = 0;
    for (unsigned i = 2; i < count + 5; i++) {
        sum += r[i];
    }
    r[count + 5] = (uint8_t)~sum;
    return (int)cap;
}

static bool fetch(void *ctx, bool write, int addr, int count)
{
    snapshot_t *f = ctx;
    assert(!write);
    return hd1910_read(&f->bus, &f->state.motor, addr, count) == SERVO_FF_OK;
}
static void delay_ms(int delay)
{
    assert(delay == 60);
}

int main(void)
{
    snapshot_t f = { .state = { .motor.id = 1, .min_voltage = 255 }, .model = 10 };
    f.bus = (servo_ff_t){ .exchange = reply, .echo = true, .context = &f };
    motor_link_t link = { &f, fetch, delay_ms, &f.state };
    assert(!strcmp(preflight(&link), "READY"));
    assert(f.requests == 4 && f.state.start == 256 && f.state.min_voltage == 51);
    assert(f.state.motor.reg[HD1910_TEMP] == 29 && f.state.initial_torque == 0);
    const servo_encoder_t encoder = { HD1910_POSITION, SERVO_LE, SERVO_UNSIGNED, HD1910_COUNTS };
    int count, value;
    assert(servo_encoder_read(&f.bus, 1, &encoder, 0, &count, &value) == SERVO_FF_OK);
    assert(count == 256 && value == 225);
    f.model = 11;
    assert(!strcmp(preflight(&link), "CONFIG"));
    assert(hd1910_write(&f.bus, &f.state.motor, HD1910_TORQUE, 1) == SERVO_FF_INVALID);
    assert(f.requests == 8);
    puts("OK: HD-1910-C001 register snapshot replay, mismatched model blocked before TX");
}
