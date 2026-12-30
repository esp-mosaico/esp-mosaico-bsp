/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include "session.h"
#include <assert.h>
#include <stdio.h>

static struct {
    motor_state_t j;
    servo_ff_t ff;
    servo_control_t c;
    int goals, torque, limits, last, time, goal, settled;
    bool retain_count, jump;
    bool lose_ack, reject, fail_restore, stop, flip;
} fixture;
static int check_frame(void *ctx, const uint8_t *tx, size_t n, uint8_t *rx, size_t cap, unsigned timeout)
{
    (void)ctx;
    (void)rx;
    (void)timeout;
    assert(!cap && n == tx[3] + 4U && tx[2] == 1 && tx[4] == 3);
    uint8_t sum = 0;
    for (size_t i = 2; i < n; ++i) {
        sum += tx[i];
    }
    assert(sum == 255);
    return 0;
}
static void set16(int address, int value)
{
    fixture.j.motor.reg[address] = value;
    fixture.j.motor.reg[address + 1] = value >> 8;
}
static bool exchange(void *ctx, bool write, int addr, int value)
{
    (void)ctx;
    if (!write) {
        return true;
    }
    motor_state_t *j = &fixture.j;
    servo_ff_t *ff = &fixture.ff;
    assert(hd1910_write(ff, &j->motor, addr, value) == SERVO_FF_SENT);
    const uint8_t *tx = ff->tx;
    assert(tx[5] == addr);
    if (addr == 11) {
        assert(j->motor.reg[55] == 1 && j->motor.reg[40] == 0);
        fixture.limits++;
        if (fixture.reject || (fixture.fail_restore && value == 4095)) {
            return false;
        }
        set16(11, value);
        if (value == 0 && fixture.jump) {
            set16(56, 2010);
        }
        if (value == 4095 && !fixture.retain_count) {
            set16(56, fixture.last & 4095);
        }
        return !fixture.lose_ack;
    }
    if (addr == 40) {
        j->motor.reg[40] = value;
        fixture.torque++;
        return true;
    }
    assert(addr == 42 && j->motor.multi);
    assert(abs(value - fixture.last) <= 16);
    int bits = tx[6] + tx[7] * 256;
    assert(hd1910_signed(bits) == value);
    set16(42, bits);
    set16(56, bits);
    fixture.last = value;
    fixture.goals++;
    return true;
}
static uint32_t now(void)
{
    if (fixture.c.phase == SERVO_ACTIVE) {
        fixture.c.target = fixture.goal;
    }
    if (fixture.stop && fixture.time >= 850) {
        fixture.c.stop = true;
    }
    return fixture.time;
}
static void wait_test(int ms)
{
    fixture.time += ms + 10;
    assert(fixture.time < 65000);
}
static void report(int target_tenths, int pos, int tenths)
{
    assert(target_tenths == tenths);
    assert(pos == fixture.j.start + counts_from_tenths(target_tenths));
    fixture.settled++;
    if (fixture.flip && fixture.settled == 1) {
        fixture.goal = -7200;
    }
}
static void setup(int zero)
{
    memset(&fixture, 0, sizeof(fixture));
    motor_state_t *j = &fixture.j;
    fixture.ff.exchange = check_frame;
    j->motor.id = 1;
    j->motor.reg[3] = 10;
    j->motor.reg[4] = 31;
    j->motor.reg[33] = 4;
    j->motor.reg[62] = 50;
    j->motor.reg[63] = 26;
    j->motor.reg[55] = 1;
    j->motor.reg[5] = 1;
    j->motor.reg[30] = 1;
    j->min_voltage = 255;
    set16(11, 4095);
    set16(56, zero);
    fixture.last = zero;
}
static const char *run(bool probe, int goal)
{
    motor_link_t bus = { NULL, exchange, wait_test, &fixture.j };
    angle_io_t io = { now, report };
    fixture.goal = 10 * goal;
    assert(!strcmp(preflight(&bus), "READY"));
    return dial_session(&bus, probe ? NULL : &fixture.c, &io);
}

// Following release the HD-1910 can restore 0..4095 but keep a signed position.
// Replay both directions, including the observed 0x995a after a negative turn.
static void rearm_after_idle(void)
{
    const int starts[] = { -6490, 6182, -1, 4096 };
    for (size_t i = 0; i < sizeof(starts) / sizeof(starts[0]); i++) {
        const int pos = starts[i];
        const int raw = pos < 0 ? 0x8000 | -pos : pos;
        setup(raw);
        fixture.last = pos;
        fixture.retain_count = true;
        set16(42, raw + 1);
        assert(!strcmp(run(false, 0), "TIMEOUT"));
        assert(fixture.c.zero == pos && fixture.c.position == pos && !fixture.goals && !fixture.torque);
        assert(fixture.limits == 2 && word_at(&fixture.j, 11) == 4095 && word_at(&fixture.j, 56) == raw);
        fixture.time = 0;
        fixture.c = (servo_control_t){ 0 };
        assert(!strcmp(run(false, 30), "TIMEOUT"));
        assert(fixture.c.zero == pos && fixture.last == pos + counts_from_tenths(10 * 30) &&
               fixture.settled == 1);
        assert(fixture.limits == 4 && !fixture.j.motor.reg[40] && word_at(&fixture.j, 11) == 4095);
    }
    setup(0x995a);
    fixture.jump = true;
    assert(!strcmp(run(false, 0), "RANGE FAIL") && !fixture.goals && !fixture.torque && fixture.limits == 2);
    for (int fault = 0; fault < 8; ++fault) {
        setup(0x995a);
        uint8_t *r = fixture.j.motor.reg;
        switch (fault) {
        case 0:
            set16(11, 3000);
            break;
        case 1:
            r[55] = 0;
            break;
        case 2:
            r[40] = 1;
            break;
        case 3:
            r[63] = 65;
            break;
        case 4:
            r[65] = 1;
            break;
        case 5:
            r[62] = 35;
            break;
        case 6:
            set16(56, 0xffff);
            break;
        case 7:
            r[66] = 1;
            break;
        }
        motor_link_t bus = { NULL, exchange, wait_test, &fixture.j };
        assert(strcmp(preflight(&bus), "READY") && !fixture.limits && !fixture.goals && !fixture.torque);
    }
    puts("OK: re-arm after idle with retained signed feedback, continuity and fault guards");
}

int main(void)
{
    rearm_after_idle();
    setup(1980);
    assert(!strcmp(run(true, 0), "RANGE OK"));
    assert(fixture.limits == 2 && !fixture.goals && !fixture.torque);
    assert(hd1910_signed(0x9001) == -4097 && hd1910_signed(0x1001) == 4097);
    for (int zero = 0; zero <= 4095; zero += 455) {
        for (int target = -720; target <= 720; target++) {
            setup(zero);
            assert(!strcmp(run(false, target), "TIMEOUT"));
            assert(fixture.c.position == zero + counts_from_tenths(10 * target));
            assert(!fixture.j.motor.reg[40] && fixture.j.motor.reg[55] && word_at(&fixture.j, 11) == 4095);
            assert(fixture.limits == 2 && fixture.settled == (target != 0));
        }
    }
    setup(1980);
    fixture.c.stop = true;
    assert(!strcmp(run(false, 90), "STOPPED") && !fixture.limits && !fixture.goals && !fixture.torque);
    setup(1980);
    fixture.flip = true;
    assert(!strcmp(run(false, 720), "TIMEOUT") && fixture.settled == 2);
    assert(fixture.c.position == 1980 - 8192 && fixture.time >= 60000);
    setup(1980);
    fixture.lose_ack = true;
    assert(!strcmp(run(true, 0), "RANGE FAIL") && !fixture.goals && word_at(&fixture.j, 11) == 4095);
    setup(1980);
    fixture.reject = true;
    assert(!strcmp(run(false, 200), "RANGE FAIL") && !fixture.goals);
    setup(1980);
    fixture.j.motor.reg[55] = 0;
    assert(!strcmp(run(false, 200), "RANGE FAIL") && !fixture.limits);
    setup(1980);
    set16(11, 3000);
    assert(!strcmp(run(true, 0), "CUSTOM") && !fixture.limits);
    setup(1980);
    fixture.fail_restore = true;
    assert(!strcmp(run(true, 0), "RESTORE"));
    setup(1980);
    fixture.stop = true;
    assert(!strcmp(run(false, 270), "STOPPED"));
    assert(fixture.last > 1980 && fixture.last < 1980 + 3072 && !fixture.j.motor.reg[40] && fixture.limits == 2);
    setup(1980);
    assert(!strcmp(run(false, 721), "LIMIT") && !fixture.goals);
    puts("OK: 14410 signed moves, no-motion probe, custom bounds, lock, lost ACK, stop, restore");
}
