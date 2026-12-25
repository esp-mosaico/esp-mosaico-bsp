/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include "session.h"
#include "dial.h"
#include <stdio.h>
#include <assert.h>

enum condition { NORMAL, NO_TOUCH, STALL, LOST, HOT, STOP, TOO_FAR, BAD_RELEASE, ONE_STEP_LAG, REVERSE, LIVE };
static struct {
    servo_control_t c;
    motor_state_t j;
    int time, last, goal, writes, releases, settled;
    enum condition test;
} f;
static void set16(int address, int value)
{
    f.j.motor.reg[address] = value;
    f.j.motor.reg[address + 1] = value >> 8;
}
static bool exchange(void *ctx, bool write, int addr, int value)
{
    (void)ctx;
    if (!write) {
        if (f.test == HOT && f.writes > 3) {
            f.j.motor.reg[63] = 65;
        }
        return !(f.test == LOST && f.writes > 3 && f.releases == 0);
    }
    if (addr == 40) {
        if (!value) {
            f.releases++;
            if (f.test == BAD_RELEASE) {
                return false;
            }
        }
        f.j.motor.reg[40] = value;
        return true;
    }
    assert(addr == 42 && value >= 0 && value <= 4095);
    assert(abs(value - f.last) <= 16);
    set16(42, value);
    if (f.test != STALL && f.test != ONE_STEP_LAG) {
        set16(56, value);
    }
    f.last = value;
    f.writes++;
    return true;
}
static uint32_t now(void)
{
    if (f.time == 0) {
        f.c.target = f.goal;
    }
    if (f.test == REVERSE && f.time >= 2300) {
        f.c.target = -100;
    }
    if (f.test == STOP && f.time >= 80) {
        f.c.stop = true;
    }
    // Change direction twice before either earlier target can settle.
    if (f.test == LIVE && f.time >= 120 && f.c.target == 90) {
        assert(f.last > f.j.start && f.c.reached == INT_MIN);
        f.c.target = -80;
    }
    if (f.test == LIVE && f.time >= 360 && f.c.target == -80) {
        assert(f.last < f.j.start && f.c.reached == INT_MIN);
        f.c.target = 15;
    }
    return f.time;
}
static void pause_test(int ms)
{
    if (f.test == ONE_STEP_LAG) {
        // In motion each sample reports the previous command for exactly one tick.
        static int pending;
        if (!f.time) {
            pending = f.j.start;
        }
        set16(56, pending);
        pending = f.last;
    }
    f.time += ms + 10;
    assert(f.time < 37000); // Two moves, then a 30 s hold from final arrival.
}
static void report(int degrees, int pos, int tenths)
{
    assert(abs(degrees * 10 - tenths) <= 1);
    assert(pos == f.j.start + angle_counts(degrees));
    f.settled++;
}
static const char *run(enum condition test, int goal)
{
    memset(&f, 0, sizeof(f));
    f.j.motor.id = 1;
    f.j.motor.reg[5] = 1;
    f.j.motor.reg[3] = 10;
    f.j.motor.reg[4] = 31;
    f.j.motor.reg[33] = 4;
    f.j.motor.reg[62] = 48;
    f.j.motor.reg[63] = 26;
    set16(9, 0);
    set16(11, 4095);
    set16(56, 2793);
    f.j.start = f.last = 2793;
    f.test = test;
    f.goal = goal;
    motor_link_t bus = { NULL, exchange, pause_test, &f.j };
    angle_io_t api = { now, report };
    return angle_follow(&bus, &f.c, &api);
}
int main(void)
{
    dial_t dial;
    int angle = -999;
    assert(!dial_grab(&dial, CX, CY, 0));
    assert(!dial_grab(&dial, CX, CY - 127, 0));
    assert(dial_grab(&dial, CX, CY - 128, 0));
    assert(dial_drag(&dial, CX + 60, CY - 104, -720, 720, &angle) && angle == 30);
    assert(!dial_drag(&dial, CX, CY - 119, -720, 720, &angle));
    assert(dial_grab(&dial, CX + 234, CY, 0));
    assert(!dial_grab(&dial, CX + 235, CY, 0));
    for (int y = 0; y < 480; y++) {
        for (int x = 0; x < 480; x++) {
            if (in_control(x, y, HOME_X) || in_control(x, y, STOP_X)) {
                assert(!dial_grab(&dial, x, y, 0));
                int dx = x < 60 ? 60 - x : x > 420 ? x - 420 : 0, dy = y > 420 ? y - 420 : 0;
                assert(dx * dx + dy * dy <= 60 * 60);
            }
        }
    }
    assert(dial_grab(&dial, CX - 37, CY - 208, 0));
    assert(dial_drag(&dial, CX + 37, CY - 208, -244, 113, &angle) && angle == 20);
    assert(dial_drag(&dial, CX - 37, CY - 208, -244, 113, &angle) && angle == 0);
    assert(!dial_drag(&dial, CX, CY, -244, 113, &angle));
    assert(dial_grab(&dial, CX + 37, CY + 208, 0));
    assert(dial_drag(&dial, CX - 37, CY + 208, -244, 113, &angle) && angle == 20);
    assert(!dial_drag(&dial, CX, CY - TRACK_R, -244, 113, &angle));
    assert(dial_grab(&dial, CX, CY - TRACK_R, 108));
    assert(dial_drag(&dial, CX + 37, CY - 208, -244, 113, &angle) && angle == 113);
    assert(dial_drag(&dial, CX, CY - TRACK_R, -244, 113, &angle) && angle == 103);
    for (int i = -359; i <= 359; i++) {
        assert(abs(angle_tenths(angle_counts(i)) - 10 * i) <= 1);
    }
    assert(!strcmp(run(NO_TOUCH, 0), "TIMEOUT") && !f.writes && !f.releases);
    for (int i = -244; i <= 113; i++) {
        if (i) {
            assert(!strcmp(run(NORMAL, i), "TIMEOUT") && f.settled == 1);
            assert(f.releases == 1 && !f.j.final_torque && f.last == 2793 + angle_counts(i));
        }
    }
    assert(!strcmp(run(ONE_STEP_LAG, 105), "TIMEOUT") && f.settled == 1 && !f.j.final_torque);
    assert(!strcmp(run(ONE_STEP_LAG, -185), "TIMEOUT") && f.settled == 1 && !f.j.final_torque);
    assert(!strcmp(run(TOO_FAR, 114), "LIMIT") && !f.writes);
    assert(!strcmp(run(TOO_FAR, -245), "LIMIT") && !f.writes);
    assert(!strcmp(run(REVERSE, 90), "TIMEOUT") && f.settled == 2 && !f.j.final_torque);
    assert(!strcmp(run(LIVE, 90), "TIMEOUT") && f.settled == 1 && f.releases == 1);
    assert(f.last == f.j.start + angle_counts(15) && !f.j.final_torque);
    assert(!strcmp(run(STALL, 20), "BLOCKED") && f.releases == 1);
    assert(!strcmp(run(LOST, 30), "READ FAIL") && f.releases == 1);
    assert(!strcmp(run(HOT, 20), "FAULT") && f.releases == 1);
    assert(!strcmp(run(STOP, 40), "STOPPED") && f.releases == 1);
    assert(!strcmp(run(BAD_RELEASE, -20), "NO VERIFY") && f.j.final_torque < 0);
    puts("OK: angular unwrap, bounded targets, live reversal, stall, heat, loss, stop, inactivity & torque");
}
