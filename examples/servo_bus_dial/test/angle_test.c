/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include "session.h"
#include "dial.h"
#include <stdio.h>
#include <assert.h>

enum condition {
    NORMAL,
    NO_TOUCH,
    STALL,
    LOST,
    HOT,
    STOP,
    TOO_FAR,
    BAD_RELEASE,
    ONE_STEP_LAG,
    REVERSE,
    LIVE,
    DROP_GOAL,
    DEADBAND
};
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
    if (f.test == DROP_GOAL && value != f.j.start) {
        // TX succeeded without an ACK, but the device ignored the new setpoint.
        return true;
    }
    set16(42, value);
    if (f.test != STALL && f.test != DEADBAND && f.test != ONE_STEP_LAG) {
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
        f.c.target = -1000;
    }
    if (f.test == STOP && f.time >= 80) {
        f.c.stop = true;
    }
    // Change direction twice before either earlier target can settle.
    if (f.test == LIVE && f.time >= 120 && f.c.target == 900) {
        assert(f.last > f.j.start && f.c.reached == INT_MIN);
        f.c.target = -800;
    }
    if (f.test == LIVE && f.time >= 360 && f.c.target == -800) {
        assert(f.last < f.j.start && f.c.reached == INT_MIN);
        f.c.target = 150;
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
static void report(int target_tenths, int pos, int tenths)
{
    if (f.test == DEADBAND) {
        assert(abs(target_tenths) == 1 && pos == f.j.start && tenths == 0);
        assert(word_at(&f.j, HD1910_GOAL) == f.j.start + counts_from_tenths(target_tenths));
    } else {
        assert(target_tenths == tenths);
        assert(pos == f.j.start + counts_from_tenths(target_tenths));
    }
    f.settled++;
}
static const char *run_tenths(enum condition test, int goal)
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
static const char *run(enum condition test, int degrees)
{
    return run_tenths(test, degrees * 10);
}
int main(void)
{
    dial_t dial;
    int angle = -999;
    assert(!dial_grab(&dial, CX, CY, 0));
    assert(!dial_grab(&dial, CX, CY - 127, 0));
    assert(dial_grab(&dial, CX, CY - 128, 0));
    assert(dial_drag(&dial, CX + 60, CY - 104, -7200, 7200, 1, &angle) && angle == 300);
    assert(!dial_drag(&dial, CX, CY - 119, -7200, 7200, 1, &angle));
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
    assert(dial_drag(&dial, CX + 37, CY - 208, -2440, 1130, 10, &angle) && angle == 200);
    assert(dial_drag(&dial, CX - 37, CY - 208, -2440, 1130, 10, &angle) && angle == 0);
    assert(!dial_drag(&dial, CX, CY, -2440, 1130, 10, &angle));
    assert(dial_grab(&dial, CX + 37, CY + 208, 0));
    assert(dial_drag(&dial, CX - 37, CY + 208, -2440, 1130, 10, &angle) && angle == 200);
    assert(!dial_drag(&dial, CX, CY - TRACK_R, -2440, 1130, 10, &angle));
    assert(dial_grab(&dial, CX, CY - TRACK_R, 1080));
    assert(dial_drag(&dial, CX + 37, CY - 208, -2440, 1130, 10, &angle) && angle == 1130);
    assert(dial_drag(&dial, CX, CY - TRACK_R, -2440, 1130, 10, &angle) && angle == 1030);
    // Every tenth maps to a distinct integer count and back, including negatives.
    for (int i = -7200; i <= 7200; i++) {
        assert(angle_tenths(counts_from_tenths(i)) == i);
        if (i > -7200) {
            assert(counts_from_tenths(i) > counts_from_tenths(i - 1));
        }
    }
    assert(counts_from_tenths(7200) == 8192 && counts_from_tenths(-7200) == -8192);
    assert(!strcmp(run_tenths(NORMAL, 1), "TIMEOUT") && f.last == 2794 && f.settled == 1);
    assert(!strcmp(run_tenths(NORMAL, -1), "TIMEOUT") && f.last == 2792 && f.settled == 1);
    assert(!strcmp(run_tenths(TOO_FAR, 1131), "LIMIT") && !f.writes);
    assert(!strcmp(run_tenths(TOO_FAR, -2441), "LIMIT") && !f.writes);
    assert(step_hit(CX, STEP_Y) == STEP_CYCLE);
    assert(step_hit(CX - STEP_X, STEP_Y) == STEP_LESS);
    assert(step_hit(CX + STEP_X, STEP_Y) == STEP_MORE);
    assert(dial_nudge(7199, STEP_MORE, 50, -7200, 7200) == 7200);
    assert(dial_nudge(-7199, STEP_LESS, 5, -7200, 7200) == -7200);
    for (int i = 0; i < STEP_COUNT; ++i) {
        int step = dial_steps[i];
        assert(step > 0);
        assert(dial_grab(&dial, CX, CY - TRACK_R, 3));
        assert(dial_drag(&dial, CX + 1, CY - TRACK_R, -7200, 7200, step, &angle) && angle == 3);
        assert(dial_drag(&dial, CX + 37, CY - 208, -7200, 7200, step, &angle));
        assert(angle > 3 && (angle - 3) % step == 0);
        assert(dial_drag(&dial, CX, CY - TRACK_R, -7200, 7200, step, &angle) && angle == 3);
    }
    for (int sign = -1; sign <= 1; sign += 2) {
        const int start = sign * (ANGLE_MAX_TENTHS - 1);
        const int limit = sign * ANGLE_MAX_TENTHS;
        assert(dial_grab(&dial, CX, CY - TRACK_R, start));
        assert(dial_drag(&dial, CX + sign, CY - TRACK_R, -7200, 7200, 1, &angle));
        assert(!dial.moving && angle == start);
        assert(dial_drag(&dial, CX + sign * 8, CY - TRACK_R, -7200, 7200, 1, &angle));
        assert(dial.moving && angle == limit);
        assert(dial_drag(&dial, CX + sign * 6, CY - TRACK_R, -7200, 7200, 1, &angle));
        assert(abs(angle) < ANGLE_MAX_TENTHS);
        // Identical encoder feedback, different register readback.
        assert(!strcmp(run_tenths(DEADBAND, sign), "TIMEOUT"));
        assert(f.settled == 1 && f.c.reached == sign && f.c.position == f.j.start);
        assert(!strcmp(run_tenths(DROP_GOAL, sign), "WRITE FAIL"));
        assert(!f.settled && f.c.reached == INT_MIN && f.releases == 1 && !f.j.final_torque);
    }
    puts("OK: endpoint drags, immediate reversal, deadband and missing fine writes in both directions");
    puts("OK: 14401 tenth-degree targets, discrete adjustments, preset changes and tap guard");
    assert(!strcmp(run(NO_TOUCH, 0), "TIMEOUT") && !f.writes && !f.releases);
    for (int i = -244; i <= 113; i++) {
        if (i) {
            assert(!strcmp(run(NORMAL, i), "TIMEOUT") && f.settled == 1);
            assert(f.releases == 1 && !f.j.final_torque && f.last == 2793 + counts_from_tenths(10 * i));
        }
    }
    assert(!strcmp(run(ONE_STEP_LAG, 105), "TIMEOUT") && f.settled == 1 && !f.j.final_torque);
    assert(!strcmp(run(ONE_STEP_LAG, -185), "TIMEOUT") && f.settled == 1 && !f.j.final_torque);
    assert(!strcmp(run(TOO_FAR, 114), "LIMIT") && !f.writes);
    assert(!strcmp(run(TOO_FAR, -245), "LIMIT") && !f.writes);
    assert(!strcmp(run(REVERSE, 90), "TIMEOUT") && f.settled == 2 && !f.j.final_torque);
    assert(!strcmp(run(LIVE, 90), "TIMEOUT") && f.settled == 1 && f.releases == 1);
    assert(f.last == f.j.start + counts_from_tenths(10 * 15) && !f.j.final_torque);
    assert(!strcmp(run(STALL, 20), "BLOCKED") && f.releases == 1);
    assert(!strcmp(run(LOST, 30), "READ FAIL") && f.releases == 1);
    assert(!strcmp(run(HOT, 20), "FAULT") && f.releases == 1);
    assert(!strcmp(run(STOP, 40), "STOPPED") && f.releases == 1);
    assert(!strcmp(run(BAD_RELEASE, -20), "NO VERIFY") && f.j.final_torque < 0);
    puts("OK: angular unwrap, bounded targets, live reversal, stall, heat, loss, stop, inactivity & torque");
}
