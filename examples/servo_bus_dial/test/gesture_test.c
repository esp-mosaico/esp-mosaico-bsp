/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */
#include "gesture.h"
#include <assert.h>
#include <stdio.h>

int main(void)
{
    pointer_t p = { 0 };
    servo_control_t c = { .phase = SERVO_IDLE, .low = -720, .high = 720 };
    pointer_down(&p, &c, CX, CY, 10);
    assert(!pointer_up(&p, &c, 1009));
    pointer_down(&p, &c, CX, CY, 0);
    pointer_move(&p, &c, CX, 30);
    assert(!pointer_up(&p, &c, 1100));
    pointer_down(&p, &c, CX, CY, 40);
    assert(pointer_up(&p, &c, 1040));
    assert(c.phase == SERVO_CHECK && !c.stop && !c.target);
    c.phase = SERVO_ACTIVE;
    pointer_down(&p, &c, CX, 30, 0);
    pointer_move(&p, &c, CX + 105, CY - 182);
    assert(c.target == 30);
    pointer_move(&p, &c, CX + 182, CY - 105);
    assert(c.target == 60);
    pointer_move(&p, &c, CX + 105, CY - 182);
    assert(c.target == 30);
    pointer_move(&p, &c, CX, CY);
    assert(!pointer_up(&p, &c, 0) && c.target == 30);
    pointer_down(&p, &c, CX, 30, 0);
    assert(!pointer_up(&p, &c, 0) && c.target == 30);
    pointer_down(&p, &c, CX, 30, 0);
    pointer_move(&p, &c, CX - 105, CY - 182);
    assert(c.target == 0);
    pointer_move(&p, &c, CX, 30);
    assert(c.target == 30 && !pointer_up(&p, &c, 0) && c.target == 30);
    pointer_down(&p, &c, HOME_X, CONTROL_Y, 0);
    assert(!pointer_up(&p, &c, 0) && c.target == 30);
    c.reached = 30;
    pointer_down(&p, &c, HOME_X, CONTROL_Y, 0);
    assert(c.target == 30 && !pointer_up(&p, &c, 0) && !c.target);
    pointer_down(&p, &c, STOP_X, CONTROL_Y, 0);
    assert(c.stop);
    pointer_down(&p, &c, CX, 30, 0);
    pointer_move(&p, &c, CX + 105, CY - 182);
    assert(c.target == 0);
    puts("OK: hold, cancel, live drag, reversal, re-grab, tap, home and immediate stop");
}
