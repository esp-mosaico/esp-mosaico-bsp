/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include "servo_hd1910.h"

servo_ff_result_t hd1910_read(servo_ff_t *bus, servo_hd1910_t *m, unsigned addr, size_t count)
{
    if (!m || addr >= HD1910_REG_COUNT || !count || count > HD1910_REG_COUNT - addr) {
        return SERVO_FF_INVALID;
    }
    return servo_ff_read(bus, m->id, addr, m->reg + addr, count);
}

servo_ff_result_t hd1910_write(servo_ff_t *bus, const servo_hd1910_t *m, unsigned addr, int value)
{
    if (!hd1910_identified(m) || m->reg[HD1910_ACK] > 1) {
        return SERVO_FF_INVALID;
    }
    const int mode = m->reg[HD1910_MODE];
    if (mode != 4 && mode != 0) {
        return SERVO_FF_INVALID;
    }
    size_t width = 2;
    switch (addr) {
    case HD1910_TORQUE:
        if (value != 0 && value != 1) {
            return SERVO_FF_INVALID;
        }
        width = 1;
        break;
    case HD1910_GOAL:
        if (m->multi) {
            if (mode != 4 || hd1910_word(m, HD1910_MIN) || hd1910_word(m, HD1910_MAX) ||
                value < -HD1910_MAX_MULTI || value > HD1910_MAX_MULTI) {
                return SERVO_FF_INVALID;
            }
            if (value < 0) {
                value = 0x8000 | -value;
            }
        } else if (value < 0 || value >= HD1910_COUNTS || value < hd1910_word(m, HD1910_MIN) ||
                   value > hd1910_word(m, HD1910_MAX)) {
            return SERVO_FF_INVALID;
        }
        break;
    case HD1910_MAX:
        // Permit restoring after a lost acknowledgement. Never unlock EEPROM.
        if (mode != 4 || m->reg[HD1910_LOCK] != 1 || m->reg[HD1910_TORQUE] || hd1910_word(m, HD1910_MIN) ||
            (value != 0 && value != HD1910_COUNTS - 1) ||
            (hd1910_word(m, HD1910_MAX) != 0 && hd1910_word(m, HD1910_MAX) != HD1910_COUNTS - 1)) {
            return SERVO_FF_INVALID;
        }
        break;
    default:
        return SERVO_FF_INVALID;
    }
    const uint8_t bytes[] = { (uint8_t)value, (uint8_t)(value >> 8) };
    return servo_ff_write(bus, m->id, addr, bytes, width, m->reg[HD1910_ACK] != 0);
}
