/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once
#include "servo_encoder.h"

#ifdef __cplusplus
extern "C" {
#endif

enum {
    HD1910_MODEL = 3,
    HD1910_ID = 5,
    HD1910_BAUD = 6,
    HD1910_ACK = 8,
    HD1910_MIN = 9,
    HD1910_MAX = 11,
    HD1910_RESOLUTION = 30,
    HD1910_MODE = 33,
    HD1910_TORQUE = 40,
    HD1910_GOAL = 42,
    HD1910_LOCK = 55,
    HD1910_POSITION = 56,
    HD1910_SPEED = 58,
    HD1910_VOLTAGE = 62,
    HD1910_TEMP = 63,
    HD1910_STATUS = 64,
    HD1910_ALARM = 65,
    HD1910_MOVING = 66,
    HD1910_REG_COUNT = 71,
    HD1910_COUNTS = 4096,
    HD1910_MAX_MULTI = 28672
};

// One register snapshot per ID. Initialize a fresh instance for each session.
// The application controls when the switch to signed feedback is verified.
typedef struct {
    uint8_t id;
    uint8_t reg[HD1910_REG_COUNT];
    bool multi;
} servo_hd1910_t;

static inline bool hd1910_identified(const servo_hd1910_t *m)
{
    return m && m->id < SERVO_FF_DISCOVERY && m->reg[HD1910_ID] == m->id && m->reg[HD1910_MODEL] == 10 &&
           m->reg[HD1910_MODEL + 1] == 31;
}

static inline int hd1910_word(const servo_hd1910_t *m, unsigned address)
{
    if (!m || address >= HD1910_REG_COUNT - 1) {
        return -1;
    }
    return m->reg[address] | (m->reg[address + 1] << 8);
}

static inline int hd1910_signed(uint16_t bits)
{
    return servo_decode_count(bits, SERVO_SIGN_MAGNITUDE);
}

servo_ff_result_t hd1910_read(servo_ff_t *bus, servo_hd1910_t *m, unsigned addr, size_t count);
// Only torque, position, or a locked temporary upper limit are supported.
// Reads must identify the device before the first write. SENT needs readback.
servo_ff_result_t hd1910_write(servo_ff_t *bus, const servo_hd1910_t *m, unsigned addr, int value);

#ifdef __cplusplus
}
#endif
