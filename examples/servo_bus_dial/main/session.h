/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once
#include "servo_hd1910.h"
#include "servo_control.h"
#include <limits.h>
#include <string.h>
#include <stdlib.h>

typedef struct {
    servo_hd1910_t motor;
    int start, end, initial_torque, final_torque, min_voltage;
    bool attempted;
} motor_state_t;

static inline int word_at(const motor_state_t *state, int addr)
{
    return hd1910_word(&state->motor, addr);
}

static inline int encoder_at(const motor_state_t *state, int addr)
{
    return state->motor.multi ? hd1910_signed(word_at(state, addr)) : word_at(state, addr);
}

// Drivers supply a single transaction, and a pause outside the critical section.
typedef bool (*transfer_fn)(void *, bool, int, int);
typedef void (*pause_fn)(int);
typedef struct {
    void *context;
    transfer_fn transfer;
    pause_fn pause_ms;
    motor_state_t *state;
} motor_link_t;

typedef struct {
    uint32_t (*ms)(void);
    void (*report)(int target_tenths, int counts, int measured_tenths);
} angle_io_t;

// Called by the single transport owner. Only preflight is read-only.
const char *preflight(motor_link_t *bus);
const char *dial_session(motor_link_t *bus, servo_control_t *c, const angle_io_t *io);
const char *angle_follow(motor_link_t *bus, servo_control_t *c, const angle_io_t *io);
