/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include "session.h"

static inline bool feedback(motor_link_t *bus)
{
    motor_state_t *state = bus->state;
    if (!bus->transfer(bus->context, false, HD1910_TORQUE, 31)) {
        return false;
    }
    if (state->motor.reg[HD1910_VOLTAGE] < state->min_voltage) {
        state->min_voltage = state->motor.reg[HD1910_VOLTAGE];
    }
    return true;
}

static inline bool telemetry_ok(const motor_state_t *state)
{
    const uint8_t *r = state->motor.reg;
    return !r[HD1910_STATUS] && !r[HD1910_ALARM] && r[HD1910_VOLTAGE] >= 40 && r[HD1910_VOLTAGE] <= 84 &&
           r[HD1910_TEMP] < 60;
}

static inline bool healthy(const motor_state_t *state)
{
    return telemetry_ok(state) && abs(encoder_at(state, HD1910_POSITION)) <=
                                      (state->motor.multi ? HD1910_MAX_MULTI : (HD1910_COUNTS - 1));
}

// With torque off, restoring the factory bounds can leave a signed multi-turn
// position in RAM. Only use it as a reference for the next range verification.
// Do not mark the motor multi-turn or use this exception for motion commands.
static inline bool retained_sample(const motor_state_t *state)
{
    const uint8_t *r = state->motor.reg;
    const int raw = word_at(state, HD1910_POSITION);
    return raw >= HD1910_COUNTS && raw != 0x8000 && abs(hd1910_signed(raw)) <= HD1910_MAX_MULTI &&
           hd1910_identified(&state->motor) && r[HD1910_MODE] == 4 && r[HD1910_LOCK] == 1 &&
           !word_at(state, HD1910_MIN) && word_at(state, HD1910_MAX) == HD1910_COUNTS - 1 && !r[HD1910_TORQUE] &&
           !(r[HD1910_MOVING] & 1) && (word_at(state, HD1910_SPEED) & 32767) <= 10 && telemetry_ok(state);
}

// Read twice before any write. Require a stationary HD-1910-C001 in position mode.
const char *preflight(motor_link_t *bus)
{
    motor_state_t *state = bus->state;
    const uint8_t *r = state->motor.reg;
    if (!bus->transfer(bus->context, false, 0, 16) || !bus->transfer(bus->context, false, HD1910_RESOLUTION, 4) ||
        !feedback(bus)) {
        return "READ FAIL";
    }
    if (r[2] || !hd1910_identified(&state->motor) || r[HD1910_BAUD] || r[HD1910_ACK] > 1 ||
        r[HD1910_RESOLUTION] != 1 || r[HD1910_MODE] != 4) {
        return "CONFIG";
    }
    const int lo = word_at(state, HD1910_MIN), hi = word_at(state, HD1910_MAX);
    state->motor.multi = !lo && !hi;
    const bool retained = retained_sample(state);
    if (!retained && !healthy(state)) {
        return "FAULT";
    }
    if (r[HD1910_TORQUE]) {
        return "BUSY";
    }
    const int first =
        retained ? hd1910_signed(word_at(state, HD1910_POSITION)) : encoder_at(state, HD1910_POSITION);
    bus->pause_ms(60);
    if (!feedback(bus)) {
        return "READ FAIL";
    }
    state->end = state->start = encoder_at(state, HD1910_POSITION);
    state->initial_torque = state->final_torque = r[HD1910_TORQUE];
    if (retained) {
        if (!retained_sample(state)) {
            return "LIMIT";
        }
        state->end = state->start = hd1910_signed(word_at(state, HD1910_POSITION));
    } else if (!healthy(state)) {
        return "FAULT";
    }
    if (!retained && !state->motor.multi &&
        (lo >= hi || hi >= HD1910_COUNTS || state->start < lo || state->start > hi)) {
        return "LIMIT";
    }
    if (abs(first - state->start) > 4 || (r[HD1910_MOVING] & 1) || (word_at(state, HD1910_SPEED) & 32767) > 10 ||
        r[HD1910_TORQUE]) {
        return "BUSY";
    }
    return "READY";
}

// Custom single-turn limits are never widened.
static inline int extent(int space)
{
    const int target_tenths = (space > 16 ? space - 16 : 0) * 3600 / HD1910_COUNTS;
    return target_tenths > ANGLE_MAX_TENTHS ? ANGLE_MAX_TENTHS : target_tenths;
}

static inline bool angle_release(motor_link_t *bus)
{
    for (int i = 0; i < 2; i++) {
        bus->transfer(bus->context, true, HD1910_TORQUE, 0);
        bus->pause_ms(30);
        if (feedback(bus) && !bus->state->motor.reg[HD1910_TORQUE]) {
            bus->state->final_torque = 0;
            bus->state->end = encoder_at(bus->state, HD1910_POSITION);
            return true;
        }
    }
    bus->state->end = bus->state->final_torque = -1;
    return false;
}

static inline bool engage_at_zero(motor_link_t *bus, servo_control_t *c)
{
    motor_state_t *state = bus->state;
    // Never energize an old target. Some firmware energizes on the goal write.
    state->attempted = true;
    if (!bus->transfer(bus->context, true, HD1910_GOAL, c->zero) || !feedback(bus) || !healthy(state) ||
        encoder_at(state, HD1910_GOAL) != c->zero || atomic_load(&c->stop)) {
        return false;
    }
    if (!state->motor.reg[HD1910_TORQUE] && !bus->transfer(bus->context, true, HD1910_TORQUE, 1)) {
        return false;
    }
    return feedback(bus) && healthy(state) && state->motor.reg[HD1910_TORQUE] == 1;
}

// Sample the newest target each iteration. Intermediate touches are not queued.
// The bounded step and feedback checks still apply during a drag or a reversal.
const char *angle_follow(motor_link_t *bus, servo_control_t *c, const angle_io_t *io)
{
    motor_state_t *state = bus->state;
    if (!hd1910_identified(&state->motor) || state->motor.reg[HD1910_MODE] != 4) {
        return "CONFIG";
    }
    if (state->initial_torque) {
        return "BUSY";
    }
    if (atomic_load(&c->stop)) {
        return "STOPPED";
    }
    c->zero = state->start;
    if (state->motor.multi) {
        if (abs(c->zero) > HD1910_MAX_MULTI - counts_from_tenths(ANGLE_MAX_TENTHS)) {
            return "LIMIT";
        }
        c->low = -ANGLE_MAX_TENTHS;
        c->high = ANGLE_MAX_TENTHS;
    } else {
        c->low = -extent(c->zero - word_at(state, HD1910_MIN));
        c->high = extent(word_at(state, HD1910_MAX) - c->zero);
    }
    if (c->low == c->high) {
        return "LIMIT";
    }
    atomic_store(&c->position, c->zero);
    atomic_store(&c->remaining, IDLE_SECONDS);
    uint32_t changed = io->ms(), lag_start = changed, last_step = changed;
    int desired = 0, command = c->zero, anchor = c->zero;
    bool reported = true, lagging = false;
    const char *label = "STOPPED";
    atomic_store(&c->phase, SERVO_ACTIVE);
    while (!atomic_load(&c->stop)) {
        const uint32_t now = io->ms();
        const int target_tenths = atomic_load(&c->target);
        if (target_tenths < c->low || target_tenths > c->high) {
            label = "LIMIT";
            break;
        }
        if (target_tenths != desired) {
            desired = target_tenths;
            atomic_store(&c->reached, INT_MIN);
            changed = now;
            reported = false;
        }
        const uint32_t idle = now - changed;
        if (idle >= IDLE_SECONDS * 1000U) {
            label = "TIMEOUT";
            break;
        }
        atomic_store(&c->remaining, IDLE_SECONDS - idle / 1000U);
        if (!feedback(bus)) {
            label = "READ FAIL";
            break;
        }
        const int pos = encoder_at(state, HD1910_POSITION);
        state->end = pos;
        atomic_store(&c->position, pos);
        if (!healthy(state) || state->motor.reg[HD1910_TORQUE] != (state->attempted ? 1 : 0)) {
            label = "FAULT";
            break;
        }
        const int error = abs(pos - command);
        if (!state->attempted && error > 8) {
            label = "MOVED";
            break;
        }
        // A moving servo may consistently be a step behind. Reset the stall
        // timer on actual progress toward the command, never on a new target.
        if (error > 54) {
            label = "BLOCKED";
            break;
        }
        if (error <= 12) {
            lagging = false;
        } else if (!lagging || abs(command - anchor) >= error + 5) {
            lagging = true;
            lag_start = now;
            anchor = pos;
        } else if (now - lag_start >= 450U) {
            label = "BLOCKED";
            break;
        }
        const int goal = c->zero + counts_from_tenths(desired);
        if (goal != command) {
            if (atomic_load(&c->stop)) {
                break;
            }
            if (!state->attempted) {
                if (!engage_at_zero(bus, c)) {
                    label = "WRITE FAIL";
                    break;
                }
                atomic_store(&c->energized, true);
            }
            const int delta = goal - command;
            // At most 16 counts per iteration. Allow a lagging
            // servo to catch up instead of extending its position error.
            if (error <= 24) {
                const int next = command + (delta > 16 ? 16 : delta < -16 ? -16 : delta);
                if (atomic_load(&c->stop)) {
                    break;
                }
                if (!bus->transfer(bus->context, true, HD1910_GOAL, next)) {
                    label = "WRITE FAIL";
                    break;
                }
                last_step = now;
                command = next;
            }
        } else if (!reported && error <= 12 && now - last_step >= 120U &&
                   (word_at(state, HD1910_SPEED) & 32767) <= 10) {
            // A lost fine adjustment can fit inside the encoder tolerance. The
            // same feedback frame contains the accepted goal, even without a write ACK.
            if (encoder_at(state, HD1910_GOAL) != command) {
                label = "WRITE FAIL";
                break;
            }
            // Start the hold timeout at arrival, even after a long traverse.
            changed = now;
            atomic_store(&c->reached, desired);
            if (io->report) {
                io->report(desired, pos, angle_tenths(pos - c->zero));
            }
            reported = true;
        }
        bus->pause_ms(goal == command && error <= 6 ? 30 : 10);
    }
    if (state->attempted && !angle_release(bus)) {
        label = "NO VERIFY";
    }
    atomic_store(&c->position, state->final_torque < 0 ? INT_MIN : state->end);
    atomic_store(&c->energized, state->final_torque != 0);
    return label;
}

// The lock at 55 must stay set. Never unlock, recalibrate, or save parameters.
// Only the factory upper bound changes, only with verified torque off.
static inline bool read_limits(motor_link_t *bus)
{
    return bus->transfer(bus->context, false, HD1910_MIN, 4) && feedback(bus);
}

static inline bool restore_single_turn(motor_link_t *bus)
{
    motor_state_t *state = bus->state;
    for (int i = 0; i < 2; i++) {
        if (!read_limits(bus) || state->motor.reg[HD1910_TORQUE] || state->motor.reg[HD1910_LOCK] != 1 ||
            word_at(state, HD1910_MIN)) {
            continue;
        }
        if (word_at(state, HD1910_MAX) == 0) {
            bus->transfer(bus->context, true, HD1910_MAX, (HD1910_COUNTS - 1));
            bus->pause_ms(20);
            if (!read_limits(bus)) {
                continue;
            }
        }
        if (!word_at(state, HD1910_MIN) && word_at(state, HD1910_MAX) == (HD1910_COUNTS - 1) &&
            !state->motor.reg[HD1910_TORQUE] && state->motor.reg[HD1910_LOCK] == 1) {
            state->motor.multi = false;
            return true;
        }
    }
    return false;
}

// With a NULL control this is a stationary round-trip check. The only writes
// permitted on that path are 11=0 and 11=(HD1910_COUNTS-1). Always try to undo after lost ACK.
const char *dial_session(motor_link_t *bus, servo_control_t *c, const angle_io_t *io)
{
    motor_state_t *state = bus->state;
    if (!hd1910_identified(&state->motor) || state->motor.reg[HD1910_MODE] != 4) {
        return "CONFIG";
    }
    if (state->initial_torque || state->motor.reg[HD1910_TORQUE]) {
        return "BUSY";
    }
    if (c && atomic_load(&c->stop)) {
        return "STOPPED";
    }
    if (state->motor.multi) {
        return c ? angle_follow(bus, c, io) : "ALREADY MULTI";
    }
    if (word_at(state, HD1910_MIN) || word_at(state, HD1910_MAX) != (HD1910_COUNTS - 1)) {
        return c ? angle_follow(bus, c, io) : "CUSTOM";
    }
    if (state->motor.reg[HD1910_LOCK] != 1) {
        return "RANGE FAIL";
    }
    const int previous = state->start;
    const char *result = "RANGE FAIL";
    const bool sent = bus->transfer(bus->context, true, HD1910_MAX, 0);
    bus->pause_ms(20);
    if (sent && read_limits(bus) && !word_at(state, HD1910_MIN) && !word_at(state, HD1910_MAX) &&
        state->motor.reg[HD1910_LOCK] == 1 && !state->motor.reg[HD1910_TORQUE]) {
        state->motor.multi = true;
        int start = encoder_at(state, HD1910_POSITION);
        int delta = abs(start - previous) % HD1910_COUNTS;
        if (healthy(state) && (delta <= 5 || delta >= HD1910_COUNTS - 5) &&
            (word_at(state, HD1910_SPEED) & 32767) <= 10 &&
            abs(start) <= HD1910_MAX_MULTI - counts_from_tenths(ANGLE_MAX_TENTHS)) {
            state->start = state->end = start;
            result = c ? angle_follow(bus, c, io) : "RANGE OK";
        }
    }
    if (!restore_single_turn(bus)) {
        return state->final_torque < 0 ? "NO VERIFY" : "RESTORE";
    }
    return result;
}
