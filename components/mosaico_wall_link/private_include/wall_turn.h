/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define WALL_TURN_MOVING_DPS 10.0f
#define WALL_TURN_END_US 500000
#define WALL_TURN_YAW_UNKNOWN INT16_MIN
#define WALL_TURN_BIAS_SAMPLES 15
#define WALL_TURN_BIAS_MAX_DPS 15.0f
#define WALL_TURN_BIAS_SPAN_DPS 3.0f
#define WALL_TURN_REST_DPS 3.0f
#define WALL_TURN_REST_ACCEL_G 0.08f
#define WALL_TURN_BIAS_ALPHA 0.02f
#define WALL_TURN_GRAV_KP 1.5f
#define WALL_TURN_GAP_MAX_S 0.35f
#define WALL_TURN_SAT_DPS 1800.0f
#define WALL_TURN_FLAT_Z_MIN 0.5f

typedef struct {
    bool active;
    float deg;
    int64_t quiet_since_us, last_us;
    int16_t turned;
    bool bias_ready;
    uint8_t cal_n;
    float cal_sum[3], cal_min[3], cal_max[3], g_bias[3], q[4];
    int64_t yaw_last_us;
    uint8_t yaw_epoch;
    bool yaw_valid;
    int16_t yaw_deg;
} wall_turn_t;

static inline float wall_turn_clampf(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }

static inline void wall_turn_quat_from_gravity(float q[4], float ax, float ay, float az, float a_norm)
{
    if (a_norm <= 0.25f) { q[0] = 1.0f; q[1] = q[2] = q[3] = 0.0f; return; }
    const float nx = ax / a_norm, ny = ay / a_norm, nz = az / a_norm;
    if (nz < -0.999f) { q[0] = q[2] = q[3] = 0.0f; q[1] = 1.0f; return; }
    const float w = 1.0f + nz, x = ny, y = -nx, n = sqrtf(w * w + x * x + y * y);
    q[0] = w / n; q[1] = x / n; q[2] = y / n; q[3] = 0.0f;
}

static inline void wall_turn_quat_step(float q[4], float wx, float wy, float wz, float dt)
{
    const float mag = sqrtf(wx * wx + wy * wy + wz * wz), half = 0.5f * mag * dt;
    float dw = 1.0f, dx = 0.5f * wx * dt, dy = 0.5f * wy * dt, dz = 0.5f * wz * dt;
    if (half > 1e-6f) {
        const float s = sinf(half) / mag;
        dw = cosf(half); dx = wx * s; dy = wy * s; dz = wz * s;
    }
    const float w = q[0] * dw - q[1] * dx - q[2] * dy - q[3] * dz;
    const float x = q[0] * dx + q[1] * dw + q[2] * dz - q[3] * dy;
    const float y = q[0] * dy - q[1] * dz + q[2] * dw + q[3] * dx;
    const float z = q[0] * dz + q[1] * dy - q[2] * dx + q[3] * dw;
    const float n = sqrtf(w * w + x * x + y * y + z * z);
    if (n > 1e-6f) { q[0] = w / n; q[1] = x / n; q[2] = y / n; q[3] = z / n; }
}

static inline void wall_turn_step_yaw(wall_turn_t *t, float ax, float ay, float az,
                                      float gx, float gy, float gz, bool moving, int64_t now_us)
{
    const float dt = t->yaw_last_us ? (float)(now_us - t->yaw_last_us) * 1e-6f : 0.0f;
    t->yaw_last_us = now_us;
    const float a_norm = sqrtf(ax * ax + ay * ay + az * az);
    const float raw[3] = { gx, gy, gz };
    if (!t->bias_ready) {
        t->yaw_valid = false;
        t->yaw_deg = WALL_TURN_YAW_UNKNOWN;
        if (moving || fabsf(a_norm - 1.0f) >= WALL_TURN_REST_ACCEL_G ||
            fabsf(gx) >= WALL_TURN_BIAS_MAX_DPS || fabsf(gy) >= WALL_TURN_BIAS_MAX_DPS ||
            fabsf(gz) >= WALL_TURN_BIAS_MAX_DPS) { t->cal_n = 0; return; }
        if (t->cal_n == 0) {
            for (int k = 0; k < 3; ++k) t->cal_sum[k] = t->cal_min[k] = t->cal_max[k] = raw[k];
            t->cal_n = 1;
            return;
        }
        for (int k = 0; k < 3; ++k) {
            t->cal_sum[k] += raw[k];
            if (raw[k] < t->cal_min[k]) t->cal_min[k] = raw[k];
            if (raw[k] > t->cal_max[k]) t->cal_max[k] = raw[k];
            if (t->cal_max[k] - t->cal_min[k] > WALL_TURN_BIAS_SPAN_DPS) { t->cal_n = 0; return; }
        }
        if (++t->cal_n < WALL_TURN_BIAS_SAMPLES) return;
        for (int k = 0; k < 3; ++k) {
            t->g_bias[k] = wall_turn_clampf(t->cal_sum[k] / (float)WALL_TURN_BIAS_SAMPLES,
                                            -WALL_TURN_BIAS_MAX_DPS, WALL_TURN_BIAS_MAX_DPS);
        }
        wall_turn_quat_from_gravity(t->q, ax, ay, az, a_norm);
        t->bias_ready = true;
        t->yaw_epoch = 1;
    } else {
        const float wx = gx - t->g_bias[0], wy = gy - t->g_bias[1], wz = gz - t->g_bias[2];
        const float w_mag = sqrtf(wx * wx + wy * wy + wz * wz);
        const bool sat = fabsf(gx) > WALL_TURN_SAT_DPS || fabsf(gy) > WALL_TURN_SAT_DPS || fabsf(gz) > WALL_TURN_SAT_DPS;
        if (sat || (dt > WALL_TURN_GAP_MAX_S && (moving || w_mag > 5.0f))) {
            wall_turn_quat_from_gravity(t->q, ax, ay, az, a_norm);
            if (++t->yaw_epoch == 0) t->yaw_epoch = 1;
        } else if (dt > 0.0f && dt <= WALL_TURN_GAP_MAX_S) {
            const bool rest = !moving && w_mag < WALL_TURN_REST_DPS && fabsf(a_norm - 1.0f) < WALL_TURN_REST_ACCEL_G;
            float rx = 0.0f, ry = 0.0f, rz = 0.0f;
            if (rest) {
                for (int k = 0; k < 3; ++k) {
                    t->g_bias[k] = wall_turn_clampf(t->g_bias[k] + WALL_TURN_BIAS_ALPHA * (raw[k] - t->g_bias[k]),
                                                    -WALL_TURN_BIAS_MAX_DPS, WALL_TURN_BIAS_MAX_DPS);
                }
            } else {
                const float d2r = 0.0174532925f;
                rx = wx * d2r; ry = wy * d2r; rz = wz * d2r;
            }
            if (a_norm > 0.75f && a_norm < 1.25f) {
                const float anx = ax / a_norm, any = ay / a_norm, anz = az / a_norm;
                const float qw = t->q[0], qx = t->q[1], qy = t->q[2], qz = t->q[3];
                const float vx = 2.0f * (qx * qz - qw * qy), vy = 2.0f * (qy * qz + qw * qx);
                const float vz = 1.0f - 2.0f * (qx * qx + qy * qy);
                rx += WALL_TURN_GRAV_KP * (any * vz - anz * vy);
                ry += WALL_TURN_GRAV_KP * (anz * vx - anx * vz);
                rz += WALL_TURN_GRAV_KP * (anx * vy - any * vx);
            }
            wall_turn_quat_step(t->q, rx, ry, rz, dt);
        }
    }
    if (1.0f - 2.0f * (t->q[1] * t->q[1] + t->q[2] * t->q[2]) > WALL_TURN_FLAT_Z_MIN) {
        int d = (int)lroundf(2.0f * atan2f(t->q[3], t->q[0]) * 57.2957795f) % 360;
        t->yaw_deg = (int16_t)(d < 0 ? d + 360 : d);
        t->yaw_valid = true;
    } else {
        t->yaw_valid = false;
        t->yaw_deg = WALL_TURN_YAW_UNKNOWN;
    }
}

static inline void wall_turn_step(wall_turn_t *t, float gz_dps, bool moving, int64_t now_us)
{
    const float dt = t->last_us ? (float)(now_us - t->last_us) * 1e-6f : 0.0f;
    t->last_us = now_us;
    const bool turning = fabsf(gz_dps) > WALL_TURN_MOVING_DPS;
    if (!t->active) {
        if (!moving && !turning) return;
        t->active = true;
        t->deg = 0.0f;
        t->quiet_since_us = 0;
    }
    if (dt > 0.0f && dt < 0.5f) t->deg += gz_dps * dt;
    if (moving || turning) t->quiet_since_us = 0;
    else if (!t->quiet_since_us) t->quiet_since_us = now_us;
    else if (now_us - t->quiet_since_us >= WALL_TURN_END_US) t->active = false;
    const float d = wall_turn_clampf(t->deg, -32000.0f, 32000.0f);
    t->turned = (int16_t)lroundf(d);
}

#ifdef __cplusplus
}
#endif
