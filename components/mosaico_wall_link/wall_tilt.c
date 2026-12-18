/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "wall_tilt.h"
#include <math.h>
#include <string.h>

#define PI_F 3.14159265f
#define NO_CANDIDATE 0xFEU

void wall_tilt_init(wall_tilt_t *tilt)
{
    memset(tilt, 0, sizeof(*tilt));
    tilt->up = WALL_UP_FLAT;
    tilt->candidate = NO_CANDIDATE;
}

void wall_tilt_mute(wall_tilt_t *tilt, int64_t until_us)
{
    const int64_t end = until_us + WALL_TILT_MUTE_TAIL_US;
    if (end > tilt->mute_until_us) tilt->mute_until_us = end;
}

static uint8_t classify_axis(float gx, float gy)
{
    float angle = atan2f(gx, gy) * (180.0f / PI_F);
    if (angle < 0.0f) angle += 360.0f;
    const int q = (int)floorf(angle / 90.0f + 0.5f) % 4;
    float delta = fabsf(angle - (float)q * 90.0f);
    if (delta > 180.0f) delta = 360.0f - delta;
    return delta <= WALL_TILT_AXIS_DEG ? (uint8_t)q : NO_CANDIDATE;
}

uint8_t wall_tilt_classify(float gx, float gy)
{
    return hypotf(gx, gy) < WALL_TILT_FLAT_G ? WALL_UP_FLAT : classify_axis(gx, gy);
}

uint8_t wall_tilt_hint(const wall_tilt_t *tilt)
{
    if (!tilt || !tilt->have_gravity || tilt->strength < WALL_TILT_HINT_MIN_G) return WALL_UP_FLAT;
    const uint8_t q = classify_axis(tilt->g[0], tilt->g[1]);
    return q < 4 ? q : WALL_UP_FLAT;
}

bool wall_tilt_update(wall_tilt_t *tilt, float ax, float ay, float az, float gyro_dps, int64_t now_us)
{
    if (!isfinite(ax) || !isfinite(ay) || !isfinite(az) || !isfinite(gyro_dps)) return false;
    if (tilt->have_gravity && (now_us <= tilt->last_us || now_us - tilt->last_us > WALL_TILT_GAP_US)) {
        tilt->have_gravity = false;
    }
    const float a[3] = { ax, ay, az };
    float dt = WALL_TILT_DT_MAX_S;
    if (!tilt->have_gravity) {
        memcpy(tilt->g, a, sizeof(a));
        tilt->have_gravity = true;
    } else {
        dt = (float)(now_us - tilt->last_us) * 1e-6f;
        dt = dt < WALL_TILT_DT_MIN_S ? WALL_TILT_DT_MIN_S : (dt > WALL_TILT_DT_MAX_S ? WALL_TILT_DT_MAX_S : dt);
    }
    tilt->last_us = now_us;
    const float alpha = 1.0f - expf(-dt / WALL_TILT_TAU_S);
    float dyn2 = 0.0f;
    for (int i = 0; i < 3; ++i) {
        tilt->g[i] += (a[i] - tilt->g[i]) * alpha;
        const float d = a[i] - tilt->g[i];
        dyn2 += d * d;
    }
    tilt->strength = hypotf(tilt->g[0], tilt->g[1]);
    if (now_us < tilt->mute_until_us) { tilt->candidate = NO_CANDIDATE; return false; }
    const float norm = sqrtf(ax * ax + ay * ay + az * az);
    const bool still = sqrtf(dyn2) < WALL_TILT_STILL_DYN_G && gyro_dps < WALL_TILT_STILL_DPS &&
                       norm > WALL_TILT_NORM_MIN_G && norm < WALL_TILT_NORM_MAX_G;
    uint8_t reading = NO_CANDIDATE;
    if (still) {
        if (tilt->up == WALL_UP_FLAT) {
            reading = tilt->strength < WALL_TILT_LEAVE_FLAT_G ? WALL_UP_FLAT : classify_axis(tilt->g[0], tilt->g[1]);
        } else if (tilt->strength < WALL_TILT_ENTER_FLAT_G) {
            reading = WALL_UP_FLAT;
        } else if (tilt->strength >= WALL_TILT_FLAT_G) {
            reading = classify_axis(tilt->g[0], tilt->g[1]);
        }
    }
    if (reading == NO_CANDIDATE || reading == tilt->up) { tilt->candidate = NO_CANDIDATE; return false; }
    if (reading != tilt->candidate) { tilt->candidate = reading; tilt->candidate_us = now_us; return false; }
    if (now_us - tilt->candidate_us < WALL_TILT_HOLD_US) return false;
    tilt->up = reading;
    tilt->candidate = NO_CANDIDATE;
    return true;
}
