/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
static void tilt_sample(wall_link_handle_t link, float ax, float ay, float az, float gyro_dps)
{
    const int64_t now = esp_timer_get_time();
    const int64_t buzz = __atomic_load_n(&link->buzz_until_us, __ATOMIC_ACQUIRE);
    if (buzz > now) wall_tilt_mute(&link->tilt, buzz);
    const bool changed = wall_tilt_update(&link->tilt, ax, ay, az, gyro_dps, now);
    if (link->tilt.have_gravity) {
        const uint32_t seq = __atomic_load_n(&link->gravity_seq, __ATOMIC_RELAXED);
        __atomic_store_n(&link->gravity_seq, seq + 1U, __ATOMIC_RELEASE);
        __atomic_thread_fence(__ATOMIC_RELEASE);
        for (int k = 0; k < 3; ++k) {
            __atomic_store_n(&link->gravity_mg[k], (int32_t)lroundf(link->tilt.g[k] * 1000.0f), __ATOMIC_RELAXED);
        }
        __atomic_store_n(&link->gravity_valid, 1, __ATOMIC_RELAXED);
        __atomic_store_n(&link->gravity_seq, seq + 2U, __ATOMIC_RELEASE);
    }
    if (!changed) return;
    const float st = link->tilt.strength;
    ESP_LOGI(TAG, "tilt: ax=%.2f ay=%.2f az=%.2f up=%s strength=%.2f", (double)ax, (double)ay, (double)az,
             wall_orient_name(link->tilt.up), (double)st);
    const wall_link_evt_t evt = {
        .type = WALL_LINK_EVT_TILT, .value = link->tilt.up, .aux = (uint8_t)(st >= 2.55f ? 255 : (int)(st * 100.0f)),
    };
    post(link, &evt);
}

static uint8_t motion_sample(wall_link_handle_t link)
{
    float ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0;
    bool imu_read = false;
    if (wall_sensor_bus_lock(50)) {
        imu_read = bsp_imu_get_accel(&ax, &ay, &az) == ESP_OK && bsp_imu_get_gyro(&gx, &gy, &gz) == ESP_OK;
        wall_sensor_bus_unlock();
    }
    if (imu_read) {
#if CONFIG_WALL_LINK_IMU_FLIP_X
        ax = -ax; gy = -gy; gz = -gz;
#endif
        const float lx = ax - (link->tilt.have_gravity ? link->tilt.g[0] : ax);
        const float ly = ay - (link->tilt.have_gravity ? link->tilt.g[1] : ay);
        const float gyro = sqrtf(gx * gx + gy * gy + gz * gz);
        tilt_sample(link, ax, ay, az, gyro);
        const int64_t now_us = esp_timer_get_time();
        const float accel = fabsf(sqrtf(ax * ax + ay * ay + az * az) - 1.0f);
        float energy = accel * 500.0f + gyro * 1.2f;
        if (energy > 255.0f) energy = 255.0f;
        const uint8_t prev_epoch = link->turn.yaw_epoch;
        const bool yaw_moving = link->imu_samples < IMU_WARMUP_SAMPLES
                                    ? (accel > WALL_TURN_REST_ACCEL_G || gyro > WALL_TURN_BIAS_MAX_DPS)
                                    : (energy > MOVING_ENERGY);
        wall_turn_step_yaw(&link->turn, ax, ay, az, gx, gy, gz, yaw_moving, now_us);
        if (link->turn.yaw_epoch != prev_epoch) {
            ESP_LOGI(TAG, "imu yaw epoch %u: bias %.2f %.2f %.2f dps, yaw %d", (unsigned)link->turn.yaw_epoch,
                     (double)link->turn.g_bias[0], (double)link->turn.g_bias[1], (double)link->turn.g_bias[2],
                     link->turn.yaw_valid ? (int)link->turn.yaw_deg : -1);
        }
        if (link->imu_samples < IMU_WARMUP_SAMPLES) { link->imu_samples++; return 0; }
        wall_turn_step(&link->turn, link->turn.bias_ready ? (gz - link->turn.g_bias[2]) : gz, energy > MOVING_ENERGY, now_us);
        if (energy > MOVING_ENERGY) link->moving_us = now_us;
        link->motion[link->motion_index] = (uint8_t)energy;
        wall_edge_t edge = WALL_EDGE_NONE;
        if (fmaxf(fabsf(lx), fabsf(ly)) >= WALL_TILT_STILL_DYN_G) {
            edge = fabsf(lx) >= fabsf(ly) ? (lx > 0.0f ? WALL_EDGE_LEFT : WALL_EDGE_RIGHT)
                                          : (ly > 0.0f ? WALL_EDGE_BOTTOM : WALL_EDGE_TOP);
        }
        link->motion_edge[link->motion_index] = (uint8_t)edge;
        link->motion_index = (uint8_t)((link->motion_index + 1) % MOTION_WINDOW);
    }
    uint8_t top[4] = { 0 }, peak = 0;
    link->shake_edge = WALL_EDGE_NONE;
    for (int i = 0; i < MOTION_WINDOW; ++i) {
        uint8_t v = link->motion[i];
        if (v > peak && link->motion_edge[i] != WALL_EDGE_NONE) { peak = v; link->shake_edge = link->motion_edge[i]; }
        for (int k = 0; k < 4; ++k) {
            if (v > top[k]) { const uint8_t t = top[k]; top[k] = v; v = t; }
        }
    }
    return (uint8_t)((top[0] + top[1] + top[2] + top[3]) / 4);
}
