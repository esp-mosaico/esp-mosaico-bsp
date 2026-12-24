/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "wall_link_priv.h"
#include "wall_zero_store.h"

#include <math.h>
#include <string.h>

#include "bsp/imu.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "nvs.h"
#include "sdkconfig.h"

#define REMEMBER_NVS_NAMESPACE "sw_lay1"
#define REMEMBER_NVS_KEY "remember"
#define REMEMBER_NVS_NET_KEY "net_id"

static inline mosaico_edge_t up_to_edge(uint8_t up) { return up <= 3 ? (mosaico_edge_t)(MOSAICO_EDGE_TOP + up) : MOSAICO_EDGE_NONE; }
static inline bool settled(const struct mosaico_wall_link *link, uint32_t now_ms)
{
    return link->started_ms && (uint32_t)(now_ms - link->started_ms) >= WALL_LINK_BOOT_SETTLE_MS;
}

void wall_link_imu_sample(mosaico_wall_link_handle_t link)
{
    float ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0;
    if (bsp_imu_get_accel(&ax, &ay, &az) != ESP_OK || bsp_imu_get_gyro(&gx, &gy, &gz) != ESP_OK ||
        !isfinite(ax) || !isfinite(ay) || !isfinite(az) || !isfinite(gx) || !isfinite(gy) || !isfinite(gz)) {
        /* A missing IMU reading cannot certify a stationary calibration window. */
        link->moving_us = esp_timer_get_time();
        link->turn.yaw_valid = false;
        if (link->moving_us - link->turn.yaw_last_us >= WALL_LINK_STILL_AFTER_US) {
            wall_tilt_init(&link->tilt);
            link->imu_samples = 0;
            link->turn.cal_n = 0;
        }
        return;
    }
#if CONFIG_WALL_LINK_IMU_FLIP_X
    ax = -ax; gy = -gy; gz = -gz;
#endif
    const int64_t now_us = esp_timer_get_time();
    const float gyro = sqrtf(gx * gx + gy * gy + gz * gz);
    const int64_t mute = __atomic_load_n(&link->mute_tilt_until_us, __ATOMIC_ACQUIRE);
    if (mute > now_us) wall_tilt_mute(&link->tilt, mute);
    if (wall_tilt_update(&link->tilt, ax, ay, az, gyro, now_us)) {
        const mosaico_edge_t up_edge = up_to_edge(link->tilt.up);
        const float st = link->tilt.strength;
        ESP_LOGI(WALL_LINK_TAG, "tilt: ax=%.2f ay=%.2f az=%.2f up=%s strength=%.2f", (double)ax, (double)ay, (double)az,
                 up_edge == MOSAICO_EDGE_NONE ? "FLAT" : mosaico_edge_to_string(up_edge), (double)st);
        const mosaico_wall_event_t evt = {
            .type = MOSAICO_WALL_EVENT_TILT,
            .data.tilt = { .up_edge = up_edge, .strength_pct = (uint8_t)(st >= 2.55f ? 255 : (int)(st * 100.0f)) },
        };
        wall_link_post(link, &evt);
    }

    const float accel = fabsf(sqrtf(ax * ax + ay * ay + az * az) - 1.0f);
    float energy = accel * 500.0f + gyro * 1.2f;
    if (energy > 255.0f) energy = 255.0f;
    const uint8_t prev_ep = link->turn.yaw_epoch;
    const bool yaw_moving = link->imu_samples < WALL_LINK_IMU_WARMUP_SAMPLES
                                ? (accel > WALL_TURN_REST_ACCEL_G || gyro > WALL_TURN_BIAS_MAX_DPS)
                                : (energy > WALL_LINK_MOVING_ENERGY);
    wall_turn_step_yaw(&link->turn, ax, ay, az, gx, gy, gz, yaw_moving, now_us);
    if (link->turn.yaw_epoch != prev_ep) {
        ESP_LOGI(WALL_LINK_TAG, "imu yaw epoch %u: bias %.2f %.2f %.2f dps, yaw %d",
                 (unsigned)link->turn.yaw_epoch, (double)link->turn.g_bias[0], (double)link->turn.g_bias[1],
                 (double)link->turn.g_bias[2], link->turn.yaw_valid ? (int)link->turn.yaw_deg : -1);
    }
    if (energy > WALL_LINK_MOVING_ENERGY) link->moving_us = now_us;
    if (link->imu_samples < WALL_LINK_IMU_WARMUP_SAMPLES) { link->imu_samples++; return; }
    wall_turn_step(&link->turn, link->turn.bias_ready ? (gz - link->turn.g_bias[2]) : gz,
                   energy > WALL_LINK_MOVING_ENERGY, now_us);
}

void wall_link_zero_load(mosaico_wall_link_handle_t link)
{
    wall_zero_values_t values;
    esp_err_t err = wall_zero_load(&values);
    if (err == ESP_ERR_NVS_NOT_FOUND) return;
    if (err != ESP_OK) {
        ESP_LOGW(WALL_LINK_TAG, "shared wall_zero unavailable: %s", esp_err_to_name(err));
        return;
    }
    const mosaico_wall_zero_blob_t z = {
        .version = MOSAICO_WALL_ZERO_BLOB_VERSION,
        .have_x = true, .level = values.right_y, .rx = values.right_x, .lx = values.left_x,
    };
    mosaico_wall_engine_set_zero(link->engine, &z);
    ESP_LOGI(WALL_LINK_TAG, "loaded NVS zero from sysmeta/shared/wall_zero: right Y %.0f, X ready", (double)z.level);
}

esp_err_t wall_link_zero_save(mosaico_wall_link_handle_t link)
{
    mosaico_wall_zero_blob_t z;
    if (!mosaico_wall_engine_get_zero(link->engine, &z) || !z.have_x) return ESP_ERR_INVALID_STATE;
    const wall_zero_values_t values = { z.level, z.rx, z.lx };
    const esp_err_t err = wall_zero_save(&values);
    if (err != ESP_OK) ESP_LOGW(WALL_LINK_TAG, "zero point not saved: %s", esp_err_to_name(err));
    else ESP_LOGI(WALL_LINK_TAG, "zero point saved: right Y %.0f, right X %.0f, left X %.0f",
                  (double)z.level, (double)z.rx, (double)z.lx);
    return err;
}

static bool remember_soft_reboot(void)
{
    const esp_reset_reason_t rr = esp_reset_reason();
    return rr == ESP_RST_SW || rr == ESP_RST_DEEPSLEEP || rr == ESP_RST_PANIC ||
           rr == ESP_RST_INT_WDT || rr == ESP_RST_TASK_WDT || rr == ESP_RST_WDT;
}

void wall_link_remember_load(mosaico_wall_link_handle_t link)
{
    nvs_handle_t nvs;
    if (nvs_open(REMEMBER_NVS_NAMESPACE, NVS_READONLY, &nvs) != ESP_OK) return;
    uint32_t saved_net = 0;
    const esp_err_t net_err = nvs_get_u32(nvs, REMEMBER_NVS_NET_KEY, &saved_net);
    if (net_err != ESP_OK || saved_net != link->cfg.network_id) { nvs_close(nvs); return; }
    wall_link_remember_t b = { 0 };
    size_t len = sizeof(b);
    uint8_t restored = 0, stored = 0;
    if (nvs_get_blob(nvs, REMEMBER_NVS_KEY, &b, &len) == ESP_OK &&
        wall_link_remember_decode(&b, len, remember_soft_reboot(),
                                  link->remember, link->remember_edge, &restored, &stored)) {
        link->remember_proven = link->remember_boot_proven = restored;
        link->remember_saved_proven = stored;
        for (int e = 0; e < 4; ++e) if (restored & (1U << e)) link->proven_ms[e] = 1;
    }
    nvs_close(nvs);
}

void wall_link_remember_save(mosaico_wall_link_handle_t link, uint32_t now_ms)
{
    if (link->remember_save_retry_ms && (int32_t)(now_ms - link->remember_save_retry_ms) < 0) return;
    wall_link_remember_t b;
    wall_link_remember_encode(link->remember, link->remember_edge, link->remember_proven, &b);
    nvs_handle_t nvs;
    esp_err_t err = nvs_open(REMEMBER_NVS_NAMESPACE, NVS_READWRITE, &nvs);
    if (err == ESP_OK) {
        err = nvs_set_blob(nvs, REMEMBER_NVS_KEY, &b, sizeof(b));
        if (err == ESP_OK) err = nvs_set_u32(nvs, REMEMBER_NVS_NET_KEY, link->cfg.network_id);
        if (err == ESP_OK) err = nvs_commit(nvs);
        nvs_close(nvs);
    }
    if (err == ESP_OK) {
        link->remember_dirty = false;
        link->remember_saved_proven = b.proven_mask;
        link->remember_save_retry_ms = 0;
    } else {
        link->remember_save_retry_ms = now_ms + WALL_LINK_NVS_RETRY_BACKOFF_MS;
        if (!link->remember_save_retry_ms) link->remember_save_retry_ms = 1;
        ESP_LOGW(WALL_LINK_TAG, "remembered layout not saved (retrying in %u ms): %s",
                 (unsigned)WALL_LINK_NVS_RETRY_BACKOFF_MS, esp_err_to_name(err));
    }
}

static void prove(mosaico_wall_link_handle_t link, uint8_t bit, uint32_t now_ms)
{
    for (int e = 0; e < 4; ++e) if (bit & (1U << e)) link->proven_ms[e] = now_ms ? now_ms : 1;
    link->remember_proven |= bit;
    link->remember_boot_proven &= (uint8_t)~bit;
}

void wall_link_remember_step(mosaico_wall_link_handle_t link, const mosaico_wall_local_status_t *st, uint32_t now_ms)
{
    mosaico_wall_engine_state_t es;
    mosaico_wall_engine_state(link->engine, now_ms, &es);
    if (!es.whole_view) {
        memset(link->remember_since_ms, 0, sizeof(link->remember_since_ms));
        memset(link->contact_lost_ms, 0, sizeof(link->contact_lost_ms));
        return;
    }
    for (int e = 0; e < 4; ++e) {
        const uint8_t bit = (uint8_t)(1U << e);
        const mosaico_edge_t edge = (mosaico_edge_t)(MOSAICO_EDGE_TOP + e);
        const uint64_t actual = __atomic_load_n(&link->paired_endpoint[e], __ATOMIC_ACQUIRE);
        const mosaico_edge_t rem_edge = up_to_edge(link->remember_edge[e] & 3U);
        mosaico_wall_edge_info_t ei;
        mosaico_wall_engine_edge_info(link->engine, edge, wall_link_endpoint_peer(actual),
                                      wall_link_endpoint_edge(actual), link->remember[e], rem_edge, now_ms, &ei);
        const uint64_t candidate = wall_link_endpoint(ei.peer_id, ei.peer_edge);
        const bool formed = ei.decided && actual == candidate;
        if (e == 0 && st->top_disturbed && !ei.swiped) {
            link->remember_since_ms[e] = link->contact_lost_ms[e] = 0;
            continue;
        }
        const uint64_t rem_ep = wall_link_endpoint(link->remember[e], rem_edge);
        if (ei.felt) link->contact_lost_ms[e] = 0;
        else if (!link->contact_lost_ms[e]) link->contact_lost_ms[e] = now_ms ? now_ms : 1;

        if (link->remember[e] && settled(link, now_ms) &&
            ((!ei.felt && (int32_t)(now_ms - link->contact_lost_ms[e]) >= (int32_t)WALL_LINK_FORGET_AFTER_MS) ||
             (formed && !(es.ambiguous_mask & bit) && candidate != rem_ep && ei.rem_peer_placed_present && ei.anchored))) {
            link->remember[e] = 0;
            link->remember_proven &= (uint8_t)~bit;
            link->remember_dirty = true;
        }
        if ((link->remember_proven & bit) && !(e & 1) && !st->still && !actual) {
            link->remember_proven &= (uint8_t)~bit;
            link->remember_boot_proven &= (uint8_t)~bit;
            link->remember_since_ms[e] = 0;
        }
        const bool sure = ei.felt && (formed || ei.swiped);
        const bool timed = !(es.ambiguous_mask & bit) && ei.timed_alone;
        const bool anchored = formed && settled(link, now_ms) && st->still && !(es.ambiguous_mask & bit) &&
                              !(e == 0 && (st->top_disturbed || st->top_needs_proof)) && ei.can_remember;
        if (!(sure && (ei.swiped || timed || anchored))) { link->remember_since_ms[e] = 0; continue; }

        const uint8_t pe_idx = (uint8_t)((unsigned)ei.peer_edge - (unsigned)MOSAICO_EDGE_TOP);
        if (link->remember[e] == ei.peer_id && link->remember_edge[e] == pe_idx) {
            if (!(link->remember_proven & bit)) {
                if (ei.swiped || timed) prove(link, bit, now_ms);
                else {
                    if (link->remember_want[e] != candidate || !link->remember_since_ms[e]) {
                        link->remember_want[e] = candidate;
                        link->remember_since_ms[e] = now_ms ? now_ms : 1;
                    }
                    if ((int32_t)(now_ms - link->remember_since_ms[e]) >= (int32_t)WALL_LINK_REMEMBER_STABLE_MS) prove(link, bit, now_ms);
                }
            }
            continue;
        }
        if (link->remember_want[e] != candidate || !link->remember_since_ms[e]) {
            link->remember_want[e] = candidate;
            link->remember_since_ms[e] = now_ms ? now_ms : 1;
        }
        if (ei.swiped || (int32_t)(now_ms - link->remember_since_ms[e]) >= (int32_t)WALL_LINK_REMEMBER_STABLE_MS) {
            link->remember[e] = ei.peer_id;
            link->remember_edge[e] = pe_idx;
            for (int o = 0; o < 4; ++o) {
                if (o != e && link->remember[o] == ei.peer_id) {
                    link->remember[o] = 0; link->remember_edge[o] = 0; link->remember_proven &= (uint8_t)~(1U << o);
                }
            }
            prove(link, bit, now_ms);
            link->remember_dirty = true;
        }
    }
    if (link->remember_dirty || (link->remember_proven & wall_link_remember_valid_mask(link->remember)) != link->remember_saved_proven) {
        wall_link_remember_save(link, now_ms);
    }
}
