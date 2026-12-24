/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "mosaico_network.h"
#include "mosaico_peer_link.h"
#include "mosaico_peer_link/internal/queue.h"
#include "mosaico_wall_layout.h"
#include "mosaico_wall_link.h"
#include "wall_link_remember.h"
#include "wall_magnetometer.h"
#include "wall_radio_state.h"
#include "wall_tilt.h"
#include "wall_turn.h"

#ifdef __cplusplus
extern "C" {
#endif

#define WALL_LINK_TAG "wall_link"
#define WALL_LINK_SAMPLE_PERIOD_MS (WALL_MAGNETOMETER_PERIOD_US / 1000U)
#define WALL_LINK_IMU_WARMUP_SAMPLES 40U
#define WALL_LINK_MOVING_ENERGY 90.0f
#define WALL_LINK_STILL_AFTER_US 500000LL
#define WALL_LINK_EXPECT_AGAIN_MS 2000U
#define WALL_LINK_GHOST_QUIET_MS 3000U
#define WALL_LINK_RENEW_QUIET_MS 300U
#define WALL_LINK_EDGES_TOP_BOTTOM 0x5U
#define WALL_LINK_BOOT_SETTLE_MS 3000U
#define WALL_LINK_REMEMBER_STABLE_MS 30000U
#define WALL_LINK_FORGET_AFTER_MS 2000U
#define WALL_LINK_SOFT_REBOOT_MOTION_GUARD_MS 6000U
#define WALL_LINK_NVS_RETRY_BACKOFF_MS 5000U
#define WALL_LINK_RSSI_SLOTS MOSAICO_WALL_MAX_SCREENS
#define WALL_LINK_RSSI_WIN 5
#define WALL_LINK_RSSI_STALE_MS (2U * MOSAICO_WALL_STALE_MS)

enum { WALL_LINK_DECIDE_IDLE = 0, WALL_LINK_DECIDE_FILLING, WALL_LINK_DECIDE_RUNNING, WALL_LINK_DECIDE_DONE, WALL_LINK_DECIDE_CONSUMING };
enum { WALL_LINK_HANDOVER_NONE = 0, WALL_LINK_HANDOVER_SHORT, WALL_LINK_HANDOVER_TAKEN };

typedef struct {
    uint64_t peer;
    uint32_t heard_ms;
    uint8_t count, next;
    int8_t samples[WALL_LINK_RSSI_WIN];
} wall_link_rssi_slot_t;

struct mosaico_wall_link {
    mosaico_wall_link_config_t cfg;
    mosaico_network_handle_t net;
    mosaico_wall_engine_handle_t engine;
    mosaico_queue_t queue;
    /* Wake signals stay valid until the producers and both consumers have stopped. */
    SemaphoreHandle_t sample_wake, decide_wake;
    TaskHandle_t sampler, decider;
    bool stop_sampler, stop_decider, imu_inited, imu_started, mag_started;
    uint64_t local_id, want_peer[4], paired_endpoint[4], remember[4], remember_want[4];
    uint32_t started_ms, decide_ms, quiet_until_ms[4], want_ms[4];
    uint32_t proven_ms[4], remember_since_ms[4], contact_lost_ms[4], remember_save_retry_ms;
    uint32_t swipe_ms[2][4], decide_job_id, hold_ms, gave_up_ms, decision_sent_ms;
    mosaico_edge_t want_edge[4], prompt_edge;
    uint8_t side_mask, decided, reported, quiet, posted, renew_mask, paired_mask, reject_mask;
    uint8_t imu_samples, remember_edge[4], remember_proven, remember_saved_proven, remember_boot_proven;
    uint8_t decide_busy, handover, decision_seq, decision[MOSAICO_WALL_WIRE_MAX];
    bool remember_dirty, zero_req_pending, swipe_urgent, leading, decide_urgent, handing_over, state_retry, decision_retry;
    int64_t moving_us, mute_tilt_until_us, decide_took_us, worker_took_us;
    size_t decision_len;
    mosaico_wall_solve_stats_t decide_stats;
    wall_tilt_t tilt;
    wall_turn_t turn;
    wall_radio_state_t *radio_states;
    portMUX_TYPE states_lock, rssi_lock;
    wall_link_rssi_slot_t rssi[WALL_LINK_RSSI_SLOTS];
};

static inline uint64_t wall_link_endpoint(uint64_t peer, mosaico_edge_t edge)
{
    return (!peer || edge < MOSAICO_EDGE_TOP || edge > MOSAICO_EDGE_LEFT)
               ? 0 : (peer << 2) | (uint64_t)((unsigned)edge - (unsigned)MOSAICO_EDGE_TOP);
}
static inline uint64_t wall_link_endpoint_peer(uint64_t ep) { return ep >> 2; }
static inline mosaico_edge_t wall_link_endpoint_edge(uint64_t ep)
{
    return ep ? (mosaico_edge_t)(MOSAICO_EDGE_TOP + (ep & 3U)) : MOSAICO_EDGE_NONE;
}

void wall_link_post(mosaico_wall_link_handle_t link, const mosaico_wall_event_t *evt);
void wall_link_report_contacts(mosaico_wall_link_handle_t link, uint32_t now_ms);
void wall_link_rssi_record(mosaico_wall_link_handle_t link, uint64_t peer, int8_t rssi, uint32_t now_ms);
void wall_link_rssi_fill(mosaico_wall_link_handle_t link, uint32_t now_ms, mosaico_wall_local_input_t *in);
void wall_link_raw_message_cb(const mosaico_peer_message_t *message, int8_t rssi, void *ctx);
void wall_link_radio_receive(mosaico_wall_link_handle_t link, uint32_t now_ms);
bool wall_link_radio_send_state(mosaico_wall_link_handle_t link, const uint8_t *wire, size_t len, bool changed);
void wall_link_radio_send_decision(mosaico_wall_link_handle_t link, uint32_t now_ms);
void wall_link_decide_task(void *arg);
bool wall_link_lead_seed(mosaico_wall_link_handle_t link, uint64_t source, const uint8_t *data, size_t len, uint32_t now_ms);
void wall_link_layout_decide(mosaico_wall_link_handle_t link, uint32_t now_ms);
void wall_link_log_layout(mosaico_wall_link_handle_t link, const mosaico_wall_solve_stats_t *stats, int64_t took_us);
void wall_link_imu_sample(mosaico_wall_link_handle_t link);
void wall_link_zero_load(mosaico_wall_link_handle_t link);
esp_err_t wall_link_zero_save(mosaico_wall_link_handle_t link);
void wall_link_remember_load(mosaico_wall_link_handle_t link);
void wall_link_remember_save(mosaico_wall_link_handle_t link, uint32_t now_ms);
void wall_link_remember_step(mosaico_wall_link_handle_t link, const mosaico_wall_local_status_t *st, uint32_t now_ms);

#ifdef __cplusplus
}
#endif
