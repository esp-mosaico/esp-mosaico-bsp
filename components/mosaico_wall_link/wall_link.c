/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "wall_link.h"

#include <inttypes.h>
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bsp/esp_mosaico.h"
#include "driver/gpio.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "mosaico_network.h"
#include "mosaico_peer_link.h"
#include "nvs.h"
#include "sdkconfig.h"
#include "wall_key.h"
#include "wall_layout.h"
#include "wall_layout_job.h"
#include "wall_layout_rssi.h"
#include "wall_layout_swipe.h"
#include "wall_layout_yaw.h"
#include "wall_link_remember.h"
#include "wall_magnetometer.h"
#include "wall_radio_state.h"
#include "wall_sensor_bus.h"
#include "wall_side.h"
#include "wall_state.h"
#include "wall_tilt.h"
#include "wall_turn.h"
#include "wall_zero_check.h"

#define SAMPLE_PERIOD_MS (WALL_MAGNETOMETER_PERIOD_US / 1000U)
#define MOTION_WINDOW 50
#define IMU_WARMUP_SAMPLES 40
#define MOTION_REPORT_MS 250
#define EVENT_QUEUE_DEPTH 48
#define SAMPLE_TASK_STACK 6144
#define SAMPLE_TASK_PRIORITY 6
#define DECIDE_TASK_STACK 4096
#define DECIDE_TASK_PRIORITY 4
#define MOVING_ENERGY 90
#define STILL_AFTER_US 500000LL
#define TOPOLOGY_SYNC_MS 2500
#define HEARTBEAT_MS 800
#define HEARTBEAT_STALE_MS 6500
#define EXPECT_AGAIN_MS 2000
#define GHOST_QUIET_MS 3000
#define RENEW_QUIET_MS 300
#define EDGES_TOP_BOTTOM 0x5U
#define ZERO_NVS_NAMESPACE "sw_ref1"
#define ZERO_NVS_KEY "zero"
#define REMEMBER_NVS_NAMESPACE "sw_lay1"
#define REMEMBER_NVS_KEY "remember"
#define REMEMBER_NVS_NET_KEY "net_id"
#define REMEMBER_STABLE_MS 30000
#define FORGET_AFTER_MS 2000
#define SOFT_REBOOT_MOTION_GUARD_MS 6000
#define BOOT_SETTLE_MS 3000
#define SWIPE_KEEP_MS WALL_LAYOUT_SWIPE_KEEP_MS
#define BUZZ_ZERO_PERCENT 60
#define BUZZ_ZERO_DONE_MS 120
#define BUZZ_ZERO_FAILED_MS 600
#define LAYOUT_TEXT 320
#define WALL_Q_TOP_EVIDENCE_K 350
#define WALL_Q_TOP_EVIDENCE_RELEASE_K 300

_Static_assert(WALL_LINK_PAYLOAD_SIZE == MOSAICO_NETWORK_APP_PAYLOAD_SIZE, "payload size mismatch");
_Static_assert(WALL_LAYOUT_DECISION_MAX >= WALL_LAYOUT_WIRE_SIZE, "state must fit decision buffer");
_Static_assert(WALL_LAYOUT_DECISION_MAX <= MOSAICO_PEER_PAYLOAD_SIZE, "decision must fit peer frame");

typedef struct {
    uint64_t source;
    uint32_t built_ms;
    uint8_t len;
    uint8_t data[WALL_LAYOUT_DECISION_MAX];
} state_msg_t;

static inline uint64_t wall_link_endpoint(uint64_t peer, uint8_t edge) { return peer ? (peer << 2) | (edge & 3U) : 0; }
static inline uint64_t wall_link_endpoint_peer(uint64_t endpoint) { return endpoint >> 2; }
static inline uint8_t wall_link_endpoint_edge(uint64_t endpoint) { return (uint8_t)(endpoint & 3U); }

static const char *TAG = "wall_link";

struct wall_link {
    wall_link_config_t cfg;
    mosaico_network_handle_t net;
    QueueHandle_t queue;
    TaskHandle_t sampler, decider;
    wall_side_t side;
    uint8_t side_mask;
    wall_state_t state;
    wall_zero_check_t zero_check;
    wall_layout_t layout;
    wall_layout_screen_t sent, state_queued;
    bool state_retry;
    uint32_t changed_ms, decide_ms, started_ms, top_change_ms, bottom_change_ms;
    uint8_t decided, reported, quiet, posted, renew_mask;
    uint32_t quiet_until_ms[4], want_ms[4];
    uint64_t want_peer[4];
    uint8_t want_edge[4];
    bool decide_urgent, boot_ok, imu_ok, imu_owned, mag_started, motor_ok, stop_decider, stop_sampler, leading;
    bool top_level_known, bottom_level_known, had_top_evidence, had_bottom_f;
    wall_key_t boot_key;
    uint8_t motion[MOTION_WINDOW], motion_edge[MOTION_WINDOW];
    uint8_t motion_index, shake_edge, imu_samples, last_motion;
    int64_t last_motion_report_us, moving_us, buzz_until_us, decide_took_us;
    esp_timer_handle_t motor_off;
    uint64_t local_id, paired_endpoint[4];
    uint8_t reject_mask, paired_mask;
    wall_tilt_t tilt;
    uint32_t gravity_seq;
    int32_t gravity_mg[3];
    uint8_t gravity_valid;
    wall_turn_t turn;
    uint64_t remember[4], remember_want[4];
    uint8_t remember_edge[4], remember_proven, remember_saved_proven, remember_boot_proven;
    uint32_t proven_ms[4], remember_since_ms[4], contact_lost_ms[4];
    uint32_t swipe_ms[2][4];
    bool swipe_urgent;
    wall_layout_why_t decide_why;
    uint32_t decide_at_ms, decide_job_id;
    uint8_t decide_busy, decision_seq, ambiguous, prompt_edge;
    bool decision_retry;
    uint32_t decision_sent_ms;
    uint8_t decision[WALL_LAYOUT_DECISION_MAX];
    size_t decision_len;
    wall_radio_state_t *radio_states;
    portMUX_TYPE states_lock;
};

enum { DECIDE_IDLE = 0, DECIDE_FILLING, DECIDE_RUNNING, DECIDE_DONE, DECIDE_CONSUMING };

static WALL_LAYOUT_BIG wall_layout_t s_decide_layout;
static WALL_LAYOUT_BIG wall_layout_result_t s_decide_result;
static WALL_LAYOUT_BIG wall_layout_job_t s_layout_job;
static int64_t s_decide_took_us;
static const char *s_zero_ns = ZERO_NVS_NAMESPACE;
static const char *s_layout_ns = REMEMBER_NVS_NAMESPACE;
static bool s_started;
static StaticSemaphore_t s_buzz_lock_storage;
static SemaphoreHandle_t s_buzz_lock;

static void post(wall_link_handle_t link, const wall_link_evt_t *evt)
{
    if (xQueueSend(link->queue, evt, 0) != pdTRUE) ESP_LOGW(TAG, "event queue full, dropped type %u", evt->type);
}

#include "wall_link_rssi.inc"

static void network_event(const mosaico_network_event_t *event, void *ctx)
{
    wall_link_handle_t link = ctx;
    wall_link_evt_t evt = { 0 };
    switch (event->type) {
    case MOSAICO_NETWORK_EVENT_TOPOLOGY_CHANGED:
    case MOSAICO_NETWORK_EVENT_TOPOLOGY_CONFLICT:
        evt.type = WALL_LINK_EVT_TOPOLOGY;
        break;
    case MOSAICO_NETWORK_EVENT_NEIGHBOR_ATTACHED:
    case MOSAICO_NETWORK_EVENT_NEIGHBOR_DETACHED:
        evt.type = event->type == MOSAICO_NETWORK_EVENT_NEIGHBOR_ATTACHED ? WALL_LINK_EVT_ATTACHED : WALL_LINK_EVT_DETACHED;
        evt.edge = (uint8_t)event->data.neighbor.local_edge;
        evt.peer = event->data.neighbor.peer_id;
        evt.aux = (uint8_t)event->data.neighbor.peer_edge;
        evt.message_id = event->data.neighbor.session_id;
        if (evt.edge >= MOSAICO_EDGE_TOP && evt.edge <= MOSAICO_EDGE_LEFT) {
            const int e = evt.edge - MOSAICO_EDGE_TOP;
            const uint64_t endpoint = wall_link_endpoint(evt.peer, (uint8_t)(event->data.neighbor.peer_edge - MOSAICO_EDGE_TOP));
            if (evt.type == WALL_LINK_EVT_DETACHED) {
                if (__atomic_load_n(&link->paired_endpoint[e], __ATOMIC_ACQUIRE) != endpoint) return;
                __atomic_and_fetch(&link->paired_mask, (uint8_t)~(1U << e), __ATOMIC_RELEASE);
                __atomic_store_n(&link->paired_endpoint[e], 0, __ATOMIC_RELEASE);
            } else {
                for (int k = 0; k < 4; ++k) {
                    const uint64_t on_k = wall_link_endpoint_peer(__atomic_load_n(&link->paired_endpoint[k], __ATOMIC_ACQUIRE));
                    if (k != e && on_k == evt.peer) {
                        if ((e & 1) && !(k & 1)) __atomic_or_fetch(&link->reject_mask, (uint8_t)(1U << k), __ATOMIC_RELEASE);
                        else { __atomic_or_fetch(&link->reject_mask, (uint8_t)(1U << e), __ATOMIC_RELEASE); return; }
                    }
                }
                __atomic_store_n(&link->paired_endpoint[e], endpoint, __ATOMIC_RELEASE);
                __atomic_or_fetch(&link->paired_mask, (uint8_t)(1U << e), __ATOMIC_RELEASE);
            }
        }
        ESP_LOGI(TAG, "neighbor %s: edge=%s peer=%012" PRIx64 " rot=%u peer_edge=%s",
                 evt.type == WALL_LINK_EVT_ATTACHED ? "attached" : "detached",
                 mosaico_edge_to_string(event->data.neighbor.local_edge), evt.peer,
                 event->data.neighbor.relative_rotation, mosaico_edge_to_string(event->data.neighbor.peer_edge));
        break;
    case MOSAICO_NETWORK_EVENT_MESSAGE_RECEIVED:
        if (event->data.message.service_id != link->cfg.service_id) return;
        evt.type = WALL_LINK_EVT_MESSAGE; evt.peer = event->data.message.source_id;
        evt.len = event->data.message.payload_len > sizeof(evt.data) ? sizeof(evt.data) : event->data.message.payload_len;
        evt.rx_us = esp_timer_get_time();
        memcpy(evt.data, event->data.message.payload, evt.len);
        break;
    case MOSAICO_NETWORK_EVENT_MESSAGE_DELIVERED:
    case MOSAICO_NETWORK_EVENT_MESSAGE_FAILED:
        if (event->data.delivery.service_id != link->cfg.service_id) return;
        evt.type = WALL_LINK_EVT_DELIVERY; evt.peer = event->data.delivery.destination_id;
        evt.message_id = event->data.delivery.message_id; evt.error = event->data.delivery.error;
        break;
    default: return;
    }
    post(link, &evt);
}

static void state_message(const mosaico_peer_message_t *message, int8_t rssi, void *ctx)
{
    wall_link_handle_t link = ctx;
    if (message->type != MOSAICO_PEER_MSG_GAME_EVENT || message->payload_len < 1) return;
    const uint8_t magic = message->payload[0];
    size_t len;
    if (magic == WALL_LAYOUT_WIRE_MAGIC && message->payload_len == WALL_LAYOUT_WIRE_SIZE) len = WALL_LAYOUT_WIRE_SIZE;
    else if (magic == WALL_LAYOUT_DECISION_MAGIC && message->payload_len <= WALL_LAYOUT_DECISION_MAX) len = message->payload_len;
    else return;
    wall_radio_state_message_t m = {
        .source = message->source_id,
        .boot = message->source_boot_id,
        .sequence = message->sequence,
        .rx_us = message->rx_us ? message->rx_us : esp_timer_get_time(),
        .len = (uint8_t)len,
    };
    memcpy(m.data, message->payload, len);
    portENTER_CRITICAL(&link->states_lock);
    const bool admitted = wall_radio_state_push(link->radio_states, &m);
    portEXIT_CRITICAL(&link->states_lock);
    if (admitted) {
        rssi_record(link->local_id, message->source_id, rssi, (uint32_t)(esp_timer_get_time() / 1000));
        TaskHandle_t sampler = __atomic_load_n(&link->sampler, __ATOMIC_ACQUIRE);
        if (sampler) xTaskNotifyGive(sampler);
    }
}

static void report_contacts(wall_link_handle_t link, uint32_t now_ms)
{
    const uint8_t released = __atomic_exchange_n(&link->reject_mask, 0, __ATOMIC_ACQUIRE);
    const uint8_t felt = link->side_mask | (link->decided & EDGES_TOP_BOTTOM);
    const uint8_t contacts = link->decided & (link->side_mask | EDGES_TOP_BOTTOM);
    for (int e = 0; e < 4; ++e) {
        const uint8_t bit = (uint8_t)(1U << e);
        const mosaico_edge_t edge = (mosaico_edge_t)(MOSAICO_EDGE_TOP + e);
        if ((released | link->renew_mask) & bit) {
            link->quiet |= bit;
            link->quiet_until_ms[e] = now_ms + ((released & bit) ? GHOST_QUIET_MS : RENEW_QUIET_MS);
        }
        if ((link->quiet & bit) && (!(contacts & bit) || (int32_t)(now_ms - link->quiet_until_ms[e]) >= 0)) {
            link->quiet &= (uint8_t)~bit;
        }
        const bool present = (contacts & bit) && !(link->quiet & bit);
        if (present == ((link->reported & bit) != 0)) continue;
        const esp_err_t err = mosaico_network_set_contact(link->net, edge, present, now_ms);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "set_contact failed: %s", esp_err_to_name(err));
            continue;
        }
        link->reported ^= bit;
    }
    link->renew_mask = 0;
    if (felt != link->posted) {
        link->posted = felt;
        const wall_link_evt_t evt = { .type = WALL_LINK_EVT_CONTACTS, .value = felt };
        post(link, &evt);
    }
}

#include "wall_link_motion.inc"

static const char *edge_name(int edge) { return mosaico_edge_to_string((mosaico_edge_t)(MOSAICO_EDGE_TOP + edge)); }
static uint8_t layout_up(const struct wall_link *link) { return link->tilt.up <= 3 ? link->tilt.up : WALL_LAYOUT_UP_FLAT; }
static bool edge_felt(const struct wall_link *link, int e) { return (e & 1) ? (((link->side_mask >> e) & 1U) != 0) : (e == 0 ? link->had_top_evidence : link->had_bottom_f); }
static bool settled(const struct wall_link *link, uint32_t now_ms) { return link->started_ms && now_ms - link->started_ms >= BOOT_SETTLE_MS; }

static void zero_load(wall_link_handle_t link)
{
    nvs_handle_t nvs;
    if (nvs_open(s_zero_ns, NVS_READONLY, &nvs) != ESP_OK) return;
    wall_state_zero_t z = { 0 };
    size_t len = sizeof(z);
    if (nvs_get_blob(nvs, ZERO_NVS_KEY, &z, &len) == ESP_OK && z.version == WALL_STATE_ZERO_VERSION && len == sizeof(z)) {
        if (fabsf(z.level) < WALL_STATE_XY_EDGE) wall_state_set_zero(&link->state, z.level);
        if (z.have_x == 1 && fabsf(z.rx) < WALL_STATE_XY_EDGE && fabsf(z.lx) < WALL_STATE_XY_EDGE) {
            wall_state_set_zero_x(&link->state, z.rx, z.lx);
        }
        if (link->state.have_zero) ESP_LOGI(TAG, "loaded NVS zero: right Y %.0f, X %s", (double)z.level, link->state.have_zero_x ? "ready" : "missing");
    }
    nvs_close(nvs);
}

static void zero_save(wall_link_handle_t link)
{
    nvs_handle_t nvs;
    esp_err_t err = nvs_open(s_zero_ns, NVS_READWRITE, &nvs);
    if (err == ESP_OK) {
        wall_state_zero_t z = { .version = WALL_STATE_ZERO_VERSION, .have_x = link->state.have_zero_x,
                                .level = link->state.zero, .rx = link->state.zero_rx, .lx = link->state.zero_lx };
        err = nvs_set_blob(nvs, ZERO_NVS_KEY, &z, sizeof(z));
        if (err == ESP_OK) err = nvs_commit(nvs);
        nvs_close(nvs);
    }
    if (err != ESP_OK) ESP_LOGW(TAG, "zero point not saved: %s", esp_err_to_name(err));
}

static bool remember_soft_reboot(void)
{
    const esp_reset_reason_t rr = esp_reset_reason();
    return rr == ESP_RST_SW || rr == ESP_RST_DEEPSLEEP || rr == ESP_RST_PANIC ||
           rr == ESP_RST_INT_WDT || rr == ESP_RST_TASK_WDT || rr == ESP_RST_WDT;
}

static void remember_load(wall_link_handle_t link)
{
    nvs_handle_t nvs;
    if (nvs_open(s_layout_ns, NVS_READONLY, &nvs) != ESP_OK) return;
    uint32_t saved_net = 0;
    const esp_err_t net_err = nvs_get_u32(nvs, REMEMBER_NVS_NET_KEY, &saved_net);
    if (net_err == ESP_OK && saved_net != link->cfg.network_id) { nvs_close(nvs); return; }
    wall_link_remember_t b = { 0 };
    size_t len = sizeof(b);
    uint8_t restored = 0, stored = 0;
    if (nvs_get_blob(nvs, REMEMBER_NVS_KEY, &b, &len) == ESP_OK &&
        wall_link_remember_decode(&b, len, net_err == ESP_OK && remember_soft_reboot(),
                                  link->remember, link->remember_edge, &restored, &stored)) {
        link->remember_proven = link->remember_boot_proven = restored;
        link->remember_saved_proven = stored;
        for (int e = 0; e < 4; ++e) if (restored & (1U << e)) link->proven_ms[e] = 1;
    }
    nvs_close(nvs);
}

static void remember_save(wall_link_handle_t link)
{
    wall_link_remember_t b;
    wall_link_remember_encode(link->remember, link->remember_edge, link->remember_proven, &b);
    nvs_handle_t nvs;
    esp_err_t err = nvs_open(s_layout_ns, NVS_READWRITE, &nvs);
    if (err == ESP_OK) {
        err = nvs_set_blob(nvs, REMEMBER_NVS_KEY, &b, sizeof(b));
        if (err == ESP_OK) err = nvs_set_u32(nvs, REMEMBER_NVS_NET_KEY, link->cfg.network_id);
        if (err == ESP_OK) err = nvs_commit(nvs);
        nvs_close(nvs);
    }
    if (err == ESP_OK) link->remember_saved_proven = b.proven_mask;
    else ESP_LOGW(TAG, "remembered layout not saved: %s", esp_err_to_name(err));
}

static uint32_t own_contact_ms(const struct wall_link *link, int e)
{
    if (e == 0) return link->top_change_ms;
    if (e == 2) return link->bottom_change_ms;
    const uint8_t bit = (uint8_t)(1U << e);
    return (link->side_mask & bit) ? wall_side_onset_ms(&link->side, bit) : 0;
}

static bool placed_here(const struct wall_link *link, uint64_t id, uint32_t now_ms)
{
    for (int i = 0; i < link->layout.count; ++i) {
        if (link->layout.screen[i].id == id && wall_layout_placed(&link->layout, id)) {
            return wall_layout_present(&link->layout, &link->layout.screen[i], now_ms);
        }
    }
    return false;
}

static void prove(wall_link_handle_t link, uint8_t bit, uint32_t now_ms)
{
    for (int e = 0; e < 4; ++e) if (bit & (1U << e)) link->proven_ms[e] = now_ms ? now_ms : 1;
    link->remember_proven |= bit;
    link->remember_boot_proven &= (uint8_t)~bit;
}

static void remember_update(wall_link_handle_t link, uint32_t now_ms)
{
    if (!wall_layout_whole_view(&link->layout, now_ms)) {
        memset(link->remember_since_ms, 0, sizeof(link->remember_since_ms));
        memset(link->contact_lost_ms, 0, sizeof(link->contact_lost_ms));
        return;
    }
    const uint8_t doubt = wall_layout_ambiguous_edges(&link->layout, link->local_id);
    bool dirty = false;
    for (int e = 0; e < 4; ++e) {
        const uint8_t bit = (uint8_t)(1U << e);
        const uint64_t actual = __atomic_load_n(&link->paired_endpoint[e], __ATOMIC_ACQUIRE);
        uint64_t peer = 0;
        uint8_t pe = 0;
        const bool decided_here = wall_layout_partner(&link->layout, link->local_id, e, &peer, &pe);
        const uint64_t candidate = wall_link_endpoint(peer, pe);
        const bool formed = decided_here && actual == candidate;
        const bool swiped = decided_here && wall_layout_swipe_proves(&link->layout, link->local_id, e, peer, pe,
                                                                     now_ms, SWIPE_KEEP_MS);
        if (e == 0 && link->sent.top_disturbed && !swiped) {
            link->remember_since_ms[e] = link->contact_lost_ms[e] = 0;
            continue;
        }
        const bool top_held = e == 0 &&
                              (formed || (decided_here && link->remember[0] &&
                                          candidate == wall_link_endpoint(link->remember[0], link->remember_edge[0]))) &&
                              (link->sent.top_disturbed || link->sent.top_k == WALL_LAYOUT_K_UNKNOWN ||
                               link->sent.top_k >= (int16_t)(WALL_LAYOUT_K_JOINED_FLOOR * 1000.0f));
        const bool felt = edge_felt(link, e) || top_held;
        if (felt) link->contact_lost_ms[e] = 0;
        else if (!link->contact_lost_ms[e]) link->contact_lost_ms[e] = now_ms ? now_ms : 1;
        if (link->remember[e] && settled(link, now_ms) &&
            ((!felt && (int32_t)(now_ms - link->contact_lost_ms[e]) >= FORGET_AFTER_MS) ||
             (formed && !(doubt & bit) && candidate != wall_link_endpoint(link->remember[e], link->remember_edge[e]) &&
              placed_here(link, link->remember[e], now_ms) &&
              wall_layout_seam_anchored(&link->layout, link->local_id, e, peer, pe)))) {
            link->remember[e] = 0;
            link->remember_proven &= (uint8_t)~bit;
            dirty = true;
        }
        if ((link->remember_proven & bit) && !(e & 1) && !link->sent.still && !actual) {
            link->remember_proven &= (uint8_t)~bit;
            link->remember_boot_proven &= (uint8_t)~bit;
            link->remember_since_ms[e] = 0;
        }
        const bool sure = felt && (formed || swiped);
        const bool timed = !(doubt & bit) && wall_layout_seam_timed_alone(&link->layout, now_ms, link->local_id, e, peer, pe);
        const bool anchored = formed && settled(link, now_ms) && link->sent.still && !(doubt & bit) &&
                              !(e == 0 && (link->sent.top_disturbed || link->sent.top_needs_proof)) &&
                              wall_layout_seam_can_remember(&link->layout, link->local_id, e, peer, pe, now_ms);
        if (!(sure && (swiped || timed || anchored))) { link->remember_since_ms[e] = 0; continue; }
        if (link->remember[e] == peer && link->remember_edge[e] == pe) {
            if (!(link->remember_proven & bit)) {
                if (swiped || timed) {
                    prove(link, bit, now_ms);
                } else {
                    if (link->remember_want[e] != candidate || !link->remember_since_ms[e]) {
                        link->remember_want[e] = candidate;
                        link->remember_since_ms[e] = now_ms ? now_ms : 1;
                    }
                    if ((int32_t)(now_ms - link->remember_since_ms[e]) >= REMEMBER_STABLE_MS) prove(link, bit, now_ms);
                }
            }
            continue;
        }
        if (link->remember_want[e] != candidate || !link->remember_since_ms[e]) {
            link->remember_want[e] = candidate;
            link->remember_since_ms[e] = now_ms ? now_ms : 1;
        }
        if (swiped || (int32_t)(now_ms - link->remember_since_ms[e]) >= REMEMBER_STABLE_MS) {
            link->remember[e] = peer;
            link->remember_edge[e] = pe;
            for (int o = 0; o < 4; ++o) {
                if (o != e && link->remember[o] == peer) {
                    link->remember[o] = 0;
                    link->remember_edge[o] = 0;
                    link->remember_proven &= (uint8_t)~(1U << o);
                }
            }
            prove(link, bit, now_ms);
            dirty = true;
        }
    }
    if (dirty) remember_save(link);
}

static uint8_t cal_state(const struct wall_link *link) { return link->state.have_zero && link->state.have_zero_x ? WALL_CAL_READY : WALL_CAL_CALIBRATING; }
static uint32_t known_moment(const struct wall_link *link, uint32_t t) { return t && link->started_ms && t - link->started_ms >= BOOT_SETTLE_MS ? t : 0; }

static void zero_key(wall_link_handle_t link, uint32_t now_ms, bool still)
{
    if (link->boot_ok && wall_key_sample(&link->boot_key, gpio_get_level(BSP_BUTTON_BOOT_GPIO) == BSP_BUTTON_ACTIVE_LEVEL,
                                         still && link->imu_ok, now_ms) == WALL_KEY_DOUBLE) {
        const uint8_t y_ep = link->turn.yaw_epoch && link->turn.yaw_valid ? link->turn.yaw_epoch : 0;
        wall_state_zero_request_yaw(&link->state, now_ms, y_ep, y_ep ? link->turn.yaw_deg : WALL_LAYOUT_YAW_UNKNOWN);
        ESP_LOGI(TAG, "Boot double-click: measuring zero point");
        const wall_link_evt_t evt = { .type = WALL_LINK_EVT_CALIBRATION, .value = WALL_CAL_MEASURING };
        post(link, &evt);
    }
    const wall_state_zero_result_t r = wall_state_zero_poll(&link->state);
    if (r == WALL_STATE_ZERO_DONE) {
        wall_layout_job_invalidate(&s_layout_job, &link->layout, now_ms);
        wall_zero_check_init(&link->zero_check);
        zero_save(link);
        ESP_LOGI(TAG, "zero point saved: right Y %.0f, right X %.0f, left X %.0f",
                 (double)link->state.zero, (double)link->state.zero_rx, (double)link->state.zero_lx);
        wall_link_buzz(link, BUZZ_ZERO_PERCENT, BUZZ_ZERO_DONE_MS);
        const wall_link_evt_t evt = { .type = WALL_LINK_EVT_CALIBRATION, .value = cal_state(link) };
        post(link, &evt);
    } else if (r == WALL_STATE_ZERO_FAILED || r == WALL_STATE_ZERO_DIFFERS) {
        const uint8_t notice = r == WALL_STATE_ZERO_FAILED ? WALL_CAL_FAILED : WALL_CAL_DIFFERS;
        ESP_LOGW(TAG, "zero point %s", notice == WALL_CAL_FAILED ? "rejected" : "differs (repeat to confirm)");
        wall_link_buzz(link, BUZZ_ZERO_PERCENT, BUZZ_ZERO_FAILED_MS);
        const wall_link_evt_t ev1 = { .type = WALL_LINK_EVT_CALIBRATION, .value = notice };
        const wall_link_evt_t ev2 = { .type = WALL_LINK_EVT_CALIBRATION, .value = cal_state(link) };
        post(link, &ev1); post(link, &ev2);
    }
}

#include "wall_link_pairing.inc"

static void own_state(const struct wall_link *link, uint32_t now_ms, wall_layout_screen_t *out)
{
    memset(out, 0, sizeof(*out));
    out->id = link->local_id;
    out->heard_ms = now_ms;
    wall_state_fill(&link->state, out);
    if (link->side.recovering && out->mag_status == WALL_LAYOUT_MAG_READY) out->mag_status = WALL_LAYOUT_MAG_SETTLING;
    for (int e = 0; e < 4; ++e) {
        const uint64_t endpoint = __atomic_load_n(&link->paired_endpoint[e], __ATOMIC_ACQUIRE);
        if (!endpoint) continue;
        const uint64_t peer = wall_link_endpoint_peer(endpoint);
        if (e & 1) { out->side[e] = peer; out->side_edge[e] = wall_link_endpoint_edge(endpoint); }
        else { out->seam[e] = peer; out->seam_edge[e] = wall_link_endpoint_edge(endpoint); }
    }
    for (int side = 0; out->mag_status != WALL_LAYOUT_MAG_MISSING && side < 2; ++side) {
        const uint8_t bit = (uint8_t)(1U << (side ? 3 : 1));
        out->onset_ms[side] = (link->side_mask & bit) ? known_moment(link, wall_side_onset_ms(&link->side, bit)) : 0;
    }
    out->top_change_ms = out->top_k != WALL_LAYOUT_K_UNKNOWN ? known_moment(link, link->top_change_ms) : 0;
    out->bottom_change_ms = out->bottom == WALL_LAYOUT_BOTTOM_F ? known_moment(link, link->bottom_change_ms) : 0;
    for (int e = 0; e < 4; ++e) {
        out->remember[e] = link->remember[e];
        out->remember_edge[e] = link->remember_edge[e];
    }
    out->remember_proven = link->remember_proven;
    out->turn_deg = link->turn.turned;
    out->yaw_epoch = link->turn.yaw_epoch;
    out->yaw_deg = link->turn.yaw_epoch && link->turn.yaw_valid ? link->turn.yaw_deg : WALL_LAYOUT_YAW_UNKNOWN;
    if (link->tilt.have_gravity) {
        const float st = link->tilt.strength > 1.0f ? 1.0f : (link->tilt.strength < 0.0f ? 0.0f : link->tilt.strength);
        out->tilt_g = (uint8_t)(lroundf(st * 100.0f) + 1);
        const uint8_t hint = wall_tilt_hint(&link->tilt);
        out->tilt_hint = hint < 4 ? (uint8_t)(hint + 1) : 0;
    }
    for (int e = 0; e < 4; ++e) {
        const uint32_t made = own_contact_ms(link, e), handled = out->handled_ms;
        uint32_t so = __atomic_load_n(&link->swipe_ms[WALL_LAYOUT_SWIPE_OUT][e], __ATOMIC_RELAXED);
        uint32_t si = __atomic_load_n(&link->swipe_ms[WALL_LAYOUT_SWIPE_IN][e], __ATOMIC_RELAXED);
        if ((made && (int32_t)(so - made) < 0) || (handled && (int32_t)(handled - so) > 250)) so = 0;
        if ((made && (int32_t)(si - made) < 0) || (handled && (int32_t)(handled - si) > 250)) si = 0;
        out->swipe_out_ms[e] = so && now_ms - so < SWIPE_KEEP_MS ? so : 0;
        out->swipe_in_ms[e] = si && now_ms - si < SWIPE_KEEP_MS ? si : 0;
    }
    rssi_fill(link, now_ms, out);
}

static void top_field_check(wall_link_handle_t link, wall_layout_screen_t *local, uint32_t now_ms)
{
    wall_zero_check_t *c = &link->zero_check;
    if (wall_zero_check_step(c, &link->layout, local, now_ms)) {
        ESP_LOGI(TAG, "top field %s: k %.2f, expected %.2f, lower bound %.2f",
                 c->disturbed ? "disturbed (reduced weight)" : "recovered (full weight)",
                 (double)c->k, (double)c->expected, (double)c->floor);
    }
    local->top_disturbed = c->disturbed;
    local->top_needs_proof = c->top_needs_proof;
    if (local->top_disturbed || local->top_needs_proof) link->top_change_ms = local->top_change_ms = 0;
}

#include "wall_link_tx.inc"

static void layout_changed(wall_link_handle_t link, const wall_layout_why_t *why, int64_t took_us)
{
    char text[LAYOUT_TEXT];
    const wall_layout_set_t *set = &link->layout.decided;
    size_t n = (size_t)snprintf(text, sizeof(text), "%s", set->count ? "" : "nothing");
    for (int k = 0; k < set->count && n < sizeof(text); ++k) {
        const wall_layout_seam_t *s = &set->seam[k];
        n += (size_t)snprintf(text + n, sizeof(text) - n, "%s%04x/%s-%04x/%s", k ? " " : "",
                              (unsigned)(s->a & 0xFFFFU), edge_name(s->ea), (unsigned)(s->b & 0xFFFFU), edge_name(s->eb));
    }
    if (why) {
        ESP_LOGI(TAG, "layout: %s (score %.1f, %d near, %d nodes, %lld us)", text, (double)why->best,
                 why->near, why->nodes, (long long)took_us);
    } else {
        ESP_LOGI(TAG, "layout from %012" PRIx64 ": %s", link->layout.leader, text);
    }
}

static bool lead_seed(wall_link_handle_t link, const state_msg_t *m, uint32_t now_ms);

static void layout_receive(wall_link_handle_t link, uint32_t now_ms)
{
    for (;;) {
        wall_radio_state_message_t r;
        portENTER_CRITICAL(&link->states_lock);
        const bool available = wall_radio_state_pop(link->radio_states, &r);
        portEXIT_CRITICAL(&link->states_lock);
        if (!available) break;
        state_msg_t m = { .source = r.source, .built_ms = (uint32_t)(r.rx_us / 1000), .len = r.len };
        memcpy(m.data, r.data, r.len);
        const uint32_t built_ms = m.built_ms && (int32_t)(now_ms - m.built_ms) > 0 ? m.built_ms : now_ms;
        if (m.data[0] == WALL_LAYOUT_WIRE_MAGIC) {
            if ((int32_t)(now_ms - built_ms) > WALL_LAYOUT_STALE_MS) continue;
            wall_layout_screen_t st;
            if (wall_layout_decode(&link->layout, m.data, m.len, m.source, built_ms, &st)) {
                st.observation_boot = r.boot;
                observe_screen(link, &st);
            }
            continue;
        }
        const uint64_t old_leader = link->layout.leader;
        const uint32_t old_leader_ms = link->layout.leader_ms;
        const bool changed = link->leading ? lead_seed(link, &m, now_ms)
                                           : receive_decision(link, m.source, m.data, m.len, built_ms, now_ms);
        if (old_leader != link->layout.leader || old_leader_ms != link->layout.leader_ms) {
            wall_layout_job_cancel(&s_layout_job);
        }
        __atomic_store_n(&link->ambiguous, wall_layout_ambiguous_edges(&link->layout, link->local_id), __ATOMIC_RELAXED);
        if (changed) layout_changed(link, NULL, 0);
    }
}

#include "wall_link_decide.inc"

static void update_sample_state(wall_link_handle_t link, uint32_t now_ms, bool still)
{
    wall_layout_screen_t cur;
    wall_state_fill(&link->state, &cur);
    const bool top_known = !link->zero_check.disturbed && cur.top_k != WALL_LAYOUT_K_UNKNOWN;
    const int16_t top_thresh = link->had_top_evidence ? WALL_Q_TOP_EVIDENCE_RELEASE_K : WALL_Q_TOP_EVIDENCE_K;
    const bool top_ev = top_known && cur.top_k >= top_thresh;
    if (!top_ev) link->top_change_ms = 0;
    else if (!link->zero_check.top_needs_proof && link->top_level_known && !link->had_top_evidence) link->top_change_ms = now_ms;
    link->top_level_known = top_known;
    link->had_top_evidence = top_ev;
    if (cur.bottom != WALL_LAYOUT_BOTTOM_UNKNOWN) {
        const bool bot_f = cur.bottom == WALL_LAYOUT_BOTTOM_F;
        if (bot_f && link->bottom_level_known && !link->had_bottom_f) link->bottom_change_ms = now_ms;
        else if (!bot_f) link->bottom_change_ms = 0;
        link->bottom_level_known = true;
        link->had_bottom_f = bot_f;
    } else {
        link->bottom_level_known = false;
        link->bottom_change_ms = 0;
    }
    if (link->remember_boot_proven) {
        if (!still) {
            link->remember_proven &= (uint8_t)~link->remember_boot_proven;
            link->remember_boot_proven = 0;
        } else if (link->started_ms && (int32_t)(now_ms - link->started_ms) >= SOFT_REBOOT_MOTION_GUARD_MS) {
            link->remember_boot_proven = 0;
        }
    }
    for (int e = 0; e < 4; ++e) {
        const uint8_t bit = (uint8_t)(1U << e);
        if ((link->remember_proven & bit) &&
            wall_link_remember_recontact_demotes(own_contact_ms(link, e), link->proven_ms[e], link->started_ms, BOOT_SETTLE_MS)) {
            link->remember_proven &= (uint8_t)~bit;
            link->remember_since_ms[e] = 0;
        }
    }
    layout_receive(link, now_ms);
    layout_send(link, now_ms);
    layout_decide(link, now_ms);
    remember_update(link, now_ms);
    if ((link->remember_proven & wall_link_remember_valid_mask(link->remember)) != link->remember_saved_proven) {
        remember_save(link);
    }
    zero_key(link, now_ms, still);
    report_contacts(link, now_ms);
    if (link->imu_ok) {
        const uint8_t m = motion_sample(link);
        const int64_t now = esp_timer_get_time();
        if (abs((int)m - (int)link->last_motion) > 8 || now - link->last_motion_report_us > MOTION_REPORT_MS * 1000LL) {
            link->last_motion = m;
            link->last_motion_report_us = now;
            const wall_link_evt_t evt = { .type = WALL_LINK_EVT_MOTION, .value = m, .aux = link->shake_edge };
            post(link, &evt);
        }
    }
}

static void sample_task(void *arg)
{
    wall_link_handle_t link = arg;
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t poll_ticks = pdMS_TO_TICKS(SAMPLE_PERIOD_MS);
    while (!__atomic_load_n(&link->stop_sampler, __ATOMIC_ACQUIRE)) {
        wall_magnetometer_pair_t magnetic = { 0 };
        const bool read = wall_magnetometer_read_pair(&magnetic) == ESP_OK;
        const int64_t now_us = esp_timer_get_time();
        const uint32_t now_ms = (uint32_t)(now_us / 1000);
        const bool still = !link->imu_ok || now_us - link->moving_us >= STILL_AFTER_US;
        if (read) {
            if (!link->started_ms) link->started_ms = now_ms ? now_ms : 1;
            wall_side_set_committed(&link->side, __atomic_load_n(&link->paired_mask, __ATOMIC_ACQUIRE));
            link->side_mask = wall_side_process(&link->side, magnetic.frame[0].ut[0], magnetic.frame[1].ut[0], now_ms);
            const int16_t raw[WALL_STATE_AXES] = {
                magnetic.frame[0].ut[0], magnetic.frame[0].ut[1], magnetic.frame[0].ut[2],
                magnetic.frame[1].ut[0], magnetic.frame[1].ut[1], magnetic.frame[1].ut[2],
            };
            const uint8_t y_epoch = link->turn.yaw_epoch && link->turn.yaw_valid ? link->turn.yaw_epoch : 0;
            wall_state_set_heading(&link->state, y_epoch, y_epoch ? link->turn.yaw_deg : WALL_LAYOUT_YAW_UNKNOWN);
            wall_state_sample(&link->state, raw, layout_up(link), link->side_mask, still, now_ms);
        } else {
            wall_state_no_sample(&link->state, now_ms);
        }
        update_sample_state(link, now_ms, still);
        const TickType_t next_wake = last_wake + poll_ticks;
        bool dwell_checked = false;
        while (!__atomic_load_n(&link->stop_sampler, __ATOMIC_ACQUIRE)) {
            const TickType_t now_tick = xTaskGetTickCount();
            const int32_t rem = (int32_t)(next_wake - now_tick);
            if (rem <= 0) { last_wake = (-rem >= (int32_t)poll_ticks) ? now_tick : next_wake; break; }
            TickType_t wait_ticks = (TickType_t)rem;
            bool dwell_wake = false;
            if (!dwell_checked && link->leading && link->layout.have_pending &&
                __atomic_load_n(&link->decide_busy, __ATOMIC_ACQUIRE) == DECIDE_IDLE) {
                const uint32_t now_ms_w = (uint32_t)(esp_timer_get_time() / 1000);
                const int32_t dwell_rem = (int32_t)WALL_LAYOUT_DWELL_MS - (int32_t)(now_ms_w - link->layout.pending_ms);
                if (dwell_rem <= 0) {
                    dwell_checked = true; link->decide_urgent = true; wait_ticks = 0; dwell_wake = true;
                } else {
                    const TickType_t d_ticks = pdMS_TO_TICKS((uint32_t)dwell_rem);
                    if (d_ticks < wait_ticks) { wait_ticks = d_ticks ? d_ticks : 1; dwell_wake = true; }
                }
            }
            const uint32_t notified = wait_ticks ? ulTaskNotifyTake(pdTRUE, wait_ticks) : 0;
            if (__atomic_load_n(&link->stop_sampler, __ATOMIC_ACQUIRE)) break;
            if (!notified && !dwell_wake) { last_wake = next_wake; break; }
            if (notified) dwell_checked = false;
            else if (dwell_wake) { dwell_checked = true; link->decide_urgent = true; }
            const uint32_t wake_ms = (uint32_t)(esp_timer_get_time() / 1000);
            layout_receive(link, wake_ms);
            if (__atomic_exchange_n(&link->swipe_urgent, false, __ATOMIC_ACQUIRE)) layout_send(link, wake_ms);
            layout_decide(link, wake_ms);
            report_contacts(link, wake_ms);
        }
    }
    __atomic_store_n(&link->sampler, NULL, __ATOMIC_RELEASE);
    vTaskDelete(NULL);
}

static void motor_off_cb(void *arg)
{
    wall_link_handle_t link = arg;
    if (s_buzz_lock && xSemaphoreTake(s_buzz_lock, portMAX_DELAY) == pdTRUE) {
        if (!link || esp_timer_get_time() >= __atomic_load_n(&link->buzz_until_us, __ATOMIC_ACQUIRE)) (void)bsp_motor_set(false);
        xSemaphoreGive(s_buzz_lock);
    } else if (!link || esp_timer_get_time() >= __atomic_load_n(&link->buzz_until_us, __ATOMIC_ACQUIRE)) {
        (void)bsp_motor_set(false);
    }
}

static esp_err_t read_local_device_id(uint64_t *out)
{
    uint8_t mac[6];
    const esp_err_t err = esp_read_mac(mac, ESP_MAC_WIFI_STA);
    if (err != ESP_OK) return err;
    uint64_t id = 0;
    for (int i = 0; i < 6; ++i) id = (id << 8) | mac[i];
    *out = id;
    return ESP_OK;
}

static void air_message(const mosaico_peer_message_t *message, int8_t rssi, void *ctx)
{
    wall_link_handle_t link = ctx;
    if (message->type != MOSAICO_PEER_MSG_GAME_EVENT || message->payload_len < 2 ||
        (uint16_t)(message->payload[0] | (message->payload[1] << 8)) != link->cfg.service_id) return;
    const size_t body_len = message->payload_len - 2U;
    if (body_len > WALL_LINK_PAYLOAD_SIZE) return;
    wall_link_evt_t evt = {
        .type = WALL_LINK_EVT_AIR, .peer = message->source_id, .len = (uint8_t)body_len,
        .rx_us = message->rx_us ? message->rx_us : esp_timer_get_time(), .rssi = rssi,
    };
    memcpy(evt.data, message->payload + 2, body_len);
    rssi_record(link->local_id, evt.peer, rssi, (uint32_t)(esp_timer_get_time() / 1000));
    post(link, &evt);
}

static void raw_message(const mosaico_peer_message_t *message, int8_t rssi, void *ctx)
{
    state_message(message, rssi, ctx);
    air_message(message, rssi, ctx);
}

esp_err_t wall_link_start(const wall_link_config_t *config, wall_link_handle_t *out)
{
    ESP_RETURN_ON_FALSE(config && out, ESP_ERR_INVALID_ARG, TAG, "bad arguments");
    const uint8_t service_low = (uint8_t)config->service_id;
    ESP_RETURN_ON_FALSE(service_low != WALL_LAYOUT_WIRE_MAGIC && service_low != WALL_LAYOUT_DECISION_MAGIC,
                        ESP_ERR_INVALID_ARG, TAG, "service_id low byte collides with layout magic");
    ESP_RETURN_ON_FALSE(config->decide_core == WALL_LINK_CORE_ANY || config->decide_core < portNUM_PROCESSORS,
                        ESP_ERR_INVALID_ARG, TAG, "invalid decide_core");
    const UBaseType_t sample_priority = config->sample_priority ? config->sample_priority : SAMPLE_TASK_PRIORITY;
    const UBaseType_t decide_priority = config->decide_priority ? config->decide_priority : DECIDE_TASK_PRIORITY;
    ESP_RETURN_ON_FALSE(sample_priority < (UBaseType_t)configMAX_PRIORITIES &&
                        decide_priority < (UBaseType_t)configMAX_PRIORITIES,
                        ESP_ERR_INVALID_ARG, TAG, "task priority out of range");
    ESP_RETURN_ON_FALSE(!__atomic_exchange_n(&s_started, true, __ATOMIC_ACQ_REL),
                        ESP_ERR_INVALID_STATE, TAG, "wall_link already started");

    wall_link_handle_t link = calloc(1, sizeof(*link));
    if (!link) { __atomic_store_n(&s_started, false, __ATOMIC_RELEASE); return ESP_ERR_NO_MEM; }
    if (!s_buzz_lock) s_buzz_lock = xSemaphoreCreateMutexStatic(&s_buzz_lock_storage);
    link->cfg = *config;
    s_zero_ns = config->nvs_zero_namespace ? config->nvs_zero_namespace : ZERO_NVS_NAMESPACE;
    s_layout_ns = config->nvs_layout_namespace ? config->nvs_layout_namespace : REMEMBER_NVS_NAMESPACE;
    wall_tilt_init(&link->tilt);
    esp_err_t ret = ESP_ERR_NO_MEM;
    link->queue = xQueueCreate(EVENT_QUEUE_DEPTH, sizeof(wall_link_evt_t));
    ESP_GOTO_ON_FALSE(link->queue, ESP_ERR_NO_MEM, fail, TAG, "queue");
    link->states_lock = (portMUX_TYPE)portMUX_INITIALIZER_UNLOCKED;
    link->radio_states = heap_caps_calloc_prefer(1, sizeof(*link->radio_states), 2,
                                                 MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT, MALLOC_CAP_8BIT);
    ESP_GOTO_ON_FALSE(link->radio_states, ESP_ERR_NO_MEM, fail, TAG, "radio states");
    wall_state_init(&link->state);
    ESP_GOTO_ON_ERROR(read_local_device_id(&link->local_id), fail, TAG, "read STA MAC");
    rssi_reset();

    mosaico_network_config_t net = MOSAICO_NETWORK_CONFIG_DEFAULT();
    net.network_id = config->network_id; net.channel = config->channel;
    memcpy(net.country, config->country, sizeof(net.country));
    net.event_cb = network_event; net.raw_message_cb = raw_message; net.user_ctx = link;
    net.topology_sync_interval_ms = TOPOLOGY_SYNC_MS;
    net.session.heartbeat_interval_ms = HEARTBEAT_MS; net.session.stale_timeout_ms = HEARTBEAT_STALE_MS;
    if (config->network_setup) ESP_GOTO_ON_ERROR(config->network_setup(&net), fail, TAG, "network setup");
    ESP_GOTO_ON_ERROR(mosaico_network_start(&net, &link->net), fail, TAG, "network");
    mosaico_network_snapshot_t snap = { 0 };
    ESP_GOTO_ON_ERROR(mosaico_network_get_snapshot(link->net, &snap), fail_net, TAG, "snapshot");
    if (snap.device_id) link->local_id = snap.device_id;
    wall_layout_init(&link->layout, link->local_id);
    link->layout.prefer_upright_flat = config->prefer_upright_flat;
    memset(&s_layout_job, 0, sizeof(s_layout_job));
    link->sent.top_k = link->sent.rx_k = link->sent.lx_k = WALL_LAYOUT_K_UNKNOWN;
    link->state_queued = link->sent;
    ESP_GOTO_ON_ERROR(mosaico_network_set_app_decides(link->net, true), fail_net, TAG, "app_decides");
    link->prompt_edge = WALL_LAYOUT_NO_PROMPT;

    if (config->use_sensors) {
        zero_load(link);
        wall_zero_check_init(&link->zero_check);
        remember_load(link);
        if (!config->no_boot_key) {
            const gpio_config_t key = { .pin_bit_mask = 1ULL << BSP_BUTTON_BOOT_GPIO,
                                        .mode = GPIO_MODE_INPUT, .pull_up_en = GPIO_PULLUP_ENABLE };
            link->boot_ok = gpio_config(&key) == ESP_OK;
        }
    }
    link->motor_ok = !config->no_motor && bsp_motor_init() == ESP_OK;
    if (link->motor_ok) {
        const esp_timer_create_args_t timer = { .callback = motor_off_cb, .arg = link, .name = "wall_buzz" };
        link->motor_ok = esp_timer_create(&timer, &link->motor_off) == ESP_OK;
    }
    if (config->use_sensors) {
        wall_side_init(&link->side);
        const wall_link_evt_t cal = { .type = WALL_LINK_EVT_CALIBRATION, .value = cal_state(link) };
        post(link, &cal);
        ESP_GOTO_ON_ERROR(wall_sensor_bus_init(), fail_net, TAG, "sensor bus");
        ESP_GOTO_ON_ERROR(wall_magnetometer_init(), fail_net, TAG, "magnetometers");
        link->mag_started = true;
        if (config->imu_start) {
            link->imu_ok = config->imu_start() == ESP_OK;
        } else if (wall_sensor_bus_lock(WALL_SENSOR_BUS_GATE_MS)) {
            const bsp_imu_config_t imu = BSP_IMU_CONFIG_DEFAULT();
            link->imu_ok = bsp_imu_init() == ESP_OK && bsp_imu_start(&imu) == ESP_OK;
            link->imu_owned = link->imu_ok;
            wall_sensor_bus_unlock();
        }
        const BaseType_t decide_core = config->decide_core == WALL_LINK_CORE_ANY ? tskNO_AFFINITY : (BaseType_t)config->decide_core;
        BaseType_t decider_ok = pdFAIL;
#if CONFIG_SPIRAM && CONFIG_FREERTOS_TASK_CREATE_ALLOW_EXT_MEM
        decider_ok = xTaskCreatePinnedToCoreWithCaps(decide_task, "wall_decide", DECIDE_TASK_STACK, link,
                                                     decide_priority, &link->decider, decide_core,
                                                     MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
#endif
        if (decider_ok != pdPASS) {
            decider_ok = xTaskCreatePinnedToCoreWithCaps(decide_task, "wall_decide", DECIDE_TASK_STACK, link,
                                                         decide_priority, &link->decider, decide_core,
                                                         MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        }
        ESP_GOTO_ON_FALSE(decider_ok == pdPASS, ESP_ERR_NO_MEM, fail_net, TAG, "decide task");
        TaskHandle_t sampler = NULL;
        ESP_GOTO_ON_FALSE(xTaskCreate(sample_task, "wall_sense", SAMPLE_TASK_STACK, link,
                                      sample_priority, &sampler) == pdPASS,
                          ESP_ERR_NO_MEM, fail_net, TAG, "sampling task");
        __atomic_store_n(&link->sampler, sampler, __ATOMIC_RELEASE);
    } else {
        const wall_link_evt_t evt = { .type = WALL_LINK_EVT_CALIBRATION, .value = WALL_CAL_READY };
        post(link, &evt);
    }
    ESP_LOGI(TAG, "started: device=%012" PRIx64 " network=0x%08" PRIx32 " channel=%u",
             link->local_id, config->network_id, config->channel);
    *out = link;
    return ESP_OK;

fail_net:
fail:
    wall_link_stop(link);
    return ret;
}

void wall_link_stop(wall_link_handle_t link)
{
    if (!link) return;
    TaskHandle_t sampler = __atomic_load_n(&link->sampler, __ATOMIC_ACQUIRE);
    if (sampler) {
        __atomic_store_n(&link->stop_sampler, true, __ATOMIC_RELEASE);
        xTaskNotifyGive(sampler);
        while (__atomic_load_n(&link->sampler, __ATOMIC_ACQUIRE) != NULL) vTaskDelay(1);
    }
    TaskHandle_t decider = __atomic_load_n(&link->decider, __ATOMIC_ACQUIRE);
    if (decider) {
        wall_layout_search_stop(true);
        __atomic_store_n(&link->stop_decider, true, __ATOMIC_RELEASE);
        xTaskNotifyGive(decider);
        while (__atomic_load_n(&link->decider, __ATOMIC_ACQUIRE) != NULL) vTaskDelay(1);
    }
    if (link->net) mosaico_network_stop(link->net);
    if (link->imu_owned && wall_sensor_bus_lock(WALL_SENSOR_BUS_GATE_MS)) {
        (void)bsp_imu_stop(); (void)bsp_imu_deinit();
        wall_sensor_bus_unlock();
    }
    if (link->mag_started) wall_magnetometer_deinit();
    if (link->motor_off) {
        (void)esp_timer_stop(link->motor_off); (void)esp_timer_delete(link->motor_off);
        (void)bsp_motor_set(false);
    }
    if (link->queue) vQueueDelete(link->queue);
    heap_caps_free(link->radio_states);
    free(link);
    __atomic_store_n(&s_started, false, __ATOMIC_RELEASE);
}

bool wall_link_receive(wall_link_handle_t link, wall_link_evt_t *evt)
{
    return link && evt && xQueueReceive(link->queue, evt, 0) == pdTRUE;
}

esp_err_t wall_link_get_topology(wall_link_handle_t link, wall_topology_t *out)
{
    ESP_RETURN_ON_FALSE(link && out, ESP_ERR_INVALID_ARG, TAG, "bad arguments");
    mosaico_network_snapshot_t snap = { 0 };
    ESP_RETURN_ON_ERROR(mosaico_network_get_snapshot(link->net, &snap), TAG, "snapshot");
    mosaico_network_node_t nodes[WALL_MAX_NODES];
    const size_t n = mosaico_network_get_nodes(link->net, nodes, WALL_MAX_NODES);
    memset(out, 0, sizeof(*out));
    out->local_id = snap.device_id;
    out->root_id = snap.root_id;
    out->topology_id = snap.topology_id;
    out->conflict = snap.conflict_flags != 0;
    out->node_count = (uint8_t)n;
    for (size_t i = 0; i < n; ++i) {
        out->nodes[i] = (wall_node_t) {
            .id = nodes[i].device_id, .x = nodes[i].x, .y = nodes[i].y, .rotation = nodes[i].rotation_degrees,
        };
    }
    return ESP_OK;
}

uint64_t wall_link_local_id(wall_link_handle_t link) { return link ? link->local_id : 0; }

bool wall_link_get_gravity(wall_link_handle_t link, float *gx, float *gy, float *gz)
{
    if (!link) return false;
    for (int tries = 0; tries < 8; ++tries) {
        const uint32_t seq0 = __atomic_load_n(&link->gravity_seq, __ATOMIC_ACQUIRE);
        if (seq0 & 1U) continue;
        if (!__atomic_load_n(&link->gravity_valid, __ATOMIC_RELAXED)) return false;
        const int32_t x = __atomic_load_n(&link->gravity_mg[0], __ATOMIC_RELAXED);
        const int32_t y = __atomic_load_n(&link->gravity_mg[1], __ATOMIC_RELAXED);
        const int32_t z = __atomic_load_n(&link->gravity_mg[2], __ATOMIC_RELAXED);
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        if (seq0 == __atomic_load_n(&link->gravity_seq, __ATOMIC_RELAXED)) {
            if (gx) *gx = (float)x * 1e-3f;
            if (gy) *gy = (float)y * 1e-3f;
            if (gz) *gz = (float)z * 1e-3f;
            return true;
        }
    }
    return false;
}

int wall_link_send(void *ctx, uint64_t dest, const uint8_t *data, size_t len)
{
    wall_link_handle_t link = ctx;
    if (!link || (len && !data)) return -1;
    return mosaico_network_send(link->net, dest, link->cfg.service_id, data, len) == ESP_OK ? 0 : -1;
}

int wall_link_broadcast(void *ctx, const uint8_t *data, size_t len)
{
    wall_link_handle_t link = ctx;
    if (!link || (len && !data)) return -1;
    return mosaico_network_broadcast(link->net, link->cfg.service_id, data, len) == ESP_OK ? 0 : -1;
}

int wall_link_announce(void *ctx, const uint8_t *data, size_t len)
{
    wall_link_handle_t link = ctx;
    if (!link || (len && !data) || len > WALL_LINK_PAYLOAD_SIZE) return -1;
    uint8_t frame[WALL_LINK_PAYLOAD_SIZE + 2];
    frame[0] = (uint8_t)link->cfg.service_id;
    frame[1] = (uint8_t)(link->cfg.service_id >> 8);
    if (len) memcpy(frame + 2, data, len);
    return mosaico_network_send_raw(link->net, MOSAICO_PEER_MSG_GAME_EVENT, frame, len + 2, 1) == ESP_OK ? 0 : -1;
}

void wall_link_edge_swipe(wall_link_handle_t link, uint8_t edge, uint8_t dir, uint32_t now_ms)
{
    if (!link || edge > 3 || (dir != WALL_LAYOUT_SWIPE_OUT && dir != WALL_LAYOUT_SWIPE_IN)) return;
    __atomic_store_n(&link->swipe_ms[dir][edge], now_ms ? now_ms : 1, __ATOMIC_RELAXED);
    __atomic_store_n(&link->swipe_urgent, true, __ATOMIC_RELEASE);
    TaskHandle_t sampler = __atomic_load_n(&link->sampler, __ATOMIC_ACQUIRE);
    if (sampler) xTaskNotifyGive(sampler);
}

uint8_t wall_link_prompt_edge(wall_link_handle_t link)
{
    return link ? __atomic_load_n(&link->prompt_edge, __ATOMIC_RELAXED) : WALL_LAYOUT_NO_PROMPT;
}

void wall_link_buzz(wall_link_handle_t link, uint8_t strength_percent, uint32_t duration_ms)
{
    if (!link || !link->motor_ok || !duration_ms || !s_buzz_lock) return;
    if (xSemaphoreTake(s_buzz_lock, portMAX_DELAY) != pdTRUE) return;
    const int64_t now = esp_timer_get_time();
    const int64_t want = now + (int64_t)duration_ms * 1000LL;
    const int64_t prev = __atomic_load_n(&link->buzz_until_us, __ATOMIC_ACQUIRE);
    const int64_t deadline = want > prev ? want : prev;
    const uint64_t wait_us = deadline > now ? (uint64_t)(deadline - now) : 0;
    if (wait_us && bsp_motor_set_strength(strength_percent) == ESP_OK) {
        __atomic_store_n(&link->buzz_until_us, deadline, __ATOMIC_RELEASE);
        if (esp_timer_restart(link->motor_off, wait_us) == ESP_ERR_INVALID_STATE) {
            (void)esp_timer_start_once(link->motor_off, wait_us);
        }
    }
    xSemaphoreGive(s_buzz_lock);
}
