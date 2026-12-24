/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "wall_link_priv.h"

#include <inttypes.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "bsp/imu.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_timer.h"

#define EVENT_QUEUE_DEPTH 48
#define SAMPLE_TASK_STACK 6144
#define SAMPLE_TASK_PRIORITY 6
#define DECIDE_TASK_STACK 4096
#define DECIDE_TASK_PRIORITY 4
#define TOPOLOGY_SYNC_MS 2500U
/* Allow for two forwarding hops and the return ACK under radio contention. */
#define APP_RETRY_INTERVAL_MS 400U
#define HEARTBEAT_MS 800U
#define HEARTBEAT_STALE_MS 6500U

_Static_assert(MOSAICO_WALL_PAYLOAD_SIZE == MOSAICO_NETWORK_APP_PAYLOAD_SIZE, "payload size mismatch");
_Static_assert(MOSAICO_WALL_WIRE_MAX <= MOSAICO_PEER_PAYLOAD_SIZE, "wall frames must fit peer payload");

static bool s_started;

static inline mosaico_edge_t up_to_edge(uint8_t up) { return up <= 3 ? (mosaico_edge_t)(MOSAICO_EDGE_TOP + up) : MOSAICO_EDGE_NONE; }
static inline double k_or_nan(int16_t k) { return k == MOSAICO_WALL_K_UNKNOWN ? (double)NAN : (double)k / 1000.0; }

void wall_link_post(mosaico_wall_link_handle_t link, const mosaico_wall_event_t *evt)
{
    if (xQueueSend(link->queue.handle, evt, 0) != pdTRUE) {
        ESP_LOGW(WALL_LINK_TAG, "event queue full, dropped type %u", (unsigned)evt->type);
    }
}

static void post_cal(mosaico_wall_link_handle_t link, mosaico_wall_cal_state_t state)
{
    const mosaico_wall_event_t evt = { .type = MOSAICO_WALL_EVENT_CALIBRATION, .data.calibration = { .state = state } };
    wall_link_post(link, &evt);
}

static bool admit_message(const mosaico_network_message_t *message, void *ctx)
{
    mosaico_wall_link_handle_t link = ctx;
    if (message->service_id != link->cfg.service_id) return false;
    mosaico_wall_event_t evt = {
        .type = MOSAICO_WALL_EVENT_MESSAGE,
        .data.message = {
            .peer_id = message->source_id,
            .rx_us = message->rx_us,
            .len = message->payload_len,
        },
    };
    memcpy(evt.data.message.data, message->payload, message->payload_len);
    return xQueueSend(link->queue.handle, &evt, 0) == pdTRUE;
}

static void network_event(const mosaico_network_event_t *event, void *ctx)
{
    mosaico_wall_link_handle_t link = (mosaico_wall_link_handle_t)ctx;
    mosaico_wall_event_t evt = { 0 };
    switch (event->type) {
    case MOSAICO_NETWORK_EVENT_TOPOLOGY_CHANGED:
    case MOSAICO_NETWORK_EVENT_TOPOLOGY_CONFLICT:
        evt.type = MOSAICO_WALL_EVENT_TOPOLOGY;
        break;
    case MOSAICO_NETWORK_EVENT_NEIGHBOR_ATTACHED:
    case MOSAICO_NETWORK_EVENT_NEIGHBOR_DETACHED: {
        const bool attached = event->type == MOSAICO_NETWORK_EVENT_NEIGHBOR_ATTACHED;
        const mosaico_edge_t local_edge = event->data.neighbor.local_edge, peer_edge = event->data.neighbor.peer_edge;
        evt.type = attached ? MOSAICO_WALL_EVENT_ATTACHED : MOSAICO_WALL_EVENT_DETACHED;
        evt.data.neighbor.peer_id = event->data.neighbor.peer_id;
        evt.data.neighbor.session_id = event->data.neighbor.session_id;
        evt.data.neighbor.local_edge = local_edge;
        evt.data.neighbor.peer_edge = peer_edge;
        if (local_edge >= MOSAICO_EDGE_TOP && local_edge <= MOSAICO_EDGE_LEFT) {
            const int e = (int)local_edge - (int)MOSAICO_EDGE_TOP;
            const uint64_t ep = wall_link_endpoint(event->data.neighbor.peer_id, peer_edge);
            if (!attached) {
                if (__atomic_load_n(&link->paired_endpoint[e], __ATOMIC_ACQUIRE) != ep) return;
                __atomic_and_fetch(&link->paired_mask, (uint8_t)~(1U << e), __ATOMIC_RELEASE);
                __atomic_store_n(&link->paired_endpoint[e], 0, __ATOMIC_RELEASE);
            } else {
                for (int k = 0; k < 4; ++k) {
                    const uint64_t on_k = wall_link_endpoint_peer(__atomic_load_n(&link->paired_endpoint[k], __ATOMIC_ACQUIRE));
                    if (k != e && on_k == event->data.neighbor.peer_id) {
                        if ((e & 1) && !(k & 1)) __atomic_or_fetch(&link->reject_mask, (uint8_t)(1U << k), __ATOMIC_RELEASE);
                        else { __atomic_or_fetch(&link->reject_mask, (uint8_t)(1U << e), __ATOMIC_RELEASE); return; }
                    }
                }
                __atomic_store_n(&link->paired_endpoint[e], ep, __ATOMIC_RELEASE);
                __atomic_or_fetch(&link->paired_mask, (uint8_t)(1U << e), __ATOMIC_RELEASE);
            }
        }
        ESP_LOGI(WALL_LINK_TAG, "neighbor %s: edge=%s peer=%012" PRIx64 " rot=%u peer_edge=%s",
                 attached ? "attached" : "detached", mosaico_edge_to_string(local_edge),
                 event->data.neighbor.peer_id, event->data.neighbor.relative_rotation, mosaico_edge_to_string(peer_edge));
        break;
    }
    case MOSAICO_NETWORK_EVENT_MESSAGE_DELIVERED:
    case MOSAICO_NETWORK_EVENT_MESSAGE_FAILED:
        if (event->data.delivery.service_id != link->cfg.service_id) return;
        evt.type = MOSAICO_WALL_EVENT_DELIVERY;
        evt.data.delivery.peer_id = event->data.delivery.destination_id;
        evt.data.delivery.message_id = event->data.delivery.message_id;
        evt.data.delivery.error = event->data.delivery.error;
        break;
    default: return;
    }
    wall_link_post(link, &evt);
}

void wall_link_report_contacts(mosaico_wall_link_handle_t link, uint32_t now_ms)
{
    const uint8_t released = __atomic_exchange_n(&link->reject_mask, 0, __ATOMIC_ACQUIRE);
    const uint8_t felt = link->side_mask | (link->decided & WALL_LINK_EDGES_TOP_BOTTOM);
    const uint8_t contacts = link->decided & (link->side_mask | WALL_LINK_EDGES_TOP_BOTTOM);
    for (int e = 0; e < 4; ++e) {
        const uint8_t bit = (uint8_t)(1U << e);
        if ((released | link->renew_mask) & bit) {
            link->quiet |= bit;
            link->quiet_until_ms[e] = now_ms + ((released & bit) ? WALL_LINK_GHOST_QUIET_MS : WALL_LINK_RENEW_QUIET_MS);
        }
        if ((link->quiet & bit) && (!(contacts & bit) || (int32_t)(now_ms - link->quiet_until_ms[e]) >= 0)) link->quiet &= (uint8_t)~bit;
        const bool present = (contacts & bit) && !(link->quiet & bit);
        if (present == ((link->reported & bit) != 0)) continue;
        const esp_err_t err = mosaico_network_set_contact(link->net, (mosaico_edge_t)(MOSAICO_EDGE_TOP + e), present, now_ms);
        if (err != ESP_OK) { ESP_LOGW(WALL_LINK_TAG, "set_contact failed: %s", esp_err_to_name(err)); continue; }
        link->reported ^= bit;
    }
    link->renew_mask = 0;
    if (felt != __atomic_load_n(&link->posted, __ATOMIC_RELAXED)) {
        __atomic_store_n(&link->posted, felt, __ATOMIC_RELEASE);
        const mosaico_wall_event_t evt = { .type = MOSAICO_WALL_EVENT_CONTACTS, .data.contacts = { .edge_mask = felt } };
        wall_link_post(link, &evt);
    }
}

static void build_local_input(mosaico_wall_link_handle_t link, const wall_magnetometer_pair_t *mag, bool has_mag,
                              bool swipe_only, uint32_t now_ms, bool still, mosaico_wall_local_input_t *in)
{
    memset(in, 0, sizeof(*in));
    in->now_ms = now_ms;
    in->has_mag = has_mag;
    in->swipe_only = swipe_only;
    if (has_mag && mag) {
        for (int a = 0; a < 3; ++a) { in->mag_ut[a] = mag->frame[0].ut[a]; in->mag_ut[a + 3] = mag->frame[1].ut[a]; }
    }
    in->up_edge = up_to_edge(link->tilt.up);
    in->still = still;
    in->have_gravity = link->tilt.have_gravity;
    if (link->tilt.have_gravity) {
        const float st = link->tilt.strength > 1.0f ? 1.0f : (link->tilt.strength < 0.0f ? 0.0f : link->tilt.strength);
        in->tilt_strength_pct = (uint8_t)lroundf(st * 100.0f);
        in->tilt_hint_edge = up_to_edge(wall_tilt_hint(&link->tilt));
    }
    in->turn_deg = link->turn.turned;
    in->yaw_epoch = link->turn.yaw_epoch;
    in->yaw_deg = (link->turn.yaw_epoch && link->turn.yaw_valid) ? link->turn.yaw_deg : MOSAICO_WALL_YAW_UNKNOWN;
    in->paired_mask = __atomic_load_n(&link->paired_mask, __ATOMIC_ACQUIRE);
    for (int e = 0; e < 4; ++e) {
        const uint64_t ep = __atomic_load_n(&link->paired_endpoint[e], __ATOMIC_ACQUIRE);
        in->paired_peer[e] = wall_link_endpoint_peer(ep);
        in->paired_peer_edge[e] = wall_link_endpoint_edge(ep);
        in->remember_peer[e] = link->remember[e];
        in->remember_peer_edge[e] = link->remember[e] ? up_to_edge(link->remember_edge[e] & 3U) : MOSAICO_EDGE_NONE;
        in->swipe_out_ms[e] = __atomic_load_n(&link->swipe_ms[MOSAICO_WALL_SWIPE_OUT][e], __ATOMIC_RELAXED);
        in->swipe_in_ms[e] = __atomic_load_n(&link->swipe_ms[MOSAICO_WALL_SWIPE_IN][e], __ATOMIC_RELAXED);
    }
    in->remember_proven_mask = link->remember_proven;
    in->force_wire = swipe_only || link->state_retry;
    wall_link_rssi_fill(link, now_ms, in);
}

static void handle_sample_outputs(mosaico_wall_link_handle_t link, const mosaico_wall_local_status_t *st,
                                  uint32_t now_ms, bool still)
{
    link->side_mask = st->side_mask;
    if (st->urgent_decide) link->decide_urgent = true;
    if (st->top_field_changed) {
        ESP_LOGI(WALL_LINK_TAG, "top field %s: k %.2f, expected %.2f, lower bound %.2f",
                 st->top_disturbed ? "disturbed (reduced weight)" : "recovered (full weight)",
                 (double)st->top_k_flips, (double)st->top_expected_flips, (double)st->top_floor_flips);
    }
    if (st->wire_due) {
        if (wall_link_radio_send_state(link, st->wire, st->wire_len, st->wire_changed)) {
            link->state_retry = false;
            mosaico_wall_engine_commit_wire(link->engine, st->wire_changed, now_ms);
            if (st->top_or_bottom_logged) {
                const mosaico_edge_t up = up_to_edge(link->tilt.up);
                ESP_LOGI(WALL_LINK_TAG, "magnets: top k %.2f, bottom %s (was %s), x %.2f %.2f, up %s%s",
                         k_or_nan(st->top_k), st->bottom_flipped ? "flipped" : "relaxed",
                         st->prev_bottom_flipped ? "flipped" : "relaxed", k_or_nan(st->rx_k), k_or_nan(st->lx_k),
                         up == MOSAICO_EDGE_NONE ? "flat" : mosaico_edge_to_string(up), still ? "" : ", handled");
            }
        } else {
            link->state_retry = true;
        }
    }
    if (st->cal_saved) {
        if (wall_link_zero_save(link) != ESP_OK) {
            post_cal(link, MOSAICO_WALL_CAL_FAILED);
        }
        post_cal(link, st->cal_state);
    } else if (st->cal_notice_valid) {
        ESP_LOGW(WALL_LINK_TAG, "zero point %s",
                 st->cal_notice == MOSAICO_WALL_CAL_FAILED ? "rejected" : "differs (repeat to confirm)");
        post_cal(link, st->cal_notice);
        post_cal(link, st->cal_state);
    }
    if (link->remember_boot_proven) {
        if (!still) { link->remember_proven &= (uint8_t)~link->remember_boot_proven; link->remember_boot_proven = 0; }
        else if (link->started_ms && (int32_t)(now_ms - link->started_ms) >= (int32_t)WALL_LINK_SOFT_REBOOT_MOTION_GUARD_MS) {
            link->remember_boot_proven = 0;
        }
    }
    for (int e = 0; e < 4; ++e) {
        const uint8_t bit = (uint8_t)(1U << e);
        if ((link->remember_proven & bit) &&
            wall_link_remember_recontact_demotes(st->own_contact_ms[e], link->proven_ms[e],
                                                 link->started_ms, WALL_LINK_BOOT_SETTLE_MS)) {
            link->remember_proven &= (uint8_t)~bit;
            link->remember_since_ms[e] = 0;
        }
    }
}

static bool imu_still(mosaico_wall_link_handle_t link, int64_t now_us)
{
    return !link->imu_started || (link->imu_samples >= WALL_LINK_IMU_WARMUP_SAMPLES &&
                                  now_us - link->moving_us >= WALL_LINK_STILL_AFTER_US);
}

static void process_zero_request(mosaico_wall_link_handle_t link, uint32_t now_ms)
{
    if (!__atomic_exchange_n(&link->zero_req_pending, false, __ATOMIC_ACQUIRE)) return;
    /* Pressing BOOT can move the board. The measurement window already
     * waits for a continuous run of stationary samples after IMU warmup. */
    if (!link->imu_started) {
        ESP_LOGW(WALL_LINK_TAG, "zero calibration rejected: IMU unavailable");
        mosaico_wall_engine_state_t es;
        mosaico_wall_engine_state(link->engine, now_ms, &es);
        post_cal(link, MOSAICO_WALL_CAL_FAILED);
        post_cal(link, es.cal_state);
        return;
    }
    const uint8_t y_ep = (link->turn.yaw_epoch && link->turn.yaw_valid) ? link->turn.yaw_epoch : 0;
    mosaico_wall_engine_request_zero(link->engine, now_ms, y_ep, y_ep ? link->turn.yaw_deg : MOSAICO_WALL_YAW_UNKNOWN);
    ESP_LOGI(WALL_LINK_TAG, "zero calibration started");
    post_cal(link, MOSAICO_WALL_CAL_MEASURING);
}

static void sample_task(void *arg)
{
    mosaico_wall_link_handle_t link = (mosaico_wall_link_handle_t)arg;
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(WALL_LINK_SAMPLE_PERIOD_MS);
    const TickType_t poll_ticks = period ? period : 1;
    while (!__atomic_load_n(&link->stop_sampler, __ATOMIC_ACQUIRE)) {
        wall_magnetometer_pair_t magnetic = { 0 };
        const bool has_mag = wall_magnetometer_read_pair(&magnetic) == ESP_OK;
        if (link->imu_started) wall_link_imu_sample(link);
        const int64_t now_us = esp_timer_get_time();
        const uint32_t now_ms = (uint32_t)(now_us / 1000);
        const bool still = imu_still(link, now_us);
        if (has_mag && !link->started_ms) link->started_ms = now_ms ? now_ms : 1;

        wall_link_radio_receive(link, now_ms);
        process_zero_request(link, now_ms);
        mosaico_wall_local_input_t in;
        mosaico_wall_local_status_t st;
        build_local_input(link, &magnetic, has_mag, false, now_ms, still, &in);
        mosaico_wall_engine_sample(link->engine, &in, &st);
        handle_sample_outputs(link, &st, now_ms, still);
        wall_link_layout_decide(link, now_ms);
        wall_link_remember_step(link, &st, now_ms);
        wall_link_report_contacts(link, now_ms);

        const TickType_t next_wake = last_wake + poll_ticks;
        bool dwell_checked = false;
        while (!__atomic_load_n(&link->stop_sampler, __ATOMIC_ACQUIRE)) {
            const TickType_t now_tick = xTaskGetTickCount();
            const int32_t rem = (int32_t)(next_wake - now_tick);
            if (rem <= 0) { last_wake = (-rem >= (int32_t)poll_ticks) ? now_tick : next_wake; break; }
            TickType_t wait_ticks = (TickType_t)rem;
            bool dwell_wake = false;
            if (!dwell_checked && link->leading &&
                __atomic_load_n(&link->decide_busy, __ATOMIC_ACQUIRE) == WALL_LINK_DECIDE_IDLE) {
                const uint32_t nw = (uint32_t)(esp_timer_get_time() / 1000);
                mosaico_wall_engine_state_t es;
                mosaico_wall_engine_state(link->engine, nw, &es);
                if (es.has_pending) {
                    const int32_t dr = (int32_t)MOSAICO_WALL_DWELL_MS - (int32_t)(nw - es.pending_ms);
                    if (dr <= 0) { dwell_checked = true; link->decide_urgent = true; wait_ticks = 0; dwell_wake = true; }
                    else {
                        const TickType_t dt = pdMS_TO_TICKS((uint32_t)dr);
                        if (dt < wait_ticks) { wait_ticks = dt ? dt : 1; dwell_wake = true; }
                    }
                }
            }
            const bool notified = wait_ticks && xSemaphoreTake(link->sample_wake, wait_ticks) == pdTRUE;
            if (__atomic_load_n(&link->stop_sampler, __ATOMIC_ACQUIRE)) break;
            if (!notified && !dwell_wake) { last_wake = next_wake; break; }
            if (notified) dwell_checked = false;
            else { dwell_checked = true; link->decide_urgent = true; }

            const int64_t wake_us = esp_timer_get_time();
            const uint32_t wake_ms = (uint32_t)(wake_us / 1000);
            const bool wake_still = imu_still(link, wake_us);
            wall_link_radio_receive(link, wake_ms);
            process_zero_request(link, wake_ms);
            if (__atomic_exchange_n(&link->swipe_urgent, false, __ATOMIC_ACQUIRE)) {
                build_local_input(link, NULL, false, true, wake_ms, wake_still, &in);
                mosaico_wall_engine_sample(link->engine, &in, &st);
                handle_sample_outputs(link, &st, wake_ms, wake_still);
            }
            wall_link_layout_decide(link, wake_ms);
            wall_link_report_contacts(link, wake_ms);
        }
    }
    __atomic_store_n(&link->sampler, NULL, __ATOMIC_RELEASE);
    vTaskDelete(NULL);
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

esp_err_t mosaico_wall_link_start(const mosaico_wall_link_config_t *config, mosaico_wall_link_handle_t *out)
{
    ESP_RETURN_ON_FALSE(out, ESP_ERR_INVALID_ARG, WALL_LINK_TAG, "output handle is null");
    const mosaico_wall_link_config_t active =
        config ? *config : (mosaico_wall_link_config_t)MOSAICO_WALL_LINK_CONFIG_DEFAULT();
    const UBaseType_t sample_prio = active.sample_priority ? active.sample_priority : SAMPLE_TASK_PRIORITY;
    const UBaseType_t decide_prio = active.decide_priority ? active.decide_priority : DECIDE_TASK_PRIORITY;
    ESP_RETURN_ON_FALSE(active.network_id != 0 && active.service_id != 0 &&
                        sample_prio < (UBaseType_t)configMAX_PRIORITIES &&
                        decide_prio < (UBaseType_t)configMAX_PRIORITIES,
                        ESP_ERR_INVALID_ARG, WALL_LINK_TAG, "invalid wall_link configuration");
    ESP_RETURN_ON_FALSE(!__atomic_exchange_n(&s_started, true, __ATOMIC_ACQ_REL),
                        ESP_ERR_INVALID_STATE, WALL_LINK_TAG, "wall_link already started");

    mosaico_wall_link_handle_t link = (mosaico_wall_link_handle_t)calloc(1, sizeof(*link));
    if (!link) { __atomic_store_n(&s_started, false, __ATOMIC_RELEASE); return ESP_ERR_NO_MEM; }
    link->cfg = active;
    link->prompt_edge = MOSAICO_EDGE_NONE;
    link->states_lock = (portMUX_TYPE)portMUX_INITIALIZER_UNLOCKED;
    link->rssi_lock = (portMUX_TYPE)portMUX_INITIALIZER_UNLOCKED;
    wall_tilt_init(&link->tilt);

    esp_err_t ret = ESP_ERR_NO_MEM;
    ESP_GOTO_ON_FALSE(mosaico_queue_init(&link->queue, EVENT_QUEUE_DEPTH, sizeof(mosaico_wall_event_t)),
                      ESP_ERR_NO_MEM, fail, WALL_LINK_TAG, "wall event queue");
    link->sample_wake = xSemaphoreCreateBinary();
    link->decide_wake = xSemaphoreCreateBinary();
    ESP_GOTO_ON_FALSE(link->sample_wake && link->decide_wake,
                      ESP_ERR_NO_MEM, fail, WALL_LINK_TAG, "wall synchronization");
    link->radio_states = (wall_radio_state_t *)heap_caps_calloc_prefer(
        1, sizeof(*link->radio_states), 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT, MALLOC_CAP_8BIT);
    ESP_GOTO_ON_FALSE(link->radio_states, ESP_ERR_NO_MEM, fail, WALL_LINK_TAG, "radio mailbox");
    ESP_GOTO_ON_ERROR(read_local_device_id(&link->local_id), fail, WALL_LINK_TAG, "read STA MAC");

    /* Radio callbacks only write the mailbox until the sampler starts. */
    link->engine = mosaico_wall_engine_create(link->local_id);
    ESP_GOTO_ON_FALSE(link->engine, ESP_ERR_NO_MEM, fail, WALL_LINK_TAG, "wall layout engine");

    mosaico_network_config_t net = MOSAICO_NETWORK_CONFIG_DEFAULT();
    net.network_id = active.network_id; net.channel = active.channel;
    memcpy(net.country, active.country, sizeof(net.country));
    net.fixed_rate_6m = true; net.session.app_decides = true;
    net.session.heartbeat_interval_ms = HEARTBEAT_MS; net.session.stale_timeout_ms = HEARTBEAT_STALE_MS;
    net.topology_sync_interval_ms = TOPOLOGY_SYNC_MS;
    net.app_retry_interval_ms = APP_RETRY_INTERVAL_MS;
    net.message_admit = admit_message;
    net.event_cb = network_event; net.raw_message_cb = wall_link_raw_message_cb; net.user_ctx = link;
    ESP_GOTO_ON_ERROR(mosaico_network_start(&net, &link->net), fail, WALL_LINK_TAG, "mosaico_network_start");

    /* Managed Wi-Fi initializes NVS even when the application has not done so. */
    wall_link_zero_load(link);
    wall_link_remember_load(link);

    mosaico_wall_engine_state_t es;
    mosaico_wall_engine_state(link->engine, 0, &es);
    post_cal(link, es.cal_state);
    ESP_GOTO_ON_ERROR(wall_magnetometer_init(), fail, WALL_LINK_TAG, "magnetometers");
    link->mag_started = true;

    if (bsp_imu_init() == ESP_OK) {
        link->imu_inited = true;
        const bsp_imu_config_t imu = BSP_IMU_CONFIG_DEFAULT();
        if (bsp_imu_start(&imu) == ESP_OK) link->imu_started = true;
        else { ESP_LOGW(WALL_LINK_TAG, "IMU start failed; continuing without tilt/yaw"); (void)bsp_imu_deinit(); link->imu_inited = false; }
    } else {
        ESP_LOGW(WALL_LINK_TAG, "IMU init failed; continuing without tilt/yaw");
    }

    BaseType_t ok = pdFAIL;
#if CONFIG_SPIRAM && CONFIG_FREERTOS_TASK_CREATE_ALLOW_EXT_MEM
    ok = xTaskCreatePinnedToCoreWithCaps(wall_link_decide_task, "wall_decide", DECIDE_TASK_STACK, link, decide_prio, &link->decider, tskNO_AFFINITY, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
#endif
    if (ok != pdPASS) ok = xTaskCreatePinnedToCoreWithCaps(wall_link_decide_task, "wall_decide", DECIDE_TASK_STACK, link, decide_prio, &link->decider, tskNO_AFFINITY, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    ESP_GOTO_ON_FALSE(ok == pdPASS, ESP_ERR_NO_MEM, fail, WALL_LINK_TAG, "decide task");
    TaskHandle_t sampler = NULL;
    ESP_GOTO_ON_FALSE(xTaskCreate(sample_task, "wall_sense", SAMPLE_TASK_STACK, link, sample_prio, &sampler) == pdPASS, ESP_ERR_NO_MEM, fail, WALL_LINK_TAG, "sample task");
    __atomic_store_n(&link->sampler, sampler, __ATOMIC_RELEASE);

    ESP_LOGI(WALL_LINK_TAG, "started: device=%012" PRIx64 " network=0x%08" PRIx32 " channel=%u",
             link->local_id, active.network_id, (unsigned)active.channel);
    *out = link;
    return ESP_OK;

fail:
    (void)mosaico_wall_link_stop(link);
    return ret;
}

esp_err_t mosaico_wall_link_stop(mosaico_wall_link_handle_t link)
{
    if (!link) return ESP_ERR_INVALID_ARG;
    esp_err_t ret = ESP_OK;
    /* The sampler uses the network and submits jobs. Stop it before either dependency. */
    if (__atomic_load_n(&link->sampler, __ATOMIC_ACQUIRE)) {
        __atomic_store_n(&link->stop_sampler, true, __ATOMIC_RELEASE);
        xSemaphoreGive(link->sample_wake);
        while (__atomic_load_n(&link->sampler, __ATOMIC_ACQUIRE) != NULL) vTaskDelay(1);
    }
    TaskHandle_t decider = __atomic_load_n(&link->decider, __ATOMIC_ACQUIRE);
    if (decider) {
        mosaico_wall_engine_stop_search(link->engine, true);
        __atomic_store_n(&link->stop_decider, true, __ATOMIC_RELEASE);
        xSemaphoreGive(link->decide_wake);
        while (__atomic_load_n(&link->decider, __ATOMIC_ACQUIRE) != NULL) vTaskDelay(1);
        /* Self-deletion with caps allocates a cleanup task and can abort
         * if we are rolling back a failed allocation during startup. */
        vTaskDeleteWithCaps(decider);
    }
    if (link->net) ret = mosaico_network_stop(link->net);
    if (link->imu_inited) {
        const esp_err_t err = bsp_imu_deinit();
        if (ret == ESP_OK) ret = err;
    }
    if (link->mag_started) {
        const esp_err_t err = wall_magnetometer_deinit();
        if (ret == ESP_OK) ret = err;
    }
    mosaico_wall_engine_destroy(link->engine);
    heap_caps_free(link->radio_states);
    if (link->sample_wake) vSemaphoreDelete(link->sample_wake);
    if (link->decide_wake) vSemaphoreDelete(link->decide_wake);
    mosaico_queue_deinit(&link->queue);
    free(link);
    __atomic_store_n(&s_started, false, __ATOMIC_RELEASE);
    return ret;
}

bool mosaico_wall_link_receive(mosaico_wall_link_handle_t link, mosaico_wall_event_t *evt, uint32_t timeout_ms)
{
    return link && evt && xQueueReceive(link->queue.handle, evt, timeout_ms == UINT32_MAX ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms)) == pdTRUE;
}
esp_err_t mosaico_wall_link_get_snapshot(mosaico_wall_link_handle_t link, mosaico_network_snapshot_t *snapshot)
{
    ESP_RETURN_ON_FALSE(link && snapshot, ESP_ERR_INVALID_ARG, WALL_LINK_TAG, "bad arguments");
    return mosaico_network_get_snapshot(link->net, snapshot);
}
void mosaico_wall_link_get_edges(mosaico_wall_link_handle_t link, uint8_t *contacts, uint8_t *joined)
{
    const uint8_t felt = link ? __atomic_load_n(&link->posted, __ATOMIC_ACQUIRE) : 0;
    if (contacts) *contacts = felt;
    if (joined) *joined = link ? felt & __atomic_load_n(&link->paired_mask, __ATOMIC_ACQUIRE) : 0;
}

size_t mosaico_wall_link_get_nodes(mosaico_wall_link_handle_t link, mosaico_network_node_t *nodes, size_t capacity) { return (link && nodes && capacity) ? mosaico_network_get_nodes(link->net, nodes, capacity) : 0; }
uint64_t mosaico_wall_link_local_id(mosaico_wall_link_handle_t link) { return link ? link->local_id : 0; }
mosaico_edge_t mosaico_wall_link_prompt_edge(mosaico_wall_link_handle_t link) { return link ? __atomic_load_n(&link->prompt_edge, __ATOMIC_RELAXED) : MOSAICO_EDGE_NONE; }
esp_err_t mosaico_wall_link_send(mosaico_wall_link_handle_t link, uint64_t dest_id, const uint8_t *data, size_t len)
{
    ESP_RETURN_ON_FALSE(link && (!len || data), ESP_ERR_INVALID_ARG, WALL_LINK_TAG, "bad arguments");
    return mosaico_network_send(link->net, dest_id, link->cfg.service_id, data, len);
}
esp_err_t mosaico_wall_link_broadcast(mosaico_wall_link_handle_t link, const uint8_t *data, size_t len)
{
    ESP_RETURN_ON_FALSE(link && (!len || data), ESP_ERR_INVALID_ARG, WALL_LINK_TAG, "bad arguments");
    return mosaico_network_broadcast(link->net, link->cfg.service_id, data, len);
}
esp_err_t mosaico_wall_link_edge_swipe(mosaico_wall_link_handle_t link, mosaico_edge_t edge, mosaico_wall_swipe_dir_t dir, uint32_t now_ms)
{
    ESP_RETURN_ON_FALSE(link && edge >= MOSAICO_EDGE_TOP && edge <= MOSAICO_EDGE_LEFT &&
                        (dir == MOSAICO_WALL_SWIPE_OUT || dir == MOSAICO_WALL_SWIPE_IN),
                        ESP_ERR_INVALID_ARG, WALL_LINK_TAG, "invalid swipe arguments");
    __atomic_store_n(&link->swipe_ms[dir][(int)edge - (int)MOSAICO_EDGE_TOP], now_ms ? now_ms : 1, __ATOMIC_RELAXED);
    __atomic_store_n(&link->swipe_urgent, true, __ATOMIC_RELEASE);
    xSemaphoreGive(link->sample_wake);
    return ESP_OK;
}
esp_err_t mosaico_wall_link_start_zero_calibration(mosaico_wall_link_handle_t link)
{
    ESP_RETURN_ON_FALSE(link, ESP_ERR_INVALID_ARG, WALL_LINK_TAG, "link handle is null");
    __atomic_store_n(&link->zero_req_pending, true, __ATOMIC_RELEASE);
    xSemaphoreGive(link->sample_wake);
    return ESP_OK;
}
void mosaico_wall_link_mute_tilt(mosaico_wall_link_handle_t link, uint32_t duration_ms)
{
    if (!link || !duration_ms) return;
    const int64_t until = esp_timer_get_time() + (int64_t)duration_ms * 1000LL;
    int64_t cur = __atomic_load_n(&link->mute_tilt_until_us, __ATOMIC_ACQUIRE);
    while (until > cur && !__atomic_compare_exchange_n(&link->mute_tilt_until_us, &cur, until, false, __ATOMIC_RELEASE, __ATOMIC_ACQUIRE)) {}
}
