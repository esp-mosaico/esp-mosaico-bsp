/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "wall_link_priv.h"

#include <inttypes.h>
#include <stdio.h>

#include "esp_log.h"
#include "esp_timer.h"

#define LAYOUT_TEXT 320

void wall_link_log_layout(mosaico_wall_link_handle_t link, const mosaico_wall_solve_stats_t *stats, int64_t took_us)
{
    char text[LAYOUT_TEXT];
    mosaico_wall_engine_format_decided(link->engine, text, sizeof(text));
    if (stats) {
        ESP_LOGI(WALL_LINK_TAG, "layout: %s (score %.1f, %d near, %d nodes, %lld us)", text, (double)stats->best,
                 stats->near, stats->nodes, (long long)took_us);
    } else {
        mosaico_wall_engine_state_t es;
        mosaico_wall_engine_state(link->engine, 0, &es);
        ESP_LOGI(WALL_LINK_TAG, "layout from %012" PRIx64 ": %s", es.remote_leader, text);
    }
}

void wall_link_decide_task(void *arg)
{
    mosaico_wall_link_handle_t link = (mosaico_wall_link_handle_t)arg;
    for (;;) {
        (void)xSemaphoreTake(link->decide_wake, portMAX_DELAY);
        if (__atomic_load_n(&link->stop_decider, __ATOMIC_ACQUIRE)) break;
        if (__atomic_load_n(&link->decide_busy, __ATOMIC_ACQUIRE) == WALL_LINK_DECIDE_RUNNING) {
            const int64_t t0 = esp_timer_get_time();
            mosaico_wall_engine_run_async(link->engine);
            link->worker_took_us = esp_timer_get_time() - t0;
            __atomic_store_n(&link->decide_busy, WALL_LINK_DECIDE_DONE, __ATOMIC_RELEASE);
            xSemaphoreGive(link->sample_wake);
        }
    }
    /* Acknowledge the last access to link. The owner releases our stack. */
    __atomic_store_n(&link->decider, NULL, __ATOMIC_RELEASE);
    for (;;) vTaskSuspend(NULL);
}

static inline void publish_prompt(mosaico_wall_link_handle_t link, uint32_t now_ms)
{
    mosaico_wall_engine_state_t es;
    mosaico_wall_engine_state(link->engine, now_ms, &es);
    __atomic_store_n(&link->prompt_edge, es.prompt_edge, __ATOMIC_RELAXED);
}

static void layout_apply(mosaico_wall_link_handle_t link, uint32_t now_ms)
{
    for (int e = 0; e < 4; ++e) {
        const uint8_t bit = (uint8_t)(1U << e);
        const mosaico_edge_t edge = (mosaico_edge_t)(MOSAICO_EDGE_TOP + e);
        uint64_t peer = 0;
        mosaico_edge_t pe = MOSAICO_EDGE_NONE;
        bool admissible = false;
        const bool want = mosaico_wall_engine_partner(link->engine, edge, &peer, &pe, &admissible, now_ms) && admissible;
        const uint64_t actual = __atomic_load_n(&link->paired_endpoint[e], __ATOMIC_ACQUIRE);
        link->decided = want ? (uint8_t)(link->decided | bit) : (uint8_t)(link->decided & ~bit);
        if (!want) {
            if (link->want_peer[e]) {
                (void)mosaico_network_forget_neighbor(link->net, edge);
                link->want_peer[e] = 0;
                link->want_edge[e] = MOSAICO_EDGE_NONE;
            }
            continue;
        }
        const bool formed = actual == wall_link_endpoint(peer, pe);
        const bool changed = link->want_peer[e] != peer || link->want_edge[e] != pe;
        const bool again = !formed && (int32_t)(now_ms - link->want_ms[e]) >= (int32_t)WALL_LINK_EXPECT_AGAIN_MS;
        if ((changed || again) && actual && !formed) link->renew_mask |= bit;
        if (changed || again) {
            (void)mosaico_network_expect_neighbor(link->net, edge, peer, pe);
            link->want_peer[e] = peer;
            link->want_edge[e] = pe;
            link->want_ms[e] = now_ms;
        }
    }
    publish_prompt(link, now_ms);
}

static void lead_send(mosaico_wall_link_handle_t link, uint32_t now_ms)
{
    if (!mosaico_wall_engine_holds_decision(link->engine, link->hold_ms,
                                            link->handover == WALL_LINK_HANDOVER_SHORT, now_ms)) {
        wall_link_radio_send_decision(link, now_ms);
    }
}

bool wall_link_lead_seed(mosaico_wall_link_handle_t link, uint64_t source, const uint8_t *data, size_t len, uint32_t now_ms)
{
    if (link->handover == WALL_LINK_HANDOVER_TAKEN ||
        (int32_t)(now_ms - link->hold_ms) >= (int32_t)MOSAICO_WALL_HOLD_DECISION_MS) return false;
    const mosaico_wall_seed_result_t got = mosaico_wall_engine_seed_decision(link->engine, source, data, len, now_ms);
    if (got != MOSAICO_WALL_SEED_NONE) {
        link->handover = got == MOSAICO_WALL_SEEDED ? WALL_LINK_HANDOVER_TAKEN : WALL_LINK_HANDOVER_SHORT;
    }
    return got == MOSAICO_WALL_SEEDED;
}

static void hand_over(mosaico_wall_link_handle_t link, const mosaico_wall_engine_state_t *es, uint32_t now_ms)
{
    link->handing_over &= !es->decided_remote && !es->decided_empty &&
                          (int32_t)(now_ms - link->gave_up_ms) < (int32_t)MOSAICO_WALL_HOLD_DECISION_MS;
    if (link->handing_over) wall_link_radio_send_decision(link, now_ms);
}

void wall_link_layout_decide(mosaico_wall_link_handle_t link, uint32_t now_ms)
{
    unsigned changes = 0;
    bool role_changed = false;
    mosaico_wall_engine_state_t es;
    mosaico_wall_engine_state(link->engine, now_ms, &es);
    const bool leading = es.leader == link->local_id;
    if (leading != link->leading) {
        link->leading = leading;
        if (leading) { link->hold_ms = now_ms; link->handover = WALL_LINK_HANDOVER_NONE; }
        else { link->gave_up_ms = now_ms; link->handing_over = true; mosaico_wall_engine_clear_yaw(link->engine); }
        if (!leading && es.decided_remote) mosaico_wall_engine_cancel_job(link->engine);
        else { mosaico_wall_engine_invalidate_job(link->engine, now_ms); role_changed = true; }
        ESP_LOGI(WALL_LINK_TAG, "layout: %s", leading ? "leader" : "follower");
    }

    uint8_t done = WALL_LINK_DECIDE_DONE;
    if (__atomic_compare_exchange_n(&link->decide_busy, &done, WALL_LINK_DECIDE_CONSUMING, false,
                                    __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        link->decide_took_us = link->worker_took_us;
        changes |= mosaico_wall_engine_finish_async(link->engine, link->decide_job_id, now_ms, &link->decide_stats);
        __atomic_store_n(&link->decide_busy, WALL_LINK_DECIDE_IDLE, __ATOMIC_RELEASE);
    }

    if (!link->decide_urgent && (int32_t)(now_ms - link->decide_ms) < (int32_t)MOSAICO_WALL_DECIDE_EVERY_MS) {
        if (changes & MOSAICO_WALL_JOB_CHANGED) {
            link->decide_stats.changed = true;
            wall_link_log_layout(link, &link->decide_stats, link->decide_took_us);
        }
        mosaico_wall_engine_state(link->engine, now_ms, &es);
        const bool hold_empty = leading && es.decided_empty &&
                                mosaico_wall_engine_holds_decision(link->engine, link->hold_ms,
                                                                   link->handover == WALL_LINK_HANDOVER_SHORT, now_ms);
        if (leading && (changes || role_changed || link->decision_retry)) lead_send(link, now_ms);
        if (!leading && link->decision_retry) hand_over(link, &es, now_ms);
        if ((changes || role_changed) && !hold_empty) layout_apply(link, now_ms);
        else publish_prompt(link, now_ms);
        return;
    }

    link->decide_urgent = false;
    link->decide_ms = now_ms;
    if (leading) {
        uint8_t idle = WALL_LINK_DECIDE_IDLE;
        const bool exclusive = __atomic_compare_exchange_n(&link->decide_busy, &idle, WALL_LINK_DECIDE_CONSUMING, false,
                                                           __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
        const unsigned stepped = mosaico_wall_engine_job_step(link->engine, now_ms, exclusive, &link->decide_stats);
        if (stepped & MOSAICO_WALL_JOB_STOP) mosaico_wall_engine_stop_search(link->engine, true);
        changes |= stepped & (unsigned)~MOSAICO_WALL_JOB_STOP;
        if (exclusive) {
            if (stepped & MOSAICO_WALL_JOB_SEARCH) {
                __atomic_store_n(&link->decide_busy, WALL_LINK_DECIDE_FILLING, __ATOMIC_RELEASE);
                link->decide_job_id = mosaico_wall_engine_begin_async(link->engine, now_ms);
                __atomic_store_n(&link->decide_busy, WALL_LINK_DECIDE_RUNNING, __ATOMIC_RELEASE);
                xSemaphoreGive(link->decide_wake);
            } else {
                __atomic_store_n(&link->decide_busy, WALL_LINK_DECIDE_IDLE, __ATOMIC_RELEASE);
            }
        }
    }

    if (changes & MOSAICO_WALL_JOB_CHANGED) {
        link->decide_stats.changed = true;
        wall_link_log_layout(link, &link->decide_stats, link->decide_took_us);
    }
    mosaico_wall_engine_state(link->engine, now_ms, &es);
    if (leading) lead_send(link, now_ms);
    else hand_over(link, &es, now_ms);
    if (leading && es.decided_empty &&
        mosaico_wall_engine_holds_decision(link->engine, link->hold_ms,
                                           link->handover == WALL_LINK_HANDOVER_SHORT, now_ms)) {
        publish_prompt(link, now_ms);
    } else {
        layout_apply(link, now_ms);
    }
}
