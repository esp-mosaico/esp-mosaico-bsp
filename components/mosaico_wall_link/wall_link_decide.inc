/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
static void decide_task(void *arg)
{
    wall_link_handle_t link = arg;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (__atomic_load_n(&link->stop_decider, __ATOMIC_ACQUIRE)) break;
        if (__atomic_load_n(&link->decide_busy, __ATOMIC_ACQUIRE) == DECIDE_RUNNING) {
            const int64_t t0 = esp_timer_get_time();
            wall_layout_analyze_bounded(&s_decide_layout, link->decide_at_ms, &s_layout_job.submitted,
                                        wall_layout_job_nodes(&s_layout_job), true, &s_decide_result);
            s_decide_took_us = esp_timer_get_time() - t0;
            __atomic_store_n(&link->decide_busy, DECIDE_DONE, __ATOMIC_RELEASE);
            TaskHandle_t sampler = __atomic_load_n(&link->sampler, __ATOMIC_ACQUIRE);
            if (sampler) xTaskNotifyGive(sampler);
        }
    }
    __atomic_store_n(&link->decider, NULL, __ATOMIC_RELEASE);
    vTaskDeleteWithCaps(NULL);
}

static void decide_release(wall_link_handle_t link)
{
    __atomic_store_n(&link->decide_busy, DECIDE_IDLE, __ATOMIC_RELEASE);
}

static void decide_publish(wall_link_handle_t link, unsigned flags)
{
    __atomic_store_n(&link->ambiguous, wall_layout_ambiguous_edges(&link->layout, link->local_id), __ATOMIC_RELAXED);
    if (flags & WALL_LAYOUT_JOB_CHANGED) {
        link->decide_why.changed = true;
        layout_changed(link, &link->decide_why, link->decide_took_us);
    }
}

enum { HANDOVER_NONE, HANDOVER_SHORT, HANDOVER_TAKEN };
static uint32_t s_hold_ms, s_gave_up_ms;
static uint8_t s_handover;
static bool s_handing_over;

static void lead_send(wall_link_handle_t link, uint32_t now_ms)
{
    if (!wall_layout_job_holds_decision(&link->layout, s_hold_ms, s_handover == HANDOVER_SHORT, now_ms)) {
        decision_send(link, now_ms);
    }
}

static bool lead_seed(wall_link_handle_t link, const state_msg_t *m, uint32_t now_ms)
{
    if (s_handover == HANDOVER_TAKEN || (int32_t)(now_ms - s_hold_ms) >= WALL_LAYOUT_HOLD_DECISION_MS) return false;
    const int got = wall_layout_seed(&link->layout, m->source, m->data, m->len, now_ms);
    if (got != WALL_LAYOUT_SEED_NONE) s_handover = got == WALL_LAYOUT_SEEDED ? HANDOVER_TAKEN : HANDOVER_SHORT;
    if (got != WALL_LAYOUT_SEEDED) return false;
    wall_layout_job_invalidate(&s_layout_job, &link->layout, now_ms);
    return true;
}

static void hand_over(wall_link_handle_t link, uint32_t now_ms)
{
    s_handing_over &= !link->layout.decided_remote && link->layout.decided.count &&
                      (int32_t)(now_ms - s_gave_up_ms) < WALL_LAYOUT_HOLD_DECISION_MS;
    if (s_handing_over) decision_send(link, now_ms);
}

static void layout_decide(wall_link_handle_t link, uint32_t now_ms)
{
    unsigned changes = 0;
    const bool leading = wall_layout_leader(&link->layout, now_ms) == link->local_id;
    if (leading != link->leading) {
        link->leading = leading;
        if (leading) {
            s_hold_ms = now_ms;
            s_handover = HANDOVER_NONE;
        } else {
            s_gave_up_ms = now_ms;
            s_handing_over = true;
            wall_layout_yaw_clear(&link->layout);
        }
        if (!leading && link->layout.decided_remote) {
            wall_layout_job_cancel(&s_layout_job);
        } else {
            wall_layout_job_invalidate(&s_layout_job, &link->layout, now_ms);
            changes |= WALL_LAYOUT_JOB_CHANGED;
        }
        ESP_LOGI(TAG, "layout: %s", leading ? "leader" : "follower");
    }
    uint8_t done = DECIDE_DONE;
    if (__atomic_compare_exchange_n(&link->decide_busy, &done, DECIDE_CONSUMING, false,
                                    __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        link->decide_took_us = s_decide_took_us;
        const unsigned consumed = wall_layout_job_finish(&s_layout_job, &link->layout, link->decide_job_id,
                                                         &s_decide_result, now_ms);
        changes |= consumed;
        if (!(consumed & WALL_LAYOUT_JOB_REJECTED)) link->decide_why = s_layout_job.candidate.why;
        decide_release(link);
    }
    if (!link->decide_urgent && (int32_t)(now_ms - link->decide_ms) < WALL_LAYOUT_DECIDE_EVERY_MS) {
        decide_publish(link, changes);
        const bool hold_empty = leading && !link->layout.decided.count &&
                                wall_layout_job_holds_decision(&link->layout, s_hold_ms,
                                                               s_handover == HANDOVER_SHORT, now_ms);
        if (leading && (changes || link->decision_retry)) lead_send(link, now_ms);
        if (!leading && link->decision_retry) hand_over(link, now_ms);
        if (changes && !hold_empty) layout_apply(link, now_ms);
        else publish_prompt(link);
        return;
    }
    link->decide_urgent = false;
    link->decide_ms = now_ms;
    if (leading) {
        uint8_t idle = DECIDE_IDLE;
        const bool exclusive = __atomic_compare_exchange_n(&link->decide_busy, &idle, DECIDE_CONSUMING, false,
                                                           __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
        const unsigned stepped = wall_layout_job_step(&s_layout_job, &link->layout, now_ms, exclusive);
        if (stepped & WALL_LAYOUT_JOB_STOP) wall_layout_search_stop(true);
        changes |= stepped & (unsigned)~WALL_LAYOUT_JOB_STOP;
        if (exclusive) {
            if (s_layout_job.have_candidate) link->decide_why = s_layout_job.candidate.why;
            if (stepped & WALL_LAYOUT_JOB_SEARCH) {
                __atomic_store_n(&link->decide_busy, DECIDE_FILLING, __ATOMIC_RELEASE);
                link->decide_job_id = wall_layout_job_begin(&s_layout_job, &link->layout, now_ms);
                s_decide_layout = link->layout;
                wall_layout_job_input(&s_layout_job, &s_decide_layout);
                link->decide_at_ms = now_ms;
                __atomic_store_n(&link->decide_busy, DECIDE_RUNNING, __ATOMIC_RELEASE);
                xTaskNotifyGive(link->decider);
            } else {
                decide_release(link);
            }
        }
    }
    decide_publish(link, changes);
    if (leading) lead_send(link, now_ms);
    else hand_over(link, now_ms);
    if (leading && !link->layout.decided.count &&
        wall_layout_job_holds_decision(&link->layout, s_hold_ms, s_handover == HANDOVER_SHORT, now_ms)) {
        publish_prompt(link);
    } else {
        layout_apply(link, now_ms);
    }
}
