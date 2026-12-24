/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "wall_layout_priv.h"

#include <math.h>

static bool guarded(const wall_layout_job_guard_t *g, const wall_layout_evidence_t *e)
{
    if (g->self != e->self || g->leader != e->leader || g->count != e->count) return false;
    for (int i = 0; i < e->count; ++i) {
        if (g->id[i] != e->screen[i].id || g->up[i] != e->screen[i].up ||
            g->effective_up[i] != e->screen[i].effective_up) return false;
    }
    return true;
}

static void guard_set(wall_layout_job_guard_t *g, const wall_layout_evidence_t *e)
{
    g->self = e->self; g->leader = e->leader; g->count = e->count;
    for (int i = 0; i < e->count; ++i) {
        g->id[i] = e->screen[i].id; g->up[i] = e->screen[i].up; g->effective_up[i] = e->screen[i].effective_up;
    }
}

void wall_layout_job_cancel(wall_layout_job_t *job)
{
    ++job->epoch;
    job->guard_valid = job->searched_valid = job->have_candidate = job->have_displayed = false;
    job->candidate_current = job->displayed_current = job->provisional_dwell = false;
    job->owe_full = job->candidate_quick = job->shown_quick = false;
}

void wall_layout_job_invalidate(wall_layout_job_t *job, wall_layout_t *l, uint32_t now_ms)
{
    wall_layout_job_cancel(job);
    wall_layout_result_invalidate(l, now_ms);
}

static bool observe(wall_layout_job_t *job, wall_layout_t *l, uint32_t now_ms)
{
    wall_layout_work_t *view = &l->scratch->view_work;
    wall_layout_evidence_t *live = &l->scratch->live_ev;
    wall_layout_evidence_read(l, now_ms, view, live);
    const bool changed = job->guard_valid && !guarded(&job->guard, live);
    if (changed) {
        wall_layout_job_invalidate(job, l, now_ms);
        wall_layout_evidence_read(l, now_ms, view, live);
    }
    guard_set(&job->guard, live);
    job->guard_valid = true;
    return changed;
}

static bool score_ok(float score) { return isfinite(score) && score > WALL_LAYOUT_NO_SCORE * 0.5f; }

static bool rather_shown(const wall_layout_work_t *work, const wall_layout_set_t *shown, float present, const wall_layout_set_t *found,
                         float incoming, float margin)
{
    if (present < incoming - margin) return false;
    const int rem_shown = wall_layout_result_remembered(work, shown);
    const int rem_found = wall_layout_result_remembered(work, found);
    if (rem_shown != rem_found) return rem_shown > rem_found;
    if (present < incoming - 0.5f * margin) return false;
    if (present > incoming + 0.5f * margin) return true;
    return wall_layout_result_turned(work, shown) <= wall_layout_result_turned(work, found);
}

static void provisional(wall_layout_result_t *r, float score)
{
    r->confirmed = 0; r->why.best = score;
    r->why.second = r->why.decided = WALL_LAYOUT_NO_SCORE;
    r->why.near = 1; r->why.truncated = true;
    r->prompt_id = 0; r->prompt_edge = WALL_LAYOUT_NO_PROMPT;
}

bool wall_layout_job_holds_decision(const wall_layout_t *l, uint32_t since_ms, bool awaiting, uint32_t now_ms)
{
    return (awaiting || !l->decided.count) && (int32_t)(now_ms - since_ms) < WALL_LAYOUT_HOLD_DECISION_MS;
}

static bool apply_candidate(wall_layout_job_t *job, wall_layout_t *l, uint32_t now_ms, bool current)
{
    wall_layout_work_t *view = &l->scratch->view_work;
    wall_layout_evidence_t *live = &l->scratch->live_ev;
    const bool filtered = wall_layout_result_filter_unresolved(l, &job->candidate, &l->scratch->rechecked, now_ms);
    const wall_layout_result_t *cand = filtered ? &l->scratch->rechecked : &job->candidate;
    if (!current && l->have_pending) job->provisional_dwell = true;
    const bool certified = current && !filtered && !job->provisional_dwell && wall_layout_whole_view(l, now_ms);
    bool changed = wall_layout_result_apply(l, cand, now_ms, certified);
    if (!certified && l->have_pending) job->provisional_dwell = true;
    if (certified) {
        wall_layout_evidence_read(l, now_ms, view, live);
        if (!wall_layout_evidence_same(&job->searched, live)) {
            if (wall_layout_evidence_favors(&job->searched, live, &job->candidate.full)) {
                if (!l->ambiguous_count && !l->prompt_id) job->searched = *live;
                else job->searched_valid = false;
                guard_set(&job->guard, live);
            } else {
                job->searched_valid = job->candidate_current = false;
                provisional(&job->candidate, wall_layout_evidence_score(view, &job->candidate.full));
                changed |= wall_layout_result_apply(l, &job->candidate, now_ms, false);
            }
        }
    }
    if (!l->have_pending) job->provisional_dwell = false;
    if (!filtered && !l->have_pending && wall_layout_same_set(&l->best, &l->decided)) {
        if (!job->have_displayed || !wall_layout_same_set(&job->displayed.full, &job->candidate.full)) {
            job->shown_quick = job->candidate_quick;
        }
        job->displayed = job->candidate;
        job->have_displayed = true;
        job->displayed_current = current && !job->candidate.why.truncated;
    }
    return changed;
}

unsigned wall_layout_job_step(wall_layout_job_t *job, wall_layout_t *l, uint32_t now_ms, bool idle)
{
    wall_layout_work_t *view = &l->scratch->view_work;
    wall_layout_evidence_t *live = &l->scratch->live_ev;
    wall_layout_expire_timers(l, now_ms);
    unsigned flags = observe(job, l, now_ms) ? WALL_LAYOUT_JOB_CHANGED : 0;
    if (!idle) {
        if (job->searched_valid && !wall_layout_evidence_same(&job->searched, live)) {
            job->searched_valid = job->candidate_current = job->displayed_current = false;
        }
        if (!job->quick && (!wall_layout_evidence_hard_same(&job->submitted, live) ||
                            (!live->quiet && !wall_layout_evidence_same(&job->submitted, live)))) {
            flags |= WALL_LAYOUT_JOB_STOP;
        }
        return flags;
    }
    if (live->leader != l->self || !wall_layout_listen_elapsed(l, now_ms)) return flags;
    const bool expired = job->searched_valid && job->searched.have_deadline &&
                         (int32_t)(now_ms - job->searched.deadline_ms) >= 0;
    const bool same = job->searched_valid && !expired && wall_layout_evidence_same(&job->searched, live);
    const bool quiet_prompt = job->searched_valid && !job->searched.quiet && live->quiet &&
                              l->ambiguous_count > 0 && !l->prompt_id;
    if (job->have_candidate) {
        const bool current = same && job->candidate_current;
        if (!current) {
            const float score = wall_layout_evidence_score(view, &job->candidate.full);
            if (!score_ok(score)) {
                if (view->strokes.count) { wall_layout_job_cancel(job); l->have_pending = false; }
                else wall_layout_job_invalidate(job, l, now_ms);
                return flags | WALL_LAYOUT_JOB_CHANGED | WALL_LAYOUT_JOB_SEARCH;
            }
            if (job->have_displayed && !wall_layout_same_set(&job->candidate.full, &job->displayed.full)) {
                const float present = wall_layout_evidence_score(view, &job->displayed.full);
                if (score_ok(present) && score < present - WALL_LAYOUT_SCORE_TIE) {
                    job->candidate = job->displayed; job->candidate_quick = job->shown_quick;
                    provisional(&job->candidate, present);
                    job->candidate_current = job->searched_valid = l->have_pending = false;
                    if (apply_candidate(job, l, now_ms, false)) flags |= WALL_LAYOUT_JOB_CHANGED;
                    return flags | WALL_LAYOUT_JOB_CHANGED | WALL_LAYOUT_JOB_SEARCH;
                }
            }
            provisional(&job->candidate, score);
            job->candidate_current = false;
            if (!same) job->searched_valid = false;
        }
        if (apply_candidate(job, l, now_ms, current)) flags |= WALL_LAYOUT_JOB_CHANGED;
    }
    if ((!same || quiet_prompt || !job->searched_valid || job->owe_full) &&
        (!l->have_pending || (!same && live->recent_proof_event))) flags |= WALL_LAYOUT_JOB_SEARCH;
    return flags;
}

uint32_t wall_layout_job_begin(wall_layout_job_t *job, const wall_layout_t *l, uint32_t now_ms)
{
    wall_layout_evidence_read(l, now_ms, &l->scratch->view_work, &job->submitted);
    job->request_epoch = job->epoch;
    job->quick = !job->owe_full; job->owe_full = false;
    if (job->quick && !job->shown_quick) { job->before_quick = l->decided; job->before_quick_confirmed = l->decided_confirmed; }
    __atomic_store_n(&l->scratch->stop_search, false, __ATOMIC_RELAXED);
    if (++job->request_id == 0) ++job->request_id;
    return job->request_id;
}

int wall_layout_job_nodes(const wall_layout_job_t *job) { return job->quick ? WALL_LAYOUT_QUICK_NODES : WALL_LAYOUT_SEARCH_NODES; }

void wall_layout_job_input(const wall_layout_job_t *job, wall_layout_t *copy)
{
    if (!job->quick && job->shown_quick) { copy->decided = job->before_quick; copy->decided_confirmed = job->before_quick_confirmed; }
}

unsigned wall_layout_job_finish(wall_layout_job_t *job, wall_layout_t *l, uint32_t request_id,
                                const wall_layout_result_t *result, uint32_t now_ms)
{
    wall_layout_work_t *view = &l->scratch->view_work;
    wall_layout_evidence_t *live = &l->scratch->live_ev;
    wall_layout_expire_timers(l, now_ms);
    unsigned flags = observe(job, l, now_ms) ? WALL_LAYOUT_JOB_CHANGED : 0;
    if (request_id != job->request_id || job->request_epoch != job->epoch || live->leader != l->self ||
        !wall_layout_listen_elapsed(l, now_ms) || !wall_layout_evidence_hard_same(&job->submitted, live) ||
        result->why.near < 1) return flags | WALL_LAYOUT_JOB_REJECTED;
    const bool current = wall_layout_evidence_same(&job->submitted, live);
    const float incoming = wall_layout_evidence_score(view, &result->full);
    if (!score_ok(incoming)) return flags | WALL_LAYOUT_JOB_REJECTED;
    if (job->quick && result->why.truncated && !job->have_displayed) { job->owe_full = true; return flags; }
    bool keep = false;
    const bool incoming_complete = current && !result->why.truncated;
    if (job->have_displayed && !wall_layout_same_set(&job->displayed.full, &result->full) &&
        !(incoming_complete && !job->displayed_current)) {
        const float present = wall_layout_evidence_score(view, &job->displayed.full);
        const float margin = (job->quick || !job->shown_quick || !current) ? view->margin + WALL_LAYOUT_SCORE_TIE : WALL_LAYOUT_SCORE_TIE;
        keep = score_ok(present) && rather_shown(view, &job->displayed.full, present, &result->full, incoming, margin);
        if (keep) {
            job->candidate = job->displayed; job->candidate_quick = job->shown_quick;
            if (!current || !job->displayed_current || result->why.truncated) provisional(&job->candidate, present);
        }
    }
    if (!keep) {
        job->candidate = *result; job->candidate_quick = job->quick;
        if (!current) provisional(&job->candidate, incoming);
    }
    if (current && (!job->quick || !result->why.truncated)) job->candidate_quick = job->shown_quick = false;
    job->owe_full = current && job->quick && result->why.truncated;
    job->have_candidate = true;
    job->candidate_current = current && (!keep || (job->displayed_current && !result->why.truncated));
    job->searched_valid = current;
    if (current) job->searched = *live;
    if (job->candidate_current && !job->candidate.why.truncated) job->provisional_dwell = false;
    if (apply_candidate(job, l, now_ms, job->candidate_current)) flags |= WALL_LAYOUT_JOB_CHANGED;
    return flags;
}
