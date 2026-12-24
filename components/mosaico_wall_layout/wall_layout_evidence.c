/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "wall_layout_priv.h"

#include <stdlib.h>
#include <string.h>

bool wall_layout_seam_timed_alone(const wall_layout_t *l, uint32_t now_ms, uint64_t a, int ea, uint64_t b, int eb) { return wall_layout_timing_proves(l, now_ms, a, ea, b, eb, 0); }

static bool same_float(float a, float b) { uint32_t aa, bb; memcpy(&aa, &a, sizeof(aa)); memcpy(&bb, &b, sizeof(bb)); return aa == bb; }

bool wall_layout_view_fresh(const wall_layout_t *l, uint32_t now_ms)
{
    for (int i = 0; i < l->count; ++i) {
        const wall_layout_screen_t *s = &l->screen[i];
        const int32_t age = (int32_t)(now_ms - s->heard_ms);
        const bool stale = s->id != l->self && age > WALL_LAYOUT_STALE_MS;
        if ((stale && age < WALL_LAYOUT_MISSING_MS) ||
            ((stale || s->mag_status != WALL_LAYOUT_MAG_READY) && wall_layout_present(l, s, now_ms))) return false;
    }
    return true;
}

bool wall_layout_listen_elapsed(const wall_layout_t *l, uint32_t now_ms)
{
    if (!l->listen_ms) return false;
    if (l->listen_done && l->listen_done_ms == l->listen_ms) return true;
    return (int32_t)(now_ms - l->listen_ms) >= WALL_LAYOUT_LISTEN_MS;
}

void wall_layout_expire_timers(wall_layout_t *l, uint32_t now_ms)
{
    if (l->listen_done && l->listen_done_ms != l->listen_ms) l->listen_done = false;
    if (!l->listen_done && l->listen_ms && (int32_t)(now_ms - l->listen_ms) >= WALL_LAYOUT_LISTEN_MS) {
        l->listen_done = true;
        l->listen_done_ms = l->listen_ms;
    }
    if (l->refused_ms && (int32_t)(now_ms - l->refused_ms) >= WALL_LAYOUT_MISSING_MS) l->refused_ms = 0;
    if (l->dropped_ms && (int32_t)(now_ms - l->dropped_ms) >= WALL_LAYOUT_MISSING_MS) l->dropped_ms = 0;
}

bool wall_layout_whole_view(const wall_layout_t *l, uint32_t now_ms)
{
    return wall_layout_listen_elapsed(l, now_ms) &&
           (!l->refused_ms || (int32_t)(now_ms - l->refused_ms) >= WALL_LAYOUT_MISSING_MS) &&
           (!l->dropped_ms || (int32_t)(now_ms - l->dropped_ms) >= WALL_LAYOUT_MISSING_MS) &&
           wall_layout_view_fresh(l, now_ms);
}

static void deadline(wall_layout_evidence_t *out, uint32_t now_ms, uint32_t at)
{
    if ((int32_t)(at - now_ms) > 0 && (!out->have_deadline || (int32_t)(at - out->deadline_ms) < 0)) { out->have_deadline = true; out->deadline_ms = at; }
}

void wall_layout_evidence_read(const wall_layout_t *l, uint32_t now_ms, wall_layout_work_t *w, wall_layout_evidence_t *out)
{
    wall_layout_gather(w, l, now_ms);
    wall_layout_prepare_pairs(w);
    out->self = l->self; out->leader = wall_layout_leader(l, now_ms);
    out->count = w->v.n; out->margin = w->margin; out->strokes = w->strokes;
    out->quiet = true; out->recent_proof_event = out->have_deadline = false; out->deadline_ms = 0;
    if (l->leader) deadline(out, now_ms, l->leader_ms + WALL_LAYOUT_STALE_MS + 1U);
    for (int i = 0; i < w->v.n; ++i) {
        const wall_layout_screen_t *s = wall_layout_scr(w, i);
        wall_layout_evidence_screen_t *d = &out->screen[i];
        *d = (wall_layout_evidence_screen_t) {
            .id = s->id, .observation_boot = s->observation_boot,
            .top_k = s->top_k, .rx_k = s->rx_k, .lx_k = s->lx_k, .bottom_ly = s->bottom_ly,
            .up = s->up, .effective_up = w->v.up[i], .bottom = s->bottom, .contacts = s->contacts,
            .mag_status = s->mag_status, .still = s->still,
            .top_disturbed = s->top_disturbed, .top_needs_proof = s->top_needs_proof,
            .memory_digest = 2166136261u,
        };
        if (s->id != l->self) {
            deadline(out, now_ms, s->heard_ms + WALL_LAYOUT_STALE_MS + 1U);
            deadline(out, now_ms, s->heard_ms + WALL_LAYOUT_MISSING_MS);
            deadline(out, now_ms, s->heard_ms + WALL_LAYOUT_FELT_HOLD_MS + 1U);
        }
        if (!s->still) out->quiet = false;
        if (s->handled_ms) {
            if (s->still) deadline(out, now_ms, s->handled_ms + WALL_LAYOUT_RECENT_MS);
            deadline(out, now_ms, s->handled_ms + WALL_LAYOUT_PROMPT_QUIET_MS);
            if ((int32_t)(now_ms - s->handled_ms) < WALL_LAYOUT_PROMPT_QUIET_MS) out->quiet = false;
        }
        for (int e = 0; e < 4; ++e) {
            d->onset_ms[e] = wall_layout_edge_onset(s, e);
            if (d->onset_ms[e] && now_ms - d->onset_ms[e] < WALL_LAYOUT_FAST_PROOF_MS) out->recent_proof_event = true;
            d->prompt_rank[e] = (int8_t)wall_layout_prompt_rank(s, e);
            const uint32_t m[2] = { s->swipe_out_ms[e], s->swipe_in_ms[e] };
            for (int k = 0; k < 2; ++k) {
                d->swipe_ms[k][e] = m[k];
                if (!m[k]) continue;
                deadline(out, now_ms, m[k] + WALL_LAYOUT_PROMPT_QUIET_MS);
                deadline(out, now_ms, m[k] + WALL_LAYOUT_SWIPE_KEEP_MS);
                if ((int32_t)(now_ms - m[k]) < WALL_LAYOUT_PROMPT_QUIET_MS) { out->quiet = false; out->recent_proof_event = true; }
            }
        }
    }
    for (int k = 0; k < w->nremembered; ++k) {
        const wall_layout_pair_t *p = &w->remembered[k];
        const wall_layout_screen_t *sa = wall_layout_scr(w, p->a), *sb = wall_layout_scr(w, p->b);
        const bool obs = wall_layout_rssi_observed(sa, sb) &&
                         wall_layout_rssi_penalty(w, p->a, p->b) > -WALL_LAYOUT_SCORE_TIE;
        if (obs) {
            out->screen[p->a].observed_memory |= (uint8_t)(1U << p->ea);
            out->screen[p->b].observed_memory |= (uint8_t)(1U << p->eb);
        }
        const uint32_t ta = ((uint32_t)wall_layout_tag(sb->id) << 5) | ((uint32_t)p->ea << 3) | ((uint32_t)p->eb << 1) | (uint32_t)obs;
        const uint32_t tb = ((uint32_t)wall_layout_tag(sa->id) << 5) | ((uint32_t)p->eb << 3) | ((uint32_t)p->ea << 1) | (uint32_t)obs;
        out->screen[p->a].memory_digest = (out->screen[p->a].memory_digest ^ ta) * 16777619u;
        out->screen[p->b].memory_digest = (out->screen[p->b].memory_digest ^ tb) * 16777619u;
    }
    int p = 0;
    for (int i = 0; i < w->v.n; ++i)
        for (int j = i + 1; j < w->v.n; ++j)
            for (int ei = 0; ei < 4; ++ei)
                for (int ej = 0; ej < 4; ++ej) out->pair[p++] = w->pair[i][ei][j][ej];
}

bool wall_layout_evidence_hard_same(const wall_layout_evidence_t *a, const wall_layout_evidence_t *b)
{
    if (a->self != b->self || a->leader != b->leader || a->count != b->count ||
        memcmp(&a->strokes, &b->strokes, sizeof(a->strokes)) != 0) return false;
    for (int i = 0; i < a->count; ++i) {
        const wall_layout_evidence_screen_t *x = &a->screen[i], *y = &b->screen[i];
        if (x->id != y->id || x->observation_boot != y->observation_boot || x->up != y->up ||
            x->effective_up != y->effective_up || x->mag_status != y->mag_status || x->contacts != y->contacts ||
            x->bottom != y->bottom || x->top_disturbed != y->top_disturbed || x->top_needs_proof != y->top_needs_proof) {
            return false;
        }
    }
    return true;
}

static bool reading_same(int16_t a, int16_t b, int16_t unknown, int change) { return ((a == unknown) == (b == unknown)) && (a == unknown || abs((int)a - (int)b) < change); }

static bool observations_same(const wall_layout_evidence_t *a, const wall_layout_evidence_t *b)
{
    if (!wall_layout_evidence_hard_same(a, b) || !same_float(a->margin, b->margin)) return false;
    for (int i = 0; i < a->count; ++i) {
        const wall_layout_evidence_screen_t *x = &a->screen[i], *y = &b->screen[i];
        if (!reading_same(x->top_k, y->top_k, WALL_LAYOUT_K_UNKNOWN, WALL_LAYOUT_K_CHANGE) ||
            !reading_same(x->rx_k, y->rx_k, WALL_LAYOUT_K_UNKNOWN, WALL_LAYOUT_K_CHANGE) ||
            !reading_same(x->lx_k, y->lx_k, WALL_LAYOUT_K_UNKNOWN, WALL_LAYOUT_K_CHANGE) ||
            !reading_same(x->bottom_ly, y->bottom_ly, WALL_LAYOUT_LY_NONE, WALL_LAYOUT_LY_CHANGE) ||
            x->observed_memory != y->observed_memory || x->memory_digest != y->memory_digest || x->still != y->still ||
            memcmp(x->prompt_rank, y->prompt_rank, sizeof(x->prompt_rank)) != 0 ||
            memcmp(x->onset_ms, y->onset_ms, sizeof(x->onset_ms)) != 0 ||
            memcmp(x->swipe_ms, y->swipe_ms, sizeof(x->swipe_ms)) != 0) return false;
    }
    return true;
}

bool wall_layout_evidence_same(const wall_layout_evidence_t *a, const wall_layout_evidence_t *b)
{
    if (!observations_same(a, b)) return false;
    const int n = a->count * (a->count - 1) * 8;
    for (int i = 0; i < n; ++i) if (!same_float(a->pair[i], b->pair[i])) return false;
    return true;
}

float wall_layout_evidence_score(wall_layout_work_t *w, const wall_layout_set_t *set)
{
    if (set->count < 0 || set->count > 2 * WALL_LAYOUT_SCREENS) return WALL_LAYOUT_NO_SCORE;
    wall_layout_pair_t pairs[2 * WALL_LAYOUT_SCREENS];
    for (int k = 0; k < set->count; ++k) {
        const wall_layout_seam_t *s = &set->seam[k];
        int a = WALL_LAYOUT_NONE, b = WALL_LAYOUT_NONE;
        for (int i = 0; i < w->v.n; ++i) {
            const uint64_t id = wall_layout_scr(w, i)->id;
            if (id == s->a) a = i;
            if (id == s->b) b = i;
        }
        if (a == WALL_LAYOUT_NONE || b == WALL_LAYOUT_NONE || a == b || s->ea >= 4 || s->eb >= 4) return WALL_LAYOUT_NO_SCORE;
        pairs[k] = (wall_layout_pair_t) { (int8_t)a, s->ea, (int8_t)b, s->eb };
    }
    return wall_layout_score(w, pairs, set->count, &w->g);
}

void wall_layout_evidence_prepare(wall_layout_work_t *w, const wall_layout_evidence_t *e)
{
    w->strokes = e->strokes;
    memset(w->pair, 0, sizeof(w->pair));
    memset(w->pair_max, 0, sizeof(w->pair_max));
    int p = 0;
    for (int i = 0; i < w->v.n; ++i)
        for (int j = i + 1; j < w->v.n; ++j)
            for (int ei = 0; ei < 4; ++ei)
                for (int ej = 0; ej < 4; ++ej) {
                    const float v = e->pair[p++];
                    w->pair[i][ei][j][ej] = w->pair[j][ej][i][ei] = v;
                    if (0.5f * v > w->pair_max[i][ei]) w->pair_max[i][ei] = 0.5f * v;
                    if (0.5f * v > w->pair_max[j][ej]) w->pair_max[j][ej] = 0.5f * v;
                }
    wall_layout_prepare_bounds(w);
}

static bool contains(const wall_layout_set_t *set, uint64_t a, int ea, uint64_t b, int eb)
{
    for (int k = 0; k < set->count; ++k) {
        const wall_layout_seam_t *s = &set->seam[k];
        if ((s->a == a && s->ea == ea && s->b == b && s->eb == eb) || (s->a == b && s->ea == eb && s->b == a && s->eb == ea)) return true;
    }
    return false;
}

bool wall_layout_evidence_favors(const wall_layout_evidence_t *before, const wall_layout_evidence_t *after, const wall_layout_set_t *full)
{
    if (!observations_same(before, after)) return false;
    int p = 0;
    for (int i = 0; i < before->count; ++i)
        for (int j = i + 1; j < before->count; ++j)
            for (int ei = 0; ei < 4; ++ei)
                for (int ej = 0; ej < 4; ++ej, ++p) {
                    const bool in = contains(full, before->screen[i].id, ei, before->screen[j].id, ej);
                    if ((in && after->pair[p] < before->pair[p]) || (!in && after->pair[p] > before->pair[p])) return false;
                }
    return true;
}
