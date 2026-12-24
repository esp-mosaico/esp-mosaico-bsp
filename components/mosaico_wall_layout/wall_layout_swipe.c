/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "wall_layout_priv.h"

#include <stddef.h>
#include <string.h>

static const wall_layout_screen_t *screen_at(const wall_layout_swipe_view_t *view, int i) { return &view->layout->screen[view->indices[i]]; }
static bool fresh(uint32_t at_ms, uint32_t now_ms, uint32_t keep_ms) { return at_ms && now_ms - at_ms < keep_ms; }

static bool current_contact(const wall_layout_t *l, const wall_layout_screen_t *s, int e, uint32_t first)
{
    const uint32_t onset = wall_layout_edge_onset(s, e);
    if (onset && (int32_t)(first - onset) < 0) return false;
    if (s->handled_ms && (int32_t)(s->handled_ms - first) > 250) return false;
    for (int i = 0; i < l->count; ++i) {
        if (l->screen[i].id == s->id) {
            const uint32_t floor = l->swipe_floor_ms[i][e];
            return !floor || (int32_t)(first - floor) >= 0;
        }
    }
    return false;
}

static float swiped_across(const wall_layout_swipe_view_t *view, const wall_layout_screen_t *a, int ea,
                           const wall_layout_screen_t *b, int eb, bool *direct, uint32_t now_ms, uint32_t keep_ms)
{
    if (direct) *direct = false;
    const uint32_t a_out = a->swipe_out_ms[ea], b_in = b->swipe_in_ms[eb];
    if (!a_out || !b_in || (keep_ms && (!fresh(a_out, now_ms, keep_ms) || !fresh(b_in, now_ms, keep_ms)))) return 0.0f;
    if (view && view->layout) {
        const uint32_t first = (int32_t)(a_out - b_in) < 0 ? a_out : b_in;
        if (!current_contact(view->layout, a, ea, first) || !current_contact(view->layout, b, eb, first)) return 0.0f;
    }
    const float after = (float)(int32_t)(b_in - a_out);
    if (after < -WALL_LAYOUT_SWIPE_SLACK_MS || after >= WALL_LAYOUT_SWIPE_MATCH_MS) return 0.0f;
    float bonus = WALL_LAYOUT_SWIPE_BONUS;
    if (after > WALL_LAYOUT_SWIPE_FULL_MS) bonus *= 1.0f - (after - WALL_LAYOUT_SWIPE_FULL_MS) / (WALL_LAYOUT_SWIPE_MATCH_MS - WALL_LAYOUT_SWIPE_FULL_MS);
    uint32_t since = a_out - (uint32_t)WALL_LAYOUT_SWIPE_SLACK_MS;
    for (int e = 0; e < 4; ++e) {
        const uint32_t a_in = a->swipe_in_ms[e];
        if (a_in && (!keep_ms || fresh(a_in, now_ms, keep_ms)) && (int32_t)(a_in - a_out) < 0 && (int32_t)(a_in - since) > 0) since = a_in;
    }
    if ((int32_t)(b_in - since) <= 0) return 0.0f;
    for (int k = 0; view && k < view->count; ++k) {
        const wall_layout_screen_t *x = screen_at(view, k);
        for (int e = 0; x != a && x != b && e < 4; ++e) {
            const uint32_t x_in = x->swipe_in_ms[e];
            if (x_in && (!keep_ms || fresh(x_in, now_ms, keep_ms)) && (int32_t)(x_in - since) > 0 && (int32_t)(x_in - b_in) < 0) {
                return bonus * WALL_LAYOUT_SWIPE_LATER;
            }
        }
    }
    if (direct) *direct = true;
    return bonus;
}

float wall_layout_swipe_bonus(const wall_layout_swipe_view_t *view, const wall_layout_screen_t *a, int ea, const wall_layout_screen_t *b, int eb)
{
    const float ab = swiped_across(view, a, ea, b, eb, NULL, 0, 0), ba = swiped_across(view, b, eb, a, ea, NULL, 0, 0);
    return ab > ba ? ab : ba;
}

static uint8_t view_up(const wall_layout_swipe_view_t *view, const wall_layout_screen_t *s)
{
    for (int i = 0; view && view->up && i < view->count; ++i) if (screen_at(view, i) == s) return view->up[i];
    return s->up;
}

static bool facing(const wall_layout_swipe_view_t *view, const wall_layout_screen_t *a, int ea, const wall_layout_screen_t *b, int eb)
{
    if ((ea & 1) != (eb & 1)) return false;
    const uint8_t ua = view_up(view, a), ub = view_up(view, b);
    const bool flat_a = ua > 3, flat_b = ub > 3;
    return flat_a == flat_b && (flat_a || ((eb - ub) & 3) == (((ea - ua) + 2) & 3));
}

static float fresh_direct(const wall_layout_swipe_view_t *view, const wall_layout_screen_t *a, int ea, const wall_layout_screen_t *b, int eb, uint32_t now_ms, uint32_t keep_ms)
{
    bool direct = false;
    const float s = swiped_across(view, a, ea, b, eb, &direct, now_ms, keep_ms);
    return direct ? s : 0.0f;
}

bool wall_layout_swipe_contact(const wall_layout_screen_t *s, int edge)
{
    if (s->mag_status != WALL_LAYOUT_MAG_READY) return false;
    if (edge & 1) return (s->contacts & (1U << edge)) != 0;
    if (edge == WALL_LAYOUT_EDGE_BOTTOM) return s->bottom == WALL_LAYOUT_BOTTOM_F;
    return !s->top_disturbed && s->top_k != WALL_LAYOUT_K_UNKNOWN && s->top_k >= WALL_LAYOUT_PROMPT_TOP_K;
}

bool wall_layout_swipe_pair_contact(const wall_layout_screen_t *a, int ea, const wall_layout_screen_t *b, int eb)
{
    const bool ca = wall_layout_swipe_contact(a, ea);
    const bool cb = wall_layout_swipe_contact(b, eb);
    if (ca && cb) return true;
    if (ca && eb == WALL_LAYOUT_EDGE_TOP && b->mag_status == WALL_LAYOUT_MAG_READY &&
        (b->top_disturbed || (b->top_k != WALL_LAYOUT_K_UNKNOWN && b->top_k >= WALL_LAYOUT_TOP_DRIFT_MIN_K))) return true;
    if (cb && ea == WALL_LAYOUT_EDGE_TOP && a->mag_status == WALL_LAYOUT_MAG_READY &&
        (a->top_disturbed || (a->top_k != WALL_LAYOUT_K_UNKNOWN && a->top_k >= WALL_LAYOUT_TOP_DRIFT_MIN_K))) return true;
    return false;
}

void wall_layout_age_strokes(wall_layout_t *l, int slot, const wall_layout_screen_t *next)
{
    const wall_layout_screen_t *before = &l->screen[slot];
    const uint32_t heard_ms = next->heard_ms ? next->heard_ms : 1U;
    if (wall_layout_screen_restarted(before, next)) {
        for (int e = 0; e < 4; ++e) l->swipe_floor_ms[slot][e] = heard_ms;
        return;
    }
    for (int e = 0; e < 4; ++e) {
        uint32_t *floor = &l->swipe_floor_ms[slot][e];
        if (before->id != next->id || !fresh(*floor, next->heard_ms, WALL_LAYOUT_SWIPE_KEEP_MS)) *floor = 0;
        const uint32_t made = wall_layout_edge_onset(next, e);
        if (before->id == next->id) {
            const uint32_t was = wall_layout_edge_onset(before, e);
            const bool changed = wall_layout_swipe_contact(before, e) != wall_layout_swipe_contact(next, e);
            const bool onset_expired = !changed && was && !made && (int32_t)(next->heard_ms - was) >= 650000;
            const bool top_recovered = e == WALL_LAYOUT_EDGE_TOP && before->top_disturbed &&
                                       !next->top_disturbed && wall_layout_swipe_contact(next, e);
            if (before->up != next->up || (changed && !top_recovered && (!made || made == was)) || (was && !made && !onset_expired)) *floor = heard_ms;
        }
        if (fresh(made, next->heard_ms, WALL_LAYOUT_SWIPE_KEEP_MS) && (!*floor || (int32_t)(made - *floor) > 0)) *floor = made;
    }
}

static bool through_screen(const wall_layout_swipe_view_t *view, const wall_layout_screen_t *a, int ea, const wall_layout_screen_t *b, int eb, uint32_t now_ms)
{
    const uint32_t from = a->swipe_out_ms[ea], to = b->swipe_in_ms[eb];
    if ((int32_t)(to - from) <= WALL_LAYOUT_SWIPE_FULL_MS) return false;
    for (int i = 0; i < view->count; ++i) {
        const wall_layout_screen_t *via = screen_at(view, i);
        if (via == a || via == b || !via->still) continue;
        for (int e = 0; e < 4; ++e) {
            const int f = (e + 2) & 3;
            const uint32_t in = via->swipe_in_ms[e], out = via->swipe_out_ms[f];
            if ((int32_t)(in - from) < 0 || (int32_t)(out - in) <= 0 || (int32_t)(to - out) < 0 ||
                !wall_layout_swipe_contact(via, e) || !wall_layout_swipe_contact(via, f) ||
                !facing(view, a, ea, via, e) || !facing(view, via, f, b, eb)) continue;
            if (fresh_direct(view, a, ea, via, e, now_ms, WALL_LAYOUT_SWIPE_KEEP_MS) == WALL_LAYOUT_SWIPE_BONUS &&
                fresh_direct(view, via, f, b, eb, now_ms, WALL_LAYOUT_SWIPE_KEEP_MS) == WALL_LAYOUT_SWIPE_BONUS) return true;
        }
    }
    return false;
}

static bool possible_dir(const wall_layout_swipe_view_t *view, const wall_layout_screen_t *a, int ea, const wall_layout_screen_t *b, int eb, uint32_t now_ms)
{
    const uint32_t out = a->swipe_out_ms[ea], in = b->swipe_in_ms[eb];
    if (!fresh(out, now_ms, WALL_LAYOUT_SWIPE_KEEP_MS) || !fresh(in, now_ms, WALL_LAYOUT_SWIPE_KEEP_MS)) return false;
    const int32_t dt = (int32_t)(in - out);
    const uint32_t first = dt < 0 ? in : out;
    return dt > -WALL_LAYOUT_SWIPE_SLACK_MS && dt < WALL_LAYOUT_SWIPE_MATCH_MS &&
           current_contact(view->layout, a, ea, first) && current_contact(view->layout, b, eb, first) &&
           !through_screen(view, a, ea, b, eb, now_ms);
}

static bool plausible_crossing(const wall_layout_swipe_view_t *v, const wall_layout_screen_t *a, int ea, const wall_layout_screen_t *b, int eb, uint32_t now_ms)
{
    return possible_dir(v, a, ea, b, eb, now_ms) || possible_dir(v, b, eb, a, ea, now_ms);
}

static bool uncontested(const wall_layout_swipe_view_t *v, const wall_layout_screen_t *a, int ea, const wall_layout_screen_t *b, int eb, uint32_t now_ms)
{
    for (int i = 0; i < v->count; ++i) {
        const wall_layout_screen_t *x = screen_at(v, i);
        for (int e = 0; e < 4; ++e) {
            if (x != a && !(x == b && e == eb) && facing(v, a, ea, x, e) && plausible_crossing(v, a, ea, x, e, now_ms)) return false;
            if (x != b && !(x == a && e == ea) && facing(v, b, eb, x, e) && plausible_crossing(v, b, eb, x, e, now_ms)) return false;
        }
    }
    return true;
}

static void doubt(wall_layout_strokes_t *st, const wall_layout_pair_t *p) { st->doubt[p->a] |= (uint8_t)(1U << p->ea); st->doubt[p->b] |= (uint8_t)(1U << p->eb); }

static void check_geometry(wall_layout_work_t *w)
{
    wall_layout_strokes_t *st = &w->strokes;
    if (!st->count || wall_layout_place(w, st->seam, st->count, &w->g)) return;
    uint32_t checked = 0;
    for (int i = 0; i < st->count; ++i) {
        uint32_t grp = 1U << st->seam[i].a, before;
        if (checked & grp) continue;
        do {
            before = grp;
            for (int k = 0; k < st->count; ++k) {
                const uint32_t ends = (1U << st->seam[k].a) | (1U << st->seam[k].b);
                if (ends & grp) grp |= ends;
            }
        } while (before != grp);
        checked |= grp;
        wall_layout_pair_t comp[2 * WALL_LAYOUT_SCREENS];
        int n = 0;
        for (int k = 0; k < st->count; ++k) if (grp & (1U << st->seam[k].a)) comp[n++] = st->seam[k];
        if (!wall_layout_place(w, comp, n, &w->g)) for (int k = 0; k < n; ++k) doubt(st, &comp[k]);
    }
    int kept = 0;
    for (int i = 0; i < st->count; ++i) {
        if (!(st->doubt[st->seam[i].a] & (1U << st->seam[i].ea))) st->seam[kept++] = st->seam[i];
    }
    memset(st->seam + kept, 0, (size_t)(st->count - kept) * sizeof(st->seam[0]));
    st->count = (uint8_t)kept;
}

void wall_layout_collect_strokes(wall_layout_work_t *w)
{
    wall_layout_strokes_t *st = &w->strokes;
    memset(st, 0, sizeof(*st));
    if (!wall_layout_whole_view(w->l, w->now_ms)) return;
    const wall_layout_swipe_view_t view = { .layout = w->l, .indices = w->v.idx, .up = w->v.up, .count = w->v.n };
    for (int i = 0; i < view.count; ++i) {
        const wall_layout_screen_t *a = screen_at(&view, i);
        for (int ea = 0; ea < 4; ++ea) {
            if (!fresh(a->swipe_out_ms[ea], w->now_ms, WALL_LAYOUT_SWIPE_KEEP_MS) &&
                !fresh(a->swipe_in_ms[ea], w->now_ms, WALL_LAYOUT_SWIPE_KEEP_MS)) continue;
            for (int j = i + 1; j < view.count; ++j) {
                const wall_layout_screen_t *b = screen_at(&view, j);
                for (int eb = ea & 1; eb < 4; eb += 2) {
                    if (!facing(&view, a, ea, b, eb) || !plausible_crossing(&view, a, ea, b, eb, w->now_ms)) continue;
                    const wall_layout_pair_t p = { (int8_t)i, (uint8_t)ea, (int8_t)j, (uint8_t)eb };
                    const float ab = fresh_direct(&view, a, ea, b, eb, w->now_ms, WALL_LAYOUT_SWIPE_KEEP_MS);
                    const float ba = fresh_direct(&view, b, eb, a, ea, w->now_ms, WALL_LAYOUT_SWIPE_KEEP_MS);
                    if ((ab == WALL_LAYOUT_SWIPE_BONUS || ba == WALL_LAYOUT_SWIPE_BONUS) && a->still && b->still &&
                        wall_layout_swipe_pair_contact(a, ea, b, eb) && uncontested(&view, a, ea, b, eb, w->now_ms)) {
                        st->seam[st->count++] = p;
                    } else {
                        doubt(st, &p);
                    }
                }
            }
        }
    }
    check_geometry(w);
}

bool wall_layout_swipe_proves(const wall_layout_t *layout, uint64_t a_id, int ea, uint64_t b_id, int eb,
                              uint32_t now_ms, uint32_t keep_ms)
{
    if (!layout || a_id == b_id || ea < 0 || ea > 3 || eb < 0 || eb > 3 || !keep_ms) return false;
    int indices[WALL_LAYOUT_SCREENS] = { 0 };
    uint8_t up[WALL_LAYOUT_SCREENS] = { 0 };
    wall_layout_swipe_view_t view = { .layout = layout, .indices = indices, .up = up };
    const wall_layout_screen_t *a = NULL, *b = NULL;
    for (int i = 0; i < layout->count; ++i) {
        const wall_layout_screen_t *s = &layout->screen[i];
        if (s->id != layout->self && (int32_t)(now_ms - s->heard_ms) > WALL_LAYOUT_STALE_MS) continue;
        indices[view.count++] = i;
        if (s->id == a_id) a = s;
        if (s->id == b_id) b = s;
    }
    wall_layout_tilt_unify(layout, indices, view.count, up);
    if (!a || !b || !facing(&view, a, ea, b, eb)) return false;
    const float ab = fresh_direct(&view, a, ea, b, eb, now_ms, keep_ms);
    const float ba = fresh_direct(&view, b, eb, a, ea, now_ms, keep_ms);
    const float score = ab > ba ? ab : ba;
    return score == WALL_LAYOUT_SWIPE_BONUS && uncontested(&view, a, ea, b, eb, now_ms);
}

float wall_layout_stroke_score(const wall_layout_work_t *w, const wall_layout_pair_t *p)
{
    for (int k = 0; k < w->strokes.count; ++k) if (wall_layout_same_pair(p, &w->strokes.seam[k])) return WALL_LAYOUT_SWIPE_BONUS;
    return 0.0f;
}
