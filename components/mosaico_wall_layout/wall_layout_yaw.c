/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "wall_layout_yaw.h"
#include "wall_layout_evidence.h"
#include "wall_layout_swipe.h"

#include <stdlib.h>
#include <string.h>

#define N WALL_LAYOUT_SCREENS
#define YAW_RESYNC_DEG 5

static int wrap360(int deg) { deg %= 360; return deg < 0 ? deg + 360 : deg; }

int wall_layout_yaw_diff(int a, int b)
{
    int d = (a - b) % 360;
    if (d > 180) d -= 360;
    if (d <= -180) d += 360;
    return d;
}

static bool yaw_ready(const wall_layout_screen_t *s)
{
    return s && s->yaw_epoch != 0 && s->yaw_deg >= 0 && s->yaw_deg < 360;
}

static int tilt_pct(const wall_layout_screen_t *s)
{
    return s && s->tilt_g >= 1 && s->tilt_g <= 101 ? (int)(s->tilt_g - 1) : -1;
}

static int find_screen_idx(const wall_layout_t *l, uint64_t id)
{
    for (int i = 0; i < l->count; ++i) if (l->screen[i].id == id) return i;
    return -1;
}

static int find_ref_idx(const wall_layout_t *l, uint64_t id)
{
    for (int i = 0; i < l->yaw_ref_count; ++i) if (l->yaw_ref[i].id == id) return i;
    return -1;
}

static const wall_layout_yaw_ref_t *find_ref_c(const wall_layout_t *l, uint64_t id)
{
    const int idx = find_ref_idx(l, id);
    return idx >= 0 ? &l->yaw_ref[idx] : NULL;
}

static wall_layout_yaw_ref_t *upsert_ref(wall_layout_t *l, uint64_t id)
{
    const int idx = find_ref_idx(l, id);
    if (idx >= 0) return &l->yaw_ref[idx];
    if (l->yaw_ref_count >= N) return NULL;
    wall_layout_yaw_ref_t *r = &l->yaw_ref[l->yaw_ref_count++];
    memset(r, 0, sizeof(*r));
    r->id = id;
    return r;
}

void wall_layout_yaw_encode(const wall_layout_screen_t *s, uint8_t *out)
{
    const uint16_t v = (uint16_t)(yaw_ready(s) ? s->yaw_deg : WALL_LAYOUT_YAW_UNKNOWN);
    out[0] = s->yaw_epoch;
    out[1] = (uint8_t)(v >> 8);
    out[2] = (uint8_t)v;
    const int pct = tilt_pct(s);
    if (pct < 0) {
        out[3] = 0;
    } else {
        const int q = (pct + 1) / 2;
        const int hint = (s->tilt_hint >= 1 && s->tilt_hint <= 4) ? (int)s->tilt_hint : 0;
        out[3] = (uint8_t)(1 + hint * 51 + (q > 50 ? 50 : q));
    }
}

void wall_layout_yaw_decode(const uint8_t *data, wall_layout_screen_t *out)
{
    out->yaw_epoch = data[0];
    const int16_t deg = (int16_t)((uint16_t)((data[1] << 8) | data[2]));
    out->yaw_deg = (out->yaw_epoch != 0 && deg >= 0 && deg < 360) ? deg : WALL_LAYOUT_YAW_UNKNOWN;
    if (data[3] == 0) {
        out->tilt_g = out->tilt_hint = 0;
    } else {
        const int code = (int)data[3] - 1, hint = code / 51, q = code % 51;
        out->tilt_g = (uint8_t)(q * 2 + 1);
        out->tilt_hint = (uint8_t)(hint <= 4 ? hint : 0);
    }
}

bool wall_layout_yaw_stabilize(wall_layout_screen_t *now, const wall_layout_screen_t *was, int hyst_deg)
{
    bool changed = false;
    const bool now_ok = yaw_ready(now), was_ok = yaw_ready(was);
    if (now->yaw_epoch != was->yaw_epoch || now_ok != was_ok) {
        changed = true;
    } else if (now_ok) {
        const int thresh = (now->still && !was->still) ? 1 : hyst_deg;
        if (abs(wall_layout_yaw_diff(now->yaw_deg, was->yaw_deg)) < thresh) now->yaw_deg = was->yaw_deg;
        else changed = true;
    }
    const int tp_now = tilt_pct(now), tp_was = tilt_pct(was);
    if ((tp_now < 0) != (tp_was < 0) || now->tilt_hint != was->tilt_hint) {
        changed = true;
    } else if (tp_now >= 0) {
        const int t_thresh = (now->still && !was->still) ? 2 : WALL_LAYOUT_TILT_HYST_G;
        if (abs(tp_now - tp_was) < t_thresh) now->tilt_g = was->tilt_g;
        else changed = true;
    }
    return changed;
}

void wall_layout_yaw_forget(wall_layout_t *l, uint64_t id)
{
    const int idx = find_ref_idx(l, id);
    if (idx < 0) return;
    l->yaw_ref[idx] = l->yaw_ref[--l->yaw_ref_count];
    memset(&l->yaw_ref[l->yaw_ref_count], 0, sizeof(l->yaw_ref[0]));
}

void wall_layout_yaw_clear(wall_layout_t *l)
{
    l->yaw_ref_count = 0;
    l->yaw_next_group = 0;
    memset(l->yaw_ref, 0, sizeof(l->yaw_ref));
}

void wall_layout_yaw_heard(wall_layout_t *l, const wall_layout_screen_t *before, const wall_layout_screen_t *after)
{
    if (before->id && before->id != after->id) wall_layout_yaw_forget(l, before->id);
    if (before->id == after->id &&
        (wall_layout_screen_restarted(before, after) || after->yaw_epoch == 0 ||
         (before->yaw_epoch != 0 && after->yaw_epoch != before->yaw_epoch))) {
        wall_layout_yaw_forget(l, after->id);
        return;
    }
    const wall_layout_yaw_ref_t *r = find_ref_c(l, after->id);
    if (r && (after->yaw_epoch == 0 || r->epoch != after->yaw_epoch)) wall_layout_yaw_forget(l, after->id);
}

static bool fresh_still_yaw(const wall_layout_t *l, const wall_layout_screen_t *s, uint32_t now_ms)
{
    return s && s->still && yaw_ready(s) &&
           (s->id == l->self || (int32_t)(now_ms - s->heard_ms) <= WALL_LAYOUT_STALE_MS);
}

static bool anchor_better(const wall_layout_t *l, int cand, int best)
{
    const wall_layout_screen_t *sc = &l->screen[cand], *sb = &l->screen[best];
    const wall_layout_yaw_ref_t *rc = find_ref_c(l, sc->id), *rb = find_ref_c(l, sb->id);
    const bool hc = rc && rc->group && rc->epoch == sc->yaw_epoch;
    const bool hb = rb && rb->group && rb->epoch == sb->yaw_epoch;
    if (hc != hb) return hc;
    if (hc && rc->group != rb->group) return rc->group < rb->group;
    const bool c_never = sc->handled_ms == 0, b_never = sb->handled_ms == 0;
    if (c_never != b_never) return c_never;
    if (!c_never && sc->handled_ms != sb->handled_ms) return (int32_t)(sc->handled_ms - sb->handled_ms) < 0;
    return sc->id < sb->id;
}

static bool yaw_seam_error(const wall_layout_t *l, const wall_layout_screen_t *a, int ea,
                           const wall_layout_screen_t *b, int eb, int *err_out)
{
    if ((ea & 1) != (eb & 1) || !yaw_ready(a) || !yaw_ready(b)) return false;
    const wall_layout_yaw_ref_t *ra = find_ref_c(l, a->id), *rb = find_ref_c(l, b->id);
    if (!ra || !rb || !ra->group || ra->group != rb->group ||
        ra->epoch != a->yaw_epoch || rb->epoch != b->yaw_epoch) return false;
    const int obs_rel = wrap360(((int)b->yaw_deg - (int)rb->offset_deg) - ((int)a->yaw_deg - (int)ra->offset_deg));
    *err_out = abs(wall_layout_yaw_diff(obs_rel, ((eb - ea + 2) & 3) * 90));
    return true;
}

static uint32_t effective_confirmed_mask(const wall_layout_t *l)
{
    if (!l->decided_remote) return l->decided_confirmed;
    uint32_t mask = 0;
    for (int k = 0; k < l->decided.count && k < 32; ++k) {
        const wall_layout_seam_t *d = &l->decided.seam[k];
        if (!(wall_layout_ambiguous_edges(l, d->a) & (1U << d->ea)) &&
            !(wall_layout_ambiguous_edges(l, d->b) & (1U << d->eb))) mask |= 1U << k;
    }
    return mask;
}

static bool screen_flat_rl_unanchored_in(const wall_layout_t *l, const wall_layout_screen_t *s, uint8_t up,
                                         uint32_t confirmed_mask)
{
    const uint8_t both = (uint8_t)((1U << WALL_LAYOUT_EDGE_RIGHT) | (1U << WALL_LAYOUT_EDGE_LEFT));
    if (!wall_layout_flat_up(up) || (s->contacts & both) != both) return false;
    for (int k = 0; k < l->decided.count && k < 32; ++k) {
        if (!(confirmed_mask & (1U << k))) continue;
        const wall_layout_seam_t *d = &l->decided.seam[k];
        if (d->a != s->id && d->b != s->id) continue;
        const int oe = d->a == s->id ? d->ea : d->eb, pe = d->a == s->id ? d->eb : d->ea;
        if (!(oe & 1) || !(pe & 1) || oe == pe) return false;
        const int pi = find_screen_idx(l, d->a == s->id ? d->b : d->a);
        if (pi >= 0 && wall_layout_pair_proven(s, oe, &l->screen[pi], pe)) return false;
    }
    return true;
}

static bool seam_anchored_impl(const wall_layout_t *l, const uint8_t eff_up[N], int ia, int ea, int ib, int eb,
                               bool for_sync, uint32_t now_ms)
{
    if (!l->prefer_upright_flat || !(ea & 1) || !(eb & 1) || ea == eb) return true;
    const wall_layout_screen_t *sa = &l->screen[ia], *sb = &l->screen[ib];
    const uint32_t mask = for_sync ? l->decided_confirmed : effective_confirmed_mask(l);
    if (!screen_flat_rl_unanchored_in(l, sa, eff_up[ia], mask) &&
        !screen_flat_rl_unanchored_in(l, sb, eff_up[ib], mask)) return true;
    if (wall_layout_pair_proven(sa, ea, sb, eb)) return true;
    if (for_sync && ((wall_layout_pair_remembered(sa, ea, sb, eb) && !wall_layout_edge_onset(sa, ea) &&
                      !wall_layout_edge_onset(sb, eb)) || wall_layout_seam_timed(l, sa->id, ea, sb->id, eb) ||
                     wall_layout_swipe_proves(l, sa->id, ea, sb->id, eb, now_ms, WALL_LAYOUT_SWIPE_KEEP_MS))) return true;
    int err = 0;
    return yaw_seam_error(l, sa, ea, sb, eb, &err) && err <= WALL_LAYOUT_YAW_AGREE_DEG;
}

bool wall_layout_seam_anchored(const wall_layout_t *l, uint64_t a_id, int ea, uint64_t b_id, int eb)
{
    if (!l || !a_id || !b_id || a_id == b_id || ea < 0 || ea >= 4 || eb < 0 || eb >= 4) return false;
    if (!l->prefer_upright_flat || !(ea & 1) || !(eb & 1) || ea == eb) return true;
    const int ia = find_screen_idx(l, a_id), ib = find_screen_idx(l, b_id);
    if (ia < 0 || ib < 0) return false;
    uint32_t ref_now = l->screen[ia].heard_ms;
    for (int i = 0; i < l->count; ++i) if ((int32_t)(l->screen[i].heard_ms - ref_now) > 0) ref_now = l->screen[i].heard_ms;
    uint8_t eff_up[N];
    wall_layout_effective_ups(l, ref_now, eff_up);
    return seam_anchored_impl(l, eff_up, ia, ea, ib, eb, false, 0);
}

static bool edge_mutually_proven_elsewhere(const wall_layout_t *l, uint32_t mask, uint64_t x_id, int ex,
                                           uint64_t a_id, int ea, uint64_t b_id, int eb)
{
    for (int k = 0; k < l->decided.count && k < 32; ++k) {
        if (!(mask & (1U << k))) continue;
        const wall_layout_seam_t *d = &l->decided.seam[k];
        uint64_t y_id = 0;
        int ey = -1;
        if (d->a == x_id && d->ea == ex) { y_id = d->b; ey = d->eb; }
        else if (d->b == x_id && d->eb == ex) { y_id = d->a; ey = d->ea; }
        else continue;
        if ((y_id == a_id && ey == ea) || (y_id == b_id && ey == eb)) return false;
        const int ix = find_screen_idx(l, x_id), iy = find_screen_idx(l, y_id);
        return ix >= 0 && iy >= 0 && wall_layout_pair_proven(&l->screen[ix], ex, &l->screen[iy], ey);
    }
    return false;
}

bool wall_layout_seam_can_remember(const wall_layout_t *l, uint64_t a_id, int ea, uint64_t b_id, int eb, uint32_t now_ms)
{
    if (!l || !a_id || !b_id || a_id == b_id || ea < 0 || ea >= 4 || eb < 0 || eb >= 4) return false;
    const int ia = find_screen_idx(l, a_id), ib = find_screen_idx(l, b_id);
    if (ia < 0 || ib < 0) return false;
    const wall_layout_screen_t *sa = &l->screen[ia], *sb = &l->screen[ib];
    if (!sa->still || !sb->still || sa->mag_status != WALL_LAYOUT_MAG_READY || sb->mag_status != WALL_LAYOUT_MAG_READY ||
        (ea == WALL_LAYOUT_EDGE_TOP && (sa->top_disturbed || sa->top_needs_proof)) ||
        (eb == WALL_LAYOUT_EDGE_TOP && (sb->top_disturbed || sb->top_needs_proof))) return false;
    uint8_t eff_up[N];
    wall_layout_effective_ups(l, now_ms, eff_up);
    if (!seam_anchored_impl(l, eff_up, ia, ea, ib, eb, false, 0)) return false;
    const uint32_t ta = wall_layout_edge_onset(sa, ea), tb = wall_layout_edge_onset(sb, eb);
    if (ta == 0 && tb == 0) {
        return wall_layout_pair_remembered(sa, ea, sb, eb) ||
               (ea == WALL_LAYOUT_EDGE_TOP && eb == WALL_LAYOUT_EDGE_TOP) ||
               ((ea & 1) && ea == eb && wall_layout_flat_up(eff_up[ia]) && wall_layout_flat_up(eff_up[ib]));
    }
    if (!ta || !tb || !wall_layout_seam_timed(l, a_id, ea, b_id, eb)) return false;
    const uint32_t mask = effective_confirmed_mask(l);
    for (int i = 0; i < l->count; ++i) {
        const wall_layout_screen_t *x = &l->screen[i];
        if (!wall_layout_present(l, x, now_ms)) continue;
        for (int ex = 0; ex < 4; ++ex) {
            if ((x->id == a_id && ex == ea) || (x->id == b_id && ex == eb)) continue;
            const bool ca = x->id != a_id && (ea & 1) == (ex & 1) && wall_layout_seam_timed(l, a_id, ea, x->id, ex);
            const bool cb = x->id != b_id && (eb & 1) == (ex & 1) && wall_layout_seam_timed(l, b_id, eb, x->id, ex);
            if (!ca && !cb) continue;
            if (edge_mutually_proven_elsewhere(l, mask, x->id, ex, a_id, ea, b_id, eb)) continue;
            int err = 0;
            const bool fa = !ca || (yaw_seam_error(l, sa, ea, x, ex, &err) && err > WALL_LAYOUT_YAW_AGREE_DEG);
            const bool fb = !cb || (yaw_seam_error(l, sb, eb, x, ex, &err) && err > WALL_LAYOUT_YAW_AGREE_DEG);
            if (!(fa && fb)) return false;
        }
    }
    return true;
}

void wall_layout_yaw_purge_swiped(wall_layout_t *l, uint32_t now_ms)
{
    if (!l || l->yaw_ref_count < 2) return;
    for (int i = 0; i < l->count; ++i) {
        const wall_layout_screen_t *a = &l->screen[i];
        if (!yaw_ready(a) || (a->id != l->self && (int32_t)(now_ms - a->heard_ms) > WALL_LAYOUT_STALE_MS)) continue;
        for (int j = i + 1; j < l->count; ++j) {
            const wall_layout_screen_t *b = &l->screen[j];
            if (!yaw_ready(b) || (b->id != l->self && (int32_t)(now_ms - b->heard_ms) > WALL_LAYOUT_STALE_MS)) continue;
            const wall_layout_yaw_ref_t *ra = find_ref_c(l, a->id), *rb = find_ref_c(l, b->id);
            if (!ra || !rb || !ra->group || ra->group != rb->group) continue;
            bool conflict = false;
            for (int ea = 0; ea < 4 && !conflict; ++ea) {
                for (int eb = ea & 1; eb < 4 && !conflict; eb += 2) {
                    int err = 0;
                    if (wall_layout_swipe_proves(l, a->id, ea, b->id, eb, now_ms, WALL_LAYOUT_SWIPE_KEEP_MS) &&
                        yaw_seam_error(l, a, ea, b, eb, &err) && err > WALL_LAYOUT_YAW_AGREE_DEG) conflict = true;
                }
            }
            if (conflict) {
                wall_layout_yaw_forget(l, a->id);
                wall_layout_yaw_forget(l, b->id);
            }
        }
    }
}

void wall_layout_yaw_sync(wall_layout_t *l, uint32_t now_ms)
{
    if (l->decided_remote) return;
    for (int i = l->yaw_ref_count - 1; i >= 0; --i) {
        const int si = find_screen_idx(l, l->yaw_ref[i].id);
        if (si < 0 || l->screen[si].yaw_epoch == 0 || l->screen[si].yaw_epoch != l->yaw_ref[i].epoch) {
            l->yaw_ref[i] = l->yaw_ref[--l->yaw_ref_count];
            memset(&l->yaw_ref[l->yaw_ref_count], 0, sizeof(l->yaw_ref[0]));
        }
    }
    if (!l->decided_confirmed) return;
    uint8_t eff_up[N];
    wall_layout_effective_ups(l, now_ms, eff_up);
    int seam_a[2 * N], seam_b[2 * N], seam_drot[2 * N], nseams = 0;
    for (int k = 0; k < l->decided.count && nseams < 2 * N; ++k) {
        if (!(l->decided_confirmed & (1U << k))) continue;
        const wall_layout_seam_t *s = &l->decided.seam[k];
        if ((s->ea & 1) != (s->eb & 1)) continue;
        const int ia = find_screen_idx(l, s->a), ib = find_screen_idx(l, s->b);
        if (ia < 0 || ib < 0 || ia == ib) continue;
        const wall_layout_screen_t *sa = &l->screen[ia], *sb = &l->screen[ib];
        if (!fresh_still_yaw(l, sa, now_ms) || !fresh_still_yaw(l, sb, now_ms) ||
            !wall_layout_swipe_pair_contact(sa, s->ea, sb, s->eb) ||
            !seam_anchored_impl(l, eff_up, ia, s->ea, ib, s->eb, true, now_ms)) continue;
        seam_a[nseams] = ia;
        seam_b[nseams] = ib;
        seam_drot[nseams++] = (s->eb - s->ea + 2) & 3;
    }
    if (!nseams) return;
    bool visited[N] = { false };
    int rot[N], comp[N];
    for (int start = 0; start < l->count; ++start) {
        if (visited[start]) continue;
        int head = 0, tail = 0;
        bool ok = true;
        visited[start] = true;
        rot[start] = 0;
        comp[tail++] = start;
        while (head < tail) {
            const int u = comp[head++];
            for (int k = 0; k < nseams; ++k) {
                int v, drot;
                if (seam_a[k] == u) { v = seam_b[k]; drot = seam_drot[k]; }
                else if (seam_b[k] == u) { v = seam_a[k]; drot = (4 - seam_drot[k]) & 3; }
                else continue;
                const int next_rot = (rot[u] + drot) & 3;
                if (!visited[v]) { visited[v] = true; rot[v] = next_rot; comp[tail++] = v; }
                else if (rot[v] != next_rot) ok = false;
            }
        }
        if (!ok || tail < 2) continue;
        int anchor = comp[0];
        for (int i = 1; i < tail; ++i) {
            if (anchor_better(l, comp[i], anchor)) anchor = comp[i];
        }
        const wall_layout_screen_t *sa = &l->screen[anchor];
        const int ridx = find_ref_idx(l, sa->id);
        wall_layout_yaw_ref_t *ra = ridx >= 0 ? &l->yaw_ref[ridx] : NULL;
        if (!ra || !ra->group || ra->epoch != sa->yaw_epoch) {
            uint16_t group = ++l->yaw_next_group;
            if (!group) group = ++l->yaw_next_group;
            ra = upsert_ref(l, sa->id);
            if (!ra) continue;
            ra->epoch = sa->yaw_epoch; ra->group = group; ra->offset_deg = (int16_t)wrap360(sa->yaw_deg);
        }
        const uint16_t target_group = ra->group;
        const int anchor_world = wrap360((int)sa->yaw_deg - (int)ra->offset_deg);
        for (int i = 0; i < tail; ++i) {
            const int u = comp[i];
            if (u == anchor) continue;
            const wall_layout_screen_t *su = &l->screen[u];
            const int expected_world = wrap360(anchor_world + ((rot[u] - rot[anchor]) & 3) * 90);
            const int new_offset = wrap360((int)su->yaw_deg - expected_world);
            const int uidx = find_ref_idx(l, su->id);
            wall_layout_yaw_ref_t *ru = uidx >= 0 ? &l->yaw_ref[uidx] : NULL;
            if (!ru || !ru->group || ru->epoch != su->yaw_epoch) {
                ru = upsert_ref(l, su->id);
                if (ru) { ru->epoch = su->yaw_epoch; ru->group = target_group; ru->offset_deg = (int16_t)new_offset; }
            } else if (ru->group != target_group) {
                const uint16_t old_group = ru->group;
                const int shift = wrap360(new_offset - (int)ru->offset_deg);
                for (int r = 0; r < l->yaw_ref_count; ++r) {
                    if (l->yaw_ref[r].group == old_group) {
                        l->yaw_ref[r].offset_deg = (int16_t)wrap360((int)l->yaw_ref[r].offset_deg + shift);
                        l->yaw_ref[r].group = target_group;
                    }
                }
            } else if (abs(wall_layout_yaw_diff(new_offset, ru->offset_deg)) > YAW_RESYNC_DEG) {
                ru->offset_deg = (int16_t)new_offset;
            }
        }
    }
}

float wall_layout_yaw_penalty(const wall_layout_work_t *w, int i, int ei, int j, int ej)
{
    if (!wall_layout_flat_up(w->v.up[i]) || !wall_layout_flat_up(w->v.up[j])) return 0.0f;
    int err = 0;
    if (!yaw_seam_error(w->l, wall_layout_scr(w, i), ei, wall_layout_scr(w, j), ej, &err) ||
        err <= WALL_LAYOUT_YAW_AGREE_DEG) return 0.0f;
    if (err >= WALL_LAYOUT_YAW_MISMATCH_DEG) return -WALL_LAYOUT_YAW_PENALTY;
    const float span = (float)(WALL_LAYOUT_YAW_MISMATCH_DEG - WALL_LAYOUT_YAW_AGREE_DEG);
    return -WALL_LAYOUT_YAW_PENALTY * (float)(err - WALL_LAYOUT_YAW_AGREE_DEG) / span;
}

bool wall_layout_yaw_proves(const wall_layout_t *l, uint64_t a_id, int ea, uint64_t b_id, int eb)
{
    const int ia = find_screen_idx(l, a_id), ib = find_screen_idx(l, b_id);
    int err = 0;
    return ia >= 0 && ib >= 0 && ia != ib &&
           yaw_seam_error(l, &l->screen[ia], ea, &l->screen[ib], eb, &err) && err <= WALL_LAYOUT_YAW_AGREE_DEG;
}

void wall_layout_tilt_unify(const wall_layout_t *l, const int *idx, int n, uint8_t *up_out)
{
    bool has_standing = false, has_flat = false;
    for (int i = 0; i < n; ++i) {
        up_out[i] = l->screen[idx[i]].up;
        if (wall_layout_flat_up(up_out[i])) has_flat = true;
        else has_standing = true;
    }
    if (!has_standing || !has_flat) return;
    for (int j = 0; j < n; ++j) {
        if (!wall_layout_flat_up(up_out[j])) continue;
        const wall_layout_screen_t *sj = &l->screen[idx[j]];
        const int tj = tilt_pct(sj);
        if (tj < 0 || sj->tilt_hint < 1 || sj->tilt_hint > 4) continue;
        for (int i = 0; i < n; ++i) {
            const wall_layout_screen_t *si = &l->screen[idx[i]];
            if (wall_layout_flat_up(si->up)) continue;
            const int ti = tilt_pct(si);
            if (ti >= 0 && abs(ti - tj) <= WALL_LAYOUT_TILT_COPLANAR_G) {
                up_out[j] = (uint8_t)(sj->tilt_hint - 1);
                break;
            }
        }
    }
    uint8_t after_p1[N];
    memcpy(after_p1, up_out, (size_t)n);
    for (int i = 0; i < n; ++i) {
        if (wall_layout_flat_up(after_p1[i])) continue;
        const int ti = tilt_pct(&l->screen[idx[i]]);
        if (ti < 0 || ti > WALL_LAYOUT_TILT_DEMOTE_MAX_G) continue;
        for (int j = 0; j < n; ++j) {
            if (!wall_layout_flat_up(after_p1[j])) continue;
            const int tj = tilt_pct(&l->screen[idx[j]]);
            if (tj >= 0 && abs(ti - tj) <= WALL_LAYOUT_TILT_COPLANAR_G) {
                up_out[i] = WALL_LAYOUT_UP_FLAT;
                break;
            }
        }
    }
}

void wall_layout_effective_ups(const wall_layout_t *l, uint32_t now_ms, uint8_t up_out[N])
{
    int idx[N] = { 0 }, n = 0;
    uint8_t present_up[N] = { 0 };
    for (int i = 0; i < l->count; ++i) {
        up_out[i] = l->screen[i].up;
        if (wall_layout_present(l, &l->screen[i], now_ms)) idx[n++] = i;
    }
    wall_layout_tilt_unify(l, idx, n, present_up);
    for (int k = 0; k < n; ++k) up_out[idx[k]] = present_up[k];
}
