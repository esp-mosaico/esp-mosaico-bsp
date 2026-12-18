/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "wall_layout_result.h"
#include "wall_layout_rssi.h"
#include "wall_layout_swipe.h"
#include "wall_layout_yaw.h"

#include <string.h>

#define N WALL_LAYOUT_SCREENS
#define NONE WALL_LAYOUT_NONE
#define NO_SCORE WALL_LAYOUT_NO_SCORE
#define ABSENT WALL_LAYOUT_PARTNER_NONE
#define PARTNERS WALL_LAYOUT_PARTNERS
#define TIE WALL_LAYOUT_SCORE_TIE
#define HEAD_BYTES 5
#define SEAM_BYTES 5
#define DOUBT_BYTES 3
#define MASK_BITS 32

static WALL_LAYOUT_BIG float s_partner_best[N][4][PARTNERS];

void wall_layout_result_reset(wall_layout_work_t *w)
{
    w->partner_best = s_partner_best;
    for (int i = 0; i < N; ++i)
        for (int e = 0; e < 4; ++e)
            for (int p = 0; p < PARTNERS; ++p) w->partner_best[i][e][p] = NO_SCORE;
}

static void result_record(wall_layout_work_t *w, const wall_layout_pair_t *seams, int count, float score)
{
    uint8_t partner[N][4];
    memset(partner, ABSENT, sizeof(partner));
    for (int k = 0; k < count; ++k) {
        const wall_layout_pair_t *p = &seams[k];
        partner[p->a][p->ea] = (uint8_t)(4 * p->b + p->eb);
        partner[p->b][p->eb] = (uint8_t)(4 * p->a + p->ea);
    }
    for (int i = 0; i < w->v.n; ++i)
        for (int e = 0; e < 4; ++e)
            if (score > w->partner_best[i][e][partner[i][e]]) w->partner_best[i][e][partner[i][e]] = score;
}

bool wall_layout_result_possible(const wall_layout_work_t *w, int i, int e, int partner)
{
    return w->partner_best && w->best > NO_SCORE && w->partner_best[i][e][partner] > NO_SCORE &&
           w->partner_best[i][e][partner] >= w->best - w->margin - TIE;
}

bool wall_layout_result_ambiguous(const wall_layout_work_t *w, int i, int e)
{
    int count = 0;
    for (int p = 0; p < PARTNERS; ++p) {
        if (wall_layout_result_possible(w, i, e, p) && ++count > 1) return true;
    }
    return false;
}

static bool seam_equal(const wall_layout_seam_t *a, const wall_layout_seam_t *b)
{
    return (a->a == b->a && a->ea == b->ea && a->b == b->b && a->eb == b->eb) ||
           (a->a == b->b && a->ea == b->eb && a->b == b->a && a->eb == b->ea);
}

static bool certified(const wall_layout_set_t *set, uint32_t mask, const wall_layout_seam_t *p)
{
    for (int k = 0; k < set->count; ++k) {
        if ((mask & (1U << k)) && seam_equal(&set->seam[k], p)) return true;
    }
    return false;
}

bool wall_layout_confirmed(const wall_layout_t *l, uint64_t a, int ea, uint64_t b, int eb)
{
    const wall_layout_seam_t p = { .a = a, .b = b, .ea = (uint8_t)ea, .eb = (uint8_t)eb };
    return certified(&l->decided, l->decided_confirmed, &p);
}

bool wall_layout_placed(const wall_layout_t *l, uint64_t id)
{
    for (int k = 0; k < l->decided.count; ++k) {
        if (l->decided.seam[k].a == id || l->decided.seam[k].b == id) return true;
    }
    return false;
}

static bool seam_before(const wall_layout_seam_t *a, const wall_layout_seam_t *b)
{
    if (a->a != b->a) return a->a < b->a;
    if (a->ea != b->ea) return a->ea < b->ea;
    if (a->b != b->b) return a->b < b->b;
    return a->eb < b->eb;
}

static void canonical(wall_layout_set_t *set, uint32_t *mask)
{
    bool sure[2 * N];
    for (int k = 0; k < set->count; ++k) {
        wall_layout_seam_t p = set->seam[k];
        if (p.a > p.b) p = (wall_layout_seam_t) { .a = p.b, .b = p.a, .ea = p.eb, .eb = p.ea };
        const bool known = (*mask & (1U << k)) != 0;
        int at = k;
        while (at > 0 && seam_before(&p, &set->seam[at - 1])) {
            set->seam[at] = set->seam[at - 1];
            sure[at] = sure[at - 1];
            --at;
        }
        set->seam[at] = p;
        sure[at] = known;
    }
    *mask = 0;
    for (int k = 0; k < set->count; ++k) {
        if (sure[k]) *mask |= 1U << k;
    }
}

static int id_index(const uint64_t *id, int count, uint64_t wanted)
{
    for (int k = 0; k < count; ++k) {
        if (id[k] == wanted) return k;
    }
    return NONE;
}

static void result_bound(wall_layout_set_t *set, uint32_t *confirmed, uint64_t prompt_id)
{
    canonical(set, confirmed);
    uint64_t needed[N];
    int nn = 0, ns = 0;
    if (prompt_id) needed[nn++] = prompt_id;
    bool keep[2 * N] = { false };
    for (int k = 0; k < set->count; ++k) {
        if ((*confirmed & (1U << k)) && HEAD_BYTES + SEAM_BYTES * (ns + 1) + DOUBT_BYTES * nn <= WALL_LAYOUT_DECISION_MAX) {
            keep[k] = true;
            ++ns;
        }
    }
    for (int k = 0; k < set->count; ++k) {
        if (*confirmed & (1U << k)) continue;
        const wall_layout_seam_t *p = &set->seam[k];
        const bool add_a = id_index(needed, nn, p->a) == NONE, add_b = id_index(needed, nn, p->b) == NONE;
        const int extra = (int)add_a + (int)add_b;
        if (nn + extra > N || HEAD_BYTES + SEAM_BYTES * (ns + 1) + DOUBT_BYTES * (nn + extra) > WALL_LAYOUT_DECISION_MAX) continue;
        keep[k] = true;
        ++ns;
        if (add_a) needed[nn++] = p->a;
        if (add_b) needed[nn++] = p->b;
    }
    int kept = 0;
    uint32_t mask = 0;
    for (int k = 0; k < set->count; ++k) {
        if (keep[k]) {
            set->seam[kept] = set->seam[k];
            if (*confirmed & (1U << k)) mask |= 1U << kept;
            ++kept;
        }
    }
    set->count = kept;
    *confirmed = mask;
}

static void add_doubt(wall_layout_t *l, uint64_t id, uint8_t edge)
{
    for (int k = 0; k < l->ambiguous_count; ++k) {
        if (l->ambiguous[k].id == id && l->ambiguous[k].edge == edge) return;
    }
    if (l->ambiguous_count < 4 * N) {
        l->ambiguous[l->ambiguous_count++] = (wall_layout_ambiguous_t) { .id = id, .edge = edge };
    }
}

static void mark_provisional(wall_layout_t *l, const wall_layout_set_t *set, uint32_t confirmed)
{
    for (int k = 0; k < set->count; ++k) {
        if (!(confirmed & (1U << k))) {
            add_doubt(l, set->seam[k].a, set->seam[k].ea);
            add_doubt(l, set->seam[k].b, set->seam[k].eb);
        }
    }
}

void wall_layout_result_recontact(wall_layout_t *l, const wall_layout_screen_t *before, const wall_layout_screen_t *after)
{
    if (l->decided_remote || !(l->decided_confirmed | l->best_confirmed | l->pending_confirmed)) return;
    uint8_t edges = wall_layout_screen_restarted(before, after) ? 0x0fU : before->contacts & ~after->contacts;
    if (before->bottom == WALL_LAYOUT_BOTTOM_F && after->bottom == WALL_LAYOUT_BOTTOM_R) edges |= 1U << WALL_LAYOUT_EDGE_BOTTOM;
    for (int e = 0; e < 4; ++e) {
        const uint32_t made = wall_layout_edge_onset(after, e);
        if (made && made != wall_layout_edge_onset(before, e)) edges |= 1U << e;
    }
    if (!edges) return;
    const wall_layout_set_t *sets[3] = { &l->decided, &l->best, &l->pending };
    uint32_t *masks[3] = { &l->decided_confirmed, &l->best_confirmed, &l->pending_confirmed };
    for (int i = 0; i < 3; ++i) {
        for (int k = 0; k < sets[i]->count; ++k) {
            const wall_layout_seam_t *s = &sets[i]->seam[k];
            if ((s->a == after->id && (edges & (1U << s->ea))) || (s->b == after->id && (edges & (1U << s->eb)))) {
                *masks[i] &= ~(1U << k);
                if (i == 2) l->have_pending = false;
            }
        }
    }
}

static void clear_confirmed_doubt(wall_layout_t *l)
{
    int kept = 0;
    for (int k = 0; k < l->ambiguous_count; ++k) {
        const wall_layout_ambiguous_t *a = &l->ambiguous[k];
        bool sure = false;
        for (int s = 0; s < l->decided.count && !sure; ++s) {
            const wall_layout_seam_t *p = &l->decided.seam[s];
            sure = (l->decided_confirmed & (1U << s)) &&
                   ((p->a == a->id && p->ea == a->edge) || (p->b == a->id && p->eb == a->edge));
        }
        if (!sure) l->ambiguous[kept++] = *a;
    }
    l->ambiguous_count = kept;
}

static const wall_layout_screen_t *heard_screen(const wall_layout_t *l, uint64_t id)
{
    for (int i = 0; i < l->count; ++i) {
        if (l->screen[i].id == id) return &l->screen[i];
    }
    return NULL;
}

static bool seam_remembered(const wall_layout_t *l, const wall_layout_seam_t *s)
{
    const wall_layout_screen_t *a = heard_screen(l, s->a), *b = heard_screen(l, s->b);
    return a && b && wall_layout_pair_proven(a, s->ea, b, s->eb);
}

static bool seam_id_proven(const wall_layout_t *l, const wall_layout_seam_t *s, uint32_t now_ms)
{
    return seam_remembered(l, s) || wall_layout_swipe_proves(l, s->a, s->ea, s->b, s->eb, now_ms, WALL_LAYOUT_SWIPE_KEEP_MS);
}

static bool guarded_top(const wall_layout_screen_t *s) { return s && (s->top_disturbed || s->top_needs_proof); }

static bool seam_proof_needed(const wall_layout_t *l, const wall_layout_seam_t *s)
{
    return (s->ea == WALL_LAYOUT_EDGE_TOP && guarded_top(heard_screen(l, s->a))) ||
           (s->eb == WALL_LAYOUT_EDGE_TOP && guarded_top(heard_screen(l, s->b)));
}

static bool seam_has_live_proof(const wall_layout_t *l, const wall_layout_seam_t *s, uint32_t now_ms)
{
    const wall_layout_screen_t *a = heard_screen(l, s->a), *b = heard_screen(l, s->b);
    return a && b && (int32_t)(now_ms - a->heard_ms) <= WALL_LAYOUT_STALE_MS &&
           (int32_t)(now_ms - b->heard_ms) <= WALL_LAYOUT_STALE_MS && seam_id_proven(l, s, now_ms);
}

static uint32_t decided_unambiguous_mask(const wall_layout_t *l)
{
    uint32_t mask = 0;
    for (int k = 0; k < l->decided.count && k < MASK_BITS; ++k) {
        const wall_layout_seam_t *t = &l->decided.seam[k];
        if (!(wall_layout_ambiguous_edges(l, t->a) & (1U << t->ea)) &&
            !(wall_layout_ambiguous_edges(l, t->b) & (1U << t->eb))) mask |= 1U << k;
    }
    return mask;
}

static bool fresh_still_ready(const wall_layout_screen_t *s, uint32_t now_ms)
{
    return s && s->still && s->mag_status == WALL_LAYOUT_MAG_READY &&
           (int32_t)(now_ms - s->heard_ms) <= WALL_LAYOUT_STALE_MS;
}

static bool seam_closed_by_confirmed(const wall_layout_t *l, const wall_layout_set_t *set, uint32_t base_confirmed,
                                     const wall_layout_seam_t *s, uint32_t now_ms)
{
    if (!fresh_still_ready(heard_screen(l, s->a), now_ms) || !fresh_still_ready(heard_screen(l, s->b), now_ms)) return false;
    uint64_t reach[N];
    int nr = 0;
    reach[nr++] = s->a;
    for (int head = 0; head < nr; ++head) {
        const uint64_t cur = reach[head];
        for (int k = 0; k < set->count && k < MASK_BITS; ++k) {
            if (!(base_confirmed & (1U << k))) continue;
            const wall_layout_seam_t *t = &set->seam[k];
            if (seam_equal(t, s) || (seam_proof_needed(l, t) && !seam_has_live_proof(l, t, now_ms))) continue;
            if (!fresh_still_ready(heard_screen(l, t->a), now_ms) || !fresh_still_ready(heard_screen(l, t->b), now_ms)) continue;
            const uint64_t next = t->a == cur ? t->b : (t->b == cur ? t->a : 0);
            if (!next) continue;
            if (next == s->b) return true;
            if (id_index(reach, nr, next) == NONE && nr < N) reach[nr++] = next;
        }
    }
    return false;
}

static bool seam_pairable(const wall_layout_t *l, const wall_layout_seam_t *s, uint32_t now_ms)
{
    if (!seam_proof_needed(l, s)) return true;
    if ((wall_layout_ambiguous_edges(l, s->a) & (1U << s->ea)) ||
        (wall_layout_ambiguous_edges(l, s->b) & (1U << s->eb))) return false;
    if (seam_has_live_proof(l, s, now_ms)) return true;
    if (!certified(&l->decided, UINT32_MAX, s)) return false;
    return seam_closed_by_confirmed(l, &l->decided,
                                    l->decided_remote ? decided_unambiguous_mask(l) : l->decided_confirmed, s, now_ms);
}

bool wall_layout_seam_admissible(const wall_layout_t *l, const wall_layout_seam_t *s, uint32_t now_ms)
{
    return l && s && s->a && s->b && s->a != s->b && s->ea < 4 && s->eb < 4 &&
           certified(&l->decided, UINT32_MAX, s) && seam_pairable(l, s, now_ms);
}

static uint32_t confirm_with_live_proof(const wall_layout_t *l, const wall_layout_set_t *set, uint32_t mask, uint32_t now_ms)
{
    uint32_t base = mask;
    for (int k = 0; k < set->count; ++k) {
        const wall_layout_seam_t *s = &set->seam[k];
        if ((base & (1U << k)) && seam_proof_needed(l, s) && !seam_has_live_proof(l, s, now_ms)) base &= ~(1U << k);
    }
    uint32_t out = base;
    for (int k = 0; k < set->count; ++k) {
        if (((mask & ~base) & (1U << k)) && seam_closed_by_confirmed(l, set, base, &set->seam[k], now_ms)) out |= 1U << k;
    }
    return out;
}

static bool same_layout(const wall_layout_pair_t *a, int na, const wall_layout_pair_t *b, int nb)
{
    if (na != nb) return false;
    for (int i = 0; i < na; ++i) {
        bool found = false;
        for (int j = 0; j < nb && !found; ++j) found = wall_layout_same_pair(&a[i], &b[j]);
        if (!found) return false;
    }
    return true;
}

int wall_layout_placement_seams(const wall_layout_work_t *w, const wall_layout_grid_t *g, wall_layout_pair_t *seams, int count)
{
    static const int8_t DX[4] = { 0, 1, 0, -1 }, DY[4] = { 1, 0, -1, 0 };
    for (int a = 0; a < w->v.n; ++a) {
        for (int ea = 0; ea < 4; ++ea) {
            if (g->partner[a][ea] != NONE) continue;
            const int d = wall_layout_dir_of(ea, g->rot[a]);
            for (int b = a + 1; b < w->v.n; ++b) {
                if (g->group[b] != g->group[a] || g->x[b] != g->x[a] + DX[d] || g->y[b] != g->y[a] + DY[d]) continue;
                const int eb = (d + 2 + g->rot[b]) & 3;
                if (g->partner[b][eb] == NONE && count < 2 * N) {
                    seams[count++] = (wall_layout_pair_t) { (int8_t)a, (uint8_t)ea, (int8_t)b, (uint8_t)eb };
                }
                break;
            }
        }
    }
    return count;
}

void wall_layout_result_offer(wall_layout_work_t *w, const wall_layout_pair_t *offered, int n)
{
    wall_layout_grid_t g;
    wall_layout_pair_t seams[2 * N];
    if (n < 0 || n > 2 * N || !wall_layout_place(w, offered, n, &g)) return;
    if (n > 0) memcpy(seams, offered, (size_t)n * sizeof(seams[0]));
    const int count = wall_layout_placement_seams(w, &g, seams, n);
    const float score = wall_layout_score(w, seams, count, &g);
    if (score <= NO_SCORE * 0.5f || score < w->best - w->margin - TIE) return;
    for (int k = 0; k < w->near_n; ++k) {
        if (same_layout(w->near_seams[k], w->near_count[k], seams, count)) return;
    }
    wall_layout_result_keep(w, seams, count, score, true);
}

static bool pair_remembered_in_view(const wall_layout_work_t *w, const wall_layout_pair_t *p)
{
    for (int r = 0; r < w->nremembered; ++r) {
        if (wall_layout_same_pair(p, &w->remembered[r])) return true;
    }
    return false;
}

static int turned_screens(const wall_layout_work_t *w, const wall_layout_pair_t *seams, int count)
{
    wall_layout_grid_t g;
    if (!wall_layout_place(w, seams, count, &g)) return 0;
    int turned = 0;
    for (int group = 0; group < w->v.n; ++group) {
        int by_rot[4] = { 0 }, size = 0, most = 0;
        for (int i = 0; i < w->v.n; ++i) {
            if (g.group[i] == group && wall_layout_flat_up(w->v.up[i])) {
                ++size;
                if (++by_rot[g.rot[i] & 3] > most) most = by_rot[g.rot[i] & 3];
            }
        }
        turned += size - most;
    }
    return turned;
}

static int guessed_turns(const wall_layout_work_t *w, const wall_layout_pair_t *seams, int count)
{
    wall_layout_pair_t known[2 * N];
    int nknown = 0, unrem_side = 0;
    for (int k = 0; k < count; ++k) {
        if (pair_remembered_in_view(w, &seams[k])) known[nknown++] = seams[k];
        else if ((seams[k].ea & 1) && wall_layout_flat_up(w->v.up[seams[k].a]) &&
                 wall_layout_flat_up(w->v.up[seams[k].b]) && (seams[k].ea ^ seams[k].eb) != 2) ++unrem_side;
    }
    int screens = turned_screens(w, seams, count) - turned_screens(w, known, nknown);
    return (screens > 0 ? screens : 0) * (2 * N + 1) + unrem_side;
}

static int set_to_pairs(const wall_layout_work_t *w, const wall_layout_set_t *set, wall_layout_pair_t *pairs)
{
    int n = 0;
    for (int k = 0; k < set->count && n < 2 * N; ++k) {
        const wall_layout_seam_t *s = &set->seam[k];
        int ia = NONE, ib = NONE;
        for (int i = 0; i < w->v.n; ++i) {
            const uint64_t id = wall_layout_scr(w, i)->id;
            if (id == s->a) ia = i;
            if (id == s->b) ib = i;
        }
        if (ia != NONE && ib != NONE) pairs[n++] = (wall_layout_pair_t) { (int8_t)ia, s->ea, (int8_t)ib, s->eb };
    }
    return n;
}

int wall_layout_result_turned(const wall_layout_work_t *w, const wall_layout_set_t *set)
{
    wall_layout_pair_t pairs[2 * N];
    return guessed_turns(w, pairs, set_to_pairs(w, set, pairs));
}

static bool pair_remembered_effective(const wall_layout_work_t *w, const wall_layout_pair_t *p)
{
    return wall_layout_pair_remembered_active(w, p->a, p->ea, p->b, p->eb) &&
           wall_layout_rssi_observed(wall_layout_scr(w, p->a), wall_layout_scr(w, p->b)) &&
           wall_layout_rssi_penalty(w, p->a, p->b) > -WALL_LAYOUT_SCORE_TIE;
}

int wall_layout_result_remembered(const wall_layout_work_t *w, const wall_layout_set_t *set)
{
    wall_layout_pair_t pairs[2 * N];
    const int n = set_to_pairs(w, set, pairs);
    int rem = 0;
    for (int k = 0; k < n; ++k) rem += pair_remembered_effective(w, &pairs[k]);
    return rem;
}

static void placement_terms(const wall_layout_work_t *w, const wall_layout_pair_t *seams, int count,
                            int *remembered_out, int *turned_out, int *shared_out)
{
    int remembered = 0, shared = 0;
    for (int k = 0; k < count; ++k) {
        remembered += pair_remembered_effective(w, &seams[k]);
        for (int d = 0; d < w->ndecided; ++d) shared += wall_layout_same_pair(&seams[k], &w->decided[d]);
    }
    *remembered_out = remembered;
    *turned_out = guessed_turns(w, seams, count);
    *shared_out = shared;
}

static int placement_rank(const wall_layout_work_t *w, const wall_layout_pair_t *seams, int count)
{
    const int weight = 2 * N + 1, turn_span = (N + 1) * weight;
    int rem, turned, shared;
    placement_terms(w, seams, count, &rem, &turned, &shared);
    return (rem * turn_span - turned) * weight + shared;
}

static void copy_near(wall_layout_work_t *w, int to, int from)
{
    w->near_score[to] = w->near_score[from];
    w->near_count[to] = w->near_count[from];
    w->near_rank[to] = w->near_rank[from];
    if (w->near_count[from] > 0) {
        memcpy(w->near_seams[to], w->near_seams[from], (size_t)w->near_count[from] * sizeof(w->near_seams[0][0]));
    }
}

void wall_layout_result_keep(wall_layout_work_t *w, const wall_layout_pair_t *seams, int count, float score, bool offered)
{
    if (score > w->best) {
        w->second = w->best;
        w->best = score;
        while (w->near_n > 0 && w->near_score[w->near_n - 1] < score - w->margin - TIE) w->near_n--;
    } else if (score > w->second) {
        w->second = score;
    }
    if (score < w->best - w->margin - TIE) return;
    result_record(w, seams, count, score);
    const bool full = w->near_n == WALL_LAYOUT_NEAR;
    int slot = full ? WALL_LAYOUT_NEAR - 1 : w->near_n;
    if (full && !offered && score < w->near_score[slot] - TIE) return;
    const int rank = placement_rank(w, seams, count);
    if (full && !offered && score <= w->near_score[slot] + TIE) {
        int worst = -1;
        for (int k = 0; k < w->near_n; ++k) {
            if (w->near_score[k] >= score - TIE && w->near_score[k] <= score + TIE &&
                (worst < 0 || w->near_rank[k] < w->near_rank[worst])) worst = k;
        }
        if (worst < 0 || rank <= w->near_rank[worst]) return;
        slot = worst;
    }
    if (!full) w->near_n++;
    while (slot > 0 && w->near_score[slot - 1] < score) { copy_near(w, slot, slot - 1); slot--; }
    while (slot + 1 < w->near_n && w->near_score[slot + 1] > score) { copy_near(w, slot, slot + 1); slot++; }
    w->near_score[slot] = score;
    w->near_count[slot] = count;
    w->near_rank[slot] = rank;
    if (count > 0) memcpy(w->near_seams[slot], seams, (size_t)count * sizeof(seams[0]));
}

static int pick_near(const wall_layout_work_t *w)
{
    const float soft_floor = w->best - 0.5f * w->margin - TIE;
    const int weight = 2 * N + 1;
    int pick = 0, pick_rem = 0, pick_tie = 0;
    bool pick_close = true;
    for (int k = 0; k < w->near_n; ++k) {
        if (k > 0 && w->near_score[k] < w->best - w->margin - TIE) continue;
        int rem, turned, shared;
        placement_terms(w, w->near_seams[k], w->near_count[k], &rem, &turned, &shared);
        const int tie = -turned * weight + shared;
        const bool close = k == 0 || w->near_score[k] >= soft_floor;
        if (k == 0 || rem > pick_rem ||
            (rem == pick_rem && (close != pick_close ? close : (close && tie > pick_tie)))) {
            pick = k; pick_rem = rem; pick_tie = tie; pick_close = close;
        }
    }
    return pick;
}

void wall_layout_result_capture(wall_layout_result_t *out, const wall_layout_work_t *w)
{
    memset(out, 0, sizeof(*out));
    out->prompt_edge = WALL_LAYOUT_NO_PROMPT;
    out->nview = w->v.n;
    for (int i = 0; i < w->v.n; ++i) {
        out->view_id[i] = wall_layout_scr(w, i)->id;
        for (int e = 0; e < 4; ++e) {
            if (wall_layout_result_ambiguous(w, i, e)) {
                out->ambiguous[out->ambiguous_count++] = (wall_layout_ambiguous_t) { .id = out->view_id[i], .edge = (uint8_t)e };
            }
        }
    }
    if (w->near_n) {
        const int pick = pick_near(w);
        wall_layout_to_set(w, w->near_seams[pick], w->near_count[pick], &out->full);
        uint32_t needs_cycle = 0;
        for (int k = 0; k < w->near_count[pick]; ++k) {
            const wall_layout_pair_t *p = &w->near_seams[pick][k];
            const wall_layout_seam_t *s = &out->full.seam[k];
            const bool proven = seam_id_proven(w->l, s, w->now_ms) ||
                                wall_layout_seam_timed_alone(w->l, w->now_ms, s->a, s->ea, s->b, s->eb);
            if (!wall_layout_result_ambiguous(w, p->a, p->ea) && (!w->truncated || proven)) {
                if (!seam_proof_needed(w->l, s) || seam_has_live_proof(w->l, s, w->now_ms)) out->confirmed |= 1U << k;
                else needs_cycle |= 1U << k;
            }
        }
        if (needs_cycle) {
            const uint32_t base = out->confirmed;
            for (int k = 0; k < out->full.count; ++k) {
                if ((needs_cycle & (1U << k)) && seam_closed_by_confirmed(w->l, &out->full, base, &out->full.seam[k], w->now_ms)) {
                    out->confirmed |= 1U << k;
                }
            }
        }
        canonical(&out->full, &out->confirmed);
    }
    wall_layout_prompt_suggestion(w, &out->prompt_id, &out->prompt_edge);
    wall_layout_grid_t g;
    out->why = (wall_layout_why_t) {
        .screens = w->v.n, .evaluated = w->evaluated, .nodes = w->nodes,
        .best = w->best, .second = w->second, .near = w->near_n,
        .decided = wall_layout_score(w, w->decided, w->ndecided, &g), .truncated = w->truncated,
    };
}

static bool live(const wall_layout_t *l, uint64_t id, uint32_t now_ms) { const wall_layout_screen_t *s = heard_screen(l, id); return s && wall_layout_present(l, s, now_ms); }
static bool screen_still(const wall_layout_t *l, uint64_t id) { const wall_layout_screen_t *s = heard_screen(l, id); return s && s->still; }

static void remove_departed(wall_layout_t *l, uint32_t now_ms)
{
    int kept = 0; uint32_t mask = 0;
    for (int k = 0; k < l->decided.count; ++k) {
        const wall_layout_seam_t p = l->decided.seam[k];
        if (live(l, p.a, now_ms) && live(l, p.b, now_ms)) {
            l->decided.seam[kept] = p;
            if (l->decided_confirmed & (1U << k)) mask |= 1U << kept;
            ++kept;
        }
    }
    l->decided.count = kept; l->decided_confirmed = mask;
}

void wall_layout_forget_confirmation(wall_layout_t *l)
{
    l->decided_confirmed = l->best_confirmed = l->pending_confirmed = 0;
    l->decided_remote = l->have_pending = false;
    result_bound(&l->decided, &l->decided_confirmed, l->prompt_id);
    mark_provisional(l, &l->decided, 0);
}

void wall_layout_result_invalidate(wall_layout_t *l, uint32_t now_ms)
{
    remove_departed(l, now_ms);
    l->prompt_id = 0; l->prompt_edge = WALL_LAYOUT_NO_PROMPT; l->ambiguous_count = 0;
    wall_layout_forget_confirmation(l);
    l->best = l->decided; l->pending.count = 0;
}

static bool prompt_ready(const wall_layout_t *l, const wall_layout_result_t *r, uint64_t id, int edge, uint32_t now_ms)
{
    bool eligible = false;
    for (int i = 0; i < l->count; ++i) {
        const wall_layout_screen_t *s = &l->screen[i];
        if (id_index(r->view_id, r->nview, s->id) == NONE) continue;
        if (!s->still || (s->handled_ms && (int32_t)(now_ms - s->handled_ms) < WALL_LAYOUT_PROMPT_QUIET_MS)) return false;
        for (int e = 0; e < 4; ++e) {
            if ((s->swipe_out_ms[e] && (int32_t)(now_ms - s->swipe_out_ms[e]) < WALL_LAYOUT_PROMPT_QUIET_MS) ||
                (s->swipe_in_ms[e] && (int32_t)(now_ms - s->swipe_in_ms[e]) < WALL_LAYOUT_PROMPT_QUIET_MS)) return false;
        }
        if (s->id == id && wall_layout_prompt_rank(s, edge) >= 0) eligible = true;
    }
    return eligible;
}

static bool incumbent_seam_protected(const wall_layout_t *l, const wall_layout_seam_t *s, uint32_t now_ms)
{
    return live(l, s->a, now_ms) && live(l, s->b, now_ms) && screen_still(l, s->a) && screen_still(l, s->b) &&
           (!seam_proof_needed(l, s) || seam_has_live_proof(l, s, now_ms) ||
            seam_closed_by_confirmed(l, &l->decided, l->decided_confirmed, s, now_ms));
}

static bool seam_live_session(const wall_layout_screen_t *a, int ea, const wall_layout_screen_t *b, int eb)
{
    if ((ea & 1) && (eb & 1)) return a->side[ea] == b->id && a->side_edge[ea] == eb && b->side[eb] == a->id && b->side_edge[eb] == ea;
    if (!(ea & 1) && !(eb & 1)) return a->seam[ea] == b->id && a->seam_edge[ea] == eb && b->seam[eb] == a->id && b->seam_edge[eb] == ea;
    return false;
}

static bool seam_edge_intact(const wall_layout_screen_t *s, int e)
{
    if (!s) return false;
    if (e == WALL_LAYOUT_EDGE_TOP) {
        return s->mag_status == WALL_LAYOUT_MAG_MISSING || s->top_k == WALL_LAYOUT_K_UNKNOWN || s->top_k >= WALL_LAYOUT_PROMPT_TOP_K;
    }
    if (e == WALL_LAYOUT_EDGE_BOTTOM) return s->bottom != WALL_LAYOUT_BOTTOM_R;
    return (e & 1) && (s->mag_status == WALL_LAYOUT_MAG_MISSING || (s->contacts & (1U << e)) != 0);
}

static bool incumbent_live_session(const wall_layout_t *l, const wall_layout_seam_t *s, uint32_t now_ms)
{
    const wall_layout_screen_t *a = heard_screen(l, s->a), *b = heard_screen(l, s->b);
    return a && b && live(l, s->a, now_ms) && live(l, s->b, now_ms) &&
           seam_live_session(a, s->ea, b, s->eb) && seam_edge_intact(a, s->ea) && seam_edge_intact(b, s->eb) &&
           (!seam_proof_needed(l, s) || seam_has_live_proof(l, s, now_ms) ||
            seam_closed_by_confirmed(l, &l->decided, l->decided_remote ? decided_unambiguous_mask(l) : l->decided_confirmed, s, now_ms));
}

static bool corroborated_startup_seam(const wall_layout_t *l, const wall_layout_seam_t *s, uint32_t now_ms)
{
    const wall_layout_screen_t *a = heard_screen(l, s->a), *b = heard_screen(l, s->b);
    if (!a || !b || a->mag_status != WALL_LAYOUT_MAG_READY || b->mag_status != WALL_LAYOUT_MAG_READY ||
        (int32_t)(now_ms - a->heard_ms) > WALL_LAYOUT_STALE_MS || (int32_t)(now_ms - b->heard_ms) > WALL_LAYOUT_STALE_MS ||
        !seam_edge_intact(a, s->ea) || !seam_edge_intact(b, s->eb)) return false;
    return seam_id_proven(l, s, now_ms) || (a->still && b->still && wall_layout_rssi_near_seam(a, s->ea, b, s->eb));
}

static bool unexplained_sides(const wall_layout_t *l, const wall_layout_set_t *set, uint32_t now_ms)
{
    const uint8_t sides = (1U << WALL_LAYOUT_EDGE_RIGHT) | (1U << WALL_LAYOUT_EDGE_LEFT);
    for (int i = 0; i < l->count; ++i) {
        const wall_layout_screen_t *s = &l->screen[i];
        if (s->mag_status != WALL_LAYOUT_MAG_READY || (int32_t)(now_ms - s->heard_ms) > WALL_LAYOUT_STALE_MS) continue;
        uint8_t u = s->contacts & sides;
        for (int k = 0; u && k < set->count; ++k) {
            if (set->seam[k].a == s->id) u &= ~(1U << set->seam[k].ea);
            if (set->seam[k].b == s->id) u &= ~(1U << set->seam[k].eb);
        }
        if (u) return true;
    }
    return false;
}

bool wall_layout_result_filter_unresolved(const wall_layout_t *l, const wall_layout_result_t *result,
                                          wall_layout_result_t *filtered, uint32_t now_ms)
{
    const wall_layout_set_t *set = &result->full;
    if (!set->count || !unexplained_sides(l, set, now_ms)) return false;
    uint32_t keep = 0;
    for (int k = 0; k < set->count; ++k) {
        const wall_layout_seam_t *seam = &set->seam[k];
        if ((certified(&l->decided, UINT32_MAX, seam) && incumbent_live_session(l, seam, now_ms)) ||
            corroborated_startup_seam(l, seam, now_ms)) keep |= 1U << k;
    }
    if (keep == (1U << set->count) - 1U) return false;
    *filtered = *result;
    filtered->full.count = 0;
    filtered->confirmed = 0;
    filtered->why.truncated = true;
    for (int k = 0; k < set->count; ++k) {
        if (keep & (1U << k)) filtered->full.seam[filtered->full.count++] = set->seam[k];
    }
    return true;
}

static bool stale_drops_incumbent(const wall_layout_t *l, const wall_layout_result_t *r, uint32_t confirmed,
                                  uint32_t now_ms, bool current)
{
    if (current || !r->why.truncated) return false;
    const uint32_t all = r->full.count >= MASK_BITS ? UINT32_MAX : ((1U << r->full.count) - 1U);
    for (int k = 0; k < l->decided.count; ++k) {
        const wall_layout_seam_t *s = &l->decided.seam[k];
        const bool keep = ((l->decided_confirmed & (1U << k)) && incumbent_seam_protected(l, s, now_ms)) ||
                          incumbent_live_session(l, s, now_ms);
        if (!keep || certified(&r->full, all, s)) continue;
        bool replaced = false;
        for (int j = 0; j < r->full.count && !replaced; ++j) {
            if (!(confirmed & (1U << j))) continue;
            const wall_layout_seam_t *c = &r->full.seam[j];
            replaced = (c->a == s->a && c->ea == s->ea) || (c->b == s->a && c->eb == s->ea) ||
                       (c->a == s->b && c->ea == s->eb) || (c->b == s->b && c->eb == s->eb);
        }
        if (!replaced) return true;
    }
    return false;
}

static bool keep_confirmed_incumbent(const wall_layout_t *l, const wall_layout_result_t *r, uint32_t now_ms, bool current)
{
    if (!current || !r->why.truncated || !l->decided_confirmed || r->full.count <= l->decided.count) return false;
    const uint32_t all = r->full.count >= MASK_BITS ? UINT32_MAX : ((1U << r->full.count) - 1U);
    for (int k = 0; k < l->decided.count; ++k) {
        const wall_layout_seam_t *s = &l->decided.seam[k];
        if (!live(l, s->a, now_ms) || !live(l, s->b, now_ms) ||
            ((l->decided_confirmed & (1U << k)) && !certified(&r->full, all, s))) return false;
    }
    return true;
}

static uint32_t carried_mask(const wall_layout_t *l, const wall_layout_set_t *set, bool include_pending)
{
    uint32_t mask = 0;
    for (int k = 0; k < set->count && k < MASK_BITS; ++k) {
        const wall_layout_seam_t *s = &set->seam[k];
        if (screen_still(l, s->a) && screen_still(l, s->b) &&
            (certified(&l->decided, l->decided_confirmed, s) ||
             (include_pending && l->have_pending && certified(&l->pending, l->pending_confirmed, s)))) mask |= 1U << k;
    }
    return mask;
}

static bool pending_swiped(const wall_layout_t *l, uint32_t now_ms)
{
    for (int k = 0; k < l->pending.count; ++k) {
        const wall_layout_seam_t *s = &l->pending.seam[k];
        if (!certified(&l->decided, UINT32_MAX, s) &&
            wall_layout_swipe_proves(l, s->a, s->ea, s->b, s->eb, now_ms, WALL_LAYOUT_PROMPT_QUIET_MS)) return true;
    }
    return false;
}

static bool pending_fast_timed(const wall_layout_t *l, uint32_t now_ms)
{
    if (!wall_layout_whole_view(l, now_ms) || l->pending.count <= l->decided.count) return false;
    for (int k = 0; k < l->decided.count; ++k) {
        if (!certified(&l->pending, UINT32_MAX, &l->decided.seam[k])) return false;
    }
    int added = 0;
    for (int k = 0; k < l->pending.count; ++k) {
        const wall_layout_seam_t *s = &l->pending.seam[k];
        if (certified(&l->decided, UINT32_MAX, s)) continue;
        if (!(l->pending_confirmed & (1U << k))) return false;
        const wall_layout_screen_t *a = heard_screen(l, s->a), *b = heard_screen(l, s->b);
        if (!a || !b || (int32_t)(now_ms - a->heard_ms) > WALL_LAYOUT_STALE_MS ||
            (int32_t)(now_ms - b->heard_ms) > WALL_LAYOUT_STALE_MS ||
            wall_layout_edge_state(a, s->ea) == WALL_LAYOUT_EDGE_FREE ||
            wall_layout_edge_state(b, s->eb) == WALL_LAYOUT_EDGE_FREE ||
            !wall_layout_result_timing(l, s, now_ms, true)) return false;
        ++added;
    }
    return added > 0;
}

static bool take_pending(wall_layout_t *l, uint32_t now_ms, bool allow_fast_timed)
{
    wall_layout_expire_timers(l, now_ms);
    if (!l->have_pending || ((int32_t)(now_ms - l->pending_ms) < WALL_LAYOUT_DWELL_MS &&
                             !pending_swiped(l, now_ms) && !(allow_fast_timed && pending_fast_timed(l, now_ms)))) return false;
    if (!wall_layout_view_fresh(l, now_ms)) l->pending_confirmed &= carried_mask(l, &l->pending, false);
    l->decided = l->pending;
    l->decided_confirmed = confirm_with_live_proof(l, &l->pending, l->pending_confirmed, now_ms);
    l->decided_remote = l->have_pending = false;
    clear_confirmed_doubt(l);
    mark_provisional(l, &l->decided, l->decided_confirmed);
    wall_layout_yaw_sync(l, now_ms);
    return true;
}

bool wall_layout_result_apply(wall_layout_t *l, const wall_layout_result_t *r, uint32_t now_ms, bool current)
{
    wall_layout_expire_timers(l, now_ms);
    const bool fresh = wall_layout_view_fresh(l, now_ms);
    current = current && fresh;
    const int before_count = l->decided.count;
    const uint32_t before_confirmed = l->decided_confirmed, confirmed = current ? r->confirmed : 0;
    const bool keep_incumbent = keep_confirmed_incumbent(l, r, now_ms, current);
    const bool stale_drop = !keep_incumbent && stale_drops_incumbent(l, r, confirmed, now_ms, current);
    const bool hold_incumbent = keep_incumbent || stale_drop;
    const uint32_t carried = current && !r->why.truncated ? 0 : carried_mask(l, &r->full, fresh);
    l->decided_remote = false;
    l->ambiguous_count = r->ambiguous_count;
    memcpy(l->ambiguous, r->ambiguous, sizeof(l->ambiguous));
    l->prompt_id = r->prompt_id && prompt_ready(l, r, r->prompt_id, r->prompt_edge, now_ms) ? r->prompt_id : 0;
    l->prompt_edge = l->prompt_id ? r->prompt_edge : WALL_LAYOUT_NO_PROMPT;
    if (!keep_incumbent) {
        const uint32_t all = r->full.count >= MASK_BITS ? UINT32_MAX : ((1U << r->full.count) - 1U);
        for (int k = 0; k < l->decided.count; ++k) {
            const wall_layout_seam_t *s = &l->decided.seam[k];
            const bool keep_cert = certified(&r->full, confirmed, s) || (certified(&r->full, all, s) && seam_remembered(l, s)) ||
                                   certified(&r->full, carried, s) || (stale_drop && incumbent_seam_protected(l, s, now_ms));
            if (!keep_cert) l->decided_confirmed &= ~(1U << k);
        }
    }
    l->decided_confirmed = confirm_with_live_proof(l, &l->decided, l->decided_confirmed, now_ms);
    remove_departed(l, now_ms);
    result_bound(&l->decided, &l->decided_confirmed, l->prompt_id);
    bool changed = before_count != l->decided.count || before_confirmed != l->decided_confirmed;
    l->best = r->full;
    l->best_confirmed = confirmed | carried;
    for (int k = 0; fresh && k < l->best.count; ++k) {
        if (!(l->best_confirmed & (1U << k)) && seam_remembered(l, &l->best.seam[k])) l->best_confirmed |= 1U << k;
    }
    l->best_confirmed = confirm_with_live_proof(l, &l->best, l->best_confirmed, now_ms);
    result_bound(&l->best, &l->best_confirmed, l->prompt_id);
    if (hold_incumbent) {
        l->have_pending = false;
    } else if (r->why.near && (!wall_layout_same_set(&l->best, &l->decided) || l->best_confirmed != l->decided_confirmed)) {
        if (!l->have_pending || !wall_layout_same_set(&l->best, &l->pending)) { l->pending = l->best; l->pending_ms = now_ms; }
        l->have_pending = true;
        l->pending_confirmed = l->best_confirmed;
        changed |= take_pending(l, now_ms, current && !r->why.truncated && r->why.near == 1);
    } else {
        l->have_pending = false;
    }
    clear_confirmed_doubt(l);
    if (!hold_incumbent) mark_provisional(l, &l->best, l->best_confirmed);
    mark_provisional(l, &l->decided, l->decided_confirmed);
    if (current && !l->decided_remote) wall_layout_yaw_sync(l, now_ms);
    return changed;
}

int wall_layout_result_required(const wall_layout_t *l, uint64_t id[N], uint8_t mask[N])
{
    int count = 0;
    if (l->prompt_id && l->prompt_edge < 4) {
        id[count] = l->prompt_id;
        mask[count++] = (uint8_t)(WALL_LAYOUT_DECISION_PROMPT | (l->prompt_edge << 4));
    }
    for (int k = 0; k < l->decided.count; ++k) {
        const wall_layout_seam_t *s = &l->decided.seam[k];
        if (l->decided_remote) {
            if (!((wall_layout_ambiguous_edges(l, s->a) >> s->ea) & 1U) &&
                !((wall_layout_ambiguous_edges(l, s->b) >> s->eb) & 1U)) continue;
        } else if (l->decided_confirmed & (1U << k)) continue;
        const uint64_t endpoint[2] = { s->a, s->b };
        const uint8_t edge[2] = { s->ea, s->eb };
        for (int end = 0; end < 2; ++end) {
            int at = id_index(id, count, endpoint[end]);
            if (at == NONE) {
                if (count == N) return NONE;
                at = count++;
                id[at] = endpoint[end];
                mask[at] = 0;
            }
            mask[at] |= (uint8_t)(1U << edge[end]);
        }
    }
    return count;
}
