/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include "wall_layout.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define WALL_LAYOUT_EDGE_TOP 0
#define WALL_LAYOUT_EDGE_RIGHT 1
#define WALL_LAYOUT_EDGE_BOTTOM 2
#define WALL_LAYOUT_EDGE_LEFT 3
#define WALL_LAYOUT_NONE (-1)
#define WALL_LAYOUT_CELLS 8
#define WALL_LAYOUT_CELL_TOP_RIGHT 1
#define WALL_LAYOUT_CELL_RIGHT 2
#define WALL_LAYOUT_CELL_BOTTOM_LEFT 5
#define WALL_LAYOUT_CELL_LEFT 6
#define WALL_LAYOUT_CELL_TOP_LEFT 7
#define WALL_LAYOUT_TAKEN(cells, c) (((cells) >> (c)) & 1U)
#define WALL_LAYOUT_TRITS 6561
#define WALL_LAYOUT_TRITS_UNKNOWN (WALL_LAYOUT_TRITS - 1)
#define WALL_LAYOUT_PARTNER_NONE (4 * WALL_LAYOUT_SCREENS)
#define WALL_LAYOUT_PARTNERS (WALL_LAYOUT_PARTNER_NONE + 1)
#define WALL_LAYOUT_SCORE_TIE 1e-4f

typedef struct { int n, idx[WALL_LAYOUT_SCREENS]; bool recent[WALL_LAYOUT_SCREENS]; uint8_t up[WALL_LAYOUT_SCREENS]; } wall_layout_view_t;
typedef struct { int8_t a; uint8_t ea; int8_t b; uint8_t eb; } wall_layout_pair_t;
typedef struct { uint8_t count, doubt[WALL_LAYOUT_SCREENS]; wall_layout_pair_t seam[2 * WALL_LAYOUT_SCREENS]; } wall_layout_strokes_t;

typedef struct {
    int8_t partner[WALL_LAYOUT_SCREENS][4], group[WALL_LAYOUT_SCREENS], x[WALL_LAYOUT_SCREENS], y[WALL_LAYOUT_SCREENS];
    uint8_t partner_edge[WALL_LAYOUT_SCREENS][4], rot[WALL_LAYOUT_SCREENS];
} wall_layout_grid_t;

typedef struct {
    const wall_layout_t *l;
    uint32_t now_ms;
    wall_layout_view_t v;
    wall_layout_strokes_t strokes;
    wall_layout_pair_t current[2 * WALL_LAYOUT_SCREENS], decided[2 * WALL_LAYOUT_SCREENS], remembered[2 * WALL_LAYOUT_SCREENS];
    int ncurrent, ndecided, nremembered, evaluated, nodes, near_n;
    wall_layout_grid_t g;
    const float *bound[WALL_LAYOUT_SCREENS];
    float pair[WALL_LAYOUT_SCREENS][4][WALL_LAYOUT_SCREENS][4], pair_max[WALL_LAYOUT_SCREENS][4];
    float margin, best, second;
    bool truncated;
    float (*partner_best)[4][WALL_LAYOUT_PARTNERS];
    float near_score[WALL_LAYOUT_NEAR];
    int near_count[WALL_LAYOUT_NEAR], near_rank[WALL_LAYOUT_NEAR];
    wall_layout_pair_t near_seams[WALL_LAYOUT_NEAR][2 * WALL_LAYOUT_SCREENS];
} wall_layout_work_t;

static inline bool wall_layout_screen_restarted(const wall_layout_screen_t *before, const wall_layout_screen_t *after)
{ return before->id == after->id && before->observation_boot && after->observation_boot && before->observation_boot != after->observation_boot; }

static inline bool wall_layout_pair_remembered(const wall_layout_screen_t *a, int ea, const wall_layout_screen_t *b, int eb)
{ return a->remember[ea] == b->id && a->remember_edge[ea] == eb && b->remember[eb] == a->id && b->remember_edge[eb] == ea; }

static inline bool wall_layout_pair_proven(const wall_layout_screen_t *a, int ea, const wall_layout_screen_t *b, int eb)
{ return wall_layout_pair_remembered(a, ea, b, eb) && ((a->remember_proven >> ea) & 1U) && ((b->remember_proven >> eb) & 1U); }

static inline bool wall_layout_flat_same_side(const wall_layout_work_t *w, int i, int ei, int j, int ej)
{ return (ei & 1) && ei == ej && w->v.up[i] == WALL_LAYOUT_UP_FLAT && w->v.up[j] == WALL_LAYOUT_UP_FLAT; }

const wall_layout_screen_t *wall_layout_scr(const wall_layout_work_t *w, int i);

static inline bool wall_layout_pair_remembered_active(const wall_layout_work_t *w, int i, int ei, int j, int ej)
{
    const wall_layout_screen_t *a = wall_layout_scr(w, i), *b = wall_layout_scr(w, j);
    return wall_layout_pair_remembered(a, ei, b, ej) && !(w->l && wall_layout_flat_same_side(w, i, ei, j, ej) && !wall_layout_pair_proven(a, ei, b, ej));
}

static inline uint32_t wall_layout_edge_onset(const wall_layout_screen_t *s, int e)
{ return e == WALL_LAYOUT_EDGE_TOP ? s->top_change_ms : e == WALL_LAYOUT_EDGE_BOTTOM ? s->bottom_change_ms : e == WALL_LAYOUT_EDGE_RIGHT ? s->onset_ms[0] : e == WALL_LAYOUT_EDGE_LEFT ? s->onset_ms[1] : 0; }

uint64_t wall_layout_resolve(const wall_layout_t *l, uint16_t tag, bool *shared);
bool wall_layout_flat_up(uint8_t up);
int wall_layout_dir_of(int e, int rot);
bool wall_layout_same_pair(const wall_layout_pair_t *a, const wall_layout_pair_t *b);
bool wall_layout_place(const wall_layout_work_t *w, const wall_layout_pair_t *seams, int count, wall_layout_grid_t *g);
int wall_layout_placement_seams(const wall_layout_work_t *w, const wall_layout_grid_t *g, wall_layout_pair_t *seams, int count);
float wall_layout_score(const wall_layout_work_t *w, const wall_layout_pair_t *seams, int count, wall_layout_grid_t *g);
uint8_t wall_layout_cell_mask(const wall_layout_grid_t *g, int n, int i);
void wall_layout_gather(wall_layout_work_t *w, const wall_layout_t *l, uint32_t now_ms);
void wall_layout_to_set(const wall_layout_work_t *w, const wall_layout_pair_t *pairs, int n, wall_layout_set_t *out);
bool wall_layout_view_fresh(const wall_layout_t *l, uint32_t now_ms);
bool wall_layout_listen_elapsed(const wall_layout_t *l, uint32_t now_ms);
void wall_layout_expire_timers(wall_layout_t *l, uint32_t now_ms);
bool wall_layout_timing_proves(const wall_layout_t *l, uint32_t now_ms, uint64_t a, int ea, uint64_t b, int eb, uint32_t max_age_ms);
bool wall_layout_result_timing(const wall_layout_t *l, const wall_layout_seam_t *s, uint32_t now_ms, bool complete);
bool wall_layout_recovery_cells(const wall_layout_t *l, uint32_t now_ms, uint64_t cell[8], int8_t turn[8]);
int wall_layout_partner_in(const wall_layout_pair_t *seams, int count, int i, int e, int *pe);
enum { WALL_LAYOUT_EDGE_FREE, WALL_LAYOUT_EDGE_FEELS, WALL_LAYOUT_EDGE_UNKNOWN };
int wall_layout_edge_state(const wall_layout_screen_t *screen, int edge);
bool wall_layout_prompt_contact(const wall_layout_screen_t *screen, int edge);
int wall_layout_prompt_rank(const wall_layout_screen_t *screen, int edge);
void wall_layout_prompt_suggestion(const wall_layout_work_t *w, uint64_t *id, uint8_t *edge);
float wall_layout_domain_ll(const wall_layout_work_t *w, int i, uint8_t cells);
float wall_layout_pair_bonus(const wall_layout_work_t *w, int i, int ei, int j, int ej);
void wall_layout_age_strokes(wall_layout_t *l, int slot, const wall_layout_screen_t *next);
void wall_layout_collect_strokes(wall_layout_work_t *w);
float wall_layout_stroke_score(const wall_layout_work_t *w, const wall_layout_pair_t *p);
bool wall_layout_swipe_contact(const wall_layout_screen_t *s, int edge);
bool wall_layout_swipe_pair_contact(const wall_layout_screen_t *a, int ea, const wall_layout_screen_t *b, int eb);
void wall_layout_prepare_pairs(wall_layout_work_t *w);
void wall_layout_prepare_bounds(wall_layout_work_t *w);
void wall_layout_prepare(wall_layout_work_t *w);
void wall_layout_search_bounded(wall_layout_work_t *w, int max_nodes, bool stoppable);
size_t wall_layout_search_scratch_size(void);
size_t wall_layout_table_scratch_size(void);

/* Shared helpers used across wall_layout.c, wall_layout_view.c, and dynamic scratch management. */
void wall_layout_gather_ex(wall_layout_work_t *w, const wall_layout_t *l, uint32_t now_ms, bool include_unheard);
int wall_layout_view_index(const wall_layout_work_t *w, uint64_t id);
const wall_layout_screen_t *wall_layout_heard_screen(const wall_layout_t *l, uint64_t id);
uint32_t wall_layout_contact_ms(const wall_layout_screen_t *s, int e);
float wall_layout_onset_bonus(const wall_layout_screen_t *a, int ea, const wall_layout_screen_t *b, int eb);
int wall_layout_grid_beyond(const wall_layout_grid_t *g, int n, int i, int e1, int e2);
void wall_layout_predict_top(uint8_t cells, float *mean, float *var);

wall_layout_scratch_t *wall_layout_scratch_alloc(void);
void wall_layout_scratch_free(wall_layout_scratch_t *scratch);
/* Evidence snapshot & freshness checks (wall_layout_evidence.c). */
#define WALL_LAYOUT_PAIR_VALUES (WALL_LAYOUT_SCREENS * (WALL_LAYOUT_SCREENS - 1) * 8)

typedef struct {
    uint64_t id;
    uint32_t observation_boot, memory_digest, onset_ms[4], swipe_ms[2][4];
    int16_t top_k, rx_k, lx_k, bottom_ly;
    uint8_t up, effective_up, bottom, contacts, mag_status, observed_memory;
    bool still, top_disturbed, top_needs_proof;
    int8_t prompt_rank[4];
} wall_layout_evidence_screen_t;

typedef struct {
    uint64_t self, leader;
    int count;
    wall_layout_strokes_t strokes;
    wall_layout_evidence_screen_t screen[WALL_LAYOUT_SCREENS];
    float pair[WALL_LAYOUT_PAIR_VALUES], margin;
    uint32_t deadline_ms;
    bool quiet, recent_proof_event, have_deadline;
} wall_layout_evidence_t;

void wall_layout_evidence_read(const wall_layout_t *l, uint32_t now_ms, wall_layout_work_t *scratch, wall_layout_evidence_t *out);
bool wall_layout_whole_view(const wall_layout_t *l, uint32_t now_ms);
bool wall_layout_evidence_hard_same(const wall_layout_evidence_t *a, const wall_layout_evidence_t *b);
bool wall_layout_evidence_same(const wall_layout_evidence_t *a, const wall_layout_evidence_t *b);
void wall_layout_evidence_prepare(wall_layout_work_t *w, const wall_layout_evidence_t *e);
bool wall_layout_evidence_favors(const wall_layout_evidence_t *before, const wall_layout_evidence_t *after, const wall_layout_set_t *full);
float wall_layout_evidence_score(wall_layout_work_t *scratch, const wall_layout_set_t *set);

/* Solver result capture & hysteresis application (wall_layout_result.c). */
typedef struct {
    wall_layout_set_t full;
    uint32_t confirmed;
    int ambiguous_count, nview;
    wall_layout_ambiguous_t ambiguous[4 * WALL_LAYOUT_SCREENS];
    uint64_t view_id[WALL_LAYOUT_SCREENS], prompt_id;
    uint8_t prompt_edge;
    wall_layout_why_t why;
} wall_layout_result_t;

/* The sampler and worker use distinct work buffers in the same engine. */
struct wall_layout_scratch {
    wall_layout_work_t search_work, view_work;
    wall_layout_evidence_t live_ev;
    wall_layout_result_t rechecked, sync_result;
    float partner_best[WALL_LAYOUT_SCREENS][4][WALL_LAYOUT_PARTNERS];
    void *bound_tables, *search_buf;
    bool stop_search;
};

void wall_layout_result_reset(wall_layout_work_t *w);
void wall_layout_result_keep(wall_layout_work_t *w, const wall_layout_pair_t *seams, int count, float score, bool offered);
bool wall_layout_result_possible(const wall_layout_work_t *w, int i, int e, int partner);
bool wall_layout_result_ambiguous(const wall_layout_work_t *w, int i, int e);
void wall_layout_result_offer(wall_layout_work_t *w, const wall_layout_pair_t *offered, int n);
int wall_layout_result_turned(const wall_layout_work_t *w, const wall_layout_set_t *set);
int wall_layout_result_remembered(const wall_layout_work_t *w, const wall_layout_set_t *set);
void wall_layout_result_capture(wall_layout_result_t *out, const wall_layout_work_t *w);
void wall_layout_analyze(const wall_layout_t *l, uint32_t now_ms, wall_layout_result_t *out);
void wall_layout_analyze_bounded(const wall_layout_t *l, uint32_t now_ms, const wall_layout_evidence_t *evidence, int max_nodes, bool stoppable, wall_layout_result_t *out);
bool wall_layout_result_filter_unresolved(const wall_layout_t *l, const wall_layout_result_t *result, wall_layout_result_t *filtered, uint32_t now_ms);
bool wall_layout_result_apply(wall_layout_t *l, const wall_layout_result_t *result, uint32_t now_ms, bool current);
void wall_layout_result_invalidate(wall_layout_t *l, uint32_t now_ms);
void wall_layout_result_recontact(wall_layout_t *l, const wall_layout_screen_t *before, const wall_layout_screen_t *after);

/* Async leader job state machine (wall_layout_job.c). */
typedef struct {
    uint64_t self, leader, id[WALL_LAYOUT_SCREENS];
    int count;
    uint8_t up[WALL_LAYOUT_SCREENS], effective_up[WALL_LAYOUT_SCREENS];
} wall_layout_job_guard_t;

typedef struct {
    uint32_t epoch, request_epoch, request_id, before_quick_confirmed;
    bool guard_valid, searched_valid, have_candidate, candidate_current, have_displayed, displayed_current;
    bool provisional_dwell, quick, owe_full, candidate_quick, shown_quick;
    wall_layout_set_t before_quick;
    wall_layout_job_guard_t guard;
    wall_layout_evidence_t submitted, searched;
    wall_layout_result_t candidate, displayed;
} wall_layout_job_t;

enum { WALL_LAYOUT_JOB_CHANGED = 1U, WALL_LAYOUT_JOB_SEARCH = 2U, WALL_LAYOUT_JOB_REJECTED = 4U, WALL_LAYOUT_JOB_STOP = 8U };
#define WALL_LAYOUT_HOLD_DECISION_MS WALL_LAYOUT_STALE_MS

unsigned wall_layout_job_step(wall_layout_job_t *job, wall_layout_t *l, uint32_t now_ms, bool idle);
uint32_t wall_layout_job_begin(wall_layout_job_t *job, const wall_layout_t *l, uint32_t now_ms);
void wall_layout_job_input(const wall_layout_job_t *job, wall_layout_t *copy);
int wall_layout_job_nodes(const wall_layout_job_t *job);
unsigned wall_layout_job_finish(wall_layout_job_t *job, wall_layout_t *l, uint32_t request_id, const wall_layout_result_t *result, uint32_t now_ms);
void wall_layout_job_cancel(wall_layout_job_t *job);
void wall_layout_job_invalidate(wall_layout_job_t *job, wall_layout_t *l, uint32_t now_ms);
bool wall_layout_job_holds_decision(const wall_layout_t *l, uint32_t since_ms, bool awaiting, uint32_t now_ms);

/* RSSI proximity model (wall_layout_rssi.c). */
#define WALL_LAYOUT_RSSI_NEAR_DBM (-16)
#define WALL_LAYOUT_RSSI_FREE_DB 7.5f
#define WALL_LAYOUT_RSSI_REL_SLOPE 0.30f
#define WALL_LAYOUT_RSSI_REL_MAX 3.5f
#define WALL_LAYOUT_RSSI_FAR_DBM (-30)
#define WALL_LAYOUT_RSSI_FAR_SLOPE 11.5f
#define WALL_LAYOUT_RSSI_CAP 11.5f
#define WALL_LAYOUT_RSSI_TOP_FREE_DB 3.5f
#define WALL_LAYOUT_RSSI_TOP_SLOPE 0.50f
#define WALL_LAYOUT_RSSI_TOP_MAX 2.5f
#define WALL_LAYOUT_RSSI_TOP_TOUCH_DBM (-10)
#define WALL_LAYOUT_RSSI_TOP_TOUCH_GAP_DB 8
#define WALL_LAYOUT_RSSI_TOP_TOUCH_BONUS 2.5f
#define WALL_LAYOUT_RSSI_HYST_DB 3

float wall_layout_rssi_penalty(const wall_layout_work_t *w, int i, int j);
float wall_layout_rssi_top_penalty(const wall_layout_work_t *w, int i, int j);
float wall_layout_rssi_top_touch_bonus(const wall_layout_work_t *w, int i, int j);
float wall_layout_rssi_edge_penalty(const wall_layout_work_t *w, int i, int ei, int j, int ej);
bool wall_layout_rssi_observed(const wall_layout_screen_t *a, const wall_layout_screen_t *b);
bool wall_layout_rssi_near_seam(const wall_layout_screen_t *a, int ea, const wall_layout_screen_t *b, int eb);
void wall_layout_rssi_encode(const wall_layout_screen_t *s, uint8_t *out);
void wall_layout_rssi_decode(const wall_layout_t *l, const uint8_t *data, wall_layout_screen_t *out);
bool wall_layout_rssi_stabilize(wall_layout_screen_t *now, const wall_layout_screen_t *was, int hyst_db);

/* Swipe & yaw consistency helpers (wall_layout_swipe.c, wall_layout_yaw.c). */
typedef struct { const wall_layout_t *layout; const int *indices; const uint8_t *up; int count; } wall_layout_swipe_view_t;
float wall_layout_swipe_bonus(const wall_layout_swipe_view_t *view, const wall_layout_screen_t *a, int ea, const wall_layout_screen_t *b, int eb);
bool wall_layout_swipe_proves(const wall_layout_t *layout, uint64_t a, int ea, uint64_t b, int eb, uint32_t now_ms, uint32_t keep_ms);
int wall_layout_yaw_diff(int a, int b);
void wall_layout_yaw_encode(const wall_layout_screen_t *s, uint8_t *out);
void wall_layout_yaw_decode(const uint8_t *data, wall_layout_screen_t *out);
bool wall_layout_yaw_stabilize(wall_layout_screen_t *now, const wall_layout_screen_t *was, int hyst_deg);
void wall_layout_yaw_forget(wall_layout_t *l, uint64_t id);
void wall_layout_yaw_clear(wall_layout_t *l);
void wall_layout_yaw_heard(wall_layout_t *l, const wall_layout_screen_t *before, const wall_layout_screen_t *after);
void wall_layout_yaw_sync(wall_layout_t *l, uint32_t now_ms);
void wall_layout_yaw_purge_swiped(wall_layout_t *l, uint32_t now_ms);
float wall_layout_yaw_penalty(const wall_layout_work_t *w, int i, int ei, int j, int ej);
bool wall_layout_yaw_proves(const wall_layout_t *l, uint64_t a, int ea, uint64_t b, int eb);
bool wall_layout_seam_anchored(const wall_layout_t *l, uint64_t a, int ea, uint64_t b, int eb);
bool wall_layout_seam_can_remember(const wall_layout_t *l, uint64_t a, int ea, uint64_t b, int eb, uint32_t now_ms);
void wall_layout_tilt_unify(const wall_layout_t *l, const int *idx, int n, uint8_t *up_out);
void wall_layout_effective_ups(const wall_layout_t *l, uint32_t now_ms, uint8_t up_out[WALL_LAYOUT_SCREENS]);

#ifdef __cplusplus
}
#endif
