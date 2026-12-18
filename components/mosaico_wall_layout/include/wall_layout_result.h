/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include "wall_layout_priv.h"
#include "wall_layout_evidence.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    wall_layout_set_t full;
    uint32_t confirmed;
    int ambiguous_count;
    wall_layout_ambiguous_t ambiguous[4 * WALL_LAYOUT_SCREENS];
    int nview;
    uint64_t view_id[WALL_LAYOUT_SCREENS];
    uint64_t prompt_id;
    uint8_t prompt_edge;
    wall_layout_why_t why;
} wall_layout_result_t;

void wall_layout_result_reset(wall_layout_work_t *w);
void wall_layout_result_keep(wall_layout_work_t *w, const wall_layout_pair_t *seams, int count, float score,
                             bool offered);
bool wall_layout_result_possible(const wall_layout_work_t *w, int i, int e, int partner);
bool wall_layout_result_ambiguous(const wall_layout_work_t *w, int i, int e);
void wall_layout_result_offer(wall_layout_work_t *w, const wall_layout_pair_t *offered, int n);
int wall_layout_result_turned(const wall_layout_work_t *w, const wall_layout_set_t *set);
int wall_layout_result_remembered(const wall_layout_work_t *w, const wall_layout_set_t *set);
void wall_layout_result_capture(wall_layout_result_t *out, const wall_layout_work_t *w);
void wall_layout_analyze(const wall_layout_t *l, uint32_t now_ms, wall_layout_result_t *out);
void wall_layout_analyze_bounded(const wall_layout_t *l, uint32_t now_ms, const wall_layout_evidence_t *evidence,
                                 int max_nodes, bool stoppable, wall_layout_result_t *out);
bool wall_layout_result_filter_unresolved(const wall_layout_t *l, const wall_layout_result_t *result,
                                          wall_layout_result_t *filtered, uint32_t now_ms);
bool wall_layout_result_apply(wall_layout_t *l, const wall_layout_result_t *result, uint32_t now_ms, bool current);
void wall_layout_result_invalidate(wall_layout_t *l, uint32_t now_ms);
void wall_layout_result_recontact(wall_layout_t *l, const wall_layout_screen_t *before,
                                  const wall_layout_screen_t *after);
int wall_layout_result_required(const wall_layout_t *l, uint64_t id[WALL_LAYOUT_SCREENS],
                                uint8_t mask[WALL_LAYOUT_SCREENS]);

#ifdef __cplusplus
}
#endif
