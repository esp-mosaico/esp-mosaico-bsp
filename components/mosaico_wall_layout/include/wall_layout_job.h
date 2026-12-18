/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include "wall_layout_evidence.h"
#include "wall_layout_result.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint64_t self, leader;
    int count;
    uint64_t id[WALL_LAYOUT_SCREENS];
    uint8_t up[WALL_LAYOUT_SCREENS], effective_up[WALL_LAYOUT_SCREENS];
} wall_layout_job_guard_t;

typedef struct {
    uint32_t epoch, request_epoch, request_id;
    bool guard_valid, searched_valid, have_candidate, candidate_current, have_displayed, displayed_current;
    bool provisional_dwell, quick, owe_full, candidate_quick, shown_quick;
    wall_layout_set_t before_quick;
    uint32_t before_quick_confirmed;
    wall_layout_job_guard_t guard;
    wall_layout_evidence_t submitted, searched;
    wall_layout_result_t candidate, displayed;
} wall_layout_job_t;

enum {
    WALL_LAYOUT_JOB_CHANGED = 1U,
    WALL_LAYOUT_JOB_SEARCH = 2U,
    WALL_LAYOUT_JOB_REJECTED = 4U,
    WALL_LAYOUT_JOB_STOP = 8U,
};

#define WALL_LAYOUT_HOLD_DECISION_MS WALL_LAYOUT_STALE_MS

unsigned wall_layout_job_step(wall_layout_job_t *job, wall_layout_t *l, uint32_t now_ms, bool idle);
uint32_t wall_layout_job_begin(wall_layout_job_t *job, const wall_layout_t *l, uint32_t now_ms);
void wall_layout_job_input(const wall_layout_job_t *job, wall_layout_t *copy);
int wall_layout_job_nodes(const wall_layout_job_t *job);
unsigned wall_layout_job_finish(wall_layout_job_t *job, wall_layout_t *l, uint32_t request_id,
                                const wall_layout_result_t *result, uint32_t now_ms);
void wall_layout_job_cancel(wall_layout_job_t *job);
void wall_layout_job_invalidate(wall_layout_job_t *job, wall_layout_t *l, uint32_t now_ms);
bool wall_layout_job_holds_decision(const wall_layout_t *l, uint32_t since_ms, bool awaiting, uint32_t now_ms);

#ifdef __cplusplus
}
#endif
