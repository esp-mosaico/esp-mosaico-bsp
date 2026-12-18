/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include "wall_layout_priv.h"

#ifdef __cplusplus
extern "C" {
#endif

#define WALL_LAYOUT_PAIR_VALUES (WALL_LAYOUT_SCREENS * (WALL_LAYOUT_SCREENS - 1) * 8)

typedef struct {
    uint64_t id;
    uint32_t observation_boot;
    int16_t top_k, rx_k, lx_k, bottom_ly;
    uint8_t up, effective_up, bottom, contacts, mag_status, observed_memory;
    bool still, top_disturbed, top_needs_proof;
    uint32_t memory_digest;
    int8_t prompt_rank[4];
} wall_layout_evidence_screen_t;

typedef struct {
    uint64_t self, leader;
    int count;
    wall_layout_evidence_screen_t screen[WALL_LAYOUT_SCREENS];
    float pair[WALL_LAYOUT_PAIR_VALUES];
    float margin;
    bool prefer_upright_flat, quiet, recent_proof_event;
} wall_layout_evidence_t;

void wall_layout_evidence_read(const wall_layout_t *l, uint32_t now_ms, wall_layout_work_t *scratch,
                               wall_layout_evidence_t *out);
bool wall_layout_whole_view(const wall_layout_t *l, uint32_t now_ms);
bool wall_layout_evidence_hard_same(const wall_layout_evidence_t *a, const wall_layout_evidence_t *b);
bool wall_layout_evidence_same(const wall_layout_evidence_t *a, const wall_layout_evidence_t *b);
void wall_layout_evidence_prepare(wall_layout_work_t *w, const wall_layout_evidence_t *e);
bool wall_layout_evidence_favors(const wall_layout_evidence_t *before, const wall_layout_evidence_t *after,
                                 const wall_layout_set_t *full);
float wall_layout_evidence_score(wall_layout_work_t *scratch, const wall_layout_set_t *set);

#ifdef __cplusplus
}
#endif
