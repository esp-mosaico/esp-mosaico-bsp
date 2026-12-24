/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "wall_side.h"
#include <string.h>

#define MASK_RIGHT (1U << 1)
#define MASK_LEFT (1U << 3)

void wall_side_init(wall_side_t *s) { memset(s, 0, sizeof(*s)); }

void wall_side_set_committed(wall_side_t *s, uint8_t edge_mask)
{
    if (s) s->committed = (uint8_t)(edge_mask & (MASK_RIGHT | MASK_LEFT));
}

static bool saturated(int16_t x) { return x <= -WALL_SIDE_XY_EDGE || x >= WALL_SIDE_XY_EDGE; }

uint8_t wall_side_process(wall_side_t *s, int16_t right_x, int16_t left_x, uint32_t now_ms)
{
    const int16_t x[2] = { right_x, left_x };
    const uint8_t bit[2] = { MASK_RIGHT, MASK_LEFT };
    const uint32_t gap = now_ms - s->last_sample_ms;
    if (s->have_sample && (gap > UINT32_C(0x7fffffff) || gap > WALL_SIDE_MAX_SAMPLE_GAP_MS)) {
        for (int i = 0; i < 2; ++i) {
            s->over[i] = saturated(x[i]);
            s->since_ms[i] = now_ms;
            s->onset_ms[i] = 0;
        }
        s->recontact = 0;
        s->recovering = MASK_RIGHT | MASK_LEFT;
    }
    s->have_sample = true;
    s->last_sample_ms = now_ms;
    uint8_t mask = 0;
    for (int i = 0; i < 2; ++i) {
        const bool over = saturated(x[i]);
        if (over != s->over[i]) { s->over[i] = over; s->since_ms[i] = now_ms; }
        const uint32_t lasted = now_ms - s->since_ms[i];
        const uint32_t off_ms = (s->committed & bit[i]) ? WALL_SIDE_OFF_COMMITTED_MS : WALL_SIDE_OFF_MS;
        if (over && (!s->held[i] || (s->recontact & bit[i])) && lasted >= WALL_SIDE_ON_MS) {
            s->held[i] = true;
            s->onset_ms[i] = (s->recovering & bit[i]) ? 0 : (s->since_ms[i] ? s->since_ms[i] : 1U);
            s->recontact &= (uint8_t)~bit[i];
        } else if (!over && s->held[i] && lasted >= WALL_SIDE_OFF_MS) {
            if (lasted >= off_ms) { s->held[i] = false; s->onset_ms[i] = 0; s->recontact &= (uint8_t)~bit[i]; }
            else s->recontact |= bit[i];
        }
        if (s->held[i] && s->onset_ms[i] && now_ms - s->onset_ms[i] >= WALL_SIDE_ONSET_MAX_AGE_MS) s->onset_ms[i] = 0;
        if (over == s->held[i]) s->recovering &= (uint8_t)~bit[i];
        if (s->held[i]) mask |= bit[i];
    }
    return mask;
}

uint32_t wall_side_onset_ms(const wall_side_t *s, uint8_t edge_mask)
{
    const int i = edge_mask == MASK_RIGHT ? 0 : edge_mask == MASK_LEFT ? 1 : -1;
    return i >= 0 && s->held[i] ? s->onset_ms[i] : 0;
}
