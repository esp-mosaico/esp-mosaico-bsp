/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "wall_radio_state.h"
#include <string.h>

bool wall_radio_state_push(wall_radio_state_t *state, const wall_radio_state_message_t *message)
{
    if (!state || !message || !message->source || !message->boot || !message->len ||
        message->len > WALL_LAYOUT_DECISION_MAX) return false;
    const int kind = message->data[0] == WALL_LAYOUT_WIRE_MAGIC ? 0 :
                     message->data[0] == WALL_LAYOUT_DECISION_MAGIC ? 1 : -1;
    if (kind < 0) return false;
    wall_radio_state_source_t *slot = NULL;
    for (int i = 0; i < WALL_LAYOUT_SCREENS; ++i) {
        wall_radio_state_source_t *s = &state->sources[i];
        if (s->source == message->source) { slot = s; break; }
        if (!slot && (!s->source || message->rx_us - s->heard_us > (int64_t)WALL_LAYOUT_STALE_MS * 1000)) slot = s;
    }
    if (!slot) return false;
    if (slot->source != message->source || slot->boot != message->boot) {
        memset(slot, 0, sizeof(*slot));
        slot->source = message->source;
        slot->boot = message->boot;
    }
    if (slot->seen[kind] && (int32_t)(message->sequence - slot->stream[kind].sequence) <= 0) return false;
    slot->seen[kind] = slot->pending[kind] = true;
    if (message->rx_us > slot->heard_us) slot->heard_us = message->rx_us;
    slot->stream[kind] = *message;
    return true;
}

bool wall_radio_state_pop(wall_radio_state_t *state, wall_radio_state_message_t *message)
{
    for (int kind = 0; kind < 2; ++kind) {
        for (int i = 0; i < WALL_LAYOUT_SCREENS; ++i) {
            if (state->sources[i].pending[kind]) {
                state->sources[i].pending[kind] = false;
                *message = state->sources[i].stream[kind];
                return true;
            }
        }
    }
    return false;
}
