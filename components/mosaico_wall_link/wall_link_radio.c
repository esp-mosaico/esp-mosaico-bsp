/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "wall_link_priv.h"

#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"

#define DECISION_BODY_OFFSET 3

void wall_link_rssi_record(mosaico_wall_link_handle_t link, uint64_t peer, int8_t rssi, uint32_t now_ms)
{
    if (!link || !peer || peer == link->local_id || rssi == MOSAICO_WALL_RSSI_NONE || rssi >= 0) return;
    portENTER_CRITICAL(&link->rssi_lock);
    int slot = -1, oldest = -1;
    for (int i = 0; i < WALL_LINK_RSSI_SLOTS; ++i) {
        if (link->rssi[i].peer == peer) { slot = i; break; }
        if (!link->rssi[i].peer && slot < 0) slot = i;
        else if (oldest < 0 || (int32_t)(link->rssi[i].heard_ms - link->rssi[oldest].heard_ms) < 0) oldest = i;
    }
    if (slot < 0) slot = oldest;
    if (slot >= 0) {
        wall_link_rssi_slot_t *r = &link->rssi[slot];
        if (r->peer != peer || (int32_t)(now_ms - r->heard_ms) > (int32_t)WALL_LINK_RSSI_STALE_MS) {
            memset(r, 0, sizeof(*r));
            r->peer = peer;
        }
        r->samples[r->next] = rssi;
        r->next = (uint8_t)((r->next + 1) % WALL_LINK_RSSI_WIN);
        if (r->count < WALL_LINK_RSSI_WIN) r->count++;
        r->heard_ms = now_ms ? now_ms : 1;
    }
    portEXIT_CRITICAL(&link->rssi_lock);
}

static int8_t rssi_median(const int8_t *samples, int n)
{
    int8_t sorted[WALL_LINK_RSSI_WIN];
    for (int i = 0; i < n; ++i) {
        int8_t v = samples[i];
        int k = i;
        while (k > 0 && sorted[k - 1] > v) { sorted[k] = sorted[k - 1]; k--; }
        sorted[k] = v;
    }
    return sorted[n / 2];
}

void wall_link_rssi_fill(mosaico_wall_link_handle_t link, uint32_t now_ms, mosaico_wall_local_input_t *in)
{
    wall_link_rssi_slot_t copy[WALL_LINK_RSSI_SLOTS];
    portENTER_CRITICAL(&link->rssi_lock);
    memcpy(copy, link->rssi, sizeof(copy));
    portEXIT_CRITICAL(&link->rssi_lock);

    in->rssi_count = 0;
    for (int i = 0; i < WALL_LINK_RSSI_SLOTS; ++i) {
        const wall_link_rssi_slot_t *r = &copy[i];
        if (!r->peer || !r->count || (int32_t)(now_ms - r->heard_ms) > (int32_t)WALL_LINK_RSSI_STALE_MS ||
            !mosaico_wall_engine_peer_present(link->engine, r->peer, now_ms)) continue;
        const int8_t med = rssi_median(r->samples, r->count);
        int pos = in->rssi_count;
        if (pos == MOSAICO_WALL_RSSI_MAX) { if (med <= in->rssi_dbm[pos - 1]) continue; pos--; }
        else in->rssi_count++;
        while (pos > 0 && (in->rssi_dbm[pos - 1] < med ||
                           (in->rssi_dbm[pos - 1] == med && in->rssi_peer[pos - 1] > r->peer))) {
            in->rssi_peer[pos] = in->rssi_peer[pos - 1];
            in->rssi_dbm[pos] = in->rssi_dbm[pos - 1];
            pos--;
        }
        in->rssi_peer[pos] = r->peer;
        in->rssi_dbm[pos] = med;
    }
}

void wall_link_raw_message_cb(const mosaico_peer_message_t *message, int8_t rssi, void *ctx)
{
    mosaico_wall_link_handle_t link = (mosaico_wall_link_handle_t)ctx;
    if (!link || !message || message->type != MOSAICO_PEER_MSG_GAME_EVENT ||
        (message->target_id && message->target_id != link->local_id) ||
        message->payload_len < 1 || message->payload_len > MOSAICO_WALL_WIRE_MAX) return;
    const uint8_t magic = message->payload[0];
    if (magic != MOSAICO_WALL_WIRE_MAGIC && magic != MOSAICO_WALL_DECISION_MAGIC) return;
    wall_radio_state_message_t m = {
        .source = message->source_id, .boot = message->source_boot_id, .sequence = message->sequence,
        .rx_us = message->rx_us ? message->rx_us : esp_timer_get_time(), .len = message->payload_len,
    };
    memcpy(m.data, message->payload, m.len);
    portENTER_CRITICAL(&link->states_lock);
    const bool admitted = wall_radio_state_push(link->radio_states, &m);
    portEXIT_CRITICAL(&link->states_lock);
    if (admitted) {
        wall_link_rssi_record(link, message->source_id, rssi, (uint32_t)(esp_timer_get_time() / 1000));
        xSemaphoreGive(link->sample_wake);
    }
}

void wall_link_radio_receive(mosaico_wall_link_handle_t link, uint32_t now_ms)
{
    /* Limit each pass so a continuous radio stream cannot starve sampling. */
    for (int i = 0; i < 2 * MOSAICO_WALL_MAX_SCREENS; ++i) {
        wall_radio_state_message_t r;
        portENTER_CRITICAL(&link->states_lock);
        const bool avail = wall_radio_state_pop(link->radio_states, &r);
        portEXIT_CRITICAL(&link->states_lock);
        if (!avail) break;
        const uint32_t rx_ms = (uint32_t)(r.rx_us / 1000);
        const uint32_t built_ms = (int32_t)(now_ms - rx_ms) > 0 ? rx_ms : now_ms;
        if (now_ms - built_ms > MOSAICO_WALL_STALE_MS) continue;
        if (r.data[0] == MOSAICO_WALL_WIRE_MAGIC) {
            bool urgent = false;
            if (mosaico_wall_engine_observe_wire(link->engine, r.source, r.boot, r.data, r.len,
                                                 built_ms, now_ms, &urgent) && urgent) {
                link->decide_urgent = true;
            }
            continue;
        }
        const bool changed = link->leading
                                 ? wall_link_lead_seed(link, r.source, r.data, r.len, now_ms)
                                 : mosaico_wall_engine_adopt_decision(link->engine, r.source, r.data, r.len, built_ms, now_ms);
        if (!link->leading && changed) link->decide_urgent = true;
        if (changed) wall_link_log_layout(link, NULL, 0);
    }
}

bool wall_link_radio_send_state(mosaico_wall_link_handle_t link, const uint8_t *wire, size_t len, bool changed)
{
    return mosaico_network_send_raw(link->net, wire, len, changed ? 2 : 1) == ESP_OK;
}

void wall_link_radio_send_decision(mosaico_wall_link_handle_t link, uint32_t now_ms)
{
    uint8_t wire[MOSAICO_WALL_WIRE_MAX];
    const size_t n = mosaico_wall_engine_encode_decision(link->engine, link->decision_seq, wire, sizeof(wire));
    if (!n) { ESP_LOGW(WALL_LINK_TAG, "layout: decision exceeds frame size"); return; }
    const bool same = n == link->decision_len &&
                      memcmp(&wire[DECISION_BODY_OFFSET], &link->decision[DECISION_BODY_OFFSET], n - DECISION_BODY_OFFSET) == 0;
    if (same && !link->decision_retry && (uint32_t)(now_ms - link->decision_sent_ms) < MOSAICO_WALL_DECISION_EVERY_MS) return;
    link->decision_retry = !wall_link_radio_send_state(link, wire, n, !same);
    if (link->decision_retry) return;
    memcpy(link->decision, wire, n);
    link->decision_len = n;
    link->decision_seq++;
    link->decision_sent_ms = now_ms;
}
