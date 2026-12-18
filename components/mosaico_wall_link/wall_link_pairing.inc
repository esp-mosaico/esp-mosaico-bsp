/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "wall_layout_swipe.h"

static const wall_layout_screen_t *observed(const wall_layout_t *layout, uint64_t id)
{
    for (int i = 0; i < layout->count; ++i) if (layout->screen[i].id == id) return &layout->screen[i];
    return NULL;
}

static void observe_screen(wall_link_handle_t link, const wall_layout_screen_t *st)
{
    wall_layout_t *l = &link->layout;
    const wall_layout_screen_t *s = observed(l, st->id);
    if (!s) {
        if (link->leading && !l->decided_confirmed && st->id != l->self) l->listen_ms = st->heard_ms ? st->heard_ms : 1;
        wall_layout_heard(l, st);
        link->decide_urgent = true;
        return;
    }
    const wall_layout_screen_t before = *s;
    wall_layout_heard(l, st);
    const bool restarted = wall_layout_screen_restarted(&before, s);
    if (s->still != before.still || s->mag_status != before.mag_status ||
        (s->top_k == WALL_LAYOUT_K_UNKNOWN) != (before.top_k == WALL_LAYOUT_K_UNKNOWN) ||
        (s->top_k != WALL_LAYOUT_K_UNKNOWN && abs((int)s->top_k - (int)before.top_k) >= WALL_LAYOUT_K_CHANGE)) {
        link->decide_urgent = true;
    }
    for (int e = 0; e < 4; ++e) {
        const uint8_t bit = (uint8_t)(1U << e);
        const uint32_t onset = wall_layout_edge_onset(s, e);
        const bool rise = onset && onset != wall_layout_edge_onset(&before, e);
        const bool changed_contact = rise ||
            (s->mag_status != WALL_LAYOUT_MAG_MISSING && before.mag_status != WALL_LAYOUT_MAG_MISSING &&
             (((s->contacts ^ before.contacts) & bit) ||
              (e == WALL_LAYOUT_EDGE_BOTTOM && s->bottom != WALL_LAYOUT_BOTTOM_UNKNOWN &&
               before.bottom != WALL_LAYOUT_BOTTOM_UNKNOWN && s->bottom != before.bottom)));
        if (restarted || changed_contact || before.up != s->up) {
            link->decide_urgent = true;
            if (rise && s->id == l->self) {
                ESP_LOGI(TAG, "seam magnetic: edge=%s onset_ms=%" PRIu32 " read_ms=%" PRIu32,
                         edge_name(e), onset, (uint32_t)(esp_timer_get_time() / 1000));
            }
        }
        if (before.swipe_in_ms[e] != s->swipe_in_ms[e] || before.swipe_out_ms[e] != s->swipe_out_ms[e] ||
            before.side[e] != s->side[e] || before.seam[e] != s->seam[e] ||
            before.side_edge[e] != s->side_edge[e] || before.seam_edge[e] != s->seam_edge[e]) link->decide_urgent = true;
    }
}

static bool receive_decision(wall_link_handle_t link, uint64_t source, const uint8_t *data, size_t len,
                             uint32_t received_ms, uint32_t now_ms)
{
    const bool changed = wall_layout_adopt_received(&link->layout, source, data, len, received_ms, now_ms);
    if (changed) link->decide_urgent = true;
    return changed;
}

static void publish_prompt(wall_link_handle_t link)
{
    __atomic_store_n(&link->prompt_edge, wall_layout_prompt_edge(&link->layout, link->local_id), __ATOMIC_RELAXED);
}

static void layout_apply(wall_link_handle_t link, uint32_t now_ms)
{
    const wall_layout_t *l = &link->layout;
    for (int e = 0; e < 4; ++e) {
        const uint8_t bit = (uint8_t)(1U << e);
        const mosaico_edge_t edge = (mosaico_edge_t)(MOSAICO_EDGE_TOP + e);
        uint64_t peer = 0;
        uint8_t peer_edge = 0;
        const bool decided = wall_layout_partner(l, link->local_id, e, &peer, &peer_edge);
        const wall_layout_seam_t seam = { .a = link->local_id, .b = peer, .ea = (uint8_t)e, .eb = peer_edge };
        const uint64_t actual = __atomic_load_n(&link->paired_endpoint[e], __ATOMIC_ACQUIRE);
        const bool want = decided && wall_layout_seam_admissible(l, &seam, now_ms);
        link->decided = want ? (uint8_t)(link->decided | bit) : (uint8_t)(link->decided & ~bit);
        if (!want) {
            if (link->want_peer[e]) { (void)mosaico_network_forget_neighbor(link->net, edge); link->want_peer[e] = 0; }
            continue;
        }
        const bool formed = actual == wall_link_endpoint(peer, peer_edge);
        const bool changed = link->want_peer[e] != peer || link->want_edge[e] != peer_edge;
        const bool again = !formed && (int32_t)(now_ms - link->want_ms[e]) >= EXPECT_AGAIN_MS;
        if ((changed || again) && actual && !formed) link->renew_mask |= bit;
        if (changed || again) {
            (void)mosaico_network_expect_neighbor(link->net, edge, peer, (mosaico_edge_t)(MOSAICO_EDGE_TOP + peer_edge));
            link->want_peer[e] = peer; link->want_edge[e] = peer_edge; link->want_ms[e] = now_ms;
        }
    }
    publish_prompt(link);
}
