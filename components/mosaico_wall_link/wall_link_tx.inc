/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#define DECISION_BODY 3

static bool send_state(wall_link_handle_t link, const uint8_t *wire, size_t n, bool changed)
{
    return mosaico_network_send_raw(link->net, MOSAICO_PEER_MSG_GAME_EVENT, wire, n, changed ? 2 : 1) == ESP_OK;
}

static bool same_partners(const wall_layout_screen_t *a, const wall_layout_screen_t *b)
{
    if (a->remember_proven != b->remember_proven) return false;
    for (int e = 0; e < 4; ++e) {
        if (a->side[e] != b->side[e] || (a->side[e] && a->side_edge[e] != b->side_edge[e]) ||
            a->seam[e] != b->seam[e] || (a->seam[e] && a->seam_edge[e] != b->seam_edge[e]) ||
            a->remember[e] != b->remember[e] || (a->remember[e] && a->remember_edge[e] != b->remember_edge[e])) {
            return false;
        }
    }
    return true;
}

static bool k_changed(int16_t now, int16_t was)
{
    return (now == WALL_LAYOUT_K_UNKNOWN) != (was == WALL_LAYOUT_K_UNKNOWN) || abs(now - was) >= WALL_LAYOUT_K_CHANGE;
}

static bool ly_changed(int16_t now, int16_t was)
{
    return (now == WALL_LAYOUT_LY_NONE) != (was == WALL_LAYOUT_LY_NONE) || abs(now - was) >= WALL_LAYOUT_LY_CHANGE;
}

static double k_or_nan(int16_t k) { return k == WALL_LAYOUT_K_UNKNOWN ? (double)NAN : k / 1000.0; }

static void layout_send(wall_link_handle_t link, uint32_t now_ms)
{
    wall_layout_screen_t st;
    own_state(link, now_ms, &st);
    top_field_check(link, &st, now_ms);
    const wall_layout_screen_t *was = &link->state_queued;
    const bool top = st.top_disturbed != was->top_disturbed || st.top_needs_proof != was->top_needs_proof ||
                     k_changed(st.top_k, was->top_k) ||
                     wall_zero_check_joined(st.top_k) != wall_zero_check_joined(was->top_k);
    const bool rx = k_changed(st.rx_k, was->rx_k), lx = k_changed(st.lx_k, was->lx_k);
    const bool ly = st.bottom != was->bottom || ly_changed(st.bottom_ly, was->bottom_ly);
    if (was->id) {
        if (!top && !st.top_disturbed && !st.top_needs_proof) st.top_k = was->top_k;
        if (!rx) st.rx_k = was->rx_k;
        if (!lx) st.lx_k = was->lx_k;
        if (!ly) st.bottom_ly = was->bottom_ly;
    }
    const bool rssi_ch = was->id && wall_layout_rssi_stabilize(&st, was, WALL_LAYOUT_RSSI_HYST_DB);
    const bool yaw_ch = was->id && wall_layout_yaw_stabilize(&st, was, WALL_LAYOUT_YAW_HYST_DEG);
    link->sent = st;
    observe_screen(link, &st);
    const bool urgent = st.contacts != was->contacts || st.up != was->up || !same_partners(&st, was) ||
                        st.top_change_ms != was->top_change_ms || st.bottom_change_ms != was->bottom_change_ms ||
                        memcmp(st.onset_ms, was->onset_ms, sizeof(st.onset_ms)) != 0 ||
                        memcmp(st.swipe_out_ms, was->swipe_out_ms, sizeof(st.swipe_out_ms)) != 0 ||
                        memcmp(st.swipe_in_ms, was->swipe_in_ms, sizeof(st.swipe_in_ms)) != 0;
    const bool changed = !was->id || urgent || top || rx || lx || ly || rssi_ch || yaw_ch ||
                         st.mag_status != was->mag_status || st.still != was->still;
    if (!was->id && st.mag_status == WALL_LAYOUT_MAG_SETTLING && link->started_ms &&
        (int32_t)(now_ms - link->started_ms) < 250) return;
    if (!was->id || urgent || link->state_retry ||
        wall_layout_send_due(changed, st.still, now_ms, was->heard_ms, link->changed_ms)) {
        uint8_t wire[WALL_LAYOUT_WIRE_SIZE];
        const size_t n = wall_layout_encode(&st, now_ms, wire);
        if (!send_state(link, wire, n, changed)) { link->state_retry = true; return; }
        link->state_retry = false;
        if (changed) link->changed_ms = now_ms;
        if ((top && st.top_k != WALL_LAYOUT_K_UNKNOWN) ||
            (st.bottom != WALL_LAYOUT_BOTTOM_UNKNOWN && st.bottom != was->bottom)) {
            ESP_LOGI(TAG, "magnets: top k %.2f (was %.2f), bottom %s (was %s), x %.2f %.2f, up %s%s",
                     k_or_nan(st.top_k), k_or_nan(was->top_k),
                     st.bottom == WALL_LAYOUT_BOTTOM_F ? "flipped" : "relaxed",
                     was->bottom == WALL_LAYOUT_BOTTOM_F ? "flipped" : "relaxed",
                     k_or_nan(st.rx_k), k_or_nan(st.lx_k),
                     st.up <= 3 ? edge_name(st.up) : "flat", st.still ? "" : ", handled");
        }
        link->state_queued = st;
    }
}

static void decision_send(wall_link_handle_t link, uint32_t now_ms)
{
    uint8_t wire[WALL_LAYOUT_DECISION_MAX];
    const size_t n = wall_layout_encode_decision(&link->layout, link->decision_seq, wire, sizeof(wire));
    if (!n) { ESP_LOGW(TAG, "layout: decision exceeds frame size"); return; }
    const bool same = n == link->decision_len && !memcmp(&wire[DECISION_BODY], &link->decision[DECISION_BODY], n - DECISION_BODY);
    if (same && !link->decision_retry && now_ms - link->decision_sent_ms < WALL_LAYOUT_DECISION_EVERY_MS) return;
    link->decision_retry = !send_state(link, wire, n, !same);
    if (link->decision_retry) return;
    memcpy(link->decision, wire, n);
    link->decision_len = n;
    link->decision_seq++;
    link->decision_sent_ms = now_ms;
}
