/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#define RSSI_SLOTS WALL_LAYOUT_SCREENS
#define RSSI_WIN 5
#define RSSI_STALE_MS (2 * WALL_LAYOUT_STALE_MS)

typedef struct {
    uint64_t peer;
    uint32_t heard_ms;
    uint8_t count, next;
    int8_t samples[RSSI_WIN];
} rssi_slot_t;

static rssi_slot_t s_rssi[RSSI_SLOTS];
static portMUX_TYPE s_rssi_lock = portMUX_INITIALIZER_UNLOCKED;

static void rssi_reset(void)
{
    portENTER_CRITICAL(&s_rssi_lock);
    memset(s_rssi, 0, sizeof(s_rssi));
    portEXIT_CRITICAL(&s_rssi_lock);
}

static void rssi_record(uint64_t local_id, uint64_t peer, int8_t rssi, uint32_t now_ms)
{
    if (!peer || peer == local_id || rssi == WALL_LAYOUT_RSSI_NONE || rssi >= 0) return;
    portENTER_CRITICAL(&s_rssi_lock);
    int slot = -1, oldest = -1;
    for (int i = 0; i < RSSI_SLOTS; ++i) {
        if (s_rssi[i].peer == peer) { slot = i; break; }
        if (!s_rssi[i].peer && slot < 0) slot = i;
        else if (oldest < 0 || (int32_t)(s_rssi[i].heard_ms - s_rssi[oldest].heard_ms) < 0) oldest = i;
    }
    if (slot < 0) slot = oldest;
    if (slot >= 0) {
        rssi_slot_t *r = &s_rssi[slot];
        if (r->peer != peer || (int32_t)(now_ms - r->heard_ms) > RSSI_STALE_MS) { memset(r, 0, sizeof(*r)); r->peer = peer; }
        r->samples[r->next] = rssi;
        r->next = (uint8_t)((r->next + 1) % RSSI_WIN);
        if (r->count < RSSI_WIN) r->count++;
        r->heard_ms = now_ms ? now_ms : 1;
    }
    portEXIT_CRITICAL(&s_rssi_lock);
}

static int8_t rssi_median(const int8_t *samples, int n)
{
    int8_t sorted[RSSI_WIN];
    for (int i = 0; i < n; ++i) {
        int8_t v = samples[i];
        int k = i;
        while (k > 0 && sorted[k - 1] > v) { sorted[k] = sorted[k - 1]; k--; }
        sorted[k] = v;
    }
    return sorted[n / 2];
}

static void rssi_fill(const struct wall_link *link, uint32_t now_ms, wall_layout_screen_t *out)
{
    rssi_slot_t copy[RSSI_SLOTS];
    portENTER_CRITICAL(&s_rssi_lock);
    memcpy(copy, s_rssi, sizeof(copy));
    portEXIT_CRITICAL(&s_rssi_lock);
    out->rssi_count = 0;
    for (int i = 0; i < RSSI_SLOTS; ++i) {
        const rssi_slot_t *r = &copy[i];
        if (!r->peer || !r->count || (int32_t)(now_ms - r->heard_ms) > RSSI_STALE_MS) continue;
        bool in_layout = false;
        for (int m = 0; m < link->layout.count && !in_layout; ++m) {
            in_layout = link->layout.screen[m].id == r->peer &&
                        wall_layout_present(&link->layout, &link->layout.screen[m], now_ms);
        }
        if (!in_layout) continue;
        const int8_t med = rssi_median(r->samples, r->count);
        int pos = out->rssi_count;
        if (pos == WALL_LAYOUT_RSSI_MAX) {
            if (med <= out->rssi_dbm[pos - 1]) continue;
            pos--;
        } else {
            out->rssi_count++;
        }
        while (pos > 0 && (out->rssi_dbm[pos - 1] < med ||
                           (out->rssi_dbm[pos - 1] == med && out->rssi_peer[pos - 1] > r->peer))) {
            out->rssi_peer[pos] = out->rssi_peer[pos - 1];
            out->rssi_dbm[pos] = out->rssi_dbm[pos - 1];
            pos--;
        }
        out->rssi_peer[pos] = r->peer;
        out->rssi_dbm[pos] = med;
    }
}
