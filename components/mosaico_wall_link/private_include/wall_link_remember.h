/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

#define WALL_LINK_REMEMBER_VERSION 5U

typedef struct {
    uint8_t version;
    uint64_t peer[4];
    uint8_t peer_edge[4];
    uint8_t proven_mask;
} wall_link_remember_t;

static inline uint8_t wall_link_remember_valid_mask(const uint64_t peer[4])
{
    uint8_t mask = 0;
    for (int e = 0; e < 4; ++e) if (peer[e]) mask |= (uint8_t)(1U << e);
    return mask;
}

static inline void wall_link_remember_encode(const uint64_t peer[4], const uint8_t peer_edge[4],
                                             uint8_t proven_mask, wall_link_remember_t *out)
{
    memset(out, 0, sizeof(*out));
    out->version = WALL_LINK_REMEMBER_VERSION;
    memcpy(out->peer, peer, sizeof(out->peer));
    memcpy(out->peer_edge, peer_edge, sizeof(out->peer_edge));
    out->proven_mask = (uint8_t)(proven_mask & wall_link_remember_valid_mask(peer));
}

static inline bool wall_link_remember_recontact_demotes(uint32_t made_ms, uint32_t proven_ms,
                                                        uint32_t started_ms, uint32_t settle_ms)
{
    return made_ms && started_ms && (uint32_t)(made_ms - started_ms) >= settle_ms &&
           (int32_t)(made_ms - proven_ms) > 0;
}

static inline bool wall_link_remember_decode(const void *data, size_t len, bool soft_reboot,
                                             uint64_t peer_out[4], uint8_t peer_edge_out[4],
                                             uint8_t *proven_out, uint8_t *stored_proven_out)
{
    if (!data || len != sizeof(wall_link_remember_t)) return false;
    wall_link_remember_t b;
    memcpy(&b, data, sizeof(b));
    if (b.version != WALL_LINK_REMEMBER_VERSION) return false;
    for (int e = 0; e < 4; ++e) {
        if (b.peer[e] && (b.peer_edge[e] > 3 || ((b.peer_edge[e] ^ e) & 1))) return false;
    }
    memcpy(peer_out, b.peer, sizeof(b.peer));
    memcpy(peer_edge_out, b.peer_edge, sizeof(b.peer_edge));
    const uint8_t stored = (uint8_t)(b.proven_mask & wall_link_remember_valid_mask(peer_out));
    if (stored_proven_out) *stored_proven_out = stored;
    if (proven_out) *proven_out = soft_reboot ? stored : 0U;
    return true;
}

#ifdef __cplusplus
}
#endif
