/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <string.h>
#include "mosaico_peer_link.h"

#define MOSAICO_PEER_MAGIC   0x4D4F5341U
#define MOSAICO_PEER_VERSION 6U

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint32_t network_id;
    uint8_t version;
    uint8_t type;
    uint8_t local_edge;
    uint8_t peer_edge;
    uint64_t source_id;
    uint32_t source_boot_id;
    uint64_t target_id;
    uint32_t session_id;
    uint32_t sequence;
    uint16_t relative_rotation;
    uint8_t payload_len;
    uint8_t payload[MOSAICO_PEER_PAYLOAD_SIZE];
} peer_wire_message_t;

#define PEER_WIRE_HEADER_SIZE offsetof(peer_wire_message_t, payload)
_Static_assert(PEER_WIRE_HEADER_SIZE == 43, "unexpected v6 header size");
_Static_assert(MOSAICO_PEER_PAYLOAD_SIZE <= UINT8_MAX, "payload length must fit in one byte");

static inline size_t peer_wire_size(const peer_wire_message_t *wire)
{
    return PEER_WIRE_HEADER_SIZE + wire->payload_len;
}

static inline bool peer_wire_decode(
    uint32_t network_id,
    const uint8_t *data,
    size_t data_len,
    mosaico_peer_message_t *message)
{
    if (!data || !message || data_len < PEER_WIRE_HEADER_SIZE || data_len > sizeof(peer_wire_message_t)) {
        return false;
    }
    peer_wire_message_t wire;
    memcpy(&wire, data, PEER_WIRE_HEADER_SIZE);
    if (wire.magic != MOSAICO_PEER_MAGIC ||
        wire.network_id != network_id ||
        wire.version != MOSAICO_PEER_VERSION ||
        wire.type < MOSAICO_PEER_MSG_HELLO ||
        wire.type > MOSAICO_PEER_MSG_DIAGNOSTIC ||
        wire.source_id == 0 || wire.source_boot_id == 0 ||
        wire.relative_rotation > 270 || wire.relative_rotation % 90 != 0 ||
        data_len != peer_wire_size(&wire)) {
        return false;
    }
    *message = (mosaico_peer_message_t) {
        .type = (mosaico_peer_message_type_t)wire.type,
        .source_id = wire.source_id,
        .source_boot_id = wire.source_boot_id,
        .target_id = wire.target_id,
        .session_id = wire.session_id,
        .sequence = wire.sequence,
        .local_edge = (mosaico_edge_t)wire.local_edge,
        .peer_edge = (mosaico_edge_t)wire.peer_edge,
        .relative_rotation = wire.relative_rotation,
        .payload_len = wire.payload_len,
    };
    memcpy(message->payload, data + PEER_WIRE_HEADER_SIZE, wire.payload_len);
    return true;
}
