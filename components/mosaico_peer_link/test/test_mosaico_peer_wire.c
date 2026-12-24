/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "mosaico_peer_wire.h"
#include "unity.h"

TEST_CASE("peer v6 transmits exactly the declared payload and rejects inconsistent lengths", "[mosaico_peer_link]")
{
    peer_wire_message_t wire = {
        .magic = MOSAICO_PEER_MAGIC,
        .network_id = 42,
        .version = MOSAICO_PEER_VERSION,
        .type = MOSAICO_PEER_MSG_APP_DATA,
        .source_id = 1,
        .source_boot_id = 2,
        .target_id = 3,
    };
    const uint8_t *data = (const uint8_t *)&wire;
    mosaico_peer_message_t message;
    for (size_t i = 0; i < sizeof(wire.payload); ++i) wire.payload[i] = (uint8_t)(i + 1);
    TEST_ASSERT_EQUAL_UINT32(207, sizeof(wire));
    for (size_t n = 0; n <= sizeof(wire.payload); ++n) {
        wire.payload_len = (uint8_t)n;
        const size_t size = peer_wire_size(&wire);
        TEST_ASSERT_EQUAL_UINT32(43 + n, size);
        TEST_ASSERT_TRUE(peer_wire_decode(42, data, size, &message));
        TEST_ASSERT_EQUAL_UINT8(n, message.payload_len);
        if (n) TEST_ASSERT_EQUAL_UINT8_ARRAY(wire.payload, message.payload, n);
        TEST_ASSERT_FALSE(peer_wire_decode(42, data, size - 1, &message));
        TEST_ASSERT_FALSE(peer_wire_decode(42, data, size + 1, &message));
    }
    TEST_ASSERT_FALSE(peer_wire_decode(41, data, sizeof(wire), &message));
    wire.payload_len = UINT8_MAX;
    TEST_ASSERT_FALSE(peer_wire_decode(42, data, sizeof(wire), &message));
    wire.payload_len = 0;
    wire.version--;
    TEST_ASSERT_FALSE(peer_wire_decode(42, data, peer_wire_size(&wire), &message));
}
