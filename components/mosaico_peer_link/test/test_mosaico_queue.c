/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "esp_memory_utils.h"
#include "mosaico_peer_link/internal/queue.h"
#include "unity.h"

TEST_CASE("peer queue keeps control internal and prefers PSRAM for storage", "[mosaico_peer_link]")
{
    mosaico_queue_t queue = {0};
    TEST_ASSERT_FALSE(mosaico_queue_init(&queue, 0, sizeof(uint32_t)));
    const bool have_psram = heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) >=
                            2 * sizeof(uint32_t);
    for (int cycle = 0; cycle < 3; ++cycle) {
        TEST_ASSERT_TRUE(mosaico_queue_init(&queue, 2, sizeof(uint32_t)));
        TEST_ASSERT_TRUE(esp_ptr_internal(queue.control));
        TEST_ASSERT_EQUAL(have_psram, esp_ptr_external_ram(queue.storage));
        TEST_ASSERT_FALSE(mosaico_queue_init(&queue, 2, sizeof(uint32_t)));
        const uint32_t a = 123, b = 456;
        uint32_t out = 0;
        TEST_ASSERT_EQUAL(pdTRUE, xQueueSend(queue.handle, &a, 0));
        TEST_ASSERT_EQUAL(pdTRUE, xQueueSend(queue.handle, &b, 0));
        TEST_ASSERT_EQUAL(pdFALSE, xQueueSend(queue.handle, &a, 0));
        TEST_ASSERT_EQUAL(pdTRUE, xQueueReceive(queue.handle, &out, 0));
        TEST_ASSERT_EQUAL_UINT32(a, out);
        TEST_ASSERT_EQUAL(pdTRUE, xQueueReceive(queue.handle, &out, 0));
        TEST_ASSERT_EQUAL_UINT32(b, out);
        mosaico_queue_deinit(&queue);
        TEST_ASSERT_NULL(queue.handle);
        TEST_ASSERT_NULL(queue.storage);
        TEST_ASSERT_NULL(queue.control);
    }
}
