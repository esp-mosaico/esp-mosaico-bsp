/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

/* Shared by the peer, network and wall tasks. Keep FreeRTOS locks and wait
 * lists internal. Only the item buffer is accessed through the PSRAM cache.
 * These queues must be used from task context with the cache enabled. */
typedef struct {
    QueueHandle_t handle;
    StaticQueue_t *control;
    uint8_t *storage;
} mosaico_queue_t;

static inline void mosaico_queue_deinit(mosaico_queue_t *queue)
{
    if (queue->handle) {
        vQueueDelete(queue->handle);
    }
    heap_caps_free(queue->storage);
    heap_caps_free(queue->control);
    *queue = (mosaico_queue_t){0};
}

static inline bool mosaico_queue_init(mosaico_queue_t *queue, UBaseType_t depth, UBaseType_t item_size)
{
    /* The owner zero-initializes the queue and joins all users before deinit. */
    if (queue->handle || !depth || !item_size || depth > SIZE_MAX / item_size) {
        return false;
    }
    const uint32_t internal = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
    queue->control = heap_caps_malloc(sizeof(*queue->control), internal);
    if (!queue->control) {
        return false;
    }
    queue->storage = heap_caps_malloc_prefer((size_t)depth * item_size, 2,
                                            MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT, internal);
    if (queue->storage) {
        queue->handle = xQueueCreateStatic(depth, item_size, queue->storage, queue->control);
    }
    if (!queue->handle) {
        mosaico_queue_deinit(queue);
        return false;
    }
    return true;
}
