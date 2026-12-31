/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */
#include "storage_prewarm.h"
#include "storage_blockdev.h"
#include "esp_heap_caps.h"
#include "esp_littlefs.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include <inttypes.h>
#include <stdatomic.h>
#include <stdlib.h>
#include <string.h>

#define ESP_LITTLEFS_RAW_API
#include "lfs.h"

#define PREWARM_DONE_BIT      BIT0
#define PREWARM_CHECK_PAGES   8U
#define PREWARM_YIELD_US      20000LL
#define PREWARM_TASK_STACK    6144U
#define PREWARM_BASE_PRIO     (tskIDLE_PRIORITY + 1U)

static const char *TAG = "mosaico_nand_storage";

struct storage_prewarm {
    esp_blockdev_handle_t blockdev;
    EventGroupHandle_t events;
    SemaphoreHandle_t task_lock;
    TaskHandle_t task;
    UBaseType_t boosted_prio;
    uint32_t start_write_gen;
    uint32_t start_bdl_gen;
    uint32_t lookahead_start;
    uint32_t block_size;
    uint32_t block_count;
    size_t lookahead_bytes;
    atomic_bool cancel;
    atomic_bool done;
    atomic_bool exited;
};

typedef struct {
    storage_prewarm_t *pw;
    uint8_t *bitmap;
    lfs_block_t lookahead_bits;
    uint32_t reads;
    int64_t last_yield_us;
} prewarm_scan_ctx_t;

static void prewarm_boost_to_caller(storage_prewarm_t *pw)
{
    const UBaseType_t caller_prio = uxTaskPriorityGet(NULL);
    xSemaphoreTake(pw->task_lock, portMAX_DELAY);
    if (pw->task && caller_prio > pw->boosted_prio) {
        vTaskPrioritySet(pw->task, caller_prio);
        pw->boosted_prio = caller_prio;
    }
    xSemaphoreGive(pw->task_lock);
}

static void prewarm_before_write(void *ctx)
{
    storage_prewarm_t *pw = ctx;
    if (!pw || atomic_load_explicit(&pw->done, memory_order_acquire)) {
        return;
    }
    /* Boost before blocking so higher-priority writers do not suffer priority inversion. */
    prewarm_boost_to_caller(pw);
    (void)xEventGroupWaitBits(pw->events, PREWARM_DONE_BIT, pdFALSE, pdTRUE, portMAX_DELAY);
}

static int prewarm_read(const struct lfs_config *config, lfs_block_t block,
                        lfs_off_t offset, void *buffer, lfs_size_t size)
{
    prewarm_scan_ctx_t *sc = config->context;
    storage_prewarm_t *pw = sc->pw;
    if (atomic_load_explicit(&pw->cancel, memory_order_acquire) ||
        storage_blockdev_generation() != pw->start_bdl_gen) {
        return LFS_ERR_IO;
    }

    /* Time-based yield avoids freezing foreground writers for seconds at 100 Hz tick rate. */
    if ((++sc->reads & (PREWARM_CHECK_PAGES - 1U)) == 0U) {
        const int64_t now_us = esp_timer_get_time();
        if ((now_us - sc->last_yield_us) >= PREWARM_YIELD_US) {
            vTaskDelay(1);
            sc->last_yield_us = esp_timer_get_time();
            if (atomic_load_explicit(&pw->cancel, memory_order_acquire) ||
                storage_blockdev_generation() != pw->start_bdl_gen) {
                return LFS_ERR_IO;
            }
        }
    }

    const uint64_t address = (uint64_t)block * config->block_size + offset;
    if (offset > config->block_size || size > config->block_size - offset ||
        address > pw->blockdev->geometry.disk_size ||
        size > pw->blockdev->geometry.disk_size - address) {
        return LFS_ERR_IO;
    }
    return storage_blockdev_read_bg_ro(pw->blockdev, buffer, size, address, size) == ESP_OK
               ? 0 : LFS_ERR_IO;
}

static int prewarm_write(const struct lfs_config *config, lfs_block_t block,
                         lfs_off_t offset, const void *buffer, lfs_size_t size)
{
    (void)config; (void)block; (void)offset; (void)buffer; (void)size;
    return LFS_ERR_IO;
}

static int prewarm_erase(const struct lfs_config *config, lfs_block_t block)
{
    (void)config; (void)block;
    return LFS_ERR_IO;
}

static int prewarm_sync(const struct lfs_config *config)
{
    (void)config;
    return 0;
}

static int prewarm_mark_cb(void *data, lfs_block_t block)
{
    prewarm_scan_ctx_t *sc = data;
    if (atomic_load_explicit(&sc->pw->cancel, memory_order_relaxed)) {
        return LFS_ERR_IO;
    }
    if (block >= sc->pw->block_count) {
        return 0;
    }
    const lfs_block_t off = ((block - sc->pw->lookahead_start) + sc->pw->block_count) % sc->pw->block_count;
    if (off < sc->lookahead_bits) {
        sc->bitmap[off / 8U] |= (uint8_t)(1U << (off % 8U));
    }
    return 0;
}

static void *alloc_prefer_psram(size_t size, bool zero)
{
    void *p = zero ? heap_caps_calloc(1, size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)
                   : heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!p) {
        p = zero ? heap_caps_calloc(1, size, MALLOC_CAP_DEFAULT)
                 : heap_caps_malloc(size, MALLOC_CAP_DEFAULT);
    }
    return p;
}

static void prewarm_task(void *arg)
{
    storage_prewarm_t *pw = arg;
    const size_t page = pw->blockdev->geometry.read_size;
    const int64_t t0 = esp_timer_get_time();

    lfs_t *bg_fs = alloc_prefer_psram(sizeof(*bg_fs), true);
    /* 64-byte DMA-aligned internal rcache avoids SPI NAND temp_buffer bounce copies. */
    uint8_t *rcache = heap_caps_aligned_alloc(64U, page, MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
    if (!rcache) {
        rcache = heap_caps_malloc(page, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    }
    uint8_t *pcache = alloc_prefer_psram(page, false);
    uint8_t *bitmap = alloc_prefer_psram(pw->lookahead_bytes, true);

    if (bg_fs && rcache && pcache && bitmap) {
        uint8_t dummy_la[16] = {0};
        const lfs_block_t max_bits = (lfs_block_t)(8U * pw->lookahead_bytes);
        prewarm_scan_ctx_t sc = {
            .pw = pw,
            .bitmap = bitmap,
            .lookahead_bits = (max_bits < pw->block_count) ? max_bits : pw->block_count,
            .reads = 0,
            .last_yield_us = t0,
        };
        const struct lfs_config cfg = {
            .context = &sc,
            .read = prewarm_read,
            .prog = prewarm_write,
            .erase = prewarm_erase,
            .sync = prewarm_sync,
            .read_size = page,
            .prog_size = page,
            .block_size = pw->block_size,
            .block_count = pw->block_count,
            .cache_size = page,
            .lookahead_size = sizeof(dummy_la),
            .block_cycles = -1,
            .read_buffer = rcache,
            .prog_buffer = pcache,
            .lookahead_buffer = dummy_la,
        };

        if (lfs_mount(bg_fs, &cfg) == LFS_ERR_OK) {
            const int res = lfs_fs_traverse(bg_fs, prewarm_mark_cb, &sc);
            (void)lfs_unmount(bg_fs);
            if (res == LFS_ERR_OK &&
                !atomic_load_explicit(&pw->cancel, memory_order_acquire) &&
                storage_blockdev_generation() == pw->start_bdl_gen) {
                bool injected = false;
                esp_err_t err = esp_littlefs_blockdev_inject_lookahead(
                    pw->blockdev, pw->start_write_gen, pw->lookahead_start,
                    bitmap, pw->lookahead_bytes, &injected);
                if (err == ESP_OK && injected) {
                    ESP_LOGD(TAG, "NAND lookahead pre-warm done: reads=%" PRIu32 " elapsed_ms=%" PRId64,
                             sc.reads, (esp_timer_get_time() - t0) / 1000LL);
                }
            }
        }
    }

    free(bitmap);
    bitmap = NULL;
    free(pcache);
    pcache = NULL;
    free(rcache);
    rcache = NULL;
    free(bg_fs);
    bg_fs = NULL;

    atomic_store_explicit(&pw->done, true, memory_order_release);
    (void)xEventGroupSetBits(pw->events, PREWARM_DONE_BIT);

    xSemaphoreTake(pw->task_lock, portMAX_DELAY);
    pw->task = NULL;
    xSemaphoreGive(pw->task_lock);

    /* Signal only after xEventGroupSetBits() and task_lock give have fully returned. */
    atomic_store_explicit(&pw->exited, true, memory_order_release);
    vTaskDelete(NULL);
}

esp_err_t storage_prewarm_start(esp_blockdev_handle_t blockdev, storage_prewarm_t **out)
{
    if (!blockdev || !out) return ESP_ERR_INVALID_ARG;
    *out = NULL;

    uint32_t write_gen = 0, lookahead_start = 0, block_size = 0, block_count = 0;
    size_t lookahead_bytes = 0;
    esp_err_t err = esp_littlefs_blockdev_get_alloc_state(
        blockdev, &write_gen, &lookahead_start, &block_size, &block_count, &lookahead_bytes);
    if (err != ESP_OK) {
        return err;
    }
    const size_t page = blockdev->geometry.read_size;
    if (!page || !block_size || !block_count || !lookahead_bytes ||
        block_size < page || (block_size % page) != 0U ||
        (uint64_t)block_count * block_size > blockdev->geometry.disk_size) {
        return ESP_ERR_INVALID_STATE;
    }

    storage_prewarm_t *pw = heap_caps_calloc(1, sizeof(*pw), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!pw) return ESP_ERR_NO_MEM;

    pw->events = xEventGroupCreate();
    pw->task_lock = xSemaphoreCreateMutex();
    if (!pw->events || !pw->task_lock) {
        if (pw->task_lock) {
            vSemaphoreDelete(pw->task_lock);
            pw->task_lock = NULL;
        }
        if (pw->events) {
            vEventGroupDelete(pw->events);
            pw->events = NULL;
        }
        free(pw);
        pw = NULL;
        return ESP_ERR_NO_MEM;
    }

    pw->blockdev = blockdev;
    pw->boosted_prio = PREWARM_BASE_PRIO;
    pw->start_write_gen = write_gen;
    pw->start_bdl_gen = storage_blockdev_generation();
    pw->lookahead_start = lookahead_start;
    pw->block_size = block_size;
    pw->block_count = block_count;
    pw->lookahead_bytes = lookahead_bytes;
    atomic_init(&pw->cancel, false);
    atomic_init(&pw->done, false);
    atomic_init(&pw->exited, false);

    /* Hold task_lock across creation so pw->task is always visible before prewarm_task exits. */
    xSemaphoreTake(pw->task_lock, portMAX_DELAY);
    BaseType_t created = xTaskCreate(prewarm_task, "nand_prewarm", PREWARM_TASK_STACK,
                                     pw, PREWARM_BASE_PRIO, &pw->task);
    xSemaphoreGive(pw->task_lock);
    if (created != pdPASS) {
        vSemaphoreDelete(pw->task_lock);
        pw->task_lock = NULL;
        vEventGroupDelete(pw->events);
        pw->events = NULL;
        free(pw);
        pw = NULL;
        return ESP_ERR_NO_MEM;
    }

    err = esp_littlefs_blockdev_set_pre_write_cb(blockdev, prewarm_before_write, pw);
    if (err != ESP_OK) {
        storage_prewarm_stop(&pw);
        return err;
    }

    *out = pw;
    return ESP_OK;
}

void storage_prewarm_stop(storage_prewarm_t **handle)
{
    if (!handle || !*handle) return;
    storage_prewarm_t *pw = *handle;
    *handle = NULL;

    /* Wake all blocked writers first so set_pre_write_cb(NULL) can drain in-flight calls. */
    atomic_store_explicit(&pw->cancel, true, memory_order_release);
    prewarm_boost_to_caller(pw);
    (void)xEventGroupWaitBits(pw->events, PREWARM_DONE_BIT, pdFALSE, pdTRUE, portMAX_DELAY);

    (void)esp_littlefs_blockdev_set_pre_write_cb(pw->blockdev, NULL, NULL);

    /* Wait until prewarm_task has returned from xEventGroupSetBits() and released task_lock. */
    while (!atomic_load_explicit(&pw->exited, memory_order_acquire)) {
        vTaskDelay(1);
    }

    vSemaphoreDelete(pw->task_lock);
    pw->task_lock = NULL;
    vEventGroupDelete(pw->events);
    pw->events = NULL;
    free(pw);
    pw = NULL;
}
