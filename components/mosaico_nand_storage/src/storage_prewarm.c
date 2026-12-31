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

#define PREWARM_DONE_BIT        BIT0
#define PREWARM_CHECK_PAGES     8U
#define PREWARM_YIELD_US         20000LL
#define PREWARM_FG_READ_IDLE_MS  10U
#define PREWARM_TRIM_BATCH_MAX  16U
#define PREWARM_TRIM_BUDGET_US  2000LL
#define PREWARM_TRIM_IDLE_MS    50U
#define PREWARM_RECLAIM_IDLE_US 300000ULL
#define PREWARM_TASK_STACK      6144U
#define PREWARM_BASE_PRIO       (tskIDLE_PRIORITY + 1U)

#define PREWARM_TIMER_SLOTS     4U

static const char *TAG = "mosaico_nand_storage";

typedef struct {
    uint32_t id;
    storage_prewarm_t *pw;
} prewarm_timer_slot_t;

/* Never-deleted gate serializes idle timer callbacks against stop/free.
 * Strict lock order: s_timer_gate -> pw->task_lock. */
static portMUX_TYPE s_timer_gate_init_mux = portMUX_INITIALIZER_UNLOCKED;
static StaticSemaphore_t s_timer_gate_buf;
static SemaphoreHandle_t s_timer_gate;
static prewarm_timer_slot_t s_timer_slots[PREWARM_TIMER_SLOTS];
static uint32_t s_next_timer_id;

static SemaphoreHandle_t prewarm_timer_gate(void)
{
    if (!s_timer_gate) {
        taskENTER_CRITICAL(&s_timer_gate_init_mux);
        if (!s_timer_gate) {
            s_timer_gate = xSemaphoreCreateMutexStatic(&s_timer_gate_buf);
        }
        taskEXIT_CRITICAL(&s_timer_gate_init_mux);
    }
    return s_timer_gate;
}

static uint32_t prewarm_register_timer(storage_prewarm_t *pw)
{
    SemaphoreHandle_t gate = prewarm_timer_gate();
    if (!gate) {
        return 0U;
    }
    xSemaphoreTake(gate, portMAX_DELAY);
    uint32_t id = 0U;
    for (size_t i = 0; i < PREWARM_TIMER_SLOTS; ++i) {
        if (!s_timer_slots[i].pw) {
            if (++s_next_timer_id == 0U) {
                s_next_timer_id = 1U;
            }
            id = s_next_timer_id;
            s_timer_slots[i].id = id;
            s_timer_slots[i].pw = pw;
            break;
        }
    }
    xSemaphoreGive(gate);
    return id;
}

static void prewarm_unregister_timer(uint32_t id)
{
    if (id == 0U || !s_timer_gate) {
        return;
    }
    xSemaphoreTake(s_timer_gate, portMAX_DELAY);
    for (size_t i = 0; i < PREWARM_TIMER_SLOTS; ++i) {
        if (s_timer_slots[i].id == id) {
            s_timer_slots[i].id = 0U;
            s_timer_slots[i].pw = NULL;
            break;
        }
    }
    xSemaphoreGive(s_timer_gate);
}

struct storage_prewarm {
    esp_blockdev_handle_t blockdev;
    EventGroupHandle_t events;
    SemaphoreHandle_t task_lock; /* Leaf lock: never perform I/O or take VFS locks while held. */
    esp_timer_handle_t idle_timer;
    uint32_t timer_id;
    TaskHandle_t task;
    UBaseType_t boosted_prio;
    uint32_t start_write_gen;
    uint32_t start_bdl_gen;
    uint32_t start_fg_activity;
    uint32_t timer_last_fg;
    uint32_t resume_cursor;
    uint32_t remaining_blocks;
    uint32_t reclaim_epoch;
    uint32_t lookahead_start;
    uint32_t block_size;
    uint32_t block_count;
    size_t lookahead_bytes;
    bool initial_phase1;
    bool stopping;
    atomic_bool abort_run;
    atomic_bool phase1_done;
    atomic_bool task_running;
    atomic_bool writer_waiting;
    atomic_bool defer_until_write;
};

typedef struct {
    storage_prewarm_t *pw;
    uint8_t *bitmap;
    uint8_t *full_bitmap;
    lfs_block_t lookahead_bits;
    uint32_t reads;
    uint32_t last_fg;
    int64_t last_yield_us;
} prewarm_scan_ctx_t;

typedef struct {
    storage_prewarm_t *pw;
    const uint8_t *full_bitmap;
    uint32_t cursor;
    uint32_t seg_end;
    uint32_t checked;
    uint32_t last_fg;
    uint32_t trimmed;
    bool aborted;
    bool fatal_err;
} prewarm_trim_ctx_t;

static void prewarm_task(void *arg);

static void prewarm_arm_idle_timer_locked(storage_prewarm_t *pw)
{
    if (!pw->stopping && pw->remaining_blocks > 0U && !pw->task && pw->idle_timer) {
        pw->timer_last_fg = storage_blockdev_fg_activity();
        (void)esp_timer_stop(pw->idle_timer);
        (void)esp_timer_start_once(pw->idle_timer, PREWARM_RECLAIM_IDLE_US);
    }
}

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

static void prewarm_idle_timer_cb(void *arg)
{
    const uint32_t id = (uint32_t)(uintptr_t)arg;
    SemaphoreHandle_t gate = prewarm_timer_gate();
    if (id == 0U || !gate) {
        return;
    }
    xSemaphoreTake(gate, portMAX_DELAY);
    storage_prewarm_t *pw = NULL;
    for (size_t i = 0; i < PREWARM_TIMER_SLOTS; ++i) {
        if (s_timer_slots[i].id == id) {
            pw = s_timer_slots[i].pw;
            break;
        }
    }
    if (!pw) {
        xSemaphoreGive(gate);
        return;
    }
    xSemaphoreTake(pw->task_lock, portMAX_DELAY);
    if (pw->stopping || pw->remaining_blocks == 0U || pw->task != NULL) {
        xSemaphoreGive(pw->task_lock);
        xSemaphoreGive(gate);
        return;
    }
    const uint32_t fg_now = storage_blockdev_fg_activity();
    if (fg_now != pw->timer_last_fg) {
        pw->timer_last_fg = fg_now;
        (void)esp_timer_start_once(pw->idle_timer, PREWARM_RECLAIM_IDLE_US);
        xSemaphoreGive(pw->task_lock);
        xSemaphoreGive(gate);
        return;
    }
    pw->initial_phase1 = false;
    pw->boosted_prio = PREWARM_BASE_PRIO;
    atomic_store_explicit(&pw->abort_run, false, memory_order_release);
    atomic_store_explicit(&pw->task_running, true, memory_order_release);
    BaseType_t created = xTaskCreate(prewarm_task, "nand_prewarm", PREWARM_TASK_STACK,
                                     pw, PREWARM_BASE_PRIO, &pw->task);
    if (created != pdPASS) {
        pw->task = NULL;
        atomic_store_explicit(&pw->task_running, false, memory_order_release);
        prewarm_arm_idle_timer_locked(pw);
    }
    xSemaphoreGive(pw->task_lock);
    xSemaphoreGive(gate);
}

static void prewarm_before_write(void *ctx)
{
    storage_prewarm_t *pw = ctx;
    if (!pw) {
        return;
    }
    if (atomic_load_explicit(&pw->phase1_done, memory_order_acquire)) {
        /* Phase 1 finished: abort background TRIM immediately without stalling writers. */
        atomic_store_explicit(&pw->abort_run, true, memory_order_release);
        if (atomic_exchange_explicit(&pw->defer_until_write, false, memory_order_acq_rel)) {
            xSemaphoreTake(pw->task_lock, portMAX_DELAY);
            prewarm_arm_idle_timer_locked(pw);
            xSemaphoreGive(pw->task_lock);
        }
        return;
    }
    /* Boost before blocking so higher-priority writers do not suffer priority inversion. */
    atomic_store_explicit(&pw->writer_waiting, true, memory_order_relaxed);
    prewarm_boost_to_caller(pw);
    (void)xEventGroupWaitBits(pw->events, PREWARM_DONE_BIT, pdFALSE, pdTRUE, portMAX_DELAY);
}

static void prewarm_after_reclaim(void *ctx)
{
    storage_prewarm_t *pw = ctx;
    if (!pw) {
        return;
    }
    xSemaphoreTake(pw->task_lock, portMAX_DELAY);
    if (!pw->stopping) {
        pw->reclaim_epoch++;
        pw->remaining_blocks = pw->block_count;
        atomic_store_explicit(&pw->defer_until_write, false, memory_order_relaxed);
        prewarm_arm_idle_timer_locked(pw);
    }
    xSemaphoreGive(pw->task_lock);
}

static int prewarm_read(const struct lfs_config *config, lfs_block_t block,
                        lfs_off_t offset, void *buffer, lfs_size_t size)
{
    prewarm_scan_ctx_t *sc = config->context;
    storage_prewarm_t *pw = sc->pw;
    if (atomic_load_explicit(&pw->abort_run, memory_order_acquire) ||
        storage_blockdev_generation() != pw->start_bdl_gen) {
        return LFS_ERR_IO;
    }

    /* Step aside briefly while foreground reads are active unless a writer is waiting on Phase 1. */
    if (!atomic_load_explicit(&pw->writer_waiting, memory_order_relaxed)) {
        const uint32_t fg_now = storage_blockdev_fg_activity();
        if (fg_now != sc->last_fg) {
            const TickType_t delay_ticks = pdMS_TO_TICKS(PREWARM_FG_READ_IDLE_MS);
            vTaskDelay(delay_ticks > 0 ? delay_ticks : 1U);
            sc->last_fg = storage_blockdev_fg_activity();
            sc->last_yield_us = esp_timer_get_time();
            if (atomic_load_explicit(&pw->abort_run, memory_order_acquire) ||
                storage_blockdev_generation() != pw->start_bdl_gen) {
                return LFS_ERR_IO;
            }
        }
    }

    /* Time-based yield avoids freezing foreground stat()/read() at 100 Hz tick rate. */
    if ((++sc->reads & (PREWARM_CHECK_PAGES - 1U)) == 0U) {
        const int64_t now_us = esp_timer_get_time();
        if ((now_us - sc->last_yield_us) >= PREWARM_YIELD_US) {
            vTaskDelay(1);
            sc->last_yield_us = esp_timer_get_time();
            if (atomic_load_explicit(&pw->abort_run, memory_order_acquire) ||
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
    if (atomic_load_explicit(&sc->pw->abort_run, memory_order_relaxed)) {
        return LFS_ERR_IO;
    }
    if (block >= sc->pw->block_count) {
        return LFS_ERR_CORRUPT;
    }
    if (sc->full_bitmap) {
        sc->full_bitmap[block >> 3] |= (uint8_t)(1U << (block & 7U));
    }
    if (sc->bitmap) {
        const lfs_block_t off = ((block - sc->pw->lookahead_start) + sc->pw->block_count) % sc->pw->block_count;
        if (off < sc->lookahead_bits) {
            sc->bitmap[off / 8U] |= (uint8_t)(1U << (off % 8U));
        }
    }
    return 0;
}

static uint32_t prewarm_next_free_block(const uint8_t *full_bitmap, uint32_t cursor, uint32_t end)
{
    while (cursor < end) {
        if ((cursor & 7U) == 0U && cursor + 8U <= end && full_bitmap[cursor >> 3] == 0xFFU) {
            cursor += 8U;
            continue;
        }
        if ((full_bitmap[cursor >> 3] & (uint8_t)(1U << (cursor & 7U))) == 0U) {
            break;
        }
        cursor++;
    }
    return cursor;
}

static esp_err_t prewarm_trim_batch_cb(void *ctx)
{
    prewarm_trim_ctx_t *tc = ctx;
    storage_prewarm_t *pw = tc->pw;
    const int64_t t_start = esp_timer_get_time();
    uint32_t count = 0;

    while (count < PREWARM_TRIM_BATCH_MAX) {
        const uint32_t next = prewarm_next_free_block(tc->full_bitmap, tc->cursor, tc->seg_end);
        tc->checked += (next - tc->cursor);
        tc->cursor = next;
        if (tc->cursor >= tc->seg_end) {
            break;
        }
        if (atomic_load_explicit(&pw->abort_run, memory_order_acquire) ||
            storage_blockdev_generation() != pw->start_bdl_gen) {
            tc->aborted = true;
            return ESP_OK;
        }
        if (storage_blockdev_fg_activity() != tc->last_fg) {
            return ESP_OK;
        }

        const uint64_t addr = (uint64_t)tc->cursor * pw->block_size;
        esp_err_t err = storage_blockdev_trim_bg(pw->blockdev, addr, pw->block_size, pw->start_bdl_gen);
        if (err != ESP_OK) {
            tc->aborted = true;
            if (err != ESP_ERR_INVALID_STATE) {
                tc->fatal_err = true;
            }
            return err;
        }
        tc->cursor++;
        tc->checked++;
        tc->trimmed++;
        count++;

        if ((esp_timer_get_time() - t_start) >= PREWARM_TRIM_BUDGET_US) {
            break;
        }
    }
    return ESP_OK;
}

static esp_err_t prewarm_sync_cb(void *ctx)
{
    storage_prewarm_t *pw = ctx;
    return storage_blockdev_sync_bg(pw->blockdev, pw->start_bdl_gen);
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
    const size_t full_bytes = ((size_t)pw->block_count + 7U) / 8U;
    const int64_t t0 = esp_timer_get_time();
    bool scan_ok = false;

    xSemaphoreTake(pw->task_lock, portMAX_DELAY);
    const bool do_phase1 = pw->initial_phase1;
    pw->initial_phase1 = false;
    xSemaphoreGive(pw->task_lock);

    if (!do_phase1) {
        uint32_t write_gen = 0, block_size = 0, block_count = 0;
        if (esp_littlefs_blockdev_get_reclaim_state(pw->blockdev, &write_gen, &block_size, &block_count) != ESP_OK ||
            block_size != pw->block_size || block_count != pw->block_count) {
            /* Open dirty/orphan state present: wait for the next write/reclaim instead of polling. */
            atomic_store_explicit(&pw->defer_until_write, true, memory_order_release);
            goto finish;
        }
        pw->start_write_gen = write_gen;
        pw->start_bdl_gen = storage_blockdev_generation();
        pw->start_fg_activity = storage_blockdev_fg_activity();
    }

    lfs_t *bg_fs = alloc_prefer_psram(sizeof(*bg_fs), true);
    /* 64-byte DMA-aligned internal rcache avoids SPI NAND temp_buffer bounce copies. */
    uint8_t *rcache = heap_caps_aligned_alloc(64U, page, MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
    if (!rcache) {
        rcache = heap_caps_malloc(page, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    }
    uint8_t *pcache = alloc_prefer_psram(page, false);
    uint8_t *bitmap = do_phase1 ? alloc_prefer_psram(pw->lookahead_bytes, true) : NULL;
    uint8_t *full_bitmap = alloc_prefer_psram(full_bytes, true);

    if (bg_fs && rcache && pcache && (!do_phase1 || bitmap) && full_bitmap) {
        uint8_t dummy_la[16] = {0};
        const lfs_block_t max_bits = do_phase1 ? (lfs_block_t)(8U * pw->lookahead_bytes) : 0U;
        prewarm_scan_ctx_t sc = {
            .pw = pw,
            .bitmap = bitmap,
            .full_bitmap = full_bitmap,
            .lookahead_bits = (max_bits < pw->block_count) ? max_bits : pw->block_count,
            .reads = 0,
            .last_fg = storage_blockdev_fg_activity(),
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
                !atomic_load_explicit(&pw->abort_run, memory_order_acquire) &&
                storage_blockdev_generation() == pw->start_bdl_gen) {
                if (do_phase1) {
                    bool injected = false;
                    esp_err_t err = esp_littlefs_blockdev_inject_lookahead(
                        pw->blockdev, pw->start_write_gen, pw->lookahead_start,
                        bitmap, pw->lookahead_bytes, &injected);
                    if (err == ESP_OK && injected) {
                        scan_ok = true;
                        ESP_LOGD(TAG, "NAND lookahead pre-warm done: reads=%" PRIu32 " elapsed_ms=%" PRId64,
                                 sc.reads, (esp_timer_get_time() - t0) / 1000LL);
                    }
                } else {
                    scan_ok = true;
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

    if (do_phase1) {
        /* Release Phase 1 waiters immediately; foreground writers must never wait on Phase 2 TRIM. */
        atomic_store_explicit(&pw->phase1_done, true, memory_order_release);
        (void)xEventGroupSetBits(pw->events, PREWARM_DONE_BIT);

        /* Drop back to base priority unless stopping (avoid priority inversion). */
        xSemaphoreTake(pw->task_lock, portMAX_DELAY);
        if (!pw->stopping && pw->boosted_prio > PREWARM_BASE_PRIO) {
            vTaskPrioritySet(NULL, PREWARM_BASE_PRIO);
            pw->boosted_prio = PREWARM_BASE_PRIO;
        }
        xSemaphoreGive(pw->task_lock);
    }

    const bool had_writer = atomic_exchange_explicit(&pw->writer_waiting, false, memory_order_acq_rel);
    if (!scan_ok) {
        /* Stop retrying on uncancelled traversal/allocation failures; idle timer retries write interrupts. */
        if (!atomic_load_explicit(&pw->abort_run, memory_order_acquire) &&
            storage_blockdev_generation() == pw->start_bdl_gen) {
            xSemaphoreTake(pw->task_lock, portMAX_DELAY);
            pw->remaining_blocks = 0U;
            xSemaphoreGive(pw->task_lock);
        }
    } else if (!had_writer && !atomic_load_explicit(&pw->abort_run, memory_order_acquire) &&
               storage_blockdev_generation() == pw->start_bdl_gen) {
        xSemaphoreTake(pw->task_lock, portMAX_DELAY);
        const uint32_t pass_epoch = pw->reclaim_epoch;
        const uint32_t start_cursor = pw->resume_cursor % pw->block_count;
        const uint32_t budget_blocks = pw->remaining_blocks < pw->block_count
                                           ? pw->remaining_blocks : pw->block_count;
        xSemaphoreGive(pw->task_lock);

        if (budget_blocks > 0U) {
            const uint32_t seg1_end = (start_cursor + budget_blocks <= pw->block_count)
                                          ? (start_cursor + budget_blocks) : pw->block_count;
            const uint32_t seg2_end = (start_cursor + budget_blocks > pw->block_count)
                                          ? (start_cursor + budget_blocks - pw->block_count) : 0U;
            prewarm_trim_ctx_t tc = {
                .pw = pw,
                .full_bitmap = full_bitmap,
                .cursor = start_cursor,
                .seg_end = seg1_end,
                .checked = 0,
                .last_fg = pw->start_fg_activity,
                .trimmed = 0,
                .aborted = false,
                .fatal_err = false,
            };
            int64_t last_yield_us = esp_timer_get_time();

            for (unsigned seg = 0; seg < 2U && !tc.aborted; ++seg) {
                if (seg == 1U) {
                    if (seg2_end == 0U) {
                        break;
                    }
                    tc.cursor = 0U;
                    tc.seg_end = seg2_end;
                }
                while (tc.cursor < tc.seg_end) {
                    const uint32_t next = prewarm_next_free_block(full_bitmap, tc.cursor, tc.seg_end);
                    tc.checked += (next - tc.cursor);
                    tc.cursor = next;
                    if (tc.cursor >= tc.seg_end) {
                        break;
                    }
                    if (atomic_load_explicit(&pw->abort_run, memory_order_acquire) ||
                        storage_blockdev_generation() != pw->start_bdl_gen) {
                        tc.aborted = true;
                        break;
                    }
                    const uint32_t fg_now = storage_blockdev_fg_activity();
                    if (fg_now != tc.last_fg) {
                        tc.last_fg = fg_now;
                        vTaskDelay(pdMS_TO_TICKS(PREWARM_TRIM_IDLE_MS));
                        last_yield_us = esp_timer_get_time();
                        continue;
                    }

                    bool ran = false;
                    esp_err_t err = esp_littlefs_blockdev_run_if_unchanged(
                        pw->blockdev, pw->start_write_gen, prewarm_trim_batch_cb, &tc, &ran);
                    if (!ran || err != ESP_OK || tc.aborted) {
                        if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
                            ESP_LOGW(TAG, "Background ghost-block TRIM stopped: %s", esp_err_to_name(err));
                        }
                        tc.aborted = true;
                        break;
                    }

                    const int64_t now_us = esp_timer_get_time();
                    if ((now_us - last_yield_us) >= PREWARM_YIELD_US) {
                        vTaskDelay(1);
                        last_yield_us = esp_timer_get_time();
                    }
                }
            }

            /* Wait for foreground I/O to go quiet before committing the final sync. */
            while (!tc.aborted && tc.trimmed > 0U &&
                   !atomic_load_explicit(&pw->abort_run, memory_order_acquire) &&
                   storage_blockdev_generation() == pw->start_bdl_gen) {
                const uint32_t fg_now = storage_blockdev_fg_activity();
                if (fg_now != tc.last_fg) {
                    tc.last_fg = fg_now;
                    vTaskDelay(pdMS_TO_TICKS(PREWARM_TRIM_IDLE_MS));
                    continue;
                }
                bool ran = false;
                esp_err_t err = esp_littlefs_blockdev_run_if_unchanged(
                    pw->blockdev, pw->start_write_gen, prewarm_sync_cb, pw, &ran);
                if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
                    tc.fatal_err = true;
                    ESP_LOGW(TAG, "Background TRIM sync failed: %s", esp_err_to_name(err));
                } else if (ran) {
                    ESP_LOGD(TAG, "Background ghost-block TRIM done: blocks=%" PRIu32 " elapsed_ms=%" PRId64,
                             tc.trimmed, (esp_timer_get_time() - t0) / 1000LL);
                }
                break;
            }

            xSemaphoreTake(pw->task_lock, portMAX_DELAY);
            pw->resume_cursor = (start_cursor + tc.checked) % pw->block_count;
            if (tc.fatal_err) {
                pw->remaining_blocks = 0U;
            } else if (pw->reclaim_epoch == pass_epoch) {
                pw->remaining_blocks = (tc.checked >= budget_blocks) ? 0U : (budget_blocks - tc.checked);
            }
            xSemaphoreGive(pw->task_lock);
        }
    }

    free(full_bitmap);
    full_bitmap = NULL;

finish:
    xSemaphoreTake(pw->task_lock, portMAX_DELAY);
    pw->task = NULL;
    if (!pw->stopping && pw->remaining_blocks > 0U &&
        !atomic_load_explicit(&pw->defer_until_write, memory_order_acquire)) {
        prewarm_arm_idle_timer_locked(pw);
    }
    xSemaphoreGive(pw->task_lock);

    /* Signal only after xEventGroupSetBits() and task_lock give have fully returned. */
    atomic_store_explicit(&pw->task_running, false, memory_order_release);
    vTaskDelete(NULL);
}

esp_err_t storage_prewarm_start(esp_blockdev_handle_t blockdev, storage_prewarm_t **out)
{
    if (!blockdev || !out) return ESP_ERR_INVALID_ARG;
    *out = NULL;

    uint32_t write_gen = 0, lookahead_start = 0, block_size = 0, block_count = 0;
    size_t lookahead_bytes = 0;
    bool has_phase1 = true;
    esp_err_t err = esp_littlefs_blockdev_get_alloc_state(
        blockdev, &write_gen, &lookahead_start, &block_size, &block_count, &lookahead_bytes);
    if (err == ESP_ERR_INVALID_STATE) {
        has_phase1 = false;
        err = esp_littlefs_blockdev_get_reclaim_state(blockdev, &write_gen, &block_size, &block_count);
    }
    if (err != ESP_OK) {
        return err;
    }
    const size_t page = blockdev->geometry.read_size;
    if (!page || !block_size || !block_count || (has_phase1 && !lookahead_bytes) ||
        block_size < page || (block_size % page) != 0U ||
        (uint64_t)block_count * block_size > blockdev->geometry.disk_size) {
        return ESP_ERR_INVALID_STATE;
    }

    storage_prewarm_t *pw = heap_caps_calloc(1, sizeof(*pw), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!pw) return ESP_ERR_NO_MEM;

    pw->events = xEventGroupCreate();
    pw->task_lock = xSemaphoreCreateMutex();
    pw->timer_id = prewarm_register_timer(pw);
    const esp_timer_create_args_t timer_args = {
        .callback = prewarm_idle_timer_cb,
        .arg = (void *)(uintptr_t)pw->timer_id,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "nand_reclaim",
    };
    err = (pw->events && pw->task_lock && pw->timer_id != 0U)
              ? esp_timer_create(&timer_args, &pw->idle_timer)
              : ESP_ERR_NO_MEM;
    if (err != ESP_OK) {
        prewarm_unregister_timer(pw->timer_id);
        pw->timer_id = 0U;
        if (pw->idle_timer) {
            (void)esp_timer_delete(pw->idle_timer);
            pw->idle_timer = NULL;
        }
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
        return err;
    }

    pw->blockdev = blockdev;
    pw->boosted_prio = PREWARM_BASE_PRIO;
    pw->start_write_gen = write_gen;
    pw->start_bdl_gen = storage_blockdev_generation();
    pw->start_fg_activity = storage_blockdev_fg_activity();
    pw->timer_last_fg = pw->start_fg_activity;
    pw->resume_cursor = 0U;
    pw->remaining_blocks = block_count;
    pw->reclaim_epoch = 0U;
    pw->lookahead_start = lookahead_start;
    pw->block_size = block_size;
    pw->block_count = block_count;
    pw->lookahead_bytes = lookahead_bytes;
    pw->initial_phase1 = has_phase1;
    pw->stopping = false;
    atomic_init(&pw->abort_run, false);
    atomic_init(&pw->phase1_done, !has_phase1);
    atomic_init(&pw->task_running, true);
    atomic_init(&pw->writer_waiting, false);
    atomic_init(&pw->defer_until_write, false);

    if (!has_phase1) {
        (void)xEventGroupSetBits(pw->events, PREWARM_DONE_BIT);
    }

    /* Hold task_lock across creation so pw->task is always visible before prewarm_task exits. */
    xSemaphoreTake(pw->task_lock, portMAX_DELAY);
    BaseType_t created = xTaskCreate(prewarm_task, "nand_prewarm", PREWARM_TASK_STACK,
                                     pw, PREWARM_BASE_PRIO, &pw->task);
    xSemaphoreGive(pw->task_lock);
    if (created != pdPASS) {
        atomic_store_explicit(&pw->task_running, false, memory_order_release);
        prewarm_unregister_timer(pw->timer_id);
        pw->timer_id = 0U;
        (void)esp_timer_delete(pw->idle_timer);
        pw->idle_timer = NULL;
        vSemaphoreDelete(pw->task_lock);
        pw->task_lock = NULL;
        vEventGroupDelete(pw->events);
        pw->events = NULL;
        free(pw);
        pw = NULL;
        return ESP_ERR_NO_MEM;
    }

    err = esp_littlefs_blockdev_set_pre_write_cb(blockdev, prewarm_before_write, pw);
    if (err == ESP_OK) {
        err = esp_littlefs_blockdev_set_reclaim_cb(blockdev, prewarm_after_reclaim, pw);
    }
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

    /* Unregister under s_timer_gate before stopping so no in-flight timer callback can touch pw. */
    SemaphoreHandle_t gate = prewarm_timer_gate();
    if (gate) {
        xSemaphoreTake(gate, portMAX_DELAY);
    }
    xSemaphoreTake(pw->task_lock, portMAX_DELAY);
    if (pw->timer_id != 0U) {
        for (size_t i = 0; i < PREWARM_TIMER_SLOTS; ++i) {
            if (s_timer_slots[i].id == pw->timer_id) {
                s_timer_slots[i].id = 0U;
                s_timer_slots[i].pw = NULL;
                break;
            }
        }
        pw->timer_id = 0U;
    }
    pw->stopping = true;
    atomic_store_explicit(&pw->abort_run, true, memory_order_release);
    if (pw->idle_timer) {
        (void)esp_timer_stop(pw->idle_timer);
    }
    xSemaphoreGive(pw->task_lock);
    if (gate) {
        xSemaphoreGive(gate);
    }

    prewarm_boost_to_caller(pw);
    (void)xEventGroupWaitBits(pw->events, PREWARM_DONE_BIT, pdFALSE, pdTRUE, portMAX_DELAY);

    (void)esp_littlefs_blockdev_set_pre_write_cb(pw->blockdev, NULL, NULL);
    (void)esp_littlefs_blockdev_set_reclaim_cb(pw->blockdev, NULL, NULL);

    /* Wait until prewarm_task has released task_lock and finished all accesses to pw. */
    while (atomic_load_explicit(&pw->task_running, memory_order_acquire)) {
        vTaskDelay(1);
    }

    if (pw->idle_timer) {
        (void)esp_timer_delete(pw->idle_timer);
        pw->idle_timer = NULL;
    }
    vSemaphoreDelete(pw->task_lock);
    pw->task_lock = NULL;
    vEventGroupDelete(pw->events);
    pw->events = NULL;
    free(pw);
    pw = NULL;
}
