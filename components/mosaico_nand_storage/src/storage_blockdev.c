/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */
#include "storage_blockdev.h"
#include "dhara/error.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_nand_blockdev.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <stdatomic.h>
#include <stdlib.h>
#include <string.h>

static atomic_int s_read_error;
static atomic_int s_media_error;
static atomic_uint s_generation;
static atomic_uint s_fg_activity;
uint32_t storage_blockdev_generation(void) { return atomic_load(&s_generation); }
uint32_t storage_blockdev_fg_activity(void) { return atomic_load_explicit(&s_fg_activity, memory_order_relaxed); }
esp_err_t storage_blockdev_read_error(void) { return atomic_load(&s_read_error); }
void storage_blockdev_clear_error(void) { atomic_store(&s_read_error, ESP_OK); }
esp_err_t storage_blockdev_media_error(void) { return atomic_load(&s_media_error); }
void storage_blockdev_reset_errors(void) {
    atomic_store(&s_read_error, ESP_OK);
    atomic_store(&s_media_error, ESP_OK);
}
/* Writes, trims and syncs run Dhara GC, which stops at the oldest
 * uncorrectable page and fails every later mutation until a format. */
static esp_err_t mutation_result(esp_err_t err) {
    if ((err == ESP_ERR_FLASH_BASE + DHARA_E_ECC ||
         err == ESP_ERR_FLASH_BASE + DHARA_E_CORRUPT_MAP) &&
        atomic_exchange(&s_media_error, err) == ESP_OK) {
        ESP_LOGE("mosaico_nand_storage", "%s",
                 err == ESP_ERR_FLASH_BASE + DHARA_E_CORRUPT_MAP
                     ? "Corrupt NAND FTL map blocks mutation; format required"
                     : "Uncorrectable NAND page blocks garbage collection; format required");
    }
    return err;
}

#define CACHE_WAYS 4U

typedef struct { uint64_t address, age; } cache_entry_t;
typedef struct {
    esp_blockdev_t device;
    esp_blockdev_handle_t source;
    esp_blockdev_handle_t *owner;
    SemaphoreHandle_t lock;
    cache_entry_t *entries;
    uint8_t *data;
    size_t page_size, count, sets, ways;
    uint64_t clock;
    uint64_t pending_erase_addr;
    bool has_pending_erase;
} storage_blockdev_t;

static inline size_t cache_set_index(uint64_t page_idx, size_t sets) {
    /* Mix stride powers of 2 (e.g. CTZ skip list jumps) across 4-way sets. */
    uint32_t h = (uint32_t)page_idx * 2654435761U;
    return (size_t)((h ^ (h >> 16)) & (sets - 1U));
}
static void invalidate(storage_blockdev_t *s) {
    if (s->entries) memset(s->entries, 0, s->count * sizeof(*s->entries));
    s->clock = 0;
}
static esp_err_t flush_pending_erase(storage_blockdev_t *s) {
    if (!s->has_pending_erase) {
        return ESP_OK;
    }
    if (!s->source->ops->erase) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    esp_err_t err = mutation_result(s->source->ops->erase(s->source, s->pending_erase_addr, s->page_size));
    if (err == ESP_OK) {
        s->has_pending_erase = false;
    } else {
        invalidate(s);
    }
    return err;
}
static void invalidate_range(storage_blockdev_t *s, uint64_t address, size_t size) {
    if (!s->count) return;
    const size_t pages = size / s->page_size;
    if (pages >= s->count / 2U) {
        invalidate(s);
        return;
    }
    const uint64_t first_page = address / s->page_size;
    for (size_t p = 0; p < pages; ++p) {
        const uint64_t page_idx = first_page + p;
        const uint64_t page_addr = page_idx * s->page_size;
        const size_t base = cache_set_index(page_idx, s->sets) * s->ways;
        for (size_t w = 0; w < s->ways; ++w) {
            if (s->entries[base + w].age && s->entries[base + w].address == page_addr) {
                s->entries[base + w].age = 0;
            }
        }
    }
}
static bool valid_range(esp_blockdev_handle_t dev, uint64_t address, size_t size) {
    const storage_blockdev_t *s = dev->ctx;
    return address <= dev->geometry.disk_size && size <= dev->geometry.disk_size - address &&
           address % s->page_size == 0 && size % s->page_size == 0;
}
static esp_err_t read_pages(esp_blockdev_handle_t dev, uint8_t *dst, size_t capacity,
                            uint64_t address, size_t size) {
    storage_blockdev_t *s = dev->ctx;
    if (!dst || capacity < size || !valid_range(dev, address, size)) return ESP_ERR_INVALID_ARG;
    atomic_fetch_add_explicit(&s_fg_activity, 1U, memory_order_relaxed);
    xSemaphoreTake(s->lock, portMAX_DELAY);
    esp_err_t err = ESP_OK;
    for (size_t offset = 0; offset < size; offset += s->page_size) {
        const uint64_t page_addr = address + offset;
        if (s->has_pending_erase && page_addr == s->pending_erase_addr) {
            memset(dst + offset, 0xFF, s->page_size);
            continue;
        }
        size_t victim = 0, hit = s->count;
        /* A wrap is practically unreachable, but must never create age=0 for
         * a valid entry: zero is the invalid marker. */
        if (s->clock == UINT64_MAX) invalidate(s);
        if (s->count) {
            const size_t base = cache_set_index(page_addr / s->page_size, s->sets) * s->ways;
            victim = base;
            for (size_t w = 0; w < s->ways; ++w) {
                const size_t slot = base + w;
                if (s->entries[slot].age && s->entries[slot].address == page_addr) {
                    hit = slot;
                    break;
                }
                if (s->entries[slot].age < s->entries[victim].age) victim = slot;
            }
        }
        if (hit < s->count) {
            memcpy(dst + offset, s->data + hit * s->page_size, s->page_size);
            s->entries[hit].age = ++s->clock;
            continue;
        }
        uint8_t *buffer = s->count ? s->data + victim * s->page_size : dst + offset;
        if (s->count) s->entries[victim].age = 0;
        const uint8_t prev_ro = s->source->device_flags.read_only;
        if (dev->device_flags.read_only) {
            s->source->device_flags.read_only = 1;
        }
        err = s->source->ops->read(s->source, buffer, s->page_size, page_addr, s->page_size);
        s->source->device_flags.read_only = prev_ro;
        if (err != ESP_OK) {
            /* Uncorrectable ECC on read cannot recover via retries; latch as media error. */
            if (err == ESP_ERR_FLASH_BASE + DHARA_E_ECC) {
                (void)mutation_result(err);
            } else {
                atomic_store(&s_read_error, err);
            }
            invalidate(s);
            break;
        }
        if (s->count) {
            s->entries[victim] = (cache_entry_t){page_addr, ++s->clock};
            memcpy(dst + offset, buffer, s->page_size);
        }
    }
    xSemaphoreGive(s->lock);
    return err;
}
esp_err_t storage_blockdev_read_bg_ro(esp_blockdev_handle_t dev, uint8_t *dst,
                                      size_t capacity, uint64_t address, size_t size) {
    if (!dev || !dev->ops || dev->ops->read != read_pages || !dev->ctx) return ESP_ERR_INVALID_ARG;
    storage_blockdev_t *s = dev->ctx;
    if (!dst || capacity < size || !valid_range(dev, address, size)) return ESP_ERR_INVALID_ARG;
    xSemaphoreTake(s->lock, portMAX_DELAY);
    esp_err_t err = ESP_OK;
    for (size_t offset = 0; offset < size; offset += s->page_size) {
        const uint64_t page_addr = address + offset;
        if (s->has_pending_erase && page_addr == s->pending_erase_addr) {
            memset(dst + offset, 0xFF, s->page_size);
            continue;
        }
        size_t hit = s->count;
        if (s->count) {
            const size_t base = cache_set_index(page_addr / s->page_size, s->sets) * s->ways;
            for (size_t w = 0; w < s->ways; ++w) {
                const size_t slot = base + w;
                if (s->entries[slot].age && s->entries[slot].address == page_addr) {
                    hit = slot;
                    break;
                }
            }
        }
        if (hit < s->count) {
            memcpy(dst + offset, s->data + hit * s->page_size, s->page_size);
            continue;
        }
        /* Read directly into caller buffer without polluting the hot read cache or
         * toggling shared dev->device_flags.read_only; s->lock serializes s->source. */
        const uint8_t prev_ro = s->source->device_flags.read_only;
        s->source->device_flags.read_only = 1;
        err = s->source->ops->read(s->source, dst + offset, s->page_size, page_addr, s->page_size);
        s->source->device_flags.read_only = prev_ro;
        if (err != ESP_OK) {
            break;
        }
    }
    xSemaphoreGive(s->lock);
    return err;
}
/* Write-through only. Invalidate the affected pages BEFORE forwarding. Errors
 * and sync drop all cached pages so verification after persistence
 * starts with fresh media reads. No write result is inserted into this cache. */
static bool is_readonly_ioctl(uint8_t command) {
    return command == ESP_BLOCKDEV_CMD_GET_NAND_FLASH_INFO ||
           command == ESP_BLOCKDEV_CMD_GET_BAD_BLOCKS_COUNT ||
           command == ESP_BLOCKDEV_CMD_GET_ECC_STATS;
}
static bool range_covers_page(uint64_t start, size_t len, uint64_t page_addr, size_t page_size) {
    return len >= page_size && page_addr >= start && page_addr - start <= len - page_size;
}
static esp_err_t write_pages(esp_blockdev_handle_t dev, const uint8_t *src, uint64_t address, size_t size) {
    storage_blockdev_t *s = dev->ctx;
    if (!src || !valid_range(dev, address, size)) return ESP_ERR_INVALID_ARG;
    atomic_fetch_add_explicit(&s_fg_activity, 1U, memory_order_relaxed);
    xSemaphoreTake(s->lock, portMAX_DELAY);
    if (!s->source->ops->write || dev->device_flags.read_only || s->source->device_flags.read_only) {
        xSemaphoreGive(s->lock);
        return ESP_ERR_NOT_SUPPORTED;
    }
    atomic_fetch_add(&s_generation, 1);
    invalidate_range(s, address, size);
    bool covered = false;
    esp_err_t err = ESP_OK;
    if (s->has_pending_erase) {
        /* Coalesce erase+overwrite on the same page to skip the redundant Dhara trim. */
        if (range_covers_page(address, size, s->pending_erase_addr, s->page_size)) {
            covered = true;
        } else {
            err = flush_pending_erase(s);
        }
    }
    if (err == ESP_OK) {
        if (covered && size > s->page_size) {
            /* Write page-by-page so a later page failure never leaves pending_erase masking new data. */
            for (size_t offset = 0; offset < size; offset += s->page_size) {
                const uint64_t page_addr = address + offset;
                err = mutation_result(s->source->ops->write(s->source, src + offset, page_addr, s->page_size));
                if (err != ESP_OK) {
                    invalidate(s);
                    break;
                }
                if (s->has_pending_erase && page_addr == s->pending_erase_addr) {
                    s->has_pending_erase = false;
                }
            }
        } else {
            err = mutation_result(s->source->ops->write(s->source, src, address, size));
            if (err == ESP_OK) {
                if (covered) {
                    s->has_pending_erase = false;
                }
            } else {
                invalidate(s);
            }
        }
    }
    xSemaphoreGive(s->lock);
    return err;
}
static esp_err_t erase_pages(esp_blockdev_handle_t dev, uint64_t address, size_t size) {
    storage_blockdev_t *s = dev->ctx;
    if (!valid_range(dev, address, size)) return ESP_ERR_INVALID_ARG;
    atomic_fetch_add_explicit(&s_fg_activity, 1U, memory_order_relaxed);
    xSemaphoreTake(s->lock, portMAX_DELAY);
    if (!s->source->ops->erase || dev->device_flags.read_only || s->source->device_flags.read_only) {
        xSemaphoreGive(s->lock);
        return ESP_ERR_NOT_SUPPORTED;
    }
    atomic_fetch_add(&s_generation, 1);
    invalidate_range(s, address, size);
    esp_err_t err = ESP_OK;
    if (size == s->page_size) {
        if (s->has_pending_erase && s->pending_erase_addr != address) {
            err = flush_pending_erase(s);
        }
        if (err == ESP_OK) {
            s->pending_erase_addr = address;
            s->has_pending_erase = true;
        }
    } else {
        bool covered = false;
        if (s->has_pending_erase) {
            if (range_covers_page(address, size, s->pending_erase_addr, s->page_size)) {
                covered = true;
            } else {
                err = flush_pending_erase(s);
            }
        }
        if (err == ESP_OK) {
            err = mutation_result(s->source->ops->erase(s->source, address, size));
            if (err == ESP_OK) {
                if (covered) {
                    s->has_pending_erase = false;
                }
            } else {
                invalidate(s);
            }
        }
    }
    xSemaphoreGive(s->lock);
    return err;
}
static esp_err_t sync_pages(esp_blockdev_handle_t dev) {
    storage_blockdev_t *s = dev->ctx;
    atomic_fetch_add_explicit(&s_fg_activity, 1U, memory_order_relaxed);
    xSemaphoreTake(s->lock, portMAX_DELAY);
    if (dev->device_flags.read_only || s->source->device_flags.read_only) {
        xSemaphoreGive(s->lock);
        return ESP_OK;
    }
    /* Write/erase paths already invalidate touched pages before forwarding; keep valid reads on success. */
    esp_err_t err = flush_pending_erase(s);
    if (err == ESP_OK) {
        err = s->source->ops->sync ? mutation_result(s->source->ops->sync(s->source)) : ESP_OK;
        if (err != ESP_OK) invalidate(s);
    }
    xSemaphoreGive(s->lock);
    return err;
}
static esp_err_t ioctl_pages(esp_blockdev_handle_t dev, const uint8_t command, void *args) {
    storage_blockdev_t *s = dev->ctx;
    atomic_fetch_add_explicit(&s_fg_activity, 1U, memory_order_relaxed);
    xSemaphoreTake(s->lock, portMAX_DELAY);
    if (is_readonly_ioctl(command)) {
        esp_err_t err = s->source->ops->ioctl ? s->source->ops->ioctl(s->source, command, args) : ESP_ERR_NOT_SUPPORTED;
        xSemaphoreGive(s->lock);
        return err;
    }
    if (!s->source->ops->ioctl || dev->device_flags.read_only || s->source->device_flags.read_only) {
        xSemaphoreGive(s->lock);
        return ESP_ERR_NOT_SUPPORTED;
    }
    atomic_fetch_add(&s_generation, 1);
    invalidate(s);
    bool covered = false;
    if (s->has_pending_erase && args &&
        (command == ESP_BLOCKDEV_CMD_MARK_DELETED || command == ESP_BLOCKDEV_CMD_ERASE_CONTENTS)) {
        const esp_blockdev_cmd_arg_erase_t *range = args;
        covered = range_covers_page(range->start_addr, range->erase_len, s->pending_erase_addr, s->page_size);
    }
    esp_err_t err = covered ? ESP_OK : flush_pending_erase(s);
    if (err == ESP_OK) {
        err = mutation_result(s->source->ops->ioctl(s->source, command, args));
        if (err == ESP_OK) {
            if (covered) {
                s->has_pending_erase = false;
            }
        } else {
            invalidate(s);
        }
    }
    xSemaphoreGive(s->lock);
    return err;
}
esp_err_t storage_blockdev_trim_bg(esp_blockdev_handle_t dev, uint64_t address,
                                   size_t size, uint32_t expected_gen) {
    if (!dev || !dev->ops || dev->ops->read != read_pages || !dev->ctx) return ESP_ERR_INVALID_ARG;
    if (!valid_range(dev, address, size)) return ESP_ERR_INVALID_ARG;
    storage_blockdev_t *s = dev->ctx;
    xSemaphoreTake(s->lock, portMAX_DELAY);
    if (!s->source->ops->erase || dev->device_flags.read_only || s->source->device_flags.read_only) {
        xSemaphoreGive(s->lock);
        return ESP_ERR_NOT_SUPPORTED;
    }
    if (atomic_load(&s_generation) != expected_gen) {
        xSemaphoreGive(s->lock);
        return ESP_ERR_INVALID_STATE;
    }
    invalidate_range(s, address, size);
    const bool covered = s->has_pending_erase &&
                         range_covers_page(address, size, s->pending_erase_addr, s->page_size);
    esp_err_t err = mutation_result(s->source->ops->erase(s->source, address, size));
    if (err == ESP_OK) {
        if (covered) {
            s->has_pending_erase = false;
        }
    } else {
        invalidate(s);
    }
    xSemaphoreGive(s->lock);
    return err;
}
esp_err_t storage_blockdev_sync_bg(esp_blockdev_handle_t dev, uint32_t expected_gen) {
    if (!dev || !dev->ops || dev->ops->read != read_pages || !dev->ctx) return ESP_ERR_INVALID_ARG;
    storage_blockdev_t *s = dev->ctx;
    xSemaphoreTake(s->lock, portMAX_DELAY);
    if (dev->device_flags.read_only || s->source->device_flags.read_only) {
        xSemaphoreGive(s->lock);
        return ESP_ERR_NOT_SUPPORTED;
    }
    if (atomic_load(&s_generation) != expected_gen) {
        xSemaphoreGive(s->lock);
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t err = flush_pending_erase(s);
    if (err == ESP_OK && s->source->ops->sync) {
        err = mutation_result(s->source->ops->sync(s->source));
        if (err != ESP_OK) {
            invalidate(s);
        }
    }
    xSemaphoreGive(s->lock);
    return err;
}
static esp_err_t release_pages(esp_blockdev_handle_t dev) {
    storage_blockdev_t *s = dev->ctx;
    /* The VFS owner must quiesce users before releasing; lock while flushing and syncing. */
    SemaphoreHandle_t lock = s->lock;
    if (lock) {
        xSemaphoreTake(lock, portMAX_DELAY);
    }
    (void)flush_pending_erase(s);
    if (!dev->device_flags.read_only && s->source->ops->sync) {
        (void)s->source->ops->sync(s->source);
    }
    /* Release source outside s->lock to avoid s->lock -> BSP s_lifecycle inversion. */
    esp_blockdev_handle_t source = s->source;
    free(s->entries);
    s->entries = NULL;
    free(s->data);
    s->data = NULL;
    if (s->owner && *s->owner == dev) *s->owner = NULL;
    if (lock) {
        s->lock = NULL;
        xSemaphoreGive(lock);
        vSemaphoreDelete(lock);
    }
    free(s);
    s = NULL;
    return source->ops->release(source);
}
static const esp_blockdev_ops_t ops = {
    .read = read_pages, .write = write_pages, .erase = erase_pages,
    .sync = sync_pages, .ioctl = ioctl_pages, .release = release_pages,
};
esp_err_t storage_blockdev_wrap(esp_blockdev_handle_t source, size_t cache_bytes,
                                esp_blockdev_handle_t *out) {
    if (!source || !out || !source->ops || !source->ops->read || !source->ops->release ||
        !source->geometry.read_size) return ESP_ERR_INVALID_ARG;
    *out = NULL;
    atomic_store(&s_media_error, ESP_OK);
    storage_blockdev_t *s = heap_caps_calloc(1, sizeof(*s), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!s) return ESP_ERR_NO_MEM;
    s->lock = xSemaphoreCreateMutex();
    if (!s->lock) { free(s); return ESP_ERR_NO_MEM; }
    s->source = source;
    s->owner = out;
    s->page_size = source->geometry.read_size;
    size_t raw_slots = cache_bytes / s->page_size;
    if (raw_slots >= CACHE_WAYS) {
        size_t sets = 1U;
        const size_t max_sets = raw_slots / CACHE_WAYS;
        while ((sets << 1) <= max_sets) sets <<= 1;
        s->sets = sets;
        s->ways = CACHE_WAYS;
        s->count = sets * CACHE_WAYS;
    } else if (raw_slots > 0) {
        s->sets = 1U;
        s->ways = raw_slots;
        s->count = raw_slots;
    }
    if (s->count) {
        s->entries = heap_caps_calloc(s->count, sizeof(*s->entries), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!s->entries) {
            s->entries = heap_caps_calloc(s->count, sizeof(*s->entries), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        }
        s->data = heap_caps_malloc(s->count * s->page_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!s->entries || !s->data) {
            free(s->entries); free(s->data);
            s->entries = NULL; s->data = NULL; s->count = 0; s->sets = 0; s->ways = 0;
            ESP_LOGW("mosaico_nand_storage", "NAND read cache allocation failed; using uncached reads");
        }
    }
    s->device = *source;
    s->device.ctx = s;
    s->device.ops = &ops;
    *out = &s->device;
    ESP_LOGI("mosaico_nand_storage", "NAND logical read cache: page=%u slots=%u psram_bytes=%u",
             (unsigned)s->page_size, (unsigned)s->count, (unsigned)(s->count * s->page_size));
    return ESP_OK;
}
