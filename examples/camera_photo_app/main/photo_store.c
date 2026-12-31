/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include "photo_store.h"

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bsp/esp_mosaico.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_rom_crc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "sdkconfig.h"
#include "spi_nand_flash.h"

static const char *TAG = "photo_store";

#define PHOTO_CATALOG_MAGIC   0x50484F54U /* 'PHOT' */
#define PHOTO_CATALOG_VERSION 1U

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t version;
    uint16_t photo_count;
    uint32_t next_serial;
    uint32_t data_cursor_page;
    uint32_t reserved;
    uint32_t crc32;
} photo_catalog_header_t;

typedef struct __attribute__((packed)) {
    uint32_t serial;
    uint32_t size_bytes;
    uint32_t start_page;
    uint32_t page_count;
    char filename[16];
} photo_catalog_entry_t;

typedef struct {
    spi_nand_flash_device_t *flash;
    SemaphoreHandle_t lock;
    uint8_t *page_buf;
    uint8_t *catalog_buf;
    uint32_t page_size;
    uint32_t nand_page_count;
    uint32_t catalog_page;
    uint32_t catalog_pages;
    uint32_t data_start_page;
    uint32_t data_end_page;
    photo_catalog_header_t header;
    photo_catalog_entry_t entries[CONFIG_CAMERA_PHOTO_MAX_COUNT];
} photo_store_context_t;

static photo_store_context_t s_store;

_Static_assert(CONFIG_CAMERA_PHOTO_MAX_COUNT > 0 && CONFIG_CAMERA_PHOTO_MAX_COUNT <= UINT16_MAX,
               "CONFIG_CAMERA_PHOTO_MAX_COUNT must fit in uint16_t");

static uint32_t pages_for_size(uint32_t size_bytes)
{
    if (size_bytes == 0U) {
        return 0U;
    }
    return ((size_bytes - 1U) / s_store.page_size) + 1U;
}

static uint32_t catalog_crc(const photo_catalog_header_t *header,
                            const photo_catalog_entry_t *entries,
                            uint16_t count)
{
    photo_catalog_header_t tmp = *header;
    tmp.crc32 = 0;
    uint32_t crc = esp_rom_crc32_le(0, (const uint8_t *)&tmp, sizeof(tmp));
    if (count > 0) {
        crc = esp_rom_crc32_le(crc, (const uint8_t *)entries,
                               count * sizeof(photo_catalog_entry_t));
    }
    return crc;
}

static uint32_t compute_cursor_locked(void)
{
    uint32_t cursor = s_store.data_start_page;
    for (uint32_t i = 0; i < s_store.header.photo_count; ++i) {
        const photo_catalog_entry_t *entry = &s_store.entries[i];
        const uint32_t end_plus_one = entry->start_page + entry->page_count;
        if (end_plus_one > cursor) {
            cursor = end_plus_one;
        }
    }
    return cursor;
}

static bool range_overlaps_entry(uint32_t start, uint32_t count, const photo_catalog_entry_t *entry)
{
    const uint32_t end = start + count - 1U;
    const uint32_t e_end = entry->start_page + entry->page_count - 1U;
    return !(end < entry->start_page || start > e_end);
}

static bool find_free_range_locked(uint32_t page_count, uint32_t *out_start)
{
    if (!out_start || page_count == 0U || s_store.data_start_page > s_store.data_end_page) {
        return false;
    }

    /* Prefer appending at the current cursor to keep sequential writes fast. */
    const uint32_t tail = s_store.header.data_cursor_page;
    if (tail >= s_store.data_start_page && tail <= s_store.data_end_page &&
        page_count - 1U <= s_store.data_end_page - tail) {
        *out_start = tail;
        return true;
    }

    /* Fall back to first-fit reuse across gaps left by deleted photos. */
    uint32_t cand = s_store.data_start_page;
    while (cand <= s_store.data_end_page && page_count - 1U <= s_store.data_end_page - cand) {
        bool overlapped = false;
        for (uint32_t i = 0; i < s_store.header.photo_count; ++i) {
            const photo_catalog_entry_t *entry = &s_store.entries[i];
            if (range_overlaps_entry(cand, page_count, entry)) {
                const uint32_t next = entry->start_page + entry->page_count;
                cand = (next > cand) ? next : (cand + 1U);
                overlapped = true;
                break;
            }
        }
        if (!overlapped) {
            *out_start = cand;
            return true;
        }
    }
    return false;
}

static void trim_pages_best_effort_locked(uint32_t start_page, uint32_t page_count)
{
    esp_err_t first_err = ESP_OK;
    for (uint32_t i = 0; i < page_count; ++i) {
        esp_err_t ret = spi_nand_flash_trim(s_store.flash, start_page + i);
        if (ret != ESP_OK && first_err == ESP_OK) {
            first_err = ret;
        }
    }
    if (first_err == ESP_OK) {
        first_err = spi_nand_flash_sync(s_store.flash);
    }
    if (first_err != ESP_OK) {
        ESP_LOGW(TAG, "trim pages [%" PRIu32 ", %" PRIu32 "] failed: %s",
                 start_page, start_page + page_count - 1U, esp_err_to_name(first_err));
    }
}

static esp_err_t catalog_write_locked(void)
{
    const size_t total_buf_bytes = (size_t)s_store.catalog_pages * s_store.page_size;
    memset(s_store.catalog_buf, 0xFF, total_buf_bytes);
    photo_catalog_header_t *hdr = (photo_catalog_header_t *)s_store.catalog_buf;
    *hdr = s_store.header;
    hdr->crc32 = 0;
    hdr->crc32 = catalog_crc(hdr, s_store.entries, hdr->photo_count);

    photo_catalog_entry_t *dst =
        (photo_catalog_entry_t *)(s_store.catalog_buf + sizeof(*hdr));
    memcpy(dst, s_store.entries,
           hdr->photo_count * sizeof(photo_catalog_entry_t));

    const uint32_t used_bytes =
        (uint32_t)(sizeof(*hdr) + hdr->photo_count * sizeof(photo_catalog_entry_t));
    const uint32_t needed_pages = pages_for_size(used_bytes);
    /* Write trailing entry pages first so page 0 (header + CRC) commits last. */
    for (uint32_t p = needed_pages; p > 0; --p) {
        const uint32_t idx = p - 1U;
        esp_err_t ret = spi_nand_flash_write_page(
            s_store.flash, s_store.catalog_buf + (size_t)idx * s_store.page_size,
            s_store.catalog_page + idx);
        if (ret != ESP_OK) {
            return ret;
        }
    }
    return spi_nand_flash_sync(s_store.flash);
}

static bool ranges_overlap(uint32_t s1, uint32_t c1, uint32_t s2, uint32_t c2)
{
    const uint32_t e1 = s1 + c1 - 1U;
    const uint32_t e2 = s2 + c2 - 1U;
    return !(e1 < s2 || s1 > e2);
}

static bool catalog_is_valid(const photo_catalog_header_t *header,
                             const photo_catalog_entry_t *entries)
{
    if (header->magic != PHOTO_CATALOG_MAGIC ||
        header->version != PHOTO_CATALOG_VERSION ||
        header->photo_count > CONFIG_CAMERA_PHOTO_MAX_COUNT) {
        return false;
    }
    for (uint32_t i = 0; i < header->photo_count; ++i) {
        const photo_catalog_entry_t *entry = &entries[i];
        if (entry->page_count == 0U ||
            entry->page_count != pages_for_size(entry->size_bytes) ||
            entry->start_page < s_store.catalog_page + 1U ||
            entry->start_page > s_store.data_end_page ||
            entry->page_count - 1U > s_store.data_end_page - entry->start_page ||
            memchr(entry->filename, '\0', sizeof(entry->filename)) == NULL) {
            return false;
        }
        for (uint32_t j = 0; j < i; ++j) {
            const photo_catalog_entry_t *other = &entries[j];
            if (ranges_overlap(entry->start_page, entry->page_count,
                               other->start_page, other->page_count)) {
                return false;
            }
        }
    }
    const uint32_t stored = header->crc32;
    photo_catalog_header_t tmp = *header;
    tmp.crc32 = 0;
    const uint32_t calc = catalog_crc(&tmp, entries, header->photo_count);
    return stored == calc;
}

static void catalog_reset_locked(void)
{
    memset(&s_store.header, 0, sizeof(s_store.header));
    memset(s_store.entries, 0, sizeof(s_store.entries));
    s_store.header.magic = PHOTO_CATALOG_MAGIC;
    s_store.header.version = PHOTO_CATALOG_VERSION;
    s_store.header.photo_count = 0;
    s_store.header.next_serial = 1;
    s_store.header.data_cursor_page = s_store.data_start_page;
}

static bool find_migration_range_locked(uint32_t page_count,
                                        const uint32_t *new_starts,
                                        uint32_t current_idx,
                                        uint32_t *out_start)
{
    if (!out_start || page_count == 0U || s_store.data_start_page > s_store.data_end_page) {
        return false;
    }

    /* Find a destination disjoint from both original and newly allocated ranges. */
    uint32_t cand = s_store.data_start_page;
    while (cand <= s_store.data_end_page && page_count - 1U <= s_store.data_end_page - cand) {
        bool overlapped = false;
        for (uint32_t i = 0; i < s_store.header.photo_count; ++i) {
            const photo_catalog_entry_t *entry = &s_store.entries[i];
            if (ranges_overlap(cand, page_count, entry->start_page, entry->page_count)) {
                const uint32_t next = entry->start_page + entry->page_count;
                cand = (next > cand) ? next : (cand + 1U);
                overlapped = true;
                break;
            }
            if (i < current_idx && new_starts[i] != 0U &&
                ranges_overlap(cand, page_count, new_starts[i], entry->page_count)) {
                const uint32_t next = new_starts[i] + entry->page_count;
                cand = (next > cand) ? next : (cand + 1U);
                overlapped = true;
                break;
            }
        }
        if (!overlapped) {
            *out_start = cand;
            return true;
        }
    }
    return false;
}

static esp_err_t migrate_legacy_catalog_entries_locked(void)
{
    const uint32_t count = s_store.header.photo_count;
    bool has_legacy = false;
    for (uint32_t i = 0; i < count; ++i) {
        if (s_store.entries[i].start_page < s_store.data_start_page) {
            has_legacy = true;
            break;
        }
    }
    if (!has_legacy) {
        return ESP_OK;
    }

    uint32_t *new_starts = calloc(count, sizeof(uint32_t));
    uint32_t *old_starts = calloc(count, sizeof(uint32_t));
    if (!new_starts || !old_starts) {
        free(new_starts);
        new_starts = NULL;
        free(old_starts);
        old_starts = NULL;
        return ESP_ERR_NO_MEM;
    }

    esp_err_t ret = ESP_OK;
    for (uint32_t i = 0; i < count; ++i) {
        const photo_catalog_entry_t *entry = &s_store.entries[i];
        old_starts[i] = entry->start_page;
        if (entry->start_page >= s_store.data_start_page) {
            continue;
        }
        /* Copy legacy data without mutating s_store.entries until catalog commits. */
        uint32_t new_start = 0;
        if (!find_migration_range_locked(entry->page_count, new_starts, i, &new_start)) {
            ESP_LOGE(TAG, "no space to migrate legacy photo %s", entry->filename);
            ret = ESP_ERR_NO_MEM;
            goto cleanup;
        }
        for (uint32_t p = 0; p < entry->page_count; ++p) {
            ret = spi_nand_flash_read_page(s_store.flash, s_store.page_buf, entry->start_page + p);
            if (ret != ESP_OK) {
                goto cleanup;
            }
            ret = spi_nand_flash_write_page(s_store.flash, s_store.page_buf, new_start + p);
            if (ret != ESP_OK) {
                goto cleanup;
            }
        }
        new_starts[i] = new_start;
    }

    ret = spi_nand_flash_sync(s_store.flash);
    if (ret != ESP_OK) {
        goto cleanup;
    }

    /* Commit migrated pointers before trimming any legacy pages. */
    for (uint32_t i = 0; i < count; ++i) {
        if (new_starts[i] != 0U) {
            s_store.entries[i].start_page = new_starts[i];
            ESP_LOGI(TAG, "Migrated %s from pages [%" PRIu32 ", %" PRIu32 "] to [%" PRIu32 ", %" PRIu32 "]",
                     s_store.entries[i].filename, old_starts[i],
                     old_starts[i] + s_store.entries[i].page_count - 1U,
                     new_starts[i], new_starts[i] + s_store.entries[i].page_count - 1U);
        }
    }
    s_store.header.data_cursor_page = compute_cursor_locked();
    ret = catalog_write_locked();
    if (ret != ESP_OK) {
        for (uint32_t i = 0; i < count; ++i) {
            s_store.entries[i].start_page = old_starts[i];
        }
        s_store.header.data_cursor_page = compute_cursor_locked();
        ESP_LOGE(TAG, "write migrated catalog failed: %s", esp_err_to_name(ret));
        goto cleanup;
    }

    const uint32_t used_bytes =
        (uint32_t)(sizeof(photo_catalog_header_t) + count * sizeof(photo_catalog_entry_t));
    const uint32_t needed_pages = pages_for_size(used_bytes);
    const uint32_t catalog_trim_start = s_store.catalog_page + needed_pages;
    if (catalog_trim_start < s_store.data_start_page) {
        trim_pages_best_effort_locked(catalog_trim_start, s_store.data_start_page - catalog_trim_start);
    }
    for (uint32_t i = 0; i < count; ++i) {
        if (new_starts[i] == 0U) {
            continue;
        }
        const uint32_t old_end = old_starts[i] + s_store.entries[i].page_count;
        if (old_end > s_store.data_start_page) {
            trim_pages_best_effort_locked(s_store.data_start_page, old_end - s_store.data_start_page);
        }
    }

cleanup:
    free(new_starts);
    new_starts = NULL;
    free(old_starts);
    old_starts = NULL;
    return ret;
}

static esp_err_t catalog_load_locked(void)
{
    for (uint32_t p = 0; p < s_store.catalog_pages; ++p) {
        esp_err_t ret = spi_nand_flash_read_page(
            s_store.flash, s_store.catalog_buf + (size_t)p * s_store.page_size,
            s_store.catalog_page + p);
        ESP_RETURN_ON_ERROR(ret, TAG, "read photo catalog page %" PRIu32 " failed", p);
    }

    const photo_catalog_header_t *hdr = (const photo_catalog_header_t *)s_store.catalog_buf;
    const photo_catalog_entry_t *entries =
        (const photo_catalog_entry_t *)(s_store.catalog_buf + sizeof(*hdr));

    if (!catalog_is_valid(hdr, entries)) {
        ESP_LOGW(TAG, "Photo catalog missing or invalid; creating a new catalog");
        catalog_reset_locked();
        return catalog_write_locked();
    }

    s_store.header = *hdr;
    memcpy(s_store.entries, entries,
           hdr->photo_count * sizeof(photo_catalog_entry_t));
    s_store.header.data_cursor_page = compute_cursor_locked();
    return migrate_legacy_catalog_entries_locked();
}

esp_err_t photo_store_init(void)
{
    ESP_RETURN_ON_FALSE(!s_store.flash, ESP_ERR_INVALID_STATE, TAG,
                        "photo store already initialized");

    esp_err_t ret = bsp_nand_flash_init(NULL, &s_store.flash);
    ESP_RETURN_ON_ERROR(ret, TAG, "initialize NAND flash failed");

    ret = spi_nand_flash_get_page_count(s_store.flash, &s_store.nand_page_count);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "get NAND page count failed: %s", esp_err_to_name(ret));
        bsp_nand_flash_deinit();
        s_store.flash = NULL;
        return ret;
    }

    ret = spi_nand_flash_get_page_size(s_store.flash, &s_store.page_size);
    if (ret != ESP_OK || s_store.page_size == 0U) {
        ESP_LOGE(TAG, "get NAND page size failed: %s", esp_err_to_name(ret));
        bsp_nand_flash_deinit();
        s_store.flash = NULL;
        return ret == ESP_OK ? ESP_ERR_INVALID_SIZE : ret;
    }

    const size_t catalog_bytes =
        sizeof(photo_catalog_header_t) +
        (size_t)CONFIG_CAMERA_PHOTO_MAX_COUNT * sizeof(photo_catalog_entry_t);
    s_store.catalog_page = CONFIG_CAMERA_PHOTO_NAND_START_PAGE;
    s_store.catalog_pages = pages_for_size((uint32_t)catalog_bytes);
    if (s_store.catalog_pages == 0U ||
        s_store.catalog_page >= s_store.nand_page_count ||
        s_store.catalog_pages >= s_store.nand_page_count - s_store.catalog_page) {
        ESP_LOGE(TAG, "NAND start page leaves no room for catalog and photo data");
        bsp_nand_flash_deinit();
        s_store.flash = NULL;
        return ESP_ERR_INVALID_SIZE;
    }
    s_store.data_start_page = s_store.catalog_page + s_store.catalog_pages;
    s_store.data_end_page = s_store.nand_page_count - 1U;

    s_store.page_buf = malloc(s_store.page_size);
    s_store.catalog_buf = malloc((size_t)s_store.catalog_pages * s_store.page_size);
    if (!s_store.page_buf || !s_store.catalog_buf) {
        free(s_store.catalog_buf);
        s_store.catalog_buf = NULL;
        free(s_store.page_buf);
        s_store.page_buf = NULL;
        bsp_nand_flash_deinit();
        s_store.flash = NULL;
        return ESP_ERR_NO_MEM;
    }

    s_store.lock = xSemaphoreCreateMutex();
    if (!s_store.lock) {
        free(s_store.catalog_buf);
        s_store.catalog_buf = NULL;
        free(s_store.page_buf);
        s_store.page_buf = NULL;
        bsp_nand_flash_deinit();
        s_store.flash = NULL;
        return ESP_ERR_NO_MEM;
    }

    xSemaphoreTake(s_store.lock, portMAX_DELAY);
    ret = catalog_load_locked();
    xSemaphoreGive(s_store.lock);
    if (ret != ESP_OK) {
        photo_store_deinit();
        return ret;
    }

    ESP_LOGI(TAG,
             "Photo store ready: catalog_pages=[%" PRIu32 ", %" PRIu32 "], data_pages=[%" PRIu32 ", %" PRIu32 "], "
             "page_size=%" PRIu32 ", photos=%u, next=%04" PRIu32 ".jpg",
             s_store.catalog_page, s_store.catalog_page + s_store.catalog_pages - 1U,
             s_store.data_start_page, s_store.data_end_page,
             s_store.page_size, s_store.header.photo_count,
             s_store.header.next_serial);
    return ESP_OK;
}

void photo_store_deinit(void)
{
    if (s_store.lock) {
        vSemaphoreDelete(s_store.lock);
        s_store.lock = NULL;
    }
    free(s_store.catalog_buf);
    s_store.catalog_buf = NULL;
    free(s_store.page_buf);
    s_store.page_buf = NULL;
    if (s_store.flash) {
        bsp_nand_flash_deinit();
        s_store.flash = NULL;
    }
    memset(&s_store, 0, sizeof(s_store));
}

uint32_t photo_store_get_count(void)
{
    if (!s_store.flash || !s_store.lock) {
        return 0;
    }
    xSemaphoreTake(s_store.lock, portMAX_DELAY);
    const uint32_t count = s_store.header.photo_count;
    xSemaphoreGive(s_store.lock);
    return count;
}

esp_err_t photo_store_get_info(uint32_t index, photo_store_info_t *out_info)
{
    ESP_RETURN_ON_FALSE(out_info, ESP_ERR_INVALID_ARG, TAG, "output is null");
    ESP_RETURN_ON_FALSE(s_store.flash && s_store.lock, ESP_ERR_INVALID_STATE, TAG,
                        "photo store is not initialized");

    xSemaphoreTake(s_store.lock, portMAX_DELAY);
    if (index >= s_store.header.photo_count) {
        xSemaphoreGive(s_store.lock);
        return ESP_ERR_NOT_FOUND;
    }
    const photo_catalog_entry_t *entry = &s_store.entries[index];
    out_info->serial = entry->serial;
    out_info->size_bytes = entry->size_bytes;
    strlcpy(out_info->filename, entry->filename, sizeof(out_info->filename));
    xSemaphoreGive(s_store.lock);
    return ESP_OK;
}

esp_err_t photo_store_save_jpeg(const uint8_t *jpeg_data, size_t jpeg_size,
                                photo_store_info_t *out_info)
{
    ESP_RETURN_ON_FALSE(jpeg_data && jpeg_size > 0 && jpeg_size <= UINT32_MAX, ESP_ERR_INVALID_ARG, TAG,
                        "invalid JPEG buffer");
    ESP_RETURN_ON_FALSE(s_store.flash && s_store.lock, ESP_ERR_INVALID_STATE, TAG,
                        "photo store is not initialized");

    xSemaphoreTake(s_store.lock, portMAX_DELAY);

    esp_err_t ret = ESP_OK;
    if (s_store.header.photo_count >= CONFIG_CAMERA_PHOTO_MAX_COUNT) {
        ret = ESP_ERR_NO_MEM;
        goto exit;
    }

    const uint32_t page_count = pages_for_size((uint32_t)jpeg_size);
    uint32_t start_page = 0;
    if (!find_free_range_locked(page_count, &start_page)) {
        ESP_LOGE(TAG, "NAND photo region is full");
        ret = ESP_ERR_NO_MEM;
        goto exit;
    }

    for (uint32_t page_idx = 0; page_idx < page_count; ++page_idx) {
        memset(s_store.page_buf, 0xFF, s_store.page_size);
        const size_t offset = page_idx * s_store.page_size;
        const size_t copy_size =
            (jpeg_size - offset >= s_store.page_size)
                ? s_store.page_size
                : (jpeg_size - offset);
        memcpy(s_store.page_buf, jpeg_data + offset, copy_size);

        ret = spi_nand_flash_write_page(
            s_store.flash, s_store.page_buf, start_page + page_idx);
        if (ret != ESP_OK) {
            trim_pages_best_effort_locked(start_page, page_idx + 1U);
            goto exit;
        }
    }

    ret = spi_nand_flash_sync(s_store.flash);
    if (ret != ESP_OK) {
        trim_pages_best_effort_locked(start_page, page_count);
        goto exit;
    }

    const uint16_t prev_count = s_store.header.photo_count;
    const uint32_t prev_serial = s_store.header.next_serial;
    const uint32_t prev_cursor = s_store.header.data_cursor_page;
    photo_catalog_entry_t *entry = &s_store.entries[prev_count];
    entry->serial = prev_serial;
    entry->size_bytes = (uint32_t)jpeg_size;
    entry->start_page = start_page;
    entry->page_count = page_count;
    snprintf(entry->filename, sizeof(entry->filename), "%04" PRIu32 ".jpg",
             entry->serial);

    s_store.header.photo_count = prev_count + 1U;
    s_store.header.next_serial = prev_serial + 1U;
    s_store.header.data_cursor_page = compute_cursor_locked();

    ret = catalog_write_locked();
    if (ret != ESP_OK) {
        s_store.header.photo_count = prev_count;
        s_store.header.next_serial = prev_serial;
        s_store.header.data_cursor_page = prev_cursor;
        trim_pages_best_effort_locked(start_page, page_count);
        goto exit;
    }

    if (out_info) {
        out_info->serial = entry->serial;
        out_info->size_bytes = entry->size_bytes;
        strlcpy(out_info->filename, entry->filename, sizeof(out_info->filename));
    }

    ESP_LOGI(TAG, "Saved %s (%u bytes, pages=%" PRIu32 "-%" PRIu32 ")",
             entry->filename, (unsigned)jpeg_size, start_page,
             start_page + page_count - 1U);

exit:
    xSemaphoreGive(s_store.lock);
    return ret;
}

esp_err_t photo_store_load_jpeg(uint32_t index, uint8_t *buffer, size_t buffer_size,
                                size_t *out_size)
{
    ESP_RETURN_ON_FALSE(buffer && out_size, ESP_ERR_INVALID_ARG, TAG,
                        "output buffers are null");
    ESP_RETURN_ON_FALSE(s_store.flash && s_store.lock, ESP_ERR_INVALID_STATE, TAG,
                        "photo store is not initialized");

    xSemaphoreTake(s_store.lock, portMAX_DELAY);
    if (index >= s_store.header.photo_count) {
        xSemaphoreGive(s_store.lock);
        return ESP_ERR_NOT_FOUND;
    }

    const photo_catalog_entry_t entry = s_store.entries[index];
    if (entry.size_bytes > buffer_size) {
        xSemaphoreGive(s_store.lock);
        return ESP_ERR_INVALID_SIZE;
    }

    esp_err_t ret = ESP_OK;
    for (uint32_t page_idx = 0; page_idx < entry.page_count; ++page_idx) {
        ret = spi_nand_flash_read_page(
            s_store.flash, s_store.page_buf, entry.start_page + page_idx);
        if (ret != ESP_OK) {
            break;
        }

        const size_t offset = page_idx * s_store.page_size;
        const size_t copy_size =
            (entry.size_bytes - offset >= s_store.page_size)
                ? s_store.page_size
                : (entry.size_bytes - offset);
        memcpy(buffer + offset, s_store.page_buf, copy_size);
    }

    if (ret == ESP_OK) {
        *out_size = entry.size_bytes;
    }

    xSemaphoreGive(s_store.lock);
    return ret;
}

esp_err_t photo_store_delete(uint32_t index)
{
    ESP_RETURN_ON_FALSE(s_store.flash && s_store.lock, ESP_ERR_INVALID_STATE, TAG,
                        "photo store is not initialized");

    xSemaphoreTake(s_store.lock, portMAX_DELAY);
    if (index >= s_store.header.photo_count) {
        xSemaphoreGive(s_store.lock);
        return ESP_ERR_NOT_FOUND;
    }

    const photo_catalog_entry_t deleted = s_store.entries[index];
    const uint32_t prev_cursor = s_store.header.data_cursor_page;
    const uint32_t remaining = s_store.header.photo_count - index - 1U;
    if (remaining > 0) {
        memmove(&s_store.entries[index], &s_store.entries[index + 1U],
                remaining * sizeof(photo_catalog_entry_t));
    }
    s_store.header.photo_count--;
    s_store.header.data_cursor_page = compute_cursor_locked();

    esp_err_t ret = catalog_write_locked();
    if (ret != ESP_OK) {
        if (remaining > 0) {
            memmove(&s_store.entries[index + 1U], &s_store.entries[index],
                    remaining * sizeof(photo_catalog_entry_t));
        }
        s_store.entries[index] = deleted;
        s_store.header.photo_count++;
        s_store.header.data_cursor_page = prev_cursor;
        xSemaphoreGive(s_store.lock);
        return ret;
    }

    trim_pages_best_effort_locked(deleted.start_page, deleted.page_count);
    ESP_LOGI(TAG, "Deleted %s, remaining photos=%u", deleted.filename,
             s_store.header.photo_count);

    xSemaphoreGive(s_store.lock);
    return ESP_OK;
}
