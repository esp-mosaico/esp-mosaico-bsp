/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */
#include "storage_volume.h"
#include "esp_log.h"
#include "esp_nand_blockdev.h"
#include <inttypes.h>
#include <limits.h>

/* NAND parts guarantee at least 98% valid blocks over their life. */
#define STORAGE_VOLUME_BAD_BLOCK_DIVISOR 50U

/* This probe is unmounted before the VFS takes ownership. Its callbacks cannot
 * write, erase or repair media, including after a damaged superblock. */
#define ESP_LITTLEFS_RAW_API
#include "lfs.h"

static const char *TAG = "mosaico_nand_storage";

typedef struct {
    esp_blockdev_handle_t source;
    bool out_of_bounds;
    uint32_t oob_block;
    uint64_t oob_address;
} probe_context_t;

static int probe_read(const struct lfs_config *config, lfs_block_t block,
                      lfs_off_t offset, void *buffer, lfs_size_t size)
{
    probe_context_t *probe = config->context;
    esp_blockdev_handle_t source = probe->source;
    const uint64_t address = (uint64_t)block * config->block_size + offset;
    if (offset > config->block_size || size > config->block_size - offset ||
        address > source->geometry.disk_size || size > source->geometry.disk_size - address) {
        /* Latch the first out-of-bounds read so mount failure reports geometry shrink explicitly. */
        if (!probe->out_of_bounds) {
            probe->out_of_bounds = true;
            probe->oob_block = (uint32_t)block;
            probe->oob_address = address;
        }
        return LFS_ERR_IO;
    }
    return source->ops->read(source, buffer, size, address, size) == ESP_OK ? 0 : LFS_ERR_IO;
}
static int probe_write(const struct lfs_config *config, lfs_block_t block,
                       lfs_off_t offset, const void *buffer, lfs_size_t size)
{
    (void)config; (void)block; (void)offset; (void)buffer; (void)size;
    return LFS_ERR_IO;
}
static int probe_erase(const struct lfs_config *config, lfs_block_t block)
{
    (void)config; (void)block;
    return LFS_ERR_IO;
}
static int probe_sync(const struct lfs_config *config)
{
    (void)config;
    return 0;
}
esp_err_t storage_volume_size(esp_blockdev_handle_t source, uint64_t *bytes)
{
    if (!source || !bytes || !source->ops || !source->ops->read)
        return ESP_ERR_INVALID_ARG;
    *bytes = 0;
    const size_t page = source->geometry.read_size;
    if (page < 128 || page > UINT32_MAX || (page & (page - 1)) ||
        source->geometry.write_size != page || source->geometry.erase_size != page ||
        !source->geometry.disk_size || source->geometry.disk_size % page)
        return ESP_ERR_INVALID_ARG;
    probe_context_t probe = {.source = source};
    const struct lfs_config config = {
        .context = &probe, .read = probe_read, .prog = probe_write,
        .erase = probe_erase, .sync = probe_sync,
        .read_size = page, .prog_size = page, .block_size = page,
        .block_count = 0, /* Read the original size from the superblock. */
        .cache_size = page, .lookahead_size = 16, .block_cycles = -1,
    };
    const uint8_t prev_ro = source->device_flags.read_only;
    source->device_flags.read_only = 1;
    lfs_t fs = {0};
    int result = lfs_mount(&fs, &config);
    if (result) {
        source->device_flags.read_only = prev_ro;
        if (probe.out_of_bounds) {
            ESP_LOGE(TAG, "NAND volume probe out of bounds: block=%" PRIu32 " addr=%llu available=%llu (lfs_err=%d)",
                     probe.oob_block, (unsigned long long)probe.oob_address,
                     (unsigned long long)source->geometry.disk_size, result);
            return ESP_ERR_INVALID_SIZE;
        }
        ESP_LOGE(TAG, "NAND volume probe mount failed: lfs_err=%d available=%llu",
                 result, (unsigned long long)source->geometry.disk_size);
        return result == LFS_ERR_NOMEM ? ESP_ERR_NO_MEM : ESP_FAIL;
    }
    struct lfs_fsinfo info;
    result = lfs_fs_stat(&fs, &info);
    const int unmount = lfs_unmount(&fs);
    source->device_flags.read_only = prev_ro;
    if (result || unmount) return ESP_FAIL;
    const uint64_t stored = (uint64_t)info.block_count * info.block_size;
    if (!info.block_count || info.block_size != page || stored > source->geometry.disk_size) {
        ESP_LOGE(TAG, "NAND volume exceeds available geometry: stored=%llu available=%llu",
                 (unsigned long long)stored, (unsigned long long)source->geometry.disk_size);
        return ESP_ERR_INVALID_SIZE;
    }
    /* New volumes leave the bad-block reserve unmapped, so a smaller volume is expected. */
    if (stored != source->geometry.disk_size)
        ESP_LOGD(TAG, "Keeping NAND volume geometry: stored=%llu available=%llu",
                 (unsigned long long)stored, (unsigned long long)source->geometry.disk_size);
    *bytes = stored;
    return ESP_OK;
}

esp_err_t storage_volume_format_size(esp_blockdev_handle_t source, uint64_t *bytes)
{
    if (!source || !bytes || !source->ops || !source->ops->ioctl)
        return ESP_ERR_INVALID_ARG;
    *bytes = 0;
    esp_blockdev_cmd_arg_nand_flash_info_t info = {0};
    esp_err_t err = source->ops->ioctl(source, ESP_BLOCKDEV_CMD_GET_NAND_FLASH_INFO, &info);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NAND geometry query failed: %s", esp_err_to_name(err));
        return err;
    }
    /* Each later bad block shrinks Dhara's capacity by less than one block of pages. */
    const uint64_t reserve = (uint64_t)(info.geometry.num_blocks / STORAGE_VOLUME_BAD_BLOCK_DIVISOR) * info.geometry.block_size;
    const size_t page = source->geometry.write_size;
    /* LittleFS needs at least the two superblock pages. */
    if (!page || !info.geometry.block_size || info.geometry.block_size % page || source->geometry.disk_size % page ||
        reserve + (uint64_t)page * 2U > source->geometry.disk_size) {
        ESP_LOGE(TAG, "NAND capacity cannot hold the bad-block reserve: capacity=%llu reserve=%llu",
                 (unsigned long long)source->geometry.disk_size, (unsigned long long)reserve);
        return ESP_ERR_INVALID_SIZE;
    }
    *bytes = source->geometry.disk_size - reserve;
    return ESP_OK;
}
