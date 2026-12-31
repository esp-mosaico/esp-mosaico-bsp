/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */
#include "mosaico_nand_storage.h"
#include "storage_blockdev.h"
#include "storage_prewarm.h"
#include "storage_volume.h"
#include "esp_littlefs.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include <stdatomic.h>

typedef struct {
    esp_blockdev_handle_t blockdev;
    storage_prewarm_t *prewarm;
    bool mounted;
    bool usage_valid;
    uint32_t usage_generation;
    uint64_t usage_total, usage_used;
} nand_storage_context_t;
static nand_storage_context_t s_nand_storage;
static portMUX_TYPE s_op_init_lock = portMUX_INITIALIZER_UNLOCKED;
static StaticSemaphore_t s_op_mutex_buf;
static SemaphoreHandle_t s_op_mutex;
static atomic_int s_nand_status = ESP_ERR_INVALID_STATE;
static atomic_int s_recoverability = MOSAICO_NAND_STORAGE_FORMAT_NOT_NEEDED;
static const char *TAG = "mosaico_nand_storage";

static bool begin_operation(void)
{
    if (!s_op_mutex) {
        taskENTER_CRITICAL(&s_op_init_lock);
        if (!s_op_mutex) {
            s_op_mutex = xSemaphoreCreateMutexStatic(&s_op_mutex_buf);
        }
        taskEXIT_CRITICAL(&s_op_init_lock);
    }
    return s_op_mutex && xSemaphoreTake(s_op_mutex, portMAX_DELAY) == pdTRUE;
}
static void end_operation(esp_err_t err)
{
    atomic_store(&s_nand_status, err == ESP_ERR_INVALID_STATE ? ESP_FAIL : err);
    xSemaphoreGive(s_op_mutex);
}
static void cleanup_partial(nand_storage_context_t *ctx)
{
    if (!ctx->mounted) {
        /* Clear even if VFS took ownership and nulled ctx->blockdev before failing. */
        bsp_nand_flash_set_sync_blockdev(NULL);
    }
    if (ctx->blockdev && !ctx->mounted) {
        /* The wrapper clears ctx->blockdev as part of release. */
        (void)ctx->blockdev->ops->release(ctx->blockdev);
    }
}

static esp_err_t ensure_mounted(nand_storage_context_t *ctx, bool format, const mosaico_nand_storage_config_t *config)
{
    if (ctx->mounted) {
        atomic_store(&s_recoverability, MOSAICO_NAND_STORAGE_FORMAT_NOT_NEEDED);
        return ESP_OK;
    }
    /* Until the filesystem has been read successfully, control, SPI and chip
     * initialization failures are not evidence that formatting can help. */
    atomic_store(&s_recoverability, MOSAICO_NAND_STORAGE_HARDWARE_OR_UNKNOWN);
    ctx->usage_valid = false;

    /* Clear stale sticky errors before starting a fresh init/mount attempt. */
    storage_blockdev_reset_errors();
    esp_blockdev_handle_t source = NULL;
    esp_err_t err = bsp_nand_flash_init_blockdev(&config->flash, &source);
    if (err != ESP_OK) return err;
    err = storage_blockdev_wrap(source, config->read_cache_bytes, &ctx->blockdev);
    if (err != ESP_OK) {
        (void)source->ops->release(source);
        return err;
    }
    bsp_nand_flash_set_sync_blockdev(ctx->blockdev);
    uint64_t volume_bytes = ctx->blockdev->geometry.disk_size;
    if (!format) {
        /* Preserve existing geometry during normal mounts. Explicit recovery
         * must also work when the old superblock cannot be read. */
        err = storage_volume_size(ctx->blockdev, &volume_bytes);
        if (err != ESP_OK) {
            const uint64_t min_volume = (uint64_t)ctx->blockdev->geometry.write_size * 2U;
            const bool too_small = ctx->blockdev->geometry.disk_size < min_volume;
            atomic_store(&s_recoverability,
                         storage_blockdev_media_error() != ESP_OK
                             ? MOSAICO_NAND_STORAGE_RECOVERABLE_FORMAT
                             : storage_blockdev_read_error() != ESP_OK
                                   ? MOSAICO_NAND_STORAGE_RETRYABLE_IO
                                   : (err == ESP_ERR_NO_MEM || too_small)
                                         ? MOSAICO_NAND_STORAGE_HARDWARE_OR_UNKNOWN
                                         : MOSAICO_NAND_STORAGE_RECOVERABLE_FORMAT);
            cleanup_partial(ctx);
            return err;
        }
    } else {
        err = storage_volume_format_size(ctx->blockdev, &volume_bytes);
        if (err != ESP_OK) {
            cleanup_partial(ctx);
            return err;
        }
    }
    /* Capture raw WL disk capacity before trimming to volume_bytes so full-device TRIM hits the O(1) fast-path. */
    const uint64_t full_disk_size = ctx->blockdev->geometry.disk_size;
    /* Dhara capacity can change as its bad-block estimate is restored. Keep
     * existing geometry unless the user requested a new filesystem. */
    ctx->blockdev->geometry.disk_size = volume_bytes;

    if (format) {
        esp_blockdev_cmd_arg_erase_t trim_all = {
            .start_addr = 0,
            .erase_len = (size_t)full_disk_size,
        };
        err = ctx->blockdev->ops->ioctl(ctx->blockdev, ESP_BLOCKDEV_CMD_MARK_DELETED, &trim_all);
        if (err == ESP_OK) err = esp_littlefs_format_blockdev(ctx->blockdev);
        if (err != ESP_OK) {
            const esp_err_t read_err = storage_blockdev_read_error();
            /* Do not latch media_error from a failed format as RECOVERABLE_FORMAT (prevents format loops). */
            storage_blockdev_reset_errors();
            atomic_store(&s_recoverability,
                         read_err != ESP_OK
                             ? MOSAICO_NAND_STORAGE_RETRYABLE_IO
                             : MOSAICO_NAND_STORAGE_HARDWARE_OR_UNKNOWN);
            cleanup_partial(ctx);
            return err;
        }
    }

    const esp_vfs_littlefs_conf_t mount_config = {
        .base_path = config->base_path,
        .blockdev = ctx->blockdev,
        .format_if_mount_failed = false,
        .read_only = false,
        .dont_mount = false,
        .grow_on_mount = false,
        .lookahead_size = 8192,
    };
    err = esp_vfs_littlefs_register(&mount_config);
    if (err != ESP_OK) {
        atomic_store(&s_recoverability,
                     storage_blockdev_media_error() != ESP_OK
                         ? MOSAICO_NAND_STORAGE_RECOVERABLE_FORMAT
                         : storage_blockdev_read_error() != ESP_OK
                               ? MOSAICO_NAND_STORAGE_RETRYABLE_IO
                               : err == ESP_ERR_NO_MEM
                                     ? MOSAICO_NAND_STORAGE_HARDWARE_OR_UNKNOWN
                                     : err == ESP_FAIL
                                           ? MOSAICO_NAND_STORAGE_RECOVERABLE_FORMAT
                                           : MOSAICO_NAND_STORAGE_HARDWARE_OR_UNKNOWN);
        /* The wrapper clears its owner slot when VFS releases it. Early
         * validation/allocation failures may leave ownership with us. */
        cleanup_partial(ctx);
        return err;
    }
    ctx->mounted = true;
    atomic_store(&s_recoverability, MOSAICO_NAND_STORAGE_FORMAT_NOT_NEEDED);

    esp_err_t pw_err = storage_prewarm_start(ctx->blockdev, &ctx->prewarm);
    if (pw_err != ESP_OK) {
        ESP_LOGW(TAG, "NAND lookahead pre-warm start failed (%s); using on-demand scan",
                 esp_err_to_name(pw_err));
    }

    ESP_LOGI(TAG, "NAND LittleFS mounted read-write");
    return ESP_OK;
}

static bool valid_config(const mosaico_nand_storage_config_t *config)
{
    return config->base_path && config->base_path[0] == '/';
}

esp_err_t mosaico_nand_storage_mount(const mosaico_nand_storage_config_t *config)
{
    mosaico_nand_storage_config_t active = config ? *config :
        (mosaico_nand_storage_config_t)MOSAICO_NAND_STORAGE_DEFAULT_CONFIG();
    if (!valid_config(&active)) return ESP_ERR_INVALID_ARG;
    if (!begin_operation()) return ESP_ERR_INVALID_STATE;
    esp_err_t err = ensure_mounted(&s_nand_storage, false, &active);
    end_operation(err);
    return err;
}

static esp_err_t unmount(nand_storage_context_t *ctx)
{
    if (!ctx->mounted) return ESP_OK;
    storage_prewarm_stop(&ctx->prewarm);
    bsp_nand_flash_set_sync_blockdev(NULL);
    esp_err_t err = esp_vfs_littlefs_unregister_blockdev(ctx->blockdev);
    if (err == ESP_OK) {
        ctx->mounted = false;
        ctx->usage_valid = false;
    } else {
        bsp_nand_flash_set_sync_blockdev(ctx->blockdev);
    }
    return err;
}

esp_err_t mosaico_nand_storage_unmount(void)
{
    if (!begin_operation()) return ESP_ERR_INVALID_STATE;
    esp_err_t err = unmount(&s_nand_storage);
    /* A rejected unmount must not turn a working volume into a media error. */
    if (err == ESP_OK) {
        storage_blockdev_reset_errors();
        atomic_store(&s_nand_status, ESP_ERR_INVALID_STATE);
    }
    xSemaphoreGive(s_op_mutex);
    return err;
}

esp_err_t mosaico_nand_storage_format(const mosaico_nand_storage_config_t *config)
{
    mosaico_nand_storage_config_t active = config ? *config :
        (mosaico_nand_storage_config_t)MOSAICO_NAND_STORAGE_DEFAULT_CONFIG();
    if (!valid_config(&active)) return ESP_ERR_INVALID_ARG;
    if (!begin_operation()) return ESP_ERR_INVALID_STATE;
    esp_err_t err = unmount(&s_nand_storage);
    if (err != ESP_OK) {
        xSemaphoreGive(s_op_mutex);
        return err;
    }
    err = ensure_mounted(&s_nand_storage, true, &active);
    if (err == ESP_OK) storage_blockdev_clear_error();
    end_operation(err);
    return err;
}

esp_err_t mosaico_nand_storage_error(void)
{
    esp_err_t status = atomic_load(&s_nand_status);
    if (status != ESP_OK && status != ESP_ERR_INVALID_STATE) return status;
    esp_err_t media = storage_blockdev_media_error();
    return media != ESP_OK ? media : storage_blockdev_read_error();
}

void mosaico_nand_storage_clear_error(void)
{
    if (atomic_load(&s_nand_status) == ESP_OK) storage_blockdev_clear_error();
}

mosaico_nand_storage_recoverability_t mosaico_nand_storage_recoverability(void)
{
    /* Retrying cannot pass a page that stalls Dhara GC; formatting drops its mapping. */
    if (storage_blockdev_media_error() != ESP_OK) return MOSAICO_NAND_STORAGE_RECOVERABLE_FORMAT;
    if (storage_blockdev_read_error() != ESP_OK) return MOSAICO_NAND_STORAGE_RETRYABLE_IO;
    return (mosaico_nand_storage_recoverability_t)atomic_load(&s_recoverability);
}

esp_err_t mosaico_nand_storage_info(uint64_t *total, uint64_t *used)
{
    if (!total || !used) return ESP_ERR_INVALID_ARG;
    if (!begin_operation()) return ESP_ERR_INVALID_STATE;
    nand_storage_context_t *ctx = &s_nand_storage;
    esp_err_t err = ESP_ERR_INVALID_STATE;
    if (!ctx->mounted) goto done;
    uint32_t generation = storage_blockdev_generation();
    if (ctx->usage_valid && ctx->usage_generation == generation) {
        *total = ctx->usage_total;
        *used = ctx->usage_used;
        err = ESP_OK;
        goto done;
    }
    size_t t = 0, u = 0;
    err = esp_littlefs_blockdev_info(ctx->blockdev, &t, &u);
    if (err == ESP_OK) {
        *total = t; *used = u;
        ctx->usage_total = t; ctx->usage_used = u;
        ctx->usage_generation = generation;
        ctx->usage_valid = generation == storage_blockdev_generation();
    }
done:
    xSemaphoreGive(s_op_mutex);
    return err;
}
