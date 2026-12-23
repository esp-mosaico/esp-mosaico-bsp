/*
 * SPDX-FileCopyrightText: 2022 mikkeldamsgaard project
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * SPDX-FileContributor: 2015-2026 Espressif Systems (Shanghai) CO LTD
 */

#include <string.h>
#include <inttypes.h>
#include <sys/lock.h>
#include "dhara/nand.h"
#include "dhara/map.h"
#include "dhara/error.h"
#include "esp_check.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "sdkconfig.h"
#ifndef CONFIG_IDF_TARGET_LINUX
#include "spi_nand_oper.h"
#endif
#include "nand_impl.h"
#include "nand.h"
#include "nand_device_types.h"

#ifdef CONFIG_NAND_FLASH_ENABLE_BDL
#include "esp_nand_blockdev.h"
#endif

static const char *TAG = "dhara_glue";

typedef struct {
    struct dhara_nand dhara_nand;
    struct dhara_map dhara_map;
#ifdef CONFIG_NAND_FLASH_ENABLE_BDL
    esp_blockdev_handle_t bdl_handle;
#endif
    spi_nand_flash_device_t *parent_handle;
    void *l2p_cache;
    dhara_page_t *meta_cache_tags;
    uint8_t *meta_cache_pages;
    uint32_t meta_cache_slots;
    uint8_t l2p_entry_bytes;
    dhara_block_t refresh_block;
    bool refresh_pending;
    bool refreshing;
    bool resuming;
    esp_err_t resume_io_err;
} spi_nand_flash_dhara_priv_data_t;

static inline void dhara_record_resume_io_error(spi_nand_flash_dhara_priv_data_t *priv, esp_err_t ret)
{
    if (priv->resuming && ret != ESP_OK && priv->resume_io_err == ESP_OK) {
        priv->resume_io_err = ret;
    }
}

static void dhara_maybe_refresh_block(spi_nand_flash_device_t *handle,
                                      spi_nand_flash_dhara_priv_data_t *priv)
{
    if (!priv->refresh_pending || priv->refreshing) {
        return;
    }

    const dhara_block_t block = priv->refresh_block;
    const nand_ecc_status_t saved_ecc = handle->chip.ecc_data.ecc_corrected_bits_status;
    dhara_error_t refresh_err = DHARA_E_NONE;

    priv->refresh_pending = false;
    priv->refreshing = true;
    /* Best-effort scrub: never fail an already-succeeded read or write if relocation errs. */
    if (dhara_map_refresh_block(&priv->dhara_map, block, &refresh_err) < 0) {
        ESP_LOGW(TAG, "ECC refresh skipped for block %u (err=%d)",
                 (unsigned)block, (int)refresh_err);
    }
    handle->chip.ecc_data.ecc_corrected_bits_status = saved_ecc;
    priv->refreshing = false;
}

static void attach_dhara_caches(spi_nand_flash_device_t *handle, spi_nand_flash_dhara_priv_data_t *priv)
{
#if defined(CONFIG_DHARA_JOURNAL_META_CACHE_PAGES) && CONFIG_DHARA_JOURNAL_META_CACHE_PAGES >= 4
    if (priv->meta_cache_tags && priv->meta_cache_pages && priv->meta_cache_slots) {
        dhara_journal_set_meta_cache(&priv->dhara_map.journal, priv->meta_cache_tags,
                                     priv->meta_cache_pages, priv->meta_cache_slots);
    }
#endif
#if CONFIG_DHARA_MAP_L2P_CACHE
    if (priv->l2p_cache && priv->l2p_entry_bytes) {
        const dhara_sector_t total_pages = (dhara_sector_t)handle->chip.num_blocks << handle->chip.log2_ppb;
        dhara_map_set_l2p_cache(&priv->dhara_map, priv->l2p_cache, total_pages, priv->l2p_entry_bytes);
    }
#endif
}

static esp_err_t dhara_init(spi_nand_flash_device_t *handle, void *bdl_handle)
{
    // create a holder structure for dhara context
    spi_nand_flash_dhara_priv_data_t *dhara_priv_data = heap_caps_calloc(1, sizeof(spi_nand_flash_dhara_priv_data_t), MALLOC_CAP_DEFAULT);
    if (dhara_priv_data == NULL) {
        return ESP_ERR_NO_MEM;
    }
    handle->ops_priv_data = dhara_priv_data;
    // store the pointer back to device structure in the holder structure
    dhara_priv_data->parent_handle = handle;
#ifdef CONFIG_NAND_FLASH_ENABLE_BDL
    dhara_priv_data->bdl_handle = (esp_blockdev_handle_t)bdl_handle;
#endif

    dhara_priv_data->dhara_nand.log2_page_size = handle->chip.log2_page_size;
    dhara_priv_data->dhara_nand.log2_ppb = handle->chip.log2_ppb;
    dhara_priv_data->dhara_nand.num_blocks = handle->chip.num_blocks;

    dhara_map_init(&dhara_priv_data->dhara_map, &dhara_priv_data->dhara_nand, handle->work_buffer, handle->config.gc_factor);

#if defined(CONFIG_DHARA_JOURNAL_META_CACHE_PAGES) && CONFIG_DHARA_JOURNAL_META_CACHE_PAGES >= 4
    uint32_t sets = 1U;
    const uint32_t max_sets = CONFIG_DHARA_JOURNAL_META_CACHE_PAGES / 4U;
    while ((sets << 1) <= max_sets) sets <<= 1;
    const uint32_t slots = sets * 4U;
    dhara_priv_data->meta_cache_tags = heap_caps_malloc(slots * sizeof(dhara_page_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    dhara_priv_data->meta_cache_pages = heap_caps_malloc((size_t)slots * handle->chip.page_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (dhara_priv_data->meta_cache_tags && dhara_priv_data->meta_cache_pages) {
        dhara_priv_data->meta_cache_slots = slots;
        dhara_journal_set_meta_cache(&dhara_priv_data->dhara_map.journal,
                                     dhara_priv_data->meta_cache_tags,
                                     dhara_priv_data->meta_cache_pages, slots);
    } else {
        free(dhara_priv_data->meta_cache_tags);
        dhara_priv_data->meta_cache_tags = NULL;
        free(dhara_priv_data->meta_cache_pages);
        dhara_priv_data->meta_cache_pages = NULL;
        ESP_LOGW(TAG, "Dhara metapage cache PSRAM alloc failed; continuing uncached");
    }
#endif

    /* Do not latch stale ECC refresh requests from historical resume scans. */
    dhara_priv_data->refreshing = true;
    dhara_priv_data->resuming = true;
    dhara_priv_data->resume_io_err = ESP_OK;
    dhara_error_t ignored;
    dhara_map_resume(&dhara_priv_data->dhara_map, &ignored);
    dhara_priv_data->resuming = false;
    dhara_priv_data->refreshing = false;
    dhara_priv_data->refresh_pending = false;

    if (dhara_priv_data->resume_io_err != ESP_OK) {
        const esp_err_t io_err = dhara_priv_data->resume_io_err;
        ESP_LOGE(TAG, "Dhara resume failed due to NAND I/O error: %s", esp_err_to_name(io_err));
        free(dhara_priv_data->meta_cache_tags);
        dhara_priv_data->meta_cache_tags = NULL;
        free(dhara_priv_data->meta_cache_pages);
        dhara_priv_data->meta_cache_pages = NULL;
        free(dhara_priv_data);
        handle->ops_priv_data = NULL;
        return io_err;
    }

#if CONFIG_DHARA_MAP_L2P_CACHE
    const uint32_t total_pages = (uint32_t)handle->chip.num_blocks << handle->chip.log2_ppb;
    const uint8_t entry_bytes = (total_pages <= 65536U) ? 2U : 4U;
    dhara_priv_data->l2p_cache = heap_caps_malloc((size_t)total_pages * entry_bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (dhara_priv_data->l2p_cache) {
        dhara_priv_data->l2p_entry_bytes = entry_bytes;
        dhara_map_set_l2p_cache(&dhara_priv_data->dhara_map, dhara_priv_data->l2p_cache,
                                (dhara_sector_t)total_pages, entry_bytes);
    } else {
        ESP_LOGW(TAG, "Dhara L2P cache PSRAM alloc failed; continuing uncached");
    }
#endif

    return ESP_OK;
}

static esp_err_t dhara_deinit(spi_nand_flash_device_t *handle)
{
    spi_nand_flash_dhara_priv_data_t *dhara_priv_data = (spi_nand_flash_dhara_priv_data_t *)handle->ops_priv_data;
    // clear dhara map and keep attached caches valid
    dhara_map_init(&dhara_priv_data->dhara_map, &dhara_priv_data->dhara_nand, handle->work_buffer, handle->config.gc_factor);
    attach_dhara_caches(handle, dhara_priv_data);
    dhara_priv_data->refresh_pending = false;
    dhara_priv_data->refreshing = false;
    dhara_map_clear(&dhara_priv_data->dhara_map);
    return ESP_OK;
}

static esp_err_t dhara_read(spi_nand_flash_device_t *handle, uint8_t *buffer, dhara_sector_t sector_id)
{
    spi_nand_flash_dhara_priv_data_t *dhara_priv_data = (spi_nand_flash_dhara_priv_data_t *)handle->ops_priv_data;
    dhara_error_t err;
    dhara_priv_data->refresh_pending = false;
    /* spi_nand_read() handles DMA alignment/bouncing directly into caller buffer. */
    if (dhara_map_read(&dhara_priv_data->dhara_map, sector_id, buffer, &err)) {
        dhara_priv_data->refresh_pending = false;
        return ESP_ERR_FLASH_BASE + err;
    }
    if (handle->allow_read_refresh) {
        dhara_maybe_refresh_block(handle, dhara_priv_data);
    } else {
        dhara_priv_data->refresh_pending = false;
    }
    return ESP_OK;
}

static esp_err_t dhara_write(spi_nand_flash_device_t *handle, const uint8_t *buffer, dhara_sector_t sector_id)
{
    spi_nand_flash_dhara_priv_data_t *dhara_priv_data = (spi_nand_flash_dhara_priv_data_t *)handle->ops_priv_data;
    dhara_error_t err;
    dhara_priv_data->refresh_pending = false;
    if (dhara_map_write(&dhara_priv_data->dhara_map, sector_id, buffer, &err)) {
        dhara_priv_data->refresh_pending = false;
        return ESP_ERR_FLASH_BASE + err;
    }
    dhara_maybe_refresh_block(handle, dhara_priv_data);
    return ESP_OK;
}

static esp_err_t dhara_copy_sector(spi_nand_flash_device_t *handle, dhara_sector_t src_sec, dhara_sector_t dst_sec)
{
    spi_nand_flash_dhara_priv_data_t *dhara_priv_data = (spi_nand_flash_dhara_priv_data_t *)handle->ops_priv_data;
    dhara_error_t err;
    if (dhara_map_copy_sector(&dhara_priv_data->dhara_map, src_sec, dst_sec, &err)) {
        return ESP_ERR_FLASH_BASE + err;
    }
    return ESP_OK;
}

static esp_err_t dhara_trim(spi_nand_flash_device_t *handle, dhara_sector_t sector_id)
{
    spi_nand_flash_dhara_priv_data_t *dhara_priv_data = (spi_nand_flash_dhara_priv_data_t *)handle->ops_priv_data;
    dhara_error_t err;
    if (dhara_map_trim(&dhara_priv_data->dhara_map, sector_id, &err)) {
        return ESP_ERR_FLASH_BASE + err;
    }
    return ESP_OK;
}

static esp_err_t dhara_sync(spi_nand_flash_device_t *handle)
{
    spi_nand_flash_dhara_priv_data_t *dhara_priv_data = (spi_nand_flash_dhara_priv_data_t *)handle->ops_priv_data;
    dhara_error_t err;
    if (dhara_map_sync(&dhara_priv_data->dhara_map, &err)) {
        return ESP_ERR_FLASH_BASE + err;
    }
    return ESP_OK;
}

static esp_err_t dhara_get_capacity(spi_nand_flash_device_t *handle, dhara_sector_t *number_of_sectors)
{
    spi_nand_flash_dhara_priv_data_t *dhara_priv_data = (spi_nand_flash_dhara_priv_data_t *)handle->ops_priv_data;
    *number_of_sectors = dhara_map_capacity(&dhara_priv_data->dhara_map);
    return ESP_OK;
}

static esp_err_t dhara_gc(spi_nand_flash_device_t *handle)
{
    spi_nand_flash_dhara_priv_data_t *dhara_priv_data = (spi_nand_flash_dhara_priv_data_t *)handle->ops_priv_data;
    dhara_error_t err;
    if (dhara_map_gc(&dhara_priv_data->dhara_map, &err)) {
        return ESP_ERR_FLASH_BASE + err;
    }
    return ESP_OK;
}

static esp_err_t dhara_erase_chip(spi_nand_flash_device_t *handle)
{
    return nand_erase_chip(handle);
}

static esp_err_t dhara_erase_block(spi_nand_flash_device_t *handle, uint32_t block)
{
    return nand_erase_block(handle, block);
}

const spi_nand_ops dhara_nand_ops = {
    .init = &dhara_init,
    .deinit = &dhara_deinit,
    .read = &dhara_read,
    .write = &dhara_write,
    .erase_chip = &dhara_erase_chip,
    .erase_block = &dhara_erase_block,
    .trim = &dhara_trim,
    .sync = &dhara_sync,
    .copy_sector = &dhara_copy_sector,
    .get_capacity = &dhara_get_capacity,
    .gc = &dhara_gc,
};

esp_err_t nand_wl_attach_ops(spi_nand_flash_device_t *handle)
{
    if (handle == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    handle->ops = &dhara_nand_ops;
    return ESP_OK;
}

esp_err_t nand_wl_detach_ops(spi_nand_flash_device_t *handle)
{
    spi_nand_flash_dhara_priv_data_t *dhara_priv_data = (spi_nand_flash_dhara_priv_data_t *)handle->ops_priv_data;
    if (dhara_priv_data) {
        free(dhara_priv_data->l2p_cache);
        dhara_priv_data->l2p_cache = NULL;
        free(dhara_priv_data->meta_cache_tags);
        dhara_priv_data->meta_cache_tags = NULL;
        free(dhara_priv_data->meta_cache_pages);
        dhara_priv_data->meta_cache_pages = NULL;
        free(dhara_priv_data);
        handle->ops_priv_data = NULL;
    }
    handle->ops = NULL;
    return ESP_OK;
}

/*------------------------------------------------------------------------------------------------------*/

// The following APIs are implementations required by the Dhara library.
// Please refer to the header file dhara/nand.h for details.

int dhara_nand_read(const struct dhara_nand *n, dhara_page_t p, size_t offset, size_t length,
                    uint8_t *data, dhara_error_t *err)
{
    spi_nand_flash_dhara_priv_data_t *dhara_priv_data = __containerof(n, spi_nand_flash_dhara_priv_data_t, dhara_nand);
    /* Short-circuit remaining resume scans once a non-ECC I/O error is latched. */
    if (dhara_priv_data->resuming && dhara_priv_data->resume_io_err != ESP_OK) {
        dhara_set_error(err, DHARA_E_NONE);
        return -1;
    }
    spi_nand_flash_device_t *dev_handle = dhara_priv_data->parent_handle;
    esp_err_t ret = ESP_OK;
#ifdef CONFIG_NAND_FLASH_ENABLE_BDL
    assert(dhara_priv_data->bdl_handle != NULL);
    esp_blockdev_handle_t bdl_handle = dhara_priv_data->bdl_handle;
    ret = bdl_handle->ops->read(bdl_handle, data, length,
                                (p * bdl_handle->geometry.read_size) + offset, length);
#else
    ret = nand_read(dev_handle, p, offset, length, data);
#endif
    if (ret != ESP_OK) {
        // Only ESP_FAIL is an ECC verdict; after any other error ecc_corrected_bits_status is stale
        if (ret == ESP_FAIL) {
            ESP_LOGE(TAG, "read page=%"PRIu32" failed: ecc=%d", p, dev_handle->chip.ecc_data.ecc_corrected_bits_status);
        } else {
            ESP_LOGE(TAG, "read page=%"PRIu32" failed: %s", p, esp_err_to_name(ret));
        }
        // Only an uncorrectable ECC verdict is E_ECC; anything else could be a host-side or transient failure
        if (ret == ESP_FAIL &&
                dev_handle->chip.ecc_data.ecc_corrected_bits_status == NAND_ECC_NOT_CORRECTED) {
            dhara_set_error(err, DHARA_E_ECC);
        } else {
            dhara_record_resume_io_error(dhara_priv_data, ret);
            dhara_set_error(err, DHARA_E_NONE);
        }
        return -1;
    }
    if (!dhara_priv_data->refreshing && !dhara_priv_data->refresh_pending &&
            dev_handle->chip.ecc_data.ecc_corrected_bits_status &&
            nand_ecc_exceeds_data_refresh_threshold(&dev_handle->chip.ecc_data)) {
        dhara_priv_data->refresh_block = (dhara_block_t)(p >> n->log2_ppb);
        dhara_priv_data->refresh_pending = true;
    }
    return 0;
}

int dhara_nand_prog(const struct dhara_nand *n, dhara_page_t p, const uint8_t *data, dhara_error_t *err)
{
    spi_nand_flash_dhara_priv_data_t *dhara_priv_data = __containerof(n, spi_nand_flash_dhara_priv_data_t, dhara_nand);
    esp_err_t ret = ESP_OK;
#ifdef CONFIG_NAND_FLASH_ENABLE_BDL
    assert(dhara_priv_data->bdl_handle != NULL);
    esp_blockdev_handle_t bdl_handle = dhara_priv_data->bdl_handle;
    ret = bdl_handle->ops->write(bdl_handle, data, (p * bdl_handle->geometry.write_size),
                                 bdl_handle->geometry.write_size);
#else
    spi_nand_flash_device_t *dev_handle = dhara_priv_data->parent_handle;
    ret = nand_prog(dev_handle, p, data);
#endif
    if (ret) {
        ESP_LOGE(TAG, "prog page=%"PRIu32" failed: %s", p, esp_err_to_name(ret));
        // Only after Program Execute (ESP_ERR_NOT_FINISHED) the page may be programmed and the block is marked bad
        dhara_set_error(err, ret == ESP_ERR_NOT_FINISHED ? DHARA_E_BAD_BLOCK : DHARA_E_NONE);
        return -1;
    }
    return 0;
}

int dhara_nand_erase(const struct dhara_nand *n, dhara_block_t b, dhara_error_t *err)
{
    spi_nand_flash_dhara_priv_data_t *dhara_priv_data = __containerof(n, spi_nand_flash_dhara_priv_data_t, dhara_nand);
    esp_err_t ret = ESP_OK;
#ifdef CONFIG_NAND_FLASH_ENABLE_BDL
    assert(dhara_priv_data->bdl_handle != NULL);
    esp_blockdev_handle_t bdl_handle = dhara_priv_data->bdl_handle;
    ret = bdl_handle->ops->erase(bdl_handle, b * bdl_handle->geometry.erase_size,
                                 bdl_handle->geometry.erase_size);
#else
    spi_nand_flash_device_t *dev_handle = dhara_priv_data->parent_handle;
    ret = nand_erase_block(dev_handle, b);
#endif
    if (ret) {
        ESP_LOGE(TAG, "erase block=%"PRIu32" failed: %s", b, esp_err_to_name(ret));
        // Only the chip's erase-failed status (ESP_ERR_NOT_FINISHED) retires the block
        dhara_set_error(err, ret == ESP_ERR_NOT_FINISHED ? DHARA_E_BAD_BLOCK : DHARA_E_NONE);
        return -1;
    }
    return 0;
}

int dhara_nand_is_bad(const struct dhara_nand *n, dhara_block_t b)
{
    spi_nand_flash_dhara_priv_data_t *dhara_priv_data = __containerof(n, spi_nand_flash_dhara_priv_data_t, dhara_nand);
    /* Short-circuit remaining resume scans once a non-ECC I/O error is latched. */
    if (dhara_priv_data->resuming && dhara_priv_data->resume_io_err != ESP_OK) {
        return 1;
    }
    bool is_bad_status = false;
    esp_err_t ret = ESP_OK;
#ifdef CONFIG_NAND_FLASH_ENABLE_BDL
    assert(dhara_priv_data->bdl_handle != NULL);
    esp_blockdev_handle_t bdl_handle = dhara_priv_data->bdl_handle;
    esp_blockdev_cmd_arg_is_bad_block_t bad_block_status = {b, false};
    ret = bdl_handle->ops->ioctl(bdl_handle, ESP_BLOCKDEV_CMD_IS_BAD_BLOCK, &bad_block_status);
    is_bad_status = bad_block_status.status;
#else
    spi_nand_flash_device_t *dev_handle = dhara_priv_data->parent_handle;
    ret = nand_is_bad(dev_handle, b, &is_bad_status);
#endif
    if (ret != ESP_OK) {
        dhara_record_resume_io_error(dhara_priv_data, ret);
        return 1;
    }
    if (is_bad_status == true) {
        return 1;
    }
    return 0;
}

void dhara_nand_mark_bad(const struct dhara_nand *n, dhara_block_t b)
{
    spi_nand_flash_dhara_priv_data_t *dhara_priv_data = __containerof(n, spi_nand_flash_dhara_priv_data_t, dhara_nand);
#ifdef CONFIG_NAND_FLASH_ENABLE_BDL
    assert(dhara_priv_data->bdl_handle != NULL);
    esp_blockdev_handle_t bdl_handle = dhara_priv_data->bdl_handle;
    uint32_t block = b;
    bdl_handle->ops->ioctl(bdl_handle, ESP_BLOCKDEV_CMD_MARK_BAD_BLOCK, &block);
#else
    spi_nand_flash_device_t *dev_handle = dhara_priv_data->parent_handle;
    nand_mark_bad(dev_handle, b);
#endif
    return;
}

int dhara_nand_is_free(const struct dhara_nand *n, dhara_page_t p)
{
    spi_nand_flash_dhara_priv_data_t *dhara_priv_data = __containerof(n, spi_nand_flash_dhara_priv_data_t, dhara_nand);
    /* Short-circuit remaining resume scans once a non-ECC I/O error is latched. */
    if (dhara_priv_data->resuming && dhara_priv_data->resume_io_err != ESP_OK) {
        return 0;
    }
    bool is_free_status = true;
    esp_err_t ret = ESP_OK;
#ifdef CONFIG_NAND_FLASH_ENABLE_BDL
    assert(dhara_priv_data->bdl_handle != NULL);
    esp_blockdev_handle_t bdl_handle = dhara_priv_data->bdl_handle;
    esp_blockdev_cmd_arg_is_free_page_t page_free_status = {p, true};
    ret = bdl_handle->ops->ioctl(bdl_handle, ESP_BLOCKDEV_CMD_IS_FREE_PAGE, &page_free_status);
    is_free_status = page_free_status.status;
#else
    spi_nand_flash_device_t *dev_handle = dhara_priv_data->parent_handle;
    ret = nand_is_free(dev_handle, p, &is_free_status);
#endif

    if (ret != ESP_OK) {
        dhara_record_resume_io_error(dhara_priv_data, ret);
        return 0;
    }
    if (is_free_status == true) {
        return 1;
    }
    return 0;
}

int dhara_nand_copy(const struct dhara_nand *n, dhara_page_t src, dhara_page_t dst, dhara_error_t *err)
{
    spi_nand_flash_dhara_priv_data_t *dhara_priv_data = __containerof(n, spi_nand_flash_dhara_priv_data_t, dhara_nand);
    spi_nand_flash_device_t *dev_handle = dhara_priv_data->parent_handle;
    esp_err_t ret = ESP_OK;

#ifdef CONFIG_NAND_FLASH_ENABLE_BDL
    assert(dhara_priv_data->bdl_handle != NULL);
    esp_blockdev_handle_t bdl_handle = dhara_priv_data->bdl_handle;
    esp_blockdev_cmd_arg_copy_page_t copy_arg = {
        .src_page = src,
        .dst_page = dst
    };
    ret = dhara_priv_data->bdl_handle->ops->ioctl(bdl_handle, ESP_BLOCKDEV_CMD_COPY_PAGE, &copy_arg);
#else
    ret = nand_copy(dev_handle, src, dst);
#endif
    if (ret) {
        // Only ESP_FAIL is an ECC verdict (src read, nothing programmed); after any other error
        // ecc_corrected_bits_status is stale
        if (ret == ESP_FAIL) {
            ESP_LOGE(TAG, "copy src=%"PRIu32" dst=%"PRIu32" failed: ecc=%d", src, dst,
                     dev_handle->chip.ecc_data.ecc_corrected_bits_status);
        } else {
            ESP_LOGE(TAG, "copy src=%"PRIu32" dst=%"PRIu32" failed: %s", src, dst, esp_err_to_name(ret));
        }
        if (ret == ESP_FAIL &&
                dev_handle->chip.ecc_data.ecc_corrected_bits_status == NAND_ECC_NOT_CORRECTED) {
            dhara_set_error(err, DHARA_E_ECC);
        } else if (ret == ESP_ERR_NOT_FINISHED) {
            // dst may have been programmed: the block goes, the same page is never retried
            dhara_set_error(err, DHARA_E_BAD_BLOCK);
        } else {
            // host-side or transient failure (no memory, SPI): fail without retiring the block
            dhara_set_error(err, DHARA_E_NONE);
        }
        return -1;
    }
    return 0;
}

/* Internal fast clear for full-device discard; private driver state stays in dhara_glue.c. */
esp_err_t nand_wl_clear_map(spi_nand_flash_device_t *handle)
{
    if (!handle || !handle->ops_priv_data) return ESP_ERR_INVALID_STATE;
    xSemaphoreTakeRecursive(handle->mutex, portMAX_DELAY);
    spi_nand_flash_dhara_priv_data_t *data = handle->ops_priv_data;
    dhara_map_clear(&data->dhara_map);
    dhara_error_t error = 0;
    int result = dhara_map_sync(&data->dhara_map, &error);
    xSemaphoreGiveRecursive(handle->mutex);
    return result ? ESP_ERR_FLASH_BASE + error : ESP_OK;
}
