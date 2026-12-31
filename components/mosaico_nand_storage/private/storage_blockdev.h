/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once
#include "esp_blockdev.h"

/* On success, the wrapper owns source, including release after mount failure.
 * The output slot must remain valid until release and is cleared by release.
 * Allocation failure for the optional PSRAM cache falls back to uncached IO. */
esp_err_t storage_blockdev_wrap(esp_blockdev_handle_t source, size_t cache_bytes,
                                esp_blockdev_handle_t *out);

/* Sticky physical read failure, reset only after successful recovery. */
esp_err_t storage_blockdev_read_error(void);
void storage_blockdev_clear_error(void);
/* Sticky uncorrectable page met while mutating; reset when a device is wrapped. */
esp_err_t storage_blockdev_media_error(void);
/* Clear both sticky read and media errors when starting a fresh mount/unmount lifecycle. */
void storage_blockdev_reset_errors(void);
/* Changes before every attempted mutation, including external VFS writes. */
uint32_t storage_blockdev_generation(void);
/* Changes on every foreground read/write/erase/sync/ioctl operation. */
uint32_t storage_blockdev_fg_activity(void);

/* Read-only non-polluting read for background pre-warm: serves cache hits without
 * evicting hot entries on miss, suppresses ECC block refresh under s->lock, and
 * does not latch global s_read_error. */
esp_err_t storage_blockdev_read_bg_ro(esp_blockdev_handle_t dev, uint8_t *dst,
                                      size_t capacity, uint64_t address, size_t size);
/* Background TRIM for a free logical block; requires matching generation and does
 * not bump s_generation or s_fg_activity. */
esp_err_t storage_blockdev_trim_bg(esp_blockdev_handle_t dev, uint64_t address,
                                   size_t size, uint32_t expected_gen);
/* Background sync to persist completed ghost-block trims; requires matching generation. */
esp_err_t storage_blockdev_sync_bg(esp_blockdev_handle_t dev, uint32_t expected_gen);
