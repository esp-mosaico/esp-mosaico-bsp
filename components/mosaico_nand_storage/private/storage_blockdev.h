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
/* Changes before every attempted mutation, including external VFS writes. */
uint32_t storage_blockdev_generation(void);
