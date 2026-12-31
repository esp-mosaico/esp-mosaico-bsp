/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once
#include "esp_blockdev.h"
#include "esp_err.h"

typedef struct storage_prewarm storage_prewarm_t;

/* Start a low-priority isolated read-only LittleFS traversal to populate the
 * mounted volume's lookahead bitmap (Phase 1) and progressively TRIM free
 * ghost blocks while idle (Phase 2), resuming after write interruptions and
 * re-triggering on runtime space-reclaiming mutations. */
esp_err_t storage_prewarm_start(esp_blockdev_handle_t blockdev, storage_prewarm_t **out);

/* Cancel any running pre-warm task, join it, and release resources before unmount. */
void storage_prewarm_stop(storage_prewarm_t **handle);
