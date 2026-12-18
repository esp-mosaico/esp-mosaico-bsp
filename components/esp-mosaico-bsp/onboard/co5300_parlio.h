/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include "driver/gpio.h"
#include "esp_lcd_panel_io.h"

esp_err_t co5300_new_parlio_io(gpio_num_t scl, esp_lcd_panel_io_handle_t *out);
