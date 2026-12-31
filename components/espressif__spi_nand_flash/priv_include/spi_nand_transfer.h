/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once
#include "spi_nand_flash.h"

#define SPI_NAND_POLL_MAX_TX_BYTES 64U

/* The NAND driver serializes transactions. Zero-payload commands and short
 * TX-only phases finish shifting onto the wire before SPI_TRANS_DONE asserts,
 * so they can use spi_device_polling_transmit() when CONFIG_PM_ENABLE is off.
 * Under CONFIG_PM_ENABLE, fall back to spi_device_transmit() so PM locks are
 * managed safely without non-reentrant bus acquisition. */
static inline esp_err_t spi_nand_transmit(const spi_nand_flash_config_t *config,
                                         spi_transaction_t *transaction)
{
#ifndef CONFIG_PM_ENABLE
    const bool poll_xfer = (transaction->rxlength == 0) &&
                           (transaction->length <= SPI_NAND_POLL_MAX_TX_BYTES * 8U);
    if (config->poll_short_commands && (config->flags & SPI_DEVICE_HALFDUPLEX) && poll_xfer) {
        return spi_device_polling_transmit(config->device_handle, transaction);
    }
#endif
    return spi_device_transmit(config->device_handle, transaction);
}
