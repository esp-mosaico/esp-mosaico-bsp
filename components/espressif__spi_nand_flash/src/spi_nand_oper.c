/*
 * SPDX-FileCopyrightText: 2022 mikkeldamsgaard project
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * SPDX-FileContributor: 2015-2026 Espressif Systems (Shanghai) CO LTD
 */

#include <string.h>
#include "spi_nand_oper.h"
#include "spi_nand_transfer.h"
#include "driver/spi_master.h"
#include "esp_attr.h"
#include "esp_memory_utils.h"
#if SOC_CACHE_INTERNAL_MEM_VIA_L1CACHE == 1
#include "esp_cache.h"
#include "esp_private/esp_cache_private.h"
#endif
#if defined(CONFIG_CACHE_L1_ICACHE_SIZE) || (SOC_CACHE_INTERNAL_MEM_VIA_L1CACHE == 1)
#define SPI_NAND_HOT_ATTR IRAM_ATTR
#else
#define SPI_NAND_HOT_ATTR
#endif

static inline void spi_nand_rx_sync_cache(void *buf, size_t len)
{
#if SOC_CACHE_INTERNAL_MEM_VIA_L1CACHE == 1
    /* Invalidate L1 D-Cache after RX DMA completes to discard any lines
     * speculatively prefetched while GDMA was writing SRAM. */
    if (buf != NULL && len > 0) {
        (void)esp_cache_msync(buf, len, ESP_CACHE_MSYNC_FLAG_DIR_M2C);
    }
#else
    (void)buf;
    (void)len;
#endif
}

SPI_NAND_HOT_ATTR esp_err_t spi_nand_execute_transaction(spi_nand_flash_device_t *handle, spi_nand_transaction_t *transaction)
{
    if (!handle || !transaction) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t half_duplex = handle->config.flags & SPI_DEVICE_HALFDUPLEX;
    if (!half_duplex) {
        uint32_t len = transaction->miso_len > transaction->mosi_len ? transaction->miso_len : transaction->mosi_len;
        transaction->miso_len = len;
        transaction->mosi_len = len;
    }

    spi_transaction_ext_t e = {
        .base = {
            .flags = SPI_TRANS_VARIABLE_ADDR |  SPI_TRANS_VARIABLE_CMD |  SPI_TRANS_VARIABLE_DUMMY | transaction->flags,
            .rxlength = transaction->miso_len * 8,
            .rx_buffer = transaction->miso_data,
            .length = transaction->mosi_len * 8,
            .tx_buffer = transaction->mosi_data,
            .addr = transaction->address,
            .cmd = transaction->command
        },
        .address_bits = transaction->address_bytes * 8,
        .command_bits = 8,
        .dummy_bits = transaction->dummy_bits
    };

    if (transaction->flags & SPI_TRANS_USE_TXDATA) {
        if (transaction->mosi_len > 4 || (transaction->mosi_len > 0 && transaction->mosi_data == NULL)) {
            return ESP_ERR_INVALID_ARG;
        }
        /* Clear stale tx_buffer pointer bytes sharing the tx_data union. */
        memset(e.base.tx_data, 0, sizeof(e.base.tx_data));
        if (transaction->mosi_len > 0) {
            memcpy(e.base.tx_data, transaction->mosi_data, transaction->mosi_len);
        }
    }
    if (transaction->flags & SPI_TRANS_USE_RXDATA) {
        if (transaction->miso_len > 4 || (transaction->miso_len > 0 && transaction->miso_data == NULL)) {
            return ESP_ERR_INVALID_ARG;
        }
    }

    esp_err_t ret = spi_nand_transmit(&handle->config, (spi_transaction_t *) &e);
    if (ret == ESP_OK && (transaction->flags & SPI_TRANS_USE_RXDATA) && transaction->miso_len > 0) {
        memcpy(transaction->miso_data, e.base.rx_data, transaction->miso_len);
    }
    return ret;
}

esp_err_t spi_nand_read_manufacturer_id(spi_nand_flash_device_t *handle, uint8_t *manufacturer_id)
{
    esp_err_t ret = ESP_OK;
    spi_nand_transaction_t t = {
        .command = CMD_READ_ID,
        .address = 0, // This normally selects the manufacturer id. Some chips ignores it, but still expects 8 dummy bits here
        .address_bytes = 1,
        .miso_len = 1,
        .miso_data = manufacturer_id,
        .flags = SPI_TRANS_USE_RXDATA,
    };
    ret = spi_nand_execute_transaction(handle, &t);
    return ret;
}

esp_err_t spi_nand_read_device_id(spi_nand_flash_device_t *handle, uint8_t *device_id, uint8_t length)
{
    esp_err_t ret = ESP_OK;
    spi_nand_transaction_t t = {
        .command = CMD_READ_ID,
        .address = 0,
        .address_bytes = 2,
        .miso_len = length,
        .miso_data = device_id,
        .flags = SPI_TRANS_USE_RXDATA,
    };
    ret = spi_nand_execute_transaction(handle, &t);
    return ret;
}

SPI_NAND_HOT_ATTR esp_err_t spi_nand_read_register(spi_nand_flash_device_t *handle, uint8_t reg, uint8_t *val)
{
    spi_nand_transaction_t t = {
        .command = CMD_READ_REGISTER,
        .address_bytes = 1,
        .address = reg,
        .miso_len = 1,
        .miso_data = val,
        .flags = SPI_TRANS_USE_RXDATA,
    };

    return spi_nand_execute_transaction(handle, &t);
}

esp_err_t spi_nand_write_register(spi_nand_flash_device_t *handle, uint8_t reg, uint8_t val)
{
    spi_nand_transaction_t t = {
        .command = CMD_SET_REGISTER,
        .address_bytes = 1,
        .address = reg,
        .mosi_len = 1,
        .mosi_data = &val,
        .flags = SPI_TRANS_USE_TXDATA,
    };

    return spi_nand_execute_transaction(handle, &t);
}

esp_err_t spi_nand_write_enable(spi_nand_flash_device_t *handle)
{
    spi_nand_transaction_t t = {
        .command = CMD_WRITE_ENABLE
    };

    return spi_nand_execute_transaction(handle, &t);
}

SPI_NAND_HOT_ATTR esp_err_t spi_nand_read_page(spi_nand_flash_device_t *handle, uint32_t page)
{
    spi_nand_transaction_t t = {
        .command = CMD_PAGE_READ,
        .address_bytes = 3,
        .address = page
    };

    return spi_nand_execute_transaction(handle, &t);
}

size_t spi_nand_get_dma_alignment(void)
{
    size_t alignment;
#if SOC_CACHE_INTERNAL_MEM_VIA_L1CACHE == 1
    esp_cache_get_alignment(MALLOC_CAP_DMA, &alignment);
#else
    // For non-L1CACHE targets, use DMA alignment of 4 bytes
    alignment = 4;
#endif
    return alignment;
}

static uint16_t check_length_alignment(spi_nand_flash_device_t *handle, uint16_t length, size_t alignment)
{
    uint16_t data_len = length;

    bool is_length_unaligned = (length & (alignment - 1)) ? true : false;
    if (is_length_unaligned) {
        if (length < alignment) {
            data_len = ((length + alignment) & ~(alignment - 1));
        } else {
            data_len = ((length + (alignment - 1)) & ~(alignment - 1));
        }
    }
    if (!(handle->config.flags & SPI_DEVICE_HALFDUPLEX)) {
        data_len = data_len + alignment;
    }
    return data_len;
}

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 2, 0)
static bool spi_nand_buf_dma_aligned(const void *buf, size_t alignment)
{
    return esp_ptr_dma_capable(buf) && (((uintptr_t)buf % alignment) == 0);
}

/**
 * Prepare the TX buffer for a NAND program-load SPI transaction.
 *
 * When @p length is DMA-aligned but @p user_buf is not DMA-capable or not properly
 * aligned (ESP-IDF >= 5.2), data is copied into handle->temp_buffer and
 * @p *out_manual_dma is set so the caller sets SPI_TRANS_DMA_BUFFER_ALIGN_MANUAL.
 *
 * When @p length is not DMA-aligned we cannot pad the write (extra bytes would be
 * programmed into the NAND page); @p *out_manual_dma stays false. Unaligned short
 * buffers are still bounced through handle->temp_buffer when available so spi_master
 * avoids per-call heap allocations on internal SRAM TX transfers.
 */
static void spi_nand_tx_prepare_write_buffers(spi_nand_flash_device_t *handle,
                                              const uint8_t *user_buf, uint16_t length,
                                              const uint8_t **out_data_write, bool *out_manual_dma)
{
    *out_data_write = user_buf;
    *out_manual_dma = false;

    size_t alignment = spi_nand_get_dma_alignment();
    uint16_t aligned_len = check_length_alignment(handle, length, alignment);
    if (aligned_len != length) {
        if (handle->temp_buffer != NULL && !spi_nand_buf_dma_aligned(user_buf, alignment)) {
            /* Bounce short unaligned TX (e.g. 4-byte OOB markers) through aligned temp_buffer
             * so spi_master skips per-call heap allocation while keeping manual_dma false. */
            memcpy(handle->temp_buffer, user_buf, length);
            *out_data_write = handle->temp_buffer;
        }
        return;
    }

    if (!spi_nand_buf_dma_aligned(user_buf, alignment)) {
        memcpy(handle->temp_buffer, user_buf, length);
        *out_data_write = handle->temp_buffer;
    }
    *out_manual_dma = true;
}
#endif // ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 2, 0)

/**
 * Prepare the RX buffer for a NAND read SPI transaction.
 *
 * Decides whether the caller's buffer can be used directly for DMA, or whether the
 * receive must be bounced through handle->temp_buffer.
 *
 * Bounce is needed when:
 *  1. @p length is not DMA-aligned — the padded amount is read into temp_buffer
 *     (*out_data_read_len > length).
 *  2. @p length is DMA-aligned but @p user_buf is not DMA-capable or not properly
 *     aligned (ESP-IDF >= 5.2) — the original length is read into temp_buffer
 *     (*out_data_read_len == length).
 *
 * When *out_data_read != @p user_buf after a successful transaction, copy the useful
 * data back into @p user_buf. The copy is not always from offset 0: in full-duplex
 * fast read, byte 0 of the receive buffer is a dummy clocked during the command /
 * address phase and must be skipped (see spi_nand_fast_read).
 */
static SPI_NAND_HOT_ATTR void spi_nand_rx_prepare_read_buffers(spi_nand_flash_device_t *handle, uint8_t *user_buf, uint16_t length,
                                                               uint8_t **out_data_read, uint16_t *out_data_read_len)
{
    size_t alignment = spi_nand_get_dma_alignment();
    uint16_t aligned_len = check_length_alignment(handle, length, alignment);

    if (aligned_len != length) {
        *out_data_read = handle->temp_buffer;
        *out_data_read_len = aligned_len;
        return;
    }

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 2, 0)
    if (!spi_nand_buf_dma_aligned(user_buf, alignment)) {
        *out_data_read = handle->temp_buffer;
        *out_data_read_len = length;
        return;
    }
#endif

    *out_data_read = user_buf;
    *out_data_read_len = length;
}

static SPI_NAND_HOT_ATTR esp_err_t spi_nand_quad_read(spi_nand_flash_device_t *handle, uint8_t *data, uint16_t column, uint16_t length)
{
    uint32_t spi_flags = SPI_TRANS_MODE_QIO;
    uint8_t cmd = CMD_READ_X4;
    uint8_t dummy_bits = 8;

    uint8_t *data_read;
    uint16_t data_read_len;

    spi_nand_rx_prepare_read_buffers(handle, data, length, &data_read, &data_read_len);

    if (handle->config.io_mode == SPI_NAND_IO_MODE_QIO) {
        spi_flags |= SPI_TRANS_MULTILINE_ADDR;
        cmd = CMD_READ_QIO;
        dummy_bits = handle->qio_dummy_cycles;
    }

    spi_nand_transaction_t t = {
        .command = cmd,
        .address_bytes = 2,
        .address = column,
        .miso_len = data_read_len,
        .miso_data = data_read,
        .dummy_bits = dummy_bits,
        .flags = spi_flags,
    };

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 2, 0)
    t.flags |= SPI_TRANS_DMA_BUFFER_ALIGN_MANUAL;
#endif
    esp_err_t ret = spi_nand_execute_transaction(handle, &t);

    if (ret == ESP_OK) {
        spi_nand_rx_sync_cache(data_read, data_read_len);
        if (data_read != data) {
            memcpy(data, data_read, length);
        }
    }

    return ret;
}

static esp_err_t spi_nand_dual_read(spi_nand_flash_device_t *handle, uint8_t *data, uint16_t column, uint16_t length)
{
    uint32_t spi_flags = SPI_TRANS_MODE_DIO;
    uint8_t cmd = CMD_READ_X2;
    uint8_t dummy_bits = 8;

    uint8_t *data_read;
    uint16_t data_read_len;

    spi_nand_rx_prepare_read_buffers(handle, data, length, &data_read, &data_read_len);

    if (handle->config.io_mode == SPI_NAND_IO_MODE_DIO) {
        spi_flags |= SPI_TRANS_MULTILINE_ADDR;
        cmd = CMD_READ_DIO;
        dummy_bits = 4;
    }

    spi_nand_transaction_t t = {
        .command = cmd,
        .address_bytes = 2,
        .address = column,
        .miso_len = data_read_len,
        .miso_data = data_read,
        .dummy_bits = dummy_bits,
        .flags = spi_flags,
    };

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 2, 0)
    t.flags |= SPI_TRANS_DMA_BUFFER_ALIGN_MANUAL;
#endif
    esp_err_t ret = spi_nand_execute_transaction(handle, &t);

    if (ret == ESP_OK) {
        spi_nand_rx_sync_cache(data_read, data_read_len);
        if (data_read != data) {
            memcpy(data, data_read, length);
        }
    }

    return ret;
}

static esp_err_t spi_nand_fast_read(spi_nand_flash_device_t *handle, uint8_t *data, uint16_t column, uint16_t length)
{
    uint8_t half_duplex = handle->config.flags & SPI_DEVICE_HALFDUPLEX;
    uint8_t *data_read;
    uint16_t data_read_len;

    spi_nand_rx_prepare_read_buffers(handle, data, length, &data_read, &data_read_len);

    spi_nand_transaction_t t = {
        .command = CMD_READ_FAST,
        .address_bytes = 2,
        .address = column,
        .miso_len = data_read_len,
        .miso_data = data_read,
    };

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 2, 0)
    t.flags = SPI_TRANS_DMA_BUFFER_ALIGN_MANUAL;
#endif

    if (half_duplex) {
        t.dummy_bits = 8;
    }
    esp_err_t ret = spi_nand_execute_transaction(handle, &t);
    if (ret != ESP_OK) {
        goto fail;
    }

    spi_nand_rx_sync_cache(data_read, data_read_len);
    if (data_read != data) {
        if (!half_duplex) {
            /* In full-duplex fast read, byte 0 in the receive buffer is a dummy
               clocked in during the command/address phase — skip it.
               check_length_alignment() guarantees data_read_len > length for
               full-duplex (it unconditionally pads by 'alignment'), so the +1
               offset is always within bounds.*/
            assert(data_read_len > length);
            memcpy(data, data_read + 1, length);
        } else {
            memcpy(data, data_read, length);
        }
    }

fail:
    return ret;
}

esp_err_t spi_nand_read_sio(spi_nand_flash_device_t *handle, uint8_t *data, uint16_t column, uint16_t length)
{
    if (!handle || !data) {
        return ESP_ERR_INVALID_ARG;
    }
    const uint32_t max_len = handle->chip.page_size ? (handle->chip.page_size + 256U) : 256U;
    if (length > max_len) {
        return ESP_ERR_INVALID_SIZE;
    }
    return spi_nand_fast_read(handle, data, column, length);
}

SPI_NAND_HOT_ATTR esp_err_t spi_nand_read(spi_nand_flash_device_t *handle, uint8_t *data, uint16_t column, uint16_t length)
{
    if (!handle || !data) {
        return ESP_ERR_INVALID_ARG;
    }
    if (length > handle->chip.page_size + 256U) {
        return ESP_ERR_INVALID_SIZE;
    }
    if (handle->config.io_mode == SPI_NAND_IO_MODE_DOUT || handle->config.io_mode == SPI_NAND_IO_MODE_DIO) {
        return spi_nand_dual_read(handle, data, column, length);
    } else if (handle->config.io_mode == SPI_NAND_IO_MODE_QOUT || handle->config.io_mode == SPI_NAND_IO_MODE_QIO) {
        return spi_nand_quad_read(handle, data, column, length);
    }
    return spi_nand_fast_read(handle, data, column, length);
}

esp_err_t spi_nand_program_execute(spi_nand_flash_device_t *handle, uint32_t page)
{
    spi_nand_transaction_t t = {
        .command = CMD_PROGRAM_EXECUTE,
        .address_bytes = 3,
        .address = page
    };

    return spi_nand_execute_transaction(handle, &t);
}

esp_err_t spi_nand_program_load(spi_nand_flash_device_t *handle, const uint8_t *data, uint16_t column, uint16_t length)
{
    if (!handle || !data) {
        return ESP_ERR_INVALID_ARG;
    }
    if (length > handle->chip.page_size + 256U) {
        return ESP_ERR_INVALID_SIZE;
    }
    const bool quad = handle->config.io_mode == SPI_NAND_IO_MODE_QOUT || handle->config.io_mode == SPI_NAND_IO_MODE_QIO;
    const uint16_t page_mask = (1U << handle->chip.log2_page_size) - 1U;
    /* Full main-data page loads reset the rest of the on-chip cache to 0xFF, skipping pre-read. */
    const bool full_main_load = (length == handle->chip.page_size) &&
                                ((column & page_mask) == 0) &&
                                ((column & handle->chip.page_size) == 0);
    uint8_t cmd = full_main_load ? (quad ? CMD_PROGRAM_LOAD_X4_RESET : CMD_PROGRAM_LOAD_RESET)
                                 : (quad ? CMD_PROGRAM_LOAD_X4 : CMD_PROGRAM_LOAD);
    uint32_t spi_flags = quad ? SPI_TRANS_MODE_QIO : 0;

    const uint8_t *data_write = data;
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 2, 0)
    bool manual_dma = false;
    spi_nand_tx_prepare_write_buffers(handle, data, length, &data_write, &manual_dma);
    if (manual_dma) {
        spi_flags |= SPI_TRANS_DMA_BUFFER_ALIGN_MANUAL;
    }
#endif

    spi_nand_transaction_t t = {
        .command = cmd,
        .address_bytes = 2,
        .address = column,
        .mosi_len = length,
        .mosi_data = data_write,
        .flags = spi_flags,
    };

    return spi_nand_execute_transaction(handle, &t);
}

esp_err_t spi_nand_erase_block(spi_nand_flash_device_t *handle, uint32_t page)
{
    spi_nand_transaction_t  t = {
        .command = CMD_ERASE_BLOCK,
        .address_bytes = 3,
        .address = page
    };

    return spi_nand_execute_transaction(handle, &t);
}

esp_err_t spi_nand_reset(spi_nand_flash_device_t *handle)
{
    spi_nand_transaction_t t = {
        .command = CMD_RESET,
    };

    return spi_nand_execute_transaction(handle, &t);
}
