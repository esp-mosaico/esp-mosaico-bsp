/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include <string.h>
#include "co5300_parlio.h"
#include "bsp/esp_mosaico.h"
#include "driver/parlio_tx.h"
#include "esp_private/parlio_tx_private.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_lcd_panel_io_interface.h"
#include "esp_memory_utils.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "hal/gpio_ll.h"

#define FRAME_BYTES (BSP_LCD_H_RES * BSP_LCD_V_RES * BSP_LCD_BITS_PER_PIXEL / 8)
#define STAGING_BYTES 4096

static const char *TAG = "co5300_parlio";

typedef struct {
    esp_lcd_panel_io_t base;
    parlio_tx_unit_handle_t tx;
    SemaphoreHandle_t lock;
    uint8_t *staging;
    size_t psram_align;
    esp_lcd_panel_io_color_trans_done_cb_t done;
    void *ctx;
    bool last_color;
} co5300_io_t;

static bool IRAM_ATTR tx_done(parlio_tx_unit_handle_t tx, const parlio_tx_done_event_data_t *event, void *arg)
{
    co5300_io_t *io = arg;
    if (!io->last_color) {
        return false;
    }
    gpio_ll_set_level(&GPIO, BSP_LCD_CS, 1);
    return io->done && io->done(&io->base, NULL, io->ctx);
}

// Only the final pixel transfer is asynchronous. Drain it before changing
// callback state, reusing the staging buffer or starting a new CS interval.
static esp_err_t send_data(co5300_io_t *io, const void *data, size_t len, bool last_color)
{
    const parlio_transmit_config_t config = {0};
    io->last_color = last_color;
    esp_err_t ret = parlio_tx_unit_transmit(io->tx, data, len * 8, &config);
    return (ret == ESP_OK && !last_color) ? parlio_tx_unit_wait_all_done(io->tx, -1) : ret;
}

// CO5300 headers and register parameters use D0 only, MSB first.
// Each pair of serial bits occupies two successive four-bit bus cycles.
static uint8_t *encode_byte(uint8_t *dst, uint8_t value)
{
    for (int i = 0; i < 4; ++i) {
        *dst++ = ((value & 0x80) >> 3) | ((value & 0x40) >> 6);
        value <<= 2;
    }
    return dst;
}

static esp_err_t send_pixels(co5300_io_t *io, const uint8_t *data, size_t len)
{
    if (esp_ptr_dma_capable(data) || (esp_ptr_dma_ext_capable(data) &&
            ((uintptr_t)data | len) % io->psram_align == 0)) {
        return send_data(io, data, len, true);
    }

    while (len > STAGING_BYTES) {
        memcpy(io->staging, data, STAGING_BYTES);
        ESP_RETURN_ON_ERROR(send_data(io, io->staging, STAGING_BYTES, false), TAG, "pixel chunk failed");
        data += STAGING_BYTES;
        len -= STAGING_BYTES;
    }
    memcpy(io->staging, data, len);
    return send_data(io, io->staging, len, true);
}

static esp_err_t transfer(esp_lcd_panel_io_t *base, int cmd, const void *data, size_t len, bool color)
{
    co5300_io_t *io = (co5300_io_t *)base;
    ESP_RETURN_ON_FALSE(!len || data, ESP_ERR_INVALID_ARG, TAG, "missing payload");
    ESP_RETURN_ON_FALSE(color ? (len && len <= FRAME_BYTES) : (len <= STAGING_BYTES / 4 - 4),
                        ESP_ERR_INVALID_SIZE, TAG, "invalid payload length");
    xSemaphoreTake(io->lock, portMAX_DELAY);
    esp_err_t ret = parlio_tx_unit_wait_all_done(io->tx, -1);
    if (ret != ESP_OK || (cmd == -1 && !len)) {
        goto out;
    }

    uint8_t *end = io->staging;
    if (cmd != -1) {
        // The CO5300 panel driver already packed opcode and address.
        for (int shift = 24; shift >= 0; shift -= 8) {
            end = encode_byte(end, (uint32_t)cmd >> shift);
        }
    }
    if (!color) {
        for (size_t i = 0; i < len; ++i) {
            end = encode_byte(end, ((const uint8_t *)data)[i]);
        }
    }
    gpio_set_level(BSP_LCD_CS, 0);
    if (end != io->staging) {
        ret = send_data(io, io->staging, end - io->staging, false);
    }
    if (ret == ESP_OK && color) {
        ret = send_pixels(io, data, len);
    }
    if (ret != ESP_OK || !color) {
        gpio_set_level(BSP_LCD_CS, 1);
    }
out:
    xSemaphoreGive(io->lock);
    return ret;
}

static esp_err_t tx_param(esp_lcd_panel_io_t *io, int cmd, const void *param, size_t len)
{
    return transfer(io, cmd, param, len, false);
}

static esp_err_t tx_color(esp_lcd_panel_io_t *io, int cmd, const void *color, size_t len)
{
    return transfer(io, cmd, color, len, true);
}

static esp_err_t register_callbacks(esp_lcd_panel_io_t *base, const esp_lcd_panel_io_callbacks_t *cbs, void *ctx)
{
    co5300_io_t *io = (co5300_io_t *)base;
#if CONFIG_PARLIO_TX_ISR_CACHE_SAFE
    ESP_RETURN_ON_FALSE(!cbs->on_color_trans_done || (esp_ptr_in_iram(cbs->on_color_trans_done) &&
                        (!ctx || esp_ptr_internal(ctx))), ESP_ERR_INVALID_ARG, TAG, "callback must be cache safe");
#endif
    xSemaphoreTake(io->lock, portMAX_DELAY);
    esp_err_t ret = parlio_tx_unit_wait_all_done(io->tx, -1);
    if (ret == ESP_OK) {
        io->done = cbs->on_color_trans_done;
        io->ctx = ctx;
    }
    xSemaphoreGive(io->lock);
    return ret;
}

static esp_err_t del_io(esp_lcd_panel_io_t *base)
{
    co5300_io_t *io = (co5300_io_t *)base;
    ESP_RETURN_ON_ERROR(parlio_tx_unit_wait_all_done(io->tx, -1), TAG, "drain failed");
    ESP_RETURN_ON_ERROR(parlio_tx_unit_disable(io->tx), TAG, "disable failed");
    ESP_RETURN_ON_ERROR(parlio_del_tx_unit(io->tx), TAG, "delete failed");
    gpio_reset_pin(BSP_LCD_CS);
    vSemaphoreDelete(io->lock);
    free(io->staging);
    free(io);
    return ESP_OK;
}

esp_err_t co5300_new_parlio_io(gpio_num_t scl, esp_lcd_panel_io_handle_t *out)
{
    co5300_io_t *io = heap_caps_calloc(1, sizeof(*io), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    ESP_RETURN_ON_FALSE(io, ESP_ERR_NO_MEM, TAG, "allocate panel IO failed");
    io->base.tx_param = tx_param;
    io->base.tx_color = tx_color;
    io->base.register_event_callbacks = register_callbacks;
    io->base.del = del_io;
    esp_err_t ret = ESP_ERR_NO_MEM;
    io->lock = xSemaphoreCreateMutex();
    io->staging = heap_caps_malloc(STAGING_BYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
    if (!io->lock || !io->staging) {
        goto fail;
    }

    const parlio_tx_unit_config_t config = {
        .clk_src = PARLIO_CLK_SRC_DEFAULT,
        .clk_in_gpio_num = -1,
        .clk_out_gpio_num = scl,
        .output_clk_freq_hz = BSP_LCD_PIXEL_CLOCK_HZ,
        .data_width = BSP_LCD_DATA_WIDTH,
        .data_gpio_nums = {BSP_LCD_DATA0, BSP_LCD_DATA1, BSP_LCD_DATA2, BSP_LCD_DATA3},
        .valid_gpio_num = BSP_LCD_CS,
        .flags.clk_gate_en = true,
        .flags.invert_valid_out = true,
        .shift_edge = PARLIO_SHIFT_EDGE_NEG,
        .bit_pack_order = PARLIO_BIT_PACK_ORDER_MSB,
        .trans_queue_depth = 1,
        .max_transfer_size = FRAME_BYTES,
    };
    ESP_GOTO_ON_ERROR(parlio_new_tx_unit(&config, &io->tx), fail, TAG, "create PARLIO TX failed");
    size_t internal_align;
    ESP_GOTO_ON_ERROR(parlio_tx_get_alignment_constraints(io->tx, &internal_align, &io->psram_align),
                      fail, TAG, "query DMA alignment failed");
    // Register writes may be any multiple of four bytes. RGB565 may end
    // on a single pixel. Padding either transfer changes the wire protocol.
    ESP_GOTO_ON_FALSE(internal_align == 1 && io->psram_align, ESP_ERR_NOT_SUPPORTED, fail, TAG,
                      "unsupported DMA alignment");
    ESP_LOGI(TAG, "CO5300 PARLIO TX at %d Hz, PSRAM alignment %zu", BSP_LCD_PIXEL_CLOCK_HZ, io->psram_align);
    // Keep internal VALID gating SCLK, but hold physical CS across the
    // separate single-line command and four-line pixel DMA transactions.
    ESP_GOTO_ON_ERROR(gpio_reset_pin(BSP_LCD_CS), fail, TAG, "detach VALID failed");
    ESP_GOTO_ON_ERROR(gpio_set_level(BSP_LCD_CS, 1), fail, TAG, "set CS failed");
    ESP_GOTO_ON_ERROR(gpio_set_direction(BSP_LCD_CS, GPIO_MODE_OUTPUT), fail, TAG, "configure CS failed");
    const parlio_tx_event_callbacks_t callbacks = {.on_trans_done = tx_done};
    ESP_GOTO_ON_ERROR(parlio_tx_unit_register_event_callbacks(io->tx, &callbacks, io), fail, TAG, "register TX callback failed");
    ESP_GOTO_ON_ERROR(parlio_tx_unit_enable(io->tx), fail, TAG, "enable PARLIO TX failed");
    *out = &io->base;
    return ESP_OK;

fail:
    if (io->tx) {
        parlio_del_tx_unit(io->tx);
        gpio_reset_pin(BSP_LCD_CS);
    }
    if (io->lock) {
        vSemaphoreDelete(io->lock);
    }
    free(io->staging);
    free(io);
    return ret;
}
