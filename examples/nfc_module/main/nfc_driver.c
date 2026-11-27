/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include "nfc_driver.h"

#include <stdlib.h>
#include <string.h>

#include "esp_check.h"
#include "esp_log.h"
#include "sdkconfig.h"

#if CONFIG_NFC_MODULE_CHIP_FSV9512
#include "fsv9512.h"
#elif CONFIG_NFC_MODULE_CHIP_WS1850S
#include "ws1850s.h"
#else
#error "No NFC transceiver IC selected in menuconfig"
#endif

static const char *TAG = "nfc_driver";

struct nfc_dev {
#if CONFIG_NFC_MODULE_CHIP_FSV9512
    fsv9512_handle_t dev;
#else
    ws1850s_handle_t dev;
#endif
};

const char *nfc_driver_chip_name(void)
{
#if CONFIG_NFC_MODULE_CHIP_FSV9512
    return "FSV9512";
#else
    return "WS1850S";
#endif
}

esp_err_t nfc_driver_new(const nfc_dev_config_t *config, nfc_dev_handle_t *out_handle)
{
    ESP_RETURN_ON_FALSE(config && out_handle, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
    *out_handle = NULL;

    struct nfc_dev *ctx = calloc(1, sizeof(*ctx));
    ESP_RETURN_ON_FALSE(ctx, ESP_ERR_NO_MEM, TAG, "allocate driver context failed");

    esp_err_t ret;
#if CONFIG_NFC_MODULE_CHIP_FSV9512
    const fsv9512_config_t hw_cfg = {
        .i2c_bus = config->i2c_bus,
        .i2c_addr = config->i2c_addr,
        .scl_speed_hz = config->scl_speed_hz,
    };
    ret = fsv9512_new(&hw_cfg, &ctx->dev);
#else
    const ws1850s_config_t hw_cfg = {
        .i2c_bus = config->i2c_bus,
        .i2c_addr = config->i2c_addr,
        .scl_speed_hz = config->scl_speed_hz,
    };
    ret = ws1850s_new(&hw_cfg, &ctx->dev);
#endif
    if (ret != ESP_OK) {
        free(ctx);
        return ret;
    }

    *out_handle = ctx;
    return ESP_OK;
}

esp_err_t nfc_driver_del(nfc_dev_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
#if CONFIG_NFC_MODULE_CHIP_FSV9512
    esp_err_t ret = fsv9512_del(handle->dev);
#else
    esp_err_t ret = ws1850s_del(handle->dev);
#endif
    free(handle);
    return ret;
}

esp_err_t nfc_driver_read_version(nfc_dev_handle_t handle, uint8_t *out_version)
{
    ESP_RETURN_ON_FALSE(handle && out_version, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
#if CONFIG_NFC_MODULE_CHIP_FSV9512
    return fsv9512_read_version(handle->dev, out_version);
#else
    return ws1850s_read_version(handle->dev, out_version);
#endif
}

esp_err_t nfc_driver_rf_reset(nfc_dev_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
#if CONFIG_NFC_MODULE_CHIP_FSV9512
    return fsv9512_rf_reset(handle->dev);
#else
    return ws1850s_rf_reset(handle->dev);
#endif
}

esp_err_t nfc_driver_prepare_irq_sleep(nfc_dev_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
#if CONFIG_NFC_MODULE_CHIP_FSV9512
    return fsv9512_prepare_irq_sleep(handle->dev);
#else
    return ws1850s_prepare_irq_sleep(handle->dev);
#endif
}

esp_err_t nfc_driver_measure_signal(nfc_dev_handle_t handle, nfc_proto_t proto, uint8_t *out_strength)
{
    ESP_RETURN_ON_FALSE(handle && out_strength, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
#if CONFIG_NFC_MODULE_CHIP_FSV9512
    return fsv9512_measure_signal(handle->dev, (fsv9512_proto_t)proto, out_strength);
#else
    return ws1850s_measure_signal(handle->dev, (ws1850s_proto_t)proto, out_strength);
#endif
}

bool nfc_driver_type_b_supported(nfc_dev_handle_t handle)
{
    if (!handle) {
        return false;
    }
#if CONFIG_NFC_MODULE_CHIP_FSV9512
    return fsv9512_type_b_supported(handle->dev);
#else
    return ws1850s_type_b_supported(handle->dev);
#endif
}

bool nfc_driver_felica_supported(nfc_dev_handle_t handle)
{
    (void)handle;
#if CONFIG_NFC_MODULE_CHIP_FSV9512
    return true;
#else
    return false;
#endif
}

#if CONFIG_NFC_MODULE_CHIP_FSV9512
static void copy_from_fsv9512_card(const fsv9512_card_info_t *src, nfc_card_info_t *dst)
{
    memset(dst, 0, sizeof(*dst));
    switch (src->proto) {
    case FSV9512_PROTO_TYPE_A:
        dst->proto = NFC_PROTO_TYPE_A;
        break;
    case FSV9512_PROTO_TYPE_B:
        dst->proto = NFC_PROTO_TYPE_B;
        break;
    case FSV9512_PROTO_FELICA:
        dst->proto = NFC_PROTO_FELICA;
        break;
    default:
        dst->proto = NFC_PROTO_NONE;
        break;
    }
    dst->uid_len = src->uid_len;
    memcpy(dst->uid, src->uid, sizeof(dst->uid));
    memcpy(dst->atqa, src->atqa, sizeof(dst->atqa));
    dst->sak = src->sak;
    memcpy(dst->app_data, src->app_data, sizeof(dst->app_data));
    memcpy(dst->proto_info, src->proto_info, sizeof(dst->proto_info));
    memcpy(dst->pmm, src->pmm, sizeof(dst->pmm));
    memcpy(dst->sys_code, src->sys_code, sizeof(dst->sys_code));
}
#else
static void copy_from_ws1850s_card(const ws1850s_card_info_t *src, nfc_card_info_t *dst)
{
    memset(dst, 0, sizeof(*dst));
    switch (src->proto) {
    case WS1850S_PROTO_TYPE_A:
        dst->proto = NFC_PROTO_TYPE_A;
        break;
    case WS1850S_PROTO_TYPE_B:
        dst->proto = NFC_PROTO_TYPE_B;
        break;
    default:
        dst->proto = NFC_PROTO_NONE;
        break;
    }
    dst->uid_len = src->uid_len;
    memcpy(dst->uid, src->uid, sizeof(dst->uid));
    memcpy(dst->atqa, src->atqa, sizeof(dst->atqa));
    dst->sak = src->sak;
    memcpy(dst->app_data, src->app_data, sizeof(dst->app_data));
    memcpy(dst->proto_info, src->proto_info, sizeof(dst->proto_info));
}
#endif

esp_err_t nfc_driver_poll_type_a(nfc_dev_handle_t handle, nfc_card_info_t *card, bool use_wupa)
{
    ESP_RETURN_ON_FALSE(handle && card, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
#if CONFIG_NFC_MODULE_CHIP_FSV9512
    fsv9512_card_info_t raw = {0};
    esp_err_t ret = fsv9512_poll_type_a(handle->dev, &raw, use_wupa);
    if (ret == ESP_OK) {
        copy_from_fsv9512_card(&raw, card);
    }
    return ret;
#else
    ws1850s_card_info_t raw = {0};
    esp_err_t ret = ws1850s_poll_type_a(handle->dev, &raw, use_wupa);
    if (ret == ESP_OK) {
        copy_from_ws1850s_card(&raw, card);
    }
    return ret;
#endif
}

esp_err_t nfc_driver_halt_a(nfc_dev_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
#if CONFIG_NFC_MODULE_CHIP_FSV9512
    return fsv9512_halt_a(handle->dev);
#else
    return ws1850s_halt_a(handle->dev);
#endif
}

esp_err_t nfc_driver_poll_type_b(nfc_dev_handle_t handle, nfc_card_info_t *card, bool use_wupb)
{
    ESP_RETURN_ON_FALSE(handle && card, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
#if CONFIG_NFC_MODULE_CHIP_FSV9512
    fsv9512_card_info_t raw = {0};
    esp_err_t ret = fsv9512_poll_type_b(handle->dev, &raw, use_wupb);
    if (ret == ESP_OK) {
        copy_from_fsv9512_card(&raw, card);
    }
    return ret;
#else
    ws1850s_card_info_t raw = {0};
    esp_err_t ret = ws1850s_poll_type_b(handle->dev, &raw, use_wupb);
    if (ret == ESP_OK) {
        copy_from_ws1850s_card(&raw, card);
    }
    return ret;
#endif
}

esp_err_t nfc_driver_halt_b(nfc_dev_handle_t handle, const uint8_t pupi[4])
{
    ESP_RETURN_ON_FALSE(handle && pupi, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
#if CONFIG_NFC_MODULE_CHIP_FSV9512
    return fsv9512_halt_b(handle->dev, pupi);
#else
    return ws1850s_halt_b(handle->dev, pupi);
#endif
}

esp_err_t nfc_driver_poll_felica(nfc_dev_handle_t handle, nfc_card_info_t *card)
{
    ESP_RETURN_ON_FALSE(handle && card, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
#if CONFIG_NFC_MODULE_CHIP_FSV9512
    fsv9512_card_info_t raw = {0};
    esp_err_t ret = fsv9512_poll_felica(handle->dev, &raw);
    if (ret == ESP_OK) {
        copy_from_fsv9512_card(&raw, card);
    }
    return ret;
#else
    return ESP_ERR_NOT_SUPPORTED;
#endif
}

esp_err_t nfc_driver_read_type2_pages(nfc_dev_handle_t handle, uint8_t start_page, uint8_t out_data[16])
{
    ESP_RETURN_ON_FALSE(handle && out_data, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
#if CONFIG_NFC_MODULE_CHIP_FSV9512
    return fsv9512_read_type2_pages(handle->dev, start_page, out_data);
#else
    return ws1850s_read_type2_pages(handle->dev, start_page, out_data);
#endif
}

esp_err_t nfc_driver_read_type2_cc(nfc_dev_handle_t handle, nfc_type2_cc_t *out_cc)
{
    ESP_RETURN_ON_FALSE(handle && out_cc, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
#if CONFIG_NFC_MODULE_CHIP_FSV9512
    fsv9512_type2_cc_t raw = {0};
    esp_err_t ret = fsv9512_read_type2_cc(handle->dev, &raw);
#else
    ws1850s_type2_cc_t raw = {0};
    esp_err_t ret = ws1850s_read_type2_cc(handle->dev, &raw);
#endif
    if (ret == ESP_OK) {
        out_cc->magic = raw.magic;
        out_cc->version = raw.version;
        out_cc->mlen = raw.mlen;
        out_cc->access = raw.access;
        out_cc->user_bytes = raw.user_bytes;
        out_cc->ndef_formatted = raw.ndef_formatted;
        out_cc->writable = raw.writable;
    }
    return ret;
}

esp_err_t nfc_driver_write_type2_page(nfc_dev_handle_t handle, uint8_t page, const uint8_t data[4])
{
    ESP_RETURN_ON_FALSE(handle && data, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
#if CONFIG_NFC_MODULE_CHIP_FSV9512
    return fsv9512_write_type2_page(handle->dev, page, data);
#else
    return ws1850s_write_type2_page(handle->dev, page, data);
#endif
}

esp_err_t nfc_driver_mifare_auth(nfc_dev_handle_t handle,
                                 bool use_key_b,
                                 uint8_t block_addr,
                                 const uint8_t key[6],
                                 const uint8_t uid_last4[4])
{
    ESP_RETURN_ON_FALSE(handle && key && uid_last4, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
#if CONFIG_NFC_MODULE_CHIP_FSV9512
    return fsv9512_mifare_auth(handle->dev, use_key_b, block_addr, key, uid_last4);
#else
    return ws1850s_mifare_auth(handle->dev, use_key_b, block_addr, key, uid_last4);
#endif
}

esp_err_t nfc_driver_mifare_read_block(nfc_dev_handle_t handle, uint8_t block_addr, uint8_t out_data[16])
{
    ESP_RETURN_ON_FALSE(handle && out_data, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
#if CONFIG_NFC_MODULE_CHIP_FSV9512
    return fsv9512_mifare_read_block(handle->dev, block_addr, out_data);
#else
    return ws1850s_mifare_read_block(handle->dev, block_addr, out_data);
#endif
}

esp_err_t nfc_driver_mifare_stop_crypto(nfc_dev_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
#if CONFIG_NFC_MODULE_CHIP_FSV9512
    return fsv9512_mifare_stop_crypto(handle->dev);
#else
    return ws1850s_mifare_stop_crypto(handle->dev);
#endif
}

esp_err_t nfc_driver_rats_type_a(nfc_dev_handle_t handle, uint8_t *out_ats, size_t *io_len)
{
    ESP_RETURN_ON_FALSE(handle && out_ats && io_len, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
#if CONFIG_NFC_MODULE_CHIP_FSV9512
    return fsv9512_rats_type_a(handle->dev, out_ats, io_len);
#else
    return ws1850s_rats_type_a(handle->dev, out_ats, io_len);
#endif
}

esp_err_t nfc_driver_deselect_type_a(nfc_dev_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
#if CONFIG_NFC_MODULE_CHIP_FSV9512
    return fsv9512_deselect_type_a(handle->dev);
#else
    return ws1850s_deselect_type_a(handle->dev);
#endif
}

const char *nfc_driver_card_type_name(uint8_t sak)
{
#if CONFIG_NFC_MODULE_CHIP_FSV9512
    return fsv9512_card_type_name(sak);
#else
    return ws1850s_card_type_name(sak);
#endif
}

const char *nfc_driver_card_short_badge(const nfc_card_info_t *card)
{
    if (!card) {
        return "NFC";
    }
    if (card->proto == NFC_PROTO_TYPE_B) {
        return "TYPE B";
    }
    if (card->proto == NFC_PROTO_FELICA) {
        return "FELICA";
    }
    switch (card->sak & 0x7FU) {
    case 0x00U:
        return "TYPE 2";
    case 0x08U:
        return "M1 1K";
    case 0x09U:
        return "M1 MINI";
    case 0x10U:
    case 0x11U:
        return "MF PLUS";
    case 0x18U:
        return "M1 4K";
    case 0x20U:
        return "TYPE 4A";
    case 0x28U:
        return "M1+T4A";
    case 0x38U:
        return "M4K+T4A";
    default:
        return "14443-A";
    }
}
