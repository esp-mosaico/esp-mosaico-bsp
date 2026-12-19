/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include "mosaico_module_dual_nfc.h"

#include <stdlib.h>
#include <string.h>

#include "bsp/subboard.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "led_strip.h"
#include "soc/soc_caps.h"

static const char *TAG = "mosaico_dual_nfc";

/* Canonical left-slot GPIOs from ESP_Mosaico_Module_Dual_Mode_NFC_V1_0 schematic (U1):
 *   NFC_IRQ = pin 12 (GPIO4  -> right GPIO5)
 *   RGB_LED = pin 8  (GPIO12 -> right GPIO10)
 */
#define DUAL_NFC_LEFT_IRQ_GPIO     GPIO_NUM_4
#define DUAL_NFC_LEFT_LED_GPIO     GPIO_NUM_12
#define FSV9512_I2C_ADDR_MIN       0x28U
#define FSV9512_I2C_ADDR_MAX       0x2FU
#define NFC_I2C_TIMEOUT_MS         100

/* FSV9512 / PN512 register definitions */
#define REG_COMMAND                0x01U
#define REG_COM_IEN                0x02U
#define REG_DIV_IEN                0x03U
#define REG_COM_IRQ                0x04U
#define REG_DIV_IRQ                0x05U
#define REG_ERROR                  0x06U
#define REG_STATUS1                0x07U
#define REG_STATUS2                0x08U
#define REG_FIFO_DATA              0x09U
#define REG_FIFO_LEVEL             0x0AU
#define REG_CONTROL                0x0CU
#define REG_BIT_FRAMING            0x0DU
#define REG_COLL                   0x0EU
#define REG_MODE                   0x11U
#define REG_TX_MODE                0x12U
#define REG_RX_MODE                0x13U
#define REG_TX_CONTROL             0x14U
#define REG_TX_AUTO                0x15U
#define REG_RX_THRESHOLD           0x18U
#define REG_DEMOD                  0x19U
#define REG_MIF_NFC                0x1CU
#define REG_CRC_RESULT_MSB         0x21U
#define REG_CRC_RESULT_LSB         0x22U
#define REG_GS_N_OFF               0x23U
#define REG_MOD_WIDTH              0x24U
#define REG_RF_CFG                 0x26U
#define REG_GS_N_ON                0x27U
#define REG_CW_GS_P                0x28U
#define REG_MOD_GS_P               0x29U
#define REG_T_MODE                 0x2AU
#define REG_T_PRESCALER            0x2BU
#define REG_T_RELOAD_HI            0x2CU
#define REG_T_RELOAD_LO            0x2DU
#define REG_VERSION                0x37U

/* Commands */
#define CMD_IDLE                   0x00U
#define CMD_CONFIG                 0x01U
#define CMD_CALC_CRC               0x03U
#define CMD_TRANSMIT               0x04U
#define CMD_RECEIVE                0x08U
#define CMD_TRANSCEIVE             0x0CU
#define CMD_AUTOCOLL               0x0DU
#define CMD_SOFT_RESET             0x0FU

struct mosaico_dual_nfc_t {
    mosaico_dual_nfc_config_t config;
    mosaico_module_mgr_slot_t slot;
    mosaico_module_lease_t lease;
    bool subboard_claimed;
    bool irq_configured;
    gpio_num_t irq_io;
    gpio_num_t led_io;
    uint8_t resolved_addr;
    uint8_t chip_version;
    mosaico_dual_nfc_mode_t mode;
    mosaico_dual_nfc_card_config_t card_cfg;
    i2c_master_dev_handle_t nfc_dev;
    led_strip_handle_t strip;
    uint8_t t2t_mem[MOSAICO_DUAL_NFC_T2T_MEM_PAGES * MOSAICO_DUAL_NFC_T2T_PAGE_SIZE];
    SemaphoreHandle_t lock;
};

static uint8_t scale_u8(uint8_t value, uint8_t brightness)
{
    return (uint8_t)(((uint16_t)value * brightness) / 255U);
}

static esp_err_t nfc_write_reg(mosaico_dual_nfc_handle_t h, uint8_t reg, uint8_t val)
{
    const uint8_t tx[2] = {reg, val};
    return i2c_master_transmit(h->nfc_dev, tx, sizeof(tx), NFC_I2C_TIMEOUT_MS);
}

static esp_err_t nfc_read_reg(mosaico_dual_nfc_handle_t h, uint8_t reg, uint8_t *out_val)
{
    return i2c_master_transmit_receive(h->nfc_dev, &reg, 1, out_val, 1, NFC_I2C_TIMEOUT_MS);
}

static esp_err_t nfc_write_fifo(mosaico_dual_nfc_handle_t h, const uint8_t *data, size_t len)
{
    if (len == 0) {
        return ESP_OK;
    }
    ESP_RETURN_ON_FALSE(len <= 64U, ESP_ERR_INVALID_SIZE, TAG, "FIFO write exceeds 64 bytes");
    uint8_t tx[1 + 64];
    tx[0] = REG_FIFO_DATA;
    memcpy(tx + 1, data, len);
    return i2c_master_transmit(h->nfc_dev, tx, 1 + len, NFC_I2C_TIMEOUT_MS);
}

static esp_err_t nfc_read_fifo(mosaico_dual_nfc_handle_t h, uint8_t *out, size_t len)
{
    if (len == 0) {
        return ESP_OK;
    }
    const uint8_t reg = REG_FIFO_DATA;
    return i2c_master_transmit_receive(h->nfc_dev, &reg, 1, out, len, NFC_I2C_TIMEOUT_MS);
}

static esp_err_t nfc_set_bits(mosaico_dual_nfc_handle_t h, uint8_t reg, uint8_t mask)
{
    uint8_t v = 0;
    ESP_RETURN_ON_ERROR(nfc_read_reg(h, reg, &v), TAG, "read reg 0x%02X failed", reg);
    return nfc_write_reg(h, reg, (uint8_t)(v | mask));
}

static esp_err_t nfc_clear_bits(mosaico_dual_nfc_handle_t h, uint8_t reg, uint8_t mask)
{
    uint8_t v = 0;
    ESP_RETURN_ON_ERROR(nfc_read_reg(h, reg, &v), TAG, "read reg 0x%02X failed", reg);
    return nfc_write_reg(h, reg, (uint8_t)(v & ~mask));
}

static esp_err_t nfc_calc_crc_a(mosaico_dual_nfc_handle_t h,
                                const uint8_t *data,
                                size_t len,
                                uint8_t out_crc[2])
{
    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_COMMAND, CMD_IDLE), TAG, "idle before CRC failed");
    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_DIV_IRQ, 0x04U), TAG, "clear CRCIRq failed");
    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_FIFO_LEVEL, 0x80U), TAG, "flush FIFO failed");
    ESP_RETURN_ON_ERROR(nfc_write_fifo(h, data, len), TAG, "load CRC FIFO failed");
    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_COMMAND, CMD_CALC_CRC), TAG, "start CalcCRC failed");

    for (int i = 0; i < 20; ++i) {
        uint8_t irq = 0;
        ESP_RETURN_ON_ERROR(nfc_read_reg(h, REG_DIV_IRQ, &irq), TAG, "poll CRCIRq failed");
        if (irq & 0x04U) {
            (void)nfc_write_reg(h, REG_COMMAND, CMD_IDLE);
            ESP_RETURN_ON_ERROR(nfc_read_reg(h, REG_CRC_RESULT_LSB, &out_crc[0]), TAG, "read CRC LSB failed");
            return nfc_read_reg(h, REG_CRC_RESULT_MSB, &out_crc[1]);
        }
        vTaskDelay(1);
    }
    return ESP_ERR_TIMEOUT;
}

/* RxCRCEn is off in reader mode for short ACKs and anticollision frames. */
static esp_err_t check_crc_a(mosaico_dual_nfc_handle_t h, const uint8_t *rx, size_t len, size_t data_len)
{
    if (len != data_len + 2U) {
        return ESP_ERR_INVALID_RESPONSE;
    }
    uint8_t crc[2];
    ESP_RETURN_ON_ERROR(nfc_calc_crc_a(h, rx, data_len, crc), TAG, "calculate response CRC failed");
    return memcmp(crc, rx + data_len, sizeof(crc)) == 0 ? ESP_OK : ESP_ERR_INVALID_CRC;
}

static esp_err_t nfc_transceive_locked(mosaico_dual_nfc_handle_t h,
                                       const uint8_t *tx_data,
                                       size_t tx_len,
                                       uint8_t tx_last_bits,
                                       uint8_t *rx_buf,
                                       size_t *inout_rx_len,
                                       uint32_t timeout_ms)
{
    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_COMMAND, CMD_IDLE), TAG, "idle failed");
    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_COM_IRQ, 0x7FU), TAG, "clear ComIrq failed");
    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_FIFO_LEVEL, 0x80U), TAG, "flush FIFO failed");
    ESP_RETURN_ON_ERROR(nfc_write_fifo(h, tx_data, tx_len), TAG, "write TX FIFO failed");
    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_BIT_FRAMING, (uint8_t)(tx_last_bits & 0x07U)),
                        TAG, "set BitFraming failed");
    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_COMMAND, CMD_TRANSCEIVE), TAG, "start Transceive failed");
    ESP_RETURN_ON_ERROR(nfc_set_bits(h, REG_BIT_FRAMING, 0x80U), TAG, "set StartSend failed");

    const int64_t deadline_us = esp_timer_get_time() + (int64_t)timeout_ms * 1000LL;
    uint8_t irq = 0;
    while (esp_timer_get_time() < deadline_us) {
        ESP_RETURN_ON_ERROR(nfc_read_reg(h, REG_COM_IRQ, &irq), TAG, "poll ComIrq failed");
        if (irq & 0x30U) { /* RxIRq (0x20) or IdleIRq (0x10) */
            break;
        }
        if (irq & 0x01U) { /* TimerIRq */
            return ESP_ERR_NOT_FOUND;
        }
        vTaskDelay(1);
    }
    (void)nfc_clear_bits(h, REG_BIT_FRAMING, 0x80U);
    if ((irq & 0x30U) == 0) {
        (void)nfc_write_reg(h, REG_COMMAND, CMD_IDLE);
        return ESP_ERR_NOT_FOUND;
    }

    uint8_t err_reg = 0;
    ESP_RETURN_ON_ERROR(nfc_read_reg(h, REG_ERROR, &err_reg), TAG, "read ErrorReg failed");
    if (err_reg & 0x13U) { /* BufferOvfl | ParityErr | ProtocolErr */
        return ESP_FAIL;
    }

    if (rx_buf && inout_rx_len) {
        uint8_t fifo_lvl = 0;
        ESP_RETURN_ON_ERROR(nfc_read_reg(h, REG_FIFO_LEVEL, &fifo_lvl), TAG, "read FIFOLevel failed");
        if (fifo_lvl > *inout_rx_len) {
            return ESP_ERR_INVALID_SIZE;
        }
        ESP_RETURN_ON_ERROR(nfc_read_fifo(h, rx_buf, fifo_lvl), TAG, "read RX FIFO failed");
        *inout_rx_len = fifo_lvl;
    }
    return ESP_OK;
}

static void update_t2t_uid(mosaico_dual_nfc_handle_t h)
{
    /* AutoColl exposes a single-size UID with a fixed first byte. */
    uint8_t *mem = h->t2t_mem;
    mem[0] = 0x08U;
    memcpy(&mem[1], h->card_cfg.uid_tail, 3);
    mem[4] = mem[0] ^ mem[1] ^ mem[2] ^ mem[3];
}

static void init_default_t2t_memory(mosaico_dual_nfc_handle_t h)
{
    memset(h->t2t_mem, 0, sizeof(h->t2t_mem));
    update_t2t_uid(h);
    h->t2t_mem[5] = 0x48U;
    /* Page 3: Capability Container (CC) for NFC Forum Type 2 Tag: NDEF Magic 0xE1, v1.0, 144B, R/W */
    h->t2t_mem[12] = 0xE1U;
    h->t2t_mem[13] = 0x10U;
    h->t2t_mem[14] = (sizeof(h->t2t_mem) - 16U) / 8U;
    h->t2t_mem[15] = 0x00U;
    /* Empty NDEF TLV terminator at Page 4 */
    h->t2t_mem[16] = 0x03U;
    h->t2t_mem[17] = 0x00U;
    h->t2t_mem[18] = 0xFEU;
}

static esp_err_t config_reader_locked(mosaico_dual_nfc_handle_t h)
{
    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_COMMAND, CMD_IDLE), TAG, "idle failed");
    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_CONTROL, 0x10U), TAG, "set Initiator=1 failed");
    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_TX_MODE, 0x00U), TAG, "set TxMode 106k failed");
    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_RX_MODE, 0x00U), TAG, "set RxMode 106k failed");
    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_MOD_WIDTH, 0x26U), TAG, "set ModWidth failed");
    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_T_MODE, 0x80U), TAG, "set TMode failed");
    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_T_PRESCALER, 0xA9U), TAG, "set TPrescaler failed");
    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_T_RELOAD_HI, 0x03U), TAG, "set TReloadHi failed");
    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_T_RELOAD_LO, 0xE8U), TAG, "set TReloadLo failed");
    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_TX_AUTO, 0x40U), TAG, "set Force100ASK failed");
    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_MODE, 0x3DU), TAG, "set ModeReg failed");
    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_RF_CFG, 0x68U), TAG, "set RFCfg 43dB failed");
    ESP_RETURN_ON_ERROR(nfc_set_bits(h, REG_TX_CONTROL, 0x03U), TAG, "enable TX1/TX2 RF failed");
    vTaskDelay(pdMS_TO_TICKS(5) ? pdMS_TO_TICKS(5) : 1);
    h->mode = MOSAICO_DUAL_NFC_MODE_READER;
    return ESP_OK;
}

static esp_err_t attach_and_probe_fsv9512(mosaico_dual_nfc_handle_t h, i2c_master_bus_handle_t bus)
{
    const uint8_t start_addr = h->config.i2c_addr ? h->config.i2c_addr : FSV9512_I2C_ADDR_MIN;
    const uint8_t end_addr = h->config.i2c_addr ? h->config.i2c_addr : FSV9512_I2C_ADDR_MAX;

    for (uint8_t addr = start_addr; addr <= end_addr; ++addr) {
        if (i2c_master_probe(bus, addr, 40) != ESP_OK) {
            continue;
        }
        const i2c_device_config_t dev_cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = addr,
            .scl_speed_hz = h->config.i2c_freq_hz,
        };
        if (i2c_master_bus_add_device(bus, &dev_cfg, &h->nfc_dev) != ESP_OK) {
            continue;
        }
        uint8_t ver = 0;
        if (nfc_read_reg(h, REG_VERSION, &ver) == ESP_OK && ver != 0x00U && ver != 0xFFU) {
            h->resolved_addr = addr;
            h->chip_version = ver;
            return ESP_OK;
        }
        esp_err_t rm_ret = bsp_subboard_remove_i2c_device(h->nfc_dev);
        if (rm_ret != ESP_OK) {
            return rm_ret;
        }
        h->nfc_dev = NULL;
    }
    return ESP_ERR_NOT_FOUND;
}

static bool nfc_cached_present_on_slot(mosaico_dual_nfc_handle_t handle)
{
    if (!handle->subboard_claimed) {
        return false;
    }
    mosaico_module_mgr_info_t info = {0};
    if (mosaico_module_mgr_get_info(handle->slot, &info) != ESP_OK ||
        info.presence != MOSAICO_MODULE_PRESENCE_PRESENT ||
        info.owner_state != MOSAICO_MODULE_OWNER_CLAIMED) {
        return false;
    }
    if (info.descriptor_state == MOSAICO_MODULE_DESCRIPTOR_VALID) {
        return info.eeprom.board_type == MOSAICO_BOARD_TYPE_DUAL_NFC;
    }
    if (!handle->config.allow_invalid_descriptor) {
        return false;
    }
    uint8_t ver = 0;
    return nfc_read_reg(handle, REG_VERSION, &ver) == ESP_OK && ver == handle->chip_version;
}

static esp_err_t release_resources(mosaico_dual_nfc_handle_t handle)
{
    if (!handle) {
        return ESP_OK;
    }
    esp_err_t first_err = ESP_OK;
    if (handle->nfc_dev) {
        /* Best-effort guard against writing to a removed/replaced board using the
         * manager's cached slot state (plus read-only VersionReg check for unprogrammed boards). */
        if (handle->resolved_addr && nfc_cached_present_on_slot(handle)) {
            (void)nfc_write_reg(handle, REG_COMMAND, CMD_IDLE);
            (void)nfc_clear_bits(handle, REG_TX_CONTROL, 0x03U);
        }
        handle->resolved_addr = 0;
        esp_err_t rm_ret = bsp_subboard_remove_i2c_device(handle->nfc_dev);
        if (rm_ret == ESP_OK) {
            handle->nfc_dev = NULL;
        } else {
            first_err = rm_ret;
        }
    }
    if (handle->strip) {
        (void)led_strip_clear(handle->strip);
        (void)led_strip_del(handle->strip);
        handle->strip = NULL;
        (void)bsp_subboard_release_output(handle->led_io);
    }
    if (handle->irq_configured) {
        (void)gpio_reset_pin(handle->irq_io);
        handle->irq_configured = false;
    }
    if (first_err != ESP_OK) {
        return first_err;
    }
    if (handle->subboard_claimed) {
        esp_err_t ret = mosaico_module_mgr_release(&handle->lease);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Release slot %s failed: %s",
                     mosaico_module_mgr_slot_to_name(handle->slot), esp_err_to_name(ret));
            return ret;
        }
        handle->subboard_claimed = false;
        handle->lease = (mosaico_module_lease_t) {0};
    }
    return ESP_OK;
}

static esp_err_t retry_failed_open(void *ctx)
{
    return mosaico_dual_nfc_close(ctx);
}

esp_err_t mosaico_dual_nfc_open(const mosaico_dual_nfc_config_t *config,
                                mosaico_dual_nfc_handle_t *out_handle)
{
    ESP_RETURN_ON_FALSE(out_handle, ESP_ERR_INVALID_ARG, TAG, "output handle is null");
    *out_handle = NULL;

    mosaico_dual_nfc_config_t active =
        config ? *config : (mosaico_dual_nfc_config_t)MOSAICO_DUAL_NFC_DEFAULT_CONFIG();
    ESP_RETURN_ON_FALSE(
        (active.slot == MOSAICO_MODULE_MGR_SLOT_AUTO ||
         (active.slot >= MOSAICO_MODULE_MGR_SLOT_LEFT && active.slot < MOSAICO_MODULE_MGR_SLOT_COUNT)) &&
            active.discovery_timeout_ms > 0 &&
            active.i2c_freq_hz > 0 && active.i2c_freq_hz <= 400000 &&
            (active.i2c_addr == 0 || (active.i2c_addr >= 0x08 && active.i2c_addr <= 0x77)) &&
            (!active.allow_invalid_descriptor || active.slot != MOSAICO_MODULE_MGR_SLOT_AUTO),
        ESP_ERR_INVALID_ARG, TAG, "invalid dual-mode NFC configuration");

    ESP_RETURN_ON_ERROR(mosaico_module_mgr_init(NULL), TAG, "initialize module manager failed");

    mosaico_dual_nfc_handle_t handle =
        heap_caps_calloc(1, sizeof(*handle), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_NO_MEM, TAG, "allocate dual-mode NFC handle failed");
    handle->config = active;
    handle->card_cfg = (mosaico_dual_nfc_card_config_t) {
        .uid_tail = {0x31, 0x5A, 0x9E},
        .atqa = 0x0004U,
        .sak = 0x00U,
    };
    init_default_t2t_memory(handle);

    handle->lock = xSemaphoreCreateMutex();
    if (!handle->lock) {
        heap_caps_free(handle);
        return ESP_ERR_NO_MEM;
    }

    const mosaico_module_mgr_claim_config_t claim_cfg = {
        .expected_type = MOSAICO_BOARD_TYPE_DUAL_NFC,
        .slot = active.slot,
        .timeout_ms = active.discovery_timeout_ms,
        .flags = active.allow_invalid_descriptor ? MOSAICO_MODULE_CLAIM_ALLOW_INVALID_DESCRIPTOR : 0U,
    };
    esp_err_t ret = mosaico_module_mgr_claim(&claim_cfg, &handle->lease);
    if (ret != ESP_OK) {
        goto fail;
    }
    handle->slot = handle->lease.slot;
    handle->subboard_claimed = true;

    if (active.i2c_addr == 0U) {
        /* Best-effort diagnostic when the peer slot already has a valid NFC descriptor;
         * shared I2C cannot prevent conflicts from unscanned, unprogrammed, or later-plugged boards. */
        const mosaico_module_mgr_slot_t other_slot =
            (handle->slot == MOSAICO_MODULE_MGR_SLOT_LEFT)
                ? MOSAICO_MODULE_MGR_SLOT_RIGHT
                : MOSAICO_MODULE_MGR_SLOT_LEFT;
        mosaico_module_mgr_info_t other_info = {0};
        if (mosaico_module_mgr_get_info(other_slot, &other_info) == ESP_OK &&
            other_info.presence == MOSAICO_MODULE_PRESENCE_PRESENT &&
            other_info.descriptor_state == MOSAICO_MODULE_DESCRIPTOR_VALID &&
            other_info.eeprom.board_type == MOSAICO_BOARD_TYPE_DUAL_NFC) {
            ESP_LOGE(TAG, "Dual-Mode NFC detected in both slots on shared I2C bus; "
                          "keep only one NFC module connected or configure distinct i2c_addr");
            ret = ESP_ERR_INVALID_STATE;
            goto fail;
        }
    }

    const bsp_subboard_slot_t bsp_slot = (bsp_subboard_slot_t)handle->slot;
    handle->irq_io = bsp_subboard_map_gpio(bsp_slot, DUAL_NFC_LEFT_IRQ_GPIO);
    handle->led_io = bsp_subboard_map_gpio(bsp_slot, DUAL_NFC_LEFT_LED_GPIO);

    (void)gpio_reset_pin(handle->irq_io);
    const gpio_config_t irq_cfg = {
        .pin_bit_mask = BIT64(handle->irq_io),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ret = gpio_config(&irq_cfg);
    if (ret != ESP_OK) {
        goto fail;
    }
    handle->irq_configured = true;

    /* Allow RC reset network (R3=10k, C2=100nF -> tau=1ms) to release NRSTPD cleanly. */
    vTaskDelay(pdMS_TO_TICKS(10) ? pdMS_TO_TICKS(10) : 1);

    i2c_master_bus_handle_t bus = bsp_subboard_get_i2c_bus();
    if (!bus) {
        ret = ESP_ERR_INVALID_STATE;
        goto fail;
    }
    ret = attach_and_probe_fsv9512(handle, bus);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "FSV9512 not found on subboard I2C (0x28..0x2F)");
        goto fail;
    }

    ret = nfc_write_reg(handle, REG_COMMAND, CMD_SOFT_RESET);
    if (ret != ESP_OK) {
        goto fail;
    }
    vTaskDelay(pdMS_TO_TICKS(15) ? pdMS_TO_TICKS(15) : 1);

    ret = config_reader_locked(handle);
    if (ret != ESP_OK) {
        goto fail;
    }

    if (active.enable_led) {
        (void)gpio_reset_pin(handle->led_io);
        const led_strip_config_t strip_cfg = {
            .strip_gpio_num = handle->led_io,
            .max_leds = 1,
            .led_model = LED_MODEL_WS2812,
            .color_component_format = LED_STRIP_COLOR_COMPONENT_FMT_GRB,
        };
        const led_strip_rmt_config_t rmt_cfg = {
            .clk_src = RMT_CLK_SRC_DEFAULT,
            .resolution_hz = 10 * 1000 * 1000,
            .mem_block_symbols = 48,
            .flags.with_dma = false,
        };
        ret = led_strip_new_rmt_device(&strip_cfg, &rmt_cfg, &handle->strip);
        if (ret != ESP_OK) {
            goto fail;
        }
        (void)led_strip_clear(handle->strip);
    }

    ESP_LOGI(TAG, "Dual-Mode NFC ready: slot=%s FSV9512=0x%02X(ver=0x%02X) IRQ=%d LED=%d",
             mosaico_module_mgr_slot_to_name(handle->slot),
             handle->resolved_addr, handle->chip_version,
             handle->irq_io, handle->led_io);
    *out_handle = handle;
    return ESP_OK;

fail:
    if (release_resources(handle) != ESP_OK) {
        /* Keep ownership of the lease until all resources are detached. */
        ESP_ERROR_CHECK_WITHOUT_ABORT(mosaico_module_mgr_defer_cleanup(
            &handle->lease, retry_failed_open, handle));
        return ret;
    }
    vSemaphoreDelete(handle->lock);
    heap_caps_free(handle);
    return ret;
}

esp_err_t mosaico_dual_nfc_get_chip_version(mosaico_dual_nfc_handle_t handle,
                                            uint8_t *out_version)
{
    ESP_RETURN_ON_FALSE(handle && out_version, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
    *out_version = handle->chip_version;
    return ESP_OK;
}

esp_err_t mosaico_dual_nfc_start_reader(mosaico_dual_nfc_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    esp_err_t ret = config_reader_locked(handle);
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_dual_nfc_poll_tag(mosaico_dual_nfc_handle_t handle,
                                    mosaico_dual_nfc_tag_t *out_tag)
{
    ESP_RETURN_ON_FALSE(handle && out_tag, ESP_ERR_INVALID_ARG, TAG, "invalid poll arguments");

    xSemaphoreTake(handle->lock, portMAX_DELAY);
    if (handle->mode != MOSAICO_DUAL_NFC_MODE_READER) {
        esp_err_t mret = config_reader_locked(handle);
        if (mret != ESP_OK) {
            xSemaphoreGive(handle->lock);
            return mret;
        }
    }

    (void)nfc_clear_bits(handle, REG_STATUS2, 0x08U); /* Clear MFCrypto1On */
    (void)nfc_clear_bits(handle, REG_TX_MODE, 0x80U);
    (void)nfc_clear_bits(handle, REG_RX_MODE, 0x80U);

    const uint8_t wupa = 0x52U;
    uint8_t atqa[2] = {0};
    size_t rx_len = sizeof(atqa);
    esp_err_t ret = nfc_transceive_locked(handle, &wupa, 1, 7, atqa, &rx_len, 35);
    if (ret != ESP_OK || rx_len != 2U) {
        xSemaphoreGive(handle->lock);
        return ESP_ERR_NOT_FOUND;
    }

    mosaico_dual_nfc_tag_t tag = {
        .atqa = (uint16_t)(atqa[0] | ((uint16_t)atqa[1] << 8)),
    };

    for (uint8_t cascade = 0; cascade < 3U; ++cascade) {
        const uint8_t sel_cmd = (uint8_t)(0x93U + 2U * cascade);
        const uint8_t anticoll[2] = {sel_cmd, 0x20U};
        uint8_t cl_uid[5] = {0};
        rx_len = sizeof(cl_uid);
        ret = nfc_transceive_locked(handle, anticoll, 2, 0, cl_uid, &rx_len, 40);
        if (ret != ESP_OK || rx_len != 5U) {
            xSemaphoreGive(handle->lock);
            return ESP_ERR_NOT_FOUND;
        }
        if ((uint8_t)(cl_uid[0] ^ cl_uid[1] ^ cl_uid[2] ^ cl_uid[3]) != cl_uid[4]) {
            xSemaphoreGive(handle->lock);
            return ESP_ERR_INVALID_CRC;
        }

        uint8_t sel_pkt[9] = {sel_cmd, 0x70U, cl_uid[0], cl_uid[1], cl_uid[2], cl_uid[3], cl_uid[4], 0, 0};
        ret = nfc_calc_crc_a(handle, sel_pkt, 7, &sel_pkt[7]);
        if (ret != ESP_OK) {
            xSemaphoreGive(handle->lock);
            return ret;
        }

        uint8_t sak_rx[3] = {0};
        rx_len = sizeof(sak_rx);
        ret = nfc_transceive_locked(handle, sel_pkt, sizeof(sel_pkt), 0, sak_rx, &rx_len, 40);
        if (ret == ESP_OK) {
            ret = check_crc_a(handle, sak_rx, rx_len, 1U);
        }
        if (ret != ESP_OK) {
            xSemaphoreGive(handle->lock);
            return ret;
        }
        tag.sak = sak_rx[0];

        if ((tag.sak & 0x04U) != 0) {
            if (cascade == 2U || cl_uid[0] != 0x88U) {
                xSemaphoreGive(handle->lock);
                return ESP_ERR_INVALID_RESPONSE;
            }
            memcpy(&tag.uid[tag.uid_len], &cl_uid[1], 3);
            tag.uid_len += 3U;
        } else {
            memcpy(&tag.uid[tag.uid_len], &cl_uid[0], 4);
            tag.uid_len += 4U;
            break;
        }
    }

    *out_tag = tag;
    xSemaphoreGive(handle->lock);
    return ESP_OK;
}

esp_err_t mosaico_dual_nfc_tag_read_pages(mosaico_dual_nfc_handle_t handle,
                                          uint8_t page_addr,
                                          uint8_t out_16bytes[16])
{
    ESP_RETURN_ON_FALSE(handle && out_16bytes, ESP_ERR_INVALID_ARG, TAG, "invalid read arguments");

    xSemaphoreTake(handle->lock, portMAX_DELAY);
    if (handle->mode != MOSAICO_DUAL_NFC_MODE_READER) {
        xSemaphoreGive(handle->lock);
        return ESP_ERR_INVALID_STATE;
    }
    uint8_t cmd[4] = {0x30U, page_addr, 0, 0};
    esp_err_t ret = nfc_calc_crc_a(handle, cmd, 2, &cmd[2]);
    uint8_t rx[18] = {0};
    size_t rx_len = sizeof(rx);
    if (ret == ESP_OK) {
        ret = nfc_transceive_locked(handle, cmd, sizeof(cmd), 0, rx, &rx_len, 50);
    }
    if (ret == ESP_OK) {
        ret = check_crc_a(handle, rx, rx_len, 16U);
    }
    if (ret == ESP_OK) {
        memcpy(out_16bytes, rx, 16);
    }
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_dual_nfc_tag_write_page(mosaico_dual_nfc_handle_t handle,
                                          uint8_t page_addr,
                                          const uint8_t page_data[4])
{
    ESP_RETURN_ON_FALSE(handle && page_data, ESP_ERR_INVALID_ARG, TAG, "invalid write arguments");

    xSemaphoreTake(handle->lock, portMAX_DELAY);
    if (handle->mode != MOSAICO_DUAL_NFC_MODE_READER) {
        xSemaphoreGive(handle->lock);
        return ESP_ERR_INVALID_STATE;
    }
    uint8_t cmd[8] = {0xA2U, page_addr, page_data[0], page_data[1], page_data[2], page_data[3], 0, 0};
    esp_err_t ret = nfc_calc_crc_a(handle, cmd, 6, &cmd[6]);
    uint8_t ack[2] = {0};
    size_t rx_len = sizeof(ack);
    if (ret == ESP_OK) {
        ret = nfc_transceive_locked(handle, cmd, sizeof(cmd), 0, ack, &rx_len, 50);
    }
    if (ret == ESP_OK && (rx_len != 1U || (ack[0] & 0x0FU) != 0x0AU)) {
        ret = ESP_FAIL;
    }
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_dual_nfc_tag_halt(mosaico_dual_nfc_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    if (handle->mode != MOSAICO_DUAL_NFC_MODE_READER) {
        xSemaphoreGive(handle->lock);
        return ESP_ERR_INVALID_STATE;
    }
    uint8_t cmd[4] = {0x50U, 0x00U, 0, 0};
    esp_err_t ret = nfc_calc_crc_a(handle, cmd, 2, &cmd[2]);
    if (ret == ESP_OK) {
        size_t rx_len = 0;
        (void)nfc_transceive_locked(handle, cmd, sizeof(cmd), 0, NULL, &rx_len, 15);
    }
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_dual_nfc_emulate_set_ndef_uri(mosaico_dual_nfc_handle_t handle,
                                                uint8_t uri_prefix_code,
                                                const char *payload)
{
    ESP_RETURN_ON_FALSE(handle && payload, ESP_ERR_INVALID_ARG, TAG, "invalid NDEF arguments");
    const size_t text_len = strnlen(payload, sizeof(handle->t2t_mem));
    const bool is_text = (uri_prefix_code == MOSAICO_DUAL_NFC_NDEF_TEXT);
    const size_t rec_payload_len = is_text ? (3U + text_len) : (1U + text_len);
    const size_t ndef_len = 4U + rec_payload_len;
    const size_t avail = sizeof(handle->t2t_mem) - 16U - 3U;
    ESP_RETURN_ON_FALSE(ndef_len <= avail && rec_payload_len <= 255U,
                        ESP_ERR_INVALID_SIZE, TAG, "NDEF payload too long for Type 2 buffer");

    xSemaphoreTake(handle->lock, portMAX_DELAY);
    memset(&handle->t2t_mem[16], 0, sizeof(handle->t2t_mem) - 16U);
    size_t p = 16U;
    handle->t2t_mem[p++] = 0x03U; /* NDEF Message TLV */
    handle->t2t_mem[p++] = (uint8_t)ndef_len;
    handle->t2t_mem[p++] = 0xD1U; /* MB=1, ME=1, SR=1, TNF=0x01 (Well-Known) */
    handle->t2t_mem[p++] = 0x01U; /* Type Length = 1 */
    handle->t2t_mem[p++] = (uint8_t)rec_payload_len;
    if (is_text) {
        handle->t2t_mem[p++] = 'T';
        handle->t2t_mem[p++] = 0x02U; /* UTF-8, 2-byte language code "en" */
        handle->t2t_mem[p++] = 'e';
        handle->t2t_mem[p++] = 'n';
    } else {
        handle->t2t_mem[p++] = 'U';
        handle->t2t_mem[p++] = uri_prefix_code;
    }
    memcpy(&handle->t2t_mem[p], payload, text_len);
    p += text_len;
    handle->t2t_mem[p] = 0xFEU; /* Terminator TLV */
    xSemaphoreGive(handle->lock);
    return ESP_OK;
}

static esp_err_t enter_autocoll_locked(mosaico_dual_nfc_handle_t h)
{
    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_COMMAND, CMD_IDLE), TAG, "idle failed");
    ESP_RETURN_ON_ERROR(nfc_clear_bits(h, REG_TX_CONTROL, 0x03U), TAG, "disable own RF failed");
    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_CONTROL, 0x00U), TAG, "set Initiator=0 failed");
    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_MODE, 0x39U), TAG, "set target ModeReg failed");
    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_TX_MODE, 0x80U), TAG, "set target TxCRCEn failed");
    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_RX_MODE, 0x80U), TAG, "set target RxCRCEn failed");
    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_TX_AUTO, 0x04U), TAG, "set WakeUpOnRF failed");
    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_MIF_NFC, 0x62U), TAG, "set MifNFCReg failed");

    /* Write 25-byte Config block: SENS_RES(2) + NFCID1(3) + SEL_RES(1) + FeliCa(18) + NFCID3(1) */
    uint8_t cfg25[25] = {0};
    cfg25[0] = (uint8_t)(h->card_cfg.atqa & 0xFFU);
    cfg25[1] = (uint8_t)((h->card_cfg.atqa >> 8) & 0xFFU);
    cfg25[2] = h->card_cfg.uid_tail[0];
    cfg25[3] = h->card_cfg.uid_tail[1];
    cfg25[4] = h->card_cfg.uid_tail[2];
    cfg25[5] = h->card_cfg.sak;
    cfg25[6] = 0x01U;
    cfg25[7] = 0xFEU;
    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_FIFO_LEVEL, 0x80U), TAG, "flush FIFO failed");
    ESP_RETURN_ON_ERROR(nfc_write_fifo(h, cfg25, sizeof(cfg25)), TAG, "load Config 25B failed");
    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_COMMAND, CMD_CONFIG), TAG, "exec Config cmd failed");
    vTaskDelay(pdMS_TO_TICKS(3) ? pdMS_TO_TICKS(3) : 1);

    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_COM_IRQ, 0x7FU), TAG, "clear ComIrq failed");
    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_FIFO_LEVEL, 0x80U), TAG, "flush FIFO failed");
    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_BIT_FRAMING, 0), TAG, "clear target framing failed");
    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_DIV_IRQ, 0x01U), TAG, "clear RFOffIRq failed");
    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_COMMAND, CMD_AUTOCOLL), TAG, "start AutoColl failed");
    h->mode = MOSAICO_DUAL_NFC_MODE_CARD_EMULATION;
    return ESP_OK;
}

esp_err_t mosaico_dual_nfc_start_card_emulation(mosaico_dual_nfc_handle_t handle,
                                                const mosaico_dual_nfc_card_config_t *card_cfg)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    if (card_cfg) {
        handle->card_cfg = *card_cfg;
        update_t2t_uid(handle);
    }
    esp_err_t ret = enter_autocoll_locked(handle);
    xSemaphoreGive(handle->lock);
    return ret;
}

static esp_err_t target_reply_locked(mosaico_dual_nfc_handle_t h, const uint8_t *data,
                                      size_t len, bool short_frame)
{
    if (short_frame) {
        ESP_RETURN_ON_ERROR(nfc_clear_bits(h, REG_TX_MODE, 0x80U), TAG, "disable ACK CRC failed");
    }
    const uint8_t bits = short_frame ? 4U : 0U;
    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_COM_IRQ, 0x7FU), TAG, "clear TX flags failed");
    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_FIFO_LEVEL, 0x80U), TAG, "flush TX FIFO failed");
    ESP_RETURN_ON_ERROR(nfc_write_fifo(h, data, len), TAG, "load reply failed");
    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_BIT_FRAMING, bits), TAG, "set framing failed");
    uint8_t command;
    ESP_RETURN_ON_ERROR(nfc_read_reg(h, REG_COMMAND, &command), TAG, "read command failed");
    if ((command & 0x0FU) != CMD_TRANSCEIVE) {
        ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_COMMAND, CMD_TRANSCEIVE), TAG, "start target TX failed");
    }
    ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_BIT_FRAMING, 0x80U | bits), TAG, "start reply failed");
    const int64_t deadline = esp_timer_get_time() + 10000;
    while (esp_timer_get_time() < deadline) {
        uint8_t irq;
        ESP_RETURN_ON_ERROR(nfc_read_reg(h, REG_COM_IRQ, &irq), TAG, "poll reply failed");
        if (irq & 0x60U) { /* TxIRq or next RxIRq. Preserve any pending receive. */
            ESP_RETURN_ON_ERROR(nfc_write_reg(h, REG_BIT_FRAMING, 0), TAG, "reset framing failed");
            if (short_frame) {
                ESP_RETURN_ON_ERROR(nfc_set_bits(h, REG_TX_MODE, 0x80U), TAG, "restore CRC failed");
            }
            return nfc_write_reg(h, REG_COM_IRQ, 0x40U);
        }
    }
    return ESP_ERR_TIMEOUT;
}

static esp_err_t service_target_locked(mosaico_dual_nfc_handle_t h, bool *handled)
{
    uint8_t irq, field_irq;
    ESP_RETURN_ON_ERROR(nfc_read_reg(h, REG_DIV_IRQ, &field_irq), TAG, "read RF events failed");
    if (field_irq & 0x01U) { /* RFOffIRq: the phone may leave without HLTA. */
        return enter_autocoll_locked(h);
    }
    ESP_RETURN_ON_ERROR(nfc_read_reg(h, REG_COM_IRQ, &irq), TAG, "poll target failed");
    if (!(irq & 0x20U)) {
        return (irq & 0x02U) ? ESP_ERR_INVALID_RESPONSE : ESP_OK;
    }

    uint8_t error, len;
    ESP_RETURN_ON_ERROR(nfc_read_reg(h, REG_ERROR, &error), TAG, "read target error failed");
    if (error) {
        return (error & 0x04U) ? ESP_ERR_INVALID_CRC : ESP_ERR_INVALID_RESPONSE;
    }
    ESP_RETURN_ON_ERROR(nfc_read_reg(h, REG_FIFO_LEVEL, &len), TAG, "read target length failed");
    uint8_t cmd[6];
    if (len != 2U && len != sizeof(cmd)) {
        return ESP_ERR_INVALID_SIZE;
    }
    ESP_RETURN_ON_ERROR(nfc_read_fifo(h, cmd, len), TAG, "read target command failed");
    *handled = true;
    if (cmd[0] == 0x50U && len == 2U && cmd[1] == 0U) {
        return enter_autocoll_locked(h);
    }
    const size_t page = cmd[1];
    if (cmd[0] == 0x30U && len == 2U && page < MOSAICO_DUAL_NFC_T2T_MEM_PAGES) {
        uint8_t response[16];
        for (size_t i = 0; i < sizeof(response); ++i) {
            response[i] = h->t2t_mem[(page * 4U + i) % sizeof(h->t2t_mem)];
        }
        return target_reply_locked(h, response, sizeof(response), false);
    }
    const bool writable = cmd[0] == 0xA2U && len == 6U && page >= 4U &&
                          page < MOSAICO_DUAL_NFC_T2T_MEM_PAGES;
    if (writable) {
        memcpy(&h->t2t_mem[page * 4U], &cmd[2], 4U);
    }
    const uint8_t ack = writable ? 0x0AU : 0x00U;
    return target_reply_locked(h, &ack, 1, true);
}

esp_err_t mosaico_dual_nfc_emulate_step(mosaico_dual_nfc_handle_t handle,
                                        uint32_t timeout_ms,
                                        bool *out_interacted)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    if (out_interacted) {
        *out_interacted = false;
    }

    xSemaphoreTake(handle->lock, portMAX_DELAY);
    if (handle->mode != MOSAICO_DUAL_NFC_MODE_CARD_EMULATION) {
        xSemaphoreGive(handle->lock);
        return ESP_ERR_INVALID_STATE;
    }

    const int64_t deadline_us = esp_timer_get_time() + (int64_t)timeout_ms * 1000LL;
    bool interacted = false;

    esp_err_t ret = ESP_OK;
    do {
        bool handled = false;
        ret = service_target_locked(handle, &handled);
        if (ret != ESP_OK) {
            /* Restore CRC and framing even when a short ACK failed mid-frame. */
            esp_err_t recovery = enter_autocoll_locked(handle);
            if (recovery != ESP_OK) {
                handle->mode = MOSAICO_DUAL_NFC_MODE_IDLE;
                ret = recovery;
            }
            break;
        }
        interacted |= handled;
        if (!handled && timeout_ms) {
            vTaskDelay(1);
        }
    } while (esp_timer_get_time() < deadline_us);

    if (out_interacted) {
        *out_interacted = interacted;
    }
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_dual_nfc_stop_rf(mosaico_dual_nfc_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    esp_err_t ret = nfc_write_reg(handle, REG_COMMAND, CMD_IDLE);
    if (ret == ESP_OK) {
        ret = nfc_clear_bits(handle, REG_TX_CONTROL, 0x03U);
    }
    if (ret == ESP_OK) {
        handle->mode = MOSAICO_DUAL_NFC_MODE_IDLE;
    }
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_dual_nfc_set_led(mosaico_dual_nfc_handle_t handle,
                                   uint8_t r,
                                   uint8_t g,
                                   uint8_t b)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    if (!handle->strip) {
        xSemaphoreGive(handle->lock);
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t ret = led_strip_set_pixel(handle->strip, 0,
                                        scale_u8(r, handle->config.led_brightness),
                                        scale_u8(g, handle->config.led_brightness),
                                        scale_u8(b, handle->config.led_brightness));
    if (ret == ESP_OK) {
        ret = led_strip_refresh(handle->strip);
    }
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_dual_nfc_get_slot(mosaico_dual_nfc_handle_t handle,
                                    mosaico_module_mgr_slot_t *out_slot)
{
    ESP_RETURN_ON_FALSE(handle && out_slot, ESP_ERR_INVALID_ARG, TAG, "invalid slot query");
    *out_slot = handle->slot;
    return ESP_OK;
}

esp_err_t mosaico_dual_nfc_close(mosaico_dual_nfc_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    const mosaico_module_mgr_slot_t slot = handle->slot;
    esp_err_t ret = release_resources(handle);
    if (ret != ESP_OK) {
        xSemaphoreGive(handle->lock);
        return ret;
    }
    xSemaphoreGive(handle->lock);
    vSemaphoreDelete(handle->lock);
    heap_caps_free(handle);
    ESP_LOGI(TAG, "Dual-Mode NFC closed: slot=%s", mosaico_module_mgr_slot_to_name(slot));
    return ESP_OK;
}
