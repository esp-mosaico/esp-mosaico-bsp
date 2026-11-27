/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include "ws1850s.h"

#include <stdlib.h>
#include <string.h>

#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "ws1850s";

/* WS1850S register map (datasheet Table 3.1) */
#define REG_COMMAND         0x01U
#define REG_COM_IEN         0x02U
#define REG_DIV_IEN         0x03U
#define REG_COM_IRQ         0x04U
#define REG_DIV_IRQ         0x05U
#define REG_ERROR           0x06U
#define REG_STATUS2         0x08U
#define REG_FIFO_DATA       0x09U
#define REG_FIFO_LEVEL      0x0AU
#define REG_CONTROL         0x0CU
#define REG_BIT_FRAMING     0x0DU
#define REG_COLL            0x0EU

#define REG_MODE            0x11U
#define REG_TX_MODE         0x12U
#define REG_RX_MODE         0x13U
#define REG_TX_CONTROL      0x14U
#define REG_TX_ASK          0x15U
#define REG_TYPE_B          0x1EU

#define REG_CRC_RESULT_H    0x21U
#define REG_CRC_RESULT_L    0x22U
#define REG_MOD_WIDTH       0x24U
#define REG_RF_CFG          0x26U
#define REG_CW_GSP          0x28U
#define REG_MOD_GSP         0x29U
#define REG_T_MODE          0x2AU
#define REG_T_PRESCALER     0x2BU
#define REG_T_RELOAD_H      0x2CU
#define REG_T_RELOAD_L      0x2DU

#define REG_VERSION         0x37U

/* CommandReg (0x01) command codes & bits */
#define CMD_IDLE            0x00U
#define CMD_CALC_CRC        0x03U
#define CMD_TRANSCEIVE      0x0CU
#define CMD_MF_AUTHENT      0x0EU
#define CMD_SOFT_RESET      0x0FU
#define CMD_POWER_DOWN_BIT  0x10U

/* ComIrqReg (0x04) bits */
#define IRQ_TIMER           0x01U
#define IRQ_IDLE            0x10U
#define IRQ_RX              0x20U

/* DivIrqReg (0x05) bits */
#define DIV_IRQ_CRC         0x04U

/* ErrorReg (0x06) bits */
#define ERR_PROTOCOL        0x01U
#define ERR_PARITY          0x02U
#define ERR_COLL            0x08U
#define ERR_BUFFER_OVFL     0x10U

/* Status2Reg (0x08) bits */
#define STATUS2_MF_CRYPTO1  0x08U

/* FIFOLevelReg (0x0A) bits */
#define FIFO_FLUSH_BIT      0x80U
#define FIFO_LEVEL_MASK     0x7FU
#define FIFO_MAX_BYTES      64U

/* BitFramingReg (0x0D) bits */
#define BIT_FRAMING_START   0x80U

/* CollReg (0x0E) bits */
#define COLL_VALUES_AFTER   0x80U

/* TxControlReg (0x14) bits */
#define TX_CTRL_ANTENNA     0x03U

/* ISO/IEC 14443-3A, Type 2, MIFARE Classic & ISO/IEC 14443-4A commands */
#define PICC_CMD_REQA       0x26U
#define PICC_CMD_WUPA       0x52U
#define PICC_CMD_SEL_CL1    0x93U
#define PICC_CMD_SEL_CL2    0x95U
#define PICC_CMD_SEL_CL3    0x97U
#define PICC_CMD_HLTA       0x50U
#define PICC_CMD_READ_T2    0x30U
#define PICC_CMD_WRITE_T2   0xA2U
#define PICC_CMD_MF_AUTH_A  0x60U
#define PICC_CMD_MF_AUTH_B  0x61U
#define PICC_CMD_RATS       0xE0U
#define PICC_CMD_DESELECT   0xC2U
#define PICC_CASCADE_TAG    0x88U
#define TYPE2_ACK_NIBBLE    0x0AU

/* ISO/IEC 14443-3B commands & constants */
#define PICC_CMD_APF_B      0x05U
#define PICC_CMD_HLTB       0x50U
#define PICC_ATQB_PREFIX    0x50U
#define TYPEB_PARAM_REQB    0x00U
#define TYPEB_PARAM_WUPB    0x08U
#define TYPEB_REG_DEFAULT   0x10U   /* EOFSOFWidth=1, lenient SOF/EOF Rx */
#define TYPEB_CW_GSP        0x3FU   /* Max carrier conductance for Type B */
#define TYPEB_MOD_GSP       0x1AU   /* ~10% ASK modulation depth */

#define I2C_XFER_TIMEOUT_MS  50
#define RF_POLL_TIMEOUT_US   90000
#define CRC_TIMEOUT_US       15000
#define TIMER_RELOAD_POLL    1000U   /* ~25 ms at ~40 kHz timer clock */
#define TIMER_RELOAD_WRITE   2400U   /* ~60 ms for Type 2 EEPROM write */
#define TYPE2_EEPROM_WAIT_MS 5
#define RF_MODE_SETTLE_MS    5

struct ws1850s_dev {
    i2c_master_dev_handle_t i2c_dev;
    uint8_t i2c_addr;
    ws1850s_proto_t rf_mode;
    bool type_b_supported;
};

static esp_err_t write_reg(ws1850s_handle_t dev, uint8_t reg, uint8_t value)
{
    const uint8_t frame[2] = {reg, value};
    return i2c_master_transmit(dev->i2c_dev, frame, sizeof(frame), I2C_XFER_TIMEOUT_MS);
}

static esp_err_t write_reg_buf(ws1850s_handle_t dev, uint8_t reg, const uint8_t *data, size_t len)
{
    if (len == 0 || len > FIFO_MAX_BYTES) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t frame[1 + FIFO_MAX_BYTES];
    frame[0] = reg;
    memcpy(&frame[1], data, len);
    return i2c_master_transmit(dev->i2c_dev, frame, 1 + len, I2C_XFER_TIMEOUT_MS);
}

static esp_err_t read_reg(ws1850s_handle_t dev, uint8_t reg, uint8_t *out_value)
{
    return i2c_master_transmit_receive(dev->i2c_dev, &reg, 1, out_value, 1, I2C_XFER_TIMEOUT_MS);
}

static esp_err_t read_reg_buf(ws1850s_handle_t dev, uint8_t reg, uint8_t *out_data, size_t len)
{
    if (len == 0 || len > FIFO_MAX_BYTES) {
        return ESP_ERR_INVALID_ARG;
    }
    return i2c_master_transmit_receive(dev->i2c_dev, &reg, 1, out_data, len, I2C_XFER_TIMEOUT_MS);
}

static esp_err_t set_bit_mask(ws1850s_handle_t dev, uint8_t reg, uint8_t mask)
{
    uint8_t value = 0;
    ESP_RETURN_ON_ERROR(read_reg(dev, reg, &value), TAG, "read reg 0x%02X failed", reg);
    if ((value & mask) == mask) {
        return ESP_OK;
    }
    return write_reg(dev, reg, value | mask);
}

static esp_err_t clear_bit_mask(ws1850s_handle_t dev, uint8_t reg, uint8_t mask)
{
    uint8_t value = 0;
    ESP_RETURN_ON_ERROR(read_reg(dev, reg, &value), TAG, "read reg 0x%02X failed", reg);
    if ((value & mask) == 0) {
        return ESP_OK;
    }
    return write_reg(dev, reg, value & (uint8_t)~mask);
}

static esp_err_t soft_reset(ws1850s_handle_t dev)
{
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_COMMAND, CMD_SOFT_RESET), TAG, "soft reset command failed");
    vTaskDelay(pdMS_TO_TICKS(5));

    const int64_t deadline = esp_timer_get_time() + 50000;
    while (esp_timer_get_time() < deadline) {
        uint8_t cmd = 0;
        if (read_reg(dev, REG_COMMAND, &cmd) == ESP_OK && (cmd & CMD_POWER_DOWN_BIT) == 0) {
            vTaskDelay(pdMS_TO_TICKS(2));
            return ESP_OK;
        }
        vTaskDelay(pdMS_TO_TICKS(2));
    }
    return ESP_ERR_TIMEOUT;
}

static esp_err_t calc_crc_hw(ws1850s_handle_t dev, const uint8_t *data, size_t len,
                             bool invert_out, uint8_t out_crc[2])
{
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_COMMAND, CMD_IDLE), TAG, "CRC idle failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_DIV_IRQ, DIV_IRQ_CRC), TAG, "clear CRC IRQ failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_FIFO_LEVEL, FIFO_FLUSH_BIT), TAG, "flush FIFO failed");
    ESP_RETURN_ON_ERROR(write_reg_buf(dev, REG_FIFO_DATA, data, len), TAG, "write CRC data failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_COMMAND, CMD_CALC_CRC), TAG, "start CRC failed");

    const int64_t deadline = esp_timer_get_time() + CRC_TIMEOUT_US;
    while (esp_timer_get_time() < deadline) {
        uint8_t div_irq = 0;
        ESP_RETURN_ON_ERROR(read_reg(dev, REG_DIV_IRQ, &div_irq), TAG, "read DivIrqReg failed");
        if (div_irq & DIV_IRQ_CRC) {
            ESP_RETURN_ON_ERROR(write_reg(dev, REG_COMMAND, CMD_IDLE), TAG, "stop CRC failed");
            ESP_RETURN_ON_ERROR(read_reg(dev, REG_CRC_RESULT_L, &out_crc[0]), TAG, "read CRC LSB failed");
            ESP_RETURN_ON_ERROR(read_reg(dev, REG_CRC_RESULT_H, &out_crc[1]), TAG, "read CRC MSB failed");
            if (invert_out) {
                out_crc[0] = (uint8_t)~out_crc[0];
                out_crc[1] = (uint8_t)~out_crc[1];
            }
            return ESP_OK;
        }
        vTaskDelay(1);
    }
    (void)write_reg(dev, REG_COMMAND, CMD_IDLE);
    return ESP_ERR_TIMEOUT;
}

static esp_err_t calc_crc_a(ws1850s_handle_t dev, const uint8_t *data, size_t len, uint8_t out_crc[2])
{
    return calc_crc_hw(dev, data, len, false, out_crc);
}

static esp_err_t calc_crc_b(ws1850s_handle_t dev, const uint8_t *data, size_t len, uint8_t out_crc[2])
{
    /* ISO/IEC 14443-3B uses CRC_B: preset 0xFFFF (set in ModeReg) with XOR-out 0xFFFF. */
    return calc_crc_hw(dev, data, len, true, out_crc);
}

static esp_err_t transceive(ws1850s_handle_t dev,
                            const uint8_t *tx_data, size_t tx_len,
                            uint8_t tx_last_bits,
                            uint8_t *rx_data, size_t *rx_len,
                            uint8_t *rx_last_bits,
                            bool verify_crc)
{
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_COMMAND, CMD_IDLE), TAG, "set IDLE failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_COM_IRQ, 0x7FU), TAG, "clear ComIrqReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_FIFO_LEVEL, FIFO_FLUSH_BIT), TAG, "flush FIFO failed");
    ESP_RETURN_ON_ERROR(write_reg_buf(dev, REG_FIFO_DATA, tx_data, tx_len), TAG, "write TX FIFO failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_BIT_FRAMING, tx_last_bits & 0x07U), TAG, "set BitFraming failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_COMMAND, CMD_TRANSCEIVE), TAG, "start TRANSCEIVE failed");
    ESP_RETURN_ON_ERROR(set_bit_mask(dev, REG_BIT_FRAMING, BIT_FRAMING_START), TAG, "trigger StartSend failed");

    uint8_t com_irq = 0;
    const int64_t deadline = esp_timer_get_time() + RF_POLL_TIMEOUT_US;
    bool completed = false;
    while (esp_timer_get_time() < deadline) {
        ESP_RETURN_ON_ERROR(read_reg(dev, REG_COM_IRQ, &com_irq), TAG, "poll ComIrqReg failed");
        if (com_irq & (IRQ_RX | IRQ_IDLE | IRQ_TIMER)) {
            completed = true;
            break;
        }
        vTaskDelay(1);
    }

    (void)clear_bit_mask(dev, REG_BIT_FRAMING, BIT_FRAMING_START);

    if (!completed) {
        (void)write_reg(dev, REG_COMMAND, CMD_IDLE);
        return ESP_ERR_NOT_FOUND;
    }

    if ((com_irq & IRQ_TIMER) && !(com_irq & (IRQ_RX | IRQ_IDLE))) {
        (void)write_reg(dev, REG_COMMAND, CMD_IDLE);
        return ESP_ERR_NOT_FOUND;
    }

    uint8_t err_reg = 0;
    ESP_RETURN_ON_ERROR(read_reg(dev, REG_ERROR, &err_reg), TAG, "read ErrorReg failed");
    if (err_reg & (ERR_BUFFER_OVFL | ERR_PARITY | ERR_PROTOCOL | ERR_COLL)) {
        (void)write_reg(dev, REG_COMMAND, CMD_IDLE);
        ESP_LOGD(TAG, "RF transceive error: ErrorReg=0x%02X ComIrq=0x%02X", err_reg, com_irq);
        return ESP_ERR_INVALID_RESPONSE;
    }

    if (!rx_data || !rx_len) {
        (void)write_reg(dev, REG_COMMAND, CMD_IDLE);
        return ESP_OK;
    }

    uint8_t fifo_level = 0;
    uint8_t ctrl = 0;
    ESP_RETURN_ON_ERROR(read_reg(dev, REG_FIFO_LEVEL, &fifo_level), TAG, "read FIFOLevelReg failed");
    ESP_RETURN_ON_ERROR(read_reg(dev, REG_CONTROL, &ctrl), TAG, "read ControlReg failed");

    const size_t nbytes = fifo_level & FIFO_LEVEL_MASK;
    if (nbytes == 0 || nbytes > *rx_len) {
        (void)write_reg(dev, REG_COMMAND, CMD_IDLE);
        return ESP_ERR_INVALID_RESPONSE;
    }

    ESP_RETURN_ON_ERROR(read_reg_buf(dev, REG_FIFO_DATA, rx_data, nbytes), TAG, "read RX FIFO failed");
    (void)write_reg(dev, REG_COMMAND, CMD_IDLE);
    *rx_len = nbytes;
    const uint8_t valid_bits = ctrl & 0x07U;
    if (rx_last_bits) {
        *rx_last_bits = valid_bits;
    }

    if (verify_crc) {
        if (nbytes < 3 || valid_bits != 0) {
            return ESP_ERR_INVALID_RESPONSE;
        }
        uint8_t expected_crc[2] = {0};
        const bool is_type_b = (dev->rf_mode == WS1850S_PROTO_TYPE_B);
        ESP_RETURN_ON_ERROR(calc_crc_hw(dev, rx_data, nbytes - 2, is_type_b, expected_crc),
                            TAG, "verify CRC failed");
        if (rx_data[nbytes - 2] != expected_crc[0] || rx_data[nbytes - 1] != expected_crc[1]) {
            ESP_LOGD(TAG, "CRC mismatch: got %02X %02X expected %02X %02X",
                     rx_data[nbytes - 2], rx_data[nbytes - 1], expected_crc[0], expected_crc[1]);
            return ESP_ERR_INVALID_RESPONSE;
        }
    }

    return ESP_OK;
}

static esp_err_t set_timer_reload(ws1850s_handle_t dev, uint16_t reload)
{
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_T_RELOAD_H, (uint8_t)(reload >> 8)), TAG, "write TReloadH failed");
    return write_reg(dev, REG_T_RELOAD_L, (uint8_t)(reload & 0xFFU));
}

static esp_err_t configure_common_timer_and_rf(ws1850s_handle_t dev)
{
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_T_MODE, 0x80U), TAG, "write TModeReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_T_PRESCALER, 0xA9U), TAG, "write TPrescalerReg failed");
    ESP_RETURN_ON_ERROR(set_timer_reload(dev, TIMER_RELOAD_POLL), TAG, "write TReload failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_MOD_WIDTH, 0x26U), TAG, "write ModWidthReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_RF_CFG, 0x6FU), TAG, "write RFCfgReg failed");
    return ESP_OK;
}

static esp_err_t configure_type_a(ws1850s_handle_t dev)
{
    const bool mode_changed = (dev->rf_mode != WS1850S_PROTO_TYPE_A);
    if (!mode_changed) {
        return ESP_OK;
    }

    ESP_RETURN_ON_ERROR(ws1850s_set_antenna(dev, false), TAG, "antenna off failed");
    ESP_RETURN_ON_ERROR(clear_bit_mask(dev, REG_STATUS2, STATUS2_MF_CRYPTO1), TAG, "clear Crypto1 failed");

    /* ModeReg = 0x3D: TxWaitRF=1, CRCPreset=01 (0x6363 for ISO 14443-A) */
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_MODE, 0x3DU), TAG, "write ModeReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_TX_MODE, 0x00U), TAG, "write TxModeReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_RX_MODE, 0x00U), TAG, "write RxModeReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_TX_ASK, 0x40U), TAG, "write TxASKReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_CW_GSP, 0x20U), TAG, "write CWGsPReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_MOD_GSP, 0x20U), TAG, "write ModGsPReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_TYPE_B, 0x00U), TAG, "write TypeBReg failed");
    ESP_RETURN_ON_ERROR(ws1850s_set_antenna(dev, true), TAG, "antenna on failed");

    dev->rf_mode = WS1850S_PROTO_TYPE_A;
    vTaskDelay(pdMS_TO_TICKS(RF_MODE_SETTLE_MS));
    return ESP_OK;
}

static esp_err_t configure_type_b(ws1850s_handle_t dev)
{
    if (dev->rf_mode == WS1850S_PROTO_TYPE_B) {
        return ESP_OK;
    }

    ESP_RETURN_ON_ERROR(ws1850s_set_antenna(dev, false), TAG, "antenna off failed");
    ESP_RETURN_ON_ERROR(clear_bit_mask(dev, REG_STATUS2, STATUS2_MF_CRYPTO1), TAG, "clear Crypto1 failed");

    /* ModeReg = 0x3F: TxWaitRF=1, CRCPreset=11 (0xFFFF for ISO 14443-B CRC_B) */
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_MODE, 0x3FU), TAG, "write ModeReg failed");
    /* TxModeReg / RxModeReg = 0x03: 106 kbps, software CRC, Framing=11 (ISO 14443-B) */
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_TX_MODE, 0x03U), TAG, "write TxModeReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_RX_MODE, 0x03U), TAG, "write RxModeReg failed");
    /* Release Force100ASK so the analog front-end emits ~10% ASK for Type B */
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_TX_ASK, 0x00U), TAG, "write TxASKReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_CW_GSP, TYPEB_CW_GSP), TAG, "write CWGsPReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_MOD_GSP, TYPEB_MOD_GSP), TAG, "write ModGsPReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_TYPE_B, TYPEB_REG_DEFAULT), TAG, "write TypeBReg failed");
    ESP_RETURN_ON_ERROR(ws1850s_set_antenna(dev, true), TAG, "antenna on failed");

    dev->rf_mode = WS1850S_PROTO_TYPE_B;
    vTaskDelay(pdMS_TO_TICKS(RF_MODE_SETTLE_MS));
    return ESP_OK;
}

static esp_err_t probe_type_b_capability(ws1850s_handle_t dev)
{
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_TX_MODE, 0x03U), TAG, "probe TxModeReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_RX_MODE, 0x03U), TAG, "probe RxModeReg failed");

    uint8_t tx_rb = 0;
    uint8_t rx_rb = 0;
    ESP_RETURN_ON_ERROR(read_reg(dev, REG_TX_MODE, &tx_rb), TAG, "readback TxModeReg failed");
    ESP_RETURN_ON_ERROR(read_reg(dev, REG_RX_MODE, &rx_rb), TAG, "readback RxModeReg failed");

    dev->type_b_supported = ((tx_rb & 0x03U) == 0x03U) && ((rx_rb & 0x03U) == 0x03U);
    ESP_LOGI(TAG, "ISO/IEC 14443-B framing probe: TxMode=0x%02X RxMode=0x%02X -> %s",
             tx_rb, rx_rb, dev->type_b_supported ? "supported" : "not supported");
    return ESP_OK;
}

esp_err_t ws1850s_new(const ws1850s_config_t *config, ws1850s_handle_t *out_handle)
{
    ESP_RETURN_ON_FALSE(config && config->i2c_bus && out_handle, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
    *out_handle = NULL;

    struct ws1850s_dev *dev = calloc(1, sizeof(*dev));
    ESP_RETURN_ON_FALSE(dev, ESP_ERR_NO_MEM, TAG, "allocate WS1850S context failed");

    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = config->i2c_addr ? config->i2c_addr : WS1850S_I2C_ADDR_DEFAULT,
        .scl_speed_hz = config->scl_speed_hz ? config->scl_speed_hz : WS1850S_DEFAULT_I2C_HZ,
    };
    dev->i2c_addr = dev_cfg.device_address;
    dev->rf_mode = WS1850S_PROTO_NONE;

    esp_err_t ret = i2c_master_bus_add_device(config->i2c_bus, &dev_cfg, &dev->i2c_dev);
    if (ret != ESP_OK) {
        free(dev);
        return ret;
    }

    ret = soft_reset(dev);
    if (ret == ESP_OK) {
        uint8_t version = 0;
        ret = read_reg(dev, REG_VERSION, &version);
        if (ret == ESP_OK && (version == 0x00U || version == 0xFFU)) {
            ESP_LOGW(TAG, "Unexpected WS1850S VersionReg=0x%02X at I2C 0x%02X", version, dev->i2c_addr);
            ret = ESP_ERR_INVALID_RESPONSE;
        }
    }
    if (ret == ESP_OK) {
        ret = configure_common_timer_and_rf(dev);
    }
    if (ret == ESP_OK) {
        ret = probe_type_b_capability(dev);
    }
    if (ret == ESP_OK) {
        ret = configure_type_a(dev);
    }

    if (ret != ESP_OK) {
        (void)i2c_master_bus_rm_device(dev->i2c_dev);
        free(dev);
        return ret;
    }

    *out_handle = dev;
    return ESP_OK;
}

esp_err_t ws1850s_del(ws1850s_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    (void)ws1850s_set_antenna(handle, false);
    esp_err_t ret = i2c_master_bus_rm_device(handle->i2c_dev);
    free(handle);
    return ret;
}

esp_err_t ws1850s_read_version(ws1850s_handle_t handle, uint8_t *out_version)
{
    ESP_RETURN_ON_FALSE(handle && out_version, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
    return read_reg(handle, REG_VERSION, out_version);
}

esp_err_t ws1850s_set_antenna(ws1850s_handle_t handle, bool enable)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    return enable ? set_bit_mask(handle, REG_TX_CONTROL, TX_CTRL_ANTENNA)
                  : clear_bit_mask(handle, REG_TX_CONTROL, TX_CTRL_ANTENNA);
}

esp_err_t ws1850s_rf_reset(ws1850s_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    ESP_RETURN_ON_ERROR(ws1850s_set_antenna(handle, false), TAG, "RF reset off failed");
    vTaskDelay(pdMS_TO_TICKS(5));
    ESP_RETURN_ON_ERROR(ws1850s_set_antenna(handle, true), TAG, "RF reset on failed");
    vTaskDelay(pdMS_TO_TICKS(6));
    return ESP_OK;
}

esp_err_t ws1850s_prepare_irq_sleep(ws1850s_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    ESP_RETURN_ON_ERROR(configure_type_a(handle), TAG, "prepare Type A baseline failed");
    ESP_RETURN_ON_ERROR(write_reg(handle, REG_COMMAND, CMD_IDLE), TAG, "sleep IDLE failed");
    ESP_RETURN_ON_ERROR(ws1850s_set_antenna(handle, false), TAG, "disable antenna failed");
    ESP_RETURN_ON_ERROR(write_reg(handle, REG_COM_IEN, 0x00U), TAG, "write ComIEn failed");
    ESP_RETURN_ON_ERROR(write_reg(handle, REG_DIV_IEN, 0x80U), TAG, "write DivIEn failed");
    ESP_RETURN_ON_ERROR(write_reg(handle, REG_COM_IRQ, 0x7FU), TAG, "clear ComIrq failed");
    ESP_RETURN_ON_ERROR(write_reg(handle, REG_DIV_IRQ, 0x7FU), TAG, "clear DivIrq failed");
    ESP_RETURN_ON_ERROR(write_reg(handle, REG_COMMAND, 0x10U), TAG, "enter Soft Power-down failed");
    return ESP_OK;
}

esp_err_t ws1850s_measure_signal(ws1850s_handle_t handle, ws1850s_proto_t proto, uint8_t *out_strength)
{
    ESP_RETURN_ON_FALSE(handle && out_strength, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
    if (proto == WS1850S_PROTO_NONE) {
        *out_strength = 0;
        return ESP_OK;
    }

    static const struct {
        uint8_t rf_cfg;
        uint8_t strength_pct;
    } k_ladder[] = {
        {0x6FU,  18U}, /* 43 dB */
        {0x5FU,  38U}, /* 38 dB */
        {0x4FU,  58U}, /* 33 dB */
        {0x3FU,  78U}, /* 23 dB */
        {0x0FU, 100U}, /* 18 dB */
    };

    size_t best = 0;
    size_t lo = 1;
    size_t hi = (sizeof(k_ladder) / sizeof(k_ladder[0])) - 1U;
    esp_err_t ret = ESP_OK;

    while (lo <= hi) {
        const size_t mid = lo + (hi - lo) / 2U;
        ret = write_reg(handle, REG_RF_CFG, k_ladder[mid].rf_cfg);
        if (ret != ESP_OK) {
            break;
        }
        bool hit = false;
        if (proto == WS1850S_PROTO_TYPE_A) {
            const uint8_t req_cmd = PICC_CMD_WUPA;
            uint8_t atqa[2] = {0};
            size_t atqa_len = sizeof(atqa);
            uint8_t rx_bits = 0;
            hit = (transceive(handle, &req_cmd, 1, 7, atqa, &atqa_len, &rx_bits, false) == ESP_OK &&
                   atqa_len == 2 && rx_bits == 0);
        } else if (proto == WS1850S_PROTO_TYPE_B) {
            uint8_t req[5] = {PICC_CMD_APF_B, 0x00U, TYPEB_PARAM_WUPB, 0x00U, 0x00U};
            uint8_t atqb[16] = {0};
            size_t atqb_len = sizeof(atqb);
            uint8_t rx_bits = 0;
            hit = (calc_crc_b(handle, req, 3, &req[3]) == ESP_OK &&
                   transceive(handle, req, sizeof(req), 0, atqb, &atqb_len, &rx_bits, true) == ESP_OK &&
                   atqb_len >= 12 && rx_bits == 0 && atqb[0] == PICC_ATQB_PREFIX);
        }
        if (hit) {
            best = mid;
            lo = mid + 1U;
        } else {
            if (mid == 0) {
                break;
            }
            hi = mid - 1U;
        }
    }

    (void)write_reg(handle, REG_RF_CFG, 0x6FU);
    if (ret != ESP_OK) {
        return ret;
    }
    *out_strength = k_ladder[best].strength_pct;
    return ESP_OK;
}

bool ws1850s_type_b_supported(ws1850s_handle_t handle)
{
    return handle ? handle->type_b_supported : false;
}

esp_err_t ws1850s_poll_type_a(ws1850s_handle_t handle, ws1850s_card_info_t *card, bool use_wupa)
{
    ESP_RETURN_ON_FALSE(handle && card, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
    memset(card, 0, sizeof(*card));

    ESP_RETURN_ON_ERROR(configure_type_a(handle), TAG, "switch to Type A failed");
    ESP_RETURN_ON_ERROR(clear_bit_mask(handle, REG_STATUS2, STATUS2_MF_CRYPTO1), TAG, "clear Crypto1 failed");
    ESP_RETURN_ON_ERROR(clear_bit_mask(handle, REG_COLL, COLL_VALUES_AFTER), TAG, "clear ValuesAfterColl failed");

    const uint8_t req_cmd = use_wupa ? PICC_CMD_WUPA : PICC_CMD_REQA;
    uint8_t atqa[2] = {0};
    size_t atqa_len = sizeof(atqa);
    uint8_t rx_bits = 0;

    esp_err_t ret = transceive(handle, &req_cmd, 1, 7, atqa, &atqa_len, &rx_bits, false);
    if (ret != ESP_OK) {
        return ret;
    }
    if (atqa_len != 2 || rx_bits != 0) {
        return ESP_ERR_INVALID_RESPONSE;
    }
    card->atqa[0] = atqa[0];
    card->atqa[1] = atqa[1];

    static const uint8_t cascade_cmds[3] = {
        PICC_CMD_SEL_CL1,
        PICC_CMD_SEL_CL2,
        PICC_CMD_SEL_CL3,
    };

    uint8_t uid_pos = 0;
    for (size_t level = 0; level < 3; ++level) {
        const uint8_t anticoll[2] = {cascade_cmds[level], 0x20U};
        uint8_t uid_cln[5] = {0};
        size_t cln_len = sizeof(uid_cln);
        rx_bits = 0;

        ret = transceive(handle, anticoll, sizeof(anticoll), 0, uid_cln, &cln_len, &rx_bits, false);
        if (ret != ESP_OK) {
            return ret == ESP_ERR_NOT_FOUND ? ESP_ERR_INVALID_RESPONSE : ret;
        }
        if (cln_len != 5 || rx_bits != 0) {
            return ESP_ERR_INVALID_RESPONSE;
        }

        const uint8_t bcc = (uint8_t)(uid_cln[0] ^ uid_cln[1] ^ uid_cln[2] ^ uid_cln[3]);
        if (bcc != uid_cln[4]) {
            return ESP_ERR_INVALID_RESPONSE;
        }

        uint8_t select_frame[9] = {
            cascade_cmds[level], 0x70U,
            uid_cln[0], uid_cln[1], uid_cln[2], uid_cln[3], uid_cln[4],
            0, 0,
        };
        ESP_RETURN_ON_ERROR(calc_crc_a(handle, select_frame, 7, &select_frame[7]), TAG, "SELECT CRC failed");

        uint8_t sak_resp[3] = {0};
        size_t sak_len = sizeof(sak_resp);
        rx_bits = 0;
        ret = transceive(handle, select_frame, sizeof(select_frame), 0, sak_resp, &sak_len, &rx_bits, true);
        if (ret != ESP_OK) {
            return ret == ESP_ERR_NOT_FOUND ? ESP_ERR_INVALID_RESPONSE : ret;
        }
        if (sak_len != 3 || rx_bits != 0) {
            return ESP_ERR_INVALID_RESPONSE;
        }

        const uint8_t sak = sak_resp[0];
        if (sak & 0x04U) {
            if (uid_cln[0] != PICC_CASCADE_TAG || uid_pos + 3 > WS1850S_MAX_UID_LEN) {
                return ESP_ERR_INVALID_RESPONSE;
            }
            memcpy(&card->uid[uid_pos], &uid_cln[1], 3);
            uid_pos += 3;
        } else {
            if (uid_pos + 4 > WS1850S_MAX_UID_LEN) {
                return ESP_ERR_INVALID_RESPONSE;
            }
            memcpy(&card->uid[uid_pos], uid_cln, 4);
            uid_pos += 4;
            card->proto = WS1850S_PROTO_TYPE_A;
            card->uid_len = uid_pos;
            card->sak = sak;
            return ESP_OK;
        }
    }

    return ESP_ERR_INVALID_RESPONSE;
}

esp_err_t ws1850s_halt_a(ws1850s_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    ESP_RETURN_ON_ERROR(ws1850s_mifare_stop_crypto(handle), TAG, "stop crypto1 failed");

    uint8_t frame[4] = {PICC_CMD_HLTA, 0x00U, 0x00U, 0x00U};
    ESP_RETURN_ON_ERROR(calc_crc_a(handle, frame, 2, &frame[2]), TAG, "HLTA CRC failed");

    esp_err_t ret = transceive(handle, frame, sizeof(frame), 0, NULL, NULL, NULL, false);
    if (ret == ESP_ERR_NOT_FOUND) {
        return ESP_OK;
    }
    return ret;
}

esp_err_t ws1850s_poll_type_b(ws1850s_handle_t handle, ws1850s_card_info_t *card, bool use_wupb)
{
    ESP_RETURN_ON_FALSE(handle && card, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
    if (!handle->type_b_supported) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    memset(card, 0, sizeof(*card));

    ESP_RETURN_ON_ERROR(configure_type_b(handle), TAG, "switch to Type B failed");

    /* ISO/IEC 14443-3B REQB/WUPB: [0x05 | AFI(0x00=all) | PARAM(0x00/0x08)] + CRC_B */
    uint8_t reqb[5] = {
        PICC_CMD_APF_B,
        0x00U,
        use_wupb ? TYPEB_PARAM_WUPB : TYPEB_PARAM_REQB,
        0x00U,
        0x00U,
    };
    ESP_RETURN_ON_ERROR(calc_crc_b(handle, reqb, 3, &reqb[3]), TAG, "REQB CRC_B failed");

    uint8_t atqb[16] = {0};
    size_t atqb_len = sizeof(atqb);
    uint8_t rx_bits = 0;

    esp_err_t ret = transceive(handle, reqb, sizeof(reqb), 0, atqb, &atqb_len, &rx_bits, true);
    if (ret != ESP_OK) {
        return ret;
    }
    /* Standard ATQB is 12 bytes + 2 bytes CRC_B = 14 bytes, starting with 0x50. */
    if (atqb_len < 14 || rx_bits != 0 || atqb[0] != PICC_ATQB_PREFIX) {
        return ESP_ERR_INVALID_RESPONSE;
    }

    card->proto = WS1850S_PROTO_TYPE_B;
    card->uid_len = 4;
    memcpy(card->uid, &atqb[1], 4);
    memcpy(card->app_data, &atqb[5], 4);
    memcpy(card->proto_info, &atqb[9], 3);
    return ESP_OK;
}

esp_err_t ws1850s_halt_b(ws1850s_handle_t handle, const uint8_t pupi[4])
{
    ESP_RETURN_ON_FALSE(handle && pupi, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
    if (!handle->type_b_supported || handle->rf_mode != WS1850S_PROTO_TYPE_B) {
        return ESP_OK;
    }

    uint8_t frame[7] = {PICC_CMD_HLTB, pupi[0], pupi[1], pupi[2], pupi[3], 0x00U, 0x00U};
    ESP_RETURN_ON_ERROR(calc_crc_b(handle, frame, 5, &frame[5]), TAG, "HLTB CRC_B failed");

    uint8_t resp[4] = {0};
    size_t resp_len = sizeof(resp);
    esp_err_t ret = transceive(handle, frame, sizeof(frame), 0, resp, &resp_len, NULL, false);
    if (ret == ESP_ERR_NOT_FOUND) {
        return ESP_OK;
    }
    return ret;
}

esp_err_t ws1850s_read_type2_pages(ws1850s_handle_t handle, uint8_t start_page, uint8_t out_data[16])
{
    ESP_RETURN_ON_FALSE(handle && out_data, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");

    uint8_t cmd[4] = {PICC_CMD_READ_T2, start_page, 0x00U, 0x00U};
    ESP_RETURN_ON_ERROR(calc_crc_a(handle, cmd, 2, &cmd[2]), TAG, "READ CRC failed");

    uint8_t resp[18] = {0};
    size_t resp_len = sizeof(resp);
    uint8_t rx_bits = 0;

    esp_err_t ret = transceive(handle, cmd, sizeof(cmd), 0, resp, &resp_len, &rx_bits, true);
    if (ret != ESP_OK) {
        return ret;
    }
    if (resp_len != sizeof(resp) || rx_bits != 0) {
        return ESP_ERR_INVALID_RESPONSE;
    }
    memcpy(out_data, resp, 16);
    return ESP_OK;
}

esp_err_t ws1850s_read_type2_cc(ws1850s_handle_t handle, ws1850s_type2_cc_t *out_cc)
{
    ESP_RETURN_ON_FALSE(handle && out_cc, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
    memset(out_cc, 0, sizeof(*out_cc));

    uint8_t header[16] = {0};
    ESP_RETURN_ON_ERROR(ws1850s_read_type2_pages(handle, 0, header), TAG, "read pages 0..3 failed");

    /* Page 3 occupies bytes 12..15 of the 4-page read starting at page 0. */
    out_cc->magic = header[12];
    out_cc->version = header[13];
    out_cc->mlen = header[14];
    out_cc->access = header[15];
    out_cc->user_bytes = (uint16_t)out_cc->mlen * 8U;
    out_cc->ndef_formatted = (out_cc->magic == 0xE1U) && (out_cc->mlen > 0);
    out_cc->writable = (out_cc->access & 0x0FU) == 0x00U;
    return ESP_OK;
}

esp_err_t ws1850s_write_type2_page(ws1850s_handle_t handle, uint8_t page, const uint8_t data[4])
{
    ESP_RETURN_ON_FALSE(handle && data, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
    ESP_RETURN_ON_FALSE(page >= WS1850S_TYPE2_FIRST_USER_PAGE, ESP_ERR_INVALID_ARG, TAG,
                        "refusing to write protected page %u (< 4)", (unsigned)page);

    uint8_t frame[8] = {
        PICC_CMD_WRITE_T2, page,
        data[0], data[1], data[2], data[3],
        0x00U, 0x00U,
    };
    ESP_RETURN_ON_ERROR(calc_crc_a(handle, frame, 6, &frame[6]), TAG, "WRITE CRC failed");

    uint8_t resp[2] = {0};
    size_t resp_len = sizeof(resp);
    uint8_t rx_bits = 0;

    /* Give Type 2 EEPROM programming extra headroom (~60 ms), then restore 25 ms poll timeout. */
    ESP_RETURN_ON_ERROR(set_timer_reload(handle, TIMER_RELOAD_WRITE), TAG, "set write timeout failed");
    /* Type 2 WRITE replies with a 4-bit ACK (0x0A) or 4-bit NAK, without CRC. */
    esp_err_t ret = transceive(handle, frame, sizeof(frame), 0, resp, &resp_len, &rx_bits, false);
    (void)set_timer_reload(handle, TIMER_RELOAD_POLL);
    if (ret != ESP_OK) {
        return ret;
    }

    /* WS1850S may report ControlReg.RxLastBits as either 4 or 0 for the 4-bit ACK 0x0A. */
    const bool ack_ok = (resp_len == 1) &&
                        ((rx_bits == 4 && (resp[0] & 0x0FU) == TYPE2_ACK_NIBBLE) ||
                         (rx_bits == 0 && resp[0] == TYPE2_ACK_NIBBLE));
    if (!ack_ok) {
        ESP_LOGW(TAG, "Type 2 WRITE page %u rejected: len=%u bits=%u resp=0x%02X",
                 (unsigned)page, (unsigned)resp_len, (unsigned)rx_bits, resp[0]);
        return ESP_ERR_INVALID_RESPONSE;
    }

    vTaskDelay(pdMS_TO_TICKS(TYPE2_EEPROM_WAIT_MS));
    return ESP_OK;
}

esp_err_t ws1850s_mifare_stop_crypto(ws1850s_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    return clear_bit_mask(handle, REG_STATUS2, STATUS2_MF_CRYPTO1);
}

esp_err_t ws1850s_mifare_auth(ws1850s_handle_t handle,
                              bool use_key_b,
                              uint8_t block_addr,
                              const uint8_t key[6],
                              const uint8_t uid_last4[4])
{
    ESP_RETURN_ON_FALSE(handle && key && uid_last4, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");

    /* Datasheet 13.3.7: 12 bytes in FIFO = [auth_cmd, block, key(6), uid_last4(4)]. */
    uint8_t fifo[12];
    fifo[0] = use_key_b ? PICC_CMD_MF_AUTH_B : PICC_CMD_MF_AUTH_A;
    fifo[1] = block_addr;
    memcpy(&fifo[2], key, 6);
    memcpy(&fifo[8], uid_last4, 4);

    ESP_RETURN_ON_ERROR(write_reg(handle, REG_COMMAND, CMD_IDLE), TAG, "auth IDLE failed");
    ESP_RETURN_ON_ERROR(write_reg(handle, REG_COM_IRQ, 0x7FU), TAG, "auth clear ComIrq failed");
    ESP_RETURN_ON_ERROR(write_reg(handle, REG_FIFO_LEVEL, FIFO_FLUSH_BIT), TAG, "auth flush FIFO failed");
    ESP_RETURN_ON_ERROR(write_reg_buf(handle, REG_FIFO_DATA, fifo, sizeof(fifo)), TAG, "auth write FIFO failed");
    ESP_RETURN_ON_ERROR(write_reg(handle, REG_BIT_FRAMING, 0x00U), TAG, "auth BitFraming failed");
    ESP_RETURN_ON_ERROR(write_reg(handle, REG_COMMAND, CMD_MF_AUTHENT), TAG, "start MFAUTHENT failed");

    uint8_t com_irq = 0;
    const int64_t deadline = esp_timer_get_time() + RF_POLL_TIMEOUT_US;
    bool completed = false;
    while (esp_timer_get_time() < deadline) {
        ESP_RETURN_ON_ERROR(read_reg(handle, REG_COM_IRQ, &com_irq), TAG, "poll auth ComIrq failed");
        if (com_irq & (IRQ_IDLE | IRQ_TIMER)) {
            completed = true;
            break;
        }
        vTaskDelay(1);
    }

    (void)write_reg(handle, REG_COMMAND, CMD_IDLE);
    if (!completed || ((com_irq & IRQ_TIMER) && !(com_irq & IRQ_IDLE))) {
        return ESP_ERR_TIMEOUT;
    }

    uint8_t err_reg = 0;
    uint8_t status2 = 0;
    ESP_RETURN_ON_ERROR(read_reg(handle, REG_ERROR, &err_reg), TAG, "auth read ErrorReg failed");
    ESP_RETURN_ON_ERROR(read_reg(handle, REG_STATUS2, &status2), TAG, "auth read Status2Reg failed");
    if ((err_reg & (ERR_BUFFER_OVFL | ERR_PARITY | ERR_PROTOCOL)) || !(status2 & STATUS2_MF_CRYPTO1)) {
        return ESP_ERR_INVALID_STATE;
    }

    return ESP_OK;
}

esp_err_t ws1850s_mifare_read_block(ws1850s_handle_t handle, uint8_t block_addr, uint8_t out_data[16])
{
    /* Identical 0x30 command frame; hardware encrypts/decrypts transparently while MFCrypto1On=1. */
    return ws1850s_read_type2_pages(handle, block_addr, out_data);
}

esp_err_t ws1850s_rats_type_a(ws1850s_handle_t handle, uint8_t *out_ats, size_t *io_len)
{
    ESP_RETURN_ON_FALSE(handle && out_ats && io_len && *io_len >= 4, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");

    /* ISO/IEC 14443-4 RATS: FSDI=8 (256 bytes), CID=0 -> parameter byte 0x80. */
    uint8_t frame[4] = {PICC_CMD_RATS, 0x80U, 0x00U, 0x00U};
    ESP_RETURN_ON_ERROR(calc_crc_a(handle, frame, 2, &frame[2]), TAG, "RATS CRC failed");

    uint8_t resp[FIFO_MAX_BYTES] = {0};
    size_t resp_len = sizeof(resp);
    uint8_t rx_bits = 0;

    esp_err_t ret = transceive(handle, frame, sizeof(frame), 0, resp, &resp_len, &rx_bits, true);
    if (ret != ESP_OK) {
        return ret;
    }
    if (resp_len < 3 || rx_bits != 0) {
        return ESP_ERR_INVALID_RESPONSE;
    }

    const size_t ats_len = resp_len - 2;
    if (ats_len > *io_len) {
        return ESP_ERR_INVALID_SIZE;
    }
    memcpy(out_ats, resp, ats_len);
    *io_len = ats_len;
    return ESP_OK;
}

esp_err_t ws1850s_deselect_type_a(ws1850s_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");

    /* ISO/IEC 14443-4 S(DESELECT): PCB = 0xC2 + CRC_A */
    uint8_t frame[3] = {PICC_CMD_DESELECT, 0x00U, 0x00U};
    ESP_RETURN_ON_ERROR(calc_crc_a(handle, frame, 1, &frame[1]), TAG, "DESELECT CRC failed");

    uint8_t resp[4] = {0};
    size_t resp_len = sizeof(resp);
    esp_err_t ret = transceive(handle, frame, sizeof(frame), 0, resp, &resp_len, NULL, false);
    if (ret == ESP_ERR_NOT_FOUND) {
        return ESP_OK;
    }
    return ret;
}

const char *ws1850s_card_type_name(uint8_t sak)
{
    switch (sak & 0x7FU) {
    case 0x00U:
        return "MIFARE Ultralight / NTAG21x (Type 2)";
    case 0x08U:
        return "MIFARE Classic 1K";
    case 0x09U:
        return "MIFARE Mini (0.3K)";
    case 0x10U:
    case 0x11U:
        return "MIFARE Plus";
    case 0x18U:
        return "MIFARE Classic 4K";
    case 0x20U:
        return "ISO/IEC 14443-4 (DESFire / Smart Card / HCE)";
    case 0x28U:
        return "MIFARE Classic 1K + ISO 14443-4";
    case 0x38U:
        return "MIFARE Classic 4K + ISO 14443-4";
    default:
        return "ISO/IEC 14443-A";
    }
}

const char *ws1850s_card_short_badge(const ws1850s_card_info_t *card)
{
    if (!card) {
        return "NFC";
    }
    if (card->proto == WS1850S_PROTO_TYPE_B) {
        return "TYPE B";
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
