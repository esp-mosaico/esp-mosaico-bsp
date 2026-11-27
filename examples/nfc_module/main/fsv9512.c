/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include "fsv9512.h"

#include <stdlib.h>
#include <string.h>

#include "esp_check.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "fsv9512";

/* FSV9512 (PN512-compatible) register map (FSV9512 datasheet Table 15) */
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
#define REG_TX_AUTO         0x15U
#define REG_RX_THRESHOLD    0x18U
#define REG_DEMOD           0x19U
#define REG_FEL_NFC1        0x1AU
#define REG_FEL_NFC2        0x1BU
#define REG_MIF_NFC         0x1CU
#define REG_MANUAL_RCV      0x1DU
#define REG_TYPE_B          0x1EU

#define REG_CRC_RESULT_H    0x21U
#define REG_CRC_RESULT_L    0x22U
#define REG_MOD_WIDTH       0x24U
#define REG_RF_CFG          0x26U
#define REG_GS_N_ON         0x27U
#define REG_CW_GSP          0x28U
#define REG_MOD_GSP         0x29U
#define REG_T_MODE          0x2AU
#define REG_T_PRESCALER     0x2BU
#define REG_T_RELOAD_H      0x2CU
#define REG_T_RELOAD_L      0x2DU

#define REG_VERSION         0x37U

/* CommandReg (0x01) command codes & bits (datasheet Section 18.3) */
#define CMD_IDLE            0x00U
#define CMD_CONFIG          0x01U
#define CMD_CALC_CRC        0x03U
#define CMD_TRANSCEIVE      0x0CU
#define CMD_AUTO_COLL       0x0DU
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
#define ERR_CRC             0x04U
#define ERR_COLL            0x08U
#define ERR_BUFFER_OVFL     0x10U

/* Status2Reg (0x08) bits */
#define STATUS2_MF_CRYPTO1  0x08U

/* FIFOLevelReg (0x0A) bits */
#define FIFO_FLUSH_BIT      0x80U
#define FIFO_LEVEL_MASK     0x7FU
#define FIFO_MAX_BYTES      64U

/* ControlReg (0x0C) bits (datasheet Table 42: bit 4 = Initiator!) */
#define CTRL_INITIATOR_BIT  0x10U

/* BitFramingReg (0x0D) bits */
#define BIT_FRAMING_START   0x80U

/* CollReg (0x0E) bits */
#define COLL_VALUES_AFTER   0x80U

/* TxControlReg (0x14) bits (reset value 0x80 = InvTx2RFOn differential drive) */
#define TX_CTRL_ANTENNA     0x03U
#define TX_CTRL_CHECK_RF    0x04U

/* TxAutoReg (0x15) bits (datasheet Table 58) */
#define TX_AUTO_FORCE100ASK 0x40U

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

/* FSV9512 analog front-end defaults per protocol */
#define FSV9512_RFCFG_READER    0x68U   /* RxGain = 43 dB (110b), RFLevel = 8 (default) */
#define FSV9512_GSN_TYPE_A      0xF4U
#define FSV9512_CWGSP_TYPE_A    0x3FU
#define FSV9512_MODGSP_TYPE_A   0x11U
#define FSV9512_GSN_TYPE_B      0xFFU
#define FSV9512_CWGSP_TYPE_B    0x3FU
#define FSV9512_MODGSP_TYPE_B   0x1AU   /* ~10% ASK modulation depth */
#define FSV9512_GSN_FELICA      0xFFU
#define FSV9512_CWGSP_FELICA    0x3FU
#define FSV9512_MODGSP_FELICA   0x18U   /* ~12% ASK modulation depth */

/* FeliCa 212 kbps framing: TxCRCEn/RxCRCEn=1, Speed=001 (212k), Framing=10 (FeliCa) */
#define FSV9512_TXMODE_FELICA   0x92U
#define FSV9512_RXMODE_FELICA   0x92U

#define I2C_XFER_TIMEOUT_MS  50
#define RF_POLL_TIMEOUT_US   90000
#define CRC_TIMEOUT_US       15000
#define TIMER_RELOAD_PROBE   120U    /* ~3 ms for rapid WUPA proximity ladder probes */
#define TIMER_RELOAD_POLL    320U    /* ~8 ms at ~40 kHz timer clock for snappy empty-field polling */
#define TIMER_RELOAD_DATA    1000U   /* ~25 ms for Type 2 READ / MIFARE AUTH / ISO 14443-4 RATS */
#define TIMER_RELOAD_WRITE   2400U   /* ~60 ms for Type 2 EEPROM write */
#define TYPE2_EEPROM_WAIT_MS 5
#define RF_MODE_SETTLE_MS    6
#define RF_RESET_OFF_MS      5
#define RF_RESET_ON_MS       6
#define TYPEA_POLL_MAX_TRIES 2
#define TYPE2_READ_MAX_TRIES 2

struct fsv9512_dev {
    i2c_master_dev_handle_t i2c_dev;
    uint8_t i2c_addr;
    fsv9512_proto_t rf_mode;
    bool type_b_supported;
};

static esp_err_t write_reg(fsv9512_handle_t dev, uint8_t reg, uint8_t value)
{
    const uint8_t frame[2] = {reg, value};
    return i2c_master_transmit(dev->i2c_dev, frame, sizeof(frame), I2C_XFER_TIMEOUT_MS);
}

static esp_err_t write_reg_buf(fsv9512_handle_t dev, uint8_t reg, const uint8_t *data, size_t len)
{
    if (len == 0 || len > FIFO_MAX_BYTES) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t frame[1 + FIFO_MAX_BYTES];
    frame[0] = reg;
    memcpy(&frame[1], data, len);
    return i2c_master_transmit(dev->i2c_dev, frame, 1 + len, I2C_XFER_TIMEOUT_MS);
}

static esp_err_t read_reg(fsv9512_handle_t dev, uint8_t reg, uint8_t *out_value)
{
    return i2c_master_transmit_receive(dev->i2c_dev, &reg, 1, out_value, 1, I2C_XFER_TIMEOUT_MS);
}

static esp_err_t read_reg_buf(fsv9512_handle_t dev, uint8_t reg, uint8_t *out_data, size_t len)
{
    if (len == 0 || len > FIFO_MAX_BYTES) {
        return ESP_ERR_INVALID_ARG;
    }
    return i2c_master_transmit_receive(dev->i2c_dev, &reg, 1, out_data, len, I2C_XFER_TIMEOUT_MS);
}

static esp_err_t set_bit_mask(fsv9512_handle_t dev, uint8_t reg, uint8_t mask)
{
    uint8_t value = 0;
    ESP_RETURN_ON_ERROR(read_reg(dev, reg, &value), TAG, "read reg 0x%02X failed", reg);
    if ((value & mask) == mask) {
        return ESP_OK;
    }
    return write_reg(dev, reg, value | mask);
}

static esp_err_t clear_bit_mask(fsv9512_handle_t dev, uint8_t reg, uint8_t mask)
{
    uint8_t value = 0;
    ESP_RETURN_ON_ERROR(read_reg(dev, reg, &value), TAG, "read reg 0x%02X failed", reg);
    if ((value & mask) == 0) {
        return ESP_OK;
    }
    return write_reg(dev, reg, value & (uint8_t)~mask);
}

static esp_err_t soft_reset(fsv9512_handle_t dev)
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

/* Standard ISO/IEC 14443-3 Annex B CRC-16 (poly 0x8408 reflected).
 * Computing CRC in software avoids 8+ I2C transactions (~3.5 ms) per frame
 * and leaves the FSV9512 FIFO untouched between back-to-back commands. */
static esp_err_t calc_crc_sw(const uint8_t *data, size_t len, bool is_type_b, uint8_t out_crc[2])
{
    uint16_t crc = is_type_b ? 0xFFFFU : 0x6363U;
    for (size_t i = 0; i < len; ++i) {
        uint8_t b = (uint8_t)(data[i] ^ (crc & 0xFFU));
        b ^= (uint8_t)(b << 4);
        crc = (uint16_t)((crc >> 8) ^ ((uint16_t)b << 8) ^ ((uint16_t)b << 3) ^ ((uint16_t)b >> 4));
    }
    if (is_type_b) {
        crc = (uint16_t)~crc;
    }
    out_crc[0] = (uint8_t)(crc & 0xFFU);
    out_crc[1] = (uint8_t)(crc >> 8);
    return ESP_OK;
}

static esp_err_t calc_crc_a(fsv9512_handle_t dev, const uint8_t *data, size_t len, uint8_t out_crc[2])
{
    (void)dev;
    return calc_crc_sw(data, len, false, out_crc);
}

static esp_err_t calc_crc_b(fsv9512_handle_t dev, const uint8_t *data, size_t len, uint8_t out_crc[2])
{
    (void)dev;
    return calc_crc_sw(data, len, true, out_crc);
}

static esp_err_t transceive(fsv9512_handle_t dev,
                            const uint8_t *tx_data, size_t tx_len,
                            uint8_t tx_last_bits,
                            uint8_t *rx_data, size_t *rx_len,
                            uint8_t *rx_last_bits,
                            bool verify_sw_crc,
                            bool check_hw_crc)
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
    unsigned poll_iter = 0;
    while (esp_timer_get_time() < deadline) {
        ESP_RETURN_ON_ERROR(read_reg(dev, REG_COM_IRQ, &com_irq), TAG, "poll ComIrqReg failed");
        if (com_irq & (IRQ_RX | IRQ_IDLE | IRQ_TIMER)) {
            completed = true;
            break;
        }
        if (poll_iter < 2U) {
            esp_rom_delay_us(250);
        } else {
            vTaskDelay(1);
        }
        ++poll_iter;
    }

    (void)clear_bit_mask(dev, REG_BIT_FRAMING, BIT_FRAMING_START);

    if (!completed) {
        (void)write_reg(dev, REG_COMMAND, CMD_IDLE);
        ESP_LOGD(TAG, "tx=0x%02X(%uB) SW-TIMEOUT ComIrq=0x%02X",
                 (unsigned)tx_data[0], (unsigned)tx_len, com_irq);
        return ESP_ERR_NOT_FOUND;
    }

    if ((com_irq & IRQ_TIMER) && !(com_irq & (IRQ_RX | IRQ_IDLE))) {
        (void)write_reg(dev, REG_COMMAND, CMD_IDLE);
        return ESP_ERR_NOT_FOUND;
    }

    uint8_t err_reg = 0;
    ESP_RETURN_ON_ERROR(read_reg(dev, REG_ERROR, &err_reg), TAG, "read ErrorReg failed");
    /* Note: Datasheet Table 30 says CollErr is always set at 212/424 kbps (FeliCa), so only
     * treat CollErr as an error during 106 kbps ISO 14443-A/B communication. */
    uint8_t err_mask = ERR_BUFFER_OVFL | ERR_PARITY | ERR_PROTOCOL;
    if (dev->rf_mode != FSV9512_PROTO_FELICA) {
        err_mask |= ERR_COLL;
    }
    if (check_hw_crc) {
        err_mask |= ERR_CRC;
    }
    if (err_reg & err_mask) {
        (void)write_reg(dev, REG_COMMAND, CMD_IDLE);
        ESP_LOGD(TAG, "tx=0x%02X(%uB) ERR: ErrorReg=0x%02X ComIrq=0x%02X",
                 (unsigned)tx_data[0], (unsigned)tx_len, err_reg, com_irq);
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
        ESP_LOGD(TAG, "tx=0x%02X(%uB) BAD_LEN: fifo=%u max=%u ComIrq=0x%02X",
                 (unsigned)tx_data[0], (unsigned)tx_len,
                 (unsigned)nbytes, (unsigned)*rx_len, com_irq);
        return ESP_ERR_INVALID_RESPONSE;
    }

    ESP_RETURN_ON_ERROR(read_reg_buf(dev, REG_FIFO_DATA, rx_data, nbytes), TAG, "read RX FIFO failed");
    (void)write_reg(dev, REG_COMMAND, CMD_IDLE);
    *rx_len = nbytes;
    const uint8_t valid_bits = ctrl & 0x07U;
    if (rx_last_bits) {
        *rx_last_bits = valid_bits;
    }

    if (verify_sw_crc) {
        if (nbytes < 3 || valid_bits != 0) {
            ESP_LOGD(TAG, "tx=0x%02X(%uB) CRC_FRAME_SHORT: nbytes=%u valid_bits=%u",
                     (unsigned)tx_data[0], (unsigned)tx_len,
                     (unsigned)nbytes, (unsigned)valid_bits);
            return ESP_ERR_INVALID_RESPONSE;
        }
        uint8_t expected_crc[2] = {0};
        const bool is_type_b = (dev->rf_mode == FSV9512_PROTO_TYPE_B);
        ESP_RETURN_ON_ERROR(calc_crc_sw(rx_data, nbytes - 2, is_type_b, expected_crc),
                            TAG, "verify CRC failed");
        if (rx_data[nbytes - 2] != expected_crc[0] || rx_data[nbytes - 1] != expected_crc[1]) {
            ESP_LOGD(TAG, "tx=0x%02X(%uB) CRC_MISMATCH: len=%u got=%02X%02X exp=%02X%02X",
                     (unsigned)tx_data[0], (unsigned)tx_len, (unsigned)nbytes,
                     rx_data[nbytes - 2], rx_data[nbytes - 1], expected_crc[0], expected_crc[1]);
            return ESP_ERR_INVALID_RESPONSE;
        }
    }

    return ESP_OK;
}

static esp_err_t set_timer_reload(fsv9512_handle_t dev, uint16_t reload)
{
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_T_RELOAD_H, (uint8_t)(reload >> 8)), TAG, "write TReloadH failed");
    return write_reg(dev, REG_T_RELOAD_L, (uint8_t)(reload & 0xFFU));
}

static esp_err_t configure_common_reader(fsv9512_handle_t dev)
{
    /* Critical for FSV9512 / PN512: ControlReg.Initiator (bit 4) resets to 0 (Target mode).
     * Must be set to 1 for Reader/Writer (Initiator) operation. */
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_CONTROL, CTRL_INITIATOR_BIT), TAG, "set Initiator bit failed");

    /* Disable CheckRF so antenna drivers turn on deterministically in reader mode. */
    ESP_RETURN_ON_ERROR(clear_bit_mask(dev, REG_TX_CONTROL, TX_CTRL_CHECK_RF), TAG, "clear CheckRF failed");

    ESP_RETURN_ON_ERROR(write_reg(dev, REG_T_MODE, 0x80U), TAG, "write TModeReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_T_PRESCALER, 0xA9U), TAG, "write TPrescalerReg failed");
    ESP_RETURN_ON_ERROR(set_timer_reload(dev, TIMER_RELOAD_POLL), TAG, "write TReload failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_MOD_WIDTH, 0x26U), TAG, "write ModWidthReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_RF_CFG, FSV9512_RFCFG_READER), TAG, "write RFCfgReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_RX_THRESHOLD, 0x84U), TAG, "write RxThresholdReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_DEMOD, 0x4DU), TAG, "write DemodReg failed");
    return ESP_OK;
}

static esp_err_t configure_type_a(fsv9512_handle_t dev)
{
    if (dev->rf_mode == FSV9512_PROTO_TYPE_A) {
        return ESP_OK;
    }

    ESP_RETURN_ON_ERROR(fsv9512_set_antenna(dev, false), TAG, "antenna off failed");
    ESP_RETURN_ON_ERROR(clear_bit_mask(dev, REG_STATUS2, STATUS2_MF_CRYPTO1), TAG, "clear Crypto1 failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_CONTROL, CTRL_INITIATOR_BIT), TAG, "set Initiator failed");

    /* ModeReg = 0x3D: TxWaitRF=1, RxWaitRF=1, PolSigIn=1, ModeDetOff=1, CRCPreset=01 (0x6363) */
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_MODE, 0x3DU), TAG, "write ModeReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_TX_MODE, 0x00U), TAG, "write TxModeReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_RX_MODE, 0x00U), TAG, "write RxModeReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_TX_AUTO, TX_AUTO_FORCE100ASK), TAG, "write TxAutoReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_GS_N_ON, FSV9512_GSN_TYPE_A), TAG, "write GsNOnReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_CW_GSP, FSV9512_CWGSP_TYPE_A), TAG, "write CWGsPReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_MOD_GSP, FSV9512_MODGSP_TYPE_A), TAG, "write ModGsPReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_TYPE_B, 0x00U), TAG, "write TypeBReg failed");
    ESP_RETURN_ON_ERROR(fsv9512_set_antenna(dev, true), TAG, "antenna on failed");

    dev->rf_mode = FSV9512_PROTO_TYPE_A;
    vTaskDelay(pdMS_TO_TICKS(RF_MODE_SETTLE_MS));
    return ESP_OK;
}

static esp_err_t configure_type_b(fsv9512_handle_t dev)
{
    if (dev->rf_mode == FSV9512_PROTO_TYPE_B) {
        return ESP_OK;
    }

    ESP_RETURN_ON_ERROR(fsv9512_set_antenna(dev, false), TAG, "antenna off failed");
    ESP_RETURN_ON_ERROR(clear_bit_mask(dev, REG_STATUS2, STATUS2_MF_CRYPTO1), TAG, "clear Crypto1 failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_CONTROL, CTRL_INITIATOR_BIT), TAG, "set Initiator failed");

    /* ModeReg = 0x3F: TxWaitRF=1, RxWaitRF=1, PolSigIn=1, ModeDetOff=1, CRCPreset=11 (0xFFFF) */
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_MODE, 0x3FU), TAG, "write ModeReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_TX_MODE, 0x03U), TAG, "write TxModeReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_RX_MODE, 0x03U), TAG, "write RxModeReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_TX_AUTO, 0x00U), TAG, "write TxAutoReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_GS_N_ON, FSV9512_GSN_TYPE_B), TAG, "write GsNOnReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_CW_GSP, FSV9512_CWGSP_TYPE_B), TAG, "write CWGsPReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_MOD_GSP, FSV9512_MODGSP_TYPE_B), TAG, "write ModGsPReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_TYPE_B, TYPEB_REG_DEFAULT), TAG, "write TypeBReg failed");
    ESP_RETURN_ON_ERROR(fsv9512_set_antenna(dev, true), TAG, "antenna on failed");

    dev->rf_mode = FSV9512_PROTO_TYPE_B;
    vTaskDelay(pdMS_TO_TICKS(RF_MODE_SETTLE_MS));
    return ESP_OK;
}

static esp_err_t configure_felica_212k(fsv9512_handle_t dev)
{
    if (dev->rf_mode == FSV9512_PROTO_FELICA) {
        return ESP_OK;
    }

    ESP_RETURN_ON_ERROR(fsv9512_set_antenna(dev, false), TAG, "antenna off failed");
    ESP_RETURN_ON_ERROR(clear_bit_mask(dev, REG_STATUS2, STATUS2_MF_CRYPTO1), TAG, "clear Crypto1 failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_CONTROL, CTRL_INITIATOR_BIT), TAG, "set Initiator failed");

    /* ModeReg = 0x3C: TxWaitRF=1, RxWaitRF=1, PolSigIn=1, ModeDetOff=1, CRCPreset=00 (0x0000 for FeliCa) */
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_MODE, 0x3CU), TAG, "write ModeReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_TX_MODE, FSV9512_TXMODE_FELICA), TAG, "write TxModeReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_RX_MODE, FSV9512_RXMODE_FELICA), TAG, "write RxModeReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_TX_AUTO, 0x00U), TAG, "write TxAutoReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_FEL_NFC1, 0x00U), TAG, "write FelNFC1Reg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_FEL_NFC2, 0x00U), TAG, "write FelNFC2Reg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_GS_N_ON, FSV9512_GSN_FELICA), TAG, "write GsNOnReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_CW_GSP, FSV9512_CWGSP_FELICA), TAG, "write CWGsPReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_MOD_GSP, FSV9512_MODGSP_FELICA), TAG, "write ModGsPReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_TYPE_B, 0x00U), TAG, "write TypeBReg failed");
    ESP_RETURN_ON_ERROR(fsv9512_set_antenna(dev, true), TAG, "antenna on failed");

    dev->rf_mode = FSV9512_PROTO_FELICA;
    vTaskDelay(pdMS_TO_TICKS(RF_MODE_SETTLE_MS));
    return ESP_OK;
}

static esp_err_t probe_type_b_capability(fsv9512_handle_t dev)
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

esp_err_t fsv9512_new(const fsv9512_config_t *config, fsv9512_handle_t *out_handle)
{
    ESP_RETURN_ON_FALSE(config && config->i2c_bus && out_handle, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
    *out_handle = NULL;

    struct fsv9512_dev *dev = calloc(1, sizeof(*dev));
    ESP_RETURN_ON_FALSE(dev, ESP_ERR_NO_MEM, TAG, "allocate FSV9512 context failed");

    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = config->i2c_addr ? config->i2c_addr : FSV9512_I2C_ADDR_DEFAULT,
        .scl_speed_hz = config->scl_speed_hz ? config->scl_speed_hz : FSV9512_DEFAULT_I2C_HZ,
    };
    dev->i2c_addr = dev_cfg.device_address;
    dev->rf_mode = FSV9512_PROTO_NONE;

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
            ESP_LOGW(TAG, "Unexpected FSV9512 VersionReg=0x%02X at I2C 0x%02X", version, dev->i2c_addr);
            ret = ESP_ERR_INVALID_RESPONSE;
        } else if (ret == ESP_OK && version == 0x15U) {
            ESP_LOGW(TAG, "VersionReg=0x15 looks like WS1850S while FSV9512 is selected in menuconfig");
        }
    }
    if (ret == ESP_OK) {
        ret = configure_common_reader(dev);
    }
    if (ret == ESP_OK) {
        ret = probe_type_b_capability(dev);
    }
    if (ret == ESP_OK) {
        ret = configure_type_a(dev);
    }
    if (ret == ESP_OK) {
        uint8_t tx_ctrl = 0, rf_cfg = 0, gsn = 0, cwgsp = 0, rx_thr = 0, demod = 0;
        (void)read_reg(dev, REG_TX_CONTROL, &tx_ctrl);
        (void)read_reg(dev, REG_RF_CFG, &rf_cfg);
        (void)read_reg(dev, REG_GS_N_ON, &gsn);
        (void)read_reg(dev, REG_CW_GSP, &cwgsp);
        (void)read_reg(dev, REG_RX_THRESHOLD, &rx_thr);
        (void)read_reg(dev, REG_DEMOD, &demod);
        ESP_LOGI(TAG, "RF regs: TxCtrl=0x%02X RFCfg=0x%02X GsNOn=0x%02X CWGsP=0x%02X RxThr=0x%02X Demod=0x%02X",
                 tx_ctrl, rf_cfg, gsn, cwgsp, rx_thr, demod);
    }

    if (ret != ESP_OK) {
        (void)i2c_master_bus_rm_device(dev->i2c_dev);
        free(dev);
        return ret;
    }

    *out_handle = dev;
    return ESP_OK;
}

esp_err_t fsv9512_del(fsv9512_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    (void)fsv9512_set_antenna(handle, false);
    esp_err_t ret = i2c_master_bus_rm_device(handle->i2c_dev);
    free(handle);
    return ret;
}

esp_err_t fsv9512_read_version(fsv9512_handle_t handle, uint8_t *out_version)
{
    ESP_RETURN_ON_FALSE(handle && out_version, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
    return read_reg(handle, REG_VERSION, out_version);
}

esp_err_t fsv9512_set_antenna(fsv9512_handle_t handle, bool enable)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    return enable ? set_bit_mask(handle, REG_TX_CONTROL, TX_CTRL_ANTENNA)
                  : clear_bit_mask(handle, REG_TX_CONTROL, TX_CTRL_ANTENNA);
}

esp_err_t fsv9512_rf_reset(fsv9512_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    ESP_RETURN_ON_ERROR(fsv9512_set_antenna(handle, false), TAG, "RF reset off failed");
    vTaskDelay(pdMS_TO_TICKS(RF_RESET_OFF_MS));
    ESP_RETURN_ON_ERROR(fsv9512_set_antenna(handle, true), TAG, "RF reset on failed");
    vTaskDelay(pdMS_TO_TICKS(RF_RESET_ON_MS));
    return ESP_OK;
}

esp_err_t fsv9512_prepare_irq_sleep(fsv9512_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");

    /* Ensure Type A baseline settings are latched before handing off to LP Core. */
    ESP_RETURN_ON_ERROR(configure_type_a(handle), TAG, "prepare Type A baseline failed");
    ESP_RETURN_ON_ERROR(write_reg(handle, REG_COMMAND, CMD_IDLE), TAG, "sleep IDLE failed");

    /* Disable RF field first and let carrier decay before clearing IRQ flags so
     * FSV9512's own RF detector cannot re-latch RFOnIRq. Keep DivIEn=0x80
     * (CMOS push-pull, all Div IRQs masked) and ComIEn=0x00 (active-high, masked);
     * LP Core will set ComIEn.RxIEn=1 only after receiving a valid 2-byte ATQA. */
    ESP_RETURN_ON_ERROR(fsv9512_set_antenna(handle, false), TAG, "disable antenna failed");
    esp_rom_delay_us(2000);
    ESP_RETURN_ON_ERROR(write_reg(handle, REG_COM_IEN, 0x00U), TAG, "write ComIEn failed");
    ESP_RETURN_ON_ERROR(write_reg(handle, REG_DIV_IEN, 0x80U), TAG, "write DivIEn failed");
    ESP_RETURN_ON_ERROR(write_reg(handle, REG_COM_IRQ, 0x7FU), TAG, "clear ComIrq failed");
    ESP_RETURN_ON_ERROR(write_reg(handle, REG_DIV_IRQ, 0x7FU), TAG, "clear DivIrq failed");
    ESP_RETURN_ON_ERROR(write_reg(handle, REG_COMMAND, CMD_POWER_DOWN_BIT), TAG, "enter Soft Power-down failed");
    return ESP_OK;
}

static bool probe_signal_once(fsv9512_handle_t handle, fsv9512_proto_t proto)
{
    if (proto == FSV9512_PROTO_TYPE_A) {
        const uint8_t req_cmd = PICC_CMD_WUPA;
        uint8_t atqa[2] = {0};
        size_t atqa_len = sizeof(atqa);
        uint8_t rx_bits = 0;
        return transceive(handle, &req_cmd, 1, 7, atqa, &atqa_len, &rx_bits, false, false) == ESP_OK &&
               atqa_len == 2 && rx_bits == 0;
    }

    if (proto == FSV9512_PROTO_TYPE_B) {
        uint8_t req[5] = {PICC_CMD_APF_B, 0x00U, TYPEB_PARAM_WUPB, 0x00U, 0x00U};
        if (calc_crc_b(handle, req, 3, &req[3]) != ESP_OK) {
            return false;
        }
        uint8_t atqb[16] = {0};
        size_t atqb_len = sizeof(atqb);
        uint8_t rx_bits = 0;
        return transceive(handle, req, sizeof(req), 0, atqb, &atqb_len, &rx_bits, true, false) == ESP_OK &&
               atqb_len >= 12 && rx_bits == 0 && atqb[0] == PICC_ATQB_PREFIX;
    }

    if (proto == FSV9512_PROTO_FELICA) {
        const uint8_t sensf_req[6] = {0x06U, 0x00U, 0xFFU, 0xFFU, 0x01U, 0x00U};
        uint8_t resp[32] = {0};
        size_t resp_len = sizeof(resp);
        uint8_t rx_bits = 0;
        return transceive(handle, sensf_req, sizeof(sensf_req), 0, resp, &resp_len, &rx_bits, false, true) == ESP_OK &&
               resp_len >= 18 && rx_bits == 0 && resp[1] == 0x01U;
    }

    return false;
}

esp_err_t fsv9512_measure_signal(fsv9512_handle_t handle, fsv9512_proto_t proto, uint8_t *out_strength)
{
    ESP_RETURN_ON_FALSE(handle && out_strength, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
    if (proto == FSV9512_PROTO_NONE) {
        *out_strength = 0;
        return ESP_OK;
    }

    /* 16-step pure-RX sensitivity ladder spanning the real operating window
     * (43 dB -> 38 dB -> 33 dB with fine MinLevel 8..15 steps).
     * TX drivers (CWGsP / GsNOn) are NEVER reduced, so energy-harvesting LED tags
     * stay rock-steady with zero flicker. Binary search finishes in 4 probes. */
    static const struct {
        uint8_t rf_cfg;
        uint8_t rx_thr;
        uint8_t strength_pct;
    } k_rx_ladder[16] = {
        {0x68U, 0x84U,   6U}, /*  0: 43 dB, Min=8  (baseline, farthest edge) */
        {0x68U, 0xA4U,  12U}, /*  1: 43 dB, Min=10 */
        {0x68U, 0xC4U,  18U}, /*  2: 43 dB, Min=12 */
        {0x68U, 0xE4U,  24U}, /*  3: 43 dB, Min=14 */
        {0x68U, 0xF4U,  30U}, /*  4: 43 dB, Min=15 */
        {0x58U, 0x84U,  36U}, /*  5: 38 dB, Min=8  */
        {0x58U, 0xA4U,  42U}, /*  6: 38 dB, Min=10 */
        {0x58U, 0xC4U,  48U}, /*  7: 38 dB, Min=12 */
        {0x58U, 0xE4U,  55U}, /*  8: 38 dB, Min=14 */
        {0x58U, 0xF4U,  62U}, /*  9: 38 dB, Min=15 */
        {0x48U, 0x84U,  69U}, /* 10: 33 dB, Min=8  */
        {0x48U, 0xA4U,  76U}, /* 11: 33 dB, Min=10 */
        {0x48U, 0xC4U,  84U}, /* 12: 33 dB, Min=12 */
        {0x48U, 0xD4U,  90U}, /* 13: 33 dB, Min=13 */
        {0x48U, 0xE4U,  95U}, /* 14: 33 dB, Min=14 */
        {0x48U, 0xF4U, 100U}, /* 15: 33 dB, Min=15 (touching / full brightness) */
    };

    const uint16_t probe_reload = (proto == FSV9512_PROTO_TYPE_A) ? TIMER_RELOAD_PROBE : TIMER_RELOAD_POLL;
    esp_err_t ret = set_timer_reload(handle, probe_reload);
    if (ret != ESP_OK) {
        return ret;
    }

    size_t best = 0;
    size_t lo = 1;
    size_t hi = (sizeof(k_rx_ladder) / sizeof(k_rx_ladder[0])) - 1U;
    while (lo <= hi) {
        const size_t mid = lo + (hi - lo) / 2U;
        ret = write_reg(handle, REG_RF_CFG, k_rx_ladder[mid].rf_cfg);
        if (ret == ESP_OK) {
            ret = write_reg(handle, REG_RX_THRESHOLD, k_rx_ladder[mid].rx_thr);
        }
        if (ret != ESP_OK) {
            break;
        }
        if (probe_signal_once(handle, proto)) {
            best = mid;
            lo = mid + 1U;
        } else {
            hi = mid - 1U;
        }
    }

    /* Always restore the validated reader baseline before returning. */
    (void)write_reg(handle, REG_RF_CFG, FSV9512_RFCFG_READER);
    (void)write_reg(handle, REG_RX_THRESHOLD, 0x84U);
    (void)set_timer_reload(handle, TIMER_RELOAD_POLL);

    if (ret != ESP_OK) {
        return ret;
    }

    *out_strength = k_rx_ladder[best].strength_pct;
    return ESP_OK;
}

bool fsv9512_type_b_supported(fsv9512_handle_t handle)
{
    return handle ? handle->type_b_supported : false;
}

static esp_err_t poll_type_a_once(fsv9512_handle_t handle, fsv9512_card_info_t *card, bool use_wupa)
{
    memset(card, 0, sizeof(*card));

    ESP_RETURN_ON_ERROR(clear_bit_mask(handle, REG_STATUS2, STATUS2_MF_CRYPTO1), TAG, "clear Crypto1 failed");
    ESP_RETURN_ON_ERROR(clear_bit_mask(handle, REG_COLL, COLL_VALUES_AFTER), TAG, "clear ValuesAfterColl failed");

    const uint8_t req_cmd = use_wupa ? PICC_CMD_WUPA : PICC_CMD_REQA;
    uint8_t atqa[2] = {0};
    size_t atqa_len = sizeof(atqa);
    uint8_t rx_bits = 0;

    esp_err_t ret = transceive(handle, &req_cmd, 1, 7, atqa, &atqa_len, &rx_bits, false, false);
    if (ret != ESP_OK) {
        return ret;
    }
    if (atqa_len != 2 || rx_bits != 0) {
        ESP_LOGD(TAG, "TypeA ATQA bad format: len=%u bits=%u data=%02X %02X",
                 (unsigned)atqa_len, (unsigned)rx_bits, atqa[0], atqa[1]);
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

        ret = transceive(handle, anticoll, sizeof(anticoll), 0, uid_cln, &cln_len, &rx_bits, false, false);
        if (ret != ESP_OK) {
            ESP_LOGD(TAG, "TypeA CL%u ANTICOLL failed: %s (ATQA=%02X%02X)",
                     (unsigned)(level + 1), esp_err_to_name(ret), atqa[0], atqa[1]);
            return ret == ESP_ERR_NOT_FOUND ? ESP_ERR_INVALID_RESPONSE : ret;
        }
        if (cln_len != 5 || rx_bits != 0) {
            ESP_LOGD(TAG, "TypeA CL%u ANTICOLL bad len=%u bits=%u",
                     (unsigned)(level + 1), (unsigned)cln_len, (unsigned)rx_bits);
            return ESP_ERR_INVALID_RESPONSE;
        }

        const uint8_t bcc = (uint8_t)(uid_cln[0] ^ uid_cln[1] ^ uid_cln[2] ^ uid_cln[3]);
        if (bcc != uid_cln[4]) {
            ESP_LOGD(TAG, "TypeA CL%u BCC mismatch: %02X %02X %02X %02X bcc=%02X exp=%02X",
                     (unsigned)(level + 1),
                     uid_cln[0], uid_cln[1], uid_cln[2], uid_cln[3], uid_cln[4], bcc);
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
        ret = transceive(handle, select_frame, sizeof(select_frame), 0, sak_resp, &sak_len, &rx_bits, true, false);
        if (ret != ESP_OK) {
            ESP_LOGD(TAG, "TypeA CL%u SELECT failed: %s",
                     (unsigned)(level + 1), esp_err_to_name(ret));
            return ret == ESP_ERR_NOT_FOUND ? ESP_ERR_INVALID_RESPONSE : ret;
        }
        if (sak_len != 3 || rx_bits != 0) {
            ESP_LOGD(TAG, "TypeA CL%u SELECT bad len=%u bits=%u",
                     (unsigned)(level + 1), (unsigned)sak_len, (unsigned)rx_bits);
            return ESP_ERR_INVALID_RESPONSE;
        }

        const uint8_t sak = sak_resp[0];
        if (sak & 0x04U) {
            if (uid_cln[0] != PICC_CASCADE_TAG || uid_pos + 3 > FSV9512_MAX_UID_LEN) {
                return ESP_ERR_INVALID_RESPONSE;
            }
            memcpy(&card->uid[uid_pos], &uid_cln[1], 3);
            uid_pos += 3;
        } else {
            if (uid_pos + 4 > FSV9512_MAX_UID_LEN) {
                return ESP_ERR_INVALID_RESPONSE;
            }
            memcpy(&card->uid[uid_pos], uid_cln, 4);
            uid_pos += 4;
            card->proto = FSV9512_PROTO_TYPE_A;
            card->uid_len = uid_pos;
            card->sak = sak;
            return ESP_OK;
        }
    }

    return ESP_ERR_INVALID_RESPONSE;
}

esp_err_t fsv9512_poll_type_a(fsv9512_handle_t handle, fsv9512_card_info_t *card, bool use_wupa)
{
    ESP_RETURN_ON_FALSE(handle && card, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
    ESP_RETURN_ON_ERROR(configure_type_a(handle), TAG, "switch to Type A failed");

    esp_err_t ret = ESP_ERR_NOT_FOUND;
    for (unsigned attempt = 0; attempt < TYPEA_POLL_MAX_TRIES; ++attempt) {
        ret = poll_type_a_once(handle, card, use_wupa);
        /* Only retry immediately on transient framing/collision errors (a tag responded);
         * an empty field (ESP_ERR_NOT_FOUND) returns right away without extra latency. */
        if (ret != ESP_ERR_INVALID_RESPONSE) {
            return ret;
        }
        if (attempt + 1 < TYPEA_POLL_MAX_TRIES) {
            vTaskDelay(pdMS_TO_TICKS(2));
        }
    }
    return ret;
}

esp_err_t fsv9512_halt_a(fsv9512_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    ESP_RETURN_ON_ERROR(fsv9512_mifare_stop_crypto(handle), TAG, "stop crypto1 failed");

    uint8_t frame[4] = {PICC_CMD_HLTA, 0x00U, 0x00U, 0x00U};
    ESP_RETURN_ON_ERROR(calc_crc_a(handle, frame, 2, &frame[2]), TAG, "HLTA CRC failed");

    esp_err_t ret = transceive(handle, frame, sizeof(frame), 0, NULL, NULL, NULL, false, false);
    if (ret == ESP_ERR_NOT_FOUND) {
        return ESP_OK;
    }
    return ret;
}

esp_err_t fsv9512_poll_type_b(fsv9512_handle_t handle, fsv9512_card_info_t *card, bool use_wupb)
{
    ESP_RETURN_ON_FALSE(handle && card, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
    if (!handle->type_b_supported) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    memset(card, 0, sizeof(*card));

    ESP_RETURN_ON_ERROR(configure_type_b(handle), TAG, "switch to Type B failed");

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

    esp_err_t ret = transceive(handle, reqb, sizeof(reqb), 0, atqb, &atqb_len, &rx_bits, true, false);
    if (ret != ESP_OK) {
        return ret;
    }
    if (atqb_len < 14 || rx_bits != 0 || atqb[0] != PICC_ATQB_PREFIX) {
        return ESP_ERR_INVALID_RESPONSE;
    }

    card->proto = FSV9512_PROTO_TYPE_B;
    card->uid_len = 4;
    memcpy(card->uid, &atqb[1], 4);
    memcpy(card->app_data, &atqb[5], 4);
    memcpy(card->proto_info, &atqb[9], 3);
    return ESP_OK;
}

esp_err_t fsv9512_halt_b(fsv9512_handle_t handle, const uint8_t pupi[4])
{
    ESP_RETURN_ON_FALSE(handle && pupi, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
    if (!handle->type_b_supported || handle->rf_mode != FSV9512_PROTO_TYPE_B) {
        return ESP_OK;
    }

    uint8_t frame[7] = {PICC_CMD_HLTB, pupi[0], pupi[1], pupi[2], pupi[3], 0x00U, 0x00U};
    ESP_RETURN_ON_ERROR(calc_crc_b(handle, frame, 5, &frame[5]), TAG, "HLTB CRC_B failed");

    uint8_t resp[4] = {0};
    size_t resp_len = sizeof(resp);
    esp_err_t ret = transceive(handle, frame, sizeof(frame), 0, resp, &resp_len, NULL, false, false);
    if (ret == ESP_ERR_NOT_FOUND) {
        return ESP_OK;
    }
    return ret;
}

esp_err_t fsv9512_poll_felica(fsv9512_handle_t handle, fsv9512_card_info_t *card)
{
    ESP_RETURN_ON_FALSE(handle && card, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
    memset(card, 0, sizeof(*card));

    ESP_RETURN_ON_ERROR(configure_felica_212k(handle), TAG, "switch to FeliCa failed");

    /* SENSF_REQ (Polling): [Len=0x06, Cmd=0x00, SC=0xFFFF, RC=0x01 (request system code), TSN=0x00]
     * Hardware TxCRCEn/RxCRCEn handles CRC-CCITT (preset 0x0000) automatically at 212 kbps. */
    const uint8_t sensf_req[6] = {0x06U, 0x00U, 0xFFU, 0xFFU, 0x01U, 0x00U};
    uint8_t resp[32] = {0};
    size_t resp_len = sizeof(resp);
    uint8_t rx_bits = 0;

    esp_err_t ret = transceive(handle, sensf_req, sizeof(sensf_req), 0, resp, &resp_len, &rx_bits, false, true);
    if (ret != ESP_OK) {
        return ret;
    }
    /* SENSF_RES: [Len (18 or 20), 0x01, IDm(8), PMm(8), optional RequestData/SC(2)] */
    if (resp_len < 18 || rx_bits != 0 || resp[1] != 0x01U) {
        return ESP_ERR_INVALID_RESPONSE;
    }

    card->proto = FSV9512_PROTO_FELICA;
    card->uid_len = 8;
    memcpy(card->uid, &resp[2], 8);
    memcpy(card->pmm, &resp[10], 8);
    if (resp_len >= 20) {
        card->sys_code[0] = resp[18];
        card->sys_code[1] = resp[19];
    }
    return ESP_OK;
}

esp_err_t fsv9512_read_type2_pages(fsv9512_handle_t handle, uint8_t start_page, uint8_t out_data[16])
{
    ESP_RETURN_ON_FALSE(handle && out_data, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");

    uint8_t cmd[4] = {PICC_CMD_READ_T2, start_page, 0x00U, 0x00U};
    ESP_RETURN_ON_ERROR(calc_crc_a(handle, cmd, 2, &cmd[2]), TAG, "READ CRC failed");

    ESP_RETURN_ON_ERROR(set_timer_reload(handle, TIMER_RELOAD_DATA), TAG, "set read timeout failed");

    esp_err_t ret = ESP_ERR_INVALID_RESPONSE;
    for (unsigned attempt = 0; attempt < TYPE2_READ_MAX_TRIES; ++attempt) {
        uint8_t resp[18] = {0};
        size_t resp_len = sizeof(resp);
        uint8_t rx_bits = 0;

        ret = transceive(handle, cmd, sizeof(cmd), 0, resp, &resp_len, &rx_bits, true, false);
        if (ret == ESP_OK) {
            if (resp_len == sizeof(resp) && rx_bits == 0) {
                memcpy(out_data, resp, 16);
                (void)set_timer_reload(handle, TIMER_RELOAD_POLL);
                return ESP_OK;
            }
            ret = ESP_ERR_INVALID_RESPONSE;
        }
        if (ret != ESP_ERR_INVALID_RESPONSE && ret != ESP_ERR_NOT_FOUND) {
            break;
        }
        if (attempt + 1 < TYPE2_READ_MAX_TRIES) {
            vTaskDelay(pdMS_TO_TICKS(2));
        }
    }

    (void)set_timer_reload(handle, TIMER_RELOAD_POLL);
    return ret;
}

esp_err_t fsv9512_read_type2_cc(fsv9512_handle_t handle, fsv9512_type2_cc_t *out_cc)
{
    ESP_RETURN_ON_FALSE(handle && out_cc, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
    memset(out_cc, 0, sizeof(*out_cc));

    uint8_t header[16] = {0};
    ESP_RETURN_ON_ERROR(fsv9512_read_type2_pages(handle, 0, header), TAG, "read pages 0..3 failed");

    out_cc->magic = header[12];
    out_cc->version = header[13];
    out_cc->mlen = header[14];
    out_cc->access = header[15];
    out_cc->user_bytes = (uint16_t)out_cc->mlen * 8U;
    out_cc->ndef_formatted = (out_cc->magic == 0xE1U) && (out_cc->mlen > 0);
    out_cc->writable = (out_cc->access & 0x0FU) == 0x00U;
    return ESP_OK;
}

esp_err_t fsv9512_write_type2_page(fsv9512_handle_t handle, uint8_t page, const uint8_t data[4])
{
    ESP_RETURN_ON_FALSE(handle && data, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
    ESP_RETURN_ON_FALSE(page >= FSV9512_TYPE2_FIRST_USER_PAGE, ESP_ERR_INVALID_ARG, TAG,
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

    ESP_RETURN_ON_ERROR(set_timer_reload(handle, TIMER_RELOAD_WRITE), TAG, "set write timeout failed");
    esp_err_t ret = transceive(handle, frame, sizeof(frame), 0, resp, &resp_len, &rx_bits, false, false);
    (void)set_timer_reload(handle, TIMER_RELOAD_POLL);
    if (ret != ESP_OK) {
        return ret;
    }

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

esp_err_t fsv9512_mifare_stop_crypto(fsv9512_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    return clear_bit_mask(handle, REG_STATUS2, STATUS2_MF_CRYPTO1);
}

esp_err_t fsv9512_mifare_auth(fsv9512_handle_t handle,
                              bool use_key_b,
                              uint8_t block_addr,
                              const uint8_t key[6],
                              const uint8_t uid_last4[4])
{
    ESP_RETURN_ON_FALSE(handle && key && uid_last4, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");

    uint8_t fifo[12];
    fifo[0] = use_key_b ? PICC_CMD_MF_AUTH_B : PICC_CMD_MF_AUTH_A;
    fifo[1] = block_addr;
    memcpy(&fifo[2], key, 6);
    memcpy(&fifo[8], uid_last4, 4);

    ESP_RETURN_ON_ERROR(set_timer_reload(handle, TIMER_RELOAD_DATA), TAG, "set auth timeout failed");
    esp_err_t ret = write_reg(handle, REG_COMMAND, CMD_IDLE);
    if (ret == ESP_OK) ret = write_reg(handle, REG_COM_IRQ, 0x7FU);
    if (ret == ESP_OK) ret = write_reg(handle, REG_FIFO_LEVEL, FIFO_FLUSH_BIT);
    if (ret == ESP_OK) ret = write_reg_buf(handle, REG_FIFO_DATA, fifo, sizeof(fifo));
    if (ret == ESP_OK) ret = write_reg(handle, REG_BIT_FRAMING, 0x00U);
    if (ret == ESP_OK) ret = write_reg(handle, REG_COMMAND, CMD_MF_AUTHENT);
    if (ret != ESP_OK) {
        (void)set_timer_reload(handle, TIMER_RELOAD_POLL);
        return ret;
    }

    uint8_t com_irq = 0;
    const int64_t deadline = esp_timer_get_time() + RF_POLL_TIMEOUT_US;
    bool completed = false;
    while (esp_timer_get_time() < deadline) {
        ret = read_reg(handle, REG_COM_IRQ, &com_irq);
        if (ret != ESP_OK) {
            (void)set_timer_reload(handle, TIMER_RELOAD_POLL);
            return ret;
        }
        if (com_irq & (IRQ_IDLE | IRQ_TIMER)) {
            completed = true;
            break;
        }
        vTaskDelay(1);
    }

    (void)write_reg(handle, REG_COMMAND, CMD_IDLE);
    (void)set_timer_reload(handle, TIMER_RELOAD_POLL);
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

esp_err_t fsv9512_mifare_read_block(fsv9512_handle_t handle, uint8_t block_addr, uint8_t out_data[16])
{
    return fsv9512_read_type2_pages(handle, block_addr, out_data);
}

esp_err_t fsv9512_rats_type_a(fsv9512_handle_t handle, uint8_t *out_ats, size_t *io_len)
{
    ESP_RETURN_ON_FALSE(handle && out_ats && io_len && *io_len >= 4, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");

    uint8_t frame[4] = {PICC_CMD_RATS, 0x80U, 0x00U, 0x00U};
    ESP_RETURN_ON_ERROR(calc_crc_a(handle, frame, 2, &frame[2]), TAG, "RATS CRC failed");

    uint8_t resp[FIFO_MAX_BYTES] = {0};
    size_t resp_len = sizeof(resp);
    uint8_t rx_bits = 0;

    ESP_RETURN_ON_ERROR(set_timer_reload(handle, TIMER_RELOAD_DATA), TAG, "set RATS timeout failed");
    esp_err_t ret = transceive(handle, frame, sizeof(frame), 0, resp, &resp_len, &rx_bits, true, false);
    (void)set_timer_reload(handle, TIMER_RELOAD_POLL);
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

esp_err_t fsv9512_deselect_type_a(fsv9512_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");

    uint8_t frame[3] = {PICC_CMD_DESELECT, 0x00U, 0x00U};
    ESP_RETURN_ON_ERROR(calc_crc_a(handle, frame, 1, &frame[1]), TAG, "DESELECT CRC failed");

    uint8_t resp[4] = {0};
    size_t resp_len = sizeof(resp);
    esp_err_t ret = transceive(handle, frame, sizeof(frame), 0, resp, &resp_len, NULL, false, false);
    if (ret == ESP_ERR_NOT_FOUND) {
        return ESP_OK;
    }
    return ret;
}

esp_err_t fsv9512_config_target(fsv9512_handle_t handle, const uint8_t config_25b[25])
{
    ESP_RETURN_ON_FALSE(handle && config_25b, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");

    ESP_RETURN_ON_ERROR(write_reg(handle, REG_COMMAND, CMD_IDLE), TAG, "config IDLE failed");
    ESP_RETURN_ON_ERROR(write_reg(handle, REG_COM_IRQ, 0x7FU), TAG, "config clear ComIrq failed");
    ESP_RETURN_ON_ERROR(write_reg(handle, REG_FIFO_LEVEL, FIFO_FLUSH_BIT), TAG, "config flush FIFO failed");
    ESP_RETURN_ON_ERROR(write_reg_buf(handle, REG_FIFO_DATA, config_25b, 25), TAG, "config write FIFO failed");
    ESP_RETURN_ON_ERROR(write_reg(handle, REG_COMMAND, CMD_CONFIG), TAG, "start CONFIG command failed");

    const int64_t deadline = esp_timer_get_time() + CRC_TIMEOUT_US;
    while (esp_timer_get_time() < deadline) {
        uint8_t com_irq = 0;
        ESP_RETURN_ON_ERROR(read_reg(handle, REG_COM_IRQ, &com_irq), TAG, "poll config ComIrq failed");
        if (com_irq & IRQ_IDLE) {
            return ESP_OK;
        }
        vTaskDelay(1);
    }
    (void)write_reg(handle, REG_COMMAND, CMD_IDLE);
    return ESP_ERR_TIMEOUT;
}

const char *fsv9512_card_type_name(uint8_t sak)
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

const char *fsv9512_card_short_badge(const fsv9512_card_info_t *card)
{
    if (!card) {
        return "NFC";
    }
    if (card->proto == FSV9512_PROTO_TYPE_B) {
        return "TYPE B";
    }
    if (card->proto == FSV9512_PROTO_FELICA) {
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
