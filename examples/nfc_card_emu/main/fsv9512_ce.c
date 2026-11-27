/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include "fsv9512_ce.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_check.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "fsv9512_ce";

/* FSV9512 (PN512-compatible) register map */
#define REG_COMMAND         0x01U
#define REG_COM_IEN         0x02U
#define REG_DIV_IEN         0x03U
#define REG_COM_IRQ         0x04U
#define REG_DIV_IRQ         0x05U
#define REG_ERROR           0x06U
#define REG_STATUS1         0x07U
#define REG_STATUS2         0x08U
#define REG_FIFO_DATA       0x09U
#define REG_FIFO_LEVEL      0x0AU
#define REG_WATER_LEVEL     0x0BU
#define REG_CONTROL         0x0CU
#define REG_BIT_FRAMING     0x0DU
#define REG_COLL            0x0EU

#define REG_MODE            0x11U
#define REG_TX_MODE         0x12U
#define REG_RX_MODE         0x13U
#define REG_TX_CONTROL      0x14U
#define REG_TX_AUTO         0x15U
#define REG_TX_SEL          0x16U
#define REG_RX_SEL          0x17U
#define REG_RX_THRESHOLD    0x18U
#define REG_DEMOD           0x19U
#define REG_FEL_NFC1        0x1AU
#define REG_FEL_NFC2        0x1BU
#define REG_MIF_NFC         0x1CU
#define REG_MANUAL_RCV      0x1DU
#define REG_TYPE_B          0x1EU

#define REG_GS_N_OFF        0x23U
#define REG_MOD_WIDTH       0x24U
#define REG_TX_BIT_PHASE    0x25U
#define REG_RF_CFG          0x26U
#define REG_GS_N_ON         0x27U
#define REG_CW_GSP          0x28U
#define REG_MOD_GSP         0x29U
#define REG_T_MODE          0x2AU

#define REG_VERSION         0x37U

/* CommandReg (0x01) */
#define CMD_IDLE            0x00U
#define CMD_CONFIG          0x01U
#define CMD_TRANSCEIVE      0x0CU
#define CMD_AUTO_COLL       0x0DU
#define CMD_SOFT_RESET      0x0FU
#define CMD_POWER_DOWN_BIT  0x10U
#define CMD_MASK            0x0FU

/* ComIrqReg (0x04) */
#define IRQ_TIMER           0x01U
#define IRQ_ERR             0x02U
#define IRQ_IDLE            0x10U
#define IRQ_RX              0x20U
#define IRQ_TX              0x40U

/* DivIrqReg (0x05) */
#define DIV_IRQ_RF_OFF      0x01U
#define DIV_IRQ_RF_ON       0x02U

/* ErrorReg (0x06) */
#define ERR_PROTOCOL        0x01U
#define ERR_PARITY          0x02U
#define ERR_CRC             0x04U
#define ERR_BUFFER_OVFL     0x10U

/* Status1Reg (0x07) */
#define STATUS1_RF_ON       0x04U

/* Status2Reg (0x08) */
#define STATUS2_MODEM_MASK  0x07U
#define STATUS2_MODEM_WAIT  0x01U   /* Wait for StartSend */
#define STATUS2_TARGET_ACT  0x10U

/* FIFOLevelReg (0x0A) */
#define FIFO_FLUSH_BIT      0x80U
#define FIFO_LEVEL_MASK     0x7FU

/* BitFramingReg (0x0D) */
#define BIT_FRAMING_START   0x80U

#define I2C_XFER_TIMEOUT_MS 50
#define TX_COMPLETE_US      25000

struct fsv9512_ce_dev {
    i2c_master_dev_handle_t i2c_dev;
    uint8_t i2c_addr;
    uint8_t gsnoff_reg;
    bool listening;
    bool saw_target_activated;
    fsv9512_ce_diag_t last_diag;
};

static esp_err_t write_reg(fsv9512_ce_handle_t dev, uint8_t reg, uint8_t value)
{
    const uint8_t frame[2] = {reg, value};
    return i2c_master_transmit(dev->i2c_dev, frame, sizeof(frame), I2C_XFER_TIMEOUT_MS);
}

static esp_err_t write_reg_buf(fsv9512_ce_handle_t dev, uint8_t reg, const uint8_t *data, size_t len)
{
    if (len == 0 || len > FSV9512_CE_MAX_FRAME_BYTES) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t frame[1 + FSV9512_CE_MAX_FRAME_BYTES];
    frame[0] = reg;
    memcpy(&frame[1], data, len);
    return i2c_master_transmit(dev->i2c_dev, frame, 1 + len, I2C_XFER_TIMEOUT_MS);
}

static esp_err_t read_reg(fsv9512_ce_handle_t dev, uint8_t reg, uint8_t *out_value)
{
    return i2c_master_transmit_receive(dev->i2c_dev, &reg, 1, out_value, 1, I2C_XFER_TIMEOUT_MS);
}

static esp_err_t read_reg_buf(fsv9512_ce_handle_t dev, uint8_t reg, uint8_t *out_data, size_t len)
{
    if (len == 0 || len > FSV9512_CE_MAX_FRAME_BYTES) {
        return ESP_ERR_INVALID_ARG;
    }
    return i2c_master_transmit_receive(dev->i2c_dev, &reg, 1, out_data, len, I2C_XFER_TIMEOUT_MS);
}

static esp_err_t soft_reset(fsv9512_ce_handle_t dev)
{
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_COMMAND, CMD_SOFT_RESET), TAG, "soft reset failed");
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

static esp_err_t configure_iso14443a_card_emu(fsv9512_ce_handle_t dev)
{
    /* Reference settings from FSV9512 datasheet + NXP PN512 ISO 14443-A Card Emulation HAL. */
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_COMMAND, CMD_IDLE), TAG, "set IDLE failed");

    /* ControlReg = 0x00: Initiator=0 (Target / Card Emulation mode). */
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_CONTROL, 0x00U), TAG, "write ControlReg failed");

    /* TxControlReg = 0x84: active RF drivers OFF (Tx1RFEn=0, Tx2RFEn=0), InvTx2RFOn=1, CheckRF=1. */
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_TX_CONTROL, 0x84U), TAG, "write TxControlReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_TX_AUTO, 0x00U), TAG, "write TxAutoReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_TX_SEL, 0x10U), TAG, "write TxSelReg failed");

    /* TxModeReg / RxModeReg = 0x80: 106 kbps ISO/IEC 14443-A framing with hardware CRC_A. */
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_TX_MODE, 0x80U), TAG, "write TxModeReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_RX_MODE, 0x80U), TAG, "write RxModeReg failed");

    /* ModeReg = 0x3D: TxWaitRF=1, RxWaitRF=1, PolSigIn=1, ModeDetOff=1 (lock to 106k Type A), CRCPreset=01 (6363h). */
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_MODE, 0x3DU), TAG, "write ModeReg failed");

    /* Receiver & Miller decoder tuning for passive Target mode (NXP PN512 reference). */
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_RX_SEL, 0x80U), TAG, "write RxSelReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_RX_THRESHOLD, 0x44U), TAG, "write RxThresholdReg failed");
    /* DemodReg = 0x61: NXP PN512 106k Type-A Target standard (FixIQ=1, TauRcv=00 freeze PLL on 100% ASK). */
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_DEMOD, 0x61U), TAG, "write DemodReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_FEL_NFC1, 0x00U), TAG, "write FelNFC1Reg failed");
    /* FelNFC2Reg = 0x80: WaitForSelected=1 so AutoColl completes only after valid SELECT + first command. */
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_FEL_NFC2, 0x80U), TAG, "write FelNFC2Reg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_MIF_NFC, 0x62U), TAG, "write MifNFCReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_MANUAL_RCV, 0x00U), TAG, "write ManualRCVReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_TYPE_B, 0x00U), TAG, "write TypeBReg failed");

    /* Analog load-modulation & bit-phase settings. */
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_GS_N_OFF, dev->gsnoff_reg), TAG, "write GsNOffReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_MOD_WIDTH, 0x26U), TAG, "write ModWidthReg failed");
    /* TxBitPhaseReg = 0x87: RcvClkChange=1 (recover clock from external RF field), TxBitPhase=7. */
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_TX_BIT_PHASE, 0x87U), TAG, "write TxBitPhaseReg failed");
    /* RFCfgReg = 0x78: RxGain=7 (48 dB max sensitivity), RFLevel=8 (~170 mVpp per Table 155)
     * so ambient board noise never latches RFOn while a real phone field (>500 mVpp) still triggers immediately. */
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_RF_CFG, 0x78U), TAG, "write RFCfgReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_GS_N_ON, 0x6FU), TAG, "write GsNOnReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_CW_GSP, 0x20U), TAG, "write CWGsPReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_MOD_GSP, 0x20U), TAG, "write ModGsPReg failed");

    ESP_RETURN_ON_ERROR(write_reg(dev, REG_BIT_FRAMING, 0x00U), TAG, "write BitFramingReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_T_MODE, 0x00U), TAG, "write TModeReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_WATER_LEVEL, 0x37U), TAG, "write WaterLevelReg failed");
    ESP_RETURN_ON_ERROR(write_reg(dev, REG_STATUS2, 0x00U), TAG, "clear Status2Reg failed");
    return ESP_OK;
}

esp_err_t fsv9512_ce_new(const fsv9512_ce_config_t *config, fsv9512_ce_handle_t *out_handle)
{
    ESP_RETURN_ON_FALSE(config && config->i2c_bus && out_handle, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
    *out_handle = NULL;

    struct fsv9512_ce_dev *dev = calloc(1, sizeof(*dev));
    ESP_RETURN_ON_FALSE(dev, ESP_ERR_NO_MEM, TAG, "allocate FSV9512 CE context failed");

    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = config->i2c_addr ? config->i2c_addr : FSV9512_CE_I2C_ADDR_MIN_EA0,
        .scl_speed_hz = config->scl_speed_hz ? config->scl_speed_hz : FSV9512_CE_DEFAULT_I2C_HZ,
    };
    dev->i2c_addr = dev_cfg.device_address;
    dev->gsnoff_reg = config->gsnoff_reg ? config->gsnoff_reg : 0xF2U;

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
            ESP_LOGW(TAG, "Unexpected VersionReg=0x%02X at I2C 0x%02X", version, dev->i2c_addr);
            ret = ESP_ERR_INVALID_RESPONSE;
        } else if (ret == ESP_OK && version == 0x15U) {
            ESP_LOGE(TAG, "VersionReg=0x15 detected (WS1850S) - Card Emulation requires FSV9512!");
            ret = ESP_ERR_NOT_SUPPORTED;
        }
    }
    if (ret == ESP_OK) {
        ret = configure_iso14443a_card_emu(dev);
    }

    if (ret != ESP_OK) {
        (void)i2c_master_bus_rm_device(dev->i2c_dev);
        free(dev);
        return ret;
    }

    *out_handle = dev;
    return ESP_OK;
}

esp_err_t fsv9512_ce_del(fsv9512_ce_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    (void)write_reg(handle, REG_COMMAND, CMD_IDLE);
    esp_err_t ret = i2c_master_bus_rm_device(handle->i2c_dev);
    free(handle);
    return ret;
}

esp_err_t fsv9512_ce_read_version(fsv9512_ce_handle_t handle, uint8_t *out_version)
{
    ESP_RETURN_ON_FALSE(handle && out_version, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
    return read_reg(handle, REG_VERSION, out_version);
}

esp_err_t fsv9512_ce_set_card_params(fsv9512_ce_handle_t handle,
                                     const fsv9512_ce_card_params_t *params)
{
    ESP_RETURN_ON_FALSE(handle && params, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");

    /* FSV9512 datasheet Section 18.3.1.2: 25 bytes for Config (0x01) command:
     * [0..1]  SENS_RES (ATQA)
     * [2..4]  NFCID1[1..3] (byte 0 is fixed to 0x08 in silicon)
     * [5]     SEL_RES (SAK)
     * [6..23] FeliCa polling response (01 FE + 6B NFCID2 + 8B Pad + 2B SystemCode)
     * [24]    NFCID3 byte
     */
    uint8_t cfg[25] = {
        params->sens_res[0], params->sens_res[1],
        params->uid_tail[0], params->uid_tail[1], params->uid_tail[2],
        params->sel_res,
        /* FeliCa polling defaults (required by 25-byte Config command format) */
        0x01U, 0xFEU,
        params->uid_tail[0], params->uid_tail[1], params->uid_tail[2], 0x51U, 0x20U, 0x26U,
        0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U,
        0xFFU, 0xFFU,
        0x01U,
    };

    ESP_RETURN_ON_ERROR(write_reg(handle, REG_COMMAND, CMD_IDLE), TAG, "config IDLE failed");
    ESP_RETURN_ON_ERROR(write_reg(handle, REG_COM_IRQ, 0x7FU), TAG, "config clear ComIrq failed");
    ESP_RETURN_ON_ERROR(write_reg(handle, REG_FIFO_LEVEL, FIFO_FLUSH_BIT), TAG, "config flush FIFO failed");
    ESP_RETURN_ON_ERROR(write_reg_buf(handle, REG_FIFO_DATA, cfg, sizeof(cfg)), TAG, "config write FIFO failed");
    ESP_RETURN_ON_ERROR(write_reg(handle, REG_COMMAND, CMD_CONFIG), TAG, "start CONFIG failed");

    const int64_t deadline = esp_timer_get_time() + 20000;
    while (esp_timer_get_time() < deadline) {
        uint8_t com_irq = 0;
        ESP_RETURN_ON_ERROR(read_reg(handle, REG_COM_IRQ, &com_irq), TAG, "poll config ComIrq failed");
        if (com_irq & IRQ_IDLE) {
            return ESP_OK;
        }
        esp_rom_delay_us(200);
    }

    (void)write_reg(handle, REG_COMMAND, CMD_IDLE);
    return ESP_ERR_TIMEOUT;
}

esp_err_t fsv9512_ce_start_listen(fsv9512_ce_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");

    ESP_RETURN_ON_ERROR(write_reg(handle, REG_COMMAND, CMD_IDLE), TAG, "listen IDLE failed");
    ESP_RETURN_ON_ERROR(write_reg(handle, REG_FIFO_LEVEL, FIFO_FLUSH_BIT), TAG, "listen flush FIFO failed");
    ESP_RETURN_ON_ERROR(write_reg(handle, REG_CONTROL, 0x00U), TAG, "clear Initiator failed");
    ESP_RETURN_ON_ERROR(write_reg(handle, REG_TX_MODE, 0x80U), TAG, "set TxMode failed");
    ESP_RETURN_ON_ERROR(write_reg(handle, REG_RX_MODE, 0x80U), TAG, "set RxMode failed");
    ESP_RETURN_ON_ERROR(write_reg(handle, REG_BIT_FRAMING, 0x00U), TAG, "clear BitFraming failed");
    /* Clear MFHalted (bit 2) so REQA is accepted immediately in the next listen cycle. */
    ESP_RETURN_ON_ERROR(write_reg(handle, REG_MIF_NFC, 0x62U), TAG, "reset MifNFCReg failed");
    ESP_RETURN_ON_ERROR(write_reg(handle, REG_COM_IRQ, 0x7FU), TAG, "clear ComIrq failed");
    ESP_RETURN_ON_ERROR(write_reg(handle, REG_DIV_IRQ, 0x7FU), TAG, "clear DivIrq failed");
    ESP_RETURN_ON_ERROR(write_reg(handle, REG_COMMAND, CMD_AUTO_COLL), TAG, "start AutoColl failed");

    handle->listening = true;
    handle->saw_target_activated = false;
    return ESP_OK;
}

esp_err_t fsv9512_ce_stop_listen(fsv9512_ce_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    handle->listening = false;
    handle->saw_target_activated = false;
    ESP_RETURN_ON_ERROR(write_reg(handle, REG_COMMAND, CMD_IDLE), TAG, "stop listen failed");
    return write_reg(handle, REG_FIFO_LEVEL, FIFO_FLUSH_BIT);
}

static void capture_diag(fsv9512_ce_handle_t dev)
{
    fsv9512_ce_diag_t d = {0};
    (void)read_reg(dev, REG_COMMAND, &d.cmd);
    (void)read_reg(dev, REG_STATUS1, &d.status1);
    (void)read_reg(dev, REG_STATUS2, &d.status2);
    (void)read_reg(dev, REG_COM_IRQ, &d.com_irq);
    (void)read_reg(dev, REG_DIV_IRQ, &d.div_irq);
    (void)read_reg(dev, REG_ERROR, &d.err);
    (void)read_reg(dev, REG_FIFO_LEVEL, &d.fifo_level);
    (void)read_reg(dev, REG_MIF_NFC, &d.mif_nfc);
    dev->last_diag = d;
}

void fsv9512_ce_get_last_diag(fsv9512_ce_handle_t handle, fsv9512_ce_diag_t *out_diag)
{
    if (!handle || !out_diag) {
        return;
    }
    *out_diag = handle->last_diag;
}

esp_err_t fsv9512_ce_dump_rf_regs(fsv9512_ce_handle_t handle, char *out_buf, size_t out_size)
{
    ESP_RETURN_ON_FALSE(handle && out_buf && out_size > 0, ESP_ERR_INVALID_ARG, TAG, "invalid args");
    uint8_t mode = 0, txctl = 0, rxth = 0, demod = 0, fel2 = 0, mif = 0, gsn = 0, txbp = 0, rfcfg = 0;
    ESP_RETURN_ON_ERROR(read_reg(handle, REG_MODE, &mode), TAG, "read ModeReg failed");
    ESP_RETURN_ON_ERROR(read_reg(handle, REG_TX_CONTROL, &txctl), TAG, "read TxControlReg failed");
    ESP_RETURN_ON_ERROR(read_reg(handle, REG_RX_THRESHOLD, &rxth), TAG, "read RxThresholdReg failed");
    ESP_RETURN_ON_ERROR(read_reg(handle, REG_DEMOD, &demod), TAG, "read DemodReg failed");
    ESP_RETURN_ON_ERROR(read_reg(handle, REG_FEL_NFC2, &fel2), TAG, "read FelNFC2Reg failed");
    ESP_RETURN_ON_ERROR(read_reg(handle, REG_MIF_NFC, &mif), TAG, "read MifNFCReg failed");
    ESP_RETURN_ON_ERROR(read_reg(handle, REG_GS_N_OFF, &gsn), TAG, "read GsNOffReg failed");
    ESP_RETURN_ON_ERROR(read_reg(handle, REG_TX_BIT_PHASE, &txbp), TAG, "read TxBitPhaseReg failed");
    ESP_RETURN_ON_ERROR(read_reg(handle, REG_RF_CFG, &rfcfg), TAG, "read RFCfgReg failed");
    snprintf(out_buf, out_size,
             "Mode=0x%02X TxCtl=0x%02X RxTh=0x%02X Demod=0x%02X Fel2=0x%02X Mif=0x%02X GsNOff=0x%02X TxBP=0x%02X RFCfg=0x%02X",
             mode, txctl, rxth, demod, fel2, mif, gsn, txbp, rfcfg);
    return ESP_OK;
}

esp_err_t fsv9512_ce_poll_listen(fsv9512_ce_handle_t handle,
                                 fsv9512_ce_event_t *out_event,
                                 bool *out_ext_rf,
                                 uint8_t *rx_buf,
                                 size_t *io_rx_len)
{
    ESP_RETURN_ON_FALSE(handle && out_event, ESP_ERR_INVALID_ARG, TAG, "invalid arguments");
    *out_event = FSV9512_CE_EVT_NONE;
    if (io_rx_len) {
        *io_rx_len = 0;
    }

    uint8_t status1 = 0;
    uint8_t status2 = 0;
    uint8_t com_irq = 0;
    ESP_RETURN_ON_ERROR(read_reg(handle, REG_STATUS1, &status1), TAG, "read Status1Reg failed");
    ESP_RETURN_ON_ERROR(read_reg(handle, REG_STATUS2, &status2), TAG, "read Status2Reg failed");
    ESP_RETURN_ON_ERROR(read_reg(handle, REG_COM_IRQ, &com_irq), TAG, "read ComIrqReg failed");

    const bool ext_rf = (status1 & STATUS1_RF_ON) != 0;
    if (out_ext_rf) {
        *out_ext_rf = ext_rf;
    }

    const bool activated = (status2 & STATUS2_TARGET_ACT) != 0;
    const uint8_t modem_state = status2 & STATUS2_MODEM_MASK;

    if (activated) {
        handle->saw_target_activated = true;
    }

    /* Fast path: when TargetActivated is set and RxIRq / IdleIRq / WaitForStartSend fired,
     * read FIFO immediately to stay well within ISO/IEC 14443-4 FWT_activation (4.833 ms)!
     */
    const bool rx_ready = activated &&
                          ((modem_state == STATUS2_MODEM_WAIT) ||
                           ((com_irq & (IRQ_RX | IRQ_IDLE)) != 0));
    if (rx_ready) {
        uint8_t fifo_level = 0;
        ESP_RETURN_ON_ERROR(read_reg(handle, REG_FIFO_LEVEL, &fifo_level), TAG, "read FIFOLevel failed");
        const size_t nbytes = fifo_level & FIFO_LEVEL_MASK;
        if (nbytes > 0) {
            uint8_t err_reg = 0;
            ESP_RETURN_ON_ERROR(read_reg(handle, REG_ERROR, &err_reg), TAG, "read ErrorReg failed");
            if (err_reg & (ERR_BUFFER_OVFL | ERR_PROTOCOL | ERR_PARITY)) {
                capture_diag(handle);
                *out_event = FSV9512_CE_EVT_RF_ERROR;
                return ESP_OK;
            }

            if (rx_buf && io_rx_len) {
                const size_t to_read = (nbytes <= FSV9512_CE_MAX_FRAME_BYTES) ? nbytes : FSV9512_CE_MAX_FRAME_BYTES;
                ESP_RETURN_ON_ERROR(read_reg_buf(handle, REG_FIFO_DATA, rx_buf, to_read), TAG, "read AutoColl FIFO failed");
                *io_rx_len = to_read;
            }
            *out_event = FSV9512_CE_EVT_ACTIVATED_RX;
            return ESP_OK;
        }
    }

    uint8_t cmd_reg = 0;
    ESP_RETURN_ON_ERROR(read_reg(handle, REG_COMMAND, &cmd_reg), TAG, "read CommandReg failed");
    const uint8_t active_cmd = cmd_reg & CMD_MASK;

    /* Case 2: Reader selected our UID and later deactivated (live !ext_rf or !activated).
     * NEVER check latched DivIrqReg.RFOffIRq here! A stale RFOffIRq from a prior phone poll
     * would otherwise abort AutoColl in the ~400 us window between SELECT and RATS!
     */
    if (handle->saw_target_activated && (!ext_rf || !activated)) {
        capture_diag(handle);
        handle->saw_target_activated = false;
        *out_event = FSV9512_CE_EVT_UID_SELECTED;
        return ESP_OK;
    }

    /* Case 3: AutoColl exited unexpectedly (e.g. error or external RF glitch) - restart cleanly. */
    if (handle->listening && active_cmd != CMD_AUTO_COLL && !activated) {
        capture_diag(handle);
        *out_event = FSV9512_CE_EVT_RF_ERROR;
        return ESP_OK;
    }

    return ESP_OK;
}

esp_err_t fsv9512_ce_target_transceive(fsv9512_ce_handle_t handle,
                                       const uint8_t *tx_data,
                                       size_t tx_len,
                                       uint8_t *rx_buf,
                                       size_t *io_rx_len,
                                       uint32_t rx_timeout_ms)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    ESP_RETURN_ON_FALSE(!tx_data || (tx_len > 0 && tx_len <= FSV9512_CE_MAX_FRAME_BYTES),
                        ESP_ERR_INVALID_ARG, TAG, "invalid TX length %u", (unsigned)tx_len);

    if (tx_data && tx_len > 0) {
        ESP_RETURN_ON_ERROR(write_reg(handle, REG_COM_IRQ, 0x7FU), TAG, "clear ComIrq failed");
        ESP_RETURN_ON_ERROR(write_reg(handle, REG_DIV_IRQ, 0x7FU), TAG, "clear DivIrq failed");
        ESP_RETURN_ON_ERROR(write_reg(handle, REG_FIFO_LEVEL, FIFO_FLUSH_BIT), TAG, "flush TX FIFO failed");
        ESP_RETURN_ON_ERROR(write_reg_buf(handle, REG_FIFO_DATA, tx_data, tx_len), TAG, "write TX FIFO failed");
        ESP_RETURN_ON_ERROR(write_reg(handle, REG_BIT_FRAMING, 0x00U), TAG, "clear BitFraming failed");

        uint8_t cmd_reg = 0;
        ESP_RETURN_ON_ERROR(read_reg(handle, REG_COMMAND, &cmd_reg), TAG, "read CommandReg failed");
        if ((cmd_reg & CMD_MASK) != CMD_TRANSCEIVE) {
            ESP_RETURN_ON_ERROR(write_reg(handle, REG_COMMAND, CMD_TRANSCEIVE), TAG, "start TRANSCEIVE failed");
        }
        ESP_RETURN_ON_ERROR(write_reg(handle, REG_BIT_FRAMING, BIT_FRAMING_START), TAG, "trigger StartSend failed");

        /* Wait for load-modulated transmission to finish. */
        const int64_t tx_deadline = esp_timer_get_time() + TX_COMPLETE_US;
        bool tx_done = false;
        while (esp_timer_get_time() < tx_deadline) {
            uint8_t com_irq = 0;
            ESP_RETURN_ON_ERROR(read_reg(handle, REG_COM_IRQ, &com_irq), TAG, "poll TX ComIrq failed");
            if (com_irq & (IRQ_TX | IRQ_RX)) {
                tx_done = true;
                break;
            }
            esp_rom_delay_us(100);
        }

        (void)write_reg(handle, REG_BIT_FRAMING, 0x00U);
        if (!tx_done) {
            capture_diag(handle);
            return ESP_ERR_TIMEOUT;
        }
        /* Clear TxIRq only; keep any already-latched RxIRq intact! */
        ESP_RETURN_ON_ERROR(write_reg(handle, REG_COM_IRQ, IRQ_TX), TAG, "clear TxIRq failed");
    }

    if (!rx_buf || !io_rx_len) {
        return ESP_OK;
    }

    const size_t max_rx = *io_rx_len;
    *io_rx_len = 0;

    const int64_t rx_deadline = esp_timer_get_time() + (int64_t)rx_timeout_ms * 1000LL;
    unsigned yield_ticks = 0;
    unsigned rf_lost_polls = 0;
    while (esp_timer_get_time() < rx_deadline) {
        uint8_t com_irq = 0;
        ESP_RETURN_ON_ERROR(read_reg(handle, REG_COM_IRQ, &com_irq), TAG, "poll RX ComIrq failed");
        if (com_irq & IRQ_RX) {
            uint8_t err_reg = 0;
            uint8_t fifo_level = 0;
            ESP_RETURN_ON_ERROR(read_reg(handle, REG_ERROR, &err_reg), TAG, "read RX ErrorReg failed");
            ESP_RETURN_ON_ERROR(read_reg(handle, REG_FIFO_LEVEL, &fifo_level), TAG, "read RX FIFOLevel failed");
            const size_t nbytes = fifo_level & FIFO_LEVEL_MASK;

            if (err_reg & (ERR_BUFFER_OVFL | ERR_PROTOCOL | ERR_PARITY | ERR_CRC)) {
                capture_diag(handle);
                return ESP_ERR_INVALID_RESPONSE;
            }
            if (nbytes == 0 || nbytes > max_rx) {
                capture_diag(handle);
                return ESP_ERR_INVALID_RESPONSE;
            }

            ESP_RETURN_ON_ERROR(read_reg_buf(handle, REG_FIFO_DATA, rx_buf, nbytes), TAG, "read RX FIFO failed");
            ESP_RETURN_ON_ERROR(write_reg(handle, REG_COM_IRQ, IRQ_RX), TAG, "clear RxIRq failed");
            *io_rx_len = nbytes;
            return ESP_OK;
        }

        /* Debounce RF loss so brief 100% ASK pauses from the phone never abort an active APDU! */
        uint8_t status1 = 0;
        uint8_t status2 = 0;
        ESP_RETURN_ON_ERROR(read_reg(handle, REG_STATUS1, &status1), TAG, "poll RX Status1 failed");
        ESP_RETURN_ON_ERROR(read_reg(handle, REG_STATUS2, &status2), TAG, "poll RX Status2 failed");
        if (!(status2 & STATUS2_TARGET_ACT)) {
            capture_diag(handle);
            return ESP_ERR_INVALID_STATE;
        }
        if (!(status1 & STATUS1_RF_ON)) {
            if (++rf_lost_polls >= 12) {
                capture_diag(handle);
                return ESP_ERR_INVALID_STATE;
            }
        } else {
            rf_lost_polls = 0;
        }

        esp_rom_delay_us(200);
        if (++yield_ticks >= 10) {
            yield_ticks = 0;
            vTaskDelay(1);
        }
    }

    capture_diag(handle);
    return ESP_ERR_TIMEOUT;
}
