/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "cal_gauge.h"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include "bsp/esp_mosaico.h"
#include "driver/i2c_master.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define KELVIN_OFFSET_C             273.15f
#define I2C_XFER_TIMEOUT_MS         100
#define DM_SELECT_SETTLE_MS         10
#define DM_SELECT_RETRIES           5
#define STATUS_POLL_MS              500
#define UNSEAL_LOCKOUT_WAIT_MS      4500
#define UNSEAL_MAX_ATTEMPTS         3
#define SEAL_TIMEOUT_MS             3000

/* BQ27220 Standard Commands (TI SLUUBD4A Table 2-1). */
#define CMD_CONTROL                 0x00
#define CMD_TEMPERATURE             0x06
#define CMD_VOLTAGE                 0x08
#define CMD_BATTERY_STATUS          0x0A
#define CMD_CURRENT                 0x0C
#define CMD_REMAINING_CAPACITY      0x10
#define CMD_FULL_CHARGE_CAPACITY    0x12
#define CMD_AVERAGE_CURRENT         0x14
#define CMD_STATE_OF_CHARGE         0x2C
#define CMD_OPERATION_STATUS        0x3A
#define CMD_DESIGN_CAPACITY         0x3C
#define CMD_MAC_SELECT              0x3E
#define CMD_MAC_DATA                0x40

/* BQ27220 Control() subcommands and security keys. */
#define CTRL_DEVICE_NUMBER          0x0001u
#define CTRL_SEALED                 0x0030u
#define UNSEAL_KEY_1                0x0414u
#define UNSEAL_KEY_2                0x3672u
#define BQ27220_DEVICE_ID           0x0220u
#define OP_SEC_MASK                 0x0006u
#define OP_SEC_SEALED               0x0006u
#define OP_SEC_UNSEALED             0x0004u

/* BQ27220 Data Memory addresses from TI SLUUBD4A Table 3-2. */
#define DM_ADDR_DEADBAND            0x91DEu
#define DM_ADDR_CHARGING_VOLTAGE    0x91FDu
#define DM_ADDR_TAPER_CURRENT       0x9201u
#define DM_ADDR_OPERATION_CONFIG_A  0x9206u
#define DM_ADDR_DSG_CURRENT_THRESH  0x9228u
#define DM_ADDR_CHG_CURRENT_THRESH  0x922Au
#define DM_ADDR_QUIT_CURRENT        0x922Cu
#define DM_ADDR_SYSDOWN_SET_VOLT    0x9240u
#define DM_ADDR_SYSDOWN_SET_TIME    0x9242u
#define DM_ADDR_SYSDOWN_CLEAR_VOLT  0x9243u
#define DM_ADDR_BATTERY_LOW_PCT     0x9251u
#define DM_ADDR_NEAR_FULL           0x926Bu
#define DM_ADDR_GAUGING_CONFIG      0x929Bu
#define DM_ADDR_CHARGE_TERM_VOLT    0x92A5u
#define DM_ADDR_FIXED_EDV0          0x92B4u
#define DM_ADDR_FIXED_EDV1          0x92B7u
#define DM_ADDR_FIXED_EDV2          0x92BAu

static const char *TAG = "cal_gauge";
static i2c_master_dev_handle_t s_i2c_dev;

static esp_err_t gauge_read_u16(uint8_t cmd, uint16_t *out)
{
    uint8_t raw[2] = {0};
    ESP_RETURN_ON_ERROR(i2c_master_transmit_receive(s_i2c_dev, &cmd, 1, raw, sizeof(raw), I2C_XFER_TIMEOUT_MS),
                        TAG, "I2C read cmd 0x%02X failed", cmd);
    *out = (uint16_t)raw[0] | ((uint16_t)raw[1] << 8);
    return ESP_OK;
}

static esp_err_t gauge_write_u16(uint8_t cmd, uint16_t value)
{
    const uint8_t buf[3] = {cmd, (uint8_t)(value & 0xFFu), (uint8_t)((value >> 8) & 0xFFu)};
    return i2c_master_transmit(s_i2c_dev, buf, sizeof(buf), I2C_XFER_TIMEOUT_MS);
}

static esp_err_t gauge_read_dm_u16(uint16_t addr, uint16_t *out)
{
    ESP_RETURN_ON_ERROR(gauge_write_u16(CMD_MAC_SELECT, addr), TAG, "select DM 0x%04X failed", addr);
    for (int attempt = 0; attempt < DM_SELECT_RETRIES; ++attempt) {
        vTaskDelay(pdMS_TO_TICKS(DM_SELECT_SETTLE_MS));
        uint16_t echoed = 0;
        ESP_RETURN_ON_ERROR(gauge_read_u16(CMD_MAC_SELECT, &echoed), TAG, "verify DM addr 0x%04X failed", addr);
        if (echoed == addr) {
            uint8_t reg = CMD_MAC_DATA;
            uint8_t raw[2] = {0};
            ESP_RETURN_ON_ERROR(i2c_master_transmit_receive(s_i2c_dev, &reg, 1, raw, sizeof(raw), I2C_XFER_TIMEOUT_MS),
                                TAG, "read DM data 0x%04X failed", addr);
            /* Data Memory values are big-endian in the MAC data buffer. */
            *out = ((uint16_t)raw[0] << 8) | (uint16_t)raw[1];
            return ESP_OK;
        }
        ESP_RETURN_ON_ERROR(gauge_write_u16(CMD_MAC_SELECT, addr), TAG, "reselect DM 0x%04X failed", addr);
    }
    ESP_LOGE(TAG, "DM read timeout at 0x%04X", addr);
    return ESP_ERR_TIMEOUT;
}

static esp_err_t gauge_unseal(void)
{
    uint16_t op = 0;
    ESP_RETURN_ON_ERROR(gauge_read_u16(CMD_OPERATION_STATUS, &op), TAG, "read OperationStatus failed");
    if ((op & OP_SEC_MASK) != OP_SEC_SEALED) {
        return ESP_OK;
    }

    /* Try immediately first; if rejected by the ~4 s post-seal lockout, wait quietly before retrying. */
    for (int attempt = 0; attempt < UNSEAL_MAX_ATTEMPTS; ++attempt) {
        if (attempt > 0) {
            vTaskDelay(pdMS_TO_TICKS(UNSEAL_LOCKOUT_WAIT_MS));
        }
        ESP_RETURN_ON_ERROR(gauge_write_u16(CMD_CONTROL, UNSEAL_KEY_1), TAG, "send unseal key 1 failed");
        vTaskDelay(pdMS_TO_TICKS(10));
        ESP_RETURN_ON_ERROR(gauge_write_u16(CMD_CONTROL, UNSEAL_KEY_2), TAG, "send unseal key 2 failed");
        vTaskDelay(pdMS_TO_TICKS(20));
        ESP_RETURN_ON_ERROR(gauge_read_u16(CMD_OPERATION_STATUS, &op), TAG, "poll OperationStatus failed");
        if ((op & OP_SEC_MASK) == OP_SEC_UNSEALED || (op & OP_SEC_MASK) == 0x0002u) {
            return ESP_OK;
        }
    }
    ESP_LOGE(TAG, "unseal timed out (OpStatus=0x%04X)", op);
    return ESP_ERR_TIMEOUT;
}

static esp_err_t gauge_seal(void)
{
    uint16_t op = 0;
    ESP_RETURN_ON_ERROR(gauge_read_u16(CMD_OPERATION_STATUS, &op), TAG, "read OperationStatus failed");
    if ((op & OP_SEC_MASK) == OP_SEC_SEALED) {
        return ESP_OK;
    }

    for (int attempt = 0; attempt < 2; ++attempt) {
        ESP_RETURN_ON_ERROR(gauge_write_u16(CMD_CONTROL, CTRL_SEALED), TAG, "send SEALED command failed");
        for (uint32_t waited_ms = 0; waited_ms <= SEAL_TIMEOUT_MS; waited_ms += STATUS_POLL_MS) {
            vTaskDelay(pdMS_TO_TICKS(waited_ms == 0 ? 50 : STATUS_POLL_MS));
            ESP_RETURN_ON_ERROR(gauge_read_u16(CMD_OPERATION_STATUS, &op), TAG, "poll SEALED status failed");
            if ((op & OP_SEC_MASK) == OP_SEC_SEALED) {
                return ESP_OK;
            }
        }
    }
    ESP_LOGE(TAG, "re-seal failed (OpStatus=0x%04X)", op);
    return ESP_ERR_TIMEOUT;
}

esp_err_t cal_gauge_init(void)
{
    if (s_i2c_dev) {
        return ESP_OK;
    }

    /* Use the BSP-owned native IDF v2 I2C master bus directly to avoid duplicate i2c_bus_create(). */
    ESP_RETURN_ON_ERROR(bsp_i2c_init(), TAG, "shared I2C init failed");
    i2c_master_bus_handle_t bus = bsp_i2c_get_handle();
    ESP_RETURN_ON_FALSE(bus != NULL, ESP_ERR_INVALID_STATE, TAG, "shared I2C bus handle is null");

    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = BSP_BATTERY_I2C_ADDR,
        .scl_speed_hz = BSP_BATTERY_I2C_SPEED_HZ,
    };
    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(bus, &dev_cfg, &s_i2c_dev), TAG, "add BQ27220 I2C device failed");

    /* Probe device number without modifying gauge RAM profile. */
    esp_err_t ret = gauge_write_u16(CMD_CONTROL, CTRL_DEVICE_NUMBER);
    if (ret == ESP_OK) {
        vTaskDelay(pdMS_TO_TICKS(15));
        uint16_t dev_id = 0;
        ret = gauge_read_u16(CMD_MAC_DATA, &dev_id);
        if (ret == ESP_OK && dev_id != BQ27220_DEVICE_ID) {
            ESP_LOGE(TAG, "unexpected BQ27220 device number: 0x%04X", dev_id);
            ret = ESP_ERR_NOT_FOUND;
        }
    }
    if (ret != ESP_OK) {
        (void)i2c_master_bus_rm_device(s_i2c_dev);
        s_i2c_dev = NULL;
    }
    return ret;
}

esp_err_t cal_gauge_deinit(void)
{
    if (!s_i2c_dev) {
        return ESP_OK;
    }
    ESP_RETURN_ON_ERROR(i2c_master_bus_rm_device(s_i2c_dev), TAG, "remove BQ27220 I2C device failed");
    s_i2c_dev = NULL;
    return ESP_OK;
}

esp_err_t cal_gauge_read(cal_gauge_sample_t *out)
{
    ESP_RETURN_ON_FALSE(s_i2c_dev != NULL, ESP_ERR_INVALID_STATE, TAG, "gauge not initialized");
    ESP_RETURN_ON_FALSE(out != NULL, ESP_ERR_INVALID_ARG, TAG, "sample output is null");

    uint16_t temp_raw = 0;
    uint16_t cur_raw = 0;
    uint16_t avg_cur_raw = 0;

    ESP_RETURN_ON_ERROR(gauge_read_u16(CMD_VOLTAGE, &out->voltage_mv), TAG, "read voltage failed");
    ESP_RETURN_ON_ERROR(gauge_read_u16(CMD_CURRENT, &cur_raw), TAG, "read current failed");
    ESP_RETURN_ON_ERROR(gauge_read_u16(CMD_AVERAGE_CURRENT, &avg_cur_raw), TAG, "read avg current failed");
    ESP_RETURN_ON_ERROR(gauge_read_u16(CMD_TEMPERATURE, &temp_raw), TAG, "read temperature failed");
    ESP_RETURN_ON_ERROR(gauge_read_u16(CMD_STATE_OF_CHARGE, &out->soc_pct), TAG, "read SOC failed");
    ESP_RETURN_ON_ERROR(gauge_read_u16(CMD_REMAINING_CAPACITY, &out->rem_cap_mah), TAG, "read RM failed");
    ESP_RETURN_ON_ERROR(gauge_read_u16(CMD_FULL_CHARGE_CAPACITY, &out->fcc_mah), TAG, "read FCC failed");
    ESP_RETURN_ON_ERROR(gauge_read_u16(CMD_BATTERY_STATUS, &out->battery_status), TAG, "read BatteryStatus failed");
    ESP_RETURN_ON_ERROR(gauge_read_u16(CMD_OPERATION_STATUS, &out->operation_status), TAG, "read OpStatus failed");

    /* Sanity-check for all-zero bus glitch (valid SEC bits 2:1 are always 0b01..0b11). */
    const uint16_t sec = (out->operation_status & OP_SEC_MASK) >> 1;
    ESP_RETURN_ON_FALSE(out->voltage_mv > 0 && out->voltage_mv < 6000 && temp_raw > 0 && sec != 0,
                        ESP_ERR_INVALID_RESPONSE, TAG,
                        "invalid gauge reading: V=%u temp_raw=%u OpStatus=0x%04X",
                        out->voltage_mv, temp_raw, out->operation_status);

    out->current_ma = (int16_t)cur_raw;
    out->avg_current_ma = (int16_t)avg_cur_raw;
    out->temperature_c = (float)temp_raw / 10.0f - KELVIN_OFFSET_C;
    return ESP_OK;
}

esp_err_t cal_gauge_print_diagnostics(void)
{
    ESP_RETURN_ON_FALSE(s_i2c_dev != NULL, ESP_ERR_INVALID_STATE, TAG, "gauge not initialized");

    cal_gauge_sample_t s = {0};
    ESP_RETURN_ON_ERROR(cal_gauge_read(&s), TAG, "read gauge sample failed");

    uint16_t design_cap = 0;
    ESP_RETURN_ON_ERROR(gauge_read_u16(CMD_DESIGN_CAPACITY, &design_cap), TAG, "read DesignCapacity failed");

    printf("\n--- BQ27220 Live Status ---\n");
    printf("Voltage=%u mV  Current=%d mA  AvgCurrent=%d mA  Temp=%.1f C\n",
           s.voltage_mv, s.current_ma, s.avg_current_ma, s.temperature_c);
    printf("SOC=%u%%  RM=%u mAh  FCC=%u mAh  DesignCap=%u mAh\n",
           s.soc_pct, s.rem_cap_mah, s.fcc_mah, design_cap);
    printf("BatteryStatus=0x%04X (DSG=%u SYSDWN=%u FC=%u FD=%u OCVGD=%u)  OpStatus=0x%04X (SEC=%u VDQ=%u EDV2=%u)\n",
           s.battery_status,
           (unsigned)((s.battery_status >> 0) & 1U),
           (unsigned)((s.battery_status >> 1) & 1U),
           (unsigned)((s.battery_status >> 9) & 1U),
           (unsigned)((s.battery_status >> 15) & 1U),
           (unsigned)((s.battery_status >> 5) & 1U),
           s.operation_status,
           (unsigned)((s.operation_status >> 1) & 3U),
           (unsigned)((s.operation_status >> 4) & 1U),
           (unsigned)((s.operation_status >> 3) & 1U));

    /* Briefly unseal to inspect Data Memory thresholds relevant to 65 mAh cells. */
    esp_err_t ret = gauge_unseal();
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "unseal failed (%s); skipping Data Memory dump", esp_err_to_name(ret));
        return ret;
    }

    uint16_t deadband_pair = 0, chg_volt = 0, taper_curr = 0, op_cfg_a = 0;
    uint16_t dsg_thresh = 0, chg_thresh = 0, quit_curr = 0, bat_low_pct = 0;
    uint16_t sysdown_set = 0, sysdown_time_pair = 0, sysdown_clear = 0;
    uint16_t near_full = 0, gcfg_raw = 0, term_v = 0, edv0 = 0, edv1 = 0, edv2 = 0;

    ESP_GOTO_ON_ERROR(gauge_read_dm_u16(DM_ADDR_DEADBAND, &deadband_pair), reseal, TAG, "read deadband failed");
    ESP_GOTO_ON_ERROR(gauge_read_dm_u16(DM_ADDR_CHARGING_VOLTAGE, &chg_volt), reseal, TAG, "read chg_volt failed");
    ESP_GOTO_ON_ERROR(gauge_read_dm_u16(DM_ADDR_TAPER_CURRENT, &taper_curr), reseal, TAG, "read taper_curr failed");
    ESP_GOTO_ON_ERROR(gauge_read_dm_u16(DM_ADDR_OPERATION_CONFIG_A, &op_cfg_a), reseal, TAG, "read op_cfg_a failed");
    ESP_GOTO_ON_ERROR(gauge_read_dm_u16(DM_ADDR_DSG_CURRENT_THRESH, &dsg_thresh), reseal, TAG, "read dsg_thresh failed");
    ESP_GOTO_ON_ERROR(gauge_read_dm_u16(DM_ADDR_CHG_CURRENT_THRESH, &chg_thresh), reseal, TAG, "read chg_thresh failed");
    ESP_GOTO_ON_ERROR(gauge_read_dm_u16(DM_ADDR_QUIT_CURRENT, &quit_curr), reseal, TAG, "read quit_curr failed");
    ESP_GOTO_ON_ERROR(gauge_read_dm_u16(DM_ADDR_SYSDOWN_SET_VOLT, &sysdown_set), reseal, TAG, "read sysdown_set failed");
    ESP_GOTO_ON_ERROR(gauge_read_dm_u16(DM_ADDR_SYSDOWN_SET_TIME, &sysdown_time_pair), reseal, TAG, "read sysdown_time failed");
    ESP_GOTO_ON_ERROR(gauge_read_dm_u16(DM_ADDR_SYSDOWN_CLEAR_VOLT, &sysdown_clear), reseal, TAG, "read sysdown_clear failed");
    ESP_GOTO_ON_ERROR(gauge_read_dm_u16(DM_ADDR_BATTERY_LOW_PCT, &bat_low_pct), reseal, TAG, "read bat_low failed");
    ESP_GOTO_ON_ERROR(gauge_read_dm_u16(DM_ADDR_NEAR_FULL, &near_full), reseal, TAG, "read near_full failed");
    ESP_GOTO_ON_ERROR(gauge_read_dm_u16(DM_ADDR_GAUGING_CONFIG, &gcfg_raw), reseal, TAG, "read gcfg failed");
    ESP_GOTO_ON_ERROR(gauge_read_dm_u16(DM_ADDR_CHARGE_TERM_VOLT, &term_v), reseal, TAG, "read term_v failed");
    ESP_GOTO_ON_ERROR(gauge_read_dm_u16(DM_ADDR_FIXED_EDV0, &edv0), reseal, TAG, "read edv0 failed");
    ESP_GOTO_ON_ERROR(gauge_read_dm_u16(DM_ADDR_FIXED_EDV1, &edv1), reseal, TAG, "read edv1 failed");
    ESP_GOTO_ON_ERROR(gauge_read_dm_u16(DM_ADDR_FIXED_EDV2, &edv2), reseal, TAG, "read edv2 failed");

    const uint8_t deadband_ma = (uint8_t)(deadband_pair >> 8);
    const uint8_t sysdown_time_s = (uint8_t)(sysdown_time_pair >> 8);
    printf("--- BQ27220 Data Memory Snapshot ---\n");
    printf("OpConfigA=0x%04X (TEMPS=%u [%s])  GaugingCfg=0x%04X (EDV_CMP=%u FIXED_EDV0=%u CSYNC=%u)\n",
           op_cfg_a, (unsigned)((op_cfg_a >> 15) & 1U),
           ((op_cfg_a >> 15) & 1U) ? "external NTC" : "internal sensor",
           gcfg_raw,
           (unsigned)((gcfg_raw >> 3) & 1U),
           (unsigned)((gcfg_raw >> 5) & 1U),
           (unsigned)((gcfg_raw >> 1) & 1U));
    printf("FixedEDV=%u/%u/%u mV  BatteryLow=%.2f%%  NearFull=%u mAh\n",
           edv0, edv1, edv2, (float)bat_low_pct / 100.0f, near_full);
    printf("ChargingV=%u mV  TaperV=%u mV  TaperI=%u mA  Deadband=%u mA\n",
           chg_volt, term_v, taper_curr, deadband_ma);
    printf("Thresholds: Dsg=%d mA  Chg=%d mA  Quit=%d mA  SysDown=%d/%d mV (%u s)\n",
           (int16_t)dsg_thresh, (int16_t)chg_thresh, (int16_t)quit_curr,
           (int16_t)sysdown_set, (int16_t)sysdown_clear, sysdown_time_s);

reseal:
    {
        esp_err_t seal_ret = gauge_seal();
        if (seal_ret != ESP_OK) {
            ESP_LOGE(TAG, "re-seal BQ27220 failed: %s", esp_err_to_name(seal_ret));
            if (ret == ESP_OK) {
                ret = seal_ret;
            }
        }
    }
    return ret;
}
