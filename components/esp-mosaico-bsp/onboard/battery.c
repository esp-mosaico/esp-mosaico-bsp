/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "bsp/esp_mosaico.h"
#include "bq27220.h"
#include "esp_check.h"
#include "esp_log.h"
#include "i2c_bus.h"

#define BATTERY_KELVIN_OFFSET    273.15f

static const char *TAG = "S31-Mosaico-Battery";
static bq27220_handle_t s_gauge;
/* This wrapper borrows the BSP-owned bus and remains valid for the BSP lifetime. */
static i2c_bus_handle_t s_battery_bus;

/* Fixed-EDV profile characterized on DHDC 501220 3.7 V 65 mAh (28-32 C, 59 mA & 116 mA, 3.30 V cutoff). */
static const parameter_cedv_t s_default_cedv = {
    .full_charge_cap = 75,
    .design_cap = 65,
    .reserve_cap = 0,
    .near_full = 6,
    .self_discharge_rate = 20,
    /* Working-load Fixed-EDV from 116 mA OLED load run (3.30 V system cutoff, PCM cutoff 3.00 +/- 0.05 V). */
    .EDV0 = 3300,
    .EDV1 = 3466,
    .EDV2 = 3552,
    /* Unused in Fixed-EDV mode (EDV_CMP = 0); kept for profile verification consistency. */
    .EMF = 3670,
    .C0 = 115,
    .R0 = 968,
    .T0 = 4547,
    .R1 = 4764,
    .TC = 11,
    .C1 = 0,
    /* Dual-rate IR-compensated OCV table (R_dc = 0.60 Ohm, rested full OCV = 4191 mV, 3.30 V cutoff). */
    .DOD0 = 4191,
    .DOD10 = 4065,
    .DOD20 = 3971,
    .DOD30 = 3902,
    .DOD40 = 3842,
    .DOD50 = 3794,
    .DOD60 = 3755,
    .DOD70 = 3726,
    .DOD80 = 3695,
    .DOD90 = 3653,
    .DOD100 = 3357,
};

static const gauging_config_t s_default_gauging = {
    .CCT = true,
    .CSYNC = true,
    .SC = true,
    .FIXED_EDV0 = true,
    .FCC_LIM = true,
    .FC_FOR_VDQ = true,
    .IGNORE_SD = true,
};

/* Current and SYSDWN thresholds tuned for 65 mAh cell (3.30 V system cutoff, 100 mV clear hysteresis). */
static const bq27220_dm_param_t s_default_extra_dm[] = {
    {BQ_DM_TAPER_CURRENT, 10},
    {BQ_DM_DISCHARGE_DETECTION_THRESHOLD, 10},
    {BQ_DM_CHARGE_DETECTION_THRESHOLD, 10},
    {BQ_DM_QUIT_CURRENT, 5},
    {BQ_DM_SYSDOWN_SET_VOLT_THRESHOLD, 3300},
    {BQ_DM_SYSDOWN_SET_VOLT_TIME, 2},
    {BQ_DM_SYSDOWN_CLEAR_VOLT_THRESHOLD, 3400},
};

static esp_err_t battery_attach(void)
{
    if (s_gauge) {
        return ESP_OK;
    }
    bsp_board_variant_t variant;
    ESP_RETURN_ON_ERROR(bsp_board_variant_get(&variant), TAG, "get board variant failed");
    const bool v1_0 = variant == BSP_BOARD_VARIANT_V1_0;
    ESP_RETURN_ON_ERROR(bsp_i2c_init(), TAG, "shared I2C init failed");

    if (!s_battery_bus) {
        const gpio_num_t sda = v1_0 ? BSP_I2C_SDA_V1_0 : BSP_I2C_SDA_V1_2;
        const gpio_num_t scl = v1_0 ? BSP_I2C_SCL_V1_0 : BSP_I2C_SCL_V1_2;
        const i2c_config_t bus_config = {
            .mode = I2C_MODE_MASTER,
            .sda_io_num = sda,
            .scl_io_num = scl,
            .sda_pullup_en = GPIO_PULLUP_ENABLE,
            .scl_pullup_en = GPIO_PULLUP_ENABLE,
            .master.clk_speed = BSP_BATTERY_I2C_SPEED_HZ,
        };
        s_battery_bus = i2c_bus_create(BSP_I2C_PORT, &bus_config);
        ESP_RETURN_ON_FALSE(s_battery_bus, ESP_FAIL, TAG, "wrap shared I2C bus failed");
    }

    const bq27220_config_t config = {
        .i2c_bus = s_battery_bus,
        .cfg = &s_default_gauging,
        .cedv = &s_default_cedv,
        .extra_dm_params = s_default_extra_dm,
        .extra_dm_param_count = sizeof(s_default_extra_dm) / sizeof(s_default_extra_dm[0]),
    };
    s_gauge = bq27220_create(&config);
    ESP_RETURN_ON_FALSE(s_gauge, ESP_FAIL, TAG, "attach BQ27220 0x%02X failed", BSP_BATTERY_I2C_ADDR);

    const uint16_t voltage_mv = bq27220_get_voltage(s_gauge);
    ESP_LOGI(TAG, "BQ27220 online: address=0x%02X SDA=%d SCL=%d %u mV", BSP_BATTERY_I2C_ADDR,
             v1_0 ? BSP_I2C_SDA_V1_0 : BSP_I2C_SDA_V1_2,
             v1_0 ? BSP_I2C_SCL_V1_0 : BSP_I2C_SCL_V1_2, voltage_mv);
    ESP_LOGI(TAG, "BQ27220 default profile active: design=%u mAh fcc=%u mAh EDV=%u/%u/%u mV",
             s_default_cedv.design_cap, s_default_cedv.full_charge_cap,
             s_default_cedv.EDV0, s_default_cedv.EDV1, s_default_cedv.EDV2);
    return ESP_OK;
}

esp_err_t bsp_battery_init(void)
{
    if (s_gauge) {
        return ESP_OK;
    }
    return battery_attach();
}

esp_err_t bsp_battery_deinit(void)
{
    if (!s_gauge) {
        return ESP_OK;
    }
    ESP_RETURN_ON_ERROR(bq27220_delete(s_gauge), TAG, "detach BQ27220 failed");
    s_gauge = NULL;
    return ESP_OK;
}

esp_err_t bsp_battery_read_basic(int16_t *voltage_mv, int16_t *current_ma, float *temperature_c)
{
    ESP_RETURN_ON_FALSE(s_gauge, ESP_ERR_INVALID_STATE, TAG, "battery gauge is not initialized");
    ESP_RETURN_ON_FALSE(voltage_mv && current_ma && temperature_c, ESP_ERR_INVALID_ARG, TAG,
                        "battery output is null");

    *voltage_mv = (int16_t)bq27220_get_voltage(s_gauge);
    *current_ma = bq27220_get_current(s_gauge);
    const uint16_t temperature = bq27220_get_temperature(s_gauge);
    *temperature_c = temperature / 10.0f - BATTERY_KELVIN_OFFSET;
    return ESP_OK;
}

esp_err_t bsp_battery_read(bsp_battery_status_t *status)
{
    ESP_RETURN_ON_FALSE(status, ESP_ERR_INVALID_ARG, TAG, "battery status output is null");
    ESP_RETURN_ON_ERROR(bsp_battery_read_basic(&status->voltage_mv, &status->current_ma,
                                               &status->temperature_c), TAG,
                        "read battery basics failed");

    status->average_current_ma = bq27220_get_avgcurrent(s_gauge);
    status->average_power_mw = bq27220_get_average_power(s_gauge);
    status->max_load_current_ma = bq27220_get_maxload_current(s_gauge);
    status->standby_current_ma = bq27220_get_standby_current(s_gauge);
    battery_status_t battery_status = {0};
    ESP_RETURN_ON_ERROR(bq27220_get_battery_status(s_gauge, &battery_status), TAG, "read status failed");
    status->status_flags = battery_status.full;
    status->remaining_capacity_mah = bq27220_get_remaining_capacity(s_gauge);
    status->full_charge_capacity_mah = bq27220_get_full_charge_capacity(s_gauge);
    status->cycle_count = bq27220_get_cycle_count(s_gauge);
    status->time_to_empty_min = bq27220_get_time_to_empty(s_gauge);
    status->time_to_full_min = bq27220_get_time_to_full(s_gauge);
    status->state_of_charge = (uint8_t)bq27220_get_state_of_charge(s_gauge);
    status->state_of_health = (uint8_t)bq27220_get_state_of_health(s_gauge);
    return ESP_OK;
}
