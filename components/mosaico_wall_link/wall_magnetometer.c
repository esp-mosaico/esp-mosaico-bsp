/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "wall_magnetometer.h"
#include "wall_sensor_bus.h"

#include <stdbool.h>
#include <string.h>
#include "bsp/esp_mosaico.h"
#include "bsp/magnetometer.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#ifdef CONFIG_WALL_LINK_MAG_FORCED_VALIDATION
#include "esp_rom_sys.h"
#include "freertos/task.h"
#endif

#define REGULAR_XY_REGISTER 4U
#ifdef CONFIG_WALL_LINK_MAG_FAST_Z
#define REGULAR_Z_REGISTER 2U
#else
#define REGULAR_Z_REGISTER 14U
#endif

#ifdef CONFIG_WALL_LINK_MAG_FORCED_VALIDATION
#ifdef CONFIG_WALL_LINK_MAG_FAST_Z
#define FORCED_READ_DELAY_US 5000U
#else
#define FORCED_READ_DELAY_US 11000U
#endif
#define FORCED_RETRY_US 2000U
#define FORCED_TRIGGER_SKEW_US 5000U
#define FORCED_DRDY_RETRY_LIMIT_US 25000U
#define EXPECTED_POWER_MODE BMM150_POWERMODE_SLEEP
#else
#define EXPECTED_POWER_MODE BMM150_POWERMODE_NORMAL
#endif

typedef struct {
    struct bmm150_dev device;
    bmm150_read_fptr_t read;
    bmm150_write_fptr_t write;
    bmm150_delay_us_fptr_t delay;
    void *interface;
    bool failed;
#ifdef CONFIG_WALL_LINK_MAG_FORCED_VALIDATION
    uint8_t forced_control;
#endif
} transport_t;

static transport_t s_transport[WALL_MAGNETOMETER_COUNT];
static bool s_bsp_ready, s_initialized;
static uint32_t s_bus_generation;
static uint64_t s_retry_after_us, s_ready_since_us, s_last_pair_us;

static uint64_t now_us(void) { return (uint64_t)esp_timer_get_time(); }

static bool trim_present(const struct bmm150_trim_registers *t) { return t->dig_xyz1 && t->dig_z1 && t->dig_z2; }
static void checked_delay(uint32_t duration, void *context) { transport_t *t = context; t->delay(duration, t->interface); }

static BMM150_INTF_RET_TYPE checked_read(uint8_t reg, uint8_t *data, uint32_t size, void *context)
{
    transport_t *t = context;
    memset(data, 0, size);
    if (t->failed || !wall_sensor_bus_lock(WALL_SENSOR_BUS_GATE_MS)) { t->failed = true; return (BMM150_INTF_RET_TYPE)-1; }
    const BMM150_INTF_RET_TYPE err = t->read(reg, data, size, t->interface);
    wall_sensor_bus_unlock();
    if (err != BMM150_INTF_RET_SUCCESS) t->failed = true;
    return err;
}

static BMM150_INTF_RET_TYPE checked_write(uint8_t reg, const uint8_t *data, uint32_t size, void *context)
{
    transport_t *t = context;
    if (t->failed || !wall_sensor_bus_lock(WALL_SENSOR_BUS_GATE_MS)) { t->failed = true; return (BMM150_INTF_RET_TYPE)-1; }
    const BMM150_INTF_RET_TYPE err = t->write(reg, data, size, t->interface);
    wall_sensor_bus_unlock();
    if (err != BMM150_INTF_RET_SUCCESS) t->failed = true;
    return err;
}

static esp_err_t configure(unsigned id)
{
    const struct bmm150_dev *bsp = bsp_magnetometer_get_handle((bsp_magnetometer_t)id);
    if (!bsp || !bsp->read || !bsp->write || !bsp->delay_us) return ESP_ERR_INVALID_STATE;
    transport_t *t = &s_transport[id];
    t->failed = false; t->device = *bsp;
    t->read = bsp->read; t->write = bsp->write; t->delay = bsp->delay_us; t->interface = bsp->intf_ptr;
    struct bmm150_dev *d = &t->device;
    d->read = checked_read; d->write = checked_write; d->delay_us = checked_delay; d->intf_ptr = t;
    d->chip_id = 0; memset(&d->trim_data, 0, sizeof(d->trim_data));
    uint8_t chip_id = 0, control = 0;
    if (bmm150_init(d) != BMM150_OK || bmm150_get_regs(BMM150_REG_CHIP_ID, &chip_id, 1, d) != BMM150_OK || t->failed) return ESP_FAIL;
    if (chip_id != BMM150_CHIP_ID || d->chip_id != BMM150_CHIP_ID || !trim_present(&d->trim_data)) return ESP_ERR_INVALID_RESPONSE;
    const uint8_t st_mask = BMM150_SELF_TEST_MSK | BMM150_ADV_SELF_TEST_MSK;
    if (bmm150_get_regs(BMM150_REG_OP_MODE, &control, 1, d) != BMM150_OK || t->failed) return ESP_FAIL;
    control &= (uint8_t)~st_mask;
    if (bmm150_set_regs(BMM150_REG_OP_MODE, &control, 1, d) != BMM150_OK ||
        bmm150_get_regs(BMM150_REG_OP_MODE, &control, 1, d) != BMM150_OK || t->failed) return ESP_FAIL;
    if (control & st_mask) return ESP_ERR_INVALID_RESPONSE;
    const struct bmm150_settings sleep = {
        .pwr_mode = BMM150_POWERMODE_SLEEP, .data_rate = BMM150_DATA_RATE_20HZ,
        .xy_rep = REGULAR_XY_REGISTER, .z_rep = REGULAR_Z_REGISTER, .int_settings.data_overrun_en = 1,
    };
    const uint16_t fields = BMM150_SEL_DATA_RATE | BMM150_SEL_CONTROL_MEASURE | BMM150_SEL_XY_REP | BMM150_SEL_Z_REP |
                            BMM150_SEL_DATA_OVERRUN_INT | BMM150_SEL_DRDY_PIN_EN | BMM150_SEL_INT_PIN_EN;
    if (bmm150_set_op_mode(&sleep, d) != BMM150_OK || bmm150_set_sensor_settings(fields, &sleep, d) != BMM150_OK ||
        bmm150_get_regs(BMM150_REG_OP_MODE, &control, 1, d) != BMM150_OK || t->failed) return ESP_FAIL;
    return BMM150_GET_BITS(control, BMM150_OP_MODE) == BMM150_POWERMODE_SLEEP ? ESP_OK : ESP_ERR_INVALID_RESPONSE;
}

static esp_err_t verify_configuration(unsigned id)
{
    transport_t *t = &s_transport[id];
    uint8_t actual[8];
    if (bmm150_get_regs(BMM150_REG_POWER_CONTROL, actual, sizeof(actual), &t->device) != BMM150_OK || t->failed) {
        return ESP_FAIL;
    }
    const uint8_t pwr = (actual[0] & BMM150_POWER_CONTROL_BIT_MSK) ?
        BMM150_GET_BITS(actual[1], BMM150_OP_MODE) : BMM150_POWERMODE_SUSPEND;
    if ((actual[1] & (BMM150_SELF_TEST_MSK | BMM150_ADV_SELF_TEST_MSK)) ||
        pwr != EXPECTED_POWER_MODE || BMM150_GET_BITS(actual[1], BMM150_ODR) != BMM150_DATA_RATE_20HZ ||
        actual[6] != REGULAR_XY_REGISTER || actual[7] != REGULAR_Z_REGISTER ||
        BMM150_GET_BITS(actual[3], BMM150_CONTROL_MEASURE) ||
        !(actual[2] & BMM150_DATA_OVERRUN_INT_MSK) ||
        (actual[3] & (BMM150_DRDY_EN_MSK | BMM150_INT_PIN_EN_MSK))) return ESP_ERR_INVALID_RESPONSE;
#ifdef CONFIG_WALL_LINK_MAG_FORCED_VALIDATION
    t->forced_control = BMM150_SET_BITS(actual[1], BMM150_OP_MODE, BMM150_POWERMODE_FORCED);
#endif
    return ESP_OK;
}

static esp_err_t configure_all(uint32_t *configured_generation)
{
    const uint32_t before = wall_sensor_bus_generation();
    esp_err_t err = ESP_OK;
    for (unsigned id = 0; err == ESP_OK && id < WALL_MAGNETOMETER_COUNT; ++id) err = configure(id);
    for (unsigned id = 0; err == ESP_OK && id < WALL_MAGNETOMETER_COUNT; ++id) {
        uint8_t discard[9];
        if (checked_read(BMM150_REG_DATA_X_LSB, discard, sizeof(discard), &s_transport[id]) != BMM150_INTF_RET_SUCCESS) {
            err = ESP_FAIL;
        }
    }
#ifndef CONFIG_WALL_LINK_MAG_FORCED_VALIDATION
    const struct bmm150_settings normal = { .pwr_mode = BMM150_POWERMODE_NORMAL };
    for (unsigned id = 0; err == ESP_OK && id < WALL_MAGNETOMETER_COUNT; ++id) {
        if (bmm150_set_op_mode(&normal, &s_transport[id].device) != BMM150_OK || s_transport[id].failed) err = ESP_FAIL;
    }
#endif
    for (unsigned id = 0; err == ESP_OK && id < WALL_MAGNETOMETER_COUNT; ++id) err = verify_configuration(id);
    const uint32_t after = wall_sensor_bus_generation();
    if (err == ESP_OK) {
        *configured_generation = after;
        if (before != after) err = ESP_ERR_INVALID_STATE;
    }
    return err;
}

esp_err_t wall_magnetometer_init(void)
{
    memset(s_transport, 0, sizeof(s_transport));
    s_bsp_ready = s_initialized = false;
    s_bus_generation = 0;
    s_retry_after_us = s_ready_since_us = s_last_pair_us = 0;
    esp_err_t err = wall_sensor_bus_init();
    if (err == ESP_OK) {
        if (!wall_sensor_bus_lock(WALL_SENSOR_BUS_GATE_MS)) return ESP_ERR_TIMEOUT;
        err = bsp_magnetometer_init_all();
        wall_sensor_bus_unlock();
    }
    s_bsp_ready = err == ESP_OK;
    if (err == ESP_OK) err = configure_all(&s_bus_generation);
    s_initialized = err == ESP_OK;
    s_ready_since_us = now_us();
    if (err != ESP_OK) s_retry_after_us = s_ready_since_us + WALL_SENSOR_BUS_RECOVERY_BACKOFF_MS * 1000ULL;
    return err;
}

void wall_magnetometer_deinit(void)
{
    if (s_bsp_ready && wall_sensor_bus_lock(WALL_SENSOR_BUS_GATE_MS)) {
        for (unsigned id = 0; id < WALL_MAGNETOMETER_COUNT; ++id) (void)bsp_magnetometer_deinit((bsp_magnetometer_t)id);
        wall_sensor_bus_unlock();
    }
    s_bsp_ready = s_initialized = false;
}

esp_err_t wall_magnetometer_recover(void)
{
    if (!s_bsp_ready) return ESP_ERR_INVALID_STATE;
    if (now_us() < s_retry_after_us) return ESP_ERR_NOT_FINISHED;
    s_initialized = false;
    const esp_err_t err = configure_all(&s_bus_generation);
    if (err == ESP_OK) {
        s_retry_after_us = 0;
        s_ready_since_us = now_us();
        s_initialized = true;
    } else {
        s_retry_after_us = now_us() + WALL_SENSOR_BUS_RECOVERY_BACKOFF_MS * 1000ULL;
    }
    return err;
}

static int16_t signed_axis(uint8_t lsb, uint8_t msb, unsigned shift)
{
    return (int16_t)((int16_t)(int8_t)msb * (256 >> shift) + (lsb >> shift));
}

static esp_err_t read_frame(unsigned id, wall_magnetometer_frame_t *f)
{
    transport_t *t = &s_transport[id];
    struct bmm150_dev *d = &t->device;
    t->failed = false;
    memset(f, 0, sizeof(*f));
    for (unsigned axis = 0; axis < 3; ++axis) f->ut[axis] = BMM150_OVERFLOW_OUTPUT;
    uint8_t burst[9];
    f->read_start_us = now_us();
    const int8_t res = bmm150_get_regs(BMM150_REG_DATA_X_LSB, burst, sizeof(burst), d);
    f->read_us = now_us();
    if (res != BMM150_OK || t->failed) { (void)wall_sensor_bus_recover(); return ESP_FAIL; }
    memcpy(f->raw, burst, sizeof(f->raw));
    f->adc[0] = signed_axis(f->raw[0], f->raw[1], 3);
    f->adc[1] = signed_axis(f->raw[2], f->raw[3], 3);
    f->adc[2] = signed_axis(f->raw[4], f->raw[5], 1);
    f->rhall = (uint16_t)((uint16_t)f->raw[7] * 64 + (f->raw[6] >> 2));
    f->drdy = f->raw[6] & BMM150_DRDY_STATUS_MSK;
    for (unsigned axis = 0; axis < 3; ++axis) {
        if (f->adc[axis] == (axis == 2 ? BMM150_OVERFLOW_ADCVAL_ZAXIS_HALL : BMM150_OVERFLOW_ADCVAL_XYAXES_FLIP)) {
            f->adc_overflow_mask |= (uint8_t)(1U << axis);
        }
    }
    const int32_t z_corr = (int32_t)(((int64_t)d->trim_data.dig_z1 * f->rhall * 2 + 32768) / 65536);
    uint8_t copy[8]; memcpy(copy, f->raw, sizeof(copy));
    struct bmm150_mag_data value = { 0 };
    if (!f->rhall || !trim_present(&d->trim_data) || (int32_t)d->trim_data.dig_z2 + z_corr == 0 ||
        bmm150_aux_mag_data(copy, &value, d) != BMM150_OK) {
        f->invalid_mask = 7;
    } else {
        f->ut[0] = value.x; f->ut[1] = value.y; f->ut[2] = value.z;
        for (unsigned axis = 0; axis < 3; ++axis) {
            if (f->ut[axis] == BMM150_OVERFLOW_OUTPUT && !(f->adc_overflow_mask & (1U << axis))) f->invalid_mask |= (uint8_t)(1U << axis);
        }
    }
    return f->invalid_mask ? ESP_ERR_INVALID_RESPONSE : ESP_OK;
}

static bool generation_ok(void) { if (wall_sensor_bus_generation() == s_bus_generation) return true; s_initialized = false; return false; }

#ifdef CONFIG_WALL_LINK_MAG_FORCED_VALIDATION
static esp_err_t prepare_shot(unsigned id)
{
    transport_t *t = &s_transport[id];
    t->failed = false;
    uint8_t power[2], discard[9];
    if (checked_read(BMM150_REG_POWER_CONTROL, power, sizeof(power), t) != BMM150_INTF_RET_SUCCESS) { (void)wall_sensor_bus_recover(); return ESP_FAIL; }
    if (!(power[0] & BMM150_POWER_CONTROL_BIT_MSK) || power[1] != BMM150_SET_BITS(t->forced_control, BMM150_OP_MODE, BMM150_POWERMODE_SLEEP)) {
        return ESP_ERR_INVALID_STATE;
    }
    if (checked_read(BMM150_REG_DATA_X_LSB, discard, sizeof(discard), t) != BMM150_INTF_RET_SUCCESS) { (void)wall_sensor_bus_recover(); return ESP_FAIL; }
    return ESP_OK;
}

static esp_err_t forced_round(wall_magnetometer_frame_t frames[WALL_MAGNETOMETER_COUNT], uint64_t round_start_us)
{
    for (unsigned id = 0; id < WALL_MAGNETOMETER_COUNT; ++id) {
        const esp_err_t err = prepare_shot(id);
        if (err != ESP_OK) { s_initialized = false; return err; }
    }
    if (!generation_ok()) return ESP_ERR_INVALID_STATE;
    const uint64_t start = now_us();
    uint64_t last_trig = start;
    for (unsigned id = 0; id < WALL_MAGNETOMETER_COUNT; ++id) {
        transport_t *t = &s_transport[id];
        if (checked_write(BMM150_REG_OP_MODE, &t->forced_control, 1, t) != BMM150_INTF_RET_SUCCESS) {
            (void)wall_sensor_bus_recover(); s_initialized = false; return ESP_FAIL;
        }
        last_trig = now_us();
        if (!generation_ok()) return ESP_ERR_INVALID_STATE;
    }
    if (last_trig - start > FORCED_TRIGGER_SKEW_US) return ESP_ERR_TIMEOUT;
    const uint64_t retry_deadline = start + FORCED_DRDY_RETRY_LIMIT_US, pair_deadline = round_start_us + WALL_MAGNETOMETER_PERIOD_US;
    const uint32_t ticks = (uint32_t)((uint64_t)FORCED_READ_DELAY_US * configTICK_RATE_HZ / 1000000U);
    const uint64_t w0 = now_us();
    vTaskDelay((TickType_t)(ticks ? ticks : 1));
    const uint64_t el = now_us() - w0;
    if (el < FORCED_READ_DELAY_US) esp_rom_delay_us(FORCED_READ_DELAY_US - (uint32_t)el);
    unsigned ready = 0; bool probed = false;
    const unsigned both = (1U << WALL_MAGNETOMETER_COUNT) - 1U;
    while (now_us() < pair_deadline && (!probed || now_us() < retry_deadline)) {
        for (unsigned id = 0; id < WALL_MAGNETOMETER_COUNT; ++id) {
            if ((ready & (1U << id)) || now_us() >= pair_deadline) continue;
            const esp_err_t err = read_frame(id, &frames[id]);
            probed = true;
            if (!generation_ok()) return ESP_ERR_INVALID_STATE;
            if (err == ESP_FAIL) return ESP_FAIL;
            if (now_us() > pair_deadline) return ESP_ERR_TIMEOUT;
            if (!frames[id].drdy) continue;
            if (err != ESP_OK) return err;
            ready |= 1U << id;
        }
        if (ready == both) return now_us() <= pair_deadline ? ESP_OK : ESP_ERR_TIMEOUT;
        const uint64_t now = now_us();
        if (now >= retry_deadline) break;
        const uint64_t left = retry_deadline - now;
        checked_delay(left < FORCED_RETRY_US ? (uint32_t)left : FORCED_RETRY_US, &s_transport[0]);
    }
    return ESP_ERR_TIMEOUT;
}
#endif

esp_err_t wall_magnetometer_read_pair(wall_magnetometer_pair_t *out)
{
    if (!out) return ESP_ERR_INVALID_ARG;
    if (!s_bsp_ready) return ESP_ERR_INVALID_STATE;
    const uint64_t round_start_us = now_us();
    if (!s_initialized || wall_sensor_bus_generation() != s_bus_generation) {
        const esp_err_t err = wall_magnetometer_recover();
        return err == ESP_OK ? ESP_ERR_NOT_FINISHED : err;
    }
    wall_magnetometer_frame_t frames[WALL_MAGNETOMETER_COUNT] = { 0 };
#ifdef CONFIG_WALL_LINK_MAG_FORCED_VALIDATION
    const esp_err_t err = forced_round(frames, round_start_us);
    if (err != ESP_OK) return err;
    const uint64_t now = now_us();
#else
    esp_err_t error = ESP_OK;
    bool both_ready = true;
    for (unsigned id = 0; id < WALL_MAGNETOMETER_COUNT; ++id) {
        const esp_err_t err = read_frame(id, &frames[id]);
        if (!generation_ok()) return ESP_ERR_INVALID_STATE;
        if (err != ESP_OK && error == ESP_OK) error = err;
        both_ready &= frames[id].drdy != 0;
    }
    if (error != ESP_OK) return error;
    const uint64_t now = now_us();
    if (!both_ready || now - frames[0].read_start_us > WALL_MAGNETOMETER_ROUND_LIMIT_US) {
        const uint64_t prev = s_last_pair_us > s_ready_since_us ? s_last_pair_us : s_ready_since_us;
        return now - prev > WALL_MAGNETOMETER_PAIR_MAX_AGE_US ? ESP_ERR_TIMEOUT : ESP_ERR_NOT_FINISHED;
    }
#endif
    memcpy(out->frame, frames, sizeof(out->frame));
    out->pair_us = s_last_pair_us = now;
    return ESP_OK;
}
