/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include "mosaico_module_motion_ctrl.h"
#include "servo_bus/servo_wire.h"

#include <stdlib.h>
#include <string.h>

#include "bsp/subboard.h"
#include "driver/gpio.h"
#include "driver/mcpwm_prelude.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "soc/soc_caps.h"

static const char *TAG = "mosaico_motion_ctrl";

#define MCPWM_RESOLUTION_HZ        1000000U /* 1 us tick */
#define SERVO_PWM_FREQ_HZ          50U
#define SERVO_PWM_PERIOD_US        20000U
#define SERVO_LEDC_DUTY_RES        LEDC_TIMER_14_BIT
#define SERVO_LEDC_MAX_DUTY        ((1U << 14) - 1U)

/* Canonical left-slot GPIOs from Module Motion Control V1.0 schematic (J500):
 *   Motor A: AIN1 = pin 8 (GPIO12), AIN2 = pin 6 (GPIO13)
 *   Motor B: BIN1 = pin 2 (GPIO53), BIN2 = pin 4 (GPIO48)
 *   SERVO1..4: pins 12, 11, 13, 15 -> GPIO4, GPIO15, GPIO33, GPIO34
 */
static const gpio_num_t s_left_motor_pins[MOSAICO_MOTION_CTRL_MOTOR_COUNT][2] = {
    [MOSAICO_MOTION_MOTOR_A] = {GPIO_NUM_12, GPIO_NUM_13},
    [MOSAICO_MOTION_MOTOR_B] = {GPIO_NUM_53, GPIO_NUM_48},
};
static const gpio_num_t s_left_servo_pins[MOSAICO_MOTION_CTRL_SERVO_COUNT] = {
    GPIO_NUM_4,
    GPIO_NUM_15,
    GPIO_NUM_33,
    GPIO_NUM_34,
};

typedef struct {
    gpio_num_t in_io[2];
    mcpwm_oper_handle_t oper;
    mcpwm_cmpr_handle_t cmpr[2];
    mcpwm_gen_handle_t gen[2];
} motor_bridge_t;

typedef struct {
    servo_wire_t wire;
    servo_ff_t bus;
} serial_servo_t;

// UART controllers are shared between the left and right expansion slots.
static portMUX_TYPE s_uart_lock = portMUX_INITIALIZER_UNLOCKED;
static uint32_t s_claimed_uarts;

struct mosaico_motion_ctrl_t {
    mosaico_motion_ctrl_config_t config;
    mosaico_module_mgr_slot_t slot;
    mosaico_module_lease_t lease;
    bool subboard_claimed;
    uint32_t period_ticks;
    mcpwm_timer_handle_t mcpwm_timer;
    bool mcpwm_started;
    motor_bridge_t motors[MOSAICO_MOTION_CTRL_MOTOR_COUNT];
    gpio_num_t servo_io[MOSAICO_MOTION_CTRL_SERVO_COUNT];
    bool servo_configured[MOSAICO_MOTION_CTRL_SERVO_COUNT];
    serial_servo_t *serial[MOSAICO_MOTION_CTRL_SERVO_COUNT];
    uint32_t uart_mask;
    uint32_t ledc_channel_mask;
    bool ledc_timer_configured;
    SemaphoreHandle_t lock;
};

// Resolve the legacy PWM mask once, on a private copy, before claiming any pins.
static esp_err_t resolve_servo_ports(mosaico_motion_ctrl_config_t *config, uint32_t *uart_mask)
{
    uint8_t pwm = 0;
    uint32_t uarts = 0;
    for (size_t i = 0; i < MOSAICO_MOTION_CTRL_SERVO_COUNT; ++i) {
        mosaico_motion_servo_port_config_t *port = &config->servo_ports[i];
        if (port->mode == MOSAICO_MOTION_SERVO_DEFAULT) {
            port->mode = (config->servo_enable_mask & (1U << i)) ? MOSAICO_MOTION_SERVO_PWM
                                                                : MOSAICO_MOTION_SERVO_DISABLED;
        }
        switch (port->mode) {
        case MOSAICO_MOTION_SERVO_DISABLED:
            break;
        case MOSAICO_MOTION_SERVO_PWM:
            pwm |= 1U << i;
            break;
        case MOSAICO_MOTION_SERVO_UART:
            ESP_RETURN_ON_FALSE((unsigned)port->uart < SOC_UART_HP_NUM && port->baud_rate > 0 &&
                                    port->baud_rate <= UART_BITRATE_MAX,
                                ESP_ERR_INVALID_ARG, TAG, "invalid SERVO%u UART settings", (unsigned)i + 1U);
            ESP_RETURN_ON_FALSE(!(uarts & (1U << port->uart)), ESP_ERR_INVALID_ARG, TAG,
                                "UART%d assigned to multiple headers", port->uart);
#if CONFIG_ESP_CONSOLE_UART
            ESP_RETURN_ON_FALSE(port->uart != CONFIG_ESP_CONSOLE_UART_NUM, ESP_ERR_INVALID_STATE, TAG,
                                "UART%d is the console", port->uart);
#endif
            uarts |= 1U << port->uart;
            break;
        default:
            return ESP_ERR_INVALID_ARG;
        }
    }
    config->servo_enable_mask = pwm;
    *uart_mask = uarts;
    return ESP_OK;
}

static esp_err_t configure_serial_servos(mosaico_motion_ctrl_handle_t handle, uint32_t uart_mask)
{
    if (!uart_mask) {
        return ESP_OK;
    }
    portENTER_CRITICAL(&s_uart_lock);
    const bool busy = (s_claimed_uarts & uart_mask) != 0;
    if (!busy) {
        s_claimed_uarts |= uart_mask;
        handle->uart_mask = uart_mask;
    }
    portEXIT_CRITICAL(&s_uart_lock);
    ESP_RETURN_ON_FALSE(!busy, ESP_ERR_INVALID_STATE, TAG, "servo UART already reserved");

    for (size_t i = 0; i < MOSAICO_MOTION_CTRL_SERVO_COUNT; ++i) {
        const mosaico_motion_servo_port_config_t *port = &handle->config.servo_ports[i];
        if (port->mode != MOSAICO_MOTION_SERVO_UART) {
            continue;
        }
        serial_servo_t *serial = heap_caps_calloc(1, sizeof(*serial), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        ESP_RETURN_ON_FALSE(serial, ESP_ERR_NO_MEM, TAG, "allocate servo UART failed");
        const servo_wire_config_t cfg = {
            .uart = port->uart, .pin = handle->servo_io[i], .baud = port->baud_rate,
        };
        esp_err_t err = servo_wire_init(&serial->wire, &cfg);
        if (err != ESP_OK) {
            heap_caps_free(serial);
            return err;
        }
        // From here release_resources also owns partially initialized ports.
        handle->serial[i] = serial;
        int idle, pull;
        ESP_RETURN_ON_ERROR(servo_wire_sample(&serial->wire, &idle, &pull), TAG, "sample UART line failed");
        ESP_RETURN_ON_FALSE(pull, ESP_ERR_INVALID_STATE, TAG, "SERVO%u held low", (unsigned)i + 1U);
        ESP_RETURN_ON_ERROR(servo_wire_open(&serial->wire, port->drive_tx), TAG, "open servo UART failed");
        serial->bus.exchange = servo_wire_exchange;
        serial->bus.context = &serial->wire;
        serial->bus.echo = true;
    }
    return ESP_OK;
}

static esp_err_t release_serial_servos(mosaico_motion_ctrl_handle_t handle)
{
    if (!handle->uart_mask) {
        return ESP_OK;
    }
    esp_err_t result = ESP_OK;
    for (size_t i = 0; i < MOSAICO_MOTION_CTRL_SERVO_COUNT; ++i) {
        serial_servo_t *serial = handle->serial[i];
        if (!serial) {
            continue;
        }
        esp_err_t err = servo_wire_close(&serial->wire);
        if (err != ESP_OK) {
            result = err;
            continue;
        }
        heap_caps_free(serial);
        handle->serial[i] = NULL;
    }
    if (result == ESP_OK) {
        portENTER_CRITICAL(&s_uart_lock);
        s_claimed_uarts &= ~handle->uart_mask;
        handle->uart_mask = 0;
        portEXIT_CRITICAL(&s_uart_lock);
    }
    return result;
}

static esp_err_t set_bridge_ticks_locked(mosaico_motion_ctrl_handle_t handle,
                                         mosaico_motion_motor_t motor,
                                         uint32_t ticks_in1,
                                         uint32_t ticks_in2)
{
    motor_bridge_t *m = &handle->motors[motor];
    ESP_RETURN_ON_ERROR(mcpwm_comparator_set_compare_value(m->cmpr[0], ticks_in1),
                        TAG, "set IN1 compare failed");
    return mcpwm_comparator_set_compare_value(m->cmpr[1], ticks_in2);
}

static esp_err_t configure_motors(mosaico_motion_ctrl_handle_t handle)
{
    handle->period_ticks = MCPWM_RESOLUTION_HZ / handle->config.motor_pwm_freq_hz;
    ESP_RETURN_ON_FALSE(handle->period_ticks >= 20, ESP_ERR_INVALID_ARG,
                        TAG, "motor_pwm_freq_hz too high");

    const mcpwm_timer_config_t timer_cfg = {
        .group_id = handle->config.mcpwm_group_id,
        .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz = MCPWM_RESOLUTION_HZ,
        .period_ticks = handle->period_ticks,
        .count_mode = MCPWM_TIMER_COUNT_MODE_UP,
    };
    ESP_RETURN_ON_ERROR(mcpwm_new_timer(&timer_cfg, &handle->mcpwm_timer),
                        TAG, "create MCPWM timer failed");

    const mcpwm_operator_config_t oper_cfg = {
        .group_id = handle->config.mcpwm_group_id,
    };
    const mcpwm_comparator_config_t cmpr_cfg = {
        .flags.update_cmp_on_tez = true,
    };

    for (size_t i = 0; i < MOSAICO_MOTION_CTRL_MOTOR_COUNT; ++i) {
        motor_bridge_t *m = &handle->motors[i];
        ESP_RETURN_ON_ERROR(mcpwm_new_operator(&oper_cfg, &m->oper), TAG, "create MCPWM oper failed");
        ESP_RETURN_ON_ERROR(mcpwm_operator_connect_timer(m->oper, handle->mcpwm_timer),
                            TAG, "connect MCPWM timer failed");

        for (size_t leg = 0; leg < 2U; ++leg) {
            (void)gpio_reset_pin(m->in_io[leg]);
            (void)gpio_pullup_dis(m->in_io[leg]);
            (void)gpio_pulldown_en(m->in_io[leg]);
            (void)gpio_set_drive_capability(m->in_io[leg], GPIO_DRIVE_CAP_3);
            ESP_RETURN_ON_ERROR(mcpwm_new_comparator(m->oper, &cmpr_cfg, &m->cmpr[leg]),
                                TAG, "create MCPWM comparator failed");
            ESP_RETURN_ON_ERROR(mcpwm_comparator_set_compare_value(m->cmpr[leg], 0),
                                TAG, "zero MCPWM comparator failed");

            const mcpwm_generator_config_t gen_cfg = {
                .gen_gpio_num = m->in_io[leg],
            };
            ESP_RETURN_ON_ERROR(mcpwm_new_generator(m->oper, &gen_cfg, &m->gen[leg]),
                                TAG, "create MCPWM generator on GPIO%d failed", m->in_io[leg]);
            ESP_RETURN_ON_ERROR(
                mcpwm_generator_set_action_on_timer_event(
                    m->gen[leg],
                    MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP,
                                                 MCPWM_TIMER_EVENT_EMPTY,
                                                 MCPWM_GEN_ACTION_HIGH)),
                TAG, "set generator timer action failed");
            ESP_RETURN_ON_ERROR(
                mcpwm_generator_set_action_on_compare_event(
                    m->gen[leg],
                    MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP,
                                                   m->cmpr[leg],
                                                   MCPWM_GEN_ACTION_LOW)),
                TAG, "set generator compare action failed");
        }
    }

    ESP_RETURN_ON_ERROR(mcpwm_timer_enable(handle->mcpwm_timer), TAG, "enable MCPWM timer failed");
    esp_err_t start_err = mcpwm_timer_start_stop(handle->mcpwm_timer, MCPWM_TIMER_START_NO_STOP);
    if (start_err != ESP_OK) {
        (void)mcpwm_timer_disable(handle->mcpwm_timer);
        return start_err;
    }
    handle->mcpwm_started = true;
    return ESP_OK;
}

static esp_err_t configure_servos(mosaico_motion_ctrl_handle_t handle)
{
    const uint8_t mask = handle->config.servo_enable_mask & MOSAICO_MOTION_CTRL_SERVO_ALL;
    if (mask == 0) {
        return ESP_OK;
    }

    const uint32_t channel_mask = (uint32_t)mask << (unsigned)handle->config.servo_ledc_channel_base;
    ESP_RETURN_ON_ERROR(bsp_subboard_claim_ledc(handle->config.servo_ledc_timer, channel_mask),
                        TAG, "reserve servo LEDC resources failed");
    handle->ledc_channel_mask = channel_mask;

    const ledc_timer_config_t timer_cfg = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = SERVO_LEDC_DUTY_RES,
        .timer_num = handle->config.servo_ledc_timer,
        .freq_hz = SERVO_PWM_FREQ_HZ,
        .clk_cfg = LEDC_USE_XTAL_CLK,
    };
    ESP_RETURN_ON_ERROR(ledc_timer_config(&timer_cfg), TAG, "configure 50 Hz servo LEDC timer failed");
    handle->ledc_timer_configured = true;

    for (size_t i = 0; i < MOSAICO_MOTION_CTRL_SERVO_COUNT; ++i) {
        if ((mask & (1U << i)) == 0) {
            continue;
        }
        (void)gpio_reset_pin(handle->servo_io[i]);
        (void)gpio_pullup_dis(handle->servo_io[i]);
        (void)gpio_pulldown_en(handle->servo_io[i]);
        (void)gpio_set_drive_capability(handle->servo_io[i], GPIO_DRIVE_CAP_3);
        const ledc_channel_config_t ch_cfg = {
            .gpio_num = handle->servo_io[i],
            .speed_mode = LEDC_LOW_SPEED_MODE,
            .channel = (ledc_channel_t)((int)handle->config.servo_ledc_channel_base + (int)i),
            .intr_type = LEDC_INTR_DISABLE,
            .timer_sel = handle->config.servo_ledc_timer,
            .duty = 0,
            .hpoint = 0,
        };
        ESP_RETURN_ON_ERROR(ledc_channel_config(&ch_cfg),
                            TAG, "configure SERVO%u on GPIO%d failed",
                            (unsigned)(i + 1U), handle->servo_io[i]);
        handle->servo_configured[i] = true;
    }
    return ESP_OK;
}

static esp_err_t release_resources(mosaico_motion_ctrl_handle_t handle)
{
    if (!handle) {
        return ESP_OK;
    }

    if (handle->mcpwm_started && handle->mcpwm_timer) {
        for (size_t i = 0; i < MOSAICO_MOTION_CTRL_MOTOR_COUNT; ++i) {
            (void)set_bridge_ticks_locked(handle, (mosaico_motion_motor_t)i, 0, 0);
        }
        (void)mcpwm_timer_start_stop(handle->mcpwm_timer, MCPWM_TIMER_STOP_EMPTY);
        (void)mcpwm_timer_disable(handle->mcpwm_timer);
        handle->mcpwm_started = false;
    }

    for (size_t i = 0; i < MOSAICO_MOTION_CTRL_MOTOR_COUNT; ++i) {
        motor_bridge_t *m = &handle->motors[i];
        for (size_t leg = 0; leg < 2U; ++leg) {
            if (m->gen[leg]) {
                (void)mcpwm_del_generator(m->gen[leg]);
                m->gen[leg] = NULL;
                (void)bsp_subboard_release_output(m->in_io[leg]);
            }
            if (m->cmpr[leg]) {
                (void)mcpwm_del_comparator(m->cmpr[leg]);
                m->cmpr[leg] = NULL;
            }
        }
        if (m->oper) {
            (void)mcpwm_del_operator(m->oper);
            m->oper = NULL;
        }
    }
    if (handle->mcpwm_timer) {
        (void)mcpwm_del_timer(handle->mcpwm_timer);
        handle->mcpwm_timer = NULL;
    }

    for (size_t i = 0; i < MOSAICO_MOTION_CTRL_SERVO_COUNT; ++i) {
        if (handle->servo_configured[i]) {
            const ledc_channel_t ch =
                (ledc_channel_t)((int)handle->config.servo_ledc_channel_base + (int)i);
            (void)ledc_stop(LEDC_LOW_SPEED_MODE, ch, 0);
            const ledc_channel_config_t release = {
                .speed_mode = LEDC_LOW_SPEED_MODE, .channel = ch, .deconfigure = true,
            };
            (void)ledc_channel_config(&release);
            (void)bsp_subboard_release_output(handle->servo_io[i]);
            handle->servo_configured[i] = false;
        }
    }

    if (handle->ledc_timer_configured) {
        const ledc_timer_config_t release = {
            .speed_mode = LEDC_LOW_SPEED_MODE, .timer_num = handle->config.servo_ledc_timer, .deconfigure = true,
        };
        (void)ledc_timer_pause(release.speed_mode, release.timer_num);
        (void)ledc_timer_config(&release);
        handle->ledc_timer_configured = false;
    }
    if (handle->ledc_channel_mask != 0) {
        bsp_subboard_release_ledc(handle->config.servo_ledc_timer, handle->ledc_channel_mask);
        handle->ledc_channel_mask = 0;
    }

    ESP_RETURN_ON_ERROR(release_serial_servos(handle), TAG, "detach servo UART failed");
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
    return mosaico_motion_ctrl_close(ctx);
}

esp_err_t mosaico_motion_ctrl_open(const mosaico_motion_ctrl_config_t *config,
                                   mosaico_motion_ctrl_handle_t *out_handle)
{
    ESP_RETURN_ON_FALSE(out_handle, ESP_ERR_INVALID_ARG, TAG, "output handle is null");
    *out_handle = NULL;

    mosaico_motion_ctrl_config_t active =
        config ? *config : (mosaico_motion_ctrl_config_t)MOSAICO_MOTION_CTRL_DEFAULT_CONFIG();
    uint32_t uart_mask = 0;
    ESP_RETURN_ON_ERROR(resolve_servo_ports(&active, &uart_mask), TAG, "invalid servo port configuration");
    ESP_RETURN_ON_FALSE(
        (active.slot == MOSAICO_MODULE_MGR_SLOT_AUTO ||
         (active.slot >= MOSAICO_MODULE_MGR_SLOT_LEFT && active.slot < MOSAICO_MODULE_MGR_SLOT_COUNT)) &&
            active.discovery_timeout_ms > 0 &&
            active.motor_pwm_freq_hz >= 100 && active.motor_pwm_freq_hz <= 50000 &&
            active.servo_min_pulse_us >= 200 &&
            active.servo_max_pulse_us > active.servo_min_pulse_us &&
            active.servo_max_pulse_us <= 3000 &&
            active.servo_max_angle_deg > 0.0f &&
            ((active.servo_enable_mask & MOSAICO_MOTION_CTRL_SERVO_ALL) == 0 ||
             (unsigned)active.servo_ledc_channel_base <= LEDC_CHANNEL_MAX - MOSAICO_MOTION_CTRL_SERVO_COUNT) &&
            (!active.allow_invalid_descriptor || active.slot != MOSAICO_MODULE_MGR_SLOT_AUTO),
        ESP_ERR_INVALID_ARG, TAG, "invalid motion control configuration");

    ESP_RETURN_ON_ERROR(mosaico_module_mgr_init(NULL), TAG, "initialize module manager failed");

    mosaico_motion_ctrl_handle_t handle =
        heap_caps_calloc(1, sizeof(*handle), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_NO_MEM, TAG, "allocate motion control handle failed");
    handle->config = active;
    handle->lock = xSemaphoreCreateMutex();
    if (!handle->lock) {
        heap_caps_free(handle);
        return ESP_ERR_NO_MEM;
    }

    const mosaico_module_mgr_claim_config_t claim_cfg = {
        .expected_type = MOSAICO_BOARD_TYPE_MOTION_CTRL,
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

    const bsp_subboard_slot_t bsp_slot = (bsp_subboard_slot_t)handle->slot;
    for (size_t i = 0; i < MOSAICO_MOTION_CTRL_MOTOR_COUNT; ++i) {
        handle->motors[i].in_io[0] = bsp_subboard_map_gpio(bsp_slot, s_left_motor_pins[i][0]);
        handle->motors[i].in_io[1] = bsp_subboard_map_gpio(bsp_slot, s_left_motor_pins[i][1]);
    }
    for (size_t i = 0; i < MOSAICO_MOTION_CTRL_SERVO_COUNT; ++i) {
        handle->servo_io[i] = bsp_subboard_map_gpio(bsp_slot, s_left_servo_pins[i]);
    }

    ret = configure_serial_servos(handle, uart_mask);
    if (ret != ESP_OK) {
        goto fail;
    }
    ret = configure_motors(handle);
    if (ret != ESP_OK) {
        goto fail;
    }
    ret = configure_servos(handle);
    if (ret != ESP_OK) {
        goto fail;
    }

    ESP_LOGI(TAG, "Motion Control ready: slot=%s MA=[%d,%d] MB=[%d,%d] PWM mask=0x%X UARTs=0x%X",
             mosaico_module_mgr_slot_to_name(handle->slot),
             handle->motors[0].in_io[0], handle->motors[0].in_io[1],
             handle->motors[1].in_io[0], handle->motors[1].in_io[1],
             (unsigned)active.servo_enable_mask, (unsigned)uart_mask);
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

esp_err_t mosaico_motion_ctrl_motor_set_speed(mosaico_motion_ctrl_handle_t handle,
                                              mosaico_motion_motor_t motor,
                                              int16_t speed_permille)
{
    ESP_RETURN_ON_FALSE(handle && motor >= MOSAICO_MOTION_MOTOR_A &&
                            motor < MOSAICO_MOTION_CTRL_MOTOR_COUNT &&
                            speed_permille >= -1000 && speed_permille <= 1000,
                        ESP_ERR_INVALID_ARG, TAG, "invalid motor or speed");

    xSemaphoreTake(handle->lock, portMAX_DELAY);
    const uint32_t mag = (uint32_t)(speed_permille < 0 ? -speed_permille : speed_permille);
    const uint32_t duty_ticks = (handle->period_ticks * mag + 500U) / 1000U;
    uint32_t t1 = 0;
    uint32_t t2 = 0;
    if (speed_permille > 0) {
        t1 = duty_ticks;
    } else if (speed_permille < 0) {
        t2 = duty_ticks;
    }
    esp_err_t ret = set_bridge_ticks_locked(handle, motor, t1, t2);
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_motion_ctrl_motor_brake(mosaico_motion_ctrl_handle_t handle,
                                          mosaico_motion_motor_t motor,
                                          bool active_brake)
{
    ESP_RETURN_ON_FALSE(handle && motor >= MOSAICO_MOTION_MOTOR_A &&
                            motor < MOSAICO_MOTION_CTRL_MOTOR_COUNT,
                        ESP_ERR_INVALID_ARG, TAG, "invalid motor");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    const uint32_t ticks = active_brake ? handle->period_ticks : 0U;
    esp_err_t ret = set_bridge_ticks_locked(handle, motor, ticks, ticks);
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_motion_ctrl_motor_stop_all(mosaico_motion_ctrl_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    esp_err_t r1 = set_bridge_ticks_locked(handle, MOSAICO_MOTION_MOTOR_A, 0, 0);
    esp_err_t r2 = set_bridge_ticks_locked(handle, MOSAICO_MOTION_MOTOR_B, 0, 0);
    xSemaphoreGive(handle->lock);
    return r1 != ESP_OK ? r1 : r2;
}

esp_err_t mosaico_motion_ctrl_servo_set_pulse_us(mosaico_motion_ctrl_handle_t handle,
                                                 uint8_t servo_index,
                                                 uint16_t pulse_us)
{
    ESP_RETURN_ON_FALSE(handle && servo_index < MOSAICO_MOTION_CTRL_SERVO_COUNT,
                        ESP_ERR_INVALID_ARG, TAG, "invalid servo index");
    ESP_RETURN_ON_FALSE(pulse_us == 0 ||
                            (pulse_us >= handle->config.servo_min_pulse_us &&
                             pulse_us <= handle->config.servo_max_pulse_us),
                        ESP_ERR_INVALID_ARG, TAG, "pulse_us out of configured range");

    xSemaphoreTake(handle->lock, portMAX_DELAY);
    if (!handle->servo_configured[servo_index]) {
        xSemaphoreGive(handle->lock);
        return ESP_ERR_INVALID_STATE;
    }
    const uint32_t duty =
        pulse_us == 0 ? 0U
                      : ((uint32_t)pulse_us * SERVO_LEDC_MAX_DUTY + SERVO_PWM_PERIOD_US / 2U) /
                            SERVO_PWM_PERIOD_US;
    const ledc_channel_t ch =
        (ledc_channel_t)((int)handle->config.servo_ledc_channel_base + (int)servo_index);
    esp_err_t ret = ledc_set_duty(LEDC_LOW_SPEED_MODE, ch, duty);
    if (ret == ESP_OK) {
        ret = ledc_update_duty(LEDC_LOW_SPEED_MODE, ch);
    }
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_motion_ctrl_servo_set_angle(mosaico_motion_ctrl_handle_t handle,
                                              uint8_t servo_index,
                                              float angle_deg)
{
    ESP_RETURN_ON_FALSE(handle && angle_deg >= 0.0f &&
                            angle_deg <= handle->config.servo_max_angle_deg,
                        ESP_ERR_INVALID_ARG, TAG, "angle out of range");
    const float ratio = angle_deg / handle->config.servo_max_angle_deg;
    const float span = (float)(handle->config.servo_max_pulse_us - handle->config.servo_min_pulse_us);
    const uint16_t pulse_us = (uint16_t)((float)handle->config.servo_min_pulse_us + ratio * span + 0.5f);
    return mosaico_motion_ctrl_servo_set_pulse_us(handle, servo_index, pulse_us);
}

esp_err_t mosaico_motion_ctrl_get_servo_mode(mosaico_motion_ctrl_handle_t handle,
                                            uint8_t servo_index, mosaico_motion_servo_mode_t *out_mode)
{
    ESP_RETURN_ON_FALSE(handle && servo_index < MOSAICO_MOTION_CTRL_SERVO_COUNT && out_mode,
                        ESP_ERR_INVALID_ARG, TAG, "invalid servo mode query");
    *out_mode = handle->config.servo_ports[servo_index].mode;
    return ESP_OK;
}

esp_err_t mosaico_motion_ctrl_get_servo_bus(mosaico_motion_ctrl_handle_t handle,
                                           uint8_t servo_index, servo_ff_t **out_bus)
{
    ESP_RETURN_ON_FALSE(handle && servo_index < MOSAICO_MOTION_CTRL_SERVO_COUNT && out_bus,
                        ESP_ERR_INVALID_ARG, TAG, "invalid servo bus query");
    serial_servo_t *serial = handle->serial[servo_index];
    ESP_RETURN_ON_FALSE(serial && serial->wire.ready, ESP_ERR_INVALID_STATE, TAG, "no UART on header");
    *out_bus = &serial->bus;
    return ESP_OK;
}

esp_err_t mosaico_motion_ctrl_get_servo_gpio(mosaico_motion_ctrl_handle_t handle,
                                            uint8_t servo_index, gpio_num_t *out_gpio)
{
    ESP_RETURN_ON_FALSE(handle && out_gpio && servo_index < MOSAICO_MOTION_CTRL_SERVO_COUNT,
                        ESP_ERR_INVALID_ARG, TAG, "invalid servo GPIO query");
    ESP_RETURN_ON_FALSE(handle->config.servo_ports[servo_index].mode == MOSAICO_MOTION_SERVO_DISABLED,
                        ESP_ERR_INVALID_STATE, TAG, "servo header reserved for PWM or UART");
    *out_gpio = handle->servo_io[servo_index];
    return ESP_OK;
}

esp_err_t mosaico_motion_ctrl_get_slot(mosaico_motion_ctrl_handle_t handle,
                                       mosaico_module_mgr_slot_t *out_slot)
{
    ESP_RETURN_ON_FALSE(handle && out_slot, ESP_ERR_INVALID_ARG, TAG, "invalid slot query");
    *out_slot = handle->slot;
    return ESP_OK;
}

esp_err_t mosaico_motion_ctrl_close(mosaico_motion_ctrl_handle_t handle)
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
    ESP_LOGI(TAG, "Motion Control closed: slot=%s", mosaico_module_mgr_slot_to_name(slot));
    return ESP_OK;
}
