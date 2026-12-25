/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include "bsp/display.h"
#include "dial_ui.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mosaico_module_motion_ctrl.h"
#include "servo_wire.h"
#include "session.h"

static const char *TAG = "servo_bus_dial";
static TaskHandle_t s_worker;
static servo_control_t s_control = { .phase = SERVO_IDLE, .position = INT_MIN };

enum { SERVO_INDEX = 0, MOTOR_ID = 1, BAUD_RATE = 1000000 };

typedef struct {
    servo_ff_t bus;
    motor_state_t state;
} session_t;

static void wait_ms(int delay)
{
    vTaskDelay(pdMS_TO_TICKS(delay) + 1);
}

static uint32_t clock_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

static bool transfer(void *ctx, bool write, int addr, int value)
{
    session_t *s = ctx;
    // Only reads may retry. The controller verifies critical writes by reading back.
    for (int attempt = 0; attempt < (write ? 1 : 2); ++attempt) {
        servo_ff_result_t result = write ? hd1910_write(&s->bus, &s->state.motor, addr, value)
                                         : hd1910_read(&s->bus, &s->state.motor, addr, value);
        if (result == SERVO_FF_OK || result == SERVO_FF_SENT) {
            return true;
        }
        ESP_LOGW(TAG, "Register %d, result %d, status %u", addr, result, s->bus.status);
        if (write || (result != SERVO_FF_REPLY && result != SERVO_FF_ECHO)) {
            break;
        }
        wait_ms(10);
    }
    return false;
}

static const char *run_session(servo_wire_t *wire)
{
    int idle, pull;
    if (servo_wire_sample(wire, &idle, &pull) != ESP_OK || !pull) {
        return "LINE LOW";
    }
    if (servo_wire_open(wire, true) != ESP_OK) {
        return "UART ERROR";
    }
    session_t session = {
        .bus = { .exchange = servo_wire_exchange, .context = wire, .echo = true },
        .state = { .motor.id = MOTOR_ID, .min_voltage = 255, .final_torque = -1 },
    };
    motor_link_t link = {
        .context = &session, .transfer = transfer, .pause_ms = wait_ms, .state = &session.state
    };
    const angle_io_t io = { .ms = clock_ms };
    const char *result = preflight(&link);
    if (strcmp(result, "READY") == 0) {
        result = dial_session(&link, &s_control, &io);
    }
    return result;
}

static const char *activate(void)
{
    mosaico_motion_ctrl_config_t cfg = MOSAICO_MOTION_CTRL_DEFAULT_CONFIG();
    cfg.slot = MOSAICO_MODULE_MGR_SLOT_RIGHT;
    cfg.servo_enable_mask = 0; // Leave all servo headers free of LEDC.
    mosaico_motion_ctrl_handle_t board = NULL;
    esp_err_t err = mosaico_motion_ctrl_open(&cfg, &board);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Motion Control (right) unavailable: %s", esp_err_to_name(err));
        return "CHECK RIGHT SLOT";
    }

    servo_wire_t wire = { 0 };
    servo_wire_config_t port = { .uart = UART_NUM_1, .baud = BAUD_RATE };
    const char *result = "PORT ERROR";
    if (mosaico_motion_ctrl_get_servo_gpio(board, SERVO_INDEX, &port.pin) == ESP_OK &&
        servo_wire_init(&wire, &port) == ESP_OK) {
        ESP_LOGI(TAG, "SERVO01 on GPIO%d, UART1, ID %d", port.pin, MOTOR_ID);
        result = atomic_load(&s_control.stop) ? "STOPPED" : run_session(&wire);
        // Keep the slot claimed while anything can still drive the line.
        while (servo_wire_close(&wire) != ESP_OK) {
            ESP_LOGE(TAG, "Retrying UART detach");
            wait_ms(250);
        }
    }
    while (mosaico_motion_ctrl_close(board) != ESP_OK) {
        ESP_LOGE(TAG, "Retrying slot release");
        wait_ms(250);
    }
    return result;
}

static void wake_worker(void)
{
    xTaskNotifyGive(s_worker);
}

void app_main(void)
{
    ESP_ERROR_CHECK(mosaico_module_mgr_init(NULL));
    if (!bsp_display_start()) {
        ESP_LOGE(TAG, "Display initialization failed");
        return;
    }
    ESP_ERROR_CHECK(bsp_display_brightness_set(80));
    s_worker = xTaskGetCurrentTaskHandle();
    ESP_ERROR_CHECK(bsp_display_lock(-1) ? ESP_OK : ESP_ERR_TIMEOUT);
    dial_ui_create(&s_control, wake_worker);
    bsp_display_unlock();

    // The main task is the only UART owner. No lock is held across UI callbacks.
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (atomic_load(&s_control.phase) == SERVO_CHECK) {
            s_control.result = activate();
            ESP_LOGI(TAG, "Session ended: %s", s_control.result);
            atomic_store(&s_control.phase, SERVO_DONE);
        }
    }
}
