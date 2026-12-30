/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include "servo_wire.h"
#include "esp_check.h"
#include "esp_cpu.h"
#include "esp_rom_sys.h"
#include "hal/gpio_ll.h"
#include "hal/uart_ll.h"
#include "freertos/task.h"
#include <limits.h>

#define TAG "servo_wire"
enum { TX_GUARD_US = 80, MIN_TX_US = 200, MAX_TX_US = 1000 };

static bool configured(const servo_wire_t *wire)
{
    return wire && wire->config.baud > 0;
}

static esp_err_t listen_only(gpio_num_t pin)
{
    const gpio_config_t cfg = { .pin_bit_mask = 1ULL << pin,
                                .mode = GPIO_MODE_INPUT,
                                .intr_type = GPIO_INTR_DISABLE };
    return gpio_config(&cfg);
}

esp_err_t servo_wire_init(servo_wire_t *wire, const servo_wire_config_t *config)
{
    if (!wire || !config || (unsigned)config->uart >= SOC_UART_HP_NUM ||
        !GPIO_IS_VALID_OUTPUT_GPIO(config->pin) || config->baud <= 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (wire->installed || uart_is_driver_installed(config->uart)) {
        return ESP_ERR_INVALID_STATE;
    }
    ESP_RETURN_ON_ERROR(listen_only(config->pin), TAG, "standby");
    wire->config = *config;
    wire->gate = (portMUX_TYPE)portMUX_INITIALIZER_UNLOCKED;
    return ESP_OK;
}

esp_err_t servo_wire_sample(servo_wire_t *wire, int *idle, int *pull)
{
    if (!configured(wire) || !idle || !pull) {
        return ESP_ERR_INVALID_ARG;
    }
    if (wire->installed) {
        return ESP_ERR_INVALID_STATE;
    }
    const gpio_num_t pin = wire->config.pin;
    ESP_RETURN_ON_ERROR(listen_only(pin), TAG, "input");
    esp_rom_delay_us(200);
    *idle = gpio_get_level(pin);
    ESP_RETURN_ON_ERROR(gpio_set_pull_mode(pin, GPIO_PULLUP_ONLY), TAG, "pull");
    esp_rom_delay_us(200);
    *pull = gpio_get_level(pin);
    return ESP_OK;
}

esp_err_t servo_wire_close(servo_wire_t *wire)
{
    if (!configured(wire)) {
        return ESP_ERR_INVALID_ARG;
    }
    wire->ready = false;
    esp_err_t err = ESP_OK;
    if (wire->installed) {
        err = uart_driver_delete(wire->config.uart);
        if (err == ESP_OK) {
            wire->installed = false;
        }
    }
    const esp_err_t release = listen_only(wire->config.pin);
    return release == ESP_OK ? err : release;
}

esp_err_t servo_wire_open(servo_wire_t *wire, bool driven)
{
    if (!configured(wire)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (wire->installed) {
        return ESP_ERR_INVALID_STATE;
    }
    const uart_port_t uart = wire->config.uart;
    const gpio_num_t pin = wire->config.pin;
    const uart_config_t cfg = { .baud_rate = wire->config.baud,
                                .data_bits = UART_DATA_8_BITS,
                                .parity = UART_PARITY_DISABLE,
                                .stop_bits = UART_STOP_BITS_1,
                                .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
                                .source_clk = UART_SCLK_DEFAULT };
    esp_err_t ret;
    ESP_RETURN_ON_ERROR(uart_driver_install(uart, 512, 0, 0, NULL, 0), TAG, "install");
    wire->installed = true;
    ESP_GOTO_ON_ERROR(uart_param_config(uart, &cfg), fail, TAG, "format");
    ESP_GOTO_ON_ERROR(gpio_od_enable(pin), fail, TAG, "open drain");
    ESP_GOTO_ON_ERROR(uart_set_pin(uart, pin, pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE), fail, TAG, "route");
    ESP_GOTO_ON_ERROR(gpio_od_enable(pin), fail, TAG, "release");
    ESP_GOTO_ON_ERROR(gpio_input_enable(pin), fail, TAG, "rx");
    ESP_GOTO_ON_ERROR(gpio_set_pull_mode(pin, GPIO_PULLUP_ONLY), fail, TAG, "pullup");
    ESP_GOTO_ON_ERROR(uart_set_rx_timeout(uart, 3), fail, TAG, "rx timeout");
    esp_rom_delay_us(200);
    wire->driven = driven;
    wire->ready = true;
    return ESP_OK;
fail:
    wire->error = servo_wire_close(wire);
    return wire->error == ESP_OK ? ret : wire->error;
}

// Keep direction reversal adjacent to the final stop bit. RX stays connected.
// S31 fixed CPU clock. No waits for incoming data inside the critical section.
static bool IRAM_ATTR send_once(servo_wire_t *wire, const uint8_t *tx, size_t size, uint32_t max_cycles)
{
    uart_dev_t *hw = UART_LL_GET_HW(wire->config.uart);
    const gpio_num_t pin = wire->config.pin;
    bool ok = false;
    portENTER_CRITICAL(&wire->gate);
    if (gpio_ll_get_level(&GPIO, pin) && uart_ll_is_tx_idle(hw)) {
        const uint32_t start = esp_cpu_get_cycle_count();
        if (wire->driven) {
            gpio_ll_od_disable(&GPIO, pin);
        }
        uart_ll_write_txfifo(hw, tx, size);
        do {
            if (uart_ll_is_tx_idle(hw)) {
                ok = true;
                break;
            }
        } while ((uint32_t)(esp_cpu_get_cycle_count() - start) < max_cycles);
        gpio_ll_od_enable(&GPIO, pin);
    }
    portEXIT_CRITICAL(&wire->gate);
    return ok;
}

int servo_wire_exchange(void *context, const uint8_t *tx, size_t tx_len, uint8_t *rx, size_t rx_capacity,
                        unsigned timeout_ms)
{
    servo_wire_t *wire = context;
    if (!wire) {
        return -1;
    }
    wire->error = ESP_ERR_INVALID_ARG;
    if (!tx || !tx_len || tx_len > UART_LL_FIFO_DEF_LEN || (!rx && rx_capacity) || rx_capacity > INT_MAX ||
        timeout_ms > 60000) {
        return -1;
    }
    if (!wire->ready) {
        wire->error = ESP_ERR_INVALID_STATE;
        return -1;
    }
    const uint32_t baud = wire->config.baud;
    uint64_t us = (tx_len * 10000000ULL + baud - 1) / baud;
    // Bound the critical section before driving the line.
    if (us > MAX_TX_US - TX_GUARD_US) {
        wire->error = ESP_ERR_INVALID_SIZE;
        return -1;
    }
    us += TX_GUARD_US;
    if (us < MIN_TX_US) {
        us = MIN_TX_US;
    }
    wire->error = uart_flush_input(wire->config.uart);
    if (wire->error != ESP_OK) {
        return -1;
    }
    if (!send_once(wire, tx, tx_len, (uint32_t)us * CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ)) {
        wire->error = ESP_ERR_TIMEOUT;
        return -1;
    }
    if (!rx_capacity) {
        return 0;
    }
    int got = uart_read_bytes(wire->config.uart, rx, rx_capacity, pdMS_TO_TICKS(timeout_ms) + 1);
    if (got < 0) {
        wire->error = ESP_FAIL;
    }
    return got;
}
