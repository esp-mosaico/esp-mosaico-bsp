/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once
#include "driver/gpio.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "esp_err.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uart_port_t uart;
    gpio_num_t pin;
    int baud;
} servo_wire_config_t;

// Zero-initialize before first init. Keep a single owner for a complete
// sample/open/exchange/close sequence. Do not copy an initialized instance.
typedef struct {
    servo_wire_config_t config;
    portMUX_TYPE gate;
    bool installed, ready, driven;
    esp_err_t error;
} servo_wire_t;

// S31 high-performance UART, 8N1, RX always connected to TX. No boot TX.
// Calling close releases the GPIO to input even after an open failure.
esp_err_t servo_wire_init(servo_wire_t *wire, const servo_wire_config_t *config);
esp_err_t servo_wire_sample(servo_wire_t *wire, int *idle, int *pull);
esp_err_t servo_wire_open(servo_wire_t *wire, bool driven);
esp_err_t servo_wire_close(servo_wire_t *wire);
// Matches servo_exchange_fn. Also usable directly with other packet formats.
int servo_wire_exchange(void *context, const uint8_t *tx, size_t tx_len, uint8_t *rx, size_t rx_capacity,
                        unsigned timeout_ms);
#ifdef __cplusplus
}
#endif
