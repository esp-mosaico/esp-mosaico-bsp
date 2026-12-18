/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "mosaico_network.h"
#include "wall_common.h"
#include "wall_layout.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct wall_link *wall_link_handle_t;

#define MOSAICO_WALL_NETWORK_ID 0x4D57414CU /* 'MWAL' */
#define MOSAICO_WALL_CHANNEL 11
#define WALL_LINK_PAYLOAD_SIZE MOSAICO_NETWORK_APP_PAYLOAD_SIZE
#define WALL_LINK_CORE_ANY 0xFFU

typedef enum {
    WALL_LINK_EVT_TOPOLOGY = 0,
    WALL_LINK_EVT_ATTACHED,
    WALL_LINK_EVT_DETACHED,
    WALL_LINK_EVT_MESSAGE,
    WALL_LINK_EVT_CONTACTS,
    WALL_LINK_EVT_CALIBRATION,
    WALL_LINK_EVT_MOTION,
    WALL_LINK_EVT_TILT,
    WALL_LINK_EVT_AIR,
    WALL_LINK_EVT_DELIVERY,
} wall_link_evt_type_t;

typedef struct {
    uint8_t type;       /* wall_link_evt_type_t */
    uint8_t edge;       /* ATTACHED/DETACHED: local edge */
    uint8_t len;        /* MESSAGE, AIR: payload length */
    uint8_t value;      /* CONTACTS: edge mask; CALIBRATION: wall_cal_state_t; MOTION: score; TILT: up edge */
    uint8_t aux;        /* ATTACHED/DETACHED: peer edge (1..4); TILT: 0.01 g; MOTION: impulse edge */
    uint64_t peer;      /* ATTACHED/DETACHED: peer id; MESSAGE, AIR, DELIVERY: peer id */
    int64_t rx_us;      /* MESSAGE, AIR: esp_timer arrival timestamp */
    uint32_t message_id;/* DELIVERY: message ID; ATTACHED/DETACHED: session ID */
    int error;          /* DELIVERY: esp_err_t */
    int8_t rssi;        /* AIR: peer RSSI */
    uint8_t data[WALL_LINK_PAYLOAD_SIZE];
} wall_link_evt_t;

typedef struct {
    uint32_t network_id;
    uint8_t channel;
    char country[3];
    uint16_t service_id; /* low byte must not be 'Q' (0x51) or 'L' (0x4C) */
    bool use_sensors;
    const char *nvs_zero_namespace;
    const char *nvs_layout_namespace;
    uint8_t sample_priority;
    uint8_t decide_priority;
    uint8_t decide_core;
    bool no_boot_key;
    bool no_motor;
    esp_err_t (*imu_start)(void);
    esp_err_t (*network_setup)(mosaico_network_config_t *config);
    bool prefer_upright_flat;
} wall_link_config_t;

esp_err_t wall_link_start(const wall_link_config_t *config, wall_link_handle_t *out);
void wall_link_stop(wall_link_handle_t link);
bool wall_link_receive(wall_link_handle_t link, wall_link_evt_t *evt);
esp_err_t wall_link_get_topology(wall_link_handle_t link, wall_topology_t *out);
uint64_t wall_link_local_id(wall_link_handle_t link);
bool wall_link_get_gravity(wall_link_handle_t link, float *gx, float *gy, float *gz);

int wall_link_send(void *ctx, uint64_t dest, const uint8_t *data, size_t len);
int wall_link_broadcast(void *ctx, const uint8_t *data, size_t len);
int wall_link_announce(void *ctx, const uint8_t *data, size_t len);

void wall_link_edge_swipe(wall_link_handle_t link, uint8_t edge, uint8_t dir, uint32_t now_ms);
uint8_t wall_link_prompt_edge(wall_link_handle_t link);
void wall_link_buzz(wall_link_handle_t link, uint8_t strength_percent, uint32_t duration_ms);

#ifdef __cplusplus
}
#endif
