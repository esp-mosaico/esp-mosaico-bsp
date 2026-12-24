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
#include "mosaico_interaction.h"
#include "mosaico_network.h"
#include "mosaico_wall_layout.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct mosaico_wall_link *mosaico_wall_link_handle_t;

#define MOSAICO_WALL_NETWORK_ID 0x4D57414CU /* 'MWAL' */
#define MOSAICO_WALL_CHANNEL 11U
#define MOSAICO_WALL_DEFAULT_SERVICE_ID 0x574DU
#define MOSAICO_WALL_PAYLOAD_SIZE MOSAICO_NETWORK_APP_PAYLOAD_SIZE

typedef enum {
    MOSAICO_WALL_EVENT_TOPOLOGY = 0,
    MOSAICO_WALL_EVENT_ATTACHED,
    MOSAICO_WALL_EVENT_DETACHED,
    MOSAICO_WALL_EVENT_MESSAGE,
    MOSAICO_WALL_EVENT_DELIVERY,
    MOSAICO_WALL_EVENT_CONTACTS,
    MOSAICO_WALL_EVENT_CALIBRATION,
    MOSAICO_WALL_EVENT_TILT,
} mosaico_wall_event_type_t;

typedef struct {
    mosaico_wall_event_type_t type;
    union {
        struct { uint64_t peer_id; uint32_t session_id; mosaico_edge_t local_edge, peer_edge; } neighbor;
        struct { uint64_t peer_id; int64_t rx_us; uint8_t len, data[MOSAICO_WALL_PAYLOAD_SIZE]; } message;
        struct { uint64_t peer_id; uint32_t message_id; esp_err_t error; } delivery;
        struct { uint8_t edge_mask; } contacts;
        struct { mosaico_wall_cal_state_t state; } calibration;
        struct { mosaico_edge_t up_edge; uint8_t strength_pct; } tilt;
    } data;
} mosaico_wall_event_t;

typedef struct {
    uint32_t network_id;
    uint8_t channel;
    char country[3];
    uint16_t service_id;
    uint8_t sample_priority; /**< 0 uses default priority (6) */
    uint8_t decide_priority; /**< 0 uses default priority (4) */
} mosaico_wall_link_config_t;

#define MOSAICO_WALL_LINK_CONFIG_DEFAULT() { \
    .network_id = MOSAICO_WALL_NETWORK_ID, .channel = MOSAICO_WALL_CHANNEL, .country = "", \
    .service_id = MOSAICO_WALL_DEFAULT_SERVICE_ID, .sample_priority = 0, .decide_priority = 0, \
}

/** Start one wall. Both magnetometers must be free for exclusive forced-mode sampling. */
esp_err_t mosaico_wall_link_start(const mosaico_wall_link_config_t *config, mosaico_wall_link_handle_t *out);
/** Stop after all application calls (including blocking receives) have returned.
 * The handle is consumed even when peripheral teardown reports an error. */
esp_err_t mosaico_wall_link_stop(mosaico_wall_link_handle_t link);
bool mosaico_wall_link_receive(mosaico_wall_link_handle_t link, mosaico_wall_event_t *evt, uint32_t timeout_ms);
esp_err_t mosaico_wall_link_get_snapshot(mosaico_wall_link_handle_t link, mosaico_network_snapshot_t *snapshot);
/** Read the current edge masks even if a queued notification was lost.
 * Joined edges must still have contact. Either output may be NULL. */
void mosaico_wall_link_get_edges(mosaico_wall_link_handle_t link, uint8_t *contacts, uint8_t *joined);
size_t mosaico_wall_link_get_nodes(mosaico_wall_link_handle_t link, mosaico_network_node_t *nodes, size_t capacity);
uint64_t mosaico_wall_link_local_id(mosaico_wall_link_handle_t link);
esp_err_t mosaico_wall_link_send(mosaico_wall_link_handle_t link, uint64_t dest_id, const uint8_t *data, size_t len);
esp_err_t mosaico_wall_link_broadcast(mosaico_wall_link_handle_t link, const uint8_t *data, size_t len);
esp_err_t mosaico_wall_link_edge_swipe(mosaico_wall_link_handle_t link, mosaico_edge_t edge,
                                       mosaico_wall_swipe_dir_t dir, uint32_t now_ms);
mosaico_edge_t mosaico_wall_link_prompt_edge(mosaico_wall_link_handle_t link);
esp_err_t mosaico_wall_link_start_zero_calibration(mosaico_wall_link_handle_t link);
void mosaico_wall_link_mute_tilt(mosaico_wall_link_handle_t link, uint32_t duration_ms);

#ifdef __cplusplus
}
#endif
