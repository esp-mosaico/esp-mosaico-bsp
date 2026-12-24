/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "mosaico_interaction.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MOSAICO_WALL_MAX_SCREENS 12
#define MOSAICO_WALL_WIRE_MAX 100
#define MOSAICO_WALL_WIRE_MAGIC 0x51U
#define MOSAICO_WALL_DECISION_MAGIC 0x4CU
#define MOSAICO_WALL_STALE_MS 5000U
#define MOSAICO_WALL_DECIDE_EVERY_MS 100U
#define MOSAICO_WALL_DWELL_MS 300U
#define MOSAICO_WALL_DECISION_EVERY_MS 1000U
#define MOSAICO_WALL_HOLD_DECISION_MS 5000U
#define MOSAICO_WALL_SWIPE_KEEP_MS 10000U
#define MOSAICO_WALL_K_UNKNOWN INT16_MIN
#define MOSAICO_WALL_YAW_UNKNOWN INT16_MIN
#define MOSAICO_WALL_RSSI_MAX 6
#define MOSAICO_WALL_RSSI_NONE INT8_MIN
#define MOSAICO_WALL_ZERO_BLOB_VERSION 4U

#define MOSAICO_WALL_EDGE_MASK(edge) \
    (((edge) >= MOSAICO_EDGE_TOP && (edge) <= MOSAICO_EDGE_LEFT) \
         ? (uint8_t)(1U << ((unsigned)(edge) - (unsigned)MOSAICO_EDGE_TOP)) \
         : (uint8_t)0U)

typedef enum {
    MOSAICO_WALL_CAL_CALIBRATING = 0,
    MOSAICO_WALL_CAL_READY,
    MOSAICO_WALL_CAL_FAILED,
    MOSAICO_WALL_CAL_MEASURING,
    MOSAICO_WALL_CAL_DIFFERS,
} mosaico_wall_cal_state_t;

typedef enum { MOSAICO_WALL_SWIPE_OUT = 0, MOSAICO_WALL_SWIPE_IN = 1 } mosaico_wall_swipe_dir_t;

typedef enum {
    MOSAICO_WALL_JOB_CHANGED = 1U << 0,
    MOSAICO_WALL_JOB_SEARCH = 1U << 1,
    MOSAICO_WALL_JOB_REJECTED = 1U << 2,
    MOSAICO_WALL_JOB_STOP = 1U << 3,
} mosaico_wall_job_flags_t;

typedef enum { MOSAICO_WALL_SEED_NONE = 0, MOSAICO_WALL_SEED_SHORT, MOSAICO_WALL_SEEDED } mosaico_wall_seed_result_t;

typedef struct { uint8_t version; bool have_x; float level, rx, lx; } mosaico_wall_zero_blob_t;

typedef struct {
    uint32_t now_ms;
    bool has_mag, swipe_only, still, have_gravity, force_wire;
    int16_t mag_ut[6], turn_deg, yaw_deg;
    mosaico_edge_t up_edge, tilt_hint_edge, paired_peer_edge[4], remember_peer_edge[4];
    uint8_t tilt_strength_pct, yaw_epoch, paired_mask, remember_proven_mask, rssi_count;
    uint64_t paired_peer[4], remember_peer[4], rssi_peer[MOSAICO_WALL_RSSI_MAX];
    uint32_t swipe_out_ms[4], swipe_in_ms[4];
    int8_t rssi_dbm[MOSAICO_WALL_RSSI_MAX];
} mosaico_wall_local_input_t;

typedef struct {
    uint8_t side_mask, wire[MOSAICO_WALL_WIRE_MAX];
    uint32_t own_contact_ms[4];
    float top_k_flips, top_expected_flips, top_floor_flips;
    int16_t top_k, rx_k, lx_k;
    mosaico_wall_cal_state_t cal_state, cal_notice;
    size_t wire_len;
    bool top_disturbed, top_needs_proof, top_field_changed, bottom_flipped, prev_bottom_flipped;
    bool top_or_bottom_logged, still, cal_saved, cal_notice_valid, urgent_decide, wire_due, wire_changed;
} mosaico_wall_local_status_t;

typedef struct { int screens, nodes, near; float best; bool truncated, changed; } mosaico_wall_solve_stats_t;

typedef struct {
    uint64_t leader, remote_leader;
    uint32_t pending_ms;
    mosaico_edge_t prompt_edge;
    mosaico_wall_cal_state_t cal_state;
    uint8_t ambiguous_mask;
    bool has_pending, decided_empty, decided_remote, whole_view;
} mosaico_wall_engine_state_t;

typedef struct {
    uint64_t peer_id;
    mosaico_edge_t peer_edge;
    bool decided, admissible, felt, top_held, swiped, can_remember, anchored, timed_alone, rem_peer_placed_present;
} mosaico_wall_edge_info_t;

typedef struct mosaico_wall_engine *mosaico_wall_engine_handle_t;

/* Each engine has one owner. A worker may call run_async on its snapshot while
 * the owner keeps sampling. Join the worker before destroying the engine. */
mosaico_wall_engine_handle_t mosaico_wall_engine_create(uint64_t self_id);
void mosaico_wall_engine_destroy(mosaico_wall_engine_handle_t eng);
void mosaico_wall_engine_set_zero(mosaico_wall_engine_handle_t eng, const mosaico_wall_zero_blob_t *blob);
bool mosaico_wall_engine_get_zero(const mosaico_wall_engine_handle_t eng, mosaico_wall_zero_blob_t *out);
void mosaico_wall_engine_request_zero(mosaico_wall_engine_handle_t eng, uint32_t now_ms, uint8_t yaw_epoch, int16_t yaw_deg);
void mosaico_wall_engine_sample(mosaico_wall_engine_handle_t eng, const mosaico_wall_local_input_t *in,
                                mosaico_wall_local_status_t *out);
void mosaico_wall_engine_commit_wire(mosaico_wall_engine_handle_t eng, bool changed, uint32_t now_ms);
bool mosaico_wall_engine_observe_wire(mosaico_wall_engine_handle_t eng, uint64_t source_id, uint32_t boot_id,
                                      const uint8_t *data, size_t len, uint32_t built_ms, uint32_t now_ms,
                                      bool *urgent_out);
bool mosaico_wall_engine_adopt_decision(mosaico_wall_engine_handle_t eng, uint64_t sender_id,
                                        const uint8_t *data, size_t len, uint32_t built_ms, uint32_t now_ms);
mosaico_wall_seed_result_t mosaico_wall_engine_seed_decision(mosaico_wall_engine_handle_t eng, uint64_t sender_id,
                                                             const uint8_t *data, size_t len, uint32_t now_ms);
size_t mosaico_wall_engine_encode_decision(const mosaico_wall_engine_handle_t eng, uint8_t seq,
                                           uint8_t *out, size_t cap);
void mosaico_wall_engine_state(const mosaico_wall_engine_handle_t eng, uint32_t now_ms,
                               mosaico_wall_engine_state_t *out);
bool mosaico_wall_engine_holds_decision(const mosaico_wall_engine_handle_t eng, uint32_t since_ms,
                                        bool awaiting, uint32_t now_ms);
void mosaico_wall_engine_clear_yaw(mosaico_wall_engine_handle_t eng);
void mosaico_wall_engine_cancel_job(mosaico_wall_engine_handle_t eng);
void mosaico_wall_engine_invalidate_job(mosaico_wall_engine_handle_t eng, uint32_t now_ms);
unsigned mosaico_wall_engine_job_step(mosaico_wall_engine_handle_t eng, uint32_t now_ms, bool worker_idle,
                                      mosaico_wall_solve_stats_t *stats_out);
/* Only one request can be outstanding. A nonzero ID requires a run and a matching
 * finish, even after cancellation. Early or mismatched finishes return JOB_REJECTED
 * without discarding the current request. */
uint32_t mosaico_wall_engine_begin_async(mosaico_wall_engine_handle_t eng, uint32_t now_ms);
void mosaico_wall_engine_run_async(mosaico_wall_engine_handle_t eng);
unsigned mosaico_wall_engine_finish_async(mosaico_wall_engine_handle_t eng, uint32_t request_id,
                                          uint32_t now_ms, mosaico_wall_solve_stats_t *stats_out);
void mosaico_wall_engine_stop_search(mosaico_wall_engine_handle_t eng, bool stop);
bool mosaico_wall_engine_partner(const mosaico_wall_engine_handle_t eng, mosaico_edge_t local_edge,
                                 uint64_t *peer_id, mosaico_edge_t *peer_edge, bool *admissible, uint32_t now_ms);
void mosaico_wall_engine_edge_info(const mosaico_wall_engine_handle_t eng, mosaico_edge_t local_edge,
                                   uint64_t actual_peer, mosaico_edge_t actual_edge,
                                   uint64_t rem_peer, mosaico_edge_t rem_edge, uint32_t now_ms,
                                   mosaico_wall_edge_info_t *out);
bool mosaico_wall_engine_peer_present(const mosaico_wall_engine_handle_t eng, uint64_t peer_id, uint32_t now_ms);
void mosaico_wall_engine_format_decided(const mosaico_wall_engine_handle_t eng, char *buf, size_t cap);

#ifdef __cplusplus
}
#endif
