/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
/* Whole-wall magnetic layout solver: infers seams and 2D grid poses across up to WALL_LAYOUT_SCREENS screens. */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define WALL_LAYOUT_SCREENS 12
#define WALL_LAYOUT_UP_FLAT 0xFF
#define WALL_LAYOUT_K_UNKNOWN INT16_MIN
#define WALL_LAYOUT_LY_NONE INT16_MIN
#define WALL_LAYOUT_FLIP_UT 350.0f
#define WALL_LAYOUT_STALE_MS 5000
#define WALL_LAYOUT_EVERY_MS 250
#define WALL_LAYOUT_EVERY_STILL_MS 1000
#define WALL_LAYOUT_BUSY_MS 3000
#define WALL_LAYOUT_MIN_GAP_MS 100
#define WALL_LAYOUT_DECIDE_EVERY_MS 100
#define WALL_LAYOUT_K_CHANGE 100
#define WALL_LAYOUT_LY_CHANGE 40
#define WALL_LAYOUT_MOMENT_SAME_MS 100
#define WALL_LAYOUT_LISTEN_MS (3 * WALL_LAYOUT_EVERY_STILL_MS + WALL_LAYOUT_MIN_GAP_MS)
#define WALL_LAYOUT_MISSING_MS 30000
#define WALL_LAYOUT_FELT_HOLD_MS 90000

#define WALL_LAYOUT_RSSI_MAX 6
#define WALL_LAYOUT_RSSI_NONE INT8_MIN
#define WALL_LAYOUT_RSSI_WIRE (1 + 3 * WALL_LAYOUT_RSSI_MAX)
#define WALL_LAYOUT_YAW_WIRE 4
#define WALL_LAYOUT_YAW_UNKNOWN INT16_MIN
#define WALL_LAYOUT_YAW_AGREE_DEG 35
#define WALL_LAYOUT_YAW_MISMATCH_DEG 55
#define WALL_LAYOUT_YAW_PENALTY 6.0f
#define WALL_LAYOUT_YAW_HYST_DEG 12
#define WALL_LAYOUT_TILT_COPLANAR_G 25
#define WALL_LAYOUT_TILT_DEMOTE_MAX_G 55
#define WALL_LAYOUT_TILT_HYST_G 8

#define WALL_LAYOUT_WIRE_BASE 68
#define WALL_LAYOUT_WIRE_RSSI_OFF WALL_LAYOUT_WIRE_BASE
#define WALL_LAYOUT_WIRE_YAW_OFF (WALL_LAYOUT_WIRE_BASE + WALL_LAYOUT_RSSI_WIRE)
#define WALL_LAYOUT_WIRE_SIZE (WALL_LAYOUT_WIRE_YAW_OFF + WALL_LAYOUT_YAW_WIRE)
#define WALL_LAYOUT_WIRE_MAGIC 0x51
#define WALL_LAYOUT_AGE_NONE 0xFFFFU
#define WALL_LAYOUT_AGE_TICK_MS 10

#define WALL_LAYOUT_SWIPE_OUT 0
#define WALL_LAYOUT_SWIPE_IN 1
#define WALL_LAYOUT_SWIPE_MATCH_MS 250
#define WALL_LAYOUT_SWIPE_FULL_MS 50.0f
#define WALL_LAYOUT_SWIPE_SLACK_MS 250.0f
#define WALL_LAYOUT_SWIPE_LATER 0.25f
#define WALL_LAYOUT_ONSET_WINDOW_MS 600
#define WALL_LAYOUT_ONSET_SYNC 4.0f
#define WALL_LAYOUT_SWIPE_BONUS 12.0f
#define WALL_LAYOUT_SWIPE_KEEP_MS 10000U

#define WALL_LAYOUT_REMEMBER_BONUS 1.5f
#define WALL_LAYOUT_REMEMBER_TENTATIVE 0.5f
#define WALL_LAYOUT_REMEMBER_PROVEN 0x80U
#define WALL_LAYOUT_NEAR 64
#define WALL_LAYOUT_SEARCH_NODES 200000
#define WALL_LAYOUT_QUICK_NODES 20000
#define WALL_LAYOUT_NO_SCORE (-1e30f)

#define WALL_LAYOUT_DECISION_MAGIC 0x4C
#define WALL_LAYOUT_DECISION_VERSION 2
#define WALL_LAYOUT_DECISION_MAX 100
#define WALL_LAYOUT_DECISION_EVERY_MS 1000
#define WALL_LAYOUT_DECISION_PROMPT 0x40
#define WALL_LAYOUT_PROMPT_QUIET_MS 1000
#define WALL_LAYOUT_NO_PROMPT 0xFF
#define WALL_LAYOUT_PROMPT_TOP_K 400
#define WALL_LAYOUT_TOP_RELEASE_K 300
#define WALL_LAYOUT_TOP_DRIFT_MIN_K 150

/* Magnetic observation likelihood model (k in flips). */
#define WALL_LAYOUT_K_BELOW 1.00f
#define WALL_LAYOUT_K_BELOW_SD 0.10f
#define WALL_LAYOUT_K_AROUND_SD 0.15f
#define WALL_LAYOUT_K_REF_SD 0.20f
#define WALL_LAYOUT_K_MOVING_SD 0.35f
#define WALL_LAYOUT_K_JOINED_MIN 0.40f
#define WALL_LAYOUT_K_JOINED_MAX 2.30f
#define WALL_LAYOUT_K_JOINED_FLOOR (-0.35f)
#define WALL_LAYOUT_K_BELOW_FLOOR 1e-5f
#define WALL_LAYOUT_TOP_DISTURBED_WEIGHT 0.125f
#define WALL_LAYOUT_K_FREE_MIN (-0.90f)
#define WALL_LAYOUT_K_FREE_MAX 0.80f
#define WALL_LAYOUT_K_CLASS_EDGE 0.10f
#define WALL_LAYOUT_K_LOOSE 0.25f
#define WALL_LAYOUT_OUTLIER 0.02f
#define WALL_LAYOUT_K_RANGE 5.0f
#define WALL_LAYOUT_STUCK 0.10f
#define WALL_LAYOUT_BOTTOM_JOINED_F 0.9995f
#define WALL_LAYOUT_BOTTOM_STUCK_F 0.08f
#define WALL_LAYOUT_BOTTOM_EDGE_F 0.25f
#define WALL_LAYOUT_LY_EDGE 1210.0f
#define WALL_LAYOUT_LY_EDGE_SD 50.0f
#define WALL_LAYOUT_LY_ALONE 1040.0f
#define WALL_LAYOUT_LY_SHARED 600.0f
#define WALL_LAYOUT_LY_SD 80.0f
#define WALL_LAYOUT_LY_RANGE 1200.0f
#define WALL_LAYOUT_K_X_SD 0.30f
#define WALL_LAYOUT_OUTLIER_X 0.15f
#define WALL_LAYOUT_SIDE_JOINED 0.98f
#define WALL_LAYOUT_SIDE_FREE 0.03f

/* Decision priors and hysteresis. */
#define WALL_LAYOUT_RECENT_MS 3000
#define WALL_LAYOUT_KEEP_STILL 4.0f
#define WALL_LAYOUT_KEEP_MOVED 0.5f
#define WALL_LAYOUT_SAME_SIDE_PENALTY 2.1f
#define WALL_LAYOUT_TURN_MIN_DEG 45
#define WALL_LAYOUT_TURN_AGREE_DEG 25
#define WALL_LAYOUT_TURN_SYNC_MS 1500
#define WALL_LAYOUT_MARGIN 2.0f
#define WALL_LAYOUT_DWELL_MS 300
#define WALL_LAYOUT_FAST_PROOF_MS 1000U

enum { WALL_LAYOUT_BOTTOM_UNKNOWN = 0, WALL_LAYOUT_BOTTOM_R = 1, WALL_LAYOUT_BOTTOM_F = 2 };
enum { WALL_LAYOUT_MAG_READY = 0, WALL_LAYOUT_MAG_SETTLING, WALL_LAYOUT_MAG_MISSING };
enum { WALL_LAYOUT_SEED_NONE = 0, WALL_LAYOUT_SEED_SHORT, WALL_LAYOUT_SEEDED };

typedef struct {
    uint64_t id;
    uint32_t heard_ms, handled_ms, onset_ms[2], top_change_ms, bottom_change_ms;
    uint32_t swipe_out_ms[4], swipe_in_ms[4], observation_boot;
    uint64_t side[4], seam[4], remember[4], rssi_peer[WALL_LAYOUT_RSSI_MAX];
    int16_t bottom_ly, top_k, rx_k, lx_k, turn_deg, yaw_deg;
    uint8_t up, bottom, contacts, mag_status, side_edge[4], seam_edge[4], remember_edge[4], remember_proven;
    uint8_t rssi_count, yaw_epoch, tilt_g, tilt_hint;
    int8_t rssi_dbm[WALL_LAYOUT_RSSI_MAX];
    bool still, top_disturbed, top_needs_proof;
} wall_layout_screen_t;

typedef struct { uint64_t a, b; uint8_t ea, eb; } wall_layout_seam_t;
typedef struct { int count; wall_layout_seam_t seam[2 * WALL_LAYOUT_SCREENS]; } wall_layout_set_t;
typedef struct { int screens, evaluated, nodes, near; float best, decided, second; bool truncated, changed; } wall_layout_why_t;
typedef struct { uint64_t id; uint8_t edge; } wall_layout_ambiguous_t;
typedef struct { uint64_t id; uint8_t epoch; uint16_t group; int16_t offset_deg; } wall_layout_yaw_ref_t;

typedef struct wall_layout_scratch wall_layout_scratch_t;

typedef struct {
    wall_layout_scratch_t *scratch;
    uint64_t self, prompt_id, leader;
    int count, ambiguous_count, yaw_ref_count;
    wall_layout_screen_t screen[WALL_LAYOUT_SCREENS];
    wall_layout_set_t decided, best, pending;
    uint32_t decided_confirmed, best_confirmed, pending_confirmed;
    uint32_t pending_ms, leader_ms, listen_ms, listen_done_ms, refused_ms, dropped_ms;
    uint32_t swipe_floor_ms[WALL_LAYOUT_SCREENS][4];
    wall_layout_ambiguous_t ambiguous[4 * WALL_LAYOUT_SCREENS];
    wall_layout_yaw_ref_t yaw_ref[WALL_LAYOUT_SCREENS];
    uint16_t yaw_next_group;
    uint8_t prompt_edge;
    bool decided_remote, have_pending, listen_done;
} wall_layout_t;

void wall_layout_init(wall_layout_t *l, uint64_t self, wall_layout_scratch_t *scratch);
void wall_layout_yaw_clear(wall_layout_t *l);
void wall_layout_heard(wall_layout_t *l, const wall_layout_screen_t *s);
bool wall_layout_decide(wall_layout_t *l, uint32_t now_ms, wall_layout_why_t *why);
bool wall_layout_seam_timed(const wall_layout_t *l, uint64_t a, int ea, uint64_t b, int eb);
bool wall_layout_seam_timed_alone(const wall_layout_t *l, uint32_t now_ms, uint64_t a, int ea, uint64_t b, int eb);
bool wall_layout_present(const wall_layout_t *l, const wall_layout_screen_t *s, uint32_t now_ms);
bool wall_layout_confirmed(const wall_layout_t *l, uint64_t a, int ea, uint64_t b, int eb);
bool wall_layout_placed(const wall_layout_t *l, uint64_t id);
bool wall_layout_seam_admissible(const wall_layout_t *l, const wall_layout_seam_t *s, uint32_t now_ms);
void wall_layout_forget_confirmation(wall_layout_t *l);
uint64_t wall_layout_leader(const wall_layout_t *l, uint32_t now_ms);
size_t wall_layout_encode_decision(const wall_layout_t *l, uint8_t seq, uint8_t *out, size_t cap);
bool wall_layout_adopt_received(wall_layout_t *l, uint64_t sender, const uint8_t *data, size_t len,
                                uint32_t received_ms, uint32_t now_ms);
int wall_layout_seed(wall_layout_t *l, uint64_t sender, const uint8_t *data, size_t len, uint32_t now_ms);
uint8_t wall_layout_ambiguous_edges(const wall_layout_t *l, uint64_t id);
uint8_t wall_layout_prompt_edge(const wall_layout_t *l, uint64_t id);
bool wall_layout_partner(const wall_layout_t *l, uint64_t id, int edge, uint64_t *peer, uint8_t *peer_edge);
bool wall_layout_expected_k(const wall_layout_t *l, uint64_t id, uint32_t now_ms, float *k, float *sd);
void wall_layout_predict_readings(uint8_t cells, float *top, float *rx, float *lx);
bool wall_layout_same_set(const wall_layout_set_t *a, const wall_layout_set_t *b);
bool wall_layout_send_due(bool changed, bool still, uint32_t now_ms, uint32_t sent_ms, uint32_t changed_ms);
size_t wall_layout_encode(const wall_layout_screen_t *s, uint32_t now_ms, uint8_t *out);
bool wall_layout_decode(const wall_layout_t *l, const uint8_t *data, size_t len, uint64_t sender, uint32_t now_ms,
                        wall_layout_screen_t *out);

static inline uint16_t wall_layout_tag(uint64_t screen)
{
    /* Fibonacci multiplicative mix avoids XOR collisions across prefix-sharing MACs. */
    const uint64_t h = screen * 0x9E3779B97F4A7C15ULL;
    const uint16_t t = (uint16_t)((h >> 48) ^ (h >> 32) ^ (h >> 16) ^ h);
    return t ? t : 1;
}

#ifdef __cplusplus
}
#endif
