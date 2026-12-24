/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "wall_state.h"

#include <math.h>
#include <string.h>

#define RIGHT_X 0
#define RIGHT_Y 1
#define RIGHT_Z 2
#define LEFT_X 3
#define LEFT_Y 4
#define LEFT_Z 5
#define EDGE_BIT_RIGHT 0x2U
#define EDGE_BIT_LEFT 0x8U
#define MILLI 1000.0f

static bool over(int16_t v) { return v >= WALL_STATE_XY_EDGE || v <= -WALL_STATE_XY_EDGE; }
static bool near_over(int16_t v) { return v >= WALL_STATE_ZERO_MAX_UT || v <= -WALL_STATE_ZERO_MAX_UT; }

void wall_state_init(wall_state_t *s) { memset(s, 0, sizeof(*s)); s->up = WALL_LAYOUT_UP_FLAT; s->yaw_deg = s->zero_ref_yaw_deg = WALL_LAYOUT_YAW_UNKNOWN; }
void wall_state_set_zero(wall_state_t *s, float level) { if (isfinite(level)) { s->zero = level; s->have_zero = true; } }
void wall_state_set_zero_x(wall_state_t *s, float rx, float lx) { if (isfinite(rx) && isfinite(lx)) { s->zero_rx = rx; s->zero_lx = lx; s->have_zero_x = true; } }
void wall_state_set_heading(wall_state_t *s, uint8_t yaw_epoch, int16_t yaw_deg) { s->yaw_epoch = yaw_epoch; s->yaw_deg = (yaw_epoch != 0 && yaw_deg >= 0 && yaw_deg < 360) ? yaw_deg : WALL_LAYOUT_YAW_UNKNOWN; }
void wall_state_zero_request(wall_state_t *s, uint32_t now_ms) { s->zero_state = WALL_STATE_ZERO_WAITING; s->zero_asked_ms = now_ms; s->zero_run.n = 0; }
void wall_state_zero_request_yaw(wall_state_t *s, uint32_t now_ms, uint8_t yaw_epoch, int16_t yaw_deg) { wall_state_set_heading(s, yaw_epoch, yaw_deg); wall_state_zero_request(s, now_ms); }

static bool elapsed_ok(uint32_t now_ms, uint32_t then_ms, uint32_t *elapsed)
{
    const uint32_t d = now_ms - then_ms;
    if (d > UINT32_C(0x7fffffff)) return false;
    if (elapsed) *elapsed = d;
    return true;
}

wall_state_zero_result_t wall_state_zero_poll(wall_state_t *s)
{
    const wall_state_zero_result_t r = (wall_state_zero_result_t)s->zero_state;
    if (r == WALL_STATE_ZERO_DONE || r == WALL_STATE_ZERO_FAILED || r == WALL_STATE_ZERO_DIFFERS) s->zero_state = WALL_STATE_ZERO_IDLE;
    return r;
}

static uint8_t over_mask(const int16_t v[WALL_STATE_AXES])
{
    uint8_t mask = 0;
    for (int a = 0; a < WALL_STATE_AXES; ++a) if ((a % 3 == 2) ? (v[a] >= WALL_STATE_Z_OVER || v[a] <= -WALL_STATE_Z_OVER) : over(v[a])) mask |= (uint8_t)(1U << a);
    return mask;
}

static bool run_add(wall_state_run_t *r, const int16_t v[WALL_STATE_AXES], int band, uint32_t ms, uint32_t now_ms,
                    bool check_z_over)
{
    const uint8_t o = over_mask(v), over_check = check_z_over ? 0x3fU : 0x0bU;
    uint32_t gap = 0;
    bool fits = r->n && r->n < WALL_STATE_RUN_SAMPLES && elapsed_ok(now_ms, r->last_ms, &gap) &&
                gap <= WALL_STATE_MAX_SAMPLE_GAP_MS && (o & over_check) == (r->over & over_check);
    for (int a = 0; a < WALL_STATE_AXES && fits; ++a) {
        if (!check_z_over && (a % 3) == 2 &&
            (((o | r->over) >> a) & 1U || v[a] >= 2200 || v[a] <= -2200 || r->hi[a] >= 2200 || r->lo[a] <= -2200)) {
            continue;
        }
        if (!check_z_over && a == LEFT_Y &&
            (((o | r->over) >> a) & 1U || v[a] >= WALL_STATE_BOTTOM_ON_UT || v[a] <= -WALL_STATE_BOTTOM_ON_UT ||
             r->hi[a] >= WALL_STATE_BOTTOM_ON_UT || r->lo[a] <= -WALL_STATE_BOTTOM_ON_UT)) {
            continue;
        }
        const int lo = v[a] < r->lo[a] ? v[a] : r->lo[a];
        const int hi = v[a] > r->hi[a] ? v[a] : r->hi[a];
        fits = ((o >> a) & 1U) || hi - lo <= band;
    }
    if (!fits) *r = (wall_state_run_t) { .since_ms = now_ms, .last_ms = now_ms, .over = o };
    for (int a = 0; a < WALL_STATE_AXES; ++a) {
        r->lo[a] = fits && r->lo[a] < v[a] ? r->lo[a] : v[a];
        r->hi[a] = fits && r->hi[a] > v[a] ? r->hi[a] : v[a];
        r->sum[a] += v[a];
    }
    r->over = o;
    r->last_ms = now_ms;
    r->n++;
    return r->n > 1 && (int32_t)(now_ms - r->since_ms) >= (int32_t)ms;
}

static float run_mean(const wall_state_run_t *r, int axis) { return (float)r->sum[axis] / (float)r->n; }
static uint8_t bottom_reading(const wall_state_t *s) { return !s->bottom_recovering && s->ly_count >= WALL_STATE_BOTTOM_SAMPLES ? s->bottom : WALL_LAYOUT_BOTTOM_UNKNOWN; }

static bool opposite_heading_ref(const wall_state_t *s, uint32_t now_ms)
{
    uint32_t age = 0;
    if (!s->have_zero_ref || s->up != WALL_LAYOUT_UP_FLAT || s->zero_ref_up != WALL_LAYOUT_UP_FLAT ||
        !s->yaw_epoch || s->yaw_epoch != s->zero_ref_yaw_epoch || s->yaw_deg < 0 || s->yaw_deg >= 360 ||
        s->zero_ref_yaw_deg < 0 || s->zero_ref_yaw_deg >= 360 || !elapsed_ok(now_ms, s->zero_ref_ms, &age) ||
        age > WALL_STATE_ZERO_PAIR_MS) return false;
    int diff = ((int)s->yaw_deg - (int)s->zero_ref_yaw_deg) % 360;
    if (diff < 0) diff += 360;
    if (diff > 180) diff = 360 - diff;
    return diff >= 180 - WALL_STATE_ZERO_PAIR_TOL_DEG;
}

static void zero_sample(wall_state_t *s, const int16_t v[WALL_STATE_AXES], uint32_t now_ms)
{
    const uint8_t bottom = bottom_reading(s);
    const bool alone = !s->paired && !s->sides && bottom != WALL_LAYOUT_BOTTOM_UNKNOWN;
    const bool near_sat = near_over(v[RIGHT_Y]) || near_over(v[RIGHT_X]) || near_over(v[LEFT_X]);
    if (!alone || !s->still || near_sat) {
        s->zero_run.n = 0;
    } else if (run_add(&s->zero_run, v, WALL_STATE_ZERO_STEADY_UT, WALL_STATE_ZERO_STEADY_MS, now_ms, true)) {
        const float level = run_mean(&s->zero_run, RIGHT_Y), rx = run_mean(&s->zero_run, RIGHT_X);
        const float lx = run_mean(&s->zero_run, LEFT_X), rz = run_mean(&s->zero_run, RIGHT_Z), lz = run_mean(&s->zero_run, LEFT_Z);
        const bool rz_over = ((s->zero_run.over >> RIGHT_Z) & 1U) != 0, lz_over = ((s->zero_run.over >> LEFT_Z) & 1U) != 0;
        if (opposite_heading_ref(s, now_ms)) {
            const float ext_y = 0.5f * (s->zero_ref_y - level);
            const float ext_rx = 0.5f * (s->zero_ref_rx - rx), ext_lx = 0.5f * (s->zero_ref_lx - lx);
            const bool z_clean = !s->zero_ref_rz_over && !s->zero_ref_lz_over && !rz_over && !lz_over &&
                                 fabsf(s->zero_ref_rz - rz) <= (float)WALL_STATE_ZERO_GRAD_MAX_UT &&
                                 fabsf(s->zero_ref_lz - lz) <= (float)WALL_STATE_ZERO_GRAD_MAX_UT;
            s->have_zero_ref = false;
            const bool clean = fabsf(ext_y) <= (float)WALL_STATE_ZERO_EXT_MAX_UT &&
                               fabsf(ext_rx) <= (float)WALL_STATE_ZERO_EXT_MAX_UT &&
                               fabsf(ext_lx) <= (float)WALL_STATE_ZERO_EXT_MAX_UT &&
                               fabsf(ext_rx - ext_lx) <= (float)WALL_STATE_ZERO_GRAD_MAX_UT && z_clean;
            if (!clean) { s->zero_state = WALL_STATE_ZERO_FAILED; return; }
            s->have_zero_maybe = false;
            wall_state_set_zero(s, 0.5f * (s->zero_ref_y + level));
            wall_state_set_zero_x(s, 0.5f * (s->zero_ref_rx + rx), 0.5f * (s->zero_ref_lx + lx));
            s->zero_state = WALL_STATE_ZERO_DONE;
            return;
        }
        if (bottom == WALL_LAYOUT_BOTTOM_R && s->up == WALL_LAYOUT_UP_FLAT && s->yaw_epoch != 0 && s->yaw_deg >= 0 && s->yaw_deg < 360) {
            s->have_zero_ref = true;
            s->zero_ref_ms = now_ms; s->zero_ref_up = s->up;
            s->zero_ref_yaw_epoch = s->yaw_epoch; s->zero_ref_yaw_deg = s->yaw_deg;
            s->zero_ref_y = level; s->zero_ref_rx = rx; s->zero_ref_lx = lx;
            s->zero_ref_rz = rz; s->zero_ref_lz = lz;
            s->zero_ref_rz_over = rz_over; s->zero_ref_lz_over = lz_over;
        }
        const bool far = (s->have_zero && fabsf(level - s->zero) >= WALL_STATE_ZERO_JUMP_UT) ||
                         (s->have_zero_x && (fabsf(rx - s->zero_rx) >= WALL_STATE_ZERO_JUMP_UT ||
                                             fabsf(lx - s->zero_lx) >= WALL_STATE_ZERO_JUMP_UT));
        /* A bottom flip without a confirmed neighbor can be a local field.
         * Require a second consistent measurement before replacing the zero. */
        const bool agrees = s->have_zero_maybe && now_ms - s->zero_maybe_ms <= WALL_STATE_ZERO_CONFIRM_MS &&
                            fabsf(level - s->zero_maybe) <= WALL_STATE_ZERO_AGREE_UT &&
                            fabsf(rx - s->zero_maybe_rx) <= WALL_STATE_ZERO_AGREE_UT &&
                            fabsf(lx - s->zero_maybe_lx) <= WALL_STATE_ZERO_AGREE_UT;
        if ((far || bottom == WALL_LAYOUT_BOTTOM_F) && !agrees) {
            s->have_zero_maybe = true;
            s->zero_maybe_ms = now_ms;
            s->zero_maybe = level; s->zero_maybe_rx = rx; s->zero_maybe_lx = lx;
            s->zero_state = WALL_STATE_ZERO_DIFFERS;
            return;
        }
        s->have_zero_maybe = false;
        wall_state_set_zero(s, level);
        wall_state_set_zero_x(s, rx, lx);
        s->zero_state = WALL_STATE_ZERO_DONE;
        return;
    }
    uint32_t waited = 0;
    if (!elapsed_ok(now_ms, s->zero_asked_ms, &waited) || waited >= WALL_STATE_ZERO_WAIT_MS) {
        s->zero_state = WALL_STATE_ZERO_FAILED;
    }
}

static void level_sample(wall_state_t *s, const int16_t v[WALL_STATE_AXES], uint32_t now_ms)
{
    const uint16_t before_n = s->settle.n;
    const uint32_t before_last = s->settle.last_ms;
    const bool was_settled = s->settled;
    if (run_add(&s->settle, v, WALL_STATE_STABLE_UT, WALL_STATE_STEADY_MS, now_ms, false)) {
        s->have_level = s->settled = true;
        s->unstable_since_ms = 0;
        s->level_over = s->settle.over;
        for (int a = 0; a < WALL_STATE_AXES; ++a) s->level[a] = run_mean(&s->settle, a);
    } else if (s->still && before_n &&
               (!elapsed_ok(now_ms, before_last, NULL) || now_ms - before_last > WALL_STATE_MAX_SAMPLE_GAP_MS ||
                !was_settled || s->settle.n == 1)) {
        if (!s->unstable_since_ms) s->unstable_since_ms = now_ms ? now_ms : 1;
        uint32_t unstable = 0;
        if (!elapsed_ok(now_ms, s->unstable_since_ms, &unstable) || unstable >= WALL_STATE_UNSTABLE_LEVEL_MS) {
            s->have_level = s->settled = false;
        }
    }
}

static void reset_sample_windows(wall_state_t *s, uint32_t now_ms)
{
    s->settle.n = s->zero_run.n = 0;
    s->have_level = s->settled = false;
    s->unstable_since_ms = now_ms ? now_ms : 1;
    s->bottom_run = s->ly_next = s->ly_count = 0;
    s->bottom_recovering = true;
}

void wall_state_sample(wall_state_t *s, const int16_t v[WALL_STATE_AXES], uint8_t up, uint8_t sides, bool still,
                       uint32_t now_ms)
{
    uint32_t gap = 0;
    if (s->sample_valid && (!elapsed_ok(now_ms, s->sample_ms, &gap) || gap > WALL_STATE_MAX_SAMPLE_GAP_MS)) {
        reset_sample_windows(s, now_ms);
    }
    s->sample_valid = true;
    s->sample_ms = now_ms;
    if (!still || !s->started) {
        s->started = true;
        s->handled_ms = now_ms ? now_ms : 1;
    } else if (s->handled_ms) {
        uint32_t still_ms = 0;
        if (!elapsed_ok(now_ms, s->handled_ms, &still_ms) || still_ms > UINT16_MAX) s->handled_ms = 0;
    }
    s->still = still;
    s->up = up;
    s->sides = sides & (EDGE_BIT_RIGHT | EDGE_BIT_LEFT);
    s->ly[s->ly_next] = v[LEFT_Y];
    s->ly_next = (uint8_t)((s->ly_next + 1) % WALL_STATE_LY_SAMPLES);
    if (s->ly_count < WALL_STATE_LY_SAMPLES) s->ly_count++;
    const int16_t ly = v[LEFT_Y];
    const uint8_t says = over(ly) ? WALL_LAYOUT_BOTTOM_R
                                  : (ly > -WALL_STATE_BOTTOM_ON_UT && ly < WALL_STATE_BOTTOM_ON_UT)
                                        ? WALL_LAYOUT_BOTTOM_F : WALL_LAYOUT_BOTTOM_UNKNOWN;
    const uint8_t need = (s->bottom == WALL_LAYOUT_BOTTOM_F && says == WALL_LAYOUT_BOTTOM_R)
                             ? WALL_STATE_BOTTOM_OFF_SAMPLES : WALL_STATE_BOTTOM_SAMPLES;
    if (says != s->bottom_candidate) { s->bottom_candidate = says; s->bottom_run = 0; }
    if (says == WALL_LAYOUT_BOTTOM_UNKNOWN || (!s->bottom_recovering && says == s->bottom)) {
        s->bottom_run = 0;
    } else if (++s->bottom_run >= need) {
        s->bottom = says;
        s->bottom_run = 0;
        s->bottom_recovering = false;
    }
    if (s->paired || s->sides || bottom_reading(s) == WALL_LAYOUT_BOTTOM_F) s->have_zero_ref = false;
    if (s->paired || s->sides || now_ms - s->zero_maybe_ms > WALL_STATE_ZERO_CONFIRM_MS) s->have_zero_maybe = false;
    level_sample(s, v, now_ms);
    if (s->zero_state == WALL_STATE_ZERO_WAITING) zero_sample(s, v, now_ms);
}

void wall_state_no_sample(wall_state_t *s, uint32_t now_ms)
{
    if (s->zero_state == WALL_STATE_ZERO_WAITING) {
        uint32_t waited = 0;
        if (!elapsed_ok(now_ms, s->zero_asked_ms, &waited) || waited >= WALL_STATE_ZERO_WAIT_MS) {
            s->zero_state = WALL_STATE_ZERO_FAILED;
        }
    }
    uint32_t gap = 0;
    if (s->sample_valid && (!elapsed_ok(now_ms, s->sample_ms, &gap) || gap > WALL_STATE_MAX_SAMPLE_GAP_MS)) {
        s->sample_valid = false;
        reset_sample_windows(s, now_ms);
    }
}

static int16_t k_of(float zero, float level)
{
    if (!isfinite(zero) || !isfinite(level)) return WALL_LAYOUT_K_UNKNOWN;
    const float k = (zero - level) / WALL_LAYOUT_FLIP_UT * MILLI;
    if (!isfinite(k)) return WALL_LAYOUT_K_UNKNOWN;
    return (int16_t)lroundf(k > INT16_MAX ? INT16_MAX : k < -INT16_MAX ? -INT16_MAX : k);
}

void wall_state_fill(const wall_state_t *s, wall_layout_screen_t *out)
{
    out->up = s->up;
    out->contacts = s->sample_valid ? s->sides : 0;
    out->still = s->still;
    out->handled_ms = s->handled_ms;
    out->bottom = bottom_reading(s);
    out->bottom_ly = WALL_LAYOUT_LY_NONE;
    out->top_k = out->rx_k = out->lx_k = WALL_LAYOUT_K_UNKNOWN;
    if (out->bottom == WALL_LAYOUT_BOTTOM_F && s->ly_count == WALL_STATE_LY_SAMPLES) {
        const int16_t a = s->ly[0], b = s->ly[1], c = s->ly[2];
        const int16_t med = a > b ? (b > c ? b : a > c ? c : a) : (a > c ? a : b > c ? c : b);
        if (med != INT16_MIN) out->bottom_ly = med <= -WALL_STATE_XY_EDGE ? (int16_t)-med : med;
    }
    out->mag_status = s->sample_valid ? WALL_LAYOUT_MAG_SETTLING : WALL_LAYOUT_MAG_MISSING;
    if (!s->sample_valid || !s->settled || !s->have_level) return;
    if (!s->bottom_recovering) out->mag_status = WALL_LAYOUT_MAG_READY;
    if (s->have_zero && !((s->level_over >> RIGHT_Y) & 1U)) out->top_k = k_of(s->zero, s->level[RIGHT_Y]);
    if (s->have_zero_x && !((s->level_over >> RIGHT_X) & 1U)) out->rx_k = k_of(s->zero_rx, s->level[RIGHT_X]);
    if (s->have_zero_x && !((s->level_over >> LEFT_X) & 1U)) out->lx_k = k_of(s->zero_lx, s->level[LEFT_X]);
}
