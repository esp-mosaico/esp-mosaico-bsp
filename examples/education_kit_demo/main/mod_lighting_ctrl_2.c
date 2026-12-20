/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include "edu_kit_common.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "bsp/esp_mosaico.h"
#include "esp_codec_dev.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "mosaico_module_lighting_ctrl_2.h"

static const char *TAG = "edu_light2";

#define MATRIX_W 16
#define MATRIX_H 16
#define CELL_PITCH 14
#define CELL_SIZE  11
#define EXT_LEDS   512

#define MIC_SAMPLE_RATE   16000
#define MIC_CHANNELS      2
#define MIC_FRAME_SAMPLES 256
#define MIC_FRAME_BYTES   (MIC_FRAME_SAMPLES * MIC_CHANNELS * (int)sizeof(int16_t))

#define MATCH_GYRO_DPS      480.0f
#define MATCH_HOLD_FRAMES   2
#define MATCH_COOLDOWN_MS   1200
#define MATCH_AFTER_BLOW_MS 800
#define BLOW_QUIET_INIT     400.0f
#define BLOW_QUIET_CAP      1800.0f
#define BLOW_ABS_MIN        9000.0f
#define BLOW_RATIO_MIN      6.0f
#define BLOW_HOLD_FRAMES    2
#define VBAT_SIDE_PRESENT_MV 1500

#define FONT5_W 5
#define FONT5_H 7
#define FONT5_GAP 1

typedef enum {
    UI_PAGE_MATRIX = 0,
    UI_PAGE_STRIP,
    UI_PAGE_PWM,
    UI_PAGE_COUNT,
} ui_page_t;

typedef enum {
    PATTERN_PAINT = 0,
    PATTERN_WAVE,
    PATTERN_TEXT_ESP,
    PATTERN_TEXT_LX,
    PATTERN_CANDLE,
    PATTERN_COUNT,
} pattern_t;

typedef enum {
    STRIP_OFF = 0,
    STRIP_RAINBOW,
    STRIP_CHASE,
    STRIP_BREATHE,
    STRIP_SOLID,
    STRIP_MODE_COUNT,
} strip_mode_t;

typedef struct {
    uint8_t pixels[MOSAICO_LIGHTING_CTRL_2_MATRIX_PIXELS];
    uint8_t gcc;
    uint8_t pwm[3];
    uint8_t pwm_bri;
    uint8_t strip_bri;
    pattern_t pattern;
    strip_mode_t strip_mode;
    ui_page_t page;
    uint32_t frame;
    bool candle_lit;
    float mic_rms;
    float mic_quiet;
    float gyro_dps;
    bool imu_ok;
    bool mic_ok;
    int vbat_mv;
    bool side_present;
    esp_err_t last_error;
    char hint[48];
} lighting_snapshot_t;

static mosaico_lighting_ctrl_2_handle_t s_handle;
static SemaphoreHandle_t s_lock;
static SemaphoreHandle_t s_done;
static volatile bool s_running;
static volatile bool s_matrix_dirty;
static volatile bool s_ctrl_dirty;
static volatile bool s_strip_dirty;
static volatile bool s_req_clear;
static volatile int s_req_pattern = -1;
static volatile int s_req_strip_mode = -1;
static lighting_snapshot_t s_snap;

static lv_timer_t *s_ui_timer;
static lv_obj_t *s_root;
static lv_obj_t *s_page_btns[UI_PAGE_COUNT];
static lv_obj_t *s_page_views[UI_PAGE_COUNT];
static lv_obj_t *s_cells[MOSAICO_LIGHTING_CTRL_2_MATRIX_PIXELS];
static lv_obj_t *s_pattern_btns[PATTERN_COUNT];
static lv_obj_t *s_strip_mode_btns[STRIP_MODE_COUNT];
static lv_obj_t *s_gcc_lbl;
static lv_obj_t *s_strip_bri_lbl;
static lv_obj_t *s_pwm_bri_lbl;
static lv_obj_t *s_pwm_lbl[3];
static lv_obj_t *s_gcc_slider;
static lv_obj_t *s_strip_bri_slider;
static lv_obj_t *s_pwm_bri_slider;
static lv_obj_t *s_pwm_sliders[3];
static lv_obj_t *s_status_lbl;
static lv_obj_t *s_hint_lbl;
static lv_obj_t *s_vbat_lbl;
static lv_obj_t *s_strip_preview;

static esp_codec_dev_handle_t s_mic;
static bool s_imu_owned;
static int16_t *s_mic_buf;

static const uint8_t FONT5_E[FONT5_H] = {0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F};
static const uint8_t FONT5_S[FONT5_H] = {0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E};
static const uint8_t FONT5_P[FONT5_H] = {0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10};

static uint8_t hash8(uint32_t x)
{
    x ^= x >> 13;
    x *= 1274126177U;
    x ^= x >> 16;
    return (uint8_t)x;
}

static uint8_t clamp_u8(int value)
{
    if (value < 0) {
        return 0;
    }
    if (value > 255) {
        return 255;
    }
    return (uint8_t)value;
}

static uint8_t scale_duty(uint8_t duty, uint8_t bri)
{
    return (uint8_t)(((uint16_t)duty * bri) / 255U);
}

static void hsv_to_rgb(uint8_t h, uint8_t s, uint8_t v, uint8_t *r, uint8_t *g, uint8_t *b)
{
    if (s == 0) {
        *r = *g = *b = v;
        return;
    }
    const uint8_t region = h / 43;
    const uint8_t remainder = (uint8_t)((h - (region * 43)) * 6);
    const uint8_t p = (uint8_t)((v * (255 - s)) >> 8);
    const uint8_t q = (uint8_t)((v * (255 - ((s * remainder) >> 8))) >> 8);
    const uint8_t t = (uint8_t)((v * (255 - ((s * (255 - remainder)) >> 8))) >> 8);
    switch (region) {
    case 0: *r = v; *g = t; *b = p; break;
    case 1: *r = q; *g = v; *b = p; break;
    case 2: *r = p; *g = v; *b = t; break;
    case 3: *r = p; *g = q; *b = v; break;
    case 4: *r = t; *g = p; *b = v; break;
    default: *r = v; *g = p; *b = q; break;
    }
}

static void generate_wave(uint32_t frame, uint8_t *pixels)
{
    for (unsigned y = 0; y < MATRIX_H; ++y) {
        for (unsigned x = 0; x < MATRIX_W; ++x) {
            const unsigned phase = (x + frame / 2U) & 15U;
            pixels[y * MATRIX_W + x] = (((y + phase) & 15U) < 4U) ? 255 : 0;
        }
    }
}

static void blit_font5(const uint8_t *glyph, int origin_x, int origin_y,
                       uint8_t bright, uint8_t *pixels)
{
    for (int row = 0; row < FONT5_H; ++row) {
        const int py = origin_y + row;
        if (py < 0 || py >= MATRIX_H) {
            continue;
        }
        const uint8_t bits = glyph[row];
        for (int col = 0; col < FONT5_W; ++col) {
            if ((bits & (1U << (FONT5_W - 1 - col))) == 0U) {
                continue;
            }
            const int px = origin_x + col;
            if (px < 0 || px >= MATRIX_W) {
                continue;
            }
            pixels[py * MATRIX_W + px] = bright;
        }
    }
}

static void render_text_esp(uint32_t frame, uint8_t *pixels)
{
    memset(pixels, 0, MOSAICO_LIGHTING_CTRL_2_MATRIX_PIXELS);
    static const uint8_t *const glyphs[] = {FONT5_E, FONT5_S, FONT5_P};
    const int word_w = 3 * (FONT5_W + FONT5_GAP) - FONT5_GAP;
    const int period = word_w + MATRIX_W + 4;
    const int scroll = (int)(frame / 2U) % period;
    const int origin_x = MATRIX_W - scroll;
    const int origin_y = (MATRIX_H - FONT5_H) / 2;
    for (int i = 0; i < 3; ++i) {
        blit_font5(glyphs[i], origin_x + i * (FONT5_W + FONT5_GAP), origin_y, 255, pixels);
    }
}

static void stamp_at(uint8_t *pixels, int x, int y, uint8_t value)
{
    for (int dy = 0; dy < 2; ++dy) {
        for (int dx = 0; dx < 2; ++dx) {
            const int px = x + dx;
            const int py = y + dy;
            if (px < 0 || py < 0 || px >= MATRIX_W || py >= MATRIX_H) {
                continue;
            }
            uint8_t *pixel = &pixels[py * MATRIX_W + px];
            if (value > *pixel) {
                *pixel = value;
            }
        }
    }
}

static float clampf(float value, float lo, float hi);

static void render_ball(float x, float y, const float *trail_x, const float *trail_y,
                        int trail_n, uint8_t *pixels)
{
    memset(pixels, 0, MOSAICO_LIGHTING_CTRL_2_MATRIX_PIXELS);
    static const uint8_t fade[] = {90, 40, 16};
    for (int i = trail_n - 1; i >= 0; --i) {
        const uint8_t level = (i < 3) ? fade[i] : 16;
        stamp_at(pixels, (int)(trail_x[i] + 0.5f), (int)(trail_y[i] + 0.5f), level);
    }
    stamp_at(pixels, (int)(x + 0.5f), (int)(y + 0.5f), 255);
}

static void step_ball(float *x, float *y, float *vx, float *vy, float gx, float gy)
{
    /* 2x2 sprite, so the playfield stops two pixels short of the edge. */
    const float limit = (float)(MATRIX_W - 2);
    *vx = (*vx) * 0.988f + gx * 0.00085f;
    *vy = (*vy) * 0.988f + gy * 0.00085f;
    float speed = sqrtf((*vx) * (*vx) + (*vy) * (*vy));
    const float gyro = sqrtf(gx * gx + gy * gy);
    if (speed > 1.05f) {
        const float scale = 1.05f / speed;
        *vx *= scale;
        *vy *= scale;
    } else if (speed < 0.42f && gyro < 40.0f) {
        /* Board is still: keep a readable bounce instead of dying in the corner. */
        if (speed < 0.08f) {
            *vx = 0.72f;
            *vy = 0.46f;
        } else {
            const float scale = 0.62f / speed;
            *vx *= scale;
            *vy *= scale;
        }
    }
    *x += *vx;
    *y += *vy;
    if (*x < 0.0f) {
        *x = -*x;
        *vx = fabsf(*vx);
    } else if (*x > limit) {
        *x = limit - (*x - limit);
        *vx = -fabsf(*vx);
    }
    if (*y < 0.0f) {
        *y = -*y;
        *vy = fabsf(*vy);
    } else if (*y > limit) {
        *y = limit - (*y - limit);
        *vy = -fabsf(*vy);
    }
    *x = clampf(*x, 0.0f, limit);
    *y = clampf(*y, 0.0f, limit);
}

static float clampf(float value, float lo, float hi)
{
    if (value < lo) {
        return lo;
    }
    if (value > hi) {
        return hi;
    }
    return value;
}

static void render_candle(uint32_t frame, bool lit, float lean_x, float lean_y, uint8_t *pixels)
{
    memset(pixels, 0, MOSAICO_LIGHTING_CTRL_2_MATRIX_PIXELS);
    if (!lit) {
        return;
    }
    /* Halfway between every-frame flicker and the slower 3-frame hold. */
    const uint32_t step = frame / 2U;
    const int flicker = (int)(hash8(step * 17U) % 3U);
    const float sway = ((int)(hash8(step * 9U) % 5) - 2) * 0.55f;
    lean_x = clampf(lean_x, -6.5f, 6.5f);
    lean_y = clampf(lean_y, -4.5f, 4.5f);
    const int tip = 1 + flicker;
    const int base = 14;
    const float span = (float)(base - tip);
    /* Screen rows are inverse-mapped onto the flame so a bend cannot skip a row. */
    const float denom = 1.0f - (lean_y / span);
    for (int oy = 0; oy < MATRIX_H; ++oy) {
        const float y_src = ((float)oy - lean_y * 1.05f - lean_y * (float)tip / span) / denom;
        if (y_src < (float)tip - 0.45f || y_src > (float)base + 0.45f) {
            continue;
        }
        const float t = clampf((y_src - (float)tip) / span, 0.0f, 1.0f);
        const float belly = sinf(t * 3.1415926f);
        const float half = 0.7f + 3.5f * belly * (0.50f + 0.50f * t);
        const float bend = 1.05f - t;
        const float cx = 7.5f + sway * (1.15f - t) + lean_x * bend;
        for (int x = 0; x < MATRIX_W; ++x) {
            const float dx = fabsf((x + 0.5f) - cx);
            if (dx > half) {
                continue;
            }
            const float edge = 1.0f - dx / half;
            const float along = 0.18f + 0.82f * t;
            float level = edge * edge * along;
            if (edge > 0.62f && t > 0.38f) {
                level = fmaxf(level, 0.94f);
            }
            int bright = (int)(level * 255.0f);
            if (edge < 0.42f) {
                bright -= (int)(hash8(step * 3U + (uint32_t)(oy * 16 + x)) % 36U);
            }
            if (bright > 16) {
                pixels[oy * MATRIX_W + x] = clamp_u8(bright);
            }
        }
    }
}

static void generate_pattern(pattern_t pattern, uint32_t frame, uint8_t *pixels)
{
    if (pattern == PATTERN_WAVE) {
        generate_wave(frame, pixels);
    } else if (pattern == PATTERN_TEXT_ESP) {
        render_text_esp(frame, pixels);
    }
}

static void render_strip(strip_mode_t mode, uint32_t frame,
                         mosaico_lighting_ctrl_2_rgb_t *colors)
{
    memset(colors, 0, sizeof(*colors) * EXT_LEDS);
    if (mode == STRIP_OFF) {
        return;
    }
    for (int i = 0; i < EXT_LEDS; ++i) {
        uint8_t r = 0, g = 0, b = 0;
        if (mode == STRIP_RAINBOW) {
            hsv_to_rgb((uint8_t)(frame * 3U + i * 16U), 255, 255, &r, &g, &b);
        } else if (mode == STRIP_CHASE) {
            const int head = (int)((frame / 2U) % EXT_LEDS);
            const int d = (i - head + EXT_LEDS) % EXT_LEDS;
            if (d < 4) {
                hsv_to_rgb((uint8_t)(frame * 2U), 255, (uint8_t)(255 - d * 50), &r, &g, &b);
            }
        } else if (mode == STRIP_BREATHE) {
            const uint8_t v = (uint8_t)(128 + 127 * sinf((float)frame * 0.12f));
            hsv_to_rgb(160, 200, v, &r, &g, &b);
        } else {
            r = 255;
            g = 80;
            b = 20;
        }
        colors[i] = (mosaico_lighting_ctrl_2_rgb_t){r, g, b};
    }
}

static bool open_mic(void)
{
    if (s_mic) {
        return true;
    }
    s_mic = bsp_audio_codec_microphone_init();
    if (!s_mic) {
        ESP_LOGW(TAG, "microphone init failed");
        return false;
    }
    esp_codec_dev_sample_info_t sample = {
        .sample_rate = MIC_SAMPLE_RATE,
        .bits_per_sample = 16,
        .channel = MIC_CHANNELS,
        .channel_mask = 0,
    };
    if (esp_codec_dev_open(s_mic, &sample) != ESP_CODEC_DEV_OK) {
        ESP_LOGW(TAG, "microphone open failed");
        s_mic = NULL;
        return false;
    }
    (void)esp_codec_dev_set_in_gain(s_mic, 18.0f);
    if (!s_mic_buf) {
        s_mic_buf = heap_caps_malloc(MIC_FRAME_BYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    }
    if (!s_mic_buf) {
        (void)esp_codec_dev_close(s_mic);
        s_mic = NULL;
        return false;
    }
    return true;
}

static void close_mic(void)
{
    if (s_mic) {
        (void)esp_codec_dev_close(s_mic);
        s_mic = NULL;
    }
    if (s_mic_buf) {
        heap_caps_free(s_mic_buf);
        s_mic_buf = NULL;
    }
}

static bool open_imu(void)
{
    if (s_imu_owned) {
        return true;
    }
    if (bsp_imu_init() != ESP_OK) {
        ESP_LOGW(TAG, "IMU init failed");
        return false;
    }
    const bsp_imu_config_t cfg = BSP_IMU_CONFIG_DEFAULT();
    if (bsp_imu_start(&cfg) != ESP_OK) {
        (void)bsp_imu_deinit();
        ESP_LOGW(TAG, "IMU start failed");
        return false;
    }
    s_imu_owned = true;
    return true;
}

static void close_imu(void)
{
    if (!s_imu_owned) {
        return;
    }
    (void)bsp_imu_deinit();
    s_imu_owned = false;
}

static float read_mic_rms(void)
{
    if (!s_mic || !s_mic_buf) {
        return 0.0f;
    }
    if (esp_codec_dev_read(s_mic, s_mic_buf, MIC_FRAME_BYTES) != ESP_CODEC_DEV_OK) {
        return 0.0f;
    }
    /* Peak-biased energy across both stereo channels — blow is broadband. */
    int64_t acc = 0;
    int32_t peak = 0;
    for (int i = 0; i < MIC_FRAME_SAMPLES; ++i) {
        for (int ch = 0; ch < MIC_CHANNELS; ++ch) {
            const int32_t sample = s_mic_buf[i * MIC_CHANNELS + ch];
            const int32_t abs_s = sample >= 0 ? sample : -sample;
            if (abs_s > peak) {
                peak = abs_s;
            }
            acc += (int64_t)sample * (int64_t)sample;
        }
    }
    const float rms = sqrtf((float)acc / (float)(MIC_FRAME_SAMPLES * MIC_CHANNELS));
    return fmaxf(rms, (float)peak * 0.65f);
}

static lv_obj_t *make_bri_slider(lv_obj_t *parent, int32_t x, int32_t y, int32_t w,
                                 int32_t h, int min_v, int max_v, int value,
                                 uint32_t color, lv_event_cb_t cb, void *user_data)
{
    lv_obj_t *slider = lv_slider_create(parent);
    lv_obj_set_pos(slider, x, y);
    lv_obj_set_size(slider, w, h);
    lv_obj_set_ext_click_area(slider, 18);
    lv_slider_set_range(slider, min_v, max_v);
    lv_slider_set_value(slider, value, LV_ANIM_OFF);
    lv_obj_set_style_bg_color(slider, lv_color_hex(0x1C354C), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(slider, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_radius(slider, 8, LV_PART_MAIN);
    lv_obj_set_style_bg_color(slider, lv_color_hex(color), LV_PART_INDICATOR);
    lv_obj_set_style_bg_opa(slider, LV_OPA_COVER, LV_PART_INDICATOR);
    lv_obj_set_style_radius(slider, 8, LV_PART_INDICATOR);
    lv_obj_set_style_bg_color(slider, lv_color_hex(EDU_COL_TEXT), LV_PART_KNOB);
    lv_obj_set_style_pad_all(slider, 10, LV_PART_KNOB);
    lv_obj_add_event_cb(slider, cb, LV_EVENT_VALUE_CHANGED, user_data);
    return slider;
}

static const char *pattern_hint(pattern_t pattern, bool candle_lit)
{
    switch (pattern) {
    case PATTERN_CANDLE:
        return candle_lit ? "LIT: blow mic to extinguish" : "OUT: strike/shake to light";
    case PATTERN_TEXT_ESP:
        return "SCROLL: ESP";
    case PATTERN_TEXT_LX:
        return "GYRO: ball bounces";
    default:
        return "Matrix BRI via slider";
    }
}

static void show_page(ui_page_t page)
{
    for (int i = 0; i < UI_PAGE_COUNT; ++i) {
        if (s_page_views[i]) {
            if (i == (int)page) {
                lv_obj_clear_flag(s_page_views[i], LV_OBJ_FLAG_HIDDEN);
            } else {
                lv_obj_add_flag(s_page_views[i], LV_OBJ_FLAG_HIDDEN);
            }
        }
        if (s_page_btns[i]) {
            lv_obj_set_style_bg_color(s_page_btns[i],
                lv_color_hex(i == (int)page ? EDU_COL_CYAN : EDU_COL_BTN_DARK), 0);
        }
    }
}

/* Rotate the gravity estimate with the gyro, then subtract it.
 * What remains is translation. A pure tilt moves gravity and the
 * accelerometer together, so the flame does not follow the angle. */
static void track_translation(float ax, float ay, float az,
                              float gx_dps, float gy_dps, float gz_dps, float dt,
                              float *grav_x, float *grav_y, float *grav_z, bool *seeded,
                              float *lin_x, float *lin_y)
{
    if (!*seeded) {
        *grav_x = ax;
        *grav_y = ay;
        *grav_z = az;
        *seeded = true;
        *lin_x = 0.0f;
        *lin_y = 0.0f;
        return;
    }
    float gxv = *grav_x;
    float gyv = *grav_y;
    float gzv = *grav_z;
    if (dt > 0.001f && dt < 0.25f) {
        const float wx = gx_dps * 0.017453292f;
        const float wy = gy_dps * 0.017453292f;
        const float wz = gz_dps * 0.017453292f;
        /* dg/dt = g × ω for a vector fixed in the world. */
        const float cx = gyv * wz - gzv * wy;
        const float cy = gzv * wx - gxv * wz;
        const float cz = gxv * wy - gyv * wx;
        gxv += cx * dt;
        gyv += cy * dt;
        gzv += cz * dt;
    }
    const float amag = sqrtf(ax * ax + ay * ay + az * az);
    if (amag > 0.82f && amag < 1.18f) {
        const float blend = 0.04f;
        gxv = gxv * (1.0f - blend) + ax * blend;
        gyv = gyv * (1.0f - blend) + ay * blend;
        gzv = gzv * (1.0f - blend) + az * blend;
    }
    *grav_x = gxv;
    *grav_y = gyv;
    *grav_z = gzv;
    float lx = ax - gxv;
    float ly = ay - gyv;
    if (fabsf(lx) < 0.08f) {
        lx = 0.0f;
    }
    if (fabsf(ly) < 0.08f) {
        ly = 0.0f;
    }
    *lin_x = lx;
    *lin_y = ly;
}

static esp_err_t close_driver(void)
{
    if (!s_handle) return ESP_OK;
    esp_err_t ret = mosaico_lighting_ctrl_2_close(s_handle);
    if (ret == ESP_OK) s_handle = NULL;
    return ret;
}

static void worker_task(void *arg)
{
    (void)arg;
    float quiet_ema = BLOW_QUIET_INIT;
    float lean_x = 0.0f;
    float lean_y = 0.0f;
    float lean_vx = 0.0f;
    float lean_vy = 0.0f;
    float grav_x = 0.0f;
    float grav_y = 0.0f;
    float grav_z = 1.0f;
    bool grav_seeded = false;
    TickType_t grav_tick = 0;
    float blow_lean = 0.0f;
    float ball_x = 2.0f;
    float ball_y = 3.0f;
    float ball_vx = 0.72f;
    float ball_vy = 0.46f;
    float ball_tx[3] = {2.0f, 2.0f, 2.0f};
    float ball_ty[3] = {3.0f, 3.0f, 3.0f};
    int blow_hold = 0;
    int match_hold = 0;
    bool match_cool_active = false;
    TickType_t match_cool_start = 0;
    TickType_t match_cool_ticks = 0;
    bool sensors_ready = false;
    mosaico_lighting_ctrl_2_rgb_t strip_colors[EXT_LEDS];
    uint8_t pixels[sizeof(s_snap.pixels)];

    while (s_running) {
        if (s_req_clear) {
            s_req_clear = false;
            xSemaphoreTake(s_lock, portMAX_DELAY);
            memset(s_snap.pixels, 0, sizeof(s_snap.pixels));
            s_snap.pattern = PATTERN_PAINT;
            s_snap.candle_lit = false;
            snprintf(s_snap.hint, sizeof(s_snap.hint), "%s", pattern_hint(PATTERN_PAINT, false));
            s_matrix_dirty = true;
            xSemaphoreGive(s_lock);
        }
        const int req_pattern = s_req_pattern;
        if (req_pattern >= 0) {
            s_req_pattern = -1;
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_snap.pattern = (pattern_t)req_pattern;
            if (s_snap.pattern == PATTERN_CANDLE) {
                s_snap.candle_lit = true;
            }
            snprintf(s_snap.hint, sizeof(s_snap.hint), "%s",
                     pattern_hint(s_snap.pattern, s_snap.candle_lit));
            s_matrix_dirty = true;
            xSemaphoreGive(s_lock);
        }
        const int req_strip_mode = s_req_strip_mode;
        if (req_strip_mode >= 0) {
            s_req_strip_mode = -1;
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_snap.strip_mode = (strip_mode_t)req_strip_mode;
            s_strip_dirty = true;
            xSemaphoreGive(s_lock);
        }

        xSemaphoreTake(s_lock, portMAX_DELAY);
        pattern_t pattern = s_snap.pattern;
        strip_mode_t strip_mode = s_snap.strip_mode;
        const uint32_t frame = s_snap.frame++;
        bool candle_lit = s_snap.candle_lit;
        const uint8_t gcc = s_snap.gcc;
        const uint8_t strip_bri = s_snap.strip_bri;
        const uint8_t pwm_bri = s_snap.pwm_bri;
        const uint8_t p0 = s_snap.pwm[0];
        const uint8_t p1 = s_snap.pwm[1];
        const uint8_t p2 = s_snap.pwm[2];
        bool matrix_dirty = s_matrix_dirty;
        bool ctrl_dirty = s_ctrl_dirty;
        bool strip_dirty = s_strip_dirty;
        s_matrix_dirty = false;
        s_ctrl_dirty = false;
        s_strip_dirty = false;
        if (pattern == PATTERN_PAINT) {
            memcpy(pixels, s_snap.pixels, sizeof(pixels));
        }
        xSemaphoreGive(s_lock);

        if (pattern == PATTERN_CANDLE && !sensors_ready) {
            const bool mic_ok = open_mic();
            const bool imu_ok = open_imu();
            sensors_ready = true;
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_snap.mic_ok = mic_ok;
            s_snap.imu_ok = imu_ok;
            xSemaphoreGive(s_lock);
            vTaskDelay(pdMS_TO_TICKS(80));
        } else if (pattern == PATTERN_TEXT_LX && !s_imu_owned) {
            const bool imu_ok = open_imu();
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_snap.imu_ok = imu_ok;
            xSemaphoreGive(s_lock);
        }

        float mic_rms = 0.0f;
        float gyro_mag = 0.0f;
        bool match_hit = false;
        bool blow_hit = false;

        if (pattern == PATTERN_CANDLE) {
            mic_rms = read_mic_rms();
            /* Baseline tracks only quiet audio. A blow (hundreds -> tens of thousands)
             * must not drag the baseline up, or the delta disappears mid-ramp. */
            if (mic_rms <= BLOW_QUIET_CAP && mic_rms < quiet_ema * 1.8f) {
                quiet_ema = quiet_ema * 0.90f + mic_rms * 0.10f;
            } else if (mic_rms < quiet_ema) {
                quiet_ema = quiet_ema * 0.70f + mic_rms * 0.30f;
            }
            const float ratio = (quiet_ema > 1.0f) ? (mic_rms / quiet_ema) : mic_rms;
            const bool blow_loud =
                (mic_rms >= BLOW_ABS_MIN) && (ratio >= BLOW_RATIO_MIN);
            if ((frame % 12U) == 0U || mic_rms >= 2000.0f) {
                ESP_LOGD(TAG, "MIC rms=%.0f quiet=%.0f ratio=%.1f lit=%d loud=%d",
                         mic_rms, quiet_ema, ratio, (int)candle_lit, (int)blow_loud);
            }
            if (candle_lit && blow_loud) {
                ++blow_hold;
            } else {
                blow_hold = 0;
            }
            if (blow_hold >= BLOW_HOLD_FRAMES) {
                blow_hit = true;
                blow_hold = 0;
                ESP_LOGI(TAG, "BLOW rms=%.0f quiet=%.0f", mic_rms, quiet_ema);
            }

            float gx = 0, gy = 0, gz = 0;
            if (s_imu_owned && bsp_imu_get_gyro(&gx, &gy, &gz) == ESP_OK) {
                gyro_mag = sqrtf(gx * gx + gy * gy + gz * gz);
                const TickType_t now = xTaskGetTickCount();
                if (match_cool_active && (TickType_t)(now - match_cool_start) >= match_cool_ticks) {
                    match_cool_active = false;
                }
                if (!candle_lit && gyro_mag >= MATCH_GYRO_DPS) {
                    ++match_hold;
                } else {
                    match_hold = 0;
                }
                if (match_hold >= MATCH_HOLD_FRAMES && !match_cool_active) {
                    match_hit = true;
                    match_hold = 0;
                    match_cool_active = true;
                    match_cool_start = now;
                    match_cool_ticks = pdMS_TO_TICKS(MATCH_COOLDOWN_MS);
                    ESP_LOGI(TAG, "MATCH gyro=%.0f dps", gyro_mag);
                } else if ((frame % 20U) == 0U || gyro_mag >= 150.0f) {
                    ESP_LOGD(TAG, "IMU gyro=%.0f dps lit=%d", gyro_mag, (int)candle_lit);
                }
            } else if ((frame % 30U) == 0U) {
                ESP_LOGD(TAG, "IMU unread owned=%d", (int)s_imu_owned);
            }
            float ax = 0, ay = 0, az = 0;
            if (s_imu_owned && bsp_imu_get_accel(&ax, &ay, &az) == ESP_OK) {
                const TickType_t now = xTaskGetTickCount();
                const float dt = grav_seeded
                    ? (float)(now - grav_tick) / (float)configTICK_RATE_HZ : 0.0f;
                grav_tick = now;
                float lin_x = 0.0f;
                float lin_y = 0.0f;
                track_translation(ax, ay, az, gx, gy, gz, dt,
                                  &grav_x, &grav_y, &grav_z, &grav_seeded,
                                  &lin_x, &lin_y);
                if (candle_lit) {
                    /* Flame lags a shove. Tilt is already removed with gravity. */
                    lean_vx += -lin_x * 0.55f;
                    lean_vy += -lin_y * 0.45f;
                    lean_vx += -lean_x * 0.015f;
                    lean_vy += -lean_y * 0.015f;
                    lean_vx *= 0.958f;
                    lean_vy *= 0.958f;
                    lean_x = clampf(lean_x + lean_vx, -6.5f, 6.5f);
                    lean_y = clampf(lean_y + lean_vy, -4.5f, 4.5f);
                    if ((frame % 12U) == 0U || fabsf(lin_x) > 0.20f || fabsf(lin_y) > 0.20f) {
                        ESP_LOGD(TAG, "LIN %.2f,%.2f grav %.2f,%.2f,%.2f lean %.1f,%.1f",
                                 lin_x, lin_y, grav_x, grav_y, grav_z, lean_x, lean_y);
                    }
                }
            }
            if (candle_lit && !blow_loud && mic_rms >= 2200.0f) {
                float push = (mic_rms - 2200.0f) / 1600.0f;
                if (push > 3.6f) {
                    push = 3.6f;
                }
                blow_lean = blow_lean * 0.55f + push * 0.45f;
            } else {
                blow_lean *= 0.68f;
            }
            if (!candle_lit) {
                lean_x *= 0.4f;
                lean_y *= 0.4f;
                lean_vx *= 0.4f;
                lean_vy *= 0.4f;
                blow_lean *= 0.4f;
            }
        } else {
            blow_hold = 0;
            match_hold = 0;
            grav_seeded = false;
            lean_x *= 0.5f;
            lean_y *= 0.5f;
            lean_vx *= 0.5f;
            lean_vy *= 0.5f;
            blow_lean *= 0.5f;
        }

        if (blow_hit) {
            candle_lit = false;
            match_hold = 0;
            match_cool_active = true;
            match_cool_start = xTaskGetTickCount();
            match_cool_ticks = pdMS_TO_TICKS(MATCH_AFTER_BLOW_MS);
        } else if (match_hit) {
            candle_lit = true;
        }

        if (pattern == PATTERN_CANDLE) {
            render_candle(frame, candle_lit, lean_x + blow_lean, lean_y, pixels);
            matrix_dirty = true;
        } else if (pattern == PATTERN_TEXT_LX) {
            float gx = 0.0f;
            float gy = 0.0f;
            float gz = 0.0f;
            if (s_imu_owned) {
                (void)bsp_imu_get_gyro(&gx, &gy, &gz);
            }
            (void)gz;
            ball_tx[2] = ball_tx[1];
            ball_ty[2] = ball_ty[1];
            ball_tx[1] = ball_tx[0];
            ball_ty[1] = ball_ty[0];
            ball_tx[0] = ball_x;
            ball_ty[0] = ball_y;
            /* On this board, gyro X is the screen's vertical axis. */
            step_ball(&ball_x, &ball_y, &ball_vx, &ball_vy, gy, gx);
            render_ball(ball_x, ball_y, ball_tx, ball_ty, 3, pixels);
            matrix_dirty = true;
        } else if (pattern != PATTERN_PAINT) {
            generate_pattern(pattern, frame, pixels);
            matrix_dirty = true;
        }

        if (strip_mode != STRIP_OFF || strip_dirty) {
            render_strip(strip_mode, frame, strip_colors);
            strip_dirty = true;
        }

        esp_err_t ret = ESP_OK;
        if (matrix_dirty) {
            ret = mosaico_lighting_ctrl_2_matrix_write(s_handle, pixels, sizeof(pixels));
        }
        if (ctrl_dirty) {
            if (mosaico_lighting_ctrl_2_set_global_current(s_handle, gcc) != ESP_OK) {
                ret = ESP_FAIL;
            }
            if (mosaico_lighting_ctrl_2_set_ext_strip_brightness(s_handle, strip_bri) != ESP_OK) {
                ret = ESP_FAIL;
            }
            if (mosaico_lighting_ctrl_2_pwm_set_rgb(s_handle,
                                                    scale_duty(p0, pwm_bri),
                                                    scale_duty(p1, pwm_bri),
                                                    scale_duty(p2, pwm_bri)) != ESP_OK) {
                ret = ESP_FAIL;
            }
        }
        if (strip_dirty) {
            if (mosaico_lighting_ctrl_2_set_ext_strip_brightness(s_handle, strip_bri) != ESP_OK) {
                ret = ESP_FAIL;
            }
            const esp_err_t strip_ret = (strip_mode == STRIP_OFF)
                ? mosaico_lighting_ctrl_2_ext_strip_clear(s_handle)
                : mosaico_lighting_ctrl_2_ext_strip_write(s_handle, strip_colors, EXT_LEDS);
            if (strip_ret != ESP_OK) {
                ret = ESP_FAIL;
            }
        }

        int vbat_mv = -1;
        if ((frame % 8U) == 0U) {
            int mv = 0;
            if (mosaico_lighting_ctrl_2_read_vbat_mv(s_handle, &mv) == ESP_OK) {
                vbat_mv = mv;
            }
        }

        xSemaphoreTake(s_lock, portMAX_DELAY);
        if (s_snap.pattern == pattern) {
            if (pattern == PATTERN_CANDLE) {
                memcpy(s_snap.pixels, pixels, sizeof(pixels));
                s_snap.candle_lit = candle_lit;
                s_snap.mic_rms = mic_rms;
                s_snap.mic_quiet = quiet_ema;
                s_snap.gyro_dps = gyro_mag;
                if (blow_hit) {
                    snprintf(s_snap.hint, sizeof(s_snap.hint), "BLOWN OUT");
                } else if (match_hit) {
                    snprintf(s_snap.hint, sizeof(s_snap.hint), "MATCH LIT");
                } else {
                    snprintf(s_snap.hint, sizeof(s_snap.hint), "%s",
                             pattern_hint(PATTERN_CANDLE, candle_lit));
                }
            } else if (pattern != PATTERN_PAINT) {
                memcpy(s_snap.pixels, pixels, sizeof(pixels));
            }
        }
        if (vbat_mv >= 0) {
            s_snap.vbat_mv = vbat_mv;
            s_snap.side_present = vbat_mv >= VBAT_SIDE_PRESENT_MV;
        }
        s_snap.last_error = ret;
        xSemaphoreGive(s_lock);

        const int delay_ms = (pattern == PATTERN_TEXT_LX) ? 12 :
                             (pattern == PATTERN_CANDLE) ? 22 :
                             (strip_mode != STRIP_OFF) ? 35 :
                             (pattern == PATTERN_PAINT) ? 50 :
                             (pattern == PATTERN_WAVE) ? 70 : 45;
        vTaskDelay(pdMS_TO_TICKS(delay_ms));
    }

    close_mic();
    close_imu();
    if (s_handle) {
        (void)mosaico_lighting_ctrl_2_matrix_clear(s_handle);
        (void)mosaico_lighting_ctrl_2_ext_strip_clear(s_handle);
        (void)mosaico_lighting_ctrl_2_pwm_set_rgb(s_handle, 0, 0, 0);
        (void)edu_close_driver(close_driver);
    }
    xSemaphoreGive(s_done);
    vTaskDelete(NULL);
}

static void on_cell(lv_event_t *event)
{
    const unsigned index = (unsigned)(uintptr_t)lv_event_get_user_data(event);
    if (index >= MOSAICO_LIGHTING_CTRL_2_MATRIX_PIXELS) {
        return;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_snap.pattern = PATTERN_PAINT;
    const uint8_t old = s_snap.pixels[index];
    s_snap.pixels[index] = old == 0 ? 255 : (old > 170 ? 96 : 0);
    snprintf(s_snap.hint, sizeof(s_snap.hint), "%s", pattern_hint(PATTERN_PAINT, false));
    s_matrix_dirty = true;
    xSemaphoreGive(s_lock);
}

static void on_pattern(lv_event_t *event)
{
    s_req_pattern = (int)(intptr_t)lv_event_get_user_data(event);
}

static void on_strip_mode(lv_event_t *event)
{
    s_req_strip_mode = (int)(intptr_t)lv_event_get_user_data(event);
}

static void on_page(lv_event_t *event)
{
    const ui_page_t page = (ui_page_t)(intptr_t)lv_event_get_user_data(event);
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_snap.page = page;
    xSemaphoreGive(s_lock);
    show_page(page);
}

static void on_clear(lv_event_t *event)
{
    (void)event;
    s_req_clear = true;
}

static void on_gcc_slider(lv_event_t *event)
{
    (void)event;
    int gcc = lv_slider_get_value(s_gcc_slider);
    if (gcc < 1) {
        gcc = 1;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_snap.gcc = (uint8_t)gcc;
    s_ctrl_dirty = true;
    s_matrix_dirty = true;
    xSemaphoreGive(s_lock);
}

static void on_strip_bri_slider(lv_event_t *event)
{
    (void)event;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_snap.strip_bri = (uint8_t)lv_slider_get_value(s_strip_bri_slider);
    s_ctrl_dirty = true;
    s_strip_dirty = true;
    xSemaphoreGive(s_lock);
}

static void on_pwm_bri_slider(lv_event_t *event)
{
    (void)event;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_snap.pwm_bri = (uint8_t)lv_slider_get_value(s_pwm_bri_slider);
    s_ctrl_dirty = true;
    xSemaphoreGive(s_lock);
}

static void on_pwm(lv_event_t *event)
{
    const unsigned channel = (unsigned)(uintptr_t)lv_event_get_user_data(event);
    if (channel >= 3) {
        return;
    }
    const int value = lv_slider_get_value(lv_event_get_target(event));
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_snap.pwm[channel] = (uint8_t)value;
    s_ctrl_dirty = true;
    xSemaphoreGive(s_lock);
}

static void ui_timer_cb(lv_timer_t *timer)
{
    (void)timer;
    lighting_snapshot_t snap;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    snap = s_snap;
    xSemaphoreGive(s_lock);

    for (int i = 0; i < UI_PAGE_COUNT; ++i) {
        lv_obj_set_style_bg_color(s_page_btns[i],
            lv_color_hex(snap.page == i ? EDU_COL_CYAN : EDU_COL_BTN_DARK), 0);
    }

    if (!lv_obj_has_flag(s_page_views[UI_PAGE_MATRIX], LV_OBJ_FLAG_HIDDEN)) {
        for (unsigned i = 0; i < MOSAICO_LIGHTING_CTRL_2_MATRIX_PIXELS; ++i) {
            const uint8_t value = snap.pixels[i];
            uint32_t color = 0x091722;
            if (value > 0) {
                if (snap.pattern == PATTERN_CANDLE) {
                    color = value < 70 ? 0x4A1808 :
                            value < 140 ? 0xC44610 :
                            value < 210 ? 0xFF9A20 : 0xFFF1A8;
                } else if (snap.pattern == PATTERN_TEXT_ESP ||
                           snap.pattern == PATTERN_TEXT_LX) {
                    color = EDU_COL_CYAN;
                } else {
                    color = value < 128 ? 0x175170 : EDU_COL_CYAN;
                }
            }
            lv_obj_set_style_bg_color(s_cells[i], lv_color_hex(color), 0);
        }
        for (int i = 0; i < PATTERN_COUNT; ++i) {
            lv_obj_set_style_bg_color(s_pattern_btns[i],
                lv_color_hex(snap.pattern == i ? EDU_COL_CYAN : EDU_COL_BTN_DARK), 0);
        }
        char text[48];
        snprintf(text, sizeof(text), "MATRIX BRI %u / 64", snap.gcc);
        lv_label_set_text(s_gcc_lbl, text);
        if (s_gcc_slider && !lv_obj_has_state(s_gcc_slider, LV_STATE_PRESSED)) {
            lv_slider_set_value(s_gcc_slider, snap.gcc, LV_ANIM_OFF);
        }
    }

    if (!lv_obj_has_flag(s_page_views[UI_PAGE_STRIP], LV_OBJ_FLAG_HIDDEN)) {
        for (int i = 0; i < STRIP_MODE_COUNT; ++i) {
            lv_obj_set_style_bg_color(s_strip_mode_btns[i],
                lv_color_hex(snap.strip_mode == i ? EDU_COL_CYAN : EDU_COL_BTN_DARK), 0);
        }
        char text[48];
        snprintf(text, sizeof(text), "STRIP BRI %u / 255", snap.strip_bri);
        lv_label_set_text(s_strip_bri_lbl, text);
        if (s_strip_bri_slider && !lv_obj_has_state(s_strip_bri_slider, LV_STATE_PRESSED)) {
            lv_slider_set_value(s_strip_bri_slider, snap.strip_bri, LV_ANIM_OFF);
        }
        uint32_t preview = 0x091722;
        if (snap.strip_mode == STRIP_RAINBOW) {
            preview = EDU_COL_PURPLE;
        } else if (snap.strip_mode == STRIP_CHASE) {
            preview = EDU_COL_CYAN;
        } else if (snap.strip_mode == STRIP_BREATHE) {
            preview = EDU_COL_GREEN;
        } else if (snap.strip_mode == STRIP_SOLID) {
            preview = EDU_COL_AMBER;
        }
        lv_obj_set_style_bg_color(s_strip_preview, lv_color_hex(preview), 0);
    }

    if (!lv_obj_has_flag(s_page_views[UI_PAGE_PWM], LV_OBJ_FLAG_HIDDEN)) {
        char text[48];
        snprintf(text, sizeof(text), "PWM BRI %u / 255", snap.pwm_bri);
        lv_label_set_text(s_pwm_bri_lbl, text);
        if (s_pwm_bri_slider && !lv_obj_has_state(s_pwm_bri_slider, LV_STATE_PRESSED)) {
            lv_slider_set_value(s_pwm_bri_slider, snap.pwm_bri, LV_ANIM_OFF);
        }
        for (int i = 0; i < 3; ++i) {
            snprintf(text, sizeof(text), "CH%d  %3u", i, snap.pwm[i]);
            lv_label_set_text(s_pwm_lbl[i], text);
            if (!lv_obj_has_state(s_pwm_sliders[i], LV_STATE_PRESSED)) {
                lv_slider_set_value(s_pwm_sliders[i], snap.pwm[i], LV_ANIM_OFF);
            }
        }
    }

    char text[80];
    if (snap.page == UI_PAGE_MATRIX && snap.pattern == PATTERN_CANDLE) {
        snprintf(text, sizeof(text), "%s mic=%.0f q=%.0f %s%s",
                 snap.candle_lit ? "CANDLE LIT" : "CANDLE OUT",
                 snap.mic_rms, snap.mic_quiet,
                 snap.mic_ok ? "" : "MIC? ",
                 snap.imu_ok ? "" : "IMU?");
        lv_label_set_text(s_status_lbl, text);
        lv_obj_set_style_text_color(s_status_lbl,
            lv_color_hex(snap.candle_lit ? EDU_COL_AMBER : EDU_COL_MUTED), 0);
    } else if (snap.page == UI_PAGE_STRIP) {
        static const char *const strip_names[] = {
            "STRIP OFF", "RAINBOW", "CHASE", "BREATHE", "SOLID"
        };
        lv_label_set_text(s_status_lbl, strip_names[snap.strip_mode]);
        lv_obj_set_style_text_color(s_status_lbl, lv_color_hex(EDU_COL_CYAN), 0);
    } else if (snap.page == UI_PAGE_PWM) {
        lv_label_set_text(s_status_lbl, "J601 MOSFET PWM0/1/2");
        lv_obj_set_style_text_color(s_status_lbl, lv_color_hex(EDU_COL_AMBER), 0);
    } else {
        lv_label_set_text(s_status_lbl,
            snap.last_error == ESP_OK ? "HTR3229 0x34 + 0x37  ONLINE" : "DRIVER I/O ERROR");
        lv_obj_set_style_text_color(s_status_lbl,
            lv_color_hex(snap.last_error == ESP_OK ? EDU_COL_GREEN : EDU_COL_CORAL), 0);
    }
    lv_label_set_text(s_hint_lbl, snap.hint);

    snprintf(text, sizeof(text), "VBAT %d.%02dV  SIDE %s",
             snap.vbat_mv / 1000, (snap.vbat_mv % 1000) / 10,
             snap.side_present ? "IN" : "--");
    lv_label_set_text(s_vbat_lbl, text);
    lv_obj_set_style_text_color(s_vbat_lbl,
        lv_color_hex(snap.side_present ? EDU_COL_GREEN : EDU_COL_MUTED), 0);
}

static void build_matrix_page(lv_obj_t *page)
{
    lv_obj_t *paint = edu_ui_make_card(page, 0, 0, 250, 250);
    edu_ui_make_label(paint, "16 x 16 MATRIX", EDU_COL_MUTED, &lv_font_montserrat_12);
    for (unsigned y = 0; y < MATRIX_H; ++y) {
        for (unsigned x = 0; x < MATRIX_W; ++x) {
            const unsigned index = y * MATRIX_W + x;
            lv_obj_t *cell = lv_obj_create(paint);
            lv_obj_remove_style_all(cell);
            lv_obj_set_pos(cell, 1 + x * CELL_PITCH, 22 + y * CELL_PITCH);
            lv_obj_set_size(cell, CELL_SIZE, CELL_SIZE);
            lv_obj_set_style_radius(cell, 2, 0);
            lv_obj_set_style_bg_opa(cell, LV_OPA_COVER, 0);
            lv_obj_set_style_bg_color(cell, lv_color_hex(0x091722), 0);
            lv_obj_set_style_bg_color(cell, lv_color_hex(EDU_COL_CYAN), LV_STATE_PRESSED);
            lv_obj_add_flag(cell, LV_OBJ_FLAG_CLICKABLE);
            lv_obj_add_event_cb(cell, on_cell, LV_EVENT_CLICKED, (void *)(uintptr_t)index);
            s_cells[index] = cell;
        }
    }

    lv_obj_t *bri = edu_ui_make_card(page, 262, 0, 186, 250);
    edu_ui_make_label(bri, "MATRIX BRIGHTNESS", EDU_COL_MUTED, &lv_font_montserrat_12);
    s_gcc_lbl = edu_ui_make_label(bri, "MATRIX BRI 64 / 64", EDU_COL_TEXT,
                                  &lv_font_montserrat_14);
    lv_obj_set_pos(s_gcc_lbl, 0, 28);
    s_gcc_slider = make_bri_slider(bri, 48, 64, 28, 160, 1, 64, 64,
                                   EDU_COL_AMBER, on_gcc_slider, NULL);

    lv_obj_t *modes = edu_ui_make_card(page, 0, 256, 448, 112);
    edu_ui_make_label(modes, "MATRIX MODE", EDU_COL_MUTED, &lv_font_montserrat_12);
    static const char *const names[] = {"PAINT", "WAVE", "ESP", "BALL", "CANDLE"};
    for (int i = 0; i < PATTERN_COUNT; ++i) {
        s_pattern_btns[i] = edu_ui_make_btn(modes, names[i], EDU_COL_BTN_DARK,
                                            i * 86, 18, 80, 32,
                                            on_pattern, (void *)(intptr_t)i, NULL);
    }
    edu_ui_make_btn(modes, "CLEAR MATRIX", EDU_COL_CORAL, 0, 56, 424, 30,
                    on_clear, NULL, NULL);
}

static void build_strip_page(lv_obj_t *page)
{
    lv_obj_t *card = edu_ui_make_card(page, 0, 0, 448, 368);
    edu_ui_make_label(card, "EXTERNAL WS2812  J1", EDU_COL_MUTED, &lv_font_montserrat_12);
    s_strip_preview = lv_obj_create(card);
    lv_obj_remove_style_all(s_strip_preview);
    lv_obj_set_pos(s_strip_preview, 0, 28);
    lv_obj_set_size(s_strip_preview, 424, 56);
    lv_obj_set_style_radius(s_strip_preview, 8, 0);
    lv_obj_set_style_bg_opa(s_strip_preview, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_color(s_strip_preview, lv_color_hex(0x091722), 0);

    lv_obj_t *bri_lbl = edu_ui_make_label(card, "STRIP BRIGHTNESS", EDU_COL_MUTED,
                                          &lv_font_montserrat_12);
    lv_obj_set_pos(bri_lbl, 0, 100);
    s_strip_bri_lbl = edu_ui_make_label(card, "STRIP BRI 180 / 255", EDU_COL_TEXT,
                                        &lv_font_montserrat_16);
    lv_obj_set_pos(s_strip_bri_lbl, 0, 122);
    s_strip_bri_slider = make_bri_slider(card, 0, 156, 424, 28, 0, 255, 180,
                                         EDU_COL_CYAN, on_strip_bri_slider, NULL);

    lv_obj_t *fx_lbl = edu_ui_make_label(card, "EFFECT", EDU_COL_MUTED, &lv_font_montserrat_12);
    lv_obj_set_pos(fx_lbl, 0, 204);
    static const char *const names[] = {"OFF", "RAINBOW", "CHASE", "BREATHE", "SOLID"};
    for (int i = 0; i < STRIP_MODE_COUNT; ++i) {
        const int row = i / 3;
        const int col = i % 3;
        s_strip_mode_btns[i] = edu_ui_make_btn(card, names[i], EDU_COL_BTN_DARK,
                                               col * 142, 226 + row * 54, 132, 48,
                                               on_strip_mode, (void *)(intptr_t)i, NULL);
    }
}

static void build_pwm_page(lv_obj_t *page)
{
    lv_obj_t *card = edu_ui_make_card(page, 0, 0, 448, 368);
    edu_ui_make_label(card, "J601 MOSFET PWM", EDU_COL_MUTED, &lv_font_montserrat_12);

    s_pwm_bri_lbl = edu_ui_make_label(card, "PWM BRI 200 / 255", EDU_COL_TEXT,
                                      &lv_font_montserrat_16);
    lv_obj_set_pos(s_pwm_bri_lbl, 0, 28);
    s_pwm_bri_slider = make_bri_slider(card, 0, 58, 424, 28, 0, 255, 200,
                                       EDU_COL_AMBER, on_pwm_bri_slider, NULL);

    static const uint32_t slider_colors[] = {EDU_COL_CORAL, EDU_COL_GREEN, EDU_COL_CYAN};
    for (int i = 0; i < 3; ++i) {
        s_pwm_lbl[i] = edu_ui_make_label(card, i == 0 ? "CH0    0" :
                                               i == 1 ? "CH1    0" : "CH2    0",
                                         EDU_COL_TEXT, &lv_font_montserrat_14);
        lv_obj_set_pos(s_pwm_lbl[i], 0, 108 + i * 78);
        s_pwm_sliders[i] = make_bri_slider(card, 0, 136 + i * 78, 424, 28, 0, 255, 0,
                                           slider_colors[i], on_pwm, (void *)(uintptr_t)i);
    }
}

esp_err_t edu_mod_lighting_ctrl_2_start(mosaico_module_mgr_slot_t slot, lv_obj_t *parent)
{
    if (s_running || !parent) {
        return ESP_ERR_INVALID_STATE;
    }
    if (!s_lock) {
        s_lock = xSemaphoreCreateMutex();
    }
    if (!s_done) {
        s_done = xSemaphoreCreateBinary();
    }
    if (!s_lock || !s_done) {
        return ESP_ERR_NO_MEM;
    }

    mosaico_lighting_ctrl_2_config_t cfg = MOSAICO_LIGHTING_CTRL_2_DEFAULT_CONFIG();
    cfg.slot = slot;
    cfg.discovery_timeout_ms = 500;
    cfg.global_current = 64;
    cfg.enable_pwm = true;
    cfg.enable_vbat_adc = true;
    cfg.ext_strip_leds = EXT_LEDS;
    cfg.ext_strip_brightness = 180;
    esp_err_t ret = mosaico_lighting_ctrl_2_open(&cfg, &s_handle);
    if (ret != ESP_OK) {
        return ret;
    }

    memset(&s_snap, 0, sizeof(s_snap));
    s_snap.gcc = 64;
    s_snap.strip_bri = 180;
    s_snap.pwm_bri = 200;
    s_snap.pattern = PATTERN_PAINT;
    s_snap.strip_mode = STRIP_OFF;
    s_snap.page = UI_PAGE_MATRIX;
    s_snap.candle_lit = false;
    s_snap.last_error = ESP_OK;
    snprintf(s_snap.hint, sizeof(s_snap.hint), "%s", pattern_hint(PATTERN_PAINT, false));

    s_root = parent;
    edu_ui_add_back_btn(parent);
    lv_obj_t *title = edu_ui_make_label(parent, "LIGHTING 2", EDU_COL_TEXT,
                                         &lv_font_montserrat_20);
    lv_obj_set_pos(title, 96, 16);

    static const char *const page_names[] = {"MATRIX", "STRIP", "PWM"};
    for (int i = 0; i < UI_PAGE_COUNT; ++i) {
        s_page_btns[i] = edu_ui_make_btn(parent, page_names[i],
                                         i == 0 ? EDU_COL_CYAN : EDU_COL_BTN_DARK,
                                         16 + i * 118, 54, 110, 36,
                                         on_page, (void *)(intptr_t)i, NULL);
        s_page_views[i] = lv_obj_create(parent);
        lv_obj_remove_style_all(s_page_views[i]);
        lv_obj_set_pos(s_page_views[i], 16, 100);
        lv_obj_set_size(s_page_views[i], 448, 368);
        lv_obj_set_style_bg_opa(s_page_views[i], LV_OPA_TRANSP, 0);
        if (i != 0) {
            lv_obj_add_flag(s_page_views[i], LV_OBJ_FLAG_HIDDEN);
        }
    }
    build_matrix_page(s_page_views[UI_PAGE_MATRIX]);
    build_strip_page(s_page_views[UI_PAGE_STRIP]);
    build_pwm_page(s_page_views[UI_PAGE_PWM]);

    s_status_lbl = edu_ui_make_label(parent, "HTR3229 ONLINE", EDU_COL_GREEN,
                                     &lv_font_montserrat_12);
    lv_obj_set_pos(s_status_lbl, 250, 16);
    lv_obj_set_width(s_status_lbl, 214);
    lv_label_set_long_mode(s_status_lbl, LV_LABEL_LONG_SCROLL_CIRCULAR);
    s_hint_lbl = edu_ui_make_label(parent, s_snap.hint, EDU_COL_MUTED,
                                   &lv_font_montserrat_12);
    lv_obj_set_pos(s_hint_lbl, 250, 32);
    lv_obj_set_width(s_hint_lbl, 214);
    s_vbat_lbl = edu_ui_make_label(parent, "VBAT 0.00V  SIDE --", EDU_COL_MUTED,
                                   &lv_font_montserrat_12);
    lv_obj_set_pos(s_vbat_lbl, 16, 458);
    lv_obj_set_width(s_vbat_lbl, 448);

    s_req_clear = false;
    s_req_pattern = -1;
    s_req_strip_mode = -1;
    s_matrix_dirty = true;
    s_ctrl_dirty = true;
    s_strip_dirty = true;
    s_running = true;
    if (xTaskCreate(worker_task, "edu_light2", 10240, NULL, 5, NULL) != pdPASS) {
        s_running = false;
        (void)edu_close_driver(close_driver);
        return ESP_ERR_NO_MEM;
    }
    s_ui_timer = lv_timer_create(ui_timer_cb, 80, NULL);
    return ESP_OK;
}

void edu_mod_lighting_ctrl_2_stop(void)
{
    if (s_ui_timer) {
        lv_timer_delete(s_ui_timer);
        s_ui_timer = NULL;
    }
    if (s_running) {
        s_running = false;
        xSemaphoreTake(s_done, portMAX_DELAY);
    }
    s_root = NULL;
}

esp_err_t mod_lighting_ctrl_2_start(mosaico_module_mgr_slot_t slot, lv_obj_t *parent)
{
    return edu_mod_lighting_ctrl_2_start(slot, parent);
}

void mod_lighting_ctrl_2_stop(void)
{
    edu_mod_lighting_ctrl_2_stop();
}
