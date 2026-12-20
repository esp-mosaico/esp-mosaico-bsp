/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: CC0-1.0
 */

#include <math.h>
#include <stdbool.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "edu_kit_common.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "mosaico_module_touch_exp.h"

#define COL_CARD       0x112436
#define COL_BORDER     0x1E3A54
#define COL_TEXT       0xF2F6FA
#define COL_MUTED      0x8AA0B4
#define COL_CYAN       0x3CC8FF
#define COL_GREEN      0x3AD29F
#define COL_AMBER      0xF5B041
#define COL_CORAL      0xFF647C
#define COL_PURPLE     0x9B7BFF
#define COL_BTN_DARK   0x1A334A

#define PAD_COUNT                 8
#define SAMPLE_RATE               24000
#define CHUNK_FRAMES              160
#define SINE_TABLE_SIZE           512
#define ROOT_MIDI_MIN             48
#define ROOT_MIDI_MAX             72
#define ROOT_MIDI_DEFAULT         60
#define MOUSE_CURSOR_W            24
#define MOUSE_CURSOR_H            30
#define MOUSE_MAX_X               (480 - MOUSE_CURSOR_W)
#define MOUSE_MAX_Y               (480 - MOUSE_CURSOR_H)
#define MOUSE_DOUBLE_CLICK_MS      360U
#define MOUSE_RELEASE_DEBOUNCE_MS  12U
#define MOUSE_CONTACT_SETTLE_MS    16U
#define MOUSE_POSITION_Q_BITS      8
#define MOUSE_POSITION_FILTER_DIV  2
#define MOUSE_REANCHOR_DELTA       850
#define MOUSE_GAIN_Q8              96
#define UI_PERIOD_MS               8U

static const char *TAG = "edu_touch_exp";

typedef enum {
    TIMBRE_PIANO = 0,
    TIMBRE_GUITAR,
    TIMBRE_ORGAN,
    TIMBRE_8BIT,
    TIMBRE_FLUTE,
    TIMBRE_COUNT,
} synth_timbre_t;

typedef enum {
    TOUCH_VIEW_MUSIC = 0,
    TOUCH_VIEW_TOUCHPAD,
    TOUCH_VIEW_BODY,
    TOUCH_VIEW_COUNT,
} touch_view_t;

typedef struct {
    const char *name;
    const char *solfege;
    int semitone;
    uint32_t color;
    mosaico_touch_exp_rgb_t led;
} pad_info_t;

static const pad_info_t s_pads[PAD_COUNT] = {
    {"T1", "1",   0, 0xFF5252, {120, 0, 0}},
    {"T2", "2",   2, 0xFFA726, {110, 30, 0}},
    {"T3", "3",   4, 0xFFCA28, {100, 70, 0}},
    {"T4", "4",   5, 0x4CAF50, {0, 100, 25}},
    {"T5", "5",   7, 0x26C6DA, {0, 90, 110}},
    {"T6", "6",   9, 0x42A5F5, {0, 40, 120}},
    {"T7", "7",  11, 0xAB47BC, {70, 0, 110}},
    {"T8", "1'", 12, 0xEC407A, {120, 0, 55}},
};

static const char *const s_timbre_names[TIMBRE_COUNT] = {
    "PIANO", "GUITAR", "ORGAN", "8-BIT", "FLUTE",
};

typedef struct {
    bool driver_ok;
    bool audio_ok;
    bool calibrating;
    uint32_t calibration_count;
    int max_noise_permille;
    uint8_t active_mask;
    uint8_t visited_mask;
    uint8_t pad_row_mask;
    uint8_t pad_col_mask;
    bool pad_active;
    uint32_t pad_release_count;
    uint16_t pad_row_position_permille;
    uint16_t pad_col_position_permille;
    uint16_t pad_strength_permille;
    uint16_t delta_permille[PAD_COUNT];
    int threshold_permille;
    int volume_percent;
    int root_midi;
    synth_timbre_t timbre;
    int adc1_mv;
    int adc2_mv;
    int adc1_raw;
    int adc2_raw;
    int adc1_base_mv;
    int adc2_base_mv;
    int d1_mv;
    int d2_mv;
    uint16_t body_ratio_permille;
    int body_balance_error_mv;
    uint8_t body_valid_count;
    uint8_t body_idle_count;
    mosaico_touch_exp_body_state_t body_state;
    mosaico_touch_exp_body_span_t body_span;
    bool body_conduction_active;
} touch_snapshot_t;

typedef struct {
    float phase;
    float envelope;
    bool gate;
} synth_voice_t;

static SemaphoreHandle_t s_lock;
static SemaphoreHandle_t s_touch_done;
static SemaphoreHandle_t s_synth_done;
static TaskHandle_t s_touch_task;
static TaskHandle_t s_synth_task;
static atomic_bool s_running;
static volatile bool s_req_calibrate;
static volatile bool s_req_threshold;
static volatile bool s_req_clear;
static volatile bool s_req_volume;
static volatile uint8_t s_live_mask;
static atomic_uchar s_ui_mask;
static volatile int s_threshold = 15;
static volatile int s_volume = 75;
static volatile int s_root_midi = ROOT_MIDI_DEFAULT;
static volatile synth_timbre_t s_timbre = TIMBRE_PIANO;
static volatile touch_view_t s_view = TOUCH_VIEW_MUSIC;
static touch_snapshot_t s_snapshot;
static mosaico_touch_exp_handle_t s_driver;
static esp_codec_dev_handle_t s_codec;
static synth_voice_t s_voices[PAD_COUNT];
static float s_sine_table[SINE_TABLE_SIZE];
static lv_timer_t *s_ui_timer;

static lv_obj_t *s_status_label;
static lv_obj_t *s_timbre_label;
static lv_obj_t *s_pitch_label;
static lv_obj_t *s_volume_label;
static lv_obj_t *s_threshold_label;
static lv_obj_t *s_pad_cards[PAD_COUNT];
static lv_obj_t *s_pad_notes[PAD_COUNT];
static lv_obj_t *s_pad_bars[PAD_COUNT];
static lv_obj_t *s_pad_values[PAD_COUNT];
static lv_obj_t *s_music_grid;
static lv_obj_t *s_music_synth;
static lv_obj_t *s_touchpad_card;
static lv_obj_t *s_folder_card;
static lv_obj_t *s_folder_icon;
static lv_obj_t *s_folder_label;
static lv_obj_t *s_folder_window;
static lv_obj_t *s_touchpad_status;
static lv_obj_t *s_cursor;
static lv_obj_t *s_cursor_fill;
static lv_obj_t *s_body_card;
static lv_obj_t *s_body_status;
static lv_obj_t *s_body_adc1;
static lv_obj_t *s_body_adc2;
static lv_obj_t *s_body_ratio;
static lv_obj_t *s_body_d1_bar;
static lv_obj_t *s_body_d2_bar;
static lv_obj_t *s_view_buttons[TOUCH_VIEW_COUNT];

static int s_mouse_x = 228;
static int s_mouse_y = 224;
static int s_last_pad_x;
static int s_last_pad_y;
static int32_t s_filtered_x_q8;
static int32_t s_filtered_y_q8;
static int s_residual_x;
static int s_residual_y;
static uint32_t s_press_tick;
static uint32_t s_release_candidate_tick;
static uint32_t s_seen_release_count;
static uint32_t s_last_click_tick;
static bool s_mouse_pressed;
static bool s_mouse_moved;
static bool s_folder_selected;
static bool s_folder_open;

static const lv_point_precise_t s_cursor_points[] = {
    {.x = 2, .y = 2}, {.x = 2, .y = 25}, {.x = 8, .y = 19},
    {.x = 13, .y = 28}, {.x = 18, .y = 25}, {.x = 13, .y = 17},
    {.x = 22, .y = 17}, {.x = 2, .y = 2},
};

static lv_obj_t *make_label(lv_obj_t *parent, const char *text, uint32_t color,
                            const lv_font_t *font)
{
    lv_obj_t *label = lv_label_create(parent);
    lv_label_set_text(label, text);
    lv_obj_set_style_text_color(label, lv_color_hex(color), 0);
    if (font) {
        lv_obj_set_style_text_font(label, font, 0);
    }
    return label;
}

static lv_obj_t *make_card(lv_obj_t *parent, int x, int y, int w, int h)
{
    lv_obj_t *card = lv_obj_create(parent);
    lv_obj_set_pos(card, x, y);
    lv_obj_set_size(card, w, h);
    lv_obj_set_style_bg_color(card, lv_color_hex(COL_CARD), 0);
    lv_obj_set_style_bg_opa(card, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(card, lv_color_hex(COL_BORDER), 0);
    lv_obj_set_style_border_width(card, 1, 0);
    lv_obj_set_style_radius(card, 12, 0);
    lv_obj_set_style_pad_all(card, 8, 0);
    lv_obj_remove_flag(card, LV_OBJ_FLAG_SCROLLABLE);
    return card;
}

static lv_obj_t *make_button(lv_obj_t *parent, const char *text, uint32_t color,
                             int x, int y, int w, int h, lv_event_cb_t callback,
                             void *user_data, lv_obj_t **out_label)
{
    lv_obj_t *button = lv_button_create(parent);
    lv_obj_set_pos(button, x, y);
    lv_obj_set_size(button, w, h);
    lv_obj_set_style_bg_color(button, lv_color_hex(color), 0);
    lv_obj_set_style_radius(button, 9, 0);
    lv_obj_set_style_shadow_width(button, 0, 0);
    if (callback) {
        lv_obj_add_event_cb(button, callback, LV_EVENT_CLICKED, user_data);
    }
    lv_obj_t *label = make_label(button, text, COL_TEXT, &lv_font_montserrat_14);
    lv_obj_center(label);
    if (out_label) {
        *out_label = label;
    }
    return button;
}

static float midi_frequency(int midi)
{
    return 440.0f * powf(2.0f, (float)(midi - 69) / 12.0f);
}

static void midi_name(int midi, char *buffer, size_t size)
{
    static const char *const names[12] = {
        "C", "C#", "D", "Eb", "E", "F", "F#", "G", "Ab", "A", "Bb", "B",
    };
    const int note = ((midi % 12) + 12) % 12;
    snprintf(buffer, size, "%s%d", names[note], midi / 12 - 1);
}

static void sync_volume(void)
{
    if (!s_codec) {
        return;
    }
    (void)esp_codec_dev_set_out_mute(s_codec, s_volume <= 0);
    if (s_volume > 0) {
        (void)esp_codec_dev_set_out_vol(s_codec, s_volume);
    }
}

static bool open_audio(void)
{
    i2s_std_config_t config = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
            I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = BSP_AUDIO_I2S_MCLK,
            .bclk = BSP_AUDIO_I2S_SCLK,
            .ws = BSP_AUDIO_I2S_LRCLK,
            .dout = BSP_AUDIO_I2S_SDOUT,
            .din = BSP_AUDIO_I2S_DSIN,
        },
    };
    config.clk_cfg.mclk_multiple = I2S_MCLK_MULTIPLE_256;
    if (bsp_audio_init(&config) != ESP_OK) {
        return false;
    }
    s_codec = bsp_audio_codec_speaker_init();
    if (!s_codec) {
        return false;
    }
    esp_codec_dev_sample_info_t sample = {
        .sample_rate = SAMPLE_RATE,
        .bits_per_sample = 16,
        .channel = 2,
    };
    if (esp_codec_dev_open(s_codec, &sample) != ESP_CODEC_DEV_OK) {
        s_codec = NULL;
        return false;
    }
    sync_volume();
    return true;
}

static float render_voice(synth_voice_t *voice, float frequency,
                          synth_timbre_t timbre, bool held)
{
    if (held && !voice->gate) {
        voice->envelope = 1.0f;
    }
    voice->gate = held;
    if (!held) {
        voice->envelope *= 0.992f;
        if (voice->envelope < 0.0005f) {
            voice->envelope = 0.0f;
            return 0.0f;
        }
    }
    voice->phase += frequency / SAMPLE_RATE;
    if (voice->phase >= 1.0f) {
        voice->phase -= 1.0f;
    }
    const uint32_t fundamental_index =
        (uint32_t)(voice->phase * SINE_TABLE_SIZE) &
        (SINE_TABLE_SIZE - 1U);
    const uint32_t harmonic_index =
        (uint32_t)(voice->phase * (2U * SINE_TABLE_SIZE)) &
        (SINE_TABLE_SIZE - 1U);
    const float fundamental = s_sine_table[fundamental_index];
    const float harmonic = s_sine_table[harmonic_index];
    float value;
    switch (timbre) {
    case TIMBRE_GUITAR:
        value = fundamental * (0.65f + 0.35f * harmonic);
        break;
    case TIMBRE_ORGAN:
        value = 0.65f * fundamental + 0.25f * harmonic;
        break;
    case TIMBRE_8BIT:
        value = voice->phase < 0.35f ? 0.8f : -0.5f;
        break;
    case TIMBRE_FLUTE:
        value = 0.88f * fundamental + 0.12f * harmonic;
        break;
    case TIMBRE_PIANO:
    default:
        value = fundamental + 0.32f * harmonic;
        break;
    }
    return value * voice->envelope;
}

static void synth_worker(void *arg)
{
    (void)arg;
    const bool audio_ok = open_audio();
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_snapshot.audio_ok = audio_ok;
    xSemaphoreGive(s_lock);
    memset(s_voices, 0, sizeof(s_voices));
    for (uint32_t i = 0; i < SINE_TABLE_SIZE; ++i) {
        s_sine_table[i] =
            sinf((float)i * (2.0f * 3.14159265358979f / SINE_TABLE_SIZE));
    }

    int16_t pcm[CHUNK_FRAMES * 2];
    while (s_running) {
        if (!audio_ok || !s_codec) {
            vTaskDelay(pdMS_TO_TICKS(30));
            continue;
        }
        if (s_req_volume) {
            s_req_volume = false;
            sync_volume();
        }
        const uint8_t mask = s_live_mask;
        const int root_midi = s_root_midi;
        const synth_timbre_t timbre = s_timbre;
        const int volume = s_volume;
        float freqs[PAD_COUNT];
        for (int i = 0; i < PAD_COUNT; ++i) {
            freqs[i] = midi_frequency(root_midi + s_pads[i].semitone);
        }
        for (int frame = 0; frame < CHUNK_FRAMES; ++frame) {
            float mix = 0.0f;
            for (int i = 0; i < PAD_COUNT; ++i) {
                mix += render_voice(&s_voices[i], freqs[i], timbre,
                                    (mask & (1U << i)) != 0);
            }
            int value = (int)(mix * (2300.0f + 45.0f * volume));
            if (value > 30000) value = 30000;
            if (value < -30000) value = -30000;
            pcm[frame * 2] = (int16_t)value;
            pcm[frame * 2 + 1] = (int16_t)value;
        }
        (void)esp_codec_dev_write(s_codec, pcm, sizeof(pcm));
    }
    if (s_codec) {
        (void)esp_codec_dev_set_out_mute(s_codec, true);
        (void)esp_codec_dev_close(s_codec);
        s_codec = NULL;
    }
    xSemaphoreGive(s_synth_done);
    vTaskDelete(NULL);
}

static esp_err_t close_driver(void)
{
    if (!s_driver) return ESP_OK;
    esp_err_t ret = mosaico_touch_exp_close(s_driver);
    if (ret == ESP_OK) s_driver = NULL;
    return ret;
}

static void touch_worker(void *arg)
{
    (void)arg;
    mosaico_touch_exp_config_t config = MOSAICO_TOUCH_EXP_DEFAULT_CONFIG();
    config.discovery_timeout_ms = 500;
    config.threshold_permille = (uint16_t)s_threshold;
    config.led_brightness = 120;
    config.log_body_samples = false;
    const esp_err_t open_result = mosaico_touch_exp_open(&config, &s_driver);
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (open_result != ESP_OK) edu_report_open_failure(open_result);
    s_snapshot.driver_ok = open_result == ESP_OK;
    s_snapshot.calibrating = false;
    xSemaphoreGive(s_lock);

    uint8_t last_led_mask = UINT8_MAX;
    bool input_was_active = false;
    uint32_t release_count = 0;
    while (s_running) {
        if (s_req_calibrate && s_driver) {
            s_req_calibrate = false;
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_snapshot.calibrating = true;
            xSemaphoreGive(s_lock);
            (void)mosaico_touch_exp_calibrate(s_driver);
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_snapshot.calibrating = false;
            xSemaphoreGive(s_lock);
        }
        if (s_req_threshold && s_driver) {
            s_req_threshold = false;
            (void)mosaico_touch_exp_set_threshold_permille(
                s_driver, (uint16_t)s_threshold);
        }
        if (s_req_clear) {
            s_req_clear = false;
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_snapshot.visited_mask = 0;
            xSemaphoreGive(s_lock);
        }

        mosaico_touch_exp_state_t state = {0};
        if (s_driver && mosaico_touch_exp_read(s_driver, &state) == ESP_OK) {
            const bool input_active =
                state.pad_row_mask != 0 || state.pad_col_mask != 0;
            if (input_was_active && !input_active) {
                ++release_count;
            }
            input_was_active = input_active;
            const uint8_t mask = state.touch_mask | s_ui_mask;
            s_live_mask = s_view == TOUCH_VIEW_MUSIC ? mask : 0;
            if (mask != last_led_mask) {
                mosaico_touch_exp_rgb_t leds[PAD_COUNT] = {0};
                for (int i = 0; i < PAD_COUNT; ++i) {
                    if (mask & (1U << i)) leds[i] = s_pads[i].led;
                }
                if (mosaico_touch_exp_led_write(
                        s_driver, leds, PAD_COUNT) == ESP_OK) {
                    last_led_mask = mask;
                }
            }

            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_snapshot.active_mask = mask;
            s_snapshot.visited_mask |= state.touch_mask;
            s_snapshot.pad_row_mask = state.pad_row_mask;
            s_snapshot.pad_col_mask = state.pad_col_mask;
            s_snapshot.pad_active = state.pad_active;
            s_snapshot.pad_release_count = release_count;
            s_snapshot.pad_row_position_permille = state.pad_row_position_permille;
            s_snapshot.pad_col_position_permille = state.pad_col_position_permille;
            s_snapshot.pad_strength_permille = state.pad_strength_permille;
            memcpy(s_snapshot.delta_permille, state.delta_permille,
                   sizeof(s_snapshot.delta_permille));
            s_snapshot.threshold_permille = state.thresh_permille;
            s_snapshot.max_noise_permille = state.max_noise_permille;
            s_snapshot.calibration_count = state.cal_count;
            s_snapshot.volume_percent = s_volume;
            s_snapshot.root_midi = s_root_midi;
            s_snapshot.timbre = s_timbre;
            s_snapshot.adc1_mv = state.adc1_mv;
            s_snapshot.adc2_mv = state.adc2_mv;
            s_snapshot.adc1_raw = state.adc1_raw;
            s_snapshot.adc2_raw = state.adc2_raw;
            s_snapshot.adc1_base_mv = state.adc1_base_mv;
            s_snapshot.adc2_base_mv = state.adc2_base_mv;
            s_snapshot.d1_mv = state.d1_mv;
            s_snapshot.d2_mv = state.d2_mv;
            s_snapshot.body_ratio_permille = state.body_ratio_permille;
            s_snapshot.body_balance_error_mv = state.body_balance_error_mv;
            s_snapshot.body_valid_count = state.body_valid_count;
            s_snapshot.body_idle_count = state.body_idle_count;
            s_snapshot.body_state = state.body_state;
            s_snapshot.body_span = state.body_span;
            s_snapshot.body_conduction_active = state.body_conduction_active;
            xSemaphoreGive(s_lock);
        }
        vTaskDelay(1);
    }
    s_live_mask = 0;
    if (s_driver) {
        (void)mosaico_touch_exp_led_clear(s_driver);
        (void)edu_close_driver(close_driver);
    }
    xSemaphoreGive(s_touch_done);
    vTaskDelete(NULL);
}

static void on_back(lv_event_t *event)
{
    (void)event;
    edu_request_return_to_hub();
}

static void on_calibrate(lv_event_t *event) { (void)event; s_req_calibrate = true; }
static void on_clear(lv_event_t *event) { (void)event; s_req_clear = true; }

static void on_pad(lv_event_t *event)
{
    const int index = (int)(intptr_t)lv_event_get_user_data(event);
    const lv_event_code_t code = lv_event_get_code(event);
    if (code == LV_EVENT_PRESSED) {
        s_ui_mask |= (uint8_t)(1U << index);
    } else if (code == LV_EVENT_RELEASED || code == LV_EVENT_PRESS_LOST) {
        s_ui_mask &= (uint8_t)~(1U << index);
    }
}

static void on_timbre(lv_event_t *event)
{
    int next = (int)s_timbre + (int)(intptr_t)lv_event_get_user_data(event);
    next = (next + TIMBRE_COUNT) % TIMBRE_COUNT;
    s_timbre = (synth_timbre_t)next;
}

static void on_pitch(lv_event_t *event)
{
    int next = s_root_midi + (int)(intptr_t)lv_event_get_user_data(event);
    if (next < ROOT_MIDI_MIN) next = ROOT_MIDI_MIN;
    if (next > ROOT_MIDI_MAX) next = ROOT_MIDI_MAX;
    s_root_midi = next;
}

static void on_volume(lv_event_t *event)
{
    int next = s_volume + (int)(intptr_t)lv_event_get_user_data(event);
    if (next < 0) next = 0;
    if (next > 100) next = 100;
    s_volume = next;
    s_req_volume = true;
}

static void on_threshold(lv_event_t *event)
{
    int next = s_threshold + (int)(intptr_t)lv_event_get_user_data(event);
    if (next < 5) next = 5;
    if (next > 80) next = 80;
    s_threshold = next;
    s_req_threshold = true;
}

static void select_view(touch_view_t view)
{
    s_view = view;
    s_mouse_pressed = s_mouse_moved = false;
    s_release_candidate_tick = 0;
    s_live_mask = 0;
    if (view != TOUCH_VIEW_MUSIC) {
        s_ui_mask = 0;
    }
    lv_obj_t *music[] = {s_music_grid, s_music_synth};
    for (size_t i = 0; i < sizeof(music) / sizeof(music[0]); ++i) {
        if (view == TOUCH_VIEW_MUSIC) lv_obj_remove_flag(music[i], LV_OBJ_FLAG_HIDDEN);
        else lv_obj_add_flag(music[i], LV_OBJ_FLAG_HIDDEN);
    }
    if (view == TOUCH_VIEW_TOUCHPAD) {
        lv_obj_remove_flag(s_touchpad_card, LV_OBJ_FLAG_HIDDEN);
        lv_obj_remove_flag(s_cursor, LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_obj_add_flag(s_touchpad_card, LV_OBJ_FLAG_HIDDEN);
        lv_obj_add_flag(s_cursor, LV_OBJ_FLAG_HIDDEN);
    }
    if (view == TOUCH_VIEW_BODY) lv_obj_remove_flag(s_body_card, LV_OBJ_FLAG_HIDDEN);
    else lv_obj_add_flag(s_body_card, LV_OBJ_FLAG_HIDDEN);
    for (int i = 0; i < TOUCH_VIEW_COUNT; ++i) {
        lv_obj_set_style_bg_color(
            s_view_buttons[i],
            lv_color_hex(i == (int)view ? COL_CYAN : COL_BTN_DARK), 0);
    }
}

static void on_view(lv_event_t *event)
{
    select_view((touch_view_t)(intptr_t)lv_event_get_user_data(event));
}

static bool point_in(lv_obj_t *object, int x, int y)
{
    lv_area_t area;
    lv_obj_get_coords(object, &area);
    return x >= area.x1 && x <= area.x2 && y >= area.y1 && y <= area.y2;
}

static void update_folder_style(void)
{
    lv_obj_set_style_bg_color(
        s_folder_card, lv_color_hex(s_folder_selected ? 0xDCEEFF : 0xFFFFFF), 0);
    lv_obj_set_style_border_color(
        s_folder_card, lv_color_hex(s_folder_selected ? 0x4A90D9 : 0xD6E0EA), 0);
}

static void finish_mouse_contact(uint32_t now)
{
    if (!s_mouse_moved) {
        const int hotspot_x = s_mouse_x + 2;
        const int hotspot_y = s_mouse_y + 2;
        if (s_folder_open) {
            if (point_in(s_folder_window, hotspot_x, hotspot_y)) {
                if (s_last_click_tick != 0 &&
                    now - s_last_click_tick <= MOUSE_DOUBLE_CLICK_MS) {
                    s_folder_open = false;
                    lv_obj_add_flag(s_folder_window, LV_OBJ_FLAG_HIDDEN);
                    lv_obj_remove_flag(s_folder_card, LV_OBJ_FLAG_HIDDEN);
                    lv_label_set_text(s_touchpad_status, "Folder closed");
                    s_last_click_tick = 0;
                } else {
                    s_last_click_tick = now;
                    lv_label_set_text(s_touchpad_status,
                                      "Double click the open folder to close");
                }
            }
        } else if (point_in(s_folder_card, hotspot_x, hotspot_y)) {
            if (s_folder_selected && s_last_click_tick != 0 &&
                now - s_last_click_tick <= MOUSE_DOUBLE_CLICK_MS) {
                s_folder_open = true;
                s_folder_selected = false;
                lv_obj_add_flag(s_folder_card, LV_OBJ_FLAG_HIDDEN);
                lv_obj_remove_flag(s_folder_window, LV_OBJ_FLAG_HIDDEN);
                lv_label_set_text(s_touchpad_status,
                                  "Folder open - double click card to close");
                s_last_click_tick = 0;
            } else {
                s_folder_selected = true;
                s_last_click_tick = now;
                lv_label_set_text(s_touchpad_status,
                                  "Folder selected - double click to open");
            }
        } else {
            s_folder_selected = false;
            s_last_click_tick = 0;
            lv_label_set_text(s_touchpad_status, "Nothing selected");
        }
        update_folder_style();
    }
    s_mouse_pressed = false;
    s_mouse_moved = false;
    s_release_candidate_tick = 0;
}

static void update_mouse(const touch_snapshot_t *snapshot, uint32_t now)
{
    const int pad_x = 1000 - snapshot->pad_row_position_permille;
    const int pad_y = snapshot->pad_col_position_permille;
    if (snapshot->pad_release_count != s_seen_release_count) {
        s_seen_release_count = snapshot->pad_release_count;
        if (s_mouse_pressed) finish_mouse_contact(now);
    }
    if (snapshot->pad_active) {
        s_release_candidate_tick = 0;
        if (!s_mouse_pressed) {
            s_mouse_pressed = true;
            s_mouse_moved = false;
            s_last_pad_x = pad_x;
            s_last_pad_y = pad_y;
            s_filtered_x_q8 = pad_x << MOUSE_POSITION_Q_BITS;
            s_filtered_y_q8 = pad_y << MOUSE_POSITION_Q_BITS;
            s_residual_x = s_residual_y = 0;
            s_press_tick = now;
        } else if (now - s_press_tick >= MOUSE_CONTACT_SETTLE_MS) {
            const int filtered_x = s_filtered_x_q8 >> MOUSE_POSITION_Q_BITS;
            const int filtered_y = s_filtered_y_q8 >> MOUSE_POSITION_Q_BITS;
            if (abs(pad_x - filtered_x) > MOUSE_REANCHOR_DELTA ||
                abs(pad_y - filtered_y) > MOUSE_REANCHOR_DELTA) {
                s_last_pad_x = pad_x;
                s_last_pad_y = pad_y;
                s_filtered_x_q8 = pad_x << MOUSE_POSITION_Q_BITS;
                s_filtered_y_q8 = pad_y << MOUSE_POSITION_Q_BITS;
            } else {
                s_filtered_x_q8 +=
                    ((pad_x << MOUSE_POSITION_Q_BITS) - s_filtered_x_q8) /
                    MOUSE_POSITION_FILTER_DIV;
                s_filtered_y_q8 +=
                    ((pad_y << MOUSE_POSITION_Q_BITS) - s_filtered_y_q8) /
                    MOUSE_POSITION_FILTER_DIV;
                const int smooth_x = s_filtered_x_q8 >> MOUSE_POSITION_Q_BITS;
                const int smooth_y = s_filtered_y_q8 >> MOUSE_POSITION_Q_BITS;
                s_residual_x += (smooth_x - s_last_pad_x) * MOUSE_GAIN_Q8;
                s_residual_y += (smooth_y - s_last_pad_y) * MOUSE_GAIN_Q8;
                int move_x = s_residual_x >> MOUSE_POSITION_Q_BITS;
                int move_y = s_residual_y >> MOUSE_POSITION_Q_BITS;
                if (move_x > 24) move_x = 24;
                if (move_x < -24) move_x = -24;
                if (move_y > 24) move_y = 24;
                if (move_y < -24) move_y = -24;
                s_residual_x -= move_x << MOUSE_POSITION_Q_BITS;
                s_residual_y -= move_y << MOUSE_POSITION_Q_BITS;
                s_mouse_x += move_x;
                s_mouse_y += move_y;
                if (s_mouse_x < 0) s_mouse_x = 0;
                if (s_mouse_x > MOUSE_MAX_X) s_mouse_x = MOUSE_MAX_X;
                if (s_mouse_y < 0) s_mouse_y = 0;
                if (s_mouse_y > MOUSE_MAX_Y) s_mouse_y = MOUSE_MAX_Y;
                if (abs(move_x) > 1 || abs(move_y) > 1) s_mouse_moved = true;
                s_last_pad_x = smooth_x;
                s_last_pad_y = smooth_y;
            }
        }
    } else if (s_mouse_pressed) {
        if (s_release_candidate_tick == 0) s_release_candidate_tick = now;
        else if (now - s_release_candidate_tick >= MOUSE_RELEASE_DEBOUNCE_MS) {
            finish_mouse_contact(now);
        }
    }
    lv_obj_set_pos(s_cursor, s_mouse_x, s_mouse_y);
    lv_obj_set_style_line_color(
        s_cursor_fill, lv_color_hex(s_mouse_pressed ? COL_CYAN : 0x25364A), 0);
}

static void update_body(const touch_snapshot_t *snapshot)
{
    char text[160];
    const char *span = "--";
    if (snapshot->body_span == MOSAICO_TOUCH_EXP_SPAN_ADJACENT) span = "ADJACENT";
    else if (snapshot->body_span == MOSAICO_TOUCH_EXP_SPAN_ONE_APART) span = "ONE APART";
    else if (snapshot->body_span == MOSAICO_TOUCH_EXP_SPAN_P1_P4) span = "P1-P4";

    uint32_t color = COL_MUTED;
    if (snapshot->body_conduction_active) {
        snprintf(text, sizeof(text), "VALID TWO-POINT: %s", span);
        color = COL_GREEN;
    } else if (snapshot->body_state == MOSAICO_TOUCH_EXP_BODY_DUAL_CANDIDATE) {
        snprintf(text, sizeof(text), "CONFIRMING %u/3",
                 (unsigned)snapshot->body_valid_count);
        color = COL_AMBER;
    } else if (snapshot->body_state == MOSAICO_TOUCH_EXP_BODY_SINGLE_OR_GROUND) {
        snprintf(text, sizeof(text), "SINGLE POINT / GROUND NOISE");
        color = COL_CORAL;
    } else if (snapshot->body_state == MOSAICO_TOUCH_EXP_BODY_BOOT_CALIBRATION) {
        snprintf(text, sizeof(text), "BOOT CALIBRATION - HANDS OFF");
        color = COL_AMBER;
    } else if (snapshot->body_state == MOSAICO_TOUCH_EXP_BODY_FAULT) {
        snprintf(text, sizeof(text), "SELF-TEST / ADC FAULT");
        color = COL_CORAL;
    } else {
        snprintf(text, sizeof(text), "NO TOUCH  IDLE %u/5",
                 (unsigned)snapshot->body_idle_count);
    }
    lv_label_set_text(s_body_status, text);
    lv_obj_set_style_text_color(s_body_status, lv_color_hex(color), 0);
    snprintf(text, sizeof(text), "ADC1 / GPIO53\n%4d mV\nBASE %4d  d1 %+4d",
             snapshot->adc1_mv, snapshot->adc1_base_mv, snapshot->d1_mv);
    lv_label_set_text(s_body_adc1, text);
    snprintf(text, sizeof(text), "ADC2 / GPIO55\n%4d mV\nBASE %4d  d2 %+4d",
             snapshot->adc2_mv, snapshot->adc2_base_mv, snapshot->d2_mv);
    lv_label_set_text(s_body_adc2, text);
    int d1 = snapshot->d1_mv < 0 ? -snapshot->d1_mv : 0;
    int d2 = snapshot->d2_mv > 0 ? snapshot->d2_mv : 0;
    lv_bar_set_value(s_body_d1_bar, d1 > 550 ? 550 : d1, LV_ANIM_OFF);
    lv_bar_set_value(s_body_d2_bar, d2 > 180 ? 180 : d2, LV_ANIM_OFF);
    snprintf(text, sizeof(text),
             "RATIO %u.%02u  ERROR %+d mV  CONFIRM %u/3\n"
             "SPAN %s   RAW ADC1:%d ADC2:%d",
             snapshot->body_ratio_permille / 1000U,
             (snapshot->body_ratio_permille % 1000U) / 10U,
             snapshot->body_balance_error_mv,
             (unsigned)snapshot->body_valid_count, span,
             snapshot->adc1_raw, snapshot->adc2_raw);
    lv_label_set_text(s_body_ratio, text);
}

static void ui_timer_cb(lv_timer_t *timer)
{
    (void)timer;
    touch_snapshot_t snapshot;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    snapshot = s_snapshot;
    xSemaphoreGive(s_lock);

    const int bar_max = snapshot.threshold_permille * 2 > 30
                            ? snapshot.threshold_permille * 2 : 30;
    int visited = 0;
    for (int i = 0; i < PAD_COUNT; ++i) {
        const bool active = (snapshot.active_mask & (1U << i)) != 0;
        const bool seen = (snapshot.visited_mask & (1U << i)) != 0;
        visited += seen;
        lv_obj_set_style_bg_color(
            s_pad_cards[i], lv_color_hex(active ? s_pads[i].color : COL_BTN_DARK), 0);
        char note[20];
        char name[12];
        midi_name(snapshot.root_midi + s_pads[i].semitone, name, sizeof(name));
        snprintf(note, sizeof(note), "%s %s", s_pads[i].name, name);
        lv_label_set_text(s_pad_notes[i], note);
        snprintf(note, sizeof(note), "+%u.%u%%",
                 snapshot.delta_permille[i] / 10U,
                 snapshot.delta_permille[i] % 10U);
        lv_label_set_text(s_pad_values[i], note);
        lv_bar_set_range(s_pad_bars[i], 0, bar_max);
        lv_bar_set_value(s_pad_bars[i],
                         snapshot.delta_permille[i] > bar_max
                             ? bar_max : snapshot.delta_permille[i],
                         LV_ANIM_OFF);
    }
    char text[128];
    if (snapshot.calibrating) {
        lv_label_set_text(s_status_label, "CALIBRATING... HANDS OFF!");
        lv_obj_set_style_text_color(s_status_label, lv_color_hex(COL_AMBER), 0);
    } else if (!snapshot.driver_ok) {
        lv_label_set_text(s_status_label, "TOUCH HW ERR");
        lv_obj_set_style_text_color(s_status_label, lv_color_hex(COL_CORAL), 0);
    } else {
        snprintf(text, sizeof(text), "CAL #%u OK (N:%d.%d%%) | %s %d/8",
                 (unsigned)snapshot.calibration_count,
                 snapshot.max_noise_permille / 10,
                 snapshot.max_noise_permille % 10,
                 visited == 8 ? "PASS" : "PADS", visited);
        lv_label_set_text(s_status_label, text);
        lv_obj_set_style_text_color(s_status_label, lv_color_hex(COL_GREEN), 0);
    }
    snprintf(text, sizeof(text), "TIMBRE: %s", s_timbre_names[snapshot.timbre]);
    lv_label_set_text(s_timbre_label, text);
    char root[12];
    midi_name(snapshot.root_midi, root, sizeof(root));
    snprintf(text, sizeof(text), "1 = %s (%d Hz)", root,
             (int)lrintf(midi_frequency(snapshot.root_midi)));
    lv_label_set_text(s_pitch_label, text);
    if (snapshot.volume_percent > 0) {
        snprintf(text, sizeof(text), "VOL %d%%", snapshot.volume_percent);
    } else {
        strlcpy(text, "MUTE", sizeof(text));
    }
    lv_label_set_text(s_volume_label, text);
    snprintf(text, sizeof(text), "THR %d.%d%%",
             snapshot.threshold_permille / 10,
             snapshot.threshold_permille % 10);
    lv_label_set_text(s_threshold_label, text);
    if (s_view == TOUCH_VIEW_TOUCHPAD) {
        update_mouse(&snapshot, lv_tick_get());
    } else {
        s_seen_release_count = snapshot.pad_release_count;
    }
    update_body(&snapshot);
}

static void build_music_ui(lv_obj_t *parent)
{
    s_music_grid = make_card(parent, 14, 70, 452, 194);
    for (int i = 0; i < PAD_COUNT; ++i) {
        lv_obj_t *cell = make_card(s_music_grid, (i % 4) * 110, (i / 4) * 90,
                                   104, 84);
        lv_obj_set_style_border_color(cell, lv_color_hex(s_pads[i].color), 0);
        lv_obj_add_event_cb(cell, on_pad, LV_EVENT_PRESSED, (void *)(intptr_t)i);
        lv_obj_add_event_cb(cell, on_pad, LV_EVENT_RELEASED, (void *)(intptr_t)i);
        lv_obj_add_event_cb(cell, on_pad, LV_EVENT_PRESS_LOST, (void *)(intptr_t)i);
        s_pad_cards[i] = cell;
        lv_obj_t *solfege = make_label(cell, s_pads[i].solfege, COL_TEXT,
                                       &lv_font_montserrat_28);
        lv_obj_align(solfege, LV_ALIGN_TOP_LEFT, 2, -3);
        s_pad_notes[i] = make_label(cell, s_pads[i].name, COL_CYAN,
                                    &lv_font_montserrat_14);
        lv_obj_align(s_pad_notes[i], LV_ALIGN_TOP_RIGHT, -1, 0);
        s_pad_values[i] = make_label(cell, "+0.0%", COL_MUTED,
                                     &lv_font_montserrat_14);
        lv_obj_align(s_pad_values[i], LV_ALIGN_TOP_RIGHT, -1, 20);
        s_pad_bars[i] = lv_bar_create(cell);
        lv_obj_set_size(s_pad_bars[i], 88, 7);
        lv_obj_align(s_pad_bars[i], LV_ALIGN_BOTTOM_MID, 0, -2);
    }

    s_music_synth = make_card(parent, 14, 270, 452, 158);
    make_button(s_music_synth, "<", COL_BTN_DARK, 0, 0, 56, 42,
                on_timbre, (void *)(intptr_t)-1, NULL);
    make_button(s_music_synth, "TIMBRE: PIANO", COL_PURPLE, 64, 0, 306, 42,
                on_timbre, (void *)(intptr_t)1, &s_timbre_label);
    make_button(s_music_synth, ">", COL_BTN_DARK, 378, 0, 56, 42,
                on_timbre, (void *)(intptr_t)1, NULL);
    make_button(s_music_synth, "-OCT", COL_BTN_DARK, 0, 49, 64, 42,
                on_pitch, (void *)(intptr_t)-12, NULL);
    make_button(s_music_synth, "-1", COL_BTN_DARK, 70, 49, 50, 42,
                on_pitch, (void *)(intptr_t)-1, NULL);
    s_pitch_label = make_label(s_music_synth, "1 = C4 (262 Hz)", COL_CYAN,
                               &lv_font_montserrat_16);
    lv_obj_set_width(s_pitch_label, 188);
    lv_obj_set_style_text_align(s_pitch_label, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_pos(s_pitch_label, 123, 60);
    make_button(s_music_synth, "+1", COL_BTN_DARK, 314, 49, 50, 42,
                on_pitch, (void *)(intptr_t)1, NULL);
    make_button(s_music_synth, "+OCT", COL_BTN_DARK, 370, 49, 64, 42,
                on_pitch, (void *)(intptr_t)12, NULL);
    make_button(s_music_synth, "V-", COL_BTN_DARK, 0, 98, 48, 42,
                on_volume, (void *)(intptr_t)-10, NULL);
    s_volume_label = make_label(s_music_synth, "VOL 75%", COL_GREEN,
                                &lv_font_montserrat_16);
    lv_obj_set_pos(s_volume_label, 58, 109);
    make_button(s_music_synth, "V+", COL_BTN_DARK, 160, 98, 48, 42,
                on_volume, (void *)(intptr_t)10, NULL);
    make_button(s_music_synth, "T-", COL_BTN_DARK, 224, 98, 48, 42,
                on_threshold, (void *)(intptr_t)-3, NULL);
    s_threshold_label = make_label(s_music_synth, "THR 1.5%", COL_TEXT,
                                   &lv_font_montserrat_16);
    lv_obj_set_pos(s_threshold_label, 282, 109);
    make_button(s_music_synth, "T+", COL_BTN_DARK, 386, 98, 48, 42,
                on_threshold, (void *)(intptr_t)3, NULL);
}

static void build_touchpad_ui(lv_obj_t *parent)
{
    s_touchpad_card = make_card(parent, 14, 70, 452, 358);
    lv_obj_set_style_bg_color(s_touchpad_card, lv_color_hex(0xEEF4F9), 0);
    make_label(s_touchpad_card, "SIMPLE TOUCHPAD", 0x31465A,
               &lv_font_montserrat_16);
    s_folder_card = make_card(s_touchpad_card, 128, 62, 176, 150);
    lv_obj_set_style_bg_color(s_folder_card, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_border_color(s_folder_card, lv_color_hex(0xD6E0EA), 0);
    s_folder_icon = make_label(s_folder_card, LV_SYMBOL_DIRECTORY,
                               0xF2B84B, &lv_font_montserrat_28);
    lv_obj_align(s_folder_icon, LV_ALIGN_TOP_MID, 0, 18);
    s_folder_label = make_label(s_folder_card, "Education Files",
                                0x31465A, &lv_font_montserrat_16);
    lv_obj_align(s_folder_label, LV_ALIGN_BOTTOM_MID, 0, -20);

    s_folder_window = make_card(s_touchpad_card, 58, 46, 316, 204);
    lv_obj_set_style_bg_color(s_folder_window, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_border_color(s_folder_window, lv_color_hex(0x6CA4D8), 0);
    make_label(s_folder_window, LV_SYMBOL_DIRECTORY "  Education Files",
               0x31465A, &lv_font_montserrat_20);
    lv_obj_t *message = make_label(
        s_folder_window,
        "Folder is open\n\nDouble click this card to close",
        0x5E7184, &lv_font_montserrat_16);
    lv_obj_set_style_text_align(message, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_center(message);
    lv_obj_add_flag(s_folder_window, LV_OBJ_FLAG_HIDDEN);

    s_touchpad_status = make_label(
        s_touchpad_card,
        "Move pointer, single click to select, double click to open",
        0x5E7184, &lv_font_montserrat_14);
    lv_obj_set_width(s_touchpad_status, 430);
    lv_obj_set_style_text_align(s_touchpad_status, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_pos(s_touchpad_status, 2, 300);
}

static void build_body_ui(lv_obj_t *parent)
{
    s_body_card = make_card(parent, 14, 70, 452, 358);
    lv_obj_t *title = make_label(s_body_card, "4-POINT HUMAN CONDUCTION",
                                 COL_PURPLE, &lv_font_montserrat_16);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 0);
    s_body_status = make_label(s_body_card, "NO TOUCH", COL_MUTED,
                               &lv_font_montserrat_20);
    lv_obj_set_width(s_body_status, 436);
    lv_obj_set_style_text_align(s_body_status, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_pos(s_body_status, 0, 32);
    lv_obj_t *adc1_card = make_card(s_body_card, 4, 66, 210, 126);
    s_body_adc1 = make_label(adc1_card,
                             "ADC1 / GPIO53\n   0 mV\nBASE    0  d1   +0",
                             COL_TEXT, &lv_font_montserrat_14);
    lv_obj_set_style_text_align(s_body_adc1, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_width(s_body_adc1, 194);
    s_body_d1_bar = lv_bar_create(adc1_card);
    lv_obj_set_size(s_body_d1_bar, 186, 12);
    lv_obj_set_pos(s_body_d1_bar, 4, 88);
    lv_bar_set_range(s_body_d1_bar, 0, 550);
    lv_obj_t *adc2_card = make_card(s_body_card, 220, 66, 212, 126);
    s_body_adc2 = make_label(adc2_card,
                             "ADC2 / GPIO55\n   0 mV\nBASE    0  d2   +0",
                             COL_TEXT, &lv_font_montserrat_14);
    lv_obj_set_style_text_align(s_body_adc2, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_width(s_body_adc2, 196);
    s_body_d2_bar = lv_bar_create(adc2_card);
    lv_obj_set_size(s_body_d2_bar, 188, 12);
    lv_obj_set_pos(s_body_d2_bar, 4, 88);
    lv_bar_set_range(s_body_d2_bar, 0, 180);
    s_body_ratio = make_label(
        s_body_card,
        "RATIO 0.00  ERROR +0 mV  CONFIRM 0/3\nSPAN --  RAW ADC1:0 ADC2:0",
        COL_MUTED, &lv_font_montserrat_14);
    lv_obj_set_width(s_body_ratio, 428);
    lv_obj_set_style_text_align(s_body_ratio, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_pos(s_body_ratio, 4, 204);
    lv_obj_t *rule = make_card(s_body_card, 4, 254, 428, 68);
    lv_obj_t *rule_text = make_label(
        rule,
        "NO TOUCH  |d1|<30, |d2|<35\n"
        "VALID d1<-35, d2>8, BALANCE ERROR IN RANGE\n"
        "GROUND NOISE  d1<-35, d2<-40",
        COL_MUTED, &lv_font_montserrat_14);
    lv_obj_set_style_text_align(rule_text, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_center(rule_text);
}

static void build_cursor(lv_obj_t *parent)
{
    s_cursor = lv_obj_create(parent);
    lv_obj_set_size(s_cursor, MOUSE_CURSOR_W, MOUSE_CURSOR_H);
    lv_obj_set_style_bg_opa(s_cursor, LV_OPA_TRANSP, 0);
    lv_obj_set_style_border_width(s_cursor, 0, 0);
    lv_obj_set_style_pad_all(s_cursor, 0, 0);
    lv_obj_remove_flag(s_cursor, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_remove_flag(s_cursor, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_t *outline = lv_line_create(s_cursor);
    lv_line_set_points(outline, s_cursor_points,
                       sizeof(s_cursor_points) / sizeof(s_cursor_points[0]));
    lv_obj_set_style_line_color(outline, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_line_width(outline, 7, 0);
    s_cursor_fill = lv_line_create(s_cursor);
    lv_line_set_points(s_cursor_fill, s_cursor_points,
                       sizeof(s_cursor_points) / sizeof(s_cursor_points[0]));
    lv_obj_set_style_line_color(s_cursor_fill, lv_color_hex(0x25364A), 0);
    lv_obj_set_style_line_width(s_cursor_fill, 4, 0);
}

esp_err_t edu_mod_touch_exp_start(mosaico_module_mgr_slot_t slot, lv_obj_t *parent)
{
    if (!parent || slot != MOSAICO_MODULE_MGR_SLOT_LEFT || s_running) {
        return slot == MOSAICO_MODULE_MGR_SLOT_LEFT
                   ? ESP_ERR_INVALID_STATE : ESP_ERR_NOT_SUPPORTED;
    }
    if (!s_lock) s_lock = xSemaphoreCreateMutex();
    if (!s_touch_done) s_touch_done = xSemaphoreCreateBinary();
    if (!s_synth_done) s_synth_done = xSemaphoreCreateBinary();
    if (!s_lock || !s_touch_done || !s_synth_done) return ESP_ERR_NO_MEM;
    (void)xSemaphoreTake(s_touch_done, 0);
    (void)xSemaphoreTake(s_synth_done, 0);
    memset(&s_snapshot, 0, sizeof(s_snapshot));
    s_snapshot.calibrating = true;
    s_snapshot.threshold_permille = s_threshold;
    s_snapshot.volume_percent = s_volume;
    s_snapshot.root_midi = s_root_midi;
    s_snapshot.timbre = s_timbre;
    s_mouse_x = 228;
    s_mouse_y = 224;
    s_mouse_pressed = s_mouse_moved = false;
    s_folder_selected = s_folder_open = false;
    s_last_click_tick = s_release_candidate_tick = s_seen_release_count = 0;
    s_ui_mask = 0;
    s_req_calibrate = s_req_threshold = s_req_clear = s_req_volume = false;

    make_button(parent, "< HUB", COL_BTN_DARK, 14, 10, 74, 36,
                on_back, NULL, NULL);
    lv_obj_t *title = make_label(parent, "400 MUSIC TOUCH", COL_TEXT,
                                 &lv_font_montserrat_20);
    lv_obj_set_pos(title, 94, 16);
    make_button(parent, "CALIBRATE", COL_AMBER, 286, 10, 108, 36,
                on_calibrate, NULL, NULL);
    make_button(parent, "CLEAR", COL_BTN_DARK, 400, 10, 68, 36,
                on_clear, NULL, NULL);
    s_status_label = make_label(parent, "CALIBRATING... HANDS OFF!",
                                COL_AMBER, &lv_font_montserrat_14);
    lv_obj_set_pos(s_status_label, 16, 50);
    build_music_ui(parent);
    build_touchpad_ui(parent);
    build_body_ui(parent);
    static const char *const names[] = {
        "8 COPPER", "TOUCHPAD", "4-POINT BODY",
    };
    for (int i = 0; i < TOUCH_VIEW_COUNT; ++i) {
        s_view_buttons[i] = make_button(
            parent, names[i], COL_BTN_DARK, 14 + i * 146, 434, 140, 38,
            on_view, (void *)(intptr_t)i, NULL);
    }
    build_cursor(parent);
    select_view(TOUCH_VIEW_MUSIC);

    s_running = true;
    if (xTaskCreatePinnedToCore(synth_worker, "edu_synth", 6144, NULL, 6,
                                &s_synth_task, 1) != pdPASS) {
        s_running = false;
        return ESP_ERR_NO_MEM;
    }
    if (xTaskCreate(touch_worker, "edu_touch", 4096, NULL, 5,
                    &s_touch_task) != pdPASS) {
        s_running = false;
        xSemaphoreTake(s_synth_done, portMAX_DELAY);
        return ESP_ERR_NO_MEM;
    }
    s_ui_timer = lv_timer_create(ui_timer_cb, UI_PERIOD_MS, NULL);
    if (!s_ui_timer) {
        edu_mod_touch_exp_stop();
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "Education Touch Expansion page started");
    return ESP_OK;
}

void edu_mod_touch_exp_stop(void)
{
    s_ui_mask = 0;
    if (s_ui_timer) {
        lv_timer_delete(s_ui_timer);
        s_ui_timer = NULL;
    }
    if (!s_running) {
        return;
    }
    s_running = false;
    if (s_touch_task && xTaskGetCurrentTaskHandle() != s_touch_task) {
        xSemaphoreTake(s_touch_done, portMAX_DELAY);
    }
    if (s_synth_task && xTaskGetCurrentTaskHandle() != s_synth_task) {
        xSemaphoreTake(s_synth_done, portMAX_DELAY);
    }
    s_synth_task = NULL;
    s_touch_task = NULL;
    ESP_LOGI(TAG, "Education Touch Expansion page stopped");
}
