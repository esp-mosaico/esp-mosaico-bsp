/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: CC0-1.0
 */

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "edu_kit_common.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "lvgl.h"
#include "mosaico_module_touch_exp.h"

#define COL_CARD        0x112436
#define COL_BORDER      0x1E3A54
#define COL_TEXT        0xF2F6FA
#define COL_MUTED       0x8AA0B4
#define COL_CYAN        0x3CC8FF
#define COL_GREEN       0x3AD29F
#define COL_AMBER       0xF5B041
#define COL_CORAL       0xFF647C
#define COL_PURPLE      0x9B7BFF
#define COL_BTN_DARK    0x1A334A

#define PAD_COUNT           8
#define SAMPLE_RATE         24000
#define CHUNK_FRAMES        160
#define SIN_LUT_BITS        10
#define SIN_LUT_SIZE        (1U << SIN_LUT_BITS)
#define SIN_LUT_MASK        (SIN_LUT_SIZE - 1U)
#define ROOT_MIDI_MIN       48
#define ROOT_MIDI_MAX       72
#define ROOT_MIDI_DEFAULT   60
#define KS_BUF_BITS         8
#define KS_BUF_SIZE         (1U << KS_BUF_BITS)
#define KS_BUF_MASK         (KS_BUF_SIZE - 1U)

extern void edu_request_return_to_hub(void) __attribute__((weak));

typedef enum {
    TIMBRE_PIANO = 0,
    TIMBRE_GUITAR,
    TIMBRE_ORGAN,
    TIMBRE_8BIT,
    TIMBRE_FLUTE,
    TIMBRE_COUNT,
} synth_timbre_t;

static const char *const s_timbre_names[TIMBRE_COUNT] = {
    "PIANO", "GUITAR", "ORGAN", "8-BIT", "FLUTE",
};

typedef struct {
    const char *name;
    const char *solfege;
    int semitone_offset;
    uint32_t color;
    mosaico_touch_exp_rgb_t led_color;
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

typedef struct {
    bool driver_ok;
    bool audio_ok;
    bool calibrating;
    uint32_t calibration_count;
    int max_noise_permille;
    uint8_t active_mask;
    uint8_t visited_mask;
    uint16_t delta_permille[PAD_COUNT];
    int threshold_permille;
    int volume_percent;
    int root_midi;
    synth_timbre_t timbre;
    int screw_top_mv;
    int screw_bottom_mv;
    int screw_top_base_mv;
    int screw_bottom_base_mv;
    int screw_delta_mv;
    bool screw_touched;
} touch_snapshot_t;

typedef struct {
    uint32_t phase;
    uint32_t phase2;
    uint32_t phase3;
    uint32_t vibrato_phase;
    float envelope;
    float harmonic_decay;
    uint32_t minimum_hold;
    float string_buffer[KS_BUF_SIZE];
    uint16_t string_position;
    uint16_t string_delay;
    float string_filter;
    float string_feedback;
    bool gate_previous;
} synth_voice_t;

static SemaphoreHandle_t s_lock;
static SemaphoreHandle_t s_touch_done;
static SemaphoreHandle_t s_synth_done;
static TaskHandle_t s_touch_task;
static TaskHandle_t s_synth_task;
static volatile bool s_running;
static volatile bool s_req_calibrate;
static volatile bool s_req_threshold;
static volatile bool s_req_clear;
static volatile bool s_req_volume;
static volatile uint8_t s_live_mask;
static volatile uint8_t s_ui_mask;
static volatile uint32_t s_preview_frames;
static volatile int s_threshold = 15;
static volatile int s_volume = 75;
static volatile int s_root_midi = ROOT_MIDI_DEFAULT;
static volatile synth_timbre_t s_timbre = TIMBRE_PIANO;

static touch_snapshot_t s_snapshot;
static mosaico_touch_exp_handle_t s_driver;
static synth_voice_t s_voices[PAD_COUNT];
static int16_t s_sine_lut[SIN_LUT_SIZE];
static bool s_sine_ready;
static uint32_t s_random = 0x9E3779B9U;
static esp_codec_dev_handle_t s_codec;
static lv_timer_t *s_ui_timer;

static lv_obj_t *s_status_label;
static lv_obj_t *s_timbre_label;
static lv_obj_t *s_pitch_label;
static lv_obj_t *s_volume_label;
static lv_obj_t *s_threshold_label;
static lv_obj_t *s_adc_label;
static lv_obj_t *s_pad_cards[PAD_COUNT];
static lv_obj_t *s_pad_notes[PAD_COUNT];
static lv_obj_t *s_pad_bars[PAD_COUNT];
static lv_obj_t *s_pad_values[PAD_COUNT];

static lv_obj_t *make_label(lv_obj_t *parent, const char *text, uint32_t color,
                            const lv_font_t *font)
{
    lv_obj_t *label = lv_label_create(parent);
    lv_label_set_text(label, text);
    lv_obj_set_style_text_color(label, lv_color_hex(color), 0);
    if (font) lv_obj_set_style_text_font(label, font, 0);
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
    lv_obj_set_style_radius(card, 14, 0);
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
    lv_obj_set_style_radius(button, 10, 0);
    lv_obj_set_style_shadow_width(button, 0, 0);
    if (callback) lv_obj_add_event_cb(button, callback, LV_EVENT_CLICKED, user_data);
    lv_obj_t *label = make_label(button, text, COL_TEXT, &lv_font_montserrat_14);
    lv_obj_center(label);
    if (out_label) *out_label = label;
    return button;
}

static void on_back(lv_event_t *event)
{
    (void)event;
    if (edu_request_return_to_hub) edu_request_return_to_hub();
}

static void add_back_button(lv_obj_t *parent)
{
    make_button(parent, "BACK", COL_BTN_DARK, 16, 10, 70, 36, on_back, NULL, NULL);
}

static void ensure_sine_lut(void)
{
    if (s_sine_ready) return;
    for (unsigned i = 0; i < SIN_LUT_SIZE; ++i) {
        const float radians = 2.0f * 3.14159265358979f * (float)i / (float)SIN_LUT_SIZE;
        s_sine_lut[i] = (int16_t)lrintf(sinf(radians) * 32767.0f);
    }
    s_sine_ready = true;
}

static inline float lut_sine(uint32_t phase)
{
    return (float)s_sine_lut[(phase >> (32 - SIN_LUT_BITS)) & SIN_LUT_MASK] /
           32767.0f;
}

static float midi_to_frequency(int midi)
{
    return 440.0f * powf(2.0f, (float)(midi - 69) / 12.0f);
}

static void midi_to_name(int midi, char *buffer, size_t length)
{
    static const char *const names[12] = {
        "C", "C#", "D", "Eb", "E", "F", "F#", "G", "Ab", "A", "Bb", "B",
    };
    const int note = ((midi % 12) + 12) % 12;
    snprintf(buffer, length, "%s%d", names[note], midi / 12 - 1);
}

static float random_bipolar(void)
{
    uint32_t value = s_random;
    value ^= value << 13;
    value ^= value >> 17;
    value ^= value << 5;
    s_random = value;
    return (float)(int32_t)value / 2147483648.0f;
}

static void sync_codec_volume(int percent)
{
    if (!s_codec) return;
    if (percent <= 0) {
        (void)esp_codec_dev_set_out_mute(s_codec, true);
        return;
    }
    (void)esp_codec_dev_set_out_mute(s_codec, false);
    (void)esp_codec_dev_set_out_vol(s_codec, percent);
}

static bool open_audio(void)
{
    i2s_std_config_t standard_config = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
            I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = BSP_AUDIO_I2S_MCLK,
            .bclk = BSP_AUDIO_I2S_SCLK,
            .ws = BSP_AUDIO_I2S_LRCLK,
            .dout = BSP_AUDIO_I2S_SDOUT,
            .din = GPIO_NUM_NC,
        },
    };
    standard_config.clk_cfg.mclk_multiple = I2S_MCLK_MULTIPLE_256;
    if (bsp_audio_init(&standard_config) != ESP_OK) {
        return false;
    }
    s_codec = bsp_audio_codec_speaker_init();
    if (!s_codec) {
        return false;
    }

    esp_codec_dev_sample_info_t sample_info = {
        .sample_rate = SAMPLE_RATE,
        .bits_per_sample = 16,
        .channel = 2,
    };
    if (esp_codec_dev_open(s_codec, &sample_info) != ESP_CODEC_DEV_OK) {
        return false;
    }
    sync_codec_volume(s_volume);
    return true;
}

static void close_audio(void)
{
    if (s_codec) {
        (void)esp_codec_dev_set_out_mute(s_codec, true);
        (void)esp_codec_dev_close(s_codec);
    }
}

static void pluck_string(synth_voice_t *voice, float frequency)
{
    int delay = (int)lrintf((float)SAMPLE_RATE / frequency);
    if (delay < 4) delay = 4;
    if (delay > KS_BUF_SIZE - 2) delay = KS_BUF_SIZE - 2;
    voice->string_delay = (uint16_t)delay;
    voice->string_position = 0;
    voice->string_filter = 0.0f;
    voice->string_feedback = expf(-4.2f * (float)delay / (1.6f * SAMPLE_RATE));
    for (int i = 0; i < delay; ++i) {
        voice->string_buffer[i] = random_bipolar() * 0.8f;
    }
}

static float render_voice(synth_voice_t *voice, uint32_t step,
                          synth_timbre_t timbre, bool held)
{
    voice->phase += step;
    voice->phase2 += step + (step >> 10);
    voice->phase3 += step - (step >> 11);
    const uint32_t phase = voice->phase;

    switch (timbre) {
    case TIMBRE_PIANO: {
        const float tone = lut_sine(phase) +
                           0.44f * lut_sine(voice->phase2 * 2U + 0x40000000U) +
                           0.23f * lut_sine(voice->phase3 * 3U + 0x80000000U);
        voice->harmonic_decay *= held ? 0.99992f : 0.9988f;
        return tone * voice->harmonic_decay;
    }
    case TIMBRE_GUITAR: {
        const uint16_t read = (uint16_t)((voice->string_position + KS_BUF_SIZE -
                                          voice->string_delay) & KS_BUF_MASK);
        const uint16_t previous = (uint16_t)((read + KS_BUF_SIZE - 1U) & KS_BUF_MASK);
        const float value = 0.5f * (voice->string_buffer[read] +
                                    voice->string_buffer[previous]);
        voice->string_filter = 0.75f * voice->string_filter + 0.25f * value;
        voice->string_buffer[voice->string_position] =
            voice->string_filter * (held ? voice->string_feedback : 0.965f);
        voice->string_position = (uint16_t)((voice->string_position + 1U) & KS_BUF_MASK);
        return value * 1.3f;
    }
    case TIMBRE_ORGAN:
        return (0.42f * lut_sine(phase >> 1) + lut_sine(phase) +
                0.52f * lut_sine(phase * 2U) +
                0.26f * lut_sine(phase * 3U)) * 0.5f;
    case TIMBRE_8BIT:
        return ((phase >> 30) == 0U ? 0.54f : -0.18f) +
               0.25f * lut_sine(phase);
    case TIMBRE_FLUTE:
    default:
        voice->vibrato_phase +=
            (uint32_t)(5.4f * 4294967296.0f / (float)SAMPLE_RATE);
        return 0.82f * lut_sine(
            (uint32_t)((int32_t)phase +
                (int32_t)(lut_sine(voice->vibrato_phase) * (float)(step / 135U)))) +
            0.20f * lut_sine(phase * 2U) +
            0.035f * random_bipolar() * voice->harmonic_decay;
    }
}

static void synth_worker(void *arg)
{
    (void)arg;
    ensure_sine_lut();
    const bool audio_ok = open_audio();
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_snapshot.audio_ok = audio_ok;
    xSemaphoreGive(s_lock);
    memset(s_voices, 0, sizeof(s_voices));

    int16_t pcm[CHUNK_FRAMES * 2];
    while (s_running) {
        if (!audio_ok || !s_codec) {
            vTaskDelay(pdMS_TO_TICKS(30));
            continue;
        }
        if (s_req_volume) {
            s_req_volume = false;
            sync_codec_volume(s_volume);
        }

        uint8_t mask = s_live_mask;
        uint32_t preview = s_preview_frames;
        if (mask == 0 && preview > 0) {
            mask = 1U;
            s_preview_frames = preview > CHUNK_FRAMES ? preview - CHUNK_FRAMES : 0;
        } else if (mask != 0) {
            s_preview_frames = 0;
        }

        const int root = s_root_midi;
        const synth_timbre_t timbre = s_timbre;
        float frequencies[PAD_COUNT];
        uint32_t steps[PAD_COUNT];
        for (int i = 0; i < PAD_COUNT; ++i) {
            frequencies[i] = midi_to_frequency(root + s_pads[i].semitone_offset);
            steps[i] = (uint32_t)(frequencies[i] * 4294967296.0f / SAMPLE_RATE);
        }

        for (int frame = 0; frame < CHUNK_FRAMES; ++frame) {
            float mix = 0.0f;
            for (int i = 0; i < PAD_COUNT; ++i) {
                synth_voice_t *voice = &s_voices[i];
                const bool gate = (mask & (1U << i)) != 0;
                if (gate && !voice->gate_previous) {
                    voice->phase = voice->phase2 = voice->phase3 = 0;
                    voice->envelope = timbre == TIMBRE_ORGAN ? 0.0f : 1.0f;
                    voice->harmonic_decay = 1.0f;
                    voice->minimum_hold = (SAMPLE_RATE * 90U) / 1000U;
                    if (timbre == TIMBRE_GUITAR) pluck_string(voice, frequencies[i]);
                }
                voice->gate_previous = gate;
                if (voice->minimum_hold) --voice->minimum_hold;
                const bool effective_gate = gate || voice->minimum_hold;
                if (effective_gate) {
                    if (timbre == TIMBRE_ORGAN || timbre == TIMBRE_FLUTE) {
                        voice->envelope += 0.003f;
                        if (voice->envelope > 1.0f) voice->envelope = 1.0f;
                    }
                } else {
                    voice->envelope *= timbre == TIMBRE_PIANO ? 0.9985f : 0.9968f;
                }
                if (voice->envelope < 0.0008f) {
                    voice->envelope = 0.0f;
                    continue;
                }
                mix += render_voice(voice, steps[i], timbre, effective_gate) *
                       voice->envelope;
            }
            float sample = mix * (0.20f + 0.85f * (float)s_volume / 100.0f) * 0.56f;
            if (sample > 1.5f) sample = 1.5f;
            if (sample < -1.5f) sample = -1.5f;
            sample *= 1.0f - 0.148f * sample * sample;
            int32_t value = (int32_t)(sample * 29000.0f);
            if (value > 32760) value = 32760;
            if (value < -32760) value = -32760;
            pcm[frame * 2] = (int16_t)value;
            pcm[frame * 2 + 1] = (int16_t)value;
        }
        (void)esp_codec_dev_write(s_codec, pcm, sizeof(pcm));
    }

    close_audio();
    s_synth_task = NULL;
    xSemaphoreGive(s_synth_done);
    vTaskDelete(NULL);
}

static void touch_worker(void *arg)
{
    (void)arg;
    mosaico_touch_exp_config_t config = MOSAICO_TOUCH_EXP_DEFAULT_CONFIG();
    config.discovery_timeout_ms = 500;
    config.threshold_permille = (uint16_t)s_threshold;
    config.led_brightness = 120;
    esp_err_t status = mosaico_touch_exp_open(&config, &s_driver);
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_snapshot.driver_ok = status == ESP_OK;
    s_snapshot.calibrating = false;
    xSemaphoreGive(s_lock);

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
            (void)mosaico_touch_exp_set_threshold_permille(s_driver,
                                                           (uint16_t)s_threshold);
        }
        if (s_req_clear) {
            s_req_clear = false;
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_snapshot.visited_mask = 0;
            xSemaphoreGive(s_lock);
        }

        mosaico_touch_exp_state_t state = {0};
        if (s_driver && mosaico_touch_exp_read(s_driver, &state) == ESP_OK) {
            const uint8_t mask = (uint8_t)(state.touch_mask | s_ui_mask);
            s_live_mask = mask;
            mosaico_touch_exp_rgb_t leds[PAD_COUNT] = {0};
            for (int i = 0; i < PAD_COUNT; ++i) {
                if (mask & (1U << i)) leds[i] = s_pads[i].led_color;
            }
            (void)mosaico_touch_exp_led_write(s_driver, leds, PAD_COUNT);

            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_snapshot.active_mask = mask;
            s_snapshot.visited_mask |= state.touch_mask;
            memcpy(s_snapshot.delta_permille, state.delta_permille,
                   sizeof(s_snapshot.delta_permille));
            s_snapshot.threshold_permille = state.thresh_permille;
            s_snapshot.max_noise_permille = state.max_noise_permille;
            s_snapshot.calibration_count = state.cal_count;
            s_snapshot.screw_top_mv = state.screw_top_mv;
            s_snapshot.screw_bottom_mv = state.screw_bottom_mv;
            s_snapshot.screw_top_base_mv = state.screw_top_base_mv;
            s_snapshot.screw_bottom_base_mv = state.screw_bottom_base_mv;
            s_snapshot.screw_delta_mv = state.screw_diff_delta_mv;
            s_snapshot.screw_touched =
                state.screw_touched || state.screw_two_hand_touched;
            s_snapshot.volume_percent = s_volume;
            s_snapshot.root_midi = s_root_midi;
            s_snapshot.timbre = s_timbre;
            xSemaphoreGive(s_lock);
        }
        vTaskDelay(pdMS_TO_TICKS(16));
    }

    s_live_mask = 0;
    if (s_driver) {
        (void)mosaico_touch_exp_led_clear(s_driver);
        (void)mosaico_touch_exp_close(s_driver);
        s_driver = NULL;
    }
    s_touch_task = NULL;
    xSemaphoreGive(s_touch_done);
    vTaskDelete(NULL);
}

static void trigger_preview(void)
{
    if (s_live_mask == 0 && s_volume > 0) {
        s_preview_frames = (SAMPLE_RATE * 140U) / 1000U;
    }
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
    next %= TIMBRE_COUNT;
    if (next < 0) next += TIMBRE_COUNT;
    s_timbre = (synth_timbre_t)next;
    trigger_preview();
}

static void on_pitch(lv_event_t *event)
{
    int next = s_root_midi + (int)(intptr_t)lv_event_get_user_data(event);
    if (next < ROOT_MIDI_MIN) next = ROOT_MIDI_MIN;
    if (next > ROOT_MIDI_MAX) next = ROOT_MIDI_MAX;
    if (next != s_root_midi) {
        s_root_midi = next;
        trigger_preview();
    }
}

static void on_volume(lv_event_t *event)
{
    int next = s_volume + (int)(intptr_t)lv_event_get_user_data(event);
    if (next < 0) next = 0;
    if (next > 100) next = 100;
    s_volume = next;
    s_req_volume = true;
    trigger_preview();
}

static void on_threshold(lv_event_t *event)
{
    int next = s_threshold + (int)(intptr_t)lv_event_get_user_data(event);
    if (next < 5) next = 5;
    if (next > 80) next = 80;
    s_threshold = next;
    s_req_threshold = true;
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
        lv_obj_set_style_bg_color(s_pad_cards[i],
            lv_color_hex(active ? s_pads[i].color : COL_BTN_DARK), 0);
        lv_obj_set_style_border_width(s_pad_cards[i], active || seen ? 2 : 1, 0);
        lv_obj_set_style_border_color(s_pad_cards[i],
            lv_color_hex(active ? COL_TEXT : (seen ? COL_GREEN : s_pads[i].color)), 0);

        char note[16], buffer[24];
        midi_to_name(snapshot.root_midi + s_pads[i].semitone_offset,
                     note, sizeof(note));
        snprintf(buffer, sizeof(buffer), "%s %s", s_pads[i].name, note);
        lv_label_set_text(s_pad_notes[i], buffer);
        snprintf(buffer, sizeof(buffer), "+%u.%u%%",
                 snapshot.delta_permille[i] / 10U,
                 snapshot.delta_permille[i] % 10U);
        lv_label_set_text(s_pad_values[i], buffer);
        lv_bar_set_range(s_pad_bars[i], 0, bar_max);
        lv_bar_set_value(s_pad_bars[i],
            snapshot.delta_permille[i] > bar_max ? bar_max
                                                 : snapshot.delta_permille[i],
            LV_ANIM_OFF);
    }

    char buffer[128];
    if (!snapshot.driver_ok) {
        lv_label_set_text(s_status_label, "TOUCH HW ERR");
        lv_obj_set_style_text_color(s_status_label, lv_color_hex(COL_CORAL), 0);
    } else if (snapshot.calibrating) {
        lv_label_set_text(s_status_label, "CALIBRATING... HANDS OFF!");
        lv_obj_set_style_text_color(s_status_label, lv_color_hex(COL_AMBER), 0);
    } else {
        snprintf(buffer, sizeof(buffer), "CAL #%u OK (N:%d.%d%%) | %s %d/8",
                 (unsigned)snapshot.calibration_count,
                 snapshot.max_noise_permille / 10,
                 snapshot.max_noise_permille % 10,
                 visited == 8 ? "PASS" : "PADS", visited);
        lv_label_set_text(s_status_label, buffer);
        lv_obj_set_style_text_color(s_status_label, lv_color_hex(COL_GREEN), 0);
    }

    snprintf(buffer, sizeof(buffer), "TIMBRE: %s", s_timbre_names[snapshot.timbre]);
    lv_label_set_text(s_timbre_label, buffer);
    char root_name[12];
    midi_to_name(snapshot.root_midi, root_name, sizeof(root_name));
    snprintf(buffer, sizeof(buffer), "1 = %s (%d Hz)", root_name,
             (int)lrintf(midi_to_frequency(snapshot.root_midi)));
    lv_label_set_text(s_pitch_label, buffer);
    if (snapshot.volume_percent <= 0) {
        lv_label_set_text(s_volume_label, "MUTE");
    } else {
        snprintf(buffer, sizeof(buffer), "VOL %d%%", snapshot.volume_percent);
        lv_label_set_text(s_volume_label, buffer);
    }
    snprintf(buffer, sizeof(buffer), "THR %d.%d%%",
             snapshot.threshold_permille / 10,
             snapshot.threshold_permille % 10);
    lv_label_set_text(s_threshold_label, buffer);
    snprintf(buffer, sizeof(buffer),
             "ADC P2:%4d mV (%+d) | P1:%4d mV (%+d)%s",
             snapshot.screw_top_mv,
             snapshot.screw_top_mv - snapshot.screw_top_base_mv,
             snapshot.screw_bottom_mv,
             snapshot.screw_bottom_mv - snapshot.screw_bottom_base_mv,
             snapshot.screw_touched ? " [TRIG]" : "");
    lv_label_set_text(s_adc_label, buffer);
    lv_obj_set_style_text_color(s_adc_label,
        lv_color_hex(snapshot.screw_touched ? COL_GREEN : COL_MUTED), 0);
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

    memset(&s_snapshot, 0, sizeof(s_snapshot));
    s_snapshot.calibrating = true;
    s_snapshot.threshold_permille = s_threshold;
    s_snapshot.volume_percent = s_volume;
    s_snapshot.root_midi = s_root_midi;
    s_snapshot.timbre = s_timbre;
    s_live_mask = 0;
    s_ui_mask = 0;
    s_preview_frames = 0;
    s_req_calibrate = s_req_threshold = s_req_clear = s_req_volume = false;

    add_back_button(parent);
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

    lv_obj_t *grid = make_card(parent, 14, 70, 452, 194);
    lv_obj_set_style_pad_all(grid, 8, 0);
    for (int i = 0; i < PAD_COUNT; ++i) {
        lv_obj_t *cell = lv_obj_create(grid);
        lv_obj_set_pos(cell, (i % 4) * 110, (i / 4) * 90);
        lv_obj_set_size(cell, 104, 84);
        lv_obj_set_style_radius(cell, 11, 0);
        lv_obj_set_style_border_width(cell, 1, 0);
        lv_obj_set_style_border_color(cell, lv_color_hex(s_pads[i].color), 0);
        lv_obj_set_style_bg_color(cell, lv_color_hex(COL_BTN_DARK), 0);
        lv_obj_set_style_pad_all(cell, 5, 0);
        lv_obj_remove_flag(cell, LV_OBJ_FLAG_SCROLLABLE);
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
        lv_bar_set_range(s_pad_bars[i], 0, 30);
        lv_obj_set_style_bg_color(s_pad_bars[i], lv_color_hex(0x0D1B2A), LV_PART_MAIN);
        lv_obj_set_style_bg_color(s_pad_bars[i], lv_color_hex(COL_TEXT), LV_PART_INDICATOR);
        lv_obj_align(s_pad_bars[i], LV_ALIGN_BOTTOM_MID, 0, -2);
    }

    lv_obj_t *synth = make_card(parent, 14, 270, 452, 158);
    lv_obj_set_style_pad_all(synth, 8, 0);
    make_button(synth, "<", COL_BTN_DARK, 0, 0, 56, 42,
                on_timbre, (void *)(intptr_t)-1, NULL);
    make_button(synth, "TIMBRE: PIANO", COL_PURPLE, 64, 0, 306, 42,
                on_timbre, (void *)(intptr_t)1, &s_timbre_label);
    make_button(synth, ">", COL_BTN_DARK, 378, 0, 56, 42,
                on_timbre, (void *)(intptr_t)1, NULL);
    make_button(synth, "-OCT", COL_BTN_DARK, 0, 49, 64, 42,
                on_pitch, (void *)(intptr_t)-12, NULL);
    make_button(synth, "-1", COL_BTN_DARK, 70, 49, 50, 42,
                on_pitch, (void *)(intptr_t)-1, NULL);
    s_pitch_label = make_label(synth, "1 = C4 (262 Hz)", COL_CYAN,
                               &lv_font_montserrat_16);
    lv_obj_set_width(s_pitch_label, 188);
    lv_obj_set_style_text_align(s_pitch_label, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_pos(s_pitch_label, 123, 60);
    make_button(synth, "+1", COL_BTN_DARK, 314, 49, 50, 42,
                on_pitch, (void *)(intptr_t)1, NULL);
    make_button(synth, "+OCT", COL_BTN_DARK, 370, 49, 64, 42,
                on_pitch, (void *)(intptr_t)12, NULL);
    make_button(synth, "V-", COL_BTN_DARK, 0, 98, 48, 42,
                on_volume, (void *)(intptr_t)-10, NULL);
    s_volume_label = make_label(synth, "VOL 75%", COL_GREEN,
                                &lv_font_montserrat_16);
    lv_obj_set_width(s_volume_label, 108);
    lv_obj_set_style_text_align(s_volume_label, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_pos(s_volume_label, 50, 109);
    make_button(synth, "V+", COL_BTN_DARK, 160, 98, 48, 42,
                on_volume, (void *)(intptr_t)10, NULL);
    make_button(synth, "T-", COL_BTN_DARK, 224, 98, 48, 42,
                on_threshold, (void *)(intptr_t)-3, NULL);
    s_threshold_label = make_label(synth, "THR 1.5%", COL_TEXT,
                                   &lv_font_montserrat_16);
    lv_obj_set_width(s_threshold_label, 110);
    lv_obj_set_style_text_align(s_threshold_label, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_pos(s_threshold_label, 274, 109);
    make_button(synth, "T+", COL_BTN_DARK, 386, 98, 48, 42,
                on_threshold, (void *)(intptr_t)3, NULL);

    lv_obj_t *adc = make_card(parent, 14, 434, 452, 38);
    lv_obj_set_style_pad_all(adc, 6, 0);
    s_adc_label = make_label(adc, "ADC P2:   0 mV (+0) | P1:   0 mV (+0)",
                             COL_MUTED, &lv_font_montserrat_14);
    lv_obj_align(s_adc_label, LV_ALIGN_CENTER, 0, 0);

    s_running = true;
    if (xTaskCreatePinnedToCore(synth_worker, "edu_synth", 6144, NULL, 6,
                                &s_synth_task, 1) != pdPASS ||
        xTaskCreate(touch_worker, "edu_touch", 4096, NULL, 5,
                    &s_touch_task) != pdPASS) {
        s_running = false;
        if (s_synth_task) {
            (void)xSemaphoreTake(s_synth_done, pdMS_TO_TICKS(1500));
        }
        return ESP_ERR_NO_MEM;
    }
    s_ui_timer = lv_timer_create(ui_timer_cb, 65, NULL);
    return ESP_OK;
}

void edu_mod_touch_exp_stop(void)
{
    if (s_ui_timer) {
        lv_timer_delete(s_ui_timer);
        s_ui_timer = NULL;
    }
    if (s_running) {
        s_running = false;
        if (xTaskGetCurrentTaskHandle() != s_touch_task) {
            (void)xSemaphoreTake(s_touch_done, pdMS_TO_TICKS(2000));
        }
        if (xTaskGetCurrentTaskHandle() != s_synth_task) {
            (void)xSemaphoreTake(s_synth_done, pdMS_TO_TICKS(2000));
        }
    }
}
