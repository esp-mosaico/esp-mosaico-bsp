/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include "mosaico_module_ir_env.h"

#include <stdatomic.h>
#include <stdlib.h>
#include <string.h>

#include "bsp/subboard.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/rmt_tx.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_attr.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "soc/soc_caps.h"

static const char *TAG = "mosaico_ir_env";

/* Canonical left-slot GPIOs from Module IR Environmental Sensing V1.0 schematic (J1000):
 *   LDR_ADC = pin 2 (GPIO53 -> right GPIO46)
 *   IR_TX   = pin 6 (GPIO13 -> right GPIO11)
 *   IR_RX   = pin 8 (GPIO12 -> right GPIO10)
 */
#define IR_ENV_LEFT_LDR_GPIO    GPIO_NUM_53
#define IR_ENV_LEFT_IR_TX_GPIO  GPIO_NUM_13
#define IR_ENV_LEFT_IR_RX_GPIO  GPIO_NUM_12

#define IR_RMT_RES_HZ           1000000U
#define IR_MAX_RMT_SYMBOLS      ((MOSAICO_IR_ENV_MAX_RAW_PULSES / 2U) + 16U)
#define IR_LEARN_IDLE_GAP_US    15000LL
#define IR_LEARN_MIN_PULSES     5U
#define AHT30_I2C_TIMEOUT_MS    100

#if SOC_ADC_ATTEN_NUM <= 1
#define IR_ENV_ADC_ATTEN        ADC_ATTEN_DB_0
#else
#define IR_ENV_ADC_ATTEN        ADC_ATTEN_DB_12
#endif

#if CONFIG_IDF_TARGET_ESP32S31
#define S31_ADC_ZERO_CODE       2196
#define S31_ADC_HIGH_CODE       4393
#define S31_ADC_FULL_SCALE_MV   2000
#endif

typedef enum {
    NEC_RX_IDLE = 0,
    NEC_RX_SPACE_AFTER_LEAD,
    NEC_RX_BIT_MARK,
    NEC_RX_BIT_SPACE,
    NEC_RX_REPEAT_MARK,
} nec_rx_state_t;

struct mosaico_ir_env_t {
    mosaico_ir_env_config_t config;
    mosaico_module_mgr_slot_t slot;
    mosaico_module_lease_t lease;
    bool subboard_claimed;
    gpio_num_t ldr_io;
    gpio_num_t ir_tx_io;
    gpio_num_t ir_rx_io;
    i2c_master_dev_handle_t aht_dev;
    bool aht_ready;
    bool aht_busy;
    adc_unit_t adc_unit;
    adc_channel_t adc_channel;
    adc_oneshot_unit_handle_t adc_handle;
    adc_cali_handle_t cali_handle;
    rmt_channel_handle_t ir_tx_chan;
    rmt_encoder_handle_t ir_tx_enc;
    rmt_symbol_word_t ir_symbols[IR_MAX_RMT_SYMBOLS];
    bool rx_isr_attached;
    atomic_bool mute_rx;
    atomic_bool allow_rx_during_tx;
    QueueHandle_t rx_queue;
    portMUX_TYPE isr_mux;
    nec_rx_state_t rx_state;
    int64_t rx_last_edge_us;
    uint32_t rx_bits;
    uint8_t rx_bit_index;
    mosaico_ir_env_nec_frame_t last_valid_frame;
    int64_t last_frame_us;
    unsigned rx_waiters;
    bool learn_waiting;
    /* Raw learning / loopback capture state (protected by isr_mux) */
    bool learn_active;
    bool learn_capturing;
    bool learn_ready;
    bool learn_has_nec;
    mosaico_ir_env_nec_frame_t learn_nec;
    int64_t learn_edge_us;
    uint16_t learn_count;
    uint16_t learn_pulses[MOSAICO_IR_ENV_MAX_RAW_PULSES];
    SemaphoreHandle_t lock;
};

static bool IRAM_ATTR in_range(int64_t val, int64_t min_v, int64_t max_v)
{
    return val >= min_v && val <= max_v;
}

/* XL-IRM0038Q output is active-low: carrier burst -> level 0, idle/space -> level 1. */
static void IRAM_ATTR ir_rx_gpio_isr(void *arg)
{
    mosaico_ir_env_handle_t h = (mosaico_ir_env_handle_t)arg;
    const int level = gpio_get_level(h->ir_rx_io);
    const int64_t now_us = esp_timer_get_time();

    portENTER_CRITICAL_ISR(&h->isr_mux);
    const int64_t dt = now_us - h->rx_last_edge_us;
    h->rx_last_edge_us = now_us;

    if (atomic_load_explicit(&h->mute_rx, memory_order_relaxed)) {
        h->rx_state = NEC_RX_IDLE;
        portEXIT_CRITICAL_ISR(&h->isr_mux);
        return;
    }

    /* Raw Mark/Space learning capture (active-low: level==0 starts a Mark, level==1 ends a Mark). */
    if (h->learn_active && !h->learn_ready) {
        if (!h->learn_capturing) {
            if (level == 0) {
                h->learn_capturing = true;
                h->learn_count = 0;
                h->learn_has_nec = false;
                h->learn_edge_us = now_us;
            }
        } else {
            const int64_t ldt = now_us - h->learn_edge_us;
            /* Ignore both edges of a short glitch. Only a rising edge can
             * finish a mark, and only a falling edge can finish a space. */
            const bool expected_edge = level == ((h->learn_count & 1U) ? 0 : 1);
            if (level == 0 && ldt >= IR_LEARN_IDLE_GAP_US) {
                if (h->learn_count >= IR_LEARN_MIN_PULSES) {
                    h->learn_capturing = false;
                    h->learn_ready = true;
                } else {
                    h->learn_edge_us = now_us;
                    /* Discard isolated glitch and restart on this falling edge. */
                    h->learn_count = 0;
                    h->learn_has_nec = false;
                }
            } else if (expected_edge && ldt >= 80) {
                h->learn_edge_us = now_us;
                if (h->learn_count < MOSAICO_IR_ENV_MAX_RAW_PULSES) {
                    h->learn_pulses[h->learn_count++] = (ldt > 65535LL) ? 65535U : (uint16_t)ldt;
                }
                if (h->learn_count >= MOSAICO_IR_ENV_MAX_RAW_PULSES && level == 1) {
                    h->learn_capturing = false;
                    h->learn_ready = true;
                }
            }
        }
    }

    /* NEC decoder tolerances accommodate near-field AGC pulse stretching during optical loopback. */
    bool send_frame = false;
    mosaico_ir_env_nec_frame_t out_frame = {0};

    if (level == 1) {
        if (in_range(dt, 7000, 11000)) {
            h->rx_state = NEC_RX_SPACE_AFTER_LEAD;
        } else if (h->rx_state == NEC_RX_REPEAT_MARK && in_range(dt, 240, 1080)) {
            out_frame = h->last_valid_frame;
            out_frame.is_repeat = true;
            send_frame = true;
            h->last_frame_us = now_us;
            h->rx_state = NEC_RX_IDLE;
        } else if (h->rx_state == NEC_RX_BIT_MARK && in_range(dt, 240, 1080)) {
            if (h->rx_bit_index >= 32U) {
                const uint8_t b0 = (uint8_t)(h->rx_bits & 0xFFU);
                const uint8_t b1 = (uint8_t)((h->rx_bits >> 8) & 0xFFU);
                const uint8_t b2 = (uint8_t)((h->rx_bits >> 16) & 0xFFU);
                const uint8_t b3 = (uint8_t)((h->rx_bits >> 24) & 0xFFU);
                if ((uint8_t)(b2 ^ b3) == 0xFFU) {
                    const bool std_addr = ((uint8_t)(b0 ^ b1) == 0xFFU);
                    out_frame = (mosaico_ir_env_nec_frame_t) {
                        .address = std_addr ? b0 : (uint16_t)(b0 | ((uint16_t)b1 << 8)),
                        .command = b2,
                        .extended = !std_addr,
                        .is_repeat = false,
                    };
                    h->last_valid_frame = out_frame;
                    h->last_frame_us = now_us;
                    if (h->learn_active && !h->learn_ready && !h->learn_has_nec) {
                        h->learn_nec = out_frame;
                        h->learn_has_nec = true;
                    }
                    send_frame = true;
                }
                h->rx_state = NEC_RX_IDLE;
            } else {
                h->rx_state = NEC_RX_BIT_SPACE;
            }
        } else {
            h->rx_state = NEC_RX_IDLE;
        }
    } else {
        if (h->rx_state == NEC_RX_SPACE_AFTER_LEAD) {
            if (in_range(dt, 3500, 5400)) {
                h->rx_bits = 0;
                h->rx_bit_index = 0;
                h->rx_state = NEC_RX_BIT_MARK;
            } else if (in_range(dt, 1600, 2900) && h->last_frame_us &&
                       now_us - h->last_frame_us < 150000) {
                h->rx_state = NEC_RX_REPEAT_MARK;
            } else {
                h->rx_state = NEC_RX_IDLE;
            }
        } else if (h->rx_state == NEC_RX_BIT_SPACE) {
            if (in_range(dt, 200, 1080)) {
                h->rx_bit_index++;
                h->rx_state = NEC_RX_BIT_MARK;
            } else if (in_range(dt, 1120, 2350)) {
                h->rx_bits |= (1UL << h->rx_bit_index);
                h->rx_bit_index++;
                h->rx_state = NEC_RX_BIT_MARK;
            } else {
                h->rx_state = NEC_RX_IDLE;
            }
        }
    }
    portEXIT_CRITICAL_ISR(&h->isr_mux);

    if (send_frame) {
        BaseType_t hp = pdFALSE;
        (void)xQueueSendFromISR(h->rx_queue, &out_frame, &hp);
        if (hp) {
            portYIELD_FROM_ISR();
        }
    }
}

static uint8_t aht30_crc8(const uint8_t *data, size_t len)
{
    uint8_t crc = 0xFFU;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 0x80U) ? (uint8_t)((crc << 1) ^ 0x31U) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

static esp_err_t init_aht30(mosaico_ir_env_handle_t handle)
{
    vTaskDelay(pdMS_TO_TICKS(10));
    uint8_t status = 0;
    const uint8_t status_cmd = 0x71U;
    ESP_RETURN_ON_ERROR(
        i2c_master_transmit_receive(handle->aht_dev, &status_cmd, 1, &status, 1, AHT30_I2C_TIMEOUT_MS),
        TAG, "probe AHT30 @ 0x38 failed");
    if ((status & 0x18U) != 0x18U) {
        const uint8_t init_cmd[3] = {0xBEU, 0x08U, 0x00U};
        ESP_RETURN_ON_ERROR(
            i2c_master_transmit(handle->aht_dev, init_cmd, sizeof(init_cmd), AHT30_I2C_TIMEOUT_MS),
            TAG, "calibrate AHT30 failed");
        vTaskDelay(pdMS_TO_TICKS(12));
    }
    return ESP_OK;
}

static int raw_to_mv(mosaico_ir_env_handle_t handle, int raw)
{
    int mv = -1;
    if (handle->cali_handle && adc_cali_raw_to_voltage(handle->cali_handle, raw, &mv) == ESP_OK && mv >= 0) {
        return mv;
    }
#if CONFIG_IDF_TARGET_ESP32S31
    const bool is_n = ((handle->adc_channel & 1U) == 0U);
    const int span = is_n ? S31_ADC_ZERO_CODE : (S31_ADC_HIGH_CODE - S31_ADC_ZERO_CODE);
    const int code = is_n ? (S31_ADC_ZERO_CODE - raw) : (raw - S31_ADC_ZERO_CODE);
    mv = (code * S31_ADC_FULL_SCALE_MV + span / 2) / span;
    return mv < 0 ? 0 : mv;
#else
    mv = (raw * 3300) / ((1 << SOC_ADC_DIGI_MAX_BITWIDTH) - 1);
    return mv < 0 ? 0 : mv;
#endif
}

static esp_err_t read_light_locked(mosaico_ir_env_handle_t handle,
                                   int *out_mv,
                                   float *out_lux,
                                   uint8_t *out_pct)
{
    int64_t sum = 0;
    for (uint8_t i = 0; i < handle->config.adc_oversample; ++i) {
        int raw = 0;
        ESP_RETURN_ON_ERROR(adc_oneshot_read(handle->adc_handle, handle->adc_channel, &raw),
                            TAG, "read LDR_ADC failed");
        sum += raw;
    }
    const int avg_raw = (int)(sum / handle->config.adc_oversample);
    const int mv = raw_to_mv(handle, avg_raw);
    const float i_ua = (float)mv / 22.0f;
    const float lux = i_ua * 2.0f;
    int pct = (mv * 100 + 1000) / 2000;
    if (pct < 0) {
        pct = 0;
    } else if (pct > 100) {
        pct = 100;
    }
    if (out_mv) {
        *out_mv = mv;
    }
    if (out_lux) {
        *out_lux = lux;
    }
    if (out_pct) {
        *out_pct = (uint8_t)pct;
    }
    return ESP_OK;
}

static void park_ir_tx_low(gpio_num_t io)
{
    if (io == GPIO_NUM_NC) {
        return;
    }
    (void)gpio_set_level(io, 0);
    const gpio_config_t cfg = {
        .pin_bit_mask = BIT64(io),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    (void)gpio_config(&cfg);
    (void)gpio_set_level(io, 0);
}

static void release_ir_tx(mosaico_ir_env_handle_t handle)
{
    if (handle->ir_tx_chan) {
        (void)rmt_disable(handle->ir_tx_chan);
        (void)rmt_del_channel(handle->ir_tx_chan);
        handle->ir_tx_chan = NULL;
    }
    if (handle->ir_tx_enc) {
        (void)rmt_del_encoder(handle->ir_tx_enc);
        handle->ir_tx_enc = NULL;
    }
    /* Never call bare gpio_reset_pin() on IR_TX: gpio_reset_pin() enables the ~45 kOhm
     * internal pull-up to 3.3 V, which turns on Q1000 (AO3400A NMOS) and drives all
     * 8x 940 nm IR LEDs at 100% DC duty cycle! Actively park IR_TX low with pull-down.
     */
    park_ir_tx_low(handle->ir_tx_io);
}

static esp_err_t ensure_ir_tx_locked(mosaico_ir_env_handle_t handle)
{
    if (handle->ir_tx_chan && handle->ir_tx_enc) {
        return ESP_OK;
    }
    release_ir_tx(handle);

    const rmt_tx_channel_config_t tx_cfg = {
        .gpio_num = handle->ir_tx_io,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = IR_RMT_RES_HZ,
        .mem_block_symbols = SOC_RMT_MEM_WORDS_PER_CHANNEL,
        .trans_queue_depth = 4,
        .flags.invert_out = false,
    };
    ESP_RETURN_ON_ERROR(rmt_new_tx_channel(&tx_cfg, &handle->ir_tx_chan), TAG, "create IR RMT TX failed");
    (void)gpio_pullup_dis(handle->ir_tx_io);
    (void)gpio_pulldown_en(handle->ir_tx_io);

    const rmt_carrier_config_t carrier = {
        .frequency_hz = 38000,
        .duty_cycle = 0.33f,
        .flags.polarity_active_low = false,
    };
    esp_err_t ret = rmt_apply_carrier(handle->ir_tx_chan, &carrier);
    if (ret == ESP_OK) {
        const rmt_copy_encoder_config_t copy_cfg = {};
        ret = rmt_new_copy_encoder(&copy_cfg, &handle->ir_tx_enc);
    }
    if (ret == ESP_OK) {
        ret = rmt_enable(handle->ir_tx_chan);
    }
    if (ret != ESP_OK) {
        release_ir_tx(handle);
    }
    return ret;
}

static esp_err_t transmit_symbols_locked(mosaico_ir_env_handle_t handle,
                                         size_t symbol_count,
                                         bool force_rx_unmuted)
{
    ESP_RETURN_ON_ERROR(ensure_ir_tx_locked(handle), TAG, "prepare IR TX failed");

    const bool keep_rx = force_rx_unmuted ||
                         atomic_load_explicit(&handle->allow_rx_during_tx, memory_order_relaxed);
    if (!keep_rx) {
        atomic_store_explicit(&handle->mute_rx, true, memory_order_relaxed);
    }

    uint64_t total_us = 0;
    for (size_t i = 0; i < symbol_count; ++i) {
        total_us += handle->ir_symbols[i].duration0;
        total_us += handle->ir_symbols[i].duration1;
    }
    int wait_ms = (int)((total_us + 999ULL) / 1000ULL) + 150;
    if (wait_ms < 350) {
        wait_ms = 350;
    }

    const rmt_transmit_config_t tx_cfg = {.loop_count = 0};
    esp_err_t ret = rmt_transmit(handle->ir_tx_chan, handle->ir_tx_enc, handle->ir_symbols,
                                 symbol_count * sizeof(handle->ir_symbols[0]), &tx_cfg);
    if (ret == ESP_OK) {
        ret = rmt_tx_wait_all_done(handle->ir_tx_chan, wait_ms);
    }

    if (!keep_rx) {
        /* Wait briefly for receiver AGC output to settle back to idle before unmuting. */
        esp_rom_delay_us(600);
        portENTER_CRITICAL(&handle->isr_mux);
        handle->rx_state = NEC_RX_IDLE;
        handle->rx_last_edge_us = esp_timer_get_time();
        portEXIT_CRITICAL(&handle->isr_mux);
        atomic_store_explicit(&handle->mute_rx, false, memory_order_relaxed);
    }

    if (ret != ESP_OK) {
        release_ir_tx(handle);
    }
    return ret;
}

static size_t build_nec_symbols(mosaico_ir_env_handle_t handle, uint16_t raw_addr_word, uint8_t command)
{
    const uint32_t payload =
        (uint32_t)raw_addr_word | ((uint32_t)command << 16) | ((uint32_t)((uint8_t)~command) << 24);
    size_t n = 0;
    handle->ir_symbols[n++] = (rmt_symbol_word_t) {
        .level0 = 1, .duration0 = 9000, .level1 = 0, .duration1 = 4500,
    };
    for (int bit = 0; bit < 32; ++bit) {
        const bool one = ((payload >> bit) & 1U) != 0;
        handle->ir_symbols[n++] = (rmt_symbol_word_t) {
            .level0 = 1, .duration0 = 560, .level1 = 0, .duration1 = one ? 1690 : 560,
        };
    }
    handle->ir_symbols[n++] = (rmt_symbol_word_t) {
        .level0 = 1, .duration0 = 560, .level1 = 0, .duration1 = 800,
    };
    return n;
}

static esp_err_t append_raw_half(mosaico_ir_env_handle_t handle,
                                 size_t *half_count,
                                 uint16_t level,
                                 uint32_t duration_us)
{
    uint32_t rem = duration_us ? duration_us : 1U;
    while (rem > 0U) {
        const uint16_t chunk = (rem > 32767U) ? 32767U : (uint16_t)rem;
        const size_t sym_idx = *half_count / 2U;
        if (sym_idx >= IR_MAX_RMT_SYMBOLS) {
            return ESP_ERR_INVALID_SIZE;
        }
        if ((*half_count & 1U) == 0U) {
            handle->ir_symbols[sym_idx] = (rmt_symbol_word_t) {
                .level0 = level,
                .duration0 = chunk,
                .level1 = 0,
                .duration1 = 0,
            };
        } else {
            handle->ir_symbols[sym_idx].level1 = level;
            handle->ir_symbols[sym_idx].duration1 = chunk;
        }
        (*half_count)++;
        rem -= chunk;
    }
    return ESP_OK;
}

static esp_err_t build_raw_symbols(mosaico_ir_env_handle_t handle,
                                   const uint16_t *pulses_us,
                                   uint16_t pulse_count,
                                   size_t *out_symbol_count)
{
    size_t half_count = 0;
    for (uint16_t i = 0; i < pulse_count; ++i) {
        const uint16_t level = (i & 1U) == 0U ? 1U : 0U;
        ESP_RETURN_ON_ERROR(append_raw_half(handle, &half_count, level, pulses_us[i]),
                            TAG, "raw IR code exceeds RMT symbol capacity");
    }
    if ((pulse_count & 1U) != 0U) {
        ESP_RETURN_ON_ERROR(append_raw_half(handle, &half_count, 0U, 800U),
                            TAG, "raw IR code exceeds RMT symbol capacity");
    }
    *out_symbol_count = (half_count + 1U) / 2U;
    return ESP_OK;
}

static void arm_learn_state(mosaico_ir_env_handle_t handle)
{
    portENTER_CRITICAL(&handle->isr_mux);
    handle->learn_active = true;
    handle->learn_capturing = false;
    handle->learn_ready = false;
    handle->learn_has_nec = false;
    handle->learn_count = 0;
    handle->learn_edge_us = esp_timer_get_time();
    portEXIT_CRITICAL(&handle->isr_mux);
}

static bool harvest_learn_state(mosaico_ir_env_handle_t handle,
                                mosaico_ir_env_learned_code_t *out_code)
{
    bool completed = false;
    portENTER_CRITICAL(&handle->isr_mux);
    const int rx_level = gpio_get_level(handle->ir_rx_io);
    const int64_t now_us = esp_timer_get_time();
    if (handle->learn_active && !handle->learn_ready && handle->learn_capturing && rx_level == 1) {
        if ((now_us - handle->learn_edge_us) >= IR_LEARN_IDLE_GAP_US) {
            if (handle->learn_count >= IR_LEARN_MIN_PULSES) {
                handle->learn_capturing = false;
                handle->learn_ready = true;
            } else {
                handle->learn_capturing = false;
                handle->learn_count = 0;
                handle->learn_has_nec = false;
            }
        }
    }
    if (handle->learn_ready) {
        uint16_t count = handle->learn_count;
        if (count > 0 && (count % 2U) == 0U) {
            count--; /* Ensure sequence ends on a Mark burst. */
        }
        if (count >= IR_LEARN_MIN_PULSES) {
            if (out_code) {
                memset(out_code, 0, sizeof(*out_code));
                out_code->valid = true;
                out_code->has_nec = handle->learn_has_nec;
                out_code->nec = handle->learn_nec;
                out_code->pulse_count = count;
                memcpy(out_code->pulses_us, handle->learn_pulses, count * sizeof(uint16_t));
            }
            handle->learn_count = count;
            completed = true;
        }
        handle->learn_active = false;
        handle->learn_capturing = false;
        handle->learn_ready = false;
    }
    portEXIT_CRITICAL(&handle->isr_mux);
    return completed;
}

static esp_err_t release_resources(mosaico_ir_env_handle_t handle)
{
    if (!handle) {
        return ESP_OK;
    }
    esp_err_t first_err = ESP_OK;

    if (handle->rx_isr_attached) {
        ESP_RETURN_ON_ERROR(bsp_subboard_remove_gpio_isr(handle->ir_rx_io), TAG, "remove ir_rx_io ISR failed");
        handle->rx_isr_attached = false;
        (void)gpio_reset_pin(handle->ir_rx_io);
    }
    if (handle->rx_queue) {
        vQueueDelete(handle->rx_queue);
        handle->rx_queue = NULL;
    }
    if (handle->subboard_claimed) {
        release_ir_tx(handle);
        (void)bsp_subboard_release_output(handle->ir_tx_io);
    }

    if (handle->cali_handle) {
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
        (void)adc_cali_delete_scheme_curve_fitting(handle->cali_handle);
#elif ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
        (void)adc_cali_delete_scheme_line_fitting(handle->cali_handle);
#endif
        handle->cali_handle = NULL;
    }
    if (handle->adc_handle) {
        (void)adc_oneshot_del_unit(handle->adc_handle);
        handle->adc_handle = NULL;
        (void)gpio_reset_pin(handle->ldr_io);
    }
    if (handle->aht_dev) {
        esp_err_t rm_ret = bsp_subboard_remove_i2c_device(handle->aht_dev);
        if (rm_ret == ESP_OK) {
            handle->aht_dev = NULL;
        } else {
            first_err = rm_ret;
        }
    }
    if (first_err != ESP_OK) {
        return first_err;
    }
    if (handle->subboard_claimed) {
        esp_err_t ret = mosaico_module_mgr_release(&handle->lease);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Release slot %s failed: %s",
                     mosaico_module_mgr_slot_to_name(handle->slot), esp_err_to_name(ret));
            return ret;
        }
        handle->subboard_claimed = false;
        handle->lease = (mosaico_module_lease_t) {0};
    }
    return ESP_OK;
}

static esp_err_t retry_failed_open(void *ctx)
{
    return mosaico_ir_env_close(ctx);
}

esp_err_t mosaico_ir_env_open(const mosaico_ir_env_config_t *config,
                              mosaico_ir_env_handle_t *out_handle)
{
    ESP_RETURN_ON_FALSE(out_handle, ESP_ERR_INVALID_ARG, TAG, "output handle is null");
    *out_handle = NULL;

    mosaico_ir_env_config_t active =
        config ? *config : (mosaico_ir_env_config_t)MOSAICO_IR_ENV_DEFAULT_CONFIG();
    ESP_RETURN_ON_FALSE(
        (active.slot == MOSAICO_MODULE_MGR_SLOT_AUTO ||
         (active.slot >= MOSAICO_MODULE_MGR_SLOT_LEFT && active.slot < MOSAICO_MODULE_MGR_SLOT_COUNT)) &&
            active.discovery_timeout_ms > 0 &&
            active.i2c_freq_hz > 0 && active.i2c_freq_hz <= 1000000 &&
            active.adc_oversample >= 1 && active.adc_oversample <= 64 &&
            (!active.enable_ir_rx || (active.rx_queue_depth >= 1 && active.rx_queue_depth <= 32)) &&
            (!active.allow_invalid_descriptor || active.slot != MOSAICO_MODULE_MGR_SLOT_AUTO),
        ESP_ERR_INVALID_ARG, TAG, "invalid IR & env configuration");

    ESP_RETURN_ON_ERROR(mosaico_module_mgr_init(NULL), TAG, "initialize module manager failed");

    mosaico_ir_env_handle_t handle =
        heap_caps_calloc(1, sizeof(*handle), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_NO_MEM, TAG, "allocate IR & env handle failed");
    handle->config = active;
    handle->isr_mux = (portMUX_TYPE)portMUX_INITIALIZER_UNLOCKED;
    atomic_init(&handle->mute_rx, false);
    atomic_init(&handle->allow_rx_during_tx, active.allow_rx_during_tx);
    handle->lock = xSemaphoreCreateMutex();
    if (!handle->lock) {
        heap_caps_free(handle);
        return ESP_ERR_NO_MEM;
    }

    const mosaico_module_mgr_claim_config_t claim_cfg = {
        .expected_type = MOSAICO_BOARD_TYPE_IR_ENV,
        .slot = active.slot,
        .timeout_ms = active.discovery_timeout_ms,
        .flags = active.allow_invalid_descriptor ? MOSAICO_MODULE_CLAIM_ALLOW_INVALID_DESCRIPTOR : 0U,
    };
    esp_err_t ret = mosaico_module_mgr_claim(&claim_cfg, &handle->lease);
    if (ret != ESP_OK) {
        goto fail;
    }
    handle->slot = handle->lease.slot;
    handle->subboard_claimed = true;

    const bsp_subboard_slot_t bsp_slot = (bsp_subboard_slot_t)handle->slot;
    handle->ldr_io = bsp_subboard_map_gpio(bsp_slot, IR_ENV_LEFT_LDR_GPIO);
    handle->ir_tx_io = bsp_subboard_map_gpio(bsp_slot, IR_ENV_LEFT_IR_TX_GPIO);
    handle->ir_rx_io = bsp_subboard_map_gpio(bsp_slot, IR_ENV_LEFT_IR_RX_GPIO);

    /* Immediately clamp IR_TX gate low and bind RMT TX idle-low output so Q1000 stays strictly OFF. */
    park_ir_tx_low(handle->ir_tx_io);
    ret = ensure_ir_tx_locked(handle);
    if (ret != ESP_OK) {
        goto fail;
    }

    i2c_master_bus_handle_t bus = bsp_subboard_get_i2c_bus();
    if (!bus) {
        ret = ESP_ERR_INVALID_STATE;
        goto fail;
    }
    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MOSAICO_IR_ENV_AHT30_I2C_ADDR,
        .scl_speed_hz = active.i2c_freq_hz,
    };
    ret = i2c_master_bus_add_device(bus, &dev_cfg, &handle->aht_dev);
    if (ret != ESP_OK) {
        goto fail;
    }
    ret = init_aht30(handle);
    if (ret == ESP_OK) {
        handle->aht_ready = true;
    } else if (!active.allow_invalid_descriptor) {
        goto fail;
    } else {
        ESP_LOGW(TAG, "AHT30 (0x38) not responding yet on manual slot, will retry on read");
    }

    (void)gpio_reset_pin(handle->ldr_io);
    ret = adc_oneshot_io_to_channel(handle->ldr_io, &handle->adc_unit, &handle->adc_channel);
    if (ret == ESP_OK) {
        const adc_oneshot_unit_init_cfg_t unit_cfg = {
            .unit_id = handle->adc_unit,
            .ulp_mode = ADC_ULP_MODE_DISABLE,
        };
        ret = adc_oneshot_new_unit(&unit_cfg, &handle->adc_handle);
    }
    if (ret == ESP_OK) {
        const adc_oneshot_chan_cfg_t chan_cfg = {
            .atten = IR_ENV_ADC_ATTEN,
            .bitwidth = ADC_BITWIDTH_DEFAULT,
        };
        ret = adc_oneshot_config_channel(handle->adc_handle, handle->adc_channel, &chan_cfg);
    }
    if (ret != ESP_OK) {
        goto fail;
    }

#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
    const adc_cali_curve_fitting_config_t cal_cfg = {
        .unit_id = handle->adc_unit,
        .chan = handle->adc_channel,
        .atten = IR_ENV_ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_cali_create_scheme_curve_fitting(&cal_cfg, &handle->cali_handle) != ESP_OK) {
        handle->cali_handle = NULL;
    }
#elif ADC_CALI_SCHEME_LINE_FITTING_SUPPORTED
    const adc_cali_line_fitting_config_t cal_cfg = {
        .unit_id = handle->adc_unit,
        .atten = IR_ENV_ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    if (adc_cali_create_scheme_line_fitting(&cal_cfg, &handle->cali_handle) != ESP_OK) {
        handle->cali_handle = NULL;
    }
#endif

    if (active.enable_ir_rx) {
        handle->rx_queue = xQueueCreate(active.rx_queue_depth, sizeof(mosaico_ir_env_nec_frame_t));
        if (!handle->rx_queue) {
            ret = ESP_ERR_NO_MEM;
            goto fail;
        }
        (void)gpio_reset_pin(handle->ir_rx_io);
        const gpio_config_t rx_cfg = {
            .pin_bit_mask = BIT64(handle->ir_rx_io),
            .mode = GPIO_MODE_INPUT,
            .pull_up_en = GPIO_PULLUP_ENABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_ANYEDGE,
        };
        ret = gpio_config(&rx_cfg);
        if (ret != ESP_OK) {
            goto fail;
        }
        esp_err_t isr_ret = gpio_install_isr_service(0);
        if (isr_ret != ESP_OK && isr_ret != ESP_ERR_INVALID_STATE) {
            ret = isr_ret;
            goto fail;
        }
        handle->rx_last_edge_us = esp_timer_get_time();
        ret = gpio_isr_handler_add(handle->ir_rx_io, ir_rx_gpio_isr, handle);
        if (ret != ESP_OK) {
            goto fail;
        }
        handle->rx_isr_attached = true;
    }

    ESP_LOGI(TAG, "IR & Env Sensing ready: slot=%s AHT30=0x38 LDR=%d IR_TX=%d IR_RX=%d",
             mosaico_module_mgr_slot_to_name(handle->slot),
             handle->ldr_io, handle->ir_tx_io, handle->ir_rx_io);
    *out_handle = handle;
    return ESP_OK;

fail:
    if (release_resources(handle) != ESP_OK) {
        /* Keep ownership of the lease until all resources are detached. */
        ESP_ERROR_CHECK_WITHOUT_ABORT(mosaico_module_mgr_defer_cleanup(
            &handle->lease, retry_failed_open, handle));
        return ret;
    }
    vSemaphoreDelete(handle->lock);
    heap_caps_free(handle);
    return ret;
}

static esp_err_t read_aht30(mosaico_ir_env_handle_t handle, uint8_t rx[7])
{
    esp_err_t ret = ESP_OK;
    if (!handle->aht_ready) {
        ret = init_aht30(handle);
        if (ret != ESP_OK) {
            return ret;
        }
        handle->aht_ready = true;
    }
    const uint8_t trig_cmd[3] = {0xACU, 0x33U, 0x00U};
    ret = i2c_master_transmit(handle->aht_dev, trig_cmd, sizeof(trig_cmd), AHT30_I2C_TIMEOUT_MS);
    if (ret != ESP_OK) {
        return ret;
    }

    vTaskDelay(pdMS_TO_TICKS(80));
    for (int poll = 0; poll < 5; ++poll) {
        ret = i2c_master_receive(handle->aht_dev, rx, 7, AHT30_I2C_TIMEOUT_MS);
        if (ret != ESP_OK) {
            return ret;
        }
        if ((rx[0] & 0x80U) == 0) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    if ((rx[0] & 0x80U) != 0) {
        return ESP_ERR_TIMEOUT;
    }
    if (aht30_crc8(rx, 6) != rx[6]) {
        ESP_LOGW(TAG, "AHT30 CRC mismatch");
        return ESP_ERR_INVALID_CRC;
    }

    return ESP_OK;
}

esp_err_t mosaico_ir_env_read_sensors(mosaico_ir_env_handle_t handle,
                                      mosaico_ir_env_data_t *out_data)
{
    ESP_RETURN_ON_FALSE(handle && out_data, ESP_ERR_INVALID_ARG, TAG, "invalid read arguments");

    xSemaphoreTake(handle->lock, portMAX_DELAY);
    if (handle->aht_busy || !handle->aht_dev) {
        xSemaphoreGive(handle->lock);
        return ESP_ERR_INVALID_STATE;
    }
    /* Keep the device alive without blocking IR operations during conversion. */
    handle->aht_busy = true;
    const mosaico_module_mgr_slot_t slot = handle->slot;
    xSemaphoreGive(handle->lock);
    uint8_t rx[7] = {0};
    esp_err_t ret = read_aht30(handle, rx);
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    handle->aht_busy = false;
    if (ret != ESP_OK) {
        handle->aht_ready = false;
        xSemaphoreGive(handle->lock);
        return ret;
    }
    const uint32_t raw_rh =
        ((uint32_t)rx[1] << 12) | ((uint32_t)rx[2] << 4) | ((uint32_t)(rx[3] >> 4) & 0x0FU);
    const uint32_t raw_t =
        (((uint32_t)rx[3] & 0x0FU) << 16) | ((uint32_t)rx[4] << 8) | (uint32_t)rx[5];

    int light_mv = 0;
    float light_lux = 0.0f;
    uint8_t light_pct = 0;
    ret = read_light_locked(handle, &light_mv, &light_lux, &light_pct);
    xSemaphoreGive(handle->lock);
    if (ret != ESP_OK) {
        return ret;
    }

    *out_data = (mosaico_ir_env_data_t) {
        .slot = slot,
        .temperature_c = ((float)raw_t * 200.0f) / 1048576.0f - 50.0f,
        .humidity_rh = ((float)raw_rh * 100.0f) / 1048576.0f,
        .light_mv = light_mv,
        .light_lux_approx = light_lux,
        .light_percent = light_pct,
    };
    return ESP_OK;
}

esp_err_t mosaico_ir_env_read_light(mosaico_ir_env_handle_t handle,
                                    int *out_mv,
                                    uint8_t *out_percent)
{
    ESP_RETURN_ON_FALSE(handle && (out_mv || out_percent),
                        ESP_ERR_INVALID_ARG, TAG, "invalid light read arguments");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    esp_err_t ret = read_light_locked(handle, out_mv, NULL, out_percent);
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_ir_env_set_rx_during_tx(mosaico_ir_env_handle_t handle, bool enable)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    atomic_store_explicit(&handle->allow_rx_during_tx, enable, memory_order_relaxed);
    return ESP_OK;
}

esp_err_t mosaico_ir_env_send_nec_ext(mosaico_ir_env_handle_t handle,
                                      uint16_t address,
                                      uint8_t command)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");

    xSemaphoreTake(handle->lock, portMAX_DELAY);
    const size_t n = build_nec_symbols(handle, address, command);
    esp_err_t ret = transmit_symbols_locked(handle, n, false);
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_ir_env_send_nec(mosaico_ir_env_handle_t handle,
                                  uint8_t address,
                                  uint8_t command)
{
    const uint16_t addr_word = (uint16_t)address | ((uint16_t)((uint8_t)~address) << 8);
    return mosaico_ir_env_send_nec_ext(handle, addr_word, command);
}

esp_err_t mosaico_ir_env_receive_nec(mosaico_ir_env_handle_t handle,
                                     mosaico_ir_env_nec_frame_t *out_frame,
                                     uint32_t timeout_ms)
{
    ESP_RETURN_ON_FALSE(handle && out_frame, ESP_ERR_INVALID_ARG, TAG, "invalid receive arguments");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    if (!handle->rx_queue) {
        xSemaphoreGive(handle->lock);
        return ESP_ERR_INVALID_STATE;
    }
    handle->rx_waiters++;
    xSemaphoreGive(handle->lock);
    const BaseType_t ok = xQueueReceive(handle->rx_queue, out_frame, pdMS_TO_TICKS(timeout_ms));
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    handle->rx_waiters--;
    xSemaphoreGive(handle->lock);
    return ok == pdTRUE ? ESP_OK : ESP_ERR_TIMEOUT;
}

esp_err_t mosaico_ir_env_clear_rx_queue(mosaico_ir_env_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle && handle->rx_queue, ESP_ERR_INVALID_STATE, TAG, "IR RX is disabled");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    xQueueReset(handle->rx_queue);
    xSemaphoreGive(handle->lock);
    return ESP_OK;
}

static bool learning_locked(mosaico_ir_env_handle_t handle)
{
    portENTER_CRITICAL(&handle->isr_mux);
    const bool active = handle->learn_active || handle->learn_ready;
    portEXIT_CRITICAL(&handle->isr_mux);
    return active;
}

static void cancel_learning_locked(mosaico_ir_env_handle_t handle)
{
    portENTER_CRITICAL(&handle->isr_mux);
    handle->learn_active = false;
    handle->learn_capturing = false;
    handle->learn_ready = false;
    handle->learn_count = 0;
    portEXIT_CRITICAL(&handle->isr_mux);
}

esp_err_t mosaico_ir_env_learn_start(mosaico_ir_env_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    const bool ready = handle->rx_isr_attached && !handle->learn_waiting;
    if (ready) {
        arm_learn_state(handle);
    }
    xSemaphoreGive(handle->lock);
    return ready ? ESP_OK : ESP_ERR_INVALID_STATE;
}

esp_err_t mosaico_ir_env_learn_cancel(mosaico_ir_env_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    cancel_learning_locked(handle);
    xSemaphoreGive(handle->lock);
    return ESP_OK;
}

esp_err_t mosaico_ir_env_learn_poll(mosaico_ir_env_handle_t handle,
                                    mosaico_ir_env_learned_code_t *out_code)
{
    ESP_RETURN_ON_FALSE(handle && out_code, ESP_ERR_INVALID_ARG, TAG, "invalid learn_poll arguments");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    esp_err_t ret = ESP_ERR_INVALID_STATE;
    if (!handle->learn_waiting && learning_locked(handle)) {
        ret = harvest_learn_state(handle, out_code) ? ESP_OK : ESP_ERR_TIMEOUT;
    }
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_ir_env_learn_wait(mosaico_ir_env_handle_t handle,
                                    uint32_t timeout_ms,
                                    mosaico_ir_env_learned_code_t *out_code)
{
    ESP_RETURN_ON_FALSE(handle && out_code, ESP_ERR_INVALID_ARG, TAG, "invalid learn_wait arguments");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    if (!handle->rx_isr_attached || handle->learn_waiting || learning_locked(handle)) {
        xSemaphoreGive(handle->lock);
        return ESP_ERR_INVALID_STATE;
    }
    handle->learn_waiting = true;
    arm_learn_state(handle);
    const int64_t deadline = esp_timer_get_time() + (timeout_ms ? timeout_ms : 5000U) * 1000LL;
    esp_err_t ret = ESP_ERR_INVALID_STATE;
    while (learning_locked(handle)) {
        if (harvest_learn_state(handle, out_code)) {
            ret = ESP_OK;
            break;
        }
        if (esp_timer_get_time() >= deadline) {
            cancel_learning_locked(handle);
            ret = ESP_ERR_TIMEOUT;
            break;
        }
        xSemaphoreGive(handle->lock);
        vTaskDelay(pdMS_TO_TICKS(15) ? pdMS_TO_TICKS(15) : 1);
        xSemaphoreTake(handle->lock, portMAX_DELAY);
    }
    handle->learn_waiting = false;
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_ir_env_send_learned(mosaico_ir_env_handle_t handle,
                                      const mosaico_ir_env_learned_code_t *code)
{
    ESP_RETURN_ON_FALSE(handle && code && code->valid &&
                        code->pulse_count <= MOSAICO_IR_ENV_MAX_RAW_PULSES,
                        ESP_ERR_INVALID_ARG, TAG, "invalid learned code");

    xSemaphoreTake(handle->lock, portMAX_DELAY);
    size_t n = 0;
    esp_err_t ret = ESP_OK;
    if (code->pulse_count >= IR_LEARN_MIN_PULSES) {
        ret = build_raw_symbols(handle, code->pulses_us, code->pulse_count, &n);
    } else if (code->has_nec) {
        const uint16_t raw_addr = code->nec.extended
                                      ? code->nec.address
                                      : (uint16_t)((code->nec.address & 0xFFU) |
                                                   ((uint16_t)((uint8_t)~(code->nec.address & 0xFFU)) << 8));
        n = build_nec_symbols(handle, raw_addr, code->nec.command);
    } else {
        ret = ESP_ERR_INVALID_ARG;
    }

    if (ret == ESP_OK) {
        ret = transmit_symbols_locked(handle, n, false);
    }
    xSemaphoreGive(handle->lock);
    return ret;
}

esp_err_t mosaico_ir_env_loopback_test(mosaico_ir_env_handle_t handle,
                                       uint16_t address,
                                       uint8_t command,
                                       bool extended,
                                       uint32_t timeout_ms,
                                       mosaico_ir_env_loopback_result_t *out_result)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    ESP_RETURN_ON_FALSE(handle->rx_isr_attached && handle->rx_queue,
                        ESP_ERR_INVALID_STATE, TAG, "IR RX must be enabled for loopback test");

    const uint16_t expected_addr = extended ? address : (uint16_t)(address & 0xFFU);
    const uint16_t raw_addr_word = extended
                                       ? address
                                       : (uint16_t)(expected_addr | ((uint16_t)((uint8_t)~expected_addr) << 8));
    const uint32_t window_ms = timeout_ms > 0 ? timeout_ms : 200U;

    mosaico_ir_env_loopback_result_t res = {
        .tx_address = expected_addr,
        .tx_command = command,
        .tx_extended = extended,
        .tx_pulses = 67U,
    };

    xSemaphoreTake(handle->lock, portMAX_DELAY);
    if (handle->rx_waiters || handle->learn_waiting || learning_locked(handle)) {
        xSemaphoreGive(handle->lock);
        return ESP_ERR_INVALID_STATE;
    }
    xQueueReset(handle->rx_queue);
    portENTER_CRITICAL(&handle->isr_mux);
    handle->rx_state = NEC_RX_IDLE;
    handle->rx_last_edge_us = esp_timer_get_time();
    portEXIT_CRITICAL(&handle->isr_mux);
    arm_learn_state(handle);

    const int64_t t_start = esp_timer_get_time();
    const size_t sym_cnt = build_nec_symbols(handle, raw_addr_word, command);
    esp_err_t tx_err = transmit_symbols_locked(handle, sym_cnt, true);
    if (tx_err != ESP_OK) {
        cancel_learning_locked(handle);
        xSemaphoreGive(handle->lock);
        if (out_result) {
            *out_result = res;
        }
        return tx_err;
    }

    const int64_t elapsed_ms = (esp_timer_get_time() - t_start) / 1000LL;
    const uint32_t rem_ms = (elapsed_ms < (int64_t)window_ms) ? (uint32_t)((int64_t)window_ms - elapsed_ms) : 25U;

    mosaico_ir_env_nec_frame_t rx = {0};
    if (xQueueReceive(handle->rx_queue, &rx, pdMS_TO_TICKS(rem_ms)) == pdTRUE) {
        res.latency_us = (uint32_t)(esp_timer_get_time() - t_start);
        res.rx_received = true;
        res.rx_frame = rx;
        res.rx_matched = (!rx.is_repeat &&
                          rx.extended == extended &&
                          rx.address == expected_addr &&
                          rx.command == command);
    }

    portENTER_CRITICAL(&handle->isr_mux);
    res.rx_pulses = handle->learn_count;
    handle->learn_active = false;
    handle->learn_capturing = false;
    handle->learn_ready = false;
    portEXIT_CRITICAL(&handle->isr_mux);
    xSemaphoreGive(handle->lock);

    if (out_result) {
        *out_result = res;
    }
    if (!res.rx_received) {
        return ESP_ERR_TIMEOUT;
    }
    return res.rx_matched ? ESP_OK : ESP_ERR_INVALID_RESPONSE;
}

esp_err_t mosaico_ir_env_loopback_learned(mosaico_ir_env_handle_t handle,
                                          const mosaico_ir_env_learned_code_t *code,
                                          uint32_t timeout_ms,
                                          mosaico_ir_env_loopback_result_t *out_result)
{
    ESP_RETURN_ON_FALSE(handle && code && code->valid &&
                        code->pulse_count <= MOSAICO_IR_ENV_MAX_RAW_PULSES,
                        ESP_ERR_INVALID_ARG, TAG, "invalid loopback_learned args");
    ESP_RETURN_ON_FALSE(code->pulse_count >= IR_LEARN_MIN_PULSES || code->has_nec,
                        ESP_ERR_INVALID_ARG, TAG, "loopback code has too few pulses");
    ESP_RETURN_ON_FALSE(handle->rx_isr_attached && handle->rx_queue,
                        ESP_ERR_INVALID_STATE, TAG, "IR RX must be enabled for loopback test");

    if (code->pulse_count < IR_LEARN_MIN_PULSES) {
        return mosaico_ir_env_loopback_test(handle, code->nec.address, code->nec.command,
                                            code->nec.extended, timeout_ms, out_result);
    }

    const uint32_t window_ms = timeout_ms > 0 ? timeout_ms : 250U;
    mosaico_ir_env_loopback_result_t res = {
        .tx_address = code->has_nec ? code->nec.address : 0U,
        .tx_command = code->has_nec ? code->nec.command : 0U,
        .tx_extended = code->has_nec ? code->nec.extended : false,
        .tx_pulses = code->pulse_count,
    };

    xSemaphoreTake(handle->lock, portMAX_DELAY);
    if (handle->rx_waiters || handle->learn_waiting || learning_locked(handle)) {
        xSemaphoreGive(handle->lock);
        return ESP_ERR_INVALID_STATE;
    }
    size_t sym_cnt = 0;
    esp_err_t enc_err = build_raw_symbols(handle, code->pulses_us, code->pulse_count, &sym_cnt);
    if (enc_err != ESP_OK) {
        xSemaphoreGive(handle->lock);
        if (out_result) {
            *out_result = res;
        }
        return enc_err;
    }

    xQueueReset(handle->rx_queue);
    portENTER_CRITICAL(&handle->isr_mux);
    handle->rx_state = NEC_RX_IDLE;
    handle->rx_last_edge_us = esp_timer_get_time();
    portEXIT_CRITICAL(&handle->isr_mux);
    arm_learn_state(handle);

    const int64_t t_start = esp_timer_get_time();
    esp_err_t tx_err = transmit_symbols_locked(handle, sym_cnt, true);
    if (tx_err != ESP_OK) {
        cancel_learning_locked(handle);
        xSemaphoreGive(handle->lock);
        if (out_result) {
            *out_result = res;
        }
        return tx_err;
    }

    /* Wait for trailing idle gap so raw pulse harvest finalizes cleanly. */
    const TickType_t wait_start = xTaskGetTickCount();
    bool captured_nec = false;
    while ((xTaskGetTickCount() - wait_start) < pdMS_TO_TICKS(window_ms)) {
        if (harvest_learn_state(handle, NULL)) {
            res.latency_us = (uint32_t)(esp_timer_get_time() - t_start);
            /* Harvest disarmed the ISR. Only metadata is needed for loopback. */
            res.rx_pulses = handle->learn_count;
            res.rx_received = true;
            captured_nec = handle->learn_has_nec;
            if (captured_nec) {
                res.rx_frame = handle->learn_nec;
            }
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
    cancel_learning_locked(handle);

    mosaico_ir_env_nec_frame_t q_rx = {0};
    if (xQueueReceive(handle->rx_queue, &q_rx, 0) == pdTRUE && !res.rx_frame.command && !code->has_nec) {
        res.rx_frame = q_rx;
    }
    xSemaphoreGive(handle->lock);

    if (res.rx_received) {
        if (code->has_nec) {
            res.rx_matched = (captured_nec &&
                              res.rx_frame.extended == code->nec.extended &&
                              res.rx_frame.address == code->nec.address &&
                              res.rx_frame.command == code->nec.command);
        } else {
            const int diff = abs((int)res.rx_pulses - (int)res.tx_pulses);
            res.rx_matched = (res.rx_pulses >= IR_LEARN_MIN_PULSES) && (diff <= 4);
        }
    }

    if (out_result) {
        *out_result = res;
    }
    if (!res.rx_received) {
        return ESP_ERR_TIMEOUT;
    }
    return res.rx_matched ? ESP_OK : ESP_ERR_INVALID_RESPONSE;
}

esp_err_t mosaico_ir_env_get_slot(mosaico_ir_env_handle_t handle,
                                  mosaico_module_mgr_slot_t *out_slot)
{
    ESP_RETURN_ON_FALSE(handle && out_slot, ESP_ERR_INVALID_ARG, TAG, "invalid slot query");
    *out_slot = handle->slot;
    return ESP_OK;
}

esp_err_t mosaico_ir_env_close(mosaico_ir_env_handle_t handle)
{
    ESP_RETURN_ON_FALSE(handle, ESP_ERR_INVALID_ARG, TAG, "handle is null");
    xSemaphoreTake(handle->lock, portMAX_DELAY);
    if (handle->rx_waiters || handle->learn_waiting || handle->aht_busy) {
        xSemaphoreGive(handle->lock);
        return ESP_ERR_INVALID_STATE;
    }
    const mosaico_module_mgr_slot_t slot = handle->slot;
    esp_err_t ret = release_resources(handle);
    if (ret != ESP_OK) {
        xSemaphoreGive(handle->lock);
        return ret;
    }
    xSemaphoreGive(handle->lock);
    vSemaphoreDelete(handle->lock);
    heap_caps_free(handle);
    ESP_LOGI(TAG, "IR & Env Sensing closed: slot=%s", mosaico_module_mgr_slot_to_name(slot));
    return ESP_OK;
}
