/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file main.c
 * @brief FSV9512 / WS1850S full-protocol NFC reader (ISO 14443-A/B, Type 2,
 *        MIFARE Classic, ISO 14443-4, FeliCa) and Type 2 NDEF writer on ESP-Mosaico.
 */

#include <ctype.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "bsp/esp_mosaico.h"
#include "bsp/power.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/ledc.h"
#include "driver/rtc_io.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_sleep.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "ndef_type2.h"
#include "nfc_driver.h"
#include "nfc_ui.h"
#include "sdkconfig.h"

#if CONFIG_ULP_COPROC_TYPE_LP_CORE
#include "lp_core_i2c.h"
#include "lp_core_nfc.h"
#include "ulp_lp_core.h"

extern const uint8_t lp_core_nfc_bin_start[] asm("_binary_lp_core_nfc_bin_start");
extern const uint8_t lp_core_nfc_bin_end[]   asm("_binary_lp_core_nfc_bin_end");
#endif

static const char *TAG = "nfc_module";

#define POWER_SETTLE_MS       25
#define RETRY_INTERVAL_MS     1000
#define REMOVE_DEBOUNCE_POLLS 2
#define MAX_CONSECUTIVE_ERRS  5

/* Subboard connector H12 NFC_IRQ pins (both are RTC/LP GPIOs on ESP32-S31):
 * GPIO4 on left slot, GPIO5 on right slot. */
#define NFC_SUBBOARD_IRQ_GPIO_LEFT   GPIO_NUM_4
#define NFC_SUBBOARD_IRQ_GPIO_RIGHT  GPIO_NUM_5
#define NFC_SUBBOARD_IRQ_WAKE_MASK   ((1ULL << NFC_SUBBOARD_IRQ_GPIO_LEFT) | (1ULL << NFC_SUBBOARD_IRQ_GPIO_RIGHT))

/* Subboard connector H8 LED (active-high via 2.2 kOhm):
 * GPIO12 when plugged into the left slot, GPIO10 when plugged into the right slot.
 * Use LEDC_TIMER_2 / CH2 / CH3 so we never collide with bsp_motor (TIMER_0/CH0)
 * or VCC_3V3_RAMP (TIMER_1/CH1). */
#define NFC_SUBBOARD_LED_GPIO_LEFT   GPIO_NUM_12
#define NFC_SUBBOARD_LED_GPIO_RIGHT  GPIO_NUM_10
#define NFC_SUBBOARD_LED_MODE        LEDC_LOW_SPEED_MODE
#define NFC_SUBBOARD_LED_TIMER       LEDC_TIMER_2
#define NFC_SUBBOARD_LED_CH_LEFT     LEDC_CHANNEL_2
#define NFC_SUBBOARD_LED_CH_RIGHT    LEDC_CHANNEL_3
#define NFC_SUBBOARD_LED_RES         LEDC_TIMER_10_BIT
#define NFC_SUBBOARD_LED_MAX_DUTY    1023U
#define NFC_SUBBOARD_LED_FREQ_HZ     5000U
#define NFC_SUBBOARD_LED_TICK_US     20000U  /* 50 Hz smooth proximity fading & blink */

/* Full-brightness double-blink schedule (each entry is one 20 ms tick):
 * 60 ms off -> 60 ms full ON (blink 1) -> 60 ms off -> 60 ms full ON (blink 2) -> 80 ms off,
 * then smoothly return to the live proximity brightness (or OFF if removed). */
static const uint16_t s_read_ok_blink_ticks[] = {
    0, 0, 0,
    1023, 1023, 1023,
    0, 0, 0,
    1023, 1023, 1023,
    0, 0, 0, 0,
};

static bool s_led_available;
static bool s_motor_available;
static volatile bool s_ui_init_done;
static volatile bool s_display_waking;
static bool s_sub_led_ready;
static uint32_t s_sub_led_target_duty;
static uint32_t s_sub_led_cur_duty;
static uint32_t s_sub_led_applied_duty = UINT32_MAX;
static bool s_sub_led_blink_active;
static size_t s_sub_led_blink_tick;
static esp_timer_handle_t s_sub_led_timer;
static portMUX_TYPE s_sub_led_lock = portMUX_INITIALIZER_UNLOCKED;

static const nfc_preset_info_t s_presets[NFC_PRESET_COUNT] = {
    [NFC_PRESET_URL_1] = {
        .badge = "NDEF URI",
        .title = "Espressif",
        .subtitle = CONFIG_NFC_MODULE_PRESET_URL_1,
    },
    [NFC_PRESET_TEXT] = {
        .badge = "NDEF TEXT",
        .title = "Greeting",
        .subtitle = CONFIG_NFC_MODULE_PRESET_TEXT,
    },
    [NFC_PRESET_URL_2] = {
        .badge = "WEB PLAY",
        .title = "Bilibili Web Play",
        .subtitle = CONFIG_NFC_MODULE_PRESET_URL_2,
    },
    [NFC_PRESET_CLEAR] = {
        .badge = "FORMAT",
        .title = "Clear Tag",
        .subtitle = "Empty NDEF (03 00 FE)",
    },
};

typedef struct {
    const char *name;
    uint8_t key[6];
} mifare_default_key_t;

static const mifare_default_key_t s_mifare_keys[] = {
    {"FF..FF", {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}},
    {"A0..A5", {0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5}},
    {"D3..F7", {0xD3, 0xF7, 0xD3, 0xF7, 0xD3, 0xF7}},
};

static void subboard_led_apply_duty(uint32_t duty)
{
    if (!s_sub_led_ready) {
        return;
    }
    if (duty > NFC_SUBBOARD_LED_MAX_DUTY) {
        duty = NFC_SUBBOARD_LED_MAX_DUTY;
    }
    if (duty == s_sub_led_applied_duty) {
        return;
    }
    s_sub_led_applied_duty = duty;
    (void)ledc_set_duty(NFC_SUBBOARD_LED_MODE, NFC_SUBBOARD_LED_CH_LEFT, duty);
    (void)ledc_update_duty(NFC_SUBBOARD_LED_MODE, NFC_SUBBOARD_LED_CH_LEFT);
    (void)ledc_set_duty(NFC_SUBBOARD_LED_MODE, NFC_SUBBOARD_LED_CH_RIGHT, duty);
    (void)ledc_update_duty(NFC_SUBBOARD_LED_MODE, NFC_SUBBOARD_LED_CH_RIGHT);
}

static uint32_t strength_to_gamma_duty(uint8_t strength_pct)
{
    if (strength_pct == 0) {
        return 0;
    }
    if (strength_pct > 100U) {
        strength_pct = 100U;
    }
    /* Quadratic gamma curve gives clear perceptual separation from dim far-edge (~2.8%)
     * up to full brightness (100%) when touching the antenna. */
    const uint32_t s = strength_pct;
    return 14U + (s * s * (NFC_SUBBOARD_LED_MAX_DUTY - 14U)) / 10000U;
}

static void subboard_led_timer_cb(void *arg)
{
    (void)arg;
    uint32_t output_duty = 0;

    portENTER_CRITICAL(&s_sub_led_lock);
    if (s_sub_led_blink_active) {
        if (s_sub_led_blink_tick < sizeof(s_read_ok_blink_ticks) / sizeof(s_read_ok_blink_ticks[0])) {
            output_duty = s_read_ok_blink_ticks[s_sub_led_blink_tick];
            ++s_sub_led_blink_tick;
        } else {
            s_sub_led_blink_active = false;
            s_sub_led_cur_duty = 0;
            output_duty = 0;
        }
    } else {
        const int32_t diff = (int32_t)s_sub_led_target_duty - (int32_t)s_sub_led_cur_duty;
        if (diff > -12 && diff < 12) {
            s_sub_led_cur_duty = s_sub_led_target_duty;
        } else {
            int32_t step = diff / 3;
            if (step == 0) {
                step = (diff > 0) ? 1 : -1;
            }
            s_sub_led_cur_duty = (uint32_t)((int32_t)s_sub_led_cur_duty + step);
        }
        output_duty = s_sub_led_cur_duty;
    }
    portEXIT_CRITICAL(&s_sub_led_lock);

    subboard_led_apply_duty(output_duty);
}

static void init_subboard_led(void)
{
    (void)gpio_hold_dis(NFC_SUBBOARD_LED_GPIO_LEFT);
    (void)gpio_sleep_sel_dis(NFC_SUBBOARD_LED_GPIO_LEFT);
    (void)gpio_hold_dis(NFC_SUBBOARD_LED_GPIO_RIGHT);
    (void)gpio_sleep_sel_dis(NFC_SUBBOARD_LED_GPIO_RIGHT);

    const ledc_timer_config_t timer_cfg = {
        .speed_mode = NFC_SUBBOARD_LED_MODE,
        .duty_resolution = NFC_SUBBOARD_LED_RES,
        .timer_num = NFC_SUBBOARD_LED_TIMER,
        .freq_hz = NFC_SUBBOARD_LED_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    if (ledc_timer_config(&timer_cfg) != ESP_OK) {
        ESP_LOGW(TAG, "Configure subboard LED PWM timer failed");
        return;
    }

    const ledc_channel_config_t channels[2] = {
        {
            .gpio_num = NFC_SUBBOARD_LED_GPIO_LEFT,
            .speed_mode = NFC_SUBBOARD_LED_MODE,
            .channel = NFC_SUBBOARD_LED_CH_LEFT,
            .intr_type = LEDC_INTR_DISABLE,
            .timer_sel = NFC_SUBBOARD_LED_TIMER,
            .duty = 0,
            .hpoint = 0,
        },
        {
            .gpio_num = NFC_SUBBOARD_LED_GPIO_RIGHT,
            .speed_mode = NFC_SUBBOARD_LED_MODE,
            .channel = NFC_SUBBOARD_LED_CH_RIGHT,
            .intr_type = LEDC_INTR_DISABLE,
            .timer_sel = NFC_SUBBOARD_LED_TIMER,
            .duty = 0,
            .hpoint = 0,
        },
    };
    for (size_t i = 0; i < 2; ++i) {
        if (ledc_channel_config(&channels[i]) != ESP_OK) {
            ESP_LOGW(TAG, "Configure subboard LED PWM GPIO%d failed", channels[i].gpio_num);
            return;
        }
    }

    const esp_timer_create_args_t timer_args = {
        .callback = subboard_led_timer_cb,
        .name = "nfc_sub_led",
    };
    if (esp_timer_create(&timer_args, &s_sub_led_timer) != ESP_OK) {
        ESP_LOGW(TAG, "Create subboard LED timer failed");
        return;
    }

    s_sub_led_ready = true;
    subboard_led_apply_duty(0);
    if (esp_timer_start_periodic(s_sub_led_timer, NFC_SUBBOARD_LED_TICK_US) != ESP_OK) {
        ESP_LOGW(TAG, "Start subboard LED timer failed");
        return;
    }
    ESP_LOGI(TAG, "Subboard LED PWM ready (GPIO%d/%d, 5 kHz, proximity dimming + double-blink)",
             (int)NFC_SUBBOARD_LED_GPIO_LEFT, (int)NFC_SUBBOARD_LED_GPIO_RIGHT);
}

static void subboard_led_set_proximity(uint8_t strength_pct)
{
    if (!s_sub_led_ready) {
        return;
    }
    const uint32_t duty = strength_to_gamma_duty(strength_pct);
    portENTER_CRITICAL(&s_sub_led_lock);
    s_sub_led_target_duty = duty;
    portEXIT_CRITICAL(&s_sub_led_lock);
}

static void subboard_led_blink_success(void)
{
    if (!s_sub_led_ready) {
        return;
    }
    portENTER_CRITICAL(&s_sub_led_lock);
    s_sub_led_blink_active = true;
    s_sub_led_blink_tick = 0;
    portEXIT_CRITICAL(&s_sub_led_lock);
}

static void subboard_led_reset(void)
{
    if (!s_sub_led_ready) {
        return;
    }
    portENTER_CRITICAL(&s_sub_led_lock);
    s_sub_led_target_duty = 0;
    s_sub_led_cur_duty = 0;
    s_sub_led_blink_active = false;
    s_sub_led_blink_tick = 0;
    portEXIT_CRITICAL(&s_sub_led_lock);
    subboard_led_apply_duty(0);
}

static void subboard_led_prepare_sleep(void)
{
    if (!s_sub_led_ready) {
        return;
    }
    if (s_sub_led_timer) {
        (void)esp_timer_stop(s_sub_led_timer);
    }
    subboard_led_reset();
    (void)ledc_stop(NFC_SUBBOARD_LED_MODE, NFC_SUBBOARD_LED_CH_LEFT, 0);
    (void)ledc_stop(NFC_SUBBOARD_LED_MODE, NFC_SUBBOARD_LED_CH_RIGHT, 0);
}

static void subboard_led_resume(void)
{
    if (!s_sub_led_ready) {
        return;
    }
    s_sub_led_applied_duty = UINT32_MAX;
    subboard_led_reset();
    if (s_sub_led_timer) {
        (void)esp_timer_start_periodic(s_sub_led_timer, NFC_SUBBOARD_LED_TICK_US);
    }
}

static void ui_init_task(void *arg)
{
    (void)arg;
    esp_err_t ret = nfc_ui_init(s_presets);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Async NFC UI init failed: %s", esp_err_to_name(ret));
    }
    s_ui_init_done = true;
    vTaskDelete(NULL);
}

static void display_wake_task(void *arg)
{
    (void)arg;
#if CONFIG_BSP_DISPLAY_ENABLE
    esp_err_t ret = bsp_display_on();
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "CO5300 display on after light sleep failed: %s", esp_err_to_name(ret));
    }
#endif
    s_display_waking = false;
    vTaskDelete(NULL);
}

static void release_lp_gpios_to_hp(void)
{
    static const gpio_num_t lp_pins[] = {
        BSP_SUBBOARD_I2C_SDA,
        BSP_SUBBOARD_I2C_SCL,
        NFC_SUBBOARD_IRQ_GPIO_LEFT,
        NFC_SUBBOARD_IRQ_GPIO_RIGHT,
    };
    for (size_t i = 0; i < sizeof(lp_pins) / sizeof(lp_pins[0]); ++i) {
        (void)rtc_gpio_hold_dis(lp_pins[i]);
        (void)rtc_gpio_deinit(lp_pins[i]);
    }
}

static esp_err_t open_subboard_i2c_bus(i2c_master_bus_handle_t *out_bus, bool *out_owned)
{
    bsp_board_variant_t variant = BSP_BOARD_VARIANT_V1_2;
    ESP_RETURN_ON_ERROR(bsp_board_variant_get(&variant), TAG, "get board variant failed");
    if (variant == BSP_BOARD_VARIANT_V1_0) {
        ESP_RETURN_ON_ERROR(bsp_i2c_init(), TAG, "init shared v1.0 I2C bus failed");
        *out_bus = bsp_i2c_get_handle();
        *out_owned = false;
        return (*out_bus != NULL) ? ESP_OK : ESP_ERR_INVALID_STATE;
    }

    (void)gpio_reset_pin(BSP_SUBBOARD_I2C_SDA);
    (void)gpio_reset_pin(BSP_SUBBOARD_I2C_SCL);
    const i2c_master_bus_config_t config = {
        .i2c_port = BSP_SUBBOARD_I2C_PORT_V1_2,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .sda_io_num = BSP_SUBBOARD_I2C_SDA,
        .scl_io_num = BSP_SUBBOARD_I2C_SCL,
        .flags.enable_internal_pullup = true,
        .glitch_ignore_cnt = 7,
    };
    ESP_RETURN_ON_ERROR(i2c_new_master_bus(&config, out_bus), TAG, "create subboard I2C bus failed");
    *out_owned = true;
    return ESP_OK;
}

static void close_subboard_i2c_bus(i2c_master_bus_handle_t *bus_inout, bool owned)
{
    if (owned && bus_inout && *bus_inout) {
        esp_err_t ret = i2c_del_master_bus(*bus_inout);
        if (ret != ESP_OK) {
            ESP_LOGW(TAG, "Delete HP subboard I2C bus failed: %s", esp_err_to_name(ret));
        }
        *bus_inout = NULL;
    }
}

static void handle_boot_lp_cleanup(void)
{
#if CONFIG_ULP_COPROC_TYPE_LP_CORE
    /* Stop any lingering LP Core state after reset and hand GPIO0/1/4/5 back to HP. */
    ulp_lp_core_stop();
#endif
    release_lp_gpios_to_hp();
}

#if CONFIG_NFC_MODULE_IDLE_SLEEP_SEC > 0
static void configure_irq_wake_pin(gpio_num_t pin)
{
    (void)gpio_sleep_sel_dis(pin);
    (void)rtc_gpio_init(pin);
    (void)rtc_gpio_set_direction(pin, RTC_GPIO_MODE_INPUT_ONLY);
    (void)rtc_gpio_pullup_dis(pin);
    (void)rtc_gpio_pulldown_en(pin);
}

static esp_err_t enter_nfc_irq_light_sleep(nfc_dev_handle_t *nfc_inout,
                                           i2c_master_bus_handle_t *i2c_bus_inout,
                                           bool i2c_bus_owned,
                                           uint8_t i2c_addr)
{
    ESP_LOGI(TAG, "No card detected for %d s -> entering light sleep (NFC IRQ wake on GPIO%d/GPIO%d)...",
             CONFIG_NFC_MODULE_IDLE_SLEEP_SEC,
             (int)NFC_SUBBOARD_IRQ_GPIO_LEFT, (int)NFC_SUBBOARD_IRQ_GPIO_RIGHT);

    /* Wait for any in-flight display init or wake task on Core 1 before pausing display. */
    for (unsigned waited = 0; (!s_ui_init_done || s_display_waking) && waited < 300U; ++waited) {
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    subboard_led_prepare_sleep();

#if CONFIG_BSP_DISPLAY_ENABLE
    esp_err_t disp_ret = bsp_display_off();
    if (disp_ret != ESP_OK) {
        ESP_LOGW(TAG, "CO5300 display off before light sleep failed: %s", esp_err_to_name(disp_ret));
    }
#endif

    if (*nfc_inout) {
        esp_err_t ret = nfc_driver_prepare_irq_sleep(*nfc_inout);
        if (ret != ESP_OK) {
            ESP_LOGW(TAG, "Prepare NFC IRQ sleep registers failed: %s", esp_err_to_name(ret));
        }
        (void)nfc_driver_del(*nfc_inout);
        *nfc_inout = NULL;
    }

    /* Release HP I2C bus on GPIO0/GPIO1 so LP_I2C can take over during light sleep. */
    close_subboard_i2c_bus(i2c_bus_inout, i2c_bus_owned);

    /* Configure GPIO4/GPIO5 as active-high EXT1 wake inputs with internal pulldown
     * so an empty slot never floats high and causes false wakeups. */
    configure_irq_wake_pin(NFC_SUBBOARD_IRQ_GPIO_LEFT);
    configure_irq_wake_pin(NFC_SUBBOARD_IRQ_GPIO_RIGHT);
    ESP_LOGI(TAG, "IRQ pin idle levels before light sleep: GPIO%d=%d GPIO%d=%d",
             (int)NFC_SUBBOARD_IRQ_GPIO_LEFT, rtc_gpio_get_level(NFC_SUBBOARD_IRQ_GPIO_LEFT),
             (int)NFC_SUBBOARD_IRQ_GPIO_RIGHT, rtc_gpio_get_level(NFC_SUBBOARD_IRQ_GPIO_RIGHT));

    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
    ESP_ERROR_CHECK(esp_sleep_enable_ext1_wakeup_io(NFC_SUBBOARD_IRQ_WAKE_MASK, ESP_EXT1_WAKEUP_ANY_HIGH));
    /* Keep RTC/LP peripheral domain powered during light sleep so LP Core,
     * LP_TIMER, LP_I2C, and GPIO4/GPIO5 internal pulldowns stay active even
     * though HP wakeup is driven solely by hardware EXT1 (NFC_IRQ). */
    ESP_ERROR_CHECK(esp_sleep_pd_config(ESP_PD_DOMAIN_RTC_PERIPH, ESP_PD_OPTION_ON));

#if CONFIG_ULP_COPROC_TYPE_LP_CORE
    (void)gpio_sleep_sel_dis(BSP_SUBBOARD_I2C_SDA);
    (void)gpio_sleep_sel_dis(BSP_SUBBOARD_I2C_SCL);

    const lp_core_i2c_cfg_t lp_i2c_cfg = {
        .i2c_pin_cfg = {
            .sda_io_num = BSP_SUBBOARD_I2C_SDA,
            .scl_io_num = BSP_SUBBOARD_I2C_SCL,
            .sda_pullup_en = true,
            .scl_pullup_en = true,
        },
        .i2c_timing_cfg = {
            .clk_speed_hz = CONFIG_NFC_MODULE_I2C_CLOCK_HZ,
        },
        .i2c_src_clk = LP_I2C_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(lp_core_i2c_master_init(LP_I2C_NUM_0, &lp_i2c_cfg));

    ESP_ERROR_CHECK(ulp_lp_core_load_binary(lp_core_nfc_bin_start,
                                            (size_t)(lp_core_nfc_bin_end - lp_core_nfc_bin_start)));
    ulp_lp_nfc_i2c_addr = i2c_addr;
    ulp_lp_nfc_poll_count = 0;
    ulp_lp_nfc_irq_fired = 0;
    ulp_lp_nfc_i2c_errors = 0;
    ulp_lp_nfc_version = 0;
    ulp_lp_nfc_power_lost = 0;
    ulp_lp_nfc_last_atqa = 0;

    ulp_lp_core_cfg_t lp_cfg = {
        .wakeup_source = ULP_LP_CORE_WAKEUP_SOURCE_LP_TIMER,
        .lp_timer_sleep_duration_us = (uint32_t)CONFIG_NFC_MODULE_SLEEP_POLL_MS * 1000U,
    };
    ESP_ERROR_CHECK(ulp_lp_core_run(&lp_cfg));
    ESP_LOGI(TAG, "LP Core NFC monitor started (I2C=0x%02X, period=%d ms); entering light sleep with VCC_3V3 on",
             (unsigned)i2c_addr, CONFIG_NFC_MODULE_SLEEP_POLL_MS);
#endif

    /* Keep VCC_3V3 (GPIO60 active-low) solidly powered in light sleep: disable
     * automatic sleep-state pin isolation and hold GPIO60 LOW. */
    (void)gpio_sleep_sel_dis(BSP_POWER_VCC_3V3_CTRL);
    (void)gpio_sleep_set_direction(BSP_POWER_VCC_3V3_CTRL, GPIO_MODE_OUTPUT);
    (void)gpio_sleep_set_pull_mode(BSP_POWER_VCC_3V3_CTRL, GPIO_FLOATING);
    (void)gpio_set_level(BSP_POWER_VCC_3V3_CTRL, BSP_POWER_VCC_3V3_ON_LEVEL);
    (void)gpio_hold_en(BSP_POWER_VCC_3V3_CTRL);
    (void)gpio_sleep_sel_dis(BSP_POWER_SWITCH_GPIO);

    fflush(stdout);
    vTaskDelay(pdMS_TO_TICKS(15));

    esp_err_t sleep_ret = esp_light_sleep_start();
    const int64_t wake_start_us = esp_timer_get_time();

    /* ---- Woke up from light sleep: stop LP Core and reclaim pins immediately ---- */
    const uint32_t causes = esp_sleep_get_wakeup_causes();
    const uint64_t ext1_status = esp_sleep_get_ext1_wakeup_status();

#if CONFIG_ULP_COPROC_TYPE_LP_CORE
    ulp_lp_core_stop();
    const uint32_t lp_polls = ulp_lp_nfc_poll_count;
    const uint32_t lp_irq_reason = ulp_lp_nfc_irq_fired;
    const uint32_t lp_i2c_err = ulp_lp_nfc_i2c_errors;
    const uint32_t lp_ver = ulp_lp_nfc_version;
    const uint32_t lp_pwr_lost = ulp_lp_nfc_power_lost;
    const uint32_t lp_atqa = ulp_lp_nfc_last_atqa;
#endif

    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);
    (void)gpio_hold_dis(BSP_POWER_VCC_3V3_CTRL);
    release_lp_gpios_to_hp();
    subboard_led_resume();

    /* Turn CO5300 display back on in parallel on Core 1 so Core 0 reads the card with zero display wait. */
    s_display_waking = true;
    const BaseType_t disp_core = (portNUM_PROCESSORS > 1) ? 1 : 0;
    if (xTaskCreatePinnedToCore(display_wake_task, "nfc_disp_wake", 4096, NULL, 4, NULL, disp_core) != pdPASS) {
        s_display_waking = false;
#if CONFIG_BSP_DISPLAY_ENABLE
        (void)bsp_display_on();
#endif
    }

    /* Rebuild HP subboard I2C bus and FSV9512 handle immediately at known address. */
    bool owned_dummy = i2c_bus_owned;
    esp_err_t ret = ESP_OK;
    if (i2c_bus_owned) {
        ret = open_subboard_i2c_bus(i2c_bus_inout, &owned_dummy);
    }
    if (ret == ESP_OK) {
        const nfc_dev_config_t cfg = {
            .i2c_bus = *i2c_bus_inout,
            .i2c_addr = i2c_addr,
            .scl_speed_hz = CONFIG_NFC_MODULE_I2C_CLOCK_HZ,
        };
        ret = nfc_driver_new(&cfg, nfc_inout);
    }

    const int64_t ready_ms = (esp_timer_get_time() - wake_start_us) / 1000LL;
    const char *pin_desc =
        ((ext1_status & (1ULL << NFC_SUBBOARD_IRQ_GPIO_LEFT)) &&
         (ext1_status & (1ULL << NFC_SUBBOARD_IRQ_GPIO_RIGHT))) ? "GPIO4+GPIO5" :
        (ext1_status & (1ULL << NFC_SUBBOARD_IRQ_GPIO_LEFT))     ? "GPIO4 (Left NFC_IRQ)" :
        (ext1_status & (1ULL << NFC_SUBBOARD_IRQ_GPIO_RIGHT))    ? "GPIO5 (Right NFC_IRQ)" :
                                                                   "none";
#if CONFIG_ULP_COPROC_TYPE_LP_CORE
    const char *trigger = (lp_irq_reason == 1U) ? "passive_tag(RxIRq)" : "direct_irq";
    ESP_LOGI(TAG,
             "Woke from light sleep (ret=%s, causes=0x%lX) via EXT1 %s (mask=0x%llX, trigger=%s, ATQA=0x%04lX, LP_polls=%lu, ver=0x%02lX, pwr_lost=%lu, LP_i2c_err=%lu, nfc_ready=%lld ms)",
             esp_err_to_name(sleep_ret), (unsigned long)causes, pin_desc,
             (unsigned long long)ext1_status, trigger, (unsigned long)lp_atqa,
             (unsigned long)lp_polls, (unsigned long)lp_ver,
             (unsigned long)lp_pwr_lost, (unsigned long)lp_i2c_err,
             (long long)ready_ms);
#else
    ESP_LOGI(TAG, "Woke from light sleep (ret=%s, causes=0x%lX) via EXT1 %s (nfc_ready=%lld ms)",
             esp_err_to_name(sleep_ret), (unsigned long)causes, pin_desc, (long long)ready_ms);
#endif
    return ret;
}
#endif

static void init_feedback(void)
{
    bsp_board_variant_t variant = BSP_BOARD_VARIANT_V1_0;
    if (bsp_board_variant_get(&variant) == ESP_OK && variant == BSP_BOARD_VARIANT_V1_0) {
        if (bsp_led_init() == ESP_OK) {
            (void)bsp_led_set(false);
            s_led_available = true;
        }
    }
    if (bsp_motor_init() == ESP_OK) {
        s_motor_available = true;
    }
    init_subboard_led();
}

static void pulse_feedback(unsigned pulses, unsigned duration_ms)
{
    for (unsigned i = 0; i < pulses; ++i) {
        if (s_led_available) {
            (void)bsp_led_set(true);
        }
        if (s_motor_available) {
            (void)bsp_motor_set(true);
        }
        if (s_led_available || s_motor_available) {
            vTaskDelay(pdMS_TO_TICKS(duration_ms));
        }
        if (s_motor_available) {
            (void)bsp_motor_set(false);
        }
        if (s_led_available) {
            (void)bsp_led_set(false);
        }
        if (i + 1 < pulses) {
            vTaskDelay(pdMS_TO_TICKS(60));
        }
    }
}

static esp_err_t detect_nfc_address(i2c_master_bus_handle_t bus, uint8_t hint_addr, uint8_t *out_addr)
{
    if (hint_addr >= NFC_I2C_ADDR_MIN_EA0 && hint_addr <= NFC_I2C_ADDR_MAX_EA0) {
        if (i2c_master_probe(bus, hint_addr, 20) == ESP_OK) {
            *out_addr = hint_addr;
            return ESP_OK;
        }
    }

    const uint8_t preferred = (uint8_t)CONFIG_NFC_MODULE_I2C_ADDR;
    if (preferred != hint_addr && i2c_master_probe(bus, preferred, 20) == ESP_OK) {
        *out_addr = preferred;
        return ESP_OK;
    }

#if CONFIG_NFC_MODULE_I2C_AUTO_DETECT
    for (uint8_t addr = NFC_I2C_ADDR_MIN_EA0; addr <= NFC_I2C_ADDR_MAX_EA0; ++addr) {
        if (addr == preferred || addr == hint_addr) {
            continue;
        }
        if (i2c_master_probe(bus, addr, 20) == ESP_OK) {
            ESP_LOGW(TAG, "%s auto-detected at I2C 0x%02X", nfc_driver_chip_name(), addr);
            *out_addr = addr;
            return ESP_OK;
        }
    }
#endif

    return ESP_ERR_NOT_FOUND;
}

static void format_uid(const nfc_card_info_t *card, char *buf, size_t buf_size)
{
    size_t pos = 0;
    for (uint8_t i = 0; i < card->uid_len && pos + 3 < buf_size; ++i) {
        int written = snprintf(&buf[pos], buf_size - pos, "%s%02X", i ? ":" : "", card->uid[i]);
        if (written > 0) {
            pos += (size_t)written;
        }
    }
    if (pos < buf_size) {
        buf[pos] = '\0';
    }
}

static void format_hex(const uint8_t *data, size_t len, char *buf, size_t buf_size)
{
    size_t pos = 0;
    for (size_t i = 0; i < len && pos + 3 < buf_size; ++i) {
        int written = snprintf(&buf[pos], buf_size - pos, "%s%02X", i ? " " : "", data[i]);
        if (written > 0) {
            pos += (size_t)written;
        }
    }
    if (pos < buf_size) {
        buf[pos] = '\0';
    }
}

static bool is_all_zero(const uint8_t *data, size_t len)
{
    for (size_t i = 0; i < len; ++i) {
        if (data[i] != 0x00U) {
            return false;
        }
    }
    return true;
}

static bool same_card(const nfc_card_info_t *a, const nfc_card_info_t *b)
{
    return a->proto == b->proto &&
           a->uid_len == b->uid_len &&
           a->sak == b->sak &&
           memcmp(a->uid, b->uid, a->uid_len) == 0;
}

static bool is_type2_card(const nfc_card_info_t *card)
{
    return card->proto == NFC_PROTO_TYPE_A && (card->sak & 0x7FU) == 0x00U;
}

static bool is_mifare_classic_card(const nfc_card_info_t *card)
{
    if (card->proto != NFC_PROTO_TYPE_A) {
        return false;
    }
    const uint8_t sak = card->sak & 0x7FU;
    return sak == 0x08U || sak == 0x09U || sak == 0x18U || sak == 0x28U || sak == 0x38U;
}

static bool is_iso14443_4_card(const nfc_card_info_t *card)
{
    return card->proto == NFC_PROTO_TYPE_A && (card->sak & 0x20U) != 0;
}

static esp_err_t encode_preset(nfc_preset_t preset,
                               uint8_t *buf, size_t buf_size, size_t *out_len)
{
    switch (preset) {
    case NFC_PRESET_URL_1:
        return ndef_type2_encode_uri(CONFIG_NFC_MODULE_PRESET_URL_1, buf, buf_size, out_len);
    case NFC_PRESET_TEXT:
        return ndef_type2_encode_text("en", CONFIG_NFC_MODULE_PRESET_TEXT, buf, buf_size, out_len);
    case NFC_PRESET_URL_2:
        return ndef_type2_encode_uri(CONFIG_NFC_MODULE_PRESET_URL_2, buf, buf_size, out_len);
    case NFC_PRESET_CLEAR:
        return ndef_type2_encode_empty(buf, buf_size, out_len);
    default:
        return ESP_ERR_INVALID_ARG;
    }
}

static void format_cc_badge(const nfc_type2_cc_t *cc, char *buf, size_t buf_size)
{
    if (!cc->ndef_formatted) {
        snprintf(buf, buf_size, "RAW T2");
    } else {
        snprintf(buf, buf_size, "%uB %s", (unsigned)cc->user_bytes, cc->writable ? "RW" : "RO");
    }
}

static void handle_type2_read(nfc_dev_handle_t nfc, const nfc_card_info_t *card, const char *uid_str)
{
    nfc_type2_cc_t cc = {0};
    ndef_decoded_t decoded = {0};
    esp_err_t ret = ndef_type2_read_tag(nfc, &cc, &decoded);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "Type 2 tag read partial (UID=%s): %s", uid_str, esp_err_to_name(ret));
        char status[96];
        snprintf(status, sizeof(status), "UID Read OK  |  ATQA %02X%02X  |  NDEF read: %s",
                 card->atqa[0], card->atqa[1], esp_err_to_name(ret));
        nfc_ui_set_tag_result(uid_str, "TYPE 2",
                              nfc_driver_card_type_name(card->sak),
                              status,
                              NFC_RESULT_INFO);
        pulse_feedback(1, 35);
        return;
    }

    char badge[24];
    format_cc_badge(&cc, badge, sizeof(badge));
    ESP_LOGI(TAG, "Type 2 Read: UID=%s CC=[%02X %02X %02X %02X] (%uB %s) NDEF=\"%s\"",
             uid_str, cc.magic, cc.version, cc.mlen, cc.access,
             (unsigned)cc.user_bytes, cc.writable ? "RW" : "RO", decoded.text);

    char status[96];
    snprintf(status, sizeof(status), "Type 2 Read OK  |  CC %02X %02X %02X %02X  |  %uB UID",
             cc.magic, cc.version, cc.mlen, cc.access, (unsigned)card->uid_len);
    nfc_ui_set_tag_result(uid_str, badge, decoded.text, status, NFC_RESULT_INFO);
    subboard_led_blink_success();
    pulse_feedback(1, 35);
}

static void handle_type2_write(nfc_dev_handle_t nfc, const char *uid_str, nfc_preset_t preset)
{
    uint8_t tlv[NDEF_TYPE2_MAX_IO_BYTES] = {0};
    size_t tlv_len = 0;
    esp_err_t ret = encode_preset(preset, tlv, sizeof(tlv), &tlv_len);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Encode preset %d failed: %s", (int)preset, esp_err_to_name(ret));
        nfc_ui_set_tag_result(uid_str, "TYPE 2",
                              "Failed to encode NDEF payload",
                              esp_err_to_name(ret),
                              NFC_RESULT_ERROR);
        return;
    }

    ESP_LOGI(TAG, "Writing preset [%s] (%u bytes / %u pages) to UID=%s...",
             s_presets[preset].title, (unsigned)tlv_len, (unsigned)(tlv_len / 4U), uid_str);

    nfc_type2_cc_t cc = {0};
    ret = ndef_type2_write_and_verify(nfc, tlv, tlv_len, &cc);
    if (ret != ESP_OK) {
        char badge[24];
        format_cc_badge(&cc, badge, sizeof(badge));
        const char *reason =
            ret == ESP_ERR_NOT_SUPPORTED ? "Tag not NDEF-formatted (CC != 0xE1)" :
            ret == ESP_ERR_INVALID_STATE ? "Tag is read-only / locked" :
            ret == ESP_ERR_INVALID_SIZE  ? "Payload exceeds tag user capacity" :
            ret == ESP_ERR_INVALID_CRC   ? "Read-back verify mismatch" :
                                           "Write interrupted - hold tag steady & retry";
        ESP_LOGE(TAG, "Type 2 write failed: %s (%s)", reason, esp_err_to_name(ret));
        nfc_ui_set_tag_result(uid_str, badge, s_presets[preset].subtitle, reason, NFC_RESULT_ERROR);
        pulse_feedback(1, 120);
        return;
    }

    ndef_decoded_t verified = {0};
    ndef_type2_decode(tlv, tlv_len, &verified);

    char badge[24];
    format_cc_badge(&cc, badge, sizeof(badge));
    char status[96];
    snprintf(status, sizeof(status), "WRITE VERIFIED OK (%u pages / %u bytes)",
             (unsigned)(tlv_len / 4U), (unsigned)tlv_len);

    ESP_LOGI(TAG, "%s -> \"%s\"", status, verified.text);
    nfc_ui_disarm();
    nfc_ui_set_tag_result(uid_str, badge, verified.text, status, NFC_RESULT_SUCCESS);
    subboard_led_blink_success();
    pulse_feedback(2, 45);
}

static void handle_mifare_classic_read(nfc_dev_handle_t nfc, const nfc_card_info_t *card, const char *uid_str)
{
    const uint8_t *uid_last4 = (card->uid_len >= 4) ? &card->uid[card->uid_len - 4] : card->uid;
    const char *matched_key = NULL;
    uint8_t blk0[16] = {0};
    uint8_t blk1[16] = {0};
    bool blk0_ok = false;
    bool blk1_ok = false;

    for (size_t i = 0; i < sizeof(s_mifare_keys) / sizeof(s_mifare_keys[0]); ++i) {
        if (i > 0) {
            (void)nfc_driver_mifare_stop_crypto(nfc);
            nfc_card_info_t reselected = {0};
            if (nfc_driver_poll_type_a(nfc, &reselected, true) != ESP_OK) {
                break;
            }
        }
        if (nfc_driver_mifare_auth(nfc, false, 1, s_mifare_keys[i].key, uid_last4) == ESP_OK) {
            matched_key = s_mifare_keys[i].name;
            blk0_ok = (nfc_driver_mifare_read_block(nfc, 0, blk0) == ESP_OK);
            blk1_ok = (nfc_driver_mifare_read_block(nfc, 1, blk1) == ESP_OK);
            break;
        }
    }
    (void)nfc_driver_mifare_stop_crypto(nfc);

    const char *type_name = nfc_driver_card_type_name(card->sak);
    const char *badge = nfc_driver_card_short_badge(card);
    char content[128] = {0};
    char status[96] = {0};

    if (matched_key && (blk0_ok || blk1_ok)) {
        char hex_b0[52] = {0};
        char hex_b1[52] = {0};
        if (blk0_ok) {
            format_hex(blk0, sizeof(blk0), hex_b0, sizeof(hex_b0));
        }
        if (blk1_ok) {
            format_hex(blk1, sizeof(blk1), hex_b1, sizeof(hex_b1));
        }
        ESP_LOGI(TAG, "Card Read [%s]: UID=%s ATQA=%02X%02X SAK=0x%02X KeyA=%s S0B0=[%s] S0B1=[%s]",
                 type_name, uid_str, card->atqa[0], card->atqa[1], card->sak,
                 matched_key, blk0_ok ? hex_b0 : "-", blk1_ok ? hex_b1 : "-");

        if (blk1_ok && !is_all_zero(blk1, sizeof(blk1))) {
            char short_hex[32] = {0};
            format_hex(blk1, 8, short_hex, sizeof(short_hex));
            snprintf(content, sizeof(content), "S0B1: %s ...", short_hex);
        } else if (blk0_ok) {
            char short_hex[32] = {0};
            format_hex(blk0, 8, short_hex, sizeof(short_hex));
            snprintf(content, sizeof(content), "S0B0: %s ...", short_hex);
        } else {
            snprintf(content, sizeof(content), "%s (S0B1 empty)", type_name);
        }
        snprintf(status, sizeof(status), "Read OK  |  KeyA %s  |  ATQA %02X%02X  |  SAK %02X",
                 matched_key, card->atqa[0], card->atqa[1], card->sak);
    } else {
        ESP_LOGI(TAG, "Card Read [%s]: UID=%s (%uB) ATQA=%02X%02X SAK=0x%02X (encrypted sectors)",
                 type_name, uid_str, (unsigned)card->uid_len,
                 card->atqa[0], card->atqa[1], card->sak);
        snprintf(content, sizeof(content), "%s", type_name);
        snprintf(status, sizeof(status), "Read OK  |  ATQA %02X%02X  |  SAK %02X  |  Encrypted sectors",
                 card->atqa[0], card->atqa[1], card->sak);
    }

    nfc_ui_set_tag_result(uid_str, badge, content, status, NFC_RESULT_INFO);
    subboard_led_blink_success();
    pulse_feedback(1, 35);
}

static void handle_type4a_read(nfc_dev_handle_t nfc, const nfc_card_info_t *card, const char *uid_str)
{
    uint8_t ats[32] = {0};
    size_t ats_len = sizeof(ats);
    const bool got_ats = (nfc_driver_rats_type_a(nfc, ats, &ats_len) == ESP_OK && ats_len >= 1);
    if (got_ats) {
        (void)nfc_driver_deselect_type_a(nfc);
    }

    const char *type_name = nfc_driver_card_type_name(card->sak);
    const char *badge = nfc_driver_card_short_badge(card);
    char content[128] = {0};
    char status[96] = {0};

    if (got_ats) {
        char ats_hex[96] = {0};
        format_hex(ats, ats_len, ats_hex, sizeof(ats_hex));
        ESP_LOGI(TAG, "Card Read [%s]: UID=%s (%uB) ATQA=%02X%02X SAK=0x%02X ATS(%uB)=[%s]",
                 type_name, uid_str, (unsigned)card->uid_len,
                 card->atqa[0], card->atqa[1], card->sak, (unsigned)ats_len, ats_hex);

        char ats_preview[32] = {0};
        const size_t preview_len = ats_len > 8 ? 8 : ats_len;
        format_hex(ats, preview_len, ats_preview, sizeof(ats_preview));
        snprintf(content, sizeof(content), "ISO 14443-4  |  ATS: %s%s",
                 ats_preview, ats_len > 8 ? " ..." : "");
        snprintf(status, sizeof(status), "Read OK  |  ATQA %02X%02X  |  SAK %02X  |  ATS %uB",
                 card->atqa[0], card->atqa[1], card->sak, (unsigned)ats_len);
    } else {
        ESP_LOGI(TAG, "Card Read [%s]: UID=%s (%uB) ATQA=%02X%02X SAK=0x%02X",
                 type_name, uid_str, (unsigned)card->uid_len,
                 card->atqa[0], card->atqa[1], card->sak);
        snprintf(content, sizeof(content), "%s", type_name);
        snprintf(status, sizeof(status), "Read OK  |  ATQA %02X%02X  |  SAK %02X  |  %uB UID",
                 card->atqa[0], card->atqa[1], card->sak, (unsigned)card->uid_len);
    }

    nfc_ui_set_tag_result(uid_str, badge, content, status, NFC_RESULT_INFO);
    subboard_led_blink_success();
    pulse_feedback(1, 35);
}

static void handle_generic_type_a_read(const nfc_card_info_t *card, const char *uid_str)
{
    const char *type_name = nfc_driver_card_type_name(card->sak);
    const char *badge = nfc_driver_card_short_badge(card);
    ESP_LOGI(TAG, "Card Read [%s]: UID=%s (%uB) ATQA=%02X%02X SAK=0x%02X",
             type_name, uid_str, (unsigned)card->uid_len,
             card->atqa[0], card->atqa[1], card->sak);

    char status[96];
    snprintf(status, sizeof(status), "Read OK  |  ATQA %02X%02X  |  SAK %02X  |  %uB UID",
             card->atqa[0], card->atqa[1], card->sak, (unsigned)card->uid_len);
    nfc_ui_set_tag_result(uid_str, badge, type_name, status, NFC_RESULT_INFO);
    subboard_led_blink_success();
    pulse_feedback(1, 35);
}

static void handle_type_b_read(const nfc_card_info_t *card, const char *uid_str)
{
    ESP_LOGI(TAG, "Type B Read: PUPI=%s AppData=%02X %02X %02X %02X Proto=%02X %02X %02X",
             uid_str,
             card->app_data[0], card->app_data[1], card->app_data[2], card->app_data[3],
             card->proto_info[0], card->proto_info[1], card->proto_info[2]);

    char title[48];
    snprintf(title, sizeof(title), "PUPI %s", uid_str);

    char content[128];
    snprintf(content, sizeof(content), "ISO/IEC 14443-B  |  App %02X %02X %02X %02X",
             card->app_data[0], card->app_data[1], card->app_data[2], card->app_data[3]);

    char status[96];
    snprintf(status, sizeof(status), "Type B Read OK  |  Proto %02X %02X %02X",
             card->proto_info[0], card->proto_info[1], card->proto_info[2]);

    nfc_ui_set_tag_result(title, "TYPE B", content, status, NFC_RESULT_INFO);
    subboard_led_blink_success();
    pulse_feedback(1, 35);
}

static void handle_felica_read(const nfc_card_info_t *card, const char *uid_str)
{
    char pmm_hex[28] = {0};
    format_hex(card->pmm, sizeof(card->pmm), pmm_hex, sizeof(pmm_hex));
    ESP_LOGI(TAG, "FeliCa Read: IDm=%s PMm=[%s] SysCode=%02X%02X",
             uid_str, pmm_hex, card->sys_code[0], card->sys_code[1]);

    char content[128];
    snprintf(content, sizeof(content), "FeliCa 212k  |  SC %02X%02X",
             card->sys_code[0], card->sys_code[1]);

    char status[96];
    snprintf(status, sizeof(status), "FeliCa Read OK  |  PMm %s", pmm_hex);

    nfc_ui_set_tag_result(uid_str, "FELICA", content, status, NFC_RESULT_INFO);
    subboard_led_blink_success();
    pulse_feedback(1, 35);
}

static void halt_card(nfc_dev_handle_t nfc, const nfc_card_info_t *card)
{
    if (card->proto == NFC_PROTO_TYPE_B) {
        (void)nfc_driver_halt_b(nfc, card->uid);
    } else if (card->proto == NFC_PROTO_TYPE_A) {
        (void)nfc_driver_halt_a(nfc);
    }
}

void app_main(void)
{
    /* Keep nfc_module INFO logs visible even when system default log level is WARN for fast boot. */
    esp_log_level_set(TAG, ESP_LOG_INFO);

    const char *chip_name = nfc_driver_chip_name();
    handle_boot_lp_cleanup();
    ESP_LOGI(TAG, "ESP-Mosaico %s NFC Module (All-Card Reader + Type 2 Writer, direct I2C)", chip_name);

    /* Initialize power & board variant once on Core 0 before launching parallel Core 1 UI init. */
    ESP_ERROR_CHECK(bsp_power_init());
    ESP_ERROR_CHECK(bsp_power_set_vcc_3v3(true));

    /* Launch CO5300 display + LVGL + CST9220 touch init concurrently on Core 1 so Core 0
     * initializes FSV9512 and starts reading immediately without waiting ~1.6 s for LCD. */
    s_ui_init_done = false;
    const BaseType_t ui_core = (portNUM_PROCESSORS > 1) ? 1 : 0;
    if (xTaskCreatePinnedToCore(ui_init_task, "nfc_ui_init", 6144, NULL, 4, NULL, ui_core) != pdPASS) {
        ESP_LOGW(TAG, "Create async UI init task failed; falling back to inline init");
        ESP_ERROR_CHECK(nfc_ui_init(s_presets));
        s_ui_init_done = true;
    }

    init_feedback();

    /* Configure standard subboard slot EEPROM address-select pins and open our own
     * lifecycle-managed I2C1 bus on GPIO0/GPIO1 so light sleep can hand off and
     * reclaim the pins cleanly across unlimited sleep/wake cycles. */
    (void)bsp_subboard_apply_address_select(BSP_SUBBOARD_SLOT_LEFT);
    (void)bsp_subboard_apply_address_select(BSP_SUBBOARD_SLOT_RIGHT);

    i2c_master_bus_handle_t i2c_bus = NULL;
    bool i2c_bus_owned = false;
    if (open_subboard_i2c_bus(&i2c_bus, &i2c_bus_owned) != ESP_OK || !i2c_bus) {
        ESP_LOGE(TAG, "Subboard I2C bus unavailable");
        nfc_ui_set_offline("Subboard I2C bus unavailable");
        return;
    }

    vTaskDelay(pdMS_TO_TICKS(POWER_SETTLE_MS));

    uint8_t cached_i2c_addr = 0;
    while (true) {
        if (!i2c_bus && open_subboard_i2c_bus(&i2c_bus, &i2c_bus_owned) != ESP_OK) {
            ESP_LOGE(TAG, "Recreate subboard I2C bus failed; retrying...");
            vTaskDelay(pdMS_TO_TICKS(RETRY_INTERVAL_MS));
            continue;
        }

        uint8_t i2c_addr = 0;
        if (detect_nfc_address(i2c_bus, cached_i2c_addr, &i2c_addr) != ESP_OK) {
            ESP_LOGW(TAG, "%s not found on subboard I2C (expected 0x%02X); retrying...",
                     chip_name, (unsigned)CONFIG_NFC_MODULE_I2C_ADDR);
            char offline_msg[64];
            snprintf(offline_msg, sizeof(offline_msg), "Waiting for %s on subboard I2C...", chip_name);
            nfc_ui_set_offline(offline_msg);
            vTaskDelay(pdMS_TO_TICKS(RETRY_INTERVAL_MS));
            continue;
        }

        const nfc_dev_config_t cfg = {
            .i2c_bus = i2c_bus,
            .i2c_addr = i2c_addr,
            .scl_speed_hz = CONFIG_NFC_MODULE_I2C_CLOCK_HZ,
        };
        nfc_dev_handle_t nfc = NULL;
        esp_err_t ret = nfc_driver_new(&cfg, &nfc);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Initialize %s at 0x%02X failed: %s", chip_name, i2c_addr, esp_err_to_name(ret));
            char offline_msg[64];
            snprintf(offline_msg, sizeof(offline_msg), "%s init failed, retrying...", chip_name);
            nfc_ui_set_offline(offline_msg);
            vTaskDelay(pdMS_TO_TICKS(RETRY_INTERVAL_MS));
            continue;
        }

        uint8_t version = 0;
        ESP_ERROR_CHECK(nfc_driver_read_version(nfc, &version));
#if CONFIG_NFC_MODULE_CHIP_WS1850S
        if (version == 0x82U) {
            ESP_LOGW(TAG, "VersionReg=0x82 looks like FSV9512 while WS1850S is selected in menuconfig");
        }
#endif
        const bool type_b_ok = nfc_driver_type_b_supported(nfc);
        const bool felica_ok = nfc_driver_felica_supported(nfc);
        ESP_LOGI(TAG, "%s ready: I2C=0x%02X (%d Hz), VersionReg=0x%02X, protocols: 14443-A%s%s",
                 chip_name, i2c_addr, CONFIG_NFC_MODULE_I2C_CLOCK_HZ, version,
                 type_b_ok ? "/B" : "", felica_ok ? " + FeliCa" : "");
        nfc_ui_set_ready(chip_name, i2c_addr, version, CONFIG_NFC_MODULE_I2C_CLOCK_HZ);

        bool card_present = false;
        nfc_card_info_t active_card = {0};
        unsigned miss_count = 0;
        unsigned i2c_err_count = 0;
        unsigned idle_poll_cycle = 0;
        uint32_t last_handled_arm_gen = 0;
        int64_t last_proximity_log_us = 0;
        int16_t smooth_signal_x10 = -1;
        int64_t last_activity_us = esp_timer_get_time();
        nfc_preset_t last_ui_preset = NFC_PRESET_URL_1;
        bool last_ui_armed = false;
        uint32_t last_ui_arm_gen = 0;
        nfc_ui_get_command(&last_ui_preset, &last_ui_armed, &last_ui_arm_gen);

        while (true) {
            nfc_card_info_t card = {0};

            if (card_present && active_card.proto == NFC_PROTO_TYPE_B) {
                ret = nfc_driver_poll_type_b(nfc, &card, true);
            } else if (card_present && active_card.proto == NFC_PROTO_FELICA) {
                ret = nfc_driver_poll_felica(nfc, &card);
            } else if (card_present && active_card.proto == NFC_PROTO_TYPE_A) {
                ret = nfc_driver_poll_type_a(nfc, &card, true);
            } else {
                /* Idle: favor 4 consecutive Type A slots (no RF mode-switch overhead)
                 * before interleaving Type B and FeliCa. Resetting idle_poll_cycle to 0
                 * on removal guarantees immediate Type A polling for rapid re-taps. */
                const unsigned slot = idle_poll_cycle % 6U;
                ++idle_poll_cycle;
                if (slot == 4U && type_b_ok) {
                    ret = nfc_driver_poll_type_b(nfc, &card, true);
                } else if (slot == 5U && felica_ok) {
                    ret = nfc_driver_poll_felica(nfc, &card);
                } else {
                    ret = nfc_driver_poll_type_a(nfc, &card, true);
                }
            }

            if (ret == ESP_OK) {
                i2c_err_count = 0;
                miss_count = 0;
                last_activity_us = esp_timer_get_time();

                nfc_preset_t preset = NFC_PRESET_URL_1;
                bool armed = false;
                uint32_t arm_gen = 0;
                nfc_ui_get_command(&preset, &armed, &arm_gen);

                const bool new_tap = !card_present || !same_card(&card, &active_card);
                const bool fresh_arm = armed && (arm_gen != last_handled_arm_gen);

                if (!card_present) {
                    /* Immediately glow softly when a tag first enters the RF field. */
                    subboard_led_set_proximity(25);
                }

                if (new_tap || fresh_arm) {
                    char uid_str[NFC_MAX_UID_LEN * 3] = {0};
                    format_uid(&card, uid_str, sizeof(uid_str));

                    if (armed) {
                        last_handled_arm_gen = arm_gen;
                        if (is_type2_card(&card)) {
                            handle_type2_write(nfc, uid_str, preset);
                        } else {
                            const char *type_name =
                                (card.proto == NFC_PROTO_TYPE_B) ? "ISO/IEC 14443-B" :
                                (card.proto == NFC_PROTO_FELICA) ? "FeliCa (JIS X 6319-4)" :
                                                                   nfc_driver_card_type_name(card.sak);
                            ESP_LOGI(TAG, "Write skipped (not Type 2): UID=%s (%s)", uid_str, type_name);
                            nfc_ui_set_tag_result(
                                uid_str,
                                nfc_driver_card_short_badge(&card),
                                type_name,
                                "Not a Type 2 tag - write skipped (still armed)",
                                NFC_RESULT_ERROR);
                            pulse_feedback(1, 35);
                        }
                    } else if (card.proto == NFC_PROTO_TYPE_B) {
                        handle_type_b_read(&card, uid_str);
                    } else if (card.proto == NFC_PROTO_FELICA) {
                        handle_felica_read(&card, uid_str);
                    } else if (is_type2_card(&card)) {
                        handle_type2_read(nfc, &card, uid_str);
                    } else if (is_mifare_classic_card(&card)) {
                        handle_mifare_classic_read(nfc, &card, uid_str);
                    } else if (is_iso14443_4_card(&card)) {
                        handle_type4a_read(nfc, &card, uid_str);
                    } else {
                        handle_generic_type_a_read(&card, uid_str);
                    }

                    active_card = card;
                    card_present = true;
                }

                halt_card(nfc, &card);

                /* Estimate proximity via 16-step pure-RX sensitivity ladder (zero TX power
                 * drop) and smoothly modulate the subboard LED brightness (far -> dim, near -> bright). */
                uint8_t raw_signal = 0;
                if (nfc_driver_measure_signal(nfc, card.proto, &raw_signal) == ESP_OK) {
                    const int16_t raw_x10 = (int16_t)raw_signal * 10;
                    if (smooth_signal_x10 < 0) {
                        smooth_signal_x10 = raw_x10;
                    } else {
                        /* Fast-tracking EMA (60% new, 40% previous) for 1%-step smooth readout */
                        smooth_signal_x10 = (int16_t)((smooth_signal_x10 * 2 + raw_x10 * 3 + 2) / 5);
                    }
                    const uint8_t signal_pct = (uint8_t)((smooth_signal_x10 + 5) / 10);
                    subboard_led_set_proximity(signal_pct);

                    const int64_t now_us = esp_timer_get_time();
                    if (last_proximity_log_us == 0 || (now_us - last_proximity_log_us) >= 200000LL) {
                        last_proximity_log_us = now_us;
                        const char *zone =
                            (signal_pct >= 90U) ? "touch" :
                            (signal_pct >= 70U) ? "near" :
                            (signal_pct >= 45U) ? "mid" :
                            (signal_pct >= 20U) ? "mid-far" : "far";
                        ESP_LOGI(TAG, "Proximity: signal=%u%% (raw=%u%%, %s, LED_PWM=%u/%u)",
                                 (unsigned)signal_pct, (unsigned)raw_signal, zone,
                                 (unsigned)strength_to_gamma_duty(signal_pct),
                                 (unsigned)NFC_SUBBOARD_LED_MAX_DUTY);
                    }
                }
            } else if (ret == ESP_ERR_NOT_FOUND || ret == ESP_ERR_INVALID_RESPONSE) {
                i2c_err_count = 0;
                if (card_present) {
                    /* Treat both silence and partial/corrupted frames while pulling the
                     * tag away as a miss so rapid pull-away + re-tap is never delayed. */
                    ++miss_count;
                    if (miss_count >= REMOVE_DEBOUNCE_POLLS) {
                        ESP_LOGI(TAG, "Card removed");
                        card_present = false;
                        memset(&active_card, 0, sizeof(active_card));
                        miss_count = 0;
                        idle_poll_cycle = 0;
                        last_proximity_log_us = 0;
                        smooth_signal_x10 = -1;
                        subboard_led_set_proximity(0);
                        /* Brief RF field reset forces any nearby tag out of HALT/brownout
                         * state so an immediate re-approach wakes up cleanly. */
                        (void)nfc_driver_rf_reset(nfc);
                        last_activity_us = esp_timer_get_time();
                    }
                } else {
                    /* Keep awake while user interacts with touch UI (select preset / arm write). */
                    nfc_preset_t ui_preset = NFC_PRESET_URL_1;
                    bool ui_armed = false;
                    uint32_t ui_arm_gen = 0;
                    nfc_ui_get_command(&ui_preset, &ui_armed, &ui_arm_gen);
                    if (ui_preset != last_ui_preset || ui_armed != last_ui_armed || ui_arm_gen != last_ui_arm_gen) {
                        last_ui_preset = ui_preset;
                        last_ui_armed = ui_armed;
                        last_ui_arm_gen = ui_arm_gen;
                        last_activity_us = esp_timer_get_time();
                    }
#if CONFIG_NFC_MODULE_IDLE_SLEEP_SEC > 0
                    const int64_t idle_timeout_us = (int64_t)CONFIG_NFC_MODULE_IDLE_SLEEP_SEC * 1000000LL;
                    if ((esp_timer_get_time() - last_activity_us) >= idle_timeout_us) {
                        cached_i2c_addr = i2c_addr;
                        esp_err_t wake_ret = enter_nfc_irq_light_sleep(&nfc, &i2c_bus, i2c_bus_owned, i2c_addr);
                        last_activity_us = esp_timer_get_time();
                        idle_poll_cycle = 0;
                        miss_count = 0;
                        i2c_err_count = 0;
                        if (wake_ret != ESP_OK || !nfc) {
                            ESP_LOGW(TAG, "Reinitialize %s after light sleep failed (%s); reconnecting...",
                                     chip_name, esp_err_to_name(wake_ret));
                            break;
                        }
                        /* Poll Type A immediately on the very next iteration with zero delay. */
                        continue;
                    }
#endif
                }
            } else {
                ++i2c_err_count;
                ESP_LOGW(TAG, "%s I2C error (%u/%u): %s",
                         chip_name, i2c_err_count, MAX_CONSECUTIVE_ERRS, esp_err_to_name(ret));
                if (i2c_err_count >= MAX_CONSECUTIVE_ERRS) {
                    ESP_LOGW(TAG, "%s connection lost; reinitializing...", chip_name);
                    subboard_led_reset();
                    char offline_msg[64];
                    snprintf(offline_msg, sizeof(offline_msg), "%s disconnected, reconnecting...", chip_name);
                    nfc_ui_set_offline(offline_msg);
                    break;
                }
            }

            const TickType_t poll_delay_ms = card_present ? 20U : (TickType_t)CONFIG_NFC_MODULE_POLL_INTERVAL_MS;
            vTaskDelay(pdMS_TO_TICKS(poll_delay_ms));
        }

        if (nfc) {
            (void)nfc_driver_del(nfc);
        }
        vTaskDelay(pdMS_TO_TICKS(RETRY_INTERVAL_MS));
    }
}
