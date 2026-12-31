/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */

#include "bsp/esp_mosaico.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_nand_blockdev.h"
#include <stdatomic.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "S31-Mosaico-NAND";
static spi_device_handle_t s_spi_device;
static spi_nand_flash_device_t *s_flash;
static bool s_bus_initialized;
static bool s_power_save;
static atomic_bool s_rail_off;

/* Serialize lifecycle operations without holding a spinlock during SPI IO.
 * Strict lock order: esp_mosaico s_power_mutex -> s_lifecycle. */
static atomic_flag s_lifecycle = ATOMIC_FLAG_INIT;
#ifdef CONFIG_NAND_FLASH_ENABLE_BDL
static esp_blockdev_handle_t s_blockdev;
static esp_blockdev_handle_t s_sync_blockdev;
static esp_blockdev_ops_t s_blockdev_ops;
static const esp_blockdev_ops_t *s_blockdev_orig_ops;
static portMUX_TYPE s_info_lock = portMUX_INITIALIZER_UNLOCKED;
static uint32_t s_sync_in_flight;
static uint32_t s_guarded_in_flight;
static nand_device_info_t s_info;
static bool s_info_valid;
#endif

static bool begin_lifecycle(void)
{
    return !atomic_flag_test_and_set(&s_lifecycle);
}

static void end_lifecycle(void)
{
    atomic_flag_clear(&s_lifecycle);
}

static esp_err_t release_resources(void)
{
    esp_err_t first_error = ESP_OK;
    if (s_flash) {
        esp_err_t ret = spi_nand_flash_deinit_device(s_flash);
        if (first_error == ESP_OK) {
            first_error = ret;
        }
        s_flash = NULL;
    }
    if (s_spi_device) {
        esp_err_t ret = spi_bus_remove_device(s_spi_device);
        if (first_error == ESP_OK) {
            first_error = ret;
        }
        if (ret == ESP_OK) s_spi_device = NULL;
    }
    if (s_bus_initialized && !s_spi_device) {
        esp_err_t ret = spi_bus_free(BSP_NAND_SPI_HOST);
        if (first_error == ESP_OK) {
            first_error = ret;
        }
        if (ret == ESP_OK) {
            s_bus_initialized = false;
            /* Preserve pad isolation when VCC_3V3 is off to avoid back-powering through pull-ups. */
            if (bsp_power_is_vcc_3v3_on()) {
                (void)gpio_reset_pin(BSP_NAND_HOLD);
                (void)gpio_reset_pin(BSP_NAND_WP);
                (void)gpio_reset_pin(BSP_NAND_CS);
                (void)gpio_pullup_en(BSP_NAND_CS);
            }
        }
    }
    return first_error;
}

static esp_err_t configure_control_pin(gpio_num_t pin)
{
    const gpio_config_t config = {
        .pin_bit_mask = BIT64(pin),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_set_level(pin, 1), TAG, "preload NAND control GPIO%d failed", pin);
    ESP_RETURN_ON_ERROR(gpio_config(&config), TAG, "configure NAND control GPIO%d failed", pin);
    return gpio_set_level(pin, 1);
}

static esp_err_t initialize_bus(const bsp_nand_flash_config_t *config,
                                 bsp_nand_flash_config_t *active)
{
    ESP_RETURN_ON_FALSE(!s_spi_device && !s_bus_initialized && !s_flash,
                        ESP_ERR_INVALID_STATE, TAG, "SPI NAND is already initialized");
    *active = config ? *config : (bsp_nand_flash_config_t)BSP_NAND_FLASH_DEFAULT_CONFIG();
    if (!active->clock_speed_hz) active->clock_speed_hz = BSP_NAND_FLASH_DEFAULT_CLOCK_HZ;
    if (!active->queue_size) active->queue_size = BSP_NAND_FLASH_DEFAULT_QUEUE_SIZE;
    if (!active->max_transfer_sz) active->max_transfer_sz = BSP_NAND_FLASH_DEFAULT_MAX_TRANSFER_SZ;
    ESP_RETURN_ON_FALSE(active->clock_speed_hz > 0 && active->clock_speed_hz <= 80000000 &&
                        active->queue_size > 0 && active->max_transfer_sz > 0 &&
                        active->io_mode >= SPI_NAND_IO_MODE_SIO && active->io_mode <= SPI_NAND_IO_MODE_QIO,
                        ESP_ERR_INVALID_ARG, TAG, "Invalid NAND configuration");
    ESP_RETURN_ON_FALSE(bsp_power_is_vcc_3v3_on(), ESP_ERR_INVALID_STATE, TAG,
                        "VCC_3V3 rail is off");
    const bool quad = active->io_mode == SPI_NAND_IO_MODE_QOUT || active->io_mode == SPI_NAND_IO_MODE_QIO;
    if (!quad) {
        ESP_RETURN_ON_ERROR(configure_control_pin(BSP_NAND_HOLD), TAG, "release NAND HOLD failed");
        ESP_RETURN_ON_ERROR(configure_control_pin(BSP_NAND_WP), TAG, "release NAND WP failed");
    }
    const spi_device_interface_config_t device_config = {
        .command_bits = 8,
        .clock_speed_hz = active->clock_speed_hz,
        .mode = 0,
        .spics_io_num = BSP_NAND_CS,
        .queue_size = active->queue_size,
        .flags = active->flags,
    };
    const spi_bus_config_t bus_config = {
        .mosi_io_num = BSP_NAND_D,
        .miso_io_num = BSP_NAND_Q,
        .sclk_io_num = BSP_NAND_CLK,
        .quadhd_io_num = quad ? BSP_NAND_HOLD : GPIO_NUM_NC,
        .quadwp_io_num = quad ? BSP_NAND_WP : GPIO_NUM_NC,
        .max_transfer_sz = active->max_transfer_sz,
        .data_io_default_level = true,  // Keep WP#/HOLD# high during single-line commands.
    };
    ESP_RETURN_ON_ERROR(spi_bus_initialize(BSP_NAND_SPI_HOST, &bus_config, SPI_DMA_CH_AUTO), TAG,
                        "initialize NAND SPI bus failed");
    s_bus_initialized = true;
    esp_err_t ret = spi_bus_add_device(BSP_NAND_SPI_HOST, &device_config, &s_spi_device);
    if (ret != ESP_OK) (void)release_resources();
    return ret;
}

static spi_nand_flash_config_t driver_config(const bsp_nand_flash_config_t *active)
{
    return (spi_nand_flash_config_t){
        .device_handle = s_spi_device,
        .gc_factor = active->gc_factor,
        .io_mode = active->io_mode,
        .flags = active->flags,
        .poll_short_commands = active->poll_short_commands,
    };
}

static void log_clock(const bsp_nand_flash_config_t *active)
{
    int actual_khz = 0;
    esp_err_t ret = spi_device_get_actual_freq(s_spi_device, &actual_khz);
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "SPI NAND initialized: mode=%d requested_hz=%d actual_khz=%d",
                 active->io_mode, active->clock_speed_hz, actual_khz);
    } else {
        ESP_LOGW(TAG, "Read SPI NAND clock failed: %s", esp_err_to_name(ret));
    }
}

esp_err_t bsp_nand_flash_init(const bsp_nand_flash_config_t *config, spi_nand_flash_device_t **out_handle)
{
#ifdef CONFIG_NAND_FLASH_ENABLE_BDL
    (void)config;
    if (out_handle) *out_handle = NULL;
    return ESP_ERR_NOT_SUPPORTED;
#else
    if (out_handle) *out_handle = NULL;
    /* Power on BEFORE begin_lifecycle() to uphold s_power_mutex -> s_lifecycle. */
    ESP_RETURN_ON_ERROR(bsp_power_set_vcc_3v3(true), TAG, "enable NAND VCC_3V3 power failed");
    if (!begin_lifecycle()) return ESP_ERR_INVALID_STATE;
    bsp_nand_flash_config_t active;
    esp_err_t ret = initialize_bus(config, &active);
    if (ret == ESP_OK) {
        spi_nand_flash_config_t nand_config = driver_config(&active);
        ret = spi_nand_flash_init_device(&nand_config, &s_flash);
        if (ret != ESP_OK) (void)release_resources();
    }
    if (ret == ESP_OK) {
        atomic_store(&s_rail_off, false);
        if (out_handle) *out_handle = s_flash;
        log_clock(&active);
    }
    end_lifecycle();
    return ret;
#endif
}

#ifdef CONFIG_NAND_FLASH_ENABLE_BDL
static bool enter_guarded_io(void)
{
    taskENTER_CRITICAL(&s_info_lock);
    const bool allowed = !atomic_load(&s_rail_off) && s_blockdev_orig_ops != NULL;
    if (allowed) {
        s_guarded_in_flight++;
    }
    taskEXIT_CRITICAL(&s_info_lock);
    return allowed;
}

static void exit_guarded_io(void)
{
    taskENTER_CRITICAL(&s_info_lock);
    s_guarded_in_flight--;
    taskEXIT_CRITICAL(&s_info_lock);
}

static esp_err_t guarded_read(esp_blockdev_handle_t device, uint8_t *dst_buf, size_t dst_buf_size, uint64_t src_addr, size_t data_read_len)
{
    if (!enter_guarded_io()) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t ret = s_blockdev_orig_ops->read(device, dst_buf, dst_buf_size, src_addr, data_read_len);
    exit_guarded_io();
    return ret;
}

static esp_err_t guarded_write(esp_blockdev_handle_t device, const uint8_t *src_buf, uint64_t dst_addr, size_t data_write_len)
{
    if (!enter_guarded_io()) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t ret = s_blockdev_orig_ops->write(device, src_buf, dst_addr, data_write_len);
    exit_guarded_io();
    return ret;
}

static esp_err_t guarded_erase(esp_blockdev_handle_t device, uint64_t start_addr, size_t erase_len)
{
    if (!enter_guarded_io()) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t ret = s_blockdev_orig_ops->erase(device, start_addr, erase_len);
    exit_guarded_io();
    return ret;
}

static esp_err_t guarded_ioctl(esp_blockdev_handle_t device, const uint8_t cmd, void *args)
{
    if (!enter_guarded_io()) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t ret = s_blockdev_orig_ops->ioctl(device, cmd, args);
    exit_guarded_io();
    return ret;
}

static esp_err_t guarded_sync(esp_blockdev_handle_t device)
{
    if (!enter_guarded_io()) {
        return ESP_ERR_INVALID_STATE;
    }
    esp_err_t ret = s_blockdev_orig_ops->sync(device);
    exit_guarded_io();
    return ret;
}

static esp_err_t release_blockdev(esp_blockdev_handle_t device)
{
    /* VFS release consumes its device even if an error is reported. Finish any
     * concurrent power transition before releasing the owned bus resources. */
    while (!begin_lifecycle()) vTaskDelay(1);
    if (device != s_blockdev) {
        end_lifecycle();
        return ESP_ERR_INVALID_ARG;
    }
    esp_err_t (*orig_release)(esp_blockdev_handle_t) = s_blockdev_orig_ops ? s_blockdev_orig_ops->release : NULL;
    esp_err_t ret = orig_release ? orig_release(device) : ESP_ERR_INVALID_STATE;
    taskENTER_CRITICAL(&s_info_lock);
    s_sync_blockdev = NULL;
    taskEXIT_CRITICAL(&s_info_lock);
    s_blockdev = NULL;
    s_blockdev_orig_ops = NULL;
    s_power_save = false;
    atomic_store(&s_rail_off, false);
    esp_err_t cleanup = release_resources();
    end_lifecycle();
    return ret == ESP_OK ? cleanup : ret;
}
#endif

esp_err_t bsp_nand_flash_init_blockdev(const bsp_nand_flash_config_t *config,
                                     esp_blockdev_handle_t *out_handle)
{
    if (!out_handle) return ESP_ERR_INVALID_ARG;
    *out_handle = NULL;
#ifndef CONFIG_NAND_FLASH_ENABLE_BDL
    (void)config;
    return ESP_ERR_NOT_SUPPORTED;
#else
    /* Power on BEFORE begin_lifecycle() to uphold s_power_mutex -> s_lifecycle. */
    ESP_RETURN_ON_ERROR(bsp_power_set_vcc_3v3(true), TAG, "enable NAND VCC_3V3 power failed");
    if (!begin_lifecycle()) return ESP_ERR_INVALID_STATE;
    bsp_nand_flash_config_t active;
    esp_err_t ret = initialize_bus(config, &active);
    if (ret == ESP_OK) {
        spi_nand_flash_config_t nand_config = driver_config(&active);
        ret = spi_nand_flash_init_with_layers(&nand_config, &s_blockdev);
        if (ret != ESP_OK) (void)release_resources();
    }

    /* A rejected second init must not invalidate the live device's snapshot. */
    if (ret == ESP_OK || !s_blockdev) {
        esp_blockdev_cmd_arg_nand_flash_info_t flash = {0};
        const bool valid = ret == ESP_OK && s_blockdev && s_blockdev->ops && s_blockdev->ops->ioctl &&
                           s_blockdev->ops->ioctl(s_blockdev, ESP_BLOCKDEV_CMD_GET_NAND_FLASH_INFO, &flash) == ESP_OK;
        taskENTER_CRITICAL(&s_info_lock);
        s_info = flash.device_info;
        s_info_valid = valid;
        taskEXIT_CRITICAL(&s_info_lock);
    }

    if (ret == ESP_OK) {
        /* Wrap ops so a rail-off transition blocks stale SPI IO until remount,
         * and release also covers the SPI bus resources. */
        s_blockdev_orig_ops = s_blockdev->ops;
        s_blockdev_ops = *s_blockdev_orig_ops;
        if (s_blockdev_orig_ops->read) s_blockdev_ops.read = guarded_read;
        if (s_blockdev_orig_ops->write) s_blockdev_ops.write = guarded_write;
        if (s_blockdev_orig_ops->erase) s_blockdev_ops.erase = guarded_erase;
        if (s_blockdev_orig_ops->ioctl) s_blockdev_ops.ioctl = guarded_ioctl;
        if (s_blockdev_orig_ops->sync) s_blockdev_ops.sync = guarded_sync;
        s_blockdev_ops.release = release_blockdev;
        s_blockdev->ops = &s_blockdev_ops;
        atomic_store(&s_rail_off, false);
        *out_handle = s_blockdev;
        log_clock(&active);
    }
    end_lifecycle();
    return ret;
#endif
}

esp_err_t bsp_nand_flash_get_info(nand_device_info_t *info)
{
    if (!info) {
        return ESP_ERR_INVALID_ARG;
    }
#ifdef CONFIG_NAND_FLASH_ENABLE_BDL
    taskENTER_CRITICAL(&s_info_lock);
    const bool valid = s_info_valid;
    *info = s_info;
    taskEXIT_CRITICAL(&s_info_lock);
    return valid ? ESP_OK : ESP_ERR_INVALID_STATE;
#else
    return ESP_ERR_NOT_SUPPORTED;
#endif
}

esp_err_t bsp_nand_flash_deinit(void)
{
    if (!begin_lifecycle()) return ESP_ERR_INVALID_STATE;
#ifdef CONFIG_NAND_FLASH_ENABLE_BDL
    if (s_blockdev) {
        end_lifecycle();
        return ESP_ERR_INVALID_STATE;
    }
#endif
    s_power_save = false;
    atomic_store(&s_rail_off, false);
    esp_err_t ret = release_resources();
    end_lifecycle();
    return ret;
}

spi_nand_flash_device_t *bsp_nand_flash_get_handle(void) { return s_flash; }

void bsp_nand_flash_set_sync_blockdev(esp_blockdev_handle_t device)
{
#ifdef CONFIG_NAND_FLASH_ENABLE_BDL
    /* Clear first and drain any in-flight sync call before replacing or releasing it. */
    taskENTER_CRITICAL(&s_info_lock);
    s_sync_blockdev = NULL;
    taskEXIT_CRITICAL(&s_info_lock);
    for (;;) {
        taskENTER_CRITICAL(&s_info_lock);
        const uint32_t in_flight = s_sync_in_flight;
        taskEXIT_CRITICAL(&s_info_lock);
        if (in_flight == 0U) {
            break;
        }
        vTaskDelay(1);
    }
    taskENTER_CRITICAL(&s_info_lock);
    s_sync_blockdev = device;
    taskEXIT_CRITICAL(&s_info_lock);
#else
    (void)device;
#endif
}

static esp_err_t sync_active_device(void)
{
    if (atomic_load(&s_rail_off)) {
        return ESP_OK;
    }
    /* Always sync so writes issued after an earlier power-save call are never skipped. */
#ifdef CONFIG_NAND_FLASH_ENABLE_BDL
    taskENTER_CRITICAL(&s_info_lock);
    esp_blockdev_handle_t sync_wrapper = s_sync_blockdev;
    if (sync_wrapper) {
        s_sync_in_flight++;
    }
    esp_blockdev_handle_t raw_dev = s_blockdev;
    taskEXIT_CRITICAL(&s_info_lock);
    if (sync_wrapper) {
        esp_err_t ret = (sync_wrapper->ops && sync_wrapper->ops->sync)
                            ? sync_wrapper->ops->sync(sync_wrapper)
                            : ESP_OK;
        taskENTER_CRITICAL(&s_info_lock);
        s_sync_in_flight--;
        taskEXIT_CRITICAL(&s_info_lock);
        return ret;
    }
    if (raw_dev && raw_dev->ops && raw_dev->ops->sync) {
        return raw_dev->ops->sync(raw_dev);
    }
    return ESP_OK;
#else
    if (s_flash) {
        return spi_nand_flash_sync(s_flash);
    }
    return ESP_OK;
#endif
}

esp_err_t bsp_nand_flash_enter_power_save(void)
{
    if (!begin_lifecycle()) return ESP_ERR_INVALID_STATE;
    esp_err_t ret = sync_active_device();
    if (ret == ESP_OK && s_spi_device) s_power_save = true;
    end_lifecycle();
    return ret;
}

esp_err_t bsp_nand_flash_prepare_rail_off(void)
{
    if (!begin_lifecycle()) return ESP_ERR_INVALID_STATE;
    esp_err_t ret = sync_active_device();
    if (ret == ESP_OK) {
#ifdef CONFIG_NAND_FLASH_ENABLE_BDL
        /* Latch rail-off first, then wait for all in-flight SPI/DMA ops to finish. */
        taskENTER_CRITICAL(&s_info_lock);
        atomic_store(&s_rail_off, true);
        taskEXIT_CRITICAL(&s_info_lock);
        for (;;) {
            taskENTER_CRITICAL(&s_info_lock);
            const uint32_t in_flight = s_guarded_in_flight;
            taskEXIT_CRITICAL(&s_info_lock);
            if (in_flight == 0U) {
                break;
            }
            vTaskDelay(1);
        }
        if (atomic_load(&s_rail_off) && s_blockdev && s_blockdev_orig_ops && s_blockdev_orig_ops->sync) {
            ret = s_blockdev_orig_ops->sync(s_blockdev);
            if (ret != ESP_OK) {
                taskENTER_CRITICAL(&s_info_lock);
                atomic_store(&s_rail_off, false);
                taskEXIT_CRITICAL(&s_info_lock);
            }
        }
        if (ret == ESP_OK && s_spi_device) {
            s_power_save = true;
        }
#else
        if (s_spi_device) s_power_save = true;
        atomic_store(&s_rail_off, true);
#endif
    }
    end_lifecycle();
    return ret;
}

void bsp_nand_flash_abort_rail_off(void)
{
#ifdef CONFIG_NAND_FLASH_ENABLE_BDL
    taskENTER_CRITICAL(&s_info_lock);
    s_power_save = false;
    atomic_store(&s_rail_off, false);
    taskEXIT_CRITICAL(&s_info_lock);
#else
    s_power_save = false;
    atomic_store(&s_rail_off, false);
#endif
}

esp_err_t bsp_nand_flash_exit_power_save(void)
{
    if (!begin_lifecycle()) return ESP_ERR_INVALID_STATE;
    s_power_save = false;
    end_lifecycle();
    return ESP_OK;
}
