/*
 * SPDX-FileCopyrightText: 2022 mikkeldamsgaard project
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * SPDX-FileContributor: 2015-2026 Espressif Systems (Shanghai) CO LTD
 */

#include <inttypes.h>
#include <string.h>
#include "esp_attr.h"
#include "esp_check.h"
#include "esp_err.h"
#include "esp_idf_version.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "spi_nand_oper.h"
#include "nand.h"
#include "nand_impl.h"
#include "nand_device_types.h"
#include "nand_ecc_decode.h"
#if CONFIG_NAND_FLASH_GENERIC_CHIP_DETECTION
#include "nand_generic_detect.h"
#else
#include "nand_flash_devices.h"
#endif /* CONFIG_NAND_FLASH_GENERIC_CHIP_DETECTION */

/* Fixed hang bound for stuck BUSY (not scaled to typical). Short table tR values
 * made 10× typical (min 1 ms) too tight for some HZ=1000 deployments that already
 * needed ~20 ms. */
#define NAND_WAIT_READY_TIMEOUT_MS   400U
#define NAND_WAIT_READY_TIMEOUT_US   (NAND_WAIT_READY_TIMEOUT_MS * 1000U)
/* Pacing relative to typical op time: initial ≈ typical/2, poll ≈ typical/8. */
#define NAND_WAIT_INITIAL_DIVISOR    2U
#define NAND_WAIT_POLL_DIVISOR       8U
/* Below this, busy-wait — esp_timer task switch often costs tens of µs, so short
 * read/program polls must not go through the timer. */
#define NAND_WAIT_BUSY_THRESHOLD_US  100U
/* Floor for poll spacing; each STATUS read already costs a full SPI transaction,
 * so tighter polling only adds bus traffic. */
#define NAND_WAIT_POLL_MIN_US        5U
/* Wait briefly after 0x13/0x10 so OIP latches before the first STATUS poll.
 * 2 us exceeds 10x typical SPI NAND tWB (max 200 ns) and keeps early STATUS polling
 * prompt for chips (e.g. Zbit) whose ready latency depends on an early poll. */
#define NAND_WAIT_OIP_LATCH_US       2U
/* Periodic blocking sleep during sustained poll_short_commands bursts so IDLE feeds TWDT
 * while overlapping with NAND array read (tRD). */
#define NAND_POLL_YIELD_INTERVAL_US  50000LL
#define NAND_POLL_YIELD_SLEEP_US     150U

/* spi_nand_oper.c bounces non-DMA buffers through temp_buffer only on IDF >= 5.2 */
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 2, 0)
#define NAND_PAGE_BUF_CAPS (MALLOC_CAP_DEFAULT | MALLOC_CAP_8BIT)
#else
#define NAND_PAGE_BUF_CAPS (MALLOC_CAP_DMA | MALLOC_CAP_8BIT)
#endif

enum {
    BBT_UNKNOWN = 0,
    BBT_GOOD = 1,
    BBT_BAD = 2,
};

static inline uint8_t bbt_get(const spi_nand_flash_device_t *handle, uint32_t block)
{
    if (!handle->bbt || block >= handle->chip.num_blocks) {
        return BBT_UNKNOWN;
    }
    return (handle->bbt[block >> 2] >> ((block & 3U) << 1)) & 3U;
}

static inline void bbt_set(spi_nand_flash_device_t *handle, uint32_t block, uint8_t state)
{
    if (!handle->bbt || block >= handle->chip.num_blocks) {
        return;
    }
    const uint32_t shift = (block & 3U) << 1;
    handle->bbt[block >> 2] = (uint8_t)((handle->bbt[block >> 2] & ~(3U << shift)) | ((state & 3U) << shift));
}

static const char *TAG = "nand_hal";

#define REG_CONFIG_ECC_EN            (1U << 4)
#define REG_CONFIG_OTP_EN            (1U << 6)
#define REG_PROTECT_BP_MASK          0x7EU
#define NAND_MAX_OOB_TRANSFER_BYTES  256U
#define NAND_IS_BAD_RETRIES          3U

#if !CONFIG_NAND_FLASH_GENERIC_CHIP_DETECTION
static esp_err_t detect_chip(spi_nand_flash_device_t *dev)
{
    uint8_t manufacturer_id = 0;
    esp_err_t ret = ESP_OK;
    ESP_RETURN_ON_ERROR(spi_nand_read_manufacturer_id(dev, &manufacturer_id), TAG, "%s, Failed to get the manufacturer ID %d", __func__, ret);
    ESP_LOGD(TAG, "%s: manufacturer_id: %x\n", __func__, manufacturer_id);
    dev->device_info.manufacturer_id = manufacturer_id;

    switch (manufacturer_id) {
    case SPI_NAND_FLASH_ALLIANCE_MI: // Alliance
        return spi_nand_alliance_init(dev);
    case SPI_NAND_FLASH_WINBOND_MI: // Winbond
        return spi_nand_winbond_init(dev);
    case SPI_NAND_FLASH_GIGADEVICE_MI: // GigaDevice
        return spi_nand_gigadevice_init(dev);
    case SPI_NAND_FLASH_MICRON_MI: // Micron
        return spi_nand_micron_init(dev);
    case SPI_NAND_FLASH_ZETTA_MI: // Zetta
        return spi_nand_zetta_init(dev);
    case SPI_NAND_FLASH_ZBIT_MI: // Zbit
        return spi_nand_zbit_init(dev);
    case SPI_NAND_FLASH_XTX_MI: // XTX
        return spi_nand_xtx_init(dev);
    case SPI_NAND_FLASH_FM_MI: // FM
        return spi_nand_fm_init(dev);
    case SPI_NAND_FLASH_MACRONIX_MI: // Macronix
        return spi_nand_macronix_init(dev);
    default:
        return ESP_ERR_INVALID_RESPONSE;
    }
}

static esp_err_t sanitize_config_register(spi_nand_flash_device_t *dev)
{
    uint8_t orig = 0;
    esp_err_t ret = spi_nand_read_register(dev, REG_CONFIG, &orig);
    if (ret != ESP_OK) {
        return ret;
    }

    uint8_t target = (uint8_t)((orig & ~REG_CONFIG_OTP_EN) | REG_CONFIG_ECC_EN);
    const bool want_quad = (dev->config.io_mode == SPI_NAND_IO_MODE_QOUT ||
                            dev->config.io_mode == SPI_NAND_IO_MODE_QIO);
    if (dev->chip.has_quad_enable_bit) {
        const uint8_t qe_mask = (uint8_t)(1U << dev->chip.quad_enable_bit_pos);
        if (want_quad) {
            target |= qe_mask;
        } else {
            target &= (uint8_t)~qe_mask;
        }
    }

    ESP_LOGD(TAG, "%s: config register 0x%02x -> 0x%02x", __func__, orig, target);
    if (target != orig) {
        ret = spi_nand_write_register(dev, REG_CONFIG, target);
        if (ret != ESP_OK) {
            return ret;
        }
    }

    uint8_t verify = 0;
    ret = spi_nand_read_register(dev, REG_CONFIG, &verify);
    if (ret != ESP_OK) {
        return ret;
    }
    if ((verify & REG_CONFIG_OTP_EN) != 0 || (verify & REG_CONFIG_ECC_EN) == 0) {
        ESP_LOGE(TAG, "Config register verify failed: reg=0x%02x", verify);
        return ESP_ERR_INVALID_RESPONSE;
    }
    if (dev->chip.has_quad_enable_bit) {
        const uint8_t qe_mask = (uint8_t)(1U << dev->chip.quad_enable_bit_pos);
        if (((verify & qe_mask) != 0) != want_quad) {
            ESP_LOGE(TAG, "QE bit verify failed: reg=0x%02x want_quad=%d", verify, want_quad);
            return ESP_ERR_INVALID_RESPONSE;
        }
    }
    return ESP_OK;
}
#endif /* !CONFIG_NAND_FLASH_GENERIC_CHIP_DETECTION */

#if !CONFIG_NAND_FLASH_GENERIC_CHIP_DETECTION || CONFIG_NAND_FLASH_GENERIC_WRITE_ERASE_ENABLE
static esp_err_t unprotect_chip(spi_nand_flash_device_t *dev)
{
    uint8_t status;
    esp_err_t ret = spi_nand_read_register(dev, REG_PROTECT, &status);
    if (ret != ESP_OK) {
        return ret;
    }

    if (status != 0x00) {
        ret = spi_nand_write_register(dev, REG_PROTECT, 0);
        if (ret != ESP_OK) {
            return ret;
        }
        uint8_t verify = 0;
        ret = spi_nand_read_register(dev, REG_PROTECT, &verify);
        if (ret != ESP_OK) {
            return ret;
        }
        if ((verify & REG_PROTECT_BP_MASK) != 0) {
            ESP_LOGE(TAG, "Protect register remained locked: reg=0x%02x", verify);
            return ESP_ERR_INVALID_RESPONSE;
        }
    }

    return ret;
}
#endif /* !CONFIG_NAND_FLASH_GENERIC_CHIP_DETECTION || CONFIG_NAND_FLASH_GENERIC_WRITE_ERASE_ENABLE */

#if CONFIG_ESP_TIMER_SUPPORTS_ISR_DISPATCH_METHOD
/* ISR dispatch wakes the waiter directly, skipping the esp_timer task hop. */
static void IRAM_ATTR nand_wait_timer_cb(void *arg)
{
    BaseType_t need_yield = pdFALSE;
    xSemaphoreGiveFromISR((SemaphoreHandle_t)arg, &need_yield);
    if (need_yield == pdTRUE) {
        esp_timer_isr_dispatch_need_yield();
    }
}
#define NAND_WAIT_TIMER_DISPATCH ESP_TIMER_ISR
#else
static void nand_wait_timer_cb(void *arg)
{
    xSemaphoreGive((SemaphoreHandle_t)arg);
}
#define NAND_WAIT_TIMER_DISPATCH ESP_TIMER_TASK
#endif /* CONFIG_ESP_TIMER_SUPPORTS_ISR_DISPATCH_METHOD */

static void nand_wait_ready_resources_deinit(spi_nand_flash_device_t *dev)
{
    if (dev == NULL) {
        return;
    }
    if (dev->wait_timer) {
        esp_timer_stop(dev->wait_timer);
        esp_timer_delete(dev->wait_timer);
        dev->wait_timer = NULL;
    }
    if (dev->wait_sem) {
        vSemaphoreDelete(dev->wait_sem);
        dev->wait_sem = NULL;
    }
}

void nand_deinit_device(spi_nand_flash_device_t *handle)
{
    if (handle == NULL) {
        return;
    }
    free(handle->work_buffer);
    handle->work_buffer = NULL;
    free(handle->read_buffer);
    handle->read_buffer = NULL;
    free(handle->temp_buffer);
    handle->temp_buffer = NULL;
    free(handle->bbt);
    handle->bbt = NULL;
    if (handle->mutex) {
        vSemaphoreDelete(handle->mutex);
    }
    nand_wait_ready_resources_deinit(handle);
    free(handle);
}

static esp_err_t nand_wait_ready_resources_init(spi_nand_flash_device_t *dev)
{
    dev->wait_sem = xSemaphoreCreateBinary();
    if (dev->wait_sem == NULL) {
        return ESP_ERR_NO_MEM;
    }

    const esp_timer_create_args_t args = {
        .callback = &nand_wait_timer_cb,
        .arg = dev->wait_sem,
        .dispatch_method = NAND_WAIT_TIMER_DISPATCH,
        .name = "nand_wait",
    };
    esp_err_t err = esp_timer_create(&args, &dev->wait_timer);
    if (err != ESP_OK) {
        vSemaphoreDelete(dev->wait_sem);
        dev->wait_sem = NULL;
        return err;
    }
    return ESP_OK;
}

/* Sleep delay_us while allowing other tasks to run.
 * Falls back to busy-wait for tiny delays or if the timer cannot be started. */
static void nand_sleep_us(spi_nand_flash_device_t *dev, uint32_t delay_us)
{
    if (delay_us == 0) {
        return;
    }
    if (delay_us < NAND_WAIT_BUSY_THRESHOLD_US || dev->wait_timer == NULL || dev->wait_sem == NULL) {
        esp_rom_delay_us(delay_us);
        return;
    }

    /* Drain a stale give from a previous cancelled wait (binary sem holds at most one). */
    (void)xSemaphoreTake(dev->wait_sem, 0);

    if (esp_timer_start_once(dev->wait_timer, delay_us) != ESP_OK) {
        esp_rom_delay_us(delay_us);
        return;
    }

    /* Safety bound only; the timer should wake us after delay_us. */
    TickType_t ticks = pdMS_TO_TICKS((delay_us + 999U) / 1000U) + 2;
    if (xSemaphoreTake(dev->wait_sem, ticks) != pdTRUE) {
        ESP_LOGD(TAG, "nand_sleep_us: semaphore wait timed out, stopping timer (delay_us=%" PRIu32 ")",
                 delay_us);
        esp_timer_stop(dev->wait_timer);
    }
}

/* Init recovery wait pacing (> 1000 us) so polls yield via esp_timer rather than
 * busy-spinning when poll_short_commands is enabled. */
#define NAND_INIT_READY_PACE_US      2000U

/* Wait for any in-flight operation from before MCU reset; escalate to soft reset (0xFF)
 * and read-only page read recovery (0x13 + 0xFF) only if OIP remains stuck. */
static esp_err_t ensure_chip_ready(spi_nand_flash_device_t *dev)
{
    uint8_t status = 0;
    ESP_RETURN_ON_ERROR(spi_nand_read_register(dev, REG_STATUS, &status), TAG,
                        "Failed to read initial NAND status");
    if ((status & STAT_BUSY) == 0) {
        /* Reset unconditionally on warm boot so aborted SPI/FSM state starts clean. */
        ESP_RETURN_ON_ERROR(spi_nand_reset(dev), TAG, "Init soft reset command failed");
        nand_sleep_us(dev, 1000U);
        return nand_wait_for_ready(dev, NAND_INIT_READY_PACE_US, NULL);
    }

    ESP_LOGW(TAG, "NAND busy on init (status=0x%02x); waiting for ready", status);
    esp_err_t ret = nand_wait_for_ready(dev, NAND_INIT_READY_PACE_US, NULL);
    if (ret == ESP_OK) {
        ESP_RETURN_ON_ERROR(spi_nand_reset(dev), TAG, "Init soft reset command failed");
        nand_sleep_us(dev, 1000U);
        return nand_wait_for_ready(dev, NAND_INIT_READY_PACE_US, NULL);
    }
    if (ret != ESP_ERR_TIMEOUT) {
        return ret;
    }

    ESP_LOGW(TAG, "NAND still busy on init; issuing soft reset (0xFF)");
    ESP_RETURN_ON_ERROR(spi_nand_reset(dev), TAG, "Soft reset command failed");
    /* Allow tRST (up to ~1-2 ms across SPI NAND parts) before polling STATUS. */
    nand_sleep_us(dev, 1000U);
    ret = nand_wait_for_ready(dev, NAND_INIT_READY_PACE_US, NULL);
    if (ret != ESP_ERR_TIMEOUT) {
        return ret;
    }

    /* Some parts (observed on Zbit ZB35Q01CYIG after an aborted SPI transaction)
     * latch OIP=1 across soft reset (0xFF) until a read-only Page Read to Cache
     * (0x13) re-arms and completes the internal read FSM, clearing OIP.
     * Follow with a soft reset once OIP clears so the device returns to a clean idle state. */
    ESP_LOGW(TAG, "NAND still busy after soft reset; issuing read-only page read recovery (0x13)");
    ESP_RETURN_ON_ERROR(spi_nand_read_page(dev, 0), TAG, "Recovery page read command failed");
    nand_sleep_us(dev, 1000U);
    ret = nand_wait_for_ready(dev, NAND_INIT_READY_PACE_US, NULL);
    if (ret != ESP_OK) {
        return ret;
    }

    ESP_RETURN_ON_ERROR(spi_nand_reset(dev), TAG, "Post-recovery soft reset failed");
    nand_sleep_us(dev, 1000U);
    return nand_wait_for_ready(dev, NAND_INIT_READY_PACE_US, NULL);
}

esp_err_t nand_init_device(spi_nand_flash_config_t *config, spi_nand_flash_device_t **handle)
{
    esp_err_t ret = ESP_OK;
    ESP_RETURN_ON_FALSE(config->device_handle != NULL, ESP_ERR_INVALID_ARG, TAG, "Spi device pointer can not be NULL");

    *handle = heap_caps_calloc(1, sizeof(spi_nand_flash_device_t), MALLOC_CAP_DEFAULT);
    if (*handle == NULL) {
        return ESP_ERR_NO_MEM;
    }

    /* Timer/sem must exist before detect/ONFI paths call nand_wait_for_ready(). */
    ESP_GOTO_ON_ERROR(nand_wait_ready_resources_init(*handle), fail, TAG, "wait-ready resources");

    memcpy(&(*handle)->config, config, sizeof(spi_nand_flash_config_t));

    (*handle)->chip.ecc_data.ecc_data_refresh_threshold = 4;
    (*handle)->chip.ecc_data.ecc_status_reg_len_in_bits = 2;
    (*handle)->ecc_decoder = &nand_ecc_decoder_2bit_default;
    (*handle)->qio_dummy_cycles = 4;
    (*handle)->chip.log2_ppb = 6;         // 64 pages per block is standard
    (*handle)->chip.log2_page_size = 11;  // 2048 bytes per page is fairly standard
    (*handle)->chip.num_planes = 1;
    (*handle)->chip.num_luns_per_target = 1;
    (*handle)->chip.flags = 0;
    (*handle)->chip_source = SPI_NAND_CHIP_SOURCE_DATABASE;

    ESP_GOTO_ON_ERROR(ensure_chip_ready(*handle), fail, TAG, "NAND device not ready during init");

#if CONFIG_NAND_FLASH_GENERIC_CHIP_DETECTION
    {
        uint8_t manufacturer_id = 0;
        ESP_GOTO_ON_ERROR(spi_nand_read_manufacturer_id(*handle, &manufacturer_id), fail, TAG,
                          "Failed to get the manufacturer ID");
        (*handle)->device_info.manufacturer_id = manufacturer_id;

        /* Best-effort 1-byte device ID for the probe report only. ONFI does not
         * give the ID length, so multi-byte parts (e.g. Winbond) may be truncated.
         * Geometry/init do not use device_id. */
        uint8_t device_id = 0;
        if (spi_nand_read_device_id(*handle, &device_id, sizeof(device_id)) == ESP_OK) {
            (*handle)->device_info.device_id = device_id;
            ESP_LOGW(TAG,
                     "Generic path: reported device ID 0x%02x may be incomplete for multi-byte-ID parts",
                     device_id);
        }

        ret = nand_generic_detect_init(*handle);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Generic chip detection failed");
            goto fail;
        }
#if CONFIG_NAND_FLASH_GENERIC_WRITE_ERASE_ENABLE
        ESP_LOGW(TAG, "Generic write/erase enabled: clearing protect register (flash may be altered)");
        ESP_GOTO_ON_ERROR(unprotect_chip(*handle), fail, TAG, "Failed to clear protection register");
#else
        ESP_LOGI(TAG, "Generic path: protect register left unchanged (read-only)");
#endif /* CONFIG_NAND_FLASH_GENERIC_WRITE_ERASE_ENABLE */
    }
#else /* !CONFIG_NAND_FLASH_GENERIC_CHIP_DETECTION */
    ESP_GOTO_ON_ERROR(detect_chip(*handle), fail, TAG, "Failed to detect nand chip");
    ESP_GOTO_ON_FALSE((*handle)->chip.num_luns_per_target != 0 &&
                      (*handle)->chip.num_blocks % (*handle)->chip.num_luns_per_target == 0,
                      ESP_ERR_INVALID_STATE, fail, TAG, "num_blocks not divisible by num_luns_per_target");
    ESP_GOTO_ON_ERROR(sanitize_config_register(*handle), fail, TAG, "Failed to sanitize config register");
    ESP_GOTO_ON_ERROR(unprotect_chip(*handle), fail, TAG, "Failed to clear protection register");
#endif /* CONFIG_NAND_FLASH_GENERIC_CHIP_DETECTION */

    (*handle)->chip.page_size = 1 << (*handle)->chip.log2_page_size;
    (*handle)->chip.block_size = (1 << (*handle)->chip.log2_ppb) * (*handle)->chip.page_size;

    size_t dma_alignment = spi_nand_get_dma_alignment();
    (*handle)->work_buffer = heap_caps_aligned_alloc(dma_alignment, (*handle)->chip.page_size, MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
    ESP_GOTO_ON_FALSE((*handle)->work_buffer != NULL, ESP_ERR_NO_MEM, fail, TAG, "nomem");

    (*handle)->read_buffer = heap_caps_aligned_alloc(dma_alignment, (*handle)->chip.page_size, MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
    ESP_GOTO_ON_FALSE((*handle)->read_buffer != NULL, ESP_ERR_NO_MEM, fail, TAG, "nomem");

    (*handle)->temp_buffer = heap_caps_aligned_alloc(dma_alignment, (*handle)->chip.page_size + NAND_MAX_OOB_TRANSFER_BYTES + dma_alignment, MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
    ESP_GOTO_ON_FALSE((*handle)->temp_buffer != NULL, ESP_ERR_NO_MEM, fail, TAG, "nomem");

#if CONFIG_NAND_FLASH_GENERIC_CHIP_DETECTION
    ESP_GOTO_ON_ERROR(nand_generic_detect_probe(*handle), fail, TAG, "Generic non-destructive probe failed");
#endif /* CONFIG_NAND_FLASH_GENERIC_CHIP_DETECTION */

    /* Optional 2-bit per-block bad-block table; allocation failure falls back to media reads. */
    (*handle)->bbt = heap_caps_calloc(((*handle)->chip.num_blocks + 3U) / 4U, 1, MALLOC_CAP_DEFAULT);

    (*handle)->mutex = xSemaphoreCreateRecursiveMutex();
    if (!(*handle)->mutex) {
        ret = ESP_ERR_NO_MEM;
        goto fail;
    }
    return ret;

fail:
    nand_deinit_device(*handle);
    *handle = NULL;
    return ret;
}

/***************************************************************************************/

esp_err_t nand_wait_for_ready(spi_nand_flash_device_t *dev, uint32_t expected_operation_time_us, uint8_t *status_out)
{
    /* expected_operation_time_us paces the initial/poll delays only.
     * Hang bound is a fixed budget (not scaled to typical). */
    const int64_t timeout_us = (int64_t)NAND_WAIT_READY_TIMEOUT_US;

    uint32_t initial_delay_us = expected_operation_time_us / NAND_WAIT_INITIAL_DIVISOR;
    uint32_t poll_delay_us = expected_operation_time_us / NAND_WAIT_POLL_DIVISOR;
    if (poll_delay_us < NAND_WAIT_POLL_MIN_US) {
        poll_delay_us = NAND_WAIT_POLL_MIN_US;
    }
    if (dev->config.poll_short_commands && expected_operation_time_us <= 1000U) {
        /* Wait briefly so OIP latches before the first polled STATUS read. */
        initial_delay_us = NAND_WAIT_OIP_LATCH_US;
        poll_delay_us = NAND_WAIT_POLL_MIN_US;
#ifndef CONFIG_IDF_TARGET_LINUX
        const int64_t now_us = esp_timer_get_time();
        if (dev->last_poll_yield_us == 0) {
            dev->last_poll_yield_us = now_us;
        } else if ((now_us - dev->last_poll_yield_us) >= NAND_POLL_YIELD_INTERVAL_US) {
            dev->last_poll_yield_us = now_us;
            if (dev->wait_timer != NULL && dev->wait_sem != NULL) {
                initial_delay_us = NAND_POLL_YIELD_SLEEP_US;
            } else {
                vTaskDelay(1);
            }
        }
#endif
    }

    nand_sleep_us(dev, initial_delay_us);

    const int64_t start_us = esp_timer_get_time();
    while (true) {
        /* Sample time before reading STATUS: a timeout is only reported if BUSY was
         * observed after the deadline, so preemption between polls cannot cause a
         * false timeout. */
        const int64_t elapsed_us = esp_timer_get_time() - start_us;

        uint8_t status;
        ESP_RETURN_ON_ERROR(spi_nand_read_register(dev, REG_STATUS, &status), TAG, "");

        if ((status & STAT_BUSY) == 0) {
            if (status_out) {
                *status_out = status;
            }
            return ESP_OK;
        }

        if (elapsed_us >= timeout_us) {
            ESP_LOGE(TAG, "STAT_BUSY timeout: status=0x%02x, expected_op=%" PRIu32 " us, elapsed=%" PRId64 " us",
                     status, expected_operation_time_us, elapsed_us);
            return ESP_ERR_TIMEOUT;
        }

        uint32_t wait_us = poll_delay_us;
        if (dev->config.poll_short_commands &&
            wait_us < NAND_WAIT_BUSY_THRESHOLD_US) {
            const int64_t now_us = esp_timer_get_time();
            if ((now_us - dev->last_poll_yield_us) >= NAND_POLL_YIELD_INTERVAL_US) {
                dev->last_poll_yield_us = now_us;
                wait_us = NAND_POLL_YIELD_SLEEP_US;
            }
        }
        nand_sleep_us(dev, wait_us);
    }
}

static esp_err_t read_page_and_wait(spi_nand_flash_device_t *dev, uint32_t page, uint8_t *status_out)
{
    ESP_RETURN_ON_ERROR(spi_nand_read_page(dev, page), TAG, "");
    return nand_wait_for_ready(dev, dev->chip.read_page_delay_us, status_out);
}

/* Once Program Execute is issued the page may be programmed, so any failure from then on
 * is reported as ESP_ERR_NOT_FINISHED and the page must not be programmed again. */
static esp_err_t program_execute_and_wait(spi_nand_flash_device_t *dev, uint32_t page)
{
    uint8_t status;
    ESP_RETURN_ON_FALSE(spi_nand_program_execute(dev, page) == ESP_OK, ESP_ERR_NOT_FINISHED, TAG, "");
    ESP_RETURN_ON_FALSE(nand_wait_for_ready(dev, dev->chip.program_page_delay_us, &status) == ESP_OK,
                        ESP_ERR_NOT_FINISHED, TAG, "");
    ESP_RETURN_ON_FALSE((status & STAT_PROGRAM_FAILED) == 0, ESP_ERR_NOT_FINISHED, TAG,
                        "prog failed, page=%"PRIu32", status=0x%02x", page, status);
    return ESP_OK;
}

static uint16_t get_column_address(spi_nand_flash_device_t *handle, uint32_t block, uint32_t offset)
{
    uint16_t column_addr = offset;

    if ((handle->chip.flags & NAND_FLAG_HAS_READ_PLANE_SELECT) || (handle->chip.flags & NAND_FLAG_HAS_PROG_PLANE_SELECT)) {
        if (handle->chip.num_planes == 0) {
            ESP_LOGE(TAG, "Invalid number of planes (0)");
            return column_addr;  // Return offset without plane selection
        }
        uint32_t plane = block % handle->chip.num_planes;
        // Plane index is encoded in the column address bit after the page MSB.
        // 2048-byte pages use bit 12; 4096-byte pages use bit 13.
        column_addr += plane << (handle->chip.log2_page_size + 1);
    }
    return column_addr;
}

esp_err_t nand_is_bad(spi_nand_flash_device_t *handle, uint32_t block, bool *is_bad_status)
{
    if (!handle || !is_bad_status || block >= handle->chip.num_blocks) {
        return ESP_ERR_INVALID_ARG;
    }
    const uint8_t cached = bbt_get(handle, block);
    if (cached != BBT_UNKNOWN) {
        *is_bad_status = (cached == BBT_BAD);
        return ESP_OK;
    }

    uint32_t first_block_page = block * (1 << handle->chip.log2_ppb);
    uint16_t column_addr = get_column_address(handle, block, handle->chip.page_size);
    // Markers layout: [bad_block_marker (bytes 0-1)][page_used_marker (bytes 2-3)]
    uint8_t markers[4];
    esp_err_t ret = ESP_OK;

    /* Retry transient SPI/READY errors so runtime GC never skips a live block. */
    for (uint32_t attempt = 0; attempt < NAND_IS_BAD_RETRIES; ++attempt) {
        ret = read_page_and_wait(handle, first_block_page, NULL);
        if (ret == ESP_OK) {
            ret = spi_nand_read(handle, (uint8_t *)handle->read_buffer, column_addr, 4);
        }
        if (ret == ESP_OK) {
            break;
        }
    }
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Error in nand_is_bad %d", ret);
        return ret;
    }

    memcpy(&markers, handle->read_buffer, sizeof(markers));
    ESP_LOGV(TAG, "is_bad, block=%"PRIu32", page=%"PRIu32",indicator = %02x,%02x", block, first_block_page, markers[0], markers[1]);
    bool first_byte_only = handle->chip.flags & NAND_FLAG_BBM_FIRST_BYTE_ONLY;
    *is_bad_status = markers[0] != 0xFF || (!first_byte_only && markers[1] != 0xFF);
    bbt_set(handle, block, *is_bad_status ? BBT_BAD : BBT_GOOD);
    return ESP_OK;
}

static esp_err_t write_bad_block_marker(spi_nand_flash_device_t *handle, uint32_t block, uint32_t first_block_page)
{
    // Markers layout: [bad_block_marker (bytes 0-1)][page_used_marker (bytes 2-3)]
    const uint8_t markers[4] = { 0x00, 0x00, 0xFF, 0xFF };
    const uint16_t main_col = get_column_address(handle, block, 0);
    const uint16_t oob_col = get_column_address(handle, block, handle->chip.page_size);

    /* Use read_buffer (never work_buffer, which holds Dhara page_buf) with reset-to-0xFF main load. */
    memset(handle->read_buffer, 0xFF, handle->chip.page_size);
    esp_err_t ret = spi_nand_write_enable(handle);
    if (ret == ESP_OK) {
        ret = spi_nand_program_load(handle, handle->read_buffer, main_col, handle->chip.page_size);
    }
    if (ret == ESP_OK) {
        ret = spi_nand_program_load(handle, markers, oob_col, sizeof(markers));
    }
    if (ret == ESP_OK) {
        ret = program_execute_and_wait(handle, first_block_page);
    }
    return ret;
}

esp_err_t nand_mark_bad(spi_nand_flash_device_t *handle, uint32_t block)
{
    if (!handle || block >= handle->chip.num_blocks) {
        return ESP_ERR_INVALID_ARG;
    }

    uint32_t first_block_page = block * (1 << handle->chip.log2_ppb);
    ESP_LOGD(TAG, "mark_bad, block=%"PRIu32", page=%"PRIu32"", block, first_block_page);

    /* Always retire the block in RAM BBT even if programming the OOB marker fails. */
    bbt_set(handle, block, BBT_BAD);

    /* Program the 0x0000 marker directly without erasing first, so erase-failed blocks
     * are still marked bad and power loss cannot wipe the fault evidence to 0xFF. */
    esp_err_t ret = write_bad_block_marker(handle, block, first_block_page);
    if (ret != ESP_OK) {
        uint8_t status = 0;
        if (spi_nand_write_enable(handle) == ESP_OK &&
                spi_nand_erase_block(handle, first_block_page) == ESP_OK &&
                nand_wait_for_ready(handle, handle->chip.erase_block_delay_us, &status) == ESP_OK) {
            /* Attempt to program the marker even if erase reported STAT_ERASE_FAILED. */
            ret = write_bad_block_marker(handle, block, first_block_page);
        }
    }
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Error in nand_mark_bad %d", ret);
        return ret;
    }

#if CONFIG_NAND_FLASH_VERIFY_WRITE
    // Bypass RAM BBT cache so verification reads the media directly.
    bool is_bad = false;
    bbt_set(handle, block, BBT_UNKNOWN);
    ret = nand_is_bad(handle, block, &is_bad);
    bbt_set(handle, block, BBT_BAD);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Error in nand_mark_bad verify %d", ret);
        return ret;
    }
    ESP_RETURN_ON_FALSE(is_bad, ESP_FAIL, TAG, "mark_bad verification failed, block=%"PRIu32, block);
#endif //CONFIG_NAND_FLASH_VERIFY_WRITE
    return ESP_OK;
}

esp_err_t nand_erase_block(spi_nand_flash_device_t *handle, uint32_t block)
{
    ESP_LOGV(TAG, "erase_block, block=%"PRIu32",", block);
    esp_err_t ret = ESP_OK;
    uint8_t status;

    uint32_t first_block_page = block * (1 << handle->chip.log2_ppb);

    ESP_GOTO_ON_ERROR(spi_nand_write_enable(handle), fail, TAG, "");
    ESP_GOTO_ON_ERROR(spi_nand_erase_block(handle, first_block_page),
                      fail, TAG, "");
    ESP_GOTO_ON_ERROR(nand_wait_for_ready(handle,
                                          handle->chip.erase_block_delay_us, &status),
                      fail, TAG, "");

    if ((status & STAT_ERASE_FAILED) != 0) {
        ret = ESP_ERR_NOT_FINISHED;
    }
    return ret;

fail:
    ESP_LOGE(TAG, "Error in nand_erase %d", ret);
    return ret;
}

static esp_err_t nand_erase_good_block(spi_nand_flash_device_t *handle, uint32_t block)
{
    ESP_LOGV(TAG, "erase_block, block=%"PRIu32",", block);
    esp_err_t ret = ESP_OK;
    bool is_bad = false;
    ret = nand_is_bad(handle, block, &is_bad);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Error querying bad block status for block=%"PRIu32"", block);
        return ret;
    }
    if (is_bad) {
        ESP_LOGD(TAG, "skip erase of bad block=%"PRIu32"", block);
        return ESP_OK;
    }
    ret = nand_erase_block(handle, block);
    return ret;
}

esp_err_t nand_erase_chip(spi_nand_flash_device_t *handle)
{
    esp_err_t ret = ESP_OK;
    for (int i = 0; i < handle->chip.num_blocks; i++) {
        esp_err_t err = nand_erase_good_block(handle, (uint32_t)i);
        if (err == ESP_ERR_NOT_FINISHED) {
            ret = ESP_ERR_NOT_FINISHED;
        } else if (err != ESP_OK) {
            ESP_LOGE(TAG, "Error in nand_erase_chip %d", err);
            return err;
        }
    }
    return ret;
}

#if CONFIG_NAND_FLASH_VERIFY_WRITE
/* Reloads the programmed page from the array and compares data and markers with what was written.
 * Any failure is ESP_ERR_NOT_FINISHED since the page has been programmed. buf must hold a page. */
static esp_err_t s_verify_page(spi_nand_flash_device_t *handle, uint32_t page, uint16_t column_addr,
                               const uint8_t *data, const uint8_t *markers, uint8_t *buf)
{
    uint8_t status;
    uint8_t read_markers[4];
    ESP_RETURN_ON_FALSE(read_page_and_wait(handle, page, &status) == ESP_OK, ESP_ERR_NOT_FINISHED, TAG,
                        "verify: failed to reload page=%"PRIu32, page);
    ESP_RETURN_ON_FALSE(nand_ecc_check_status(handle, status) == ESP_OK, ESP_ERR_NOT_FINISHED, TAG,
                        "verify: page=%"PRIu32" read, ecc error", page);
    ESP_RETURN_ON_FALSE(spi_nand_read(handle, buf, column_addr, handle->chip.page_size) == ESP_OK,
                        ESP_ERR_NOT_FINISHED, TAG, "verify: failed to read data of page=%"PRIu32, page);
    ESP_RETURN_ON_FALSE(memcmp(buf, data, handle->chip.page_size) == 0, ESP_ERR_NOT_FINISHED, TAG,
                        "verify: data mismatch, page=%"PRIu32, page);
    ESP_RETURN_ON_FALSE(spi_nand_read(handle, read_markers, column_addr + handle->chip.page_size,
                                      sizeof(read_markers)) == ESP_OK,
                        ESP_ERR_NOT_FINISHED, TAG, "verify: failed to read markers of page=%"PRIu32, page);
    ESP_RETURN_ON_FALSE(memcmp(read_markers, markers, sizeof(read_markers)) == 0, ESP_ERR_NOT_FINISHED, TAG,
                        "verify: markers mismatch, page=%"PRIu32, page);
    return ESP_OK;
}
#endif //CONFIG_NAND_FLASH_VERIFY_WRITE

esp_err_t nand_prog(spi_nand_flash_device_t *handle, uint32_t page, const uint8_t *data)
{
    ESP_LOGV(TAG, "prog, page=%"PRIu32",", page);
    esp_err_t ret = ESP_OK;
    // Markers layout: [bad_block_marker (bytes 0-1)][page_used_marker (bytes 2-3)]
    // For good block with used page: bad=0xFFFF, used=0x0000
    uint8_t markers[4] = { 0xFF, 0xFF, 0x00, 0x00 };
#if CONFIG_NAND_FLASH_VERIFY_WRITE
    uint8_t *verify_buf = NULL;
#endif //CONFIG_NAND_FLASH_VERIFY_WRITE

    uint32_t block = page >> handle->chip.log2_ppb;
    uint16_t column_addr = get_column_address(handle, block, 0);

    /* Full main-page load uses reset-to-0xFF opcode; no pre-read needed. */
#if CONFIG_NAND_FLASH_VERIFY_WRITE
    verify_buf = heap_caps_malloc(handle->chip.page_size, NAND_PAGE_BUF_CAPS);
    ESP_GOTO_ON_FALSE(verify_buf != NULL, ESP_ERR_NO_MEM, fail, TAG, "nomem");
#endif //CONFIG_NAND_FLASH_VERIFY_WRITE
    ESP_GOTO_ON_ERROR(spi_nand_write_enable(handle), fail, TAG, "");
    ESP_GOTO_ON_ERROR(spi_nand_program_load(handle, data, column_addr, handle->chip.page_size),
                      fail, TAG, "");
    // Write 4 bytes: bad block marker (0xFFFF - good block) + page used marker (0x0000 - used)
    ESP_GOTO_ON_ERROR(spi_nand_program_load(handle, (uint8_t *)&markers,
                                            column_addr + handle->chip.page_size, 4), fail, TAG, "");

    ESP_GOTO_ON_ERROR(program_execute_and_wait(handle, page), fail, TAG, "");

#if CONFIG_NAND_FLASH_VERIFY_WRITE
    ESP_GOTO_ON_ERROR(s_verify_page(handle, page, column_addr, data, markers, verify_buf), fail, TAG,
                      "prog page=%"PRIu32" write verification failed", page);
    free(verify_buf);
#endif //CONFIG_NAND_FLASH_VERIFY_WRITE

    return ret;
fail:
#if CONFIG_NAND_FLASH_VERIFY_WRITE
    free(verify_buf);
#endif //CONFIG_NAND_FLASH_VERIFY_WRITE
    ESP_LOGE(TAG, "Error in nand_prog %d", ret);
    return ret;
}

esp_err_t nand_is_free(spi_nand_flash_device_t *handle, uint32_t page, bool *is_free_status)
{
    esp_err_t ret = ESP_OK;
    // Markers layout: [bad_block_marker (bytes 0-1)][page_used_marker (bytes 2-3)]
    uint8_t markers[4];
    uint8_t status = 0;

    ESP_GOTO_ON_ERROR(read_page_and_wait(handle, page, &status), fail, TAG, "");

    /* An interrupted program leaves bit flips or ECC errors even before OOB markers are written. */
    if (nand_ecc_check_status(handle, status) != ESP_OK ||
            handle->chip.ecc_data.ecc_corrected_bits_status != NAND_ECC_OK) {
        *is_free_status = false;
        return ESP_OK;
    }

    uint32_t block = page >> handle->chip.log2_ppb;
    uint16_t column_addr = get_column_address(handle, block, handle->chip.page_size);

    // Read 4 bytes to verify both bad block marker and page used marker are still erased
    ESP_GOTO_ON_ERROR(spi_nand_read(handle, (uint8_t *)handle->read_buffer,
                                    column_addr, 4), fail, TAG, "");

    memcpy(&markers, handle->read_buffer, sizeof(markers));
    ESP_LOGV(TAG, "is free, page=%"PRIu32", used_marker=%02x,%02x,", page, markers[2], markers[3]);
    if (markers[0] != 0xFF || markers[1] != 0xFF || markers[2] != 0xFF || markers[3] != 0xFF) {
        *is_free_status = false;
        return ESP_OK;
    }

    /* Inspect full main data so an early torn write with clean OOB markers is never reprogrammed. */
    uint16_t main_col = get_column_address(handle, block, 0);
    ESP_GOTO_ON_ERROR(spi_nand_read(handle, handle->read_buffer,
                                    main_col, handle->chip.page_size), fail, TAG, "");
    const uint32_t *words = (const uint32_t *)(const void *)handle->read_buffer;
    const uint32_t word_count = handle->chip.page_size / sizeof(uint32_t);
    for (uint32_t i = 0; i < word_count; ++i) {
        if (words[i] != 0xFFFFFFFFU) {
            *is_free_status = false;
            return ESP_OK;
        }
    }

    *is_free_status = true;
    return ret;
fail:
    ESP_LOGE(TAG, "Error in nand_is_free %d", ret);
    return ret;
}

esp_err_t nand_read(spi_nand_flash_device_t *handle, uint32_t page, size_t offset, size_t length, uint8_t *data)
{
    ESP_LOGV(TAG, "read, page=%"PRIu32", offset=%d, length=%d", page, offset, length);
    assert(page < handle->chip.num_blocks * (1 << handle->chip.log2_ppb));
    esp_err_t ret = ESP_OK;
    uint8_t status;

    ESP_GOTO_ON_ERROR(read_page_and_wait(handle, page, &status), fail, TAG, "");

    ret = nand_ecc_check_status(handle, status);
    if (ret != ESP_OK) {
        ESP_LOGD(TAG, "read ecc error, page=%"PRIu32"", page);
        return ret;
    }

    uint32_t block = page >> handle->chip.log2_ppb;
    uint16_t column_addr = get_column_address(handle, block, offset);

    ESP_GOTO_ON_ERROR(spi_nand_read(handle, data, column_addr, length), fail, TAG, "");

    return ret;
fail:
    ESP_LOGE(TAG, "Error in nand_read %d", ret);
    return ret;
}

static bool nand_copy_needs_ram_path(const spi_nand_chip_t *chip,
                                     uint32_t src_block,
                                     uint32_t dst_block,
                                     uint16_t src_column_addr,
                                     uint16_t dst_column_addr)
{
    if (src_column_addr != dst_column_addr) {
        return true;
    }
    // Each LUN has its own cache register, so Internal Data Move cannot cross LUNs
    if (chip->num_luns_per_target > 1) {
        uint32_t blocks_per_lun = chip->num_blocks / chip->num_luns_per_target;
        if (src_block / blocks_per_lun != dst_block / blocks_per_lun) {
            return true;
        }
    }
    return (chip->flags & NAND_FLAG_IDM_SAME_PARITY_REQUIRED) &&
           ((src_block & 1U) != (dst_block & 1U));
}

esp_err_t nand_copy(spi_nand_flash_device_t *handle, uint32_t src, uint32_t dst)
{
    ESP_LOGD(TAG, "copy, src=%"PRIu32", dst=%"PRIu32"", src, dst);
    esp_err_t ret = ESP_OK;
    uint8_t *copy_buf = NULL;
    // Markers layout: [bad_block_marker (bytes 0-1)][page_used_marker (bytes 2-3)]
    // For good block with used page: bad=0xFFFF, used=0x0000
    uint8_t markers[4] = { 0xFF, 0xFF, 0x00, 0x00 };
#if CONFIG_NAND_FLASH_VERIFY_WRITE
    uint8_t *verify_buf = NULL;
#endif //CONFIG_NAND_FLASH_VERIFY_WRITE

    uint8_t status;
    ESP_GOTO_ON_ERROR(read_page_and_wait(handle, src, &status), fail, TAG, "");

    ret = nand_ecc_check_status(handle, status);
    if (ret != ESP_OK) {
        ESP_LOGD(TAG, "copy, ecc error");
        return ret;
    }

    uint32_t src_block = src >> handle->chip.log2_ppb;
    uint32_t dst_block = dst >> handle->chip.log2_ppb;
    uint16_t src_column_addr = get_column_address(handle, src_block, 0);
    uint16_t dst_column_addr = get_column_address(handle, dst_block, 0);

    // Copy through RAM when HW Internal Data Move is not valid for this src/dst pair.
    bool need_ram_copy = nand_copy_needs_ram_path(&handle->chip, src_block, dst_block,
                                                  src_column_addr, dst_column_addr);
    bool need_copy_buf = need_ram_copy;
#if CONFIG_NAND_FLASH_VERIFY_WRITE
    need_copy_buf = true;
#endif //CONFIG_NAND_FLASH_VERIFY_WRITE

    // Allocate before Program Execute so an allocation failure leaves dst untouched
    if (need_copy_buf) {
#if CONFIG_NAND_FLASH_VERIFY_WRITE
        copy_buf = heap_caps_malloc(handle->chip.page_size, NAND_PAGE_BUF_CAPS);
        ESP_GOTO_ON_FALSE(copy_buf, ESP_ERR_NO_MEM, fail, TAG, "Failed to allocate copy buffer");
#else
        /* Reuse pre-allocated DMA read_buffer to avoid per-copy heap allocation. */
        copy_buf = handle->read_buffer;
        ESP_GOTO_ON_FALSE(copy_buf, ESP_ERR_INVALID_STATE, fail, TAG, "read_buffer is NULL");
#endif
        // The cache is invalid after Program Execute, so capture src now (reference for verify)
        ESP_GOTO_ON_ERROR(spi_nand_read(handle, copy_buf, src_column_addr, handle->chip.page_size), fail, TAG, "");
    }
#if CONFIG_NAND_FLASH_VERIFY_WRITE
    verify_buf = heap_caps_malloc(handle->chip.page_size, NAND_PAGE_BUF_CAPS);
    ESP_GOTO_ON_FALSE(verify_buf != NULL, ESP_ERR_NO_MEM, fail, TAG, "nomem");
#endif //CONFIG_NAND_FLASH_VERIFY_WRITE

    ESP_GOTO_ON_ERROR(spi_nand_write_enable(handle), fail, TAG, "");

    if (need_ram_copy) {
        ESP_GOTO_ON_ERROR(spi_nand_program_load(handle, copy_buf, dst_column_addr, handle->chip.page_size),
                          fail, TAG, "");
    }
    /* Always rewrite clean OOB markers so an unprotected BBM bitflip on src never poisons dst block page 0. */
    ESP_GOTO_ON_ERROR(spi_nand_program_load(handle, markers,
                                            dst_column_addr + handle->chip.page_size, sizeof(markers)),
                      fail, TAG, "");

    ESP_GOTO_ON_ERROR(program_execute_and_wait(handle, dst), fail, TAG, "");

#if CONFIG_NAND_FLASH_VERIFY_WRITE
    ESP_GOTO_ON_ERROR(s_verify_page(handle, dst, dst_column_addr, copy_buf, markers, verify_buf), fail, TAG,
                      "copy src_page=%"PRIu32" dst_page=%"PRIu32" (%s) write verification failed", src, dst,
                      need_ram_copy ? "via RAM" : "internal data move");
    free(verify_buf);
    free(copy_buf);
#endif //CONFIG_NAND_FLASH_VERIFY_WRITE
    return ret;

fail:
#if CONFIG_NAND_FLASH_VERIFY_WRITE
    free(verify_buf);
    free(copy_buf);
#endif //CONFIG_NAND_FLASH_VERIFY_WRITE
    ESP_LOGE(TAG, "Error in nand_copy %d", ret);
    return ret;
}

esp_err_t nand_get_ecc_status(spi_nand_flash_device_t *handle, uint32_t page)
{
    esp_err_t ret = ESP_OK;
    uint8_t status;
    ESP_GOTO_ON_ERROR(read_page_and_wait(handle, page, &status), fail, TAG, "");

    esp_err_t ecc_ret = nand_ecc_check_status(handle, status);
    if (ecc_ret == ESP_FAIL) {
        /* ECC verdict is reported via ecc_corrected_bits_status, not the return code. */
        ESP_LOGD(TAG, "read ecc error, page=%"PRIu32"", page);
    } else if (ecc_ret != ESP_OK) {
        ret = ecc_ret;
        goto fail;
    }
    return ret;

fail:
    ESP_LOGE(TAG, "Error in nand_get_ecc_status %d", ret);
    return ret;
}
