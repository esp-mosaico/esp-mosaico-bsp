/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include "bsp/nand_flash.h"
#include "dhara/map.h"
#include "esp_heap_caps.h"
#include "esp_nand_blockdev.h"
#include "esp_rom_sys.h"
#include "mosaico_nand_storage.h"
#include "nand.h"
#include "nand_test_common.h"
#include "spi_nand_oper.h"
#include "unity.h"

/* Faults are injected through the linker wraps in CMakeLists.txt; the driver is unmodified. */
#define MAX_COPIES 128U
#define MAX_PROGS 256U
#define MAX_MARKS 8U
#define MAX_PAGES (1U << 17)
#define MAX_PAGE_SIZE 4096U
#define DATA_SEED 0xC0FE0000U
#define DHARA_RETRIES 8U /* DHARA_MAX_RETRIES */

typedef struct {
    uint32_t src;
    uint32_t dst;
    esp_err_t ret;
} copy_record_t;

typedef struct {
    uint32_t page;
    esp_err_t ret;
} prog_record_t;

static struct {
    bool active;
    bool in_copy;
    bool in_prog;
    uint32_t log2_ppb;
    bool fail_copy_read;            /* Next copy: the source read fails before Program Execute. */
    bool fail_copy_execute;         /* Next copy: Program Execute is sent, then reports a timeout. */
    bool fail_prog;                 /* Next program at page offset >= 2 fails in Program Execute. */
    bool fail_copy_read_after_prog; /* Arm fail_copy_read when fail_prog fires. */
    bool prog_failed;
    uint32_t failed_prog_page;
    uint32_t fail_prog_load;        /* Next programs fail to load the cache, before Program Execute. */
    bool fail_checkpoint_load;      /* fail_prog_load skips the first program of a write: the user page. */
    uint32_t progs_in_write;
    copy_record_t copies[MAX_COPIES];
    size_t copy_count;
    prog_record_t progs[MAX_PROGS];
    size_t prog_count;
    uint32_t marks[MAX_MARKS];
    size_t mark_count;
    uint32_t double_programs;
    bool ecc_inject_armed;
    uint32_t ecc_inject_page;
    nand_ecc_status_t ecc_inject_status;
    bool fail_is_bad;
    uint32_t is_bad_count;
    bool force_status_busy;
    bool clear_busy_on_reset;
    bool clear_busy_on_read_page;
    uint32_t reset_count;
    uint32_t read_page_count;
    uint32_t recovery_read_count;
    uint32_t recovery_read_page;
} s_fault;
static uint32_t s_programmed[MAX_PAGES / 32U];
static esp_blockdev_handle_t s_device;
static uint32_t s_page_size;
static uint8_t s_expected[MAX_PAGE_SIZE];
static uint8_t s_actual[MAX_PAGE_SIZE];

esp_err_t __real_nand_copy(spi_nand_flash_device_t *handle, uint32_t src, uint32_t dst);
esp_err_t __real_nand_prog(spi_nand_flash_device_t *handle, uint32_t page, const uint8_t *data);
esp_err_t __real_nand_read(spi_nand_flash_device_t *handle, uint32_t page, size_t offset, size_t length, uint8_t *data);
esp_err_t __real_nand_mark_bad(spi_nand_flash_device_t *handle, uint32_t block);
esp_err_t __real_nand_is_bad(spi_nand_flash_device_t *handle, uint32_t block, bool *is_bad_status);
esp_err_t __real_spi_nand_read_page(spi_nand_flash_device_t *handle, uint32_t page);
esp_err_t __real_spi_nand_program_load(spi_nand_flash_device_t *handle, const uint8_t *data, uint16_t column,
                                       uint16_t length);
esp_err_t __real_spi_nand_program_execute(spi_nand_flash_device_t *handle, uint32_t page);
esp_err_t __real_spi_nand_erase_block(spi_nand_flash_device_t *handle, uint32_t page);
esp_err_t __real_spi_nand_read_register(spi_nand_flash_device_t *handle, uint8_t reg, uint8_t *val);
esp_err_t __real_spi_nand_reset(spi_nand_flash_device_t *handle);

esp_err_t __wrap_nand_copy(spi_nand_flash_device_t *handle, uint32_t src, uint32_t dst)
{
    if (!s_fault.active) return __real_nand_copy(handle, src, dst);
    s_fault.in_copy = true;
    esp_err_t ret = __real_nand_copy(handle, src, dst);
    s_fault.in_copy = false;
    if (s_fault.copy_count < MAX_COPIES) s_fault.copies[s_fault.copy_count] = (copy_record_t) {src, dst, ret};
    ++s_fault.copy_count;
    printf("copy_fault copy src=%" PRIu32 " dst=%" PRIu32 " ret=0x%x\n", src, dst, (unsigned)ret);
    return ret;
}

esp_err_t __wrap_nand_prog(spi_nand_flash_device_t *handle, uint32_t page, const uint8_t *data)
{
    if (!s_fault.active) return __real_nand_prog(handle, page, data);
    ++s_fault.progs_in_write;
    s_fault.in_prog = true;
    esp_err_t ret = __real_nand_prog(handle, page, data);
    s_fault.in_prog = false;
    if (s_fault.prog_count < MAX_PROGS) s_fault.progs[s_fault.prog_count] = (prog_record_t) {page, ret};
    ++s_fault.prog_count;
    printf("copy_fault prog page=%" PRIu32 " ret=0x%x\n", page, (unsigned)ret);
    return ret;
}

esp_err_t __wrap_spi_nand_program_load(spi_nand_flash_device_t *handle, const uint8_t *data, uint16_t column,
                                       uint16_t length)
{
    if (s_fault.active && s_fault.in_prog && s_fault.fail_prog_load > 0 &&
            (!s_fault.fail_checkpoint_load || s_fault.progs_in_write >= 2)) {
        --s_fault.fail_prog_load;
        printf("copy_fault program load fails\n");
        return ESP_ERR_TIMEOUT;
    }
    return __real_spi_nand_program_load(handle, data, column, length);
}

esp_err_t __wrap_nand_read(spi_nand_flash_device_t *handle, uint32_t page, size_t offset, size_t length, uint8_t *data)
{
    esp_err_t ret = __real_nand_read(handle, page, offset, length, data);
    if (s_fault.active && ret == ESP_OK && s_fault.ecc_inject_armed && page == s_fault.ecc_inject_page) {
        s_fault.ecc_inject_armed = false;
        handle->chip.ecc_data.ecc_corrected_bits_status = s_fault.ecc_inject_status;
    }
    return ret;
}

/* Record instead of writing the marker, so the test board keeps its blocks. */
esp_err_t __wrap_nand_mark_bad(spi_nand_flash_device_t *handle, uint32_t block)
{
    if (!s_fault.active) return __real_nand_mark_bad(handle, block);
    if (s_fault.mark_count < MAX_MARKS) s_fault.marks[s_fault.mark_count] = block;
    ++s_fault.mark_count;
    printf("copy_fault mark_bad block=%" PRIu32 "\n", block);
    return ESP_OK;
}

esp_err_t __wrap_nand_is_bad(spi_nand_flash_device_t *handle, uint32_t block, bool *is_bad_status)
{
    if (s_fault.active) {
        ++s_fault.is_bad_count;
    }
    if (s_fault.active && s_fault.fail_is_bad) {
        return ESP_ERR_TIMEOUT;
    }
    return __real_nand_is_bad(handle, block, is_bad_status);
}

esp_err_t __wrap_spi_nand_read_register(spi_nand_flash_device_t *handle, uint8_t reg, uint8_t *val)
{
    if (s_fault.active && s_fault.force_status_busy && reg == REG_STATUS) {
        *val = STAT_BUSY;
        return ESP_OK;
    }
    return __real_spi_nand_read_register(handle, reg, val);
}

esp_err_t __wrap_spi_nand_reset(spi_nand_flash_device_t *handle)
{
    if (s_fault.active) {
        ++s_fault.reset_count;
        if (s_fault.clear_busy_on_reset) {
            s_fault.force_status_busy = false;
        }
    }
    return __real_spi_nand_reset(handle);
}

esp_err_t __wrap_spi_nand_read_page(spi_nand_flash_device_t *handle, uint32_t page)
{
    if (s_fault.active) {
        ++s_fault.read_page_count;
        if (s_fault.force_status_busy) {
            ++s_fault.recovery_read_count;
            s_fault.recovery_read_page = page;
            if (s_fault.clear_busy_on_read_page) {
                s_fault.force_status_busy = false;
            }
        }
    }
    if (s_fault.active && s_fault.in_copy && s_fault.fail_copy_read) {
        s_fault.fail_copy_read = false;
        printf("copy_fault source read fails page=%" PRIu32 "\n", page);
        return ESP_ERR_TIMEOUT;
    }
    return __real_spi_nand_read_page(handle, page);
}

esp_err_t __wrap_spi_nand_erase_block(spi_nand_flash_device_t *handle, uint32_t page)
{
    esp_err_t ret = __real_spi_nand_erase_block(handle, page);
    if (s_fault.active && ret == ESP_OK) {
        const uint32_t first = page & ~((1U << s_fault.log2_ppb) - 1U);
        for (uint32_t p = first; p < first + (1U << s_fault.log2_ppb) && p < MAX_PAGES; ++p) s_programmed[p / 32U] &= ~(1U << (p % 32U));
    }
    return ret;
}

static void wait_idle(spi_nand_flash_device_t *handle)
{
    uint8_t status = STAT_BUSY;
    for (unsigned i = 0; i < 10000U && (status & STAT_BUSY); ++i) {
        if (spi_nand_read_register(handle, REG_STATUS, &status) != ESP_OK) return;
        esp_rom_delay_us(10);
    }
}

esp_err_t __wrap_spi_nand_program_execute(spi_nand_flash_device_t *handle, uint32_t page)
{
    if (!s_fault.active) return __real_spi_nand_program_execute(handle, page);
    if (!s_fault.in_copy && s_fault.fail_prog && (page & ((1U << s_fault.log2_ppb) - 1U)) >= 2U) {
        s_fault.fail_prog = false;
        s_fault.prog_failed = true;
        s_fault.failed_prog_page = page;
        s_fault.fail_copy_read = s_fault.fail_copy_read_after_prog;
        printf("copy_fault program fails page=%" PRIu32 "\n", page);
        return ESP_ERR_INVALID_STATE;
    }
    if (page < MAX_PAGES) {
        const uint32_t bit = 1U << (page % 32U);
        if (s_programmed[page / 32U] & bit) {
            ++s_fault.double_programs;
            printf("copy_fault page programmed twice page=%" PRIu32 "\n", page);
        }
        s_programmed[page / 32U] |= bit;
    }
    esp_err_t ret = __real_spi_nand_program_execute(handle, page);
    if (ret == ESP_OK && s_fault.in_copy && s_fault.fail_copy_execute) {
        s_fault.fail_copy_execute = false;
        /* The driver sees an unknown result, but later commands must not reach a busy chip. */
        wait_idle(handle);
        printf("copy_fault program execute times out page=%" PRIu32 "\n", page);
        return ESP_ERR_TIMEOUT;
    }
    return ret;
}

void nand_copy_fault_cleanup(void);
static void ram_nand_cleanup(void);

void nand_copy_fault_cleanup(void)
{
    memset(&s_fault, 0, sizeof(s_fault));
    if (s_device) {
        (void)s_device->ops->release(s_device);
        s_device = NULL;
    }
    ram_nand_cleanup();
}

/* Opens the Dhara block device with an empty map and starts recording. */
static void fault_open(void)
{
    (void)mosaico_nand_storage_unmount();
    TEST_ESP_OK(bsp_nand_flash_init_blockdev(NULL, &s_device));
    esp_blockdev_cmd_arg_nand_flash_info_t info = {0};
    TEST_ESP_OK(s_device->ops->ioctl(s_device, ESP_BLOCKDEV_CMD_GET_NAND_FLASH_INFO, &info));
    TEST_ASSERT_TRUE(((uint64_t)info.geometry.num_blocks << info.geometry.log2_ppb) <= MAX_PAGES);
    s_page_size = (uint32_t)s_device->geometry.write_size;
    TEST_ASSERT_TRUE(s_page_size > 0 && s_page_size <= MAX_PAGE_SIZE);
    /* An empty map skips the clear, which would leave the head where the last test stopped. */
    memset(s_expected, 0xA5, s_page_size);
    TEST_ESP_OK(s_device->ops->write(s_device, s_expected, 0, s_page_size));
    esp_blockdev_cmd_arg_erase_t trim_all = {
        .start_addr = 0,
        .erase_len = (size_t)s_device->geometry.disk_size,
    };
    TEST_ESP_OK(s_device->ops->ioctl(s_device, ESP_BLOCKDEV_CMD_MARK_DELETED, &trim_all));
    memset(&s_fault, 0, sizeof(s_fault));
    memset(s_programmed, 0, sizeof(s_programmed));
    s_fault.log2_ppb = info.geometry.log2_ppb;
    s_fault.active = true;
}

static esp_err_t write_sector(uint32_t sector)
{
    nand_test_fill_random(s_expected, s_page_size, DATA_SEED + sector);
    return s_device->ops->write(s_device, s_expected, (uint64_t)sector * s_page_size, s_page_size);
}

static esp_err_t sync_device(void)
{
    return s_device->ops->sync(s_device);
}

static void verify_sectors(uint32_t count)
{
    for (uint32_t sector = 0; sector < count; ++sector) {
        nand_test_fill_random(s_expected, s_page_size, DATA_SEED + sector);
        TEST_ESP_OK(s_device->ops->read(s_device, s_actual, s_page_size, (uint64_t)sector * s_page_size, s_page_size));
        TEST_ASSERT_EQUAL_UINT8_ARRAY(s_expected, s_actual, s_page_size);
    }
}

/* Writes sectors from *written on until an armed checkpoint load failure fires. */
static esp_err_t write_until_checkpoint_fails(uint32_t *written)
{
    const uint32_t armed = s_fault.fail_prog_load;
    const uint32_t limit = *written + (1U << s_fault.log2_ppb);
    while (*written < limit) {
        s_fault.progs_in_write = 0;
        esp_err_t err = write_sector(*written);
        if (err == ESP_OK) ++*written;
        if (err != ESP_OK || s_fault.fail_prog_load < armed) return err;
    }
    return ESP_ERR_NOT_FOUND;
}

static size_t first_failed_prog(void)
{
    const size_t recorded = s_fault.prog_count < MAX_PROGS ? s_fault.prog_count : MAX_PROGS;
    size_t i = 0;
    while (i < recorded && s_fault.progs[i].ret == ESP_OK) ++i;
    TEST_ASSERT_TRUE(i < recorded);
    return i;
}

TEST_CASE("P0 copy failing before Program Execute keeps the block", "[nand][storage][p0][auto][destructive]")
{
    fault_open();
    for (uint32_t sector = 0; sector < 3; ++sector) TEST_ESP_OK(write_sector(sector));
    s_fault.fail_copy_read = true;
    TEST_ASSERT_NOT_EQUAL(ESP_OK, sync_device());
    TEST_ASSERT_FALSE(s_fault.fail_copy_read);
    TEST_ASSERT_EQUAL(1, s_fault.copy_count);
    TEST_ASSERT_EQUAL(ESP_ERR_TIMEOUT, s_fault.copies[0].ret);
    TEST_ASSERT_EQUAL(0, s_fault.mark_count);
    /* The retry copies the same source to the same, still erased, destination page. */
    TEST_ESP_OK(sync_device());
    TEST_ASSERT_GREATER_OR_EQUAL(2, s_fault.copy_count);
    TEST_ASSERT_EQUAL_UINT32(s_fault.copies[0].src, s_fault.copies[1].src);
    TEST_ASSERT_EQUAL_UINT32(s_fault.copies[0].dst, s_fault.copies[1].dst);
    TEST_ASSERT_EQUAL(0, s_fault.mark_count);
    TEST_ASSERT_EQUAL(0, s_fault.double_programs);
    verify_sectors(3);
    nand_copy_fault_cleanup();
}

TEST_CASE("P0 recovery resumes at its source page after a copy failure", "[nand][storage][p0][auto][destructive]")
{
    fault_open();
    uint32_t written = 0;
    for (; written < 10; ++written) TEST_ESP_OK(write_sector(written));
    /* A program failure starts a recovery whose first copy fails before Program Execute. */
    s_fault.fail_prog = true;
    s_fault.fail_copy_read_after_prog = true;
    const uint32_t limit = written + (2U << s_fault.log2_ppb);
    esp_err_t err = ESP_OK;
    while (err == ESP_OK && written < limit) {
        err = write_sector(written);
        if (err == ESP_OK) ++written;
    }
    TEST_ASSERT_TRUE(s_fault.prog_failed);
    TEST_ASSERT_NOT_EQUAL(ESP_OK, err);
    TEST_ASSERT_FALSE(s_fault.fail_copy_read);
    TEST_ASSERT_EQUAL(1, s_fault.copy_count);
    TEST_ASSERT_EQUAL(ESP_ERR_TIMEOUT, s_fault.copies[0].ret);
    TEST_ASSERT_EQUAL(0, s_fault.mark_count);
    /* The next write first finishes the recovery, starting again at the failed source page. */
    TEST_ESP_OK(write_sector(written));
    ++written;
    TEST_ASSERT_GREATER_OR_EQUAL(2, s_fault.copy_count);
    TEST_ASSERT_EQUAL_UINT32(s_fault.copies[0].src, s_fault.copies[1].src);
    TEST_ASSERT_EQUAL_UINT32(s_fault.copies[0].dst, s_fault.copies[1].dst);
    TEST_ASSERT_EQUAL(1, s_fault.mark_count);
    TEST_ASSERT_EQUAL_UINT32(s_fault.failed_prog_page >> s_fault.log2_ppb, s_fault.marks[0]);
    TEST_ESP_OK(sync_device());
    TEST_ASSERT_EQUAL(0, s_fault.double_programs);
    printf("copy_fault recovery copies=%u sectors=%" PRIu32 "\n", (unsigned)s_fault.copy_count, written);
    verify_sectors(written);
    nand_copy_fault_cleanup();
}

TEST_CASE("P0 copy failing after Program Execute never reprograms the page", "[nand][storage][p0][auto][destructive]")
{
    fault_open();
    for (uint32_t sector = 0; sector < 3; ++sector) TEST_ESP_OK(write_sector(sector));
    s_fault.fail_copy_execute = true;
    TEST_ESP_OK(sync_device());
    TEST_ASSERT_FALSE(s_fault.fail_copy_execute);
    TEST_ASSERT_GREATER_OR_EQUAL(1, s_fault.copy_count);
    TEST_ASSERT_EQUAL(ESP_ERR_NOT_FINISHED, s_fault.copies[0].ret);
    const uint32_t failed_dst = s_fault.copies[0].dst;
    const size_t recorded = s_fault.copy_count < MAX_COPIES ? s_fault.copy_count : MAX_COPIES;
    for (size_t i = 1; i < recorded; ++i) TEST_ASSERT_NOT_EQUAL_UINT32(failed_dst, s_fault.copies[i].dst);
    bool retired = false;
    for (size_t i = 0; i < s_fault.mark_count && i < MAX_MARKS; ++i) retired |= s_fault.marks[i] == failed_dst >> s_fault.log2_ppb;
    TEST_ASSERT_TRUE(retired);
    TEST_ESP_OK(sync_device());
    TEST_ASSERT_EQUAL(0, s_fault.double_programs);
    verify_sectors(3);
    nand_copy_fault_cleanup();
}

TEST_CASE("P0 program failing before Program Execute keeps the block", "[nand][storage][p0][auto][destructive]")
{
    fault_open();
    for (uint32_t sector = 0; sector < 3; ++sector) TEST_ESP_OK(write_sector(sector));
    s_fault.prog_count = 0;
    s_fault.fail_prog_load = 1;
    TEST_ASSERT_NOT_EQUAL(ESP_OK, write_sector(3));
    TEST_ASSERT_EQUAL(0, s_fault.fail_prog_load);
    TEST_ASSERT_EQUAL(1, s_fault.prog_count);
    TEST_ASSERT_EQUAL(ESP_ERR_TIMEOUT, s_fault.progs[0].ret);
    /* The retry programs the same, still erased, page. */
    TEST_ESP_OK(write_sector(3));
    TEST_ASSERT_GREATER_OR_EQUAL(2, s_fault.prog_count);
    TEST_ASSERT_EQUAL_UINT32(s_fault.progs[0].page, s_fault.progs[1].page);
    TEST_ASSERT_EQUAL(ESP_OK, s_fault.progs[1].ret);
    TEST_ASSERT_EQUAL(0, s_fault.mark_count);
    TEST_ESP_OK(sync_device());
    TEST_ASSERT_EQUAL(0, s_fault.double_programs);
    verify_sectors(4);
    nand_copy_fault_cleanup();
}

TEST_CASE("P0 checkpoint failing before Program Execute is retried in place", "[nand][storage][p0][auto][destructive]")
{
    fault_open();
    uint32_t written = 0;
    s_fault.fail_prog_load = 1;
    s_fault.fail_checkpoint_load = true;
    TEST_ESP_OK(write_until_checkpoint_fails(&written));
    TEST_ASSERT_EQUAL(0, s_fault.fail_prog_load);
    const size_t failed = first_failed_prog();
    TEST_ASSERT_TRUE(failed + 1 < s_fault.prog_count && failed + 1 < MAX_PROGS);
    TEST_ASSERT_EQUAL(ESP_ERR_TIMEOUT, s_fault.progs[failed].ret);
    TEST_ASSERT_EQUAL_UINT32(s_fault.progs[failed].page, s_fault.progs[failed + 1].page);
    TEST_ASSERT_EQUAL(ESP_OK, s_fault.progs[failed + 1].ret);
    TEST_ASSERT_EQUAL(0, s_fault.mark_count);
    TEST_ESP_OK(sync_device());
    TEST_ASSERT_EQUAL(0, s_fault.double_programs);
    printf("copy_fault checkpoint page=%" PRIu32 " sectors=%" PRIu32 "\n", s_fault.progs[failed].page, written);
    verify_sectors(written);
    nand_copy_fault_cleanup();
}

TEST_CASE("P0 checkpoint failing repeatedly before Program Execute retires the block", "[nand][storage][p0][auto][destructive]")
{
    fault_open();
    uint32_t written = 0;
    s_fault.fail_prog_load = DHARA_RETRIES;
    s_fault.fail_checkpoint_load = true;
    TEST_ESP_OK(write_until_checkpoint_fails(&written));
    TEST_ASSERT_EQUAL(0, s_fault.fail_prog_load);
    const size_t failed = first_failed_prog();
    const size_t recorded = s_fault.prog_count < MAX_PROGS ? s_fault.prog_count : MAX_PROGS;
    TEST_ASSERT_TRUE(failed + DHARA_RETRIES <= recorded);
    const uint32_t checkpoint = s_fault.progs[failed].page;
    for (size_t i = failed; i < failed + DHARA_RETRIES; ++i) {
        TEST_ASSERT_EQUAL_UINT32(checkpoint, s_fault.progs[i].page);
        TEST_ASSERT_EQUAL(ESP_ERR_TIMEOUT, s_fault.progs[i].ret);
    }
    /* Out of retries, the block is relocated and retired; the checkpoint page is never programmed. */
    for (size_t i = failed + DHARA_RETRIES; i < recorded; ++i) TEST_ASSERT_NOT_EQUAL_UINT32(checkpoint, s_fault.progs[i].page);
    TEST_ASSERT_EQUAL(1, s_fault.mark_count);
    TEST_ASSERT_EQUAL_UINT32(checkpoint >> s_fault.log2_ppb, s_fault.marks[0]);
    TEST_ESP_OK(sync_device());
    TEST_ASSERT_EQUAL(0, s_fault.double_programs);
    printf("copy_fault checkpoint retired page=%" PRIu32 " sectors=%" PRIu32 "\n", checkpoint, written);
    verify_sectors(written);
    nand_copy_fault_cleanup();
}

static void setup_full_block_60(uint32_t *out_sector, uint32_t *out_page0, uint32_t *out_total_sectors)
{
    const uint32_t page_mask = (1U << s_fault.log2_ppb) - 1U;
    bool found_block = false;
    uint32_t target_sector = 0;
    uint32_t target_page0 = 0;
    uint32_t total = 0;

    while (total < 128U) {
        const size_t before = s_fault.prog_count;
        TEST_ESP_OK(write_sector(total));
        TEST_ASSERT_TRUE(s_fault.prog_count > before);
        const uint32_t phys = s_fault.progs[before].page;
        if (!found_block && (phys & page_mask) == 0U) {
            found_block = true;
            target_sector = total;
            target_page0 = phys;
        }
        ++total;
        if (found_block && total >= target_sector + 64U) {
            break;
        }
    }
    TEST_ASSERT_TRUE(found_block);
    TEST_ESP_OK(sync_device());
    *out_sector = target_sector;
    *out_page0 = target_page0;
    *out_total_sectors = total;
}

TEST_CASE("P0 ECC refresh relocates live pages of weak data block", "[nand][storage][p0][auto][destructive]")
{
    fault_open();
    uint32_t target_sector = 0, page0 = 0, total_sectors = 0;
    setup_full_block_60(&target_sector, &page0, &total_sectors);
    const uint32_t b0 = page0 >> s_fault.log2_ppb;

    s_fault.copy_count = 0;
    s_fault.prog_count = 0;
    s_fault.ecc_inject_page = page0;
    s_fault.ecc_inject_status = NAND_ECC_5_TO_8_BITS_CORRECTED;
    s_fault.ecc_inject_armed = true;

    TEST_ESP_OK(s_device->ops->read(s_device, s_actual, s_page_size,
                                    (uint64_t)target_sector * s_page_size, s_page_size));
    nand_test_fill_random(s_expected, s_page_size, DATA_SEED + target_sector);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(s_expected, s_actual, s_page_size);
    TEST_ASSERT_FALSE(s_fault.ecc_inject_armed);
    TEST_ASSERT_EQUAL(60, s_fault.copy_count);
    for (size_t i = 0; i < s_fault.copy_count && i < MAX_COPIES; ++i) {
        TEST_ASSERT_EQUAL(ESP_OK, s_fault.copies[i].ret);
        TEST_ASSERT_NOT_EQUAL_UINT32(b0, s_fault.copies[i].dst >> s_fault.log2_ppb);
    }
    TEST_ASSERT_EQUAL(0, s_fault.double_programs);

    /* Unmapped 0xFF reads must stay read-only and never inherit stale ECC warnings. */
    const size_t copies_before_unmapped = s_fault.copy_count;
    const size_t progs_before_unmapped = s_fault.prog_count;
    TEST_ESP_OK(s_device->ops->read(s_device, s_actual, s_page_size, 500ULL * s_page_size, s_page_size));
    for (uint32_t i = 0; i < s_page_size; ++i) {
        TEST_ASSERT_EQUAL_HEX8(0xFF, s_actual[i]);
    }
    TEST_ASSERT_EQUAL(copies_before_unmapped, s_fault.copy_count);
    TEST_ASSERT_EQUAL(progs_before_unmapped, s_fault.prog_count);

    TEST_ESP_OK(sync_device());
    verify_sectors(total_sectors);
    nand_copy_fault_cleanup();
}

TEST_CASE("P0 ECC refresh relocates block on weak checkpoint metapage", "[nand][storage][p0][auto][destructive]")
{
    fault_open();
    uint32_t target_sector = 0, page0 = 0, total_sectors = 0;
    setup_full_block_60(&target_sector, &page0, &total_sectors);
    const uint32_t b0 = page0 >> s_fault.log2_ppb;
    const uint32_t cp0 = page0 | 15U;

    /* Reopen to clear L2P and checkpoint metapage PSRAM caches before reading. */
    TEST_ESP_OK(s_device->ops->release(s_device));
    s_device = NULL;
    TEST_ESP_OK(bsp_nand_flash_init_blockdev(NULL, &s_device));

    s_fault.copy_count = 0;
    s_fault.prog_count = 0;
    s_fault.ecc_inject_page = cp0;
    s_fault.ecc_inject_status = NAND_ECC_5_TO_8_BITS_CORRECTED;
    s_fault.ecc_inject_armed = true;

    TEST_ESP_OK(s_device->ops->read(s_device, s_actual, s_page_size,
                                    (uint64_t)target_sector * s_page_size, s_page_size));
    nand_test_fill_random(s_expected, s_page_size, DATA_SEED + target_sector);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(s_expected, s_actual, s_page_size);
    TEST_ASSERT_FALSE(s_fault.ecc_inject_armed);
    TEST_ASSERT_EQUAL(60, s_fault.copy_count);
    for (size_t i = 0; i < s_fault.copy_count && i < MAX_COPIES; ++i) {
        TEST_ASSERT_EQUAL(ESP_OK, s_fault.copies[i].ret);
        TEST_ASSERT_NOT_EQUAL_UINT32(b0, s_fault.copies[i].dst >> s_fault.log2_ppb);
    }
    TEST_ASSERT_EQUAL(0, s_fault.double_programs);

    TEST_ESP_OK(sync_device());
    verify_sectors(total_sectors);
    nand_copy_fault_cleanup();
}

TEST_CASE("P0 ECC refresh skips read-only device and survives refresh failure", "[nand][storage][p0][auto][destructive]")
{
    fault_open();
    uint32_t target_sector = 0, page0 = 0, total_sectors = 0;
    setup_full_block_60(&target_sector, &page0, &total_sectors);

    s_fault.copy_count = 0;
    s_fault.prog_count = 0;
    s_device->device_flags.read_only = 1;
    s_fault.ecc_inject_page = page0;
    s_fault.ecc_inject_status = NAND_ECC_5_TO_8_BITS_CORRECTED;
    s_fault.ecc_inject_armed = true;

    TEST_ESP_OK(s_device->ops->read(s_device, s_actual, s_page_size,
                                    (uint64_t)target_sector * s_page_size, s_page_size));
    nand_test_fill_random(s_expected, s_page_size, DATA_SEED + target_sector);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(s_expected, s_actual, s_page_size);
    TEST_ASSERT_FALSE(s_fault.ecc_inject_armed);
    TEST_ASSERT_EQUAL(0, s_fault.copy_count);
    TEST_ASSERT_EQUAL(0, s_fault.prog_count);

    s_device->device_flags.read_only = 0;
    s_fault.copy_count = 0;
    s_fault.prog_count = 0;
    s_fault.ecc_inject_page = page0;
    s_fault.ecc_inject_status = NAND_ECC_5_TO_8_BITS_CORRECTED;
    s_fault.ecc_inject_armed = true;
    s_fault.fail_copy_read = true;

    TEST_ESP_OK(s_device->ops->read(s_device, s_actual, s_page_size,
                                    (uint64_t)target_sector * s_page_size, s_page_size));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(s_expected, s_actual, s_page_size);
    TEST_ASSERT_FALSE(s_fault.ecc_inject_armed);
    TEST_ASSERT_FALSE(s_fault.fail_copy_read);
    TEST_ASSERT_EQUAL(1, s_fault.copy_count);
    TEST_ASSERT_EQUAL(ESP_ERR_TIMEOUT, s_fault.copies[0].ret);
    TEST_ASSERT_EQUAL(0, s_fault.mark_count);

    TEST_ESP_OK(sync_device());
    verify_sectors(total_sectors);
    nand_copy_fault_cleanup();
}

TEST_CASE("P0 resume I/O timeout aborts mount without requesting format", "[nand][storage][p0][auto]")
{
    (void)mosaico_nand_storage_unmount();
    memset(&s_fault, 0, sizeof(s_fault));
    s_fault.active = true;
    s_fault.fail_is_bad = true;

    TEST_ASSERT_EQUAL(ESP_ERR_TIMEOUT, mosaico_nand_storage_mount(NULL));
    TEST_ASSERT_EQUAL(MOSAICO_NAND_STORAGE_HARDWARE_OR_UNKNOWN, mosaico_nand_storage_recoverability());
    TEST_ASSERT_EQUAL_UINT32(1U, s_fault.is_bad_count);

    s_fault.fail_is_bad = false;
    s_fault.active = false;
    TEST_ESP_OK(bsp_nand_flash_init_blockdev(NULL, &s_device));
    TEST_ASSERT_NOT_NULL(s_device);
    nand_copy_fault_cleanup();
}

TEST_CASE("P0 init waits for busy NAND and recovers via soft reset or page read", "[nand][storage][p0][auto]")
{
    (void)mosaico_nand_storage_unmount();

    /* Recoverable stuck OIP: soft reset clears busy and init succeeds. */
    memset(&s_fault, 0, sizeof(s_fault));
    s_fault.active = true;
    s_fault.force_status_busy = true;
    s_fault.clear_busy_on_reset = true;

    TEST_ESP_OK(bsp_nand_flash_init_blockdev(NULL, &s_device));
    TEST_ASSERT_NOT_NULL(s_device);
    TEST_ASSERT_EQUAL_UINT32(1U, s_fault.reset_count);
    TEST_ESP_OK(s_device->ops->release(s_device));
    s_device = NULL;

    /* Latching stuck OIP across soft reset: read-only 0x13 on page 0 clears busy, followed by post-recovery reset. */
    memset(&s_fault, 0, sizeof(s_fault));
    s_fault.active = true;
    s_fault.force_status_busy = true;
    s_fault.clear_busy_on_read_page = true;
    s_fault.recovery_read_page = UINT32_MAX;

    TEST_ESP_OK(bsp_nand_flash_init_blockdev(NULL, &s_device));
    TEST_ASSERT_NOT_NULL(s_device);
    TEST_ASSERT_EQUAL_UINT32(2U, s_fault.reset_count);
    TEST_ASSERT_EQUAL_UINT32(1U, s_fault.recovery_read_count);
    TEST_ASSERT_EQUAL_UINT32(0U, s_fault.recovery_read_page);
    TEST_ESP_OK(s_device->ops->release(s_device));
    s_device = NULL;

    /* Unrecoverable stuck OIP: init fails with ESP_ERR_TIMEOUT without leaking resources. */
    memset(&s_fault, 0, sizeof(s_fault));
    s_fault.active = true;
    s_fault.force_status_busy = true;

    TEST_ASSERT_EQUAL(ESP_ERR_TIMEOUT, bsp_nand_flash_init_blockdev(NULL, &s_device));
    TEST_ASSERT_NULL(s_device);
    TEST_ASSERT_EQUAL_UINT32(1U, s_fault.reset_count);
    TEST_ASSERT_EQUAL_UINT32(1U, s_fault.read_page_count);
    nand_device_info_t info = {0};
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_STATE, bsp_nand_flash_get_info(&info));

    s_fault.force_status_busy = false;
    s_fault.active = false;
    TEST_ESP_OK(bsp_nand_flash_init_blockdev(NULL, &s_device));
    TEST_ASSERT_NOT_NULL(s_device);
    TEST_ESP_OK(bsp_nand_flash_get_info(&info));
    nand_copy_fault_cleanup();
}

/* ---- Virtual PSRAM NAND for deterministic Dhara metadata/resume regression tests ---- */

#define RAM_NAND_LOG2_PAGE  11U
#define RAM_NAND_PAGE_SIZE  (1U << RAM_NAND_LOG2_PAGE)
#define RAM_NAND_LOG2_PPB   6U
#define RAM_NAND_PPB        (1U << RAM_NAND_LOG2_PPB)
#define RAM_NAND_BLOCKS     16U
#define RAM_NAND_PAGES      (RAM_NAND_BLOCKS * RAM_NAND_PPB)
#define RAM_NAND_META_SLOTS 8U

int __real_dhara_nand_prog(const struct dhara_nand *n, dhara_page_t p, const uint8_t *data, dhara_error_t *err);
int __real_dhara_nand_copy(const struct dhara_nand *n, dhara_page_t src, dhara_page_t dst, dhara_error_t *err);
int __real_dhara_nand_erase(const struct dhara_nand *n, dhara_block_t b, dhara_error_t *err);
int __real_dhara_nand_is_bad(const struct dhara_nand *n, dhara_block_t b);
int __real_dhara_nand_is_free(const struct dhara_nand *n, dhara_page_t p);
void __real_dhara_nand_mark_bad(const struct dhara_nand *n, dhara_block_t b);

typedef struct {
    struct dhara_nand nand;
    uint8_t *pages;
    uint8_t *page_used;
    uint8_t *jbuf;
    uint8_t *data;
    uint8_t *ref;
    dhara_page_t *meta_tags;
    uint8_t *meta_pages;
    uint16_t *l2p;
    uint8_t bad[RAM_NAND_BLOCKS];
    bool corrupt_next_cp_read;
    dhara_page_t corrupt_cp_page;
    bool oob_read_seen;
    uint32_t double_programs;
} ram_nand_t;

static ram_nand_t s_ram;

static void ram_nand_cleanup(void)
{
    nand_test_set_dhara_read_hook(NULL, NULL);
    free(s_ram.l2p);
    s_ram.l2p = NULL;
    free(s_ram.meta_pages);
    s_ram.meta_pages = NULL;
    free(s_ram.meta_tags);
    s_ram.meta_tags = NULL;
    free(s_ram.ref);
    s_ram.ref = NULL;
    free(s_ram.data);
    s_ram.data = NULL;
    free(s_ram.jbuf);
    s_ram.jbuf = NULL;
    free(s_ram.page_used);
    s_ram.page_used = NULL;
    free(s_ram.pages);
    s_ram.pages = NULL;
    memset(&s_ram, 0, sizeof(s_ram));
}

static int ram_nand_read(const struct dhara_nand *n, dhara_page_t p, size_t offset, size_t length,
                         uint8_t *data, dhara_error_t *err)
{
    (void)n;
    if (p >= RAM_NAND_PAGES || offset > RAM_NAND_PAGE_SIZE || length > RAM_NAND_PAGE_SIZE - offset) {
        s_ram.oob_read_seen = true;
        dhara_set_error(err, DHARA_E_NONE);
        return -1;
    }
    if (s_ram.corrupt_next_cp_read && p == s_ram.corrupt_cp_page) {
        s_ram.corrupt_next_cp_read = false;
        /* Poison with the exact pattern ("0123456789ABCDEF[") that produces alt=0x5b464544 ("DEF["). */
        static const char pat[] = "0123456789ABCDEF[";
        for (size_t i = 0; i < length; ++i) {
            data[i] = (uint8_t)pat[(offset + i) % (sizeof(pat) - 1U)];
        }
        return 0;
    }
    memcpy(data, s_ram.pages + ((size_t)p * RAM_NAND_PAGE_SIZE) + offset, length);
    return 0;
}

int __wrap_dhara_nand_prog(const struct dhara_nand *n, dhara_page_t p, const uint8_t *data, dhara_error_t *err)
{
    if (n != &s_ram.nand) {
        return __real_dhara_nand_prog(n, p, data, err);
    }
    if (p >= RAM_NAND_PAGES) {
        dhara_set_error(err, DHARA_E_NONE);
        return -1;
    }
    if (s_ram.page_used[p]) {
        ++s_ram.double_programs;
    }
    uint8_t *dst = s_ram.pages + ((size_t)p * RAM_NAND_PAGE_SIZE);
    for (size_t i = 0; i < RAM_NAND_PAGE_SIZE; ++i) {
        dst[i] &= data[i];
    }
    s_ram.page_used[p] = 1U;
    return 0;
}

int __wrap_dhara_nand_copy(const struct dhara_nand *n, dhara_page_t src, dhara_page_t dst, dhara_error_t *err)
{
    if (n != &s_ram.nand) {
        return __real_dhara_nand_copy(n, src, dst, err);
    }
    if (src >= RAM_NAND_PAGES || dst >= RAM_NAND_PAGES) {
        dhara_set_error(err, DHARA_E_NONE);
        return -1;
    }
    if (s_ram.page_used[dst]) {
        ++s_ram.double_programs;
    }
    const uint8_t *sbuf = s_ram.pages + ((size_t)src * RAM_NAND_PAGE_SIZE);
    uint8_t *dbuf = s_ram.pages + ((size_t)dst * RAM_NAND_PAGE_SIZE);
    for (size_t i = 0; i < RAM_NAND_PAGE_SIZE; ++i) {
        dbuf[i] &= sbuf[i];
    }
    s_ram.page_used[dst] = 1U;
    return 0;
}

int __wrap_dhara_nand_erase(const struct dhara_nand *n, dhara_block_t b, dhara_error_t *err)
{
    if (n != &s_ram.nand) {
        return __real_dhara_nand_erase(n, b, err);
    }
    if (b >= RAM_NAND_BLOCKS) {
        dhara_set_error(err, DHARA_E_NONE);
        return -1;
    }
    memset(s_ram.pages + ((size_t)b * RAM_NAND_PPB * RAM_NAND_PAGE_SIZE), 0xFF, RAM_NAND_PPB * RAM_NAND_PAGE_SIZE);
    memset(s_ram.page_used + ((size_t)b * RAM_NAND_PPB), 0, RAM_NAND_PPB);
    return 0;
}

int __wrap_dhara_nand_is_bad(const struct dhara_nand *n, dhara_block_t b)
{
    if (n != &s_ram.nand) {
        return __real_dhara_nand_is_bad(n, b);
    }
    return (b < RAM_NAND_BLOCKS) ? s_ram.bad[b] : 1;
}

int __wrap_dhara_nand_is_free(const struct dhara_nand *n, dhara_page_t p)
{
    if (n != &s_ram.nand) {
        return __real_dhara_nand_is_free(n, p);
    }
    return (p < RAM_NAND_PAGES) && !s_ram.page_used[p];
}

void __wrap_dhara_nand_mark_bad(const struct dhara_nand *n, dhara_block_t b)
{
    if (n != &s_ram.nand) {
        __real_dhara_nand_mark_bad(n, b);
        return;
    }
    if (b < RAM_NAND_BLOCKS) {
        s_ram.bad[b] = 1U;
    }
}

static void ram_nand_fill_sector(uint8_t *buf, dhara_sector_t sec)
{
    nand_test_fill_random(buf, RAM_NAND_PAGE_SIZE, 0xD1A20000U + sec);
}

static void ram_nand_attach_caches(struct dhara_map *map, dhara_page_t *meta_tags,
                                   uint8_t *meta_pages, uint16_t *l2p)
{
    dhara_journal_set_meta_cache(&map->journal, meta_tags, meta_pages, RAM_NAND_META_SLOTS);
    dhara_map_set_l2p_cache(map, l2p, RAM_NAND_PAGES, 2U);
}

static void advance_journal_to_block(struct dhara_map *m, dhara_block_t target_blk)
{
    uint8_t root_meta[DHARA_META_SIZE];
    dhara_error_t err = DHARA_E_NONE;
    const dhara_page_t target_head = (target_blk << RAM_NAND_LOG2_PPB) + (1U << m->journal.log2_ppc);
    while (m->journal.head != target_head) {
        const dhara_page_t root = dhara_journal_root(&m->journal);
        TEST_ASSERT_NOT_EQUAL_UINT32(DHARA_PAGE_NONE, root);
        TEST_ASSERT_EQUAL(0, dhara_journal_read_meta(&m->journal, root, root_meta, &err));
        TEST_ASSERT_EQUAL(0, dhara_journal_copy(&m->journal, root, root_meta, &err));
    }
    TEST_ASSERT_TRUE(dhara_journal_is_clean(&m->journal));
}

static void ram_nand_reset_media(void)
{
    memset(s_ram.pages, 0xFF, (size_t)RAM_NAND_PAGES * RAM_NAND_PAGE_SIZE);
    memset(s_ram.page_used, 0, RAM_NAND_PAGES);
    memset(s_ram.bad, 0, sizeof(s_ram.bad));
    s_ram.corrupt_next_cp_read = false;
    s_ram.oob_read_seen = false;
    s_ram.double_programs = 0;
}

static void fill_group_to_block_end(struct dhara_map *m, dhara_block_t blk, dhara_page_t stop_head)
{
    uint8_t root_meta[DHARA_META_SIZE];
    dhara_error_t err = DHARA_E_NONE;
    while (m->journal.head < stop_head && (m->journal.head >> RAM_NAND_LOG2_PPB) == blk) {
        const dhara_page_t root = dhara_journal_root(&m->journal);
        TEST_ASSERT_NOT_EQUAL_UINT32(DHARA_PAGE_NONE, root);
        TEST_ASSERT_EQUAL(0, dhara_journal_read_meta(&m->journal, root, root_meta, &err));
        TEST_ASSERT_EQUAL(0, dhara_journal_copy(&m->journal, root, root_meta, &err));
    }
    TEST_ASSERT_TRUE(dhara_journal_is_clean(&m->journal));
}

TEST_CASE("P0 dhara rejects corrupt metapages and preserves tail on full resume", "[nand][storage][p0][auto]")
{
    ram_nand_cleanup();
    s_ram.nand.log2_page_size = RAM_NAND_LOG2_PAGE;
    s_ram.nand.log2_ppb = RAM_NAND_LOG2_PPB;
    s_ram.nand.num_blocks = RAM_NAND_BLOCKS;
    s_ram.pages = heap_caps_malloc((size_t)RAM_NAND_PAGES * RAM_NAND_PAGE_SIZE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_ram.page_used = heap_caps_calloc(RAM_NAND_PAGES, 1, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    s_ram.jbuf = heap_caps_malloc(RAM_NAND_PAGE_SIZE, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    s_ram.data = heap_caps_malloc(RAM_NAND_PAGE_SIZE, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    s_ram.ref = heap_caps_malloc(RAM_NAND_PAGE_SIZE, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    s_ram.meta_tags = heap_caps_malloc(RAM_NAND_META_SLOTS * sizeof(dhara_page_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_ram.meta_pages = heap_caps_malloc(RAM_NAND_META_SLOTS * RAM_NAND_PAGE_SIZE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_ram.l2p = heap_caps_malloc(RAM_NAND_PAGES * sizeof(uint16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    TEST_ASSERT_NOT_NULL(s_ram.pages);
    TEST_ASSERT_NOT_NULL(s_ram.page_used);
    TEST_ASSERT_NOT_NULL(s_ram.jbuf);
    TEST_ASSERT_NOT_NULL(s_ram.data);
    TEST_ASSERT_NOT_NULL(s_ram.ref);
    TEST_ASSERT_NOT_NULL(s_ram.meta_tags);
    TEST_ASSERT_NOT_NULL(s_ram.meta_pages);
    TEST_ASSERT_NOT_NULL(s_ram.l2p);

    uint8_t *jbuf = s_ram.jbuf;
    uint8_t *data = s_ram.data;
    uint8_t *ref = s_ram.ref;
    dhara_page_t *meta_tags = s_ram.meta_tags;
    uint8_t *meta_pages = s_ram.meta_pages;
    uint16_t *l2p = s_ram.l2p;

    ram_nand_reset_media();
    nand_test_set_dhara_read_hook(&s_ram.nand, ram_nand_read);

    struct dhara_map map = {0};
    dhara_map_init(&map, &s_ram.nand, jbuf, 4);
    ram_nand_attach_caches(&map, meta_tags, meta_pages, l2p);

    dhara_error_t err = DHARA_E_NONE;
    const dhara_sector_t cap = dhara_map_capacity(&map);
    TEST_ASSERT_TRUE(cap > 128U);
    for (dhara_sector_t s = 0; s < 120U; ++s) {
        ram_nand_fill_sector(data, s);
        TEST_ASSERT_EQUAL(0, dhara_map_write(&map, s, data, &err));
    }
    TEST_ASSERT_EQUAL(0, dhara_map_sync(&map, &err));

    /* Case 1: transient non-"Dha" checkpoint read must return E_CORRUPT_MAP and never poison meta_cache. */
    dhara_map_init(&map, &s_ram.nand, jbuf, 4);
    ram_nand_attach_caches(&map, meta_tags, meta_pages, l2p);
    TEST_ASSERT_EQUAL(0, dhara_map_resume(&map, &err));
    const dhara_page_t root = dhara_journal_root(&map.journal);
    const dhara_page_t root_cp = root | ((1U << map.journal.log2_ppc) - 1U);
    s_ram.corrupt_cp_page = root_cp;
    s_ram.corrupt_next_cp_read = true;
    s_ram.oob_read_seen = false;

    dhara_page_t loc = DHARA_PAGE_NONE;
    TEST_ASSERT_EQUAL(-1, dhara_map_find(&map, 1U, &loc, &err));
    TEST_ASSERT_EQUAL(DHARA_E_CORRUPT_MAP, err);
    TEST_ASSERT_FALSE(s_ram.corrupt_next_cp_read);
    TEST_ASSERT_FALSE(s_ram.oob_read_seen);

    /* Uncached fallback path must also reject non-"Dha" checkpoint magic. */
    dhara_journal_set_meta_cache(&map.journal, NULL, NULL, 0);
    s_ram.corrupt_next_cp_read = true;
    TEST_ASSERT_EQUAL(-1, dhara_map_find(&map, 1U, &loc, &err));
    TEST_ASSERT_EQUAL(DHARA_E_CORRUPT_MAP, err);
    TEST_ASSERT_FALSE(s_ram.corrupt_next_cp_read);
    TEST_ASSERT_FALSE(s_ram.oob_read_seen);
    dhara_journal_set_meta_cache(&map.journal, meta_tags, meta_pages, RAM_NAND_META_SLOTS);

    /* Same check for trim path. */
    s_ram.corrupt_next_cp_read = true;
    TEST_ASSERT_EQUAL(-1, dhara_map_trim(&map, 1U, &err));
    TEST_ASSERT_EQUAL(DHARA_E_CORRUPT_MAP, err);
    TEST_ASSERT_FALSE(s_ram.oob_read_seen);

    /* Once reads return valid flash data, meta_cache is clean and lookup immediately succeeds. */
    TEST_ASSERT_EQUAL(0, dhara_map_find(&map, 1U, &loc, &err));
    TEST_ASSERT_EQUAL(0, dhara_map_read(&map, 1U, data, &err));
    ram_nand_fill_sector(ref, 1U);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(ref, data, RAM_NAND_PAGE_SIZE);

    /* Case 2: invalid-magic checkpoint page at tail is safely skipped by raw_gc and refresh_block. */
    const dhara_page_t tail_before = map.journal.tail;
    const dhara_page_t tail_cp = tail_before | ((1U << map.journal.log2_ppc) - 1U);
    const dhara_block_t tail_blk = tail_before >> RAM_NAND_LOG2_PPB;
    dhara_journal_set_meta_cache(&map.journal, meta_tags, meta_pages, RAM_NAND_META_SLOTS);
    s_ram.corrupt_cp_page = tail_cp;
    s_ram.corrupt_next_cp_read = true;
    TEST_ASSERT_EQUAL(0, dhara_map_gc(&map, &err));
    TEST_ASSERT_FALSE(s_ram.corrupt_next_cp_read);
    dhara_journal_set_meta_cache(&map.journal, meta_tags, meta_pages, RAM_NAND_META_SLOTS);
    s_ram.corrupt_cp_page = tail_cp;
    s_ram.corrupt_next_cp_read = true;
    TEST_ASSERT_EQUAL(0, dhara_map_refresh_block(&map, tail_blk, &err));
    TEST_ASSERT_FALSE(s_ram.corrupt_next_cp_read);

    /* Case 3a: last = 15 directly adjacent to tail_blk = 0 must never skip tail on resume. */
    const dhara_sector_t live_sectors = 120U;
    ram_nand_reset_media();

    memset(&map, 0, sizeof(map));
    dhara_map_init(&map, &s_ram.nand, jbuf, 4);
    ram_nand_attach_caches(&map, meta_tags, meta_pages, l2p);
    for (dhara_sector_t s = 0; s < live_sectors; ++s) {
        ram_nand_fill_sector(data, s);
        TEST_ASSERT_EQUAL(0, dhara_map_write(&map, s, data, &err));
    }
    TEST_ASSERT_EQUAL(0, dhara_map_sync(&map, &err));
    TEST_ASSERT_EQUAL_UINT32(0U, map.journal.tail);
    advance_journal_to_block(&map, 15U);

    memset(&map, 0, sizeof(map));
    dhara_map_init(&map, &s_ram.nand, jbuf, 4);
    ram_nand_attach_caches(&map, meta_tags, meta_pages, l2p);
    TEST_ASSERT_EQUAL(0, dhara_map_resume(&map, &err));
    TEST_ASSERT_EQUAL_UINT32(0U, map.journal.tail);
    TEST_ASSERT_EQUAL_UINT32(15U * RAM_NAND_PPB + 16U, map.journal.head);
    for (dhara_sector_t s = 0; s < live_sectors; ++s) {
        TEST_ASSERT_EQUAL(0, dhara_map_read(&map, s, data, &err));
        ram_nand_fill_sector(ref, s);
        TEST_ASSERT_EQUAL_UINT8_ARRAY(ref, data, RAM_NAND_PAGE_SIZE);
    }
    TEST_ASSERT_EQUAL(0, dhara_map_gc(&map, &err));

    /* Case 3b: last = 14 with bad block 15 before tail_blk = 0 must preserve tail and stay usable. */
    ram_nand_reset_media();
    s_ram.bad[15] = 1U;

    memset(&map, 0, sizeof(map));
    dhara_map_init(&map, &s_ram.nand, jbuf, 4);
    ram_nand_attach_caches(&map, meta_tags, meta_pages, l2p);
    for (dhara_sector_t s = 0; s < live_sectors; ++s) {
        ram_nand_fill_sector(data, s);
        TEST_ASSERT_EQUAL(0, dhara_map_write(&map, s, data, &err));
    }
    TEST_ASSERT_EQUAL(0, dhara_map_sync(&map, &err));
    TEST_ASSERT_EQUAL_UINT32(0U, map.journal.tail);
    advance_journal_to_block(&map, 14U);

    memset(&map, 0, sizeof(map));
    dhara_map_init(&map, &s_ram.nand, jbuf, 4);
    ram_nand_attach_caches(&map, meta_tags, meta_pages, l2p);
    TEST_ASSERT_EQUAL(0, dhara_map_resume(&map, &err));
    TEST_ASSERT_EQUAL_UINT32(0U, map.journal.tail);
    TEST_ASSERT_EQUAL_UINT32(14U * RAM_NAND_PPB + 16U, map.journal.head);
    for (dhara_sector_t s = 0; s < live_sectors; ++s) {
        TEST_ASSERT_EQUAL(0, dhara_map_read(&map, s, data, &err));
        ram_nand_fill_sector(ref, s);
        TEST_ASSERT_EQUAL_UINT8_ARRAY(ref, data, RAM_NAND_PAGE_SIZE);
    }
    TEST_ASSERT_EQUAL(0, dhara_map_gc(&map, &err));

    /* Case 3c: full block 15 with torn last group parks head at 1023; write unparks via auto_gc without double program. */
    const dhara_sector_t park_sectors = 60U;
    ram_nand_reset_media();

    memset(&map, 0, sizeof(map));
    dhara_map_init(&map, &s_ram.nand, jbuf, 4);
    ram_nand_attach_caches(&map, meta_tags, meta_pages, l2p);
    for (dhara_sector_t s = 0; s < park_sectors; ++s) {
        ram_nand_fill_sector(data, s);
        TEST_ASSERT_EQUAL(0, dhara_map_write(&map, s, data, &err));
    }
    /* Overwrite all sectors so block 0 is obsolete while tail_sync remains at 0. */
    for (dhara_sector_t s = 0; s < park_sectors; ++s) {
        ram_nand_fill_sector(data, s + 1000U);
        TEST_ASSERT_EQUAL(0, dhara_map_write(&map, s, data, &err));
    }
    TEST_ASSERT_EQUAL(0, dhara_map_sync(&map, &err));
    TEST_ASSERT_EQUAL_UINT32(0U, map.journal.tail);
    advance_journal_to_block(&map, 15U);
    fill_group_to_block_end(&map, 15U, 15U * RAM_NAND_PPB + 48U);
    /* Inject torn final checkpoint page 1023. */
    s_ram.pages[(size_t)(RAM_NAND_PAGES - 1U) * RAM_NAND_PAGE_SIZE] = 0xAAU;
    s_ram.page_used[RAM_NAND_PAGES - 1U] = 1U;
    s_ram.double_programs = 0;

    memset(&map, 0, sizeof(map));
    dhara_map_init(&map, &s_ram.nand, jbuf, 4);
    ram_nand_attach_caches(&map, meta_tags, meta_pages, l2p);
    TEST_ASSERT_EQUAL(0, dhara_map_resume(&map, &err));
    TEST_ASSERT_EQUAL_UINT32(0U, map.journal.tail);
    TEST_ASSERT_EQUAL_UINT32(RAM_NAND_PAGES - 1U, map.journal.head);
    TEST_ASSERT_TRUE((map.journal.flags & DHARA_JOURNAL_F_HEAD_PARKED) != 0);

    ram_nand_fill_sector(data, 2000U);
    TEST_ASSERT_EQUAL(0, dhara_map_write(&map, 0U, data, &err));
    TEST_ASSERT_EQUAL_UINT32(0U, s_ram.double_programs);
    TEST_ASSERT_FALSE((map.journal.flags & DHARA_JOURNAL_F_HEAD_PARKED) != 0);
    TEST_ASSERT_EQUAL(0, dhara_map_read(&map, 0U, ref, &err));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(data, ref, RAM_NAND_PAGE_SIZE);
    for (dhara_sector_t s = 1U; s < park_sectors; ++s) {
        TEST_ASSERT_EQUAL(0, dhara_map_read(&map, s, data, &err));
        ram_nand_fill_sector(ref, s + 1000U);
        TEST_ASSERT_EQUAL_UINT8_ARRAY(ref, data, RAM_NAND_PAGE_SIZE);
    }

    /* Case 3d: committed root=1022 on block 15 with tail=0 must read cleanly and clear/sync with zero double programs. */
    ram_nand_reset_media();

    memset(&map, 0, sizeof(map));
    dhara_map_init(&map, &s_ram.nand, jbuf, 4);
    ram_nand_attach_caches(&map, meta_tags, meta_pages, l2p);
    for (dhara_sector_t s = 0; s < park_sectors; ++s) {
        ram_nand_fill_sector(data, s + 3000U);
        TEST_ASSERT_EQUAL(0, dhara_map_write(&map, s, data, &err));
    }
    TEST_ASSERT_EQUAL(0, dhara_map_sync(&map, &err));
    TEST_ASSERT_EQUAL_UINT32(0U, map.journal.tail);
    advance_journal_to_block(&map, 15U);
    fill_group_to_block_end(&map, 15U, 15U * RAM_NAND_PPB + 48U);
    /* Mirror the committed group 2 checkpoint onto group 3 (root=1022, cp=1023). */
    const dhara_page_t src_root = 15U * RAM_NAND_PPB + 46U;
    const dhara_page_t src_cp = 15U * RAM_NAND_PPB + 47U;
    memcpy(s_ram.pages + (size_t)(RAM_NAND_PAGES - 2U) * RAM_NAND_PAGE_SIZE,
           s_ram.pages + (size_t)src_root * RAM_NAND_PAGE_SIZE, RAM_NAND_PAGE_SIZE);
    memcpy(s_ram.pages + (size_t)(RAM_NAND_PAGES - 1U) * RAM_NAND_PAGE_SIZE,
           s_ram.pages + (size_t)src_cp * RAM_NAND_PAGE_SIZE, RAM_NAND_PAGE_SIZE);
    memset(s_ram.page_used + 15U * RAM_NAND_PPB + 48U, 1, 16U);
    s_ram.double_programs = 0;

    memset(&map, 0, sizeof(map));
    dhara_map_init(&map, &s_ram.nand, jbuf, 4);
    ram_nand_attach_caches(&map, meta_tags, meta_pages, l2p);
    TEST_ASSERT_EQUAL(0, dhara_map_resume(&map, &err));
    TEST_ASSERT_EQUAL_UINT32(RAM_NAND_PAGES - 2U, dhara_journal_root(&map.journal));
    TEST_ASSERT_EQUAL_UINT32(RAM_NAND_PAGES - 1U, map.journal.head);
    TEST_ASSERT_TRUE((map.journal.flags & DHARA_JOURNAL_F_HEAD_PARKED) != 0);
    for (dhara_sector_t s = 0; s < park_sectors; ++s) {
        TEST_ASSERT_EQUAL(0, dhara_map_read(&map, s, data, &err));
        ram_nand_fill_sector(ref, s + 3000U);
        TEST_ASSERT_EQUAL_UINT8_ARRAY(ref, data, RAM_NAND_PAGE_SIZE);
    }
    dhara_map_clear(&map);
    TEST_ASSERT_EQUAL(0, dhara_map_sync(&map, &err));
    TEST_ASSERT_EQUAL_UINT32(0U, s_ram.double_programs);

    memset(&map, 0, sizeof(map));
    dhara_map_init(&map, &s_ram.nand, jbuf, 4);
    ram_nand_attach_caches(&map, meta_tags, meta_pages, l2p);
    TEST_ASSERT_EQUAL(0, dhara_map_resume(&map, &err));
    TEST_ASSERT_EQUAL_UINT32(0U, map.count);
    TEST_ASSERT_FALSE((map.journal.flags & DHARA_JOURNAL_F_HEAD_PARKED) != 0);

    /* Case 4: bb_current >= num_blocks must clamp journal capacity to 0 instead of underflowing. */
    map.journal.bb_current = RAM_NAND_BLOCKS;
    TEST_ASSERT_EQUAL_UINT32(0U, dhara_journal_capacity(&map.journal));
    map.journal.bb_current = RAM_NAND_BLOCKS + 5U;
    TEST_ASSERT_EQUAL_UINT32(0U, dhara_journal_capacity(&map.journal));
    map.journal.bb_current = 0;

    /* Case 5: writing the final user page in block 15 while tail has left block 0 (tail_sync frozen) must commit cleanly. */
    ram_nand_reset_media();
    memset(&map, 0, sizeof(map));
    dhara_map_init(&map, &s_ram.nand, jbuf, 4);
    ram_nand_attach_caches(&map, meta_tags, meta_pages, l2p);
    for (dhara_sector_t s = 0; s < 60U; ++s) {
        ram_nand_fill_sector(data, s);
        TEST_ASSERT_EQUAL(0, dhara_map_write(&map, s, data, &err));
    }
    TEST_ASSERT_EQUAL(0, dhara_map_sync(&map, &err));
    advance_journal_to_block(&map, 15U);
    fill_group_to_block_end(&map, 15U, 15U * RAM_NAND_PPB + 48U);
    uint8_t last_meta[DHARA_META_SIZE];
    memset(last_meta, 0xFF, sizeof(last_meta));
    for (dhara_page_t p = 0; p < 14U; ++p) {
        ram_nand_fill_sector(data, 4000U + p);
        TEST_ASSERT_EQUAL(0, dhara_journal_enqueue(&map.journal, data, last_meta, &err));
    }
    TEST_ASSERT_EQUAL_UINT32(RAM_NAND_PAGES - 2U, map.journal.head);
    TEST_ASSERT_TRUE((map.journal.flags & DHARA_JOURNAL_F_DIRTY) != 0);
    /* Move logical tail out of block 0 while tail_sync remains frozen in block 0;
     * enqueue directly so prepare_head() evaluates j->tail for the checkpoint-committing page. */
    map.journal.tail = RAM_NAND_PPB;
    map.journal.tail_sync = 0;
    ram_nand_fill_sector(data, 4014U);
    TEST_ASSERT_EQUAL(0, dhara_journal_enqueue(&map.journal, data, last_meta, &err));
    TEST_ASSERT_TRUE(dhara_journal_is_clean(&map.journal));
    TEST_ASSERT_EQUAL_UINT32(RAM_NAND_PPB, map.journal.tail_sync);

    /* Case 6: refreshing an active open block must relocate live pages to a different physical block. */
    ram_nand_reset_media();
    memset(&map, 0, sizeof(map));
    dhara_map_init(&map, &s_ram.nand, jbuf, 4);
    ram_nand_attach_caches(&map, meta_tags, meta_pages, l2p);
    for (dhara_sector_t s = 0; s < 5U; ++s) {
        ram_nand_fill_sector(data, 5000U + s);
        TEST_ASSERT_EQUAL(0, dhara_map_write(&map, 5000U + s, data, &err));
    }
    const dhara_block_t open_blk = map.journal.head >> RAM_NAND_LOG2_PPB;
    TEST_ASSERT_EQUAL(0, dhara_map_refresh_block(&map, open_blk, &err));
    for (dhara_sector_t s = 0; s < 5U; ++s) {
        dhara_page_t new_loc = DHARA_PAGE_NONE;
        TEST_ASSERT_EQUAL(0, dhara_map_find(&map, 5000U + s, &new_loc, &err));
        TEST_ASSERT_NOT_EQUAL_UINT32(open_blk, new_loc >> RAM_NAND_LOG2_PPB);
        TEST_ASSERT_EQUAL(0, dhara_map_read(&map, 5000U + s, data, &err));
        ram_nand_fill_sector(ref, 5000U + s);
        TEST_ASSERT_EQUAL_UINT8_ARRAY(ref, data, RAM_NAND_PAGE_SIZE);
    }

    /* Case 7: dhara_journal_read_meta() must reject checkpoint-slot pages without reading media. */
    s_ram.oob_read_seen = false;
    err = DHARA_E_NONE;
    TEST_ASSERT_EQUAL(-1, dhara_journal_read_meta(&map.journal, (1U << map.journal.log2_ppc) - 1U, last_meta, &err));
    TEST_ASSERT_EQUAL(DHARA_E_CORRUPT_MAP, err);
    TEST_ASSERT_FALSE(s_ram.oob_read_seen);

    /* Case 8: draining the final user page before a parked checkpoint slot must land on head. */
    map.journal.flags |= DHARA_JOURNAL_F_HEAD_PARKED;
    map.journal.head = (3U << RAM_NAND_LOG2_PPB) - 1U;
    map.journal.tail = map.journal.head - 1U;
    map.journal.tail_sync = map.journal.tail;
    map.journal.flags &= (uint8_t)~(DHARA_JOURNAL_F_DIRTY | DHARA_JOURNAL_F_RECOVERY);
    dhara_journal_dequeue(&map.journal);
    TEST_ASSERT_EQUAL_UINT32(map.journal.head, map.journal.tail);
    TEST_ASSERT_EQUAL_UINT32(map.journal.head, map.journal.tail_sync);

    /* Case 9: prepare_head() must refuse the last user page before a bad-block run reaches tail. */
    ram_nand_reset_media();
    memset(&map, 0, sizeof(map));
    dhara_map_init(&map, &s_ram.nand, jbuf, 4);
    ram_nand_attach_caches(&map, meta_tags, meta_pages, l2p);
    ram_nand_fill_sector(data, 6000U);
    TEST_ASSERT_EQUAL(0, dhara_map_write(&map, 6000U, data, &err));
    TEST_ASSERT_EQUAL(0, dhara_map_sync(&map, &err));
    s_ram.bad[1] = 1U;
    map.journal.tail = 2U << RAM_NAND_LOG2_PPB;
    map.journal.tail_sync = map.journal.tail;
    map.journal.head = RAM_NAND_PPB - 2U;
    err = DHARA_E_NONE;
    TEST_ASSERT_EQUAL(-1, dhara_journal_enqueue(&map.journal, data, last_meta, &err));
    TEST_ASSERT_EQUAL(DHARA_E_JOURNAL_FULL, err);
    TEST_ASSERT_EQUAL_UINT32(RAM_NAND_PPB - 2U, map.journal.head);

    ram_nand_cleanup();
}
