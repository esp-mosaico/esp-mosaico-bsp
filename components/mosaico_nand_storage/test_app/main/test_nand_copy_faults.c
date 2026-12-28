/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include "bsp/nand_flash.h"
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

void nand_copy_fault_cleanup(void)
{
    memset(&s_fault, 0, sizeof(s_fault));
    if (s_device) {
        (void)s_device->ops->release(s_device);
        s_device = NULL;
    }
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
