/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */
#include <inttypes.h>
#include <stdlib.h>
#include <string.h>
#include "esp_heap_caps.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "nand.h"
#include "nand_ecc_decode.h"
#include "nand_private/nand_impl_wrap.h"
#include "nand_test_common.h"
#include "spi_nand_oper.h"
#include "unity.h"

#define TEST_CLOCK_HZ 40000000U
#define NAND_TEST_STALE_BUSY_OP_MULT 2U

static nand_test_raw_t s_raw;

static void open_raw(void)
{
    TEST_ESP_OK(nand_test_raw_open(&s_raw, TEST_CLOCK_HZ, SPI_NAND_IO_MODE_SIO, true));
}

static uint32_t test_block(void)
{
    uint32_t block = 0;
    TEST_ESP_OK(nand_test_find_good_block(&s_raw, s_raw.block_count, &block));
    return block;
}

static void adjacent_good_blocks(uint32_t *lower, uint32_t *upper)
{
    TEST_ASSERT_NOT_NULL(lower);
    TEST_ASSERT_NOT_NULL(upper);
    for (uint32_t candidate = s_raw.block_count - 1; candidate > 1; --candidate) {
        bool lower_bad = false;
        bool upper_bad = false;
        TEST_ESP_OK(nand_wrap_is_bad(s_raw.flash, candidate - 1, &lower_bad));
        TEST_ESP_OK(nand_wrap_is_bad(s_raw.flash, candidate, &upper_bad));
        if (!lower_bad && !upper_bad) {
            *lower = candidate - 1;
            *upper = candidate;
            return;
        }
    }
    TEST_FAIL_MESSAGE("No adjacent good blocks available");
}

static void *page_buffer(void)
{
    void *buffer = heap_caps_malloc(s_raw.page_size, MALLOC_CAP_8BIT);
    TEST_ASSERT_NOT_NULL(buffer);
    return buffer;
}

TEST_CASE("P0 JEDEC ID and geometry", "[nand][raw][p0][auto]")
{
    open_raw();
    TEST_ASSERT_NOT_EQUAL(0, nand_test_manufacturer_id(&s_raw));
    TEST_ASSERT_NOT_EQUAL(0, nand_test_device_id(&s_raw));
    TEST_ASSERT_TRUE(strlen(nand_test_chip_name(&s_raw)) > 0);
    TEST_ASSERT_EQUAL_UINT32(2048, s_raw.page_size);
    TEST_ASSERT_EQUAL_UINT32(64, s_raw.pages_per_block);
    printf("chip=%s manufacturer=0x%02x device=0x%04x blocks=%" PRIu32 " page=%" PRIu32 "\n",
           nand_test_chip_name(&s_raw), nand_test_manufacturer_id(&s_raw), nand_test_device_id(&s_raw), s_raw.block_count, s_raw.page_size);
}

TEST_CASE("P0 reset and busy status", "[nand][raw][p0][auto]")
{
    open_raw();
    uint32_t block = test_block();
    uint8_t status = 0;
    uint32_t elapsed_us = 0;
    TEST_ESP_OK(nand_test_load_page(&s_raw, block * s_raw.pages_per_block, &status, &elapsed_us));
    TEST_ASSERT_EQUAL_HEX8(0, status & STAT_BUSY);
    TEST_ESP_OK(nand_test_reset(&s_raw));
    TEST_ESP_OK(spi_nand_read_register(s_raw.flash, REG_STATUS, &status));
    TEST_ASSERT_EQUAL_HEX8(0, status & STAT_BUSY);
    printf("page_load_us=%" PRIu32 " final_status=0x%02x\n", elapsed_us, status);
}

TEST_CASE("P0 page program read and block erase", "[nand][raw][p0][auto][destructive]")
{
    open_raw();
    uint32_t block = test_block();
    uint32_t page = block * s_raw.pages_per_block;
    uint8_t *expected = page_buffer();
    uint8_t *actual = page_buffer();
    nand_test_fill_random(expected, s_raw.page_size, 0x12345678);
    TEST_ESP_OK(nand_wrap_erase_block(s_raw.flash, block));
    TEST_ESP_OK(nand_wrap_prog(s_raw.flash, page, expected));
    TEST_ESP_OK(nand_wrap_read(s_raw.flash, page, 0, s_raw.page_size, actual));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, actual, s_raw.page_size);
    TEST_ESP_OK(nand_wrap_erase_block(s_raw.flash, block));
    TEST_ESP_OK(nand_wrap_read(s_raw.flash, page, 0, s_raw.page_size, actual));
    for (uint32_t i = 0; i < s_raw.page_size; ++i) TEST_ASSERT_EQUAL_HEX8(0xFF, actual[i]);
    free(expected);
    free(actual);
}

TEST_CASE("P0 cross-page and cross-block access", "[nand][raw][p0][auto][destructive]")
{
    open_raw();
    uint32_t lower = 0;
    uint32_t upper = 0;
    adjacent_good_blocks(&lower, &upper);
    uint32_t pages[] = {lower * s_raw.pages_per_block + s_raw.pages_per_block - 1, upper * s_raw.pages_per_block};
    uint8_t *expected = page_buffer();
    uint8_t *actual = page_buffer();
    TEST_ESP_OK(nand_wrap_erase_block(s_raw.flash, lower));
    TEST_ESP_OK(nand_wrap_erase_block(s_raw.flash, upper));
    for (size_t i = 0; i < 2; ++i) {
        nand_test_fill_random(expected, s_raw.page_size, 0xA5000000U + (uint32_t)i);
        TEST_ESP_OK(nand_wrap_prog(s_raw.flash, pages[i], expected));
        TEST_ESP_OK(nand_wrap_read(s_raw.flash, pages[i], 0, s_raw.page_size, actual));
        TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, actual, s_raw.page_size);
    }
    free(expected);
    free(actual);
}

TEST_CASE("P0 fixed data patterns", "[nand][raw][p0][auto][destructive]")
{
    open_raw();
    const uint8_t patterns[] = {0x00, 0xFF, 0xAA, 0x55};
    uint32_t block = test_block();
    uint32_t base = block * s_raw.pages_per_block;
    uint8_t *expected = page_buffer();
    uint8_t *actual = page_buffer();
    TEST_ESP_OK(nand_wrap_erase_block(s_raw.flash, block));
    for (size_t i = 0; i < sizeof(patterns); ++i) {
        memset(expected, patterns[i], s_raw.page_size);
        TEST_ESP_OK(nand_wrap_prog(s_raw.flash, base + (uint32_t)i, expected));
        TEST_ESP_OK(nand_wrap_read(s_raw.flash, base + (uint32_t)i, 0, s_raw.page_size, actual));
        TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, actual, s_raw.page_size);
    }
    free(expected);
    free(actual);
}

TEST_CASE("P0 deterministic random data", "[nand][raw][p0][auto][destructive]")
{
    open_raw();
    uint32_t block = test_block();
    uint32_t base = block * s_raw.pages_per_block;
    uint8_t *expected = page_buffer();
    uint8_t *actual = page_buffer();
    TEST_ESP_OK(nand_wrap_erase_block(s_raw.flash, block));
    for (uint32_t page = 0; page < 16; ++page) {
        nand_test_fill_random(expected, s_raw.page_size, 0xC0010000U + page);
        TEST_ESP_OK(nand_wrap_prog(s_raw.flash, base + page, expected));
        TEST_ESP_OK(nand_wrap_read(s_raw.flash, base + page, 0, s_raw.page_size, actual));
        TEST_ASSERT_EQUAL_UINT32(nand_test_crc32(expected, s_raw.page_size), nand_test_crc32(actual, s_raw.page_size));
    }
    free(expected);
    free(actual);
}

TEST_CASE("P0 unaligned partial reads", "[nand][raw][p0][auto][destructive]")
{
    open_raw();
    uint32_t block = test_block();
    uint32_t page = block * s_raw.pages_per_block;
    const struct { uint16_t offset; uint16_t size; } ranges[] = {{1, 1}, {3, 7}, {63, 65}, {511, 513}, {2041, 7}};
    uint8_t *expected = page_buffer();
    uint8_t *actual = page_buffer();
    nand_test_fill_random(expected, s_raw.page_size, 0x13572468);
    TEST_ESP_OK(nand_wrap_erase_block(s_raw.flash, block));
    TEST_ESP_OK(nand_wrap_prog(s_raw.flash, page, expected));
    for (size_t i = 0; i < sizeof(ranges) / sizeof(ranges[0]); ++i) {
        memset(actual, 0, s_raw.page_size);
        TEST_ESP_OK(nand_wrap_read(s_raw.flash, page, ranges[i].offset, ranges[i].size, actual));
        TEST_ASSERT_EQUAL_UINT8_ARRAY(expected + ranges[i].offset, actual, ranges[i].size);
    }
    free(expected);
    free(actual);
}

TEST_CASE("P0 factory bad-block scan", "[nand][raw][p0][auto]")
{
    open_raw();
    uint32_t bad_count = 0;
    for (uint32_t block = 0; block < s_raw.block_count; ++block) {
        bool bad = false;
        TEST_ESP_OK(nand_wrap_is_bad(s_raw.flash, block, &bad));
        if (bad) {
            ++bad_count;
            printf("factory_bad_block=%" PRIu32 "\n", block);
        }
    }
    TEST_ASSERT_LESS_THAN_UINT32(s_raw.block_count, bad_count);
    printf("factory_bad_count=%" PRIu32 " of %" PRIu32 "\n", bad_count, s_raw.block_count);
}

TEST_CASE("P0 ECC status decoding", "[nand][raw][p0][auto]")
{
    open_raw();
    const nand_ecc_decoder_t *dec = s_raw.flash->ecc_decoder;
    TEST_ASSERT_NOT_NULL(dec);
    TEST_ASSERT_NOT_NULL(dec->decode);
    TEST_ASSERT_EQUAL(NAND_ECC_OK, dec->decode(0U << 4));
    TEST_ASSERT_EQUAL(NAND_ECC_NOT_CORRECTED, dec->decode(2U << 4));

    const nand_ecc_status_t s1 = dec->decode(1U << 4);
    const uint8_t b1 = nand_ecc_max_bits_corrected(s1);
    TEST_ASSERT_NOT_EQUAL(NAND_ECC_BITS_UNKNOWN, b1);
    TEST_ASSERT_GREATER_OR_EQUAL_UINT8(1, b1);

    const nand_ecc_status_t s3 = dec->decode(3U << 4);
    TEST_ASSERT_NOT_EQUAL(NAND_ECC_OK, s3);
    TEST_ASSERT_NOT_EQUAL(NAND_ECC_UNKNOWN, s3);
    TEST_ASSERT_LESS_THAN(NAND_ECC_MAX, s3);
    const uint8_t b3 = nand_ecc_max_bits_corrected(s3);
    if (b3 != NAND_ECC_BITS_UNKNOWN) {
        TEST_ASSERT_GREATER_OR_EQUAL_UINT8(b1, b3);
        TEST_ASSERT_GREATER_OR_EQUAL_UINT8(s_raw.flash->chip.ecc_data.ecc_data_refresh_threshold, b3);
    }

    if (dec->ext_reg_ops != NULL) {
        TEST_ASSERT_NOT_NULL(dec->ext_reg_ops->needs_read);
        TEST_ASSERT_NOT_NULL(dec->ext_reg_ops->read);
        TEST_ASSERT_NOT_NULL(dec->ext_reg_ops->decode);
        uint8_t prev = 0;
        for (uint8_t v = 0; v < 4; ++v) {
            const uint8_t bits = nand_ecc_max_bits_corrected(dec->ext_reg_ops->decode((uint8_t)(v << 4)));
            TEST_ASSERT_NOT_EQUAL(NAND_ECC_BITS_UNKNOWN, bits);
            TEST_ASSERT_GREATER_OR_EQUAL_UINT8(prev, bits);
            prev = bits;
        }
    }
}

TEST_CASE("P0 program and erase failure reporting", "[nand][raw][p0][auto][destructive]")
{
    open_raw();
    uint32_t block = test_block();
    uint32_t page = block * s_raw.pages_per_block;
    uint8_t protection = 0;
    uint8_t *data = page_buffer();
    memset(data, 0xA5, s_raw.page_size);
    TEST_ESP_OK(spi_nand_read_register(s_raw.flash, REG_PROTECT, &protection));
    TEST_ESP_OK(spi_nand_write_register(s_raw.flash, REG_PROTECT, 0x38));
    esp_err_t erase_result = nand_wrap_erase_block(s_raw.flash, block);
    esp_err_t program_result = nand_wrap_prog(s_raw.flash, page, data);
    TEST_ESP_OK(spi_nand_write_register(s_raw.flash, REG_PROTECT, protection));
    TEST_ASSERT_EQUAL(ESP_ERR_NOT_FINISHED, erase_result);
    TEST_ASSERT_EQUAL(ESP_ERR_NOT_FINISHED, program_result);
    free(data);
}

TEST_CASE("P1 OOB spare-area read write", "[nand][raw][p1][auto][destructive]")
{
    open_raw();
    uint32_t block = test_block();
    uint32_t page = block * s_raw.pages_per_block + 3;
    const uint8_t expected[8] = {0xF0, 0x0F, 0xAA, 0x55, 0x12, 0x34, 0x56, 0x78};
    uint8_t actual[sizeof(expected)] = {0};
    uint8_t status = 0;
    TEST_ESP_OK(nand_wrap_erase_block(s_raw.flash, block));
    TEST_ESP_OK(nand_test_program_segment(&s_raw, page, (uint16_t)(s_raw.page_size + 8), expected, sizeof(expected), &status));
    TEST_ASSERT_EQUAL_HEX8(0, status & STAT_PROGRAM_FAILED);
    TEST_ESP_OK(nand_test_load_page(&s_raw, page, &status, NULL));
    TEST_ESP_OK(nand_test_read_cache(&s_raw, (uint16_t)(s_raw.page_size + 8), actual, sizeof(actual)));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, actual, sizeof(expected));

    const uint32_t torn_page = page + 1;
    bool is_free = false;
    TEST_ESP_OK(nand_wrap_is_free(s_raw.flash, torn_page, &is_free));
    TEST_ASSERT_TRUE(is_free);

    /* Simulate a torn power-cut program with non-0xFF main bytes while OOB markers remain 0xFF. */
    const uint8_t partial[16] = {0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0xDE, 0xF0,
                                 0xAA, 0x55, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06};
    TEST_ESP_OK(nand_test_program_segment(&s_raw, torn_page, 0, partial, sizeof(partial), &status));
    TEST_ASSERT_EQUAL_HEX8(0, status & STAT_PROGRAM_FAILED);
    TEST_ESP_OK(nand_wrap_is_free(s_raw.flash, torn_page, &is_free));
    TEST_ASSERT_FALSE(is_free);

    /* Trigger uncorrectable ECC on the same page while OOB markers remain 0xFF. */
    const uint8_t corrupt[16] = {0xED, 0xCB, 0xA9, 0x87, 0x65, 0x43, 0x21, 0x0F,
                                 0x55, 0xAA, 0xFE, 0xFD, 0xFC, 0xFB, 0xFA, 0xF9};
    TEST_ESP_OK(nand_test_program_segment(&s_raw, torn_page, 0, corrupt, sizeof(corrupt), &status));
    TEST_ESP_OK(nand_wrap_is_free(s_raw.flash, torn_page, &is_free));
    TEST_ASSERT_FALSE(is_free);
}

static uint32_t count_differences(const uint8_t *actual, const uint8_t *a, const uint8_t *b, size_t size)
{
    uint32_t count = 0;
    for (size_t i = 0; i < size; ++i) count += actual[i] != (b ? (uint8_t)(a[i] & b[i]) : a[i]);
    return count;
}

/* Dhara programs the same head page again after a false program timeout, with either the
 * retried data or the next sector. Characterize what the on-die ECC reports afterwards. */
TEST_CASE("P1 illegal repeated programming is detected or characterized", "[nand][raw][p1][manual][destructive]")
{
    TEST_ESP_OK(nand_test_raw_open(&s_raw, 80000000U, SPI_NAND_IO_MODE_QIO, true));
    uint32_t block = test_block();
    uint8_t *first = page_buffer();
    uint8_t *second = page_buffer();
    uint8_t *actual = page_buffer();
    uint32_t uncorrectable = 0;
    TEST_ESP_OK(nand_wrap_erase_block(s_raw.flash, block));
    for (uint32_t i = 0; i < 8; ++i) {
        const bool same_data = i < 4;
        const uint32_t page = block * s_raw.pages_per_block + 4 + i;
        nand_test_fill_random(first, s_raw.page_size, 0x52500000U + i);
        if (same_data) memcpy(second, first, s_raw.page_size);
        else nand_test_fill_random(second, s_raw.page_size, 0x52510000U + i);
        TEST_ESP_OK(nand_wrap_prog(s_raw.flash, page, first));
        esp_err_t result = nand_wrap_prog(s_raw.flash, page, second);
        TEST_ASSERT_TRUE(result == ESP_OK || result == ESP_ERR_NOT_FINISHED);

        uint8_t status = 0;
        TEST_ESP_OK(nand_test_load_page(&s_raw, page, &status, NULL));
        TEST_ESP_OK(nand_test_read_cache(&s_raw, 0, actual, s_raw.page_size));
        const uint8_t ecc = (uint8_t)NAND_ECC_2BIT_FIELD(status);
        const bool not_corrected = s_raw.flash->ecc_decoder && s_raw.flash->ecc_decoder->decode &&
                                   (s_raw.flash->ecc_decoder->decode(status) == NAND_ECC_NOT_CORRECTED);
        uncorrectable += not_corrected;
        printf("repeat_program page=%" PRIu32 " same_data=%d second=%s status=0x%02x ecc=%u uncorrectable=%d "
               "diff_first=%" PRIu32 " diff_second=%" PRIu32 " diff_and=%" PRIu32 "\n",
               page, same_data, esp_err_to_name(result), status, ecc, not_corrected,
               count_differences(actual, first, NULL, s_raw.page_size), count_differences(actual, second, NULL, s_raw.page_size),
               count_differences(actual, first, second, s_raw.page_size));
    }
    printf("repeat_program_uncorrectable=%" PRIu32 "/8\n", uncorrectable);
    free(first);
    free(second);
    free(actual);
}

typedef enum {
    PROBE_READ,
    PROBE_PROGRAM,
    PROBE_ERASE,
    PROBE_OP_COUNT,
} probe_op_t;

/* Starts the operation, waits delay_us and returns how long STATUS still reported BUSY. */
static int64_t probe_delayed_ready(nand_test_raw_t *raw, probe_op_t op, uint32_t page, const uint8_t *data, uint32_t delay_us,
                                   bool early_poll)
{
    static const char *const names[PROBE_OP_COUNT] = {"read", "prog", "erase"};
    uint8_t status = 0;
    if (op == PROBE_READ) {
        TEST_ESP_OK(spi_nand_read_page(raw->flash, page));
    } else {
        TEST_ESP_OK(spi_nand_write_enable(raw->flash));
        if (op == PROBE_PROGRAM) {
            TEST_ESP_OK(spi_nand_program_load(raw->flash, data, 0, (uint16_t)raw->page_size));
            TEST_ESP_OK(spi_nand_program_execute(raw->flash, page));
        } else {
            TEST_ESP_OK(spi_nand_erase_block(raw->flash, page));
        }
    }
    int64_t start = esp_timer_get_time();
    if (early_poll) TEST_ESP_OK(spi_nand_read_register(raw->flash, REG_STATUS, &status));
    esp_rom_delay_us(delay_us);
    uint32_t busy_reads = 0;
    int64_t polling = esp_timer_get_time();
    do {
        TEST_ESP_OK(spi_nand_read_register(raw->flash, REG_STATUS, &status));
        if (status & STAT_BUSY) ++busy_reads;
    } while ((status & STAT_BUSY) && esp_timer_get_time() - start < (int64_t)delay_us + 200000);
    int64_t end = esp_timer_get_time();
    /* When the first STATUS poll already returns READY, no stale BUSY was observed. */
    int64_t stale_us = busy_reads ? (end - polling) : 0;
    printf("delayed_ready op=%s delay_us=%" PRIu32 " early_poll=%d busy_reads=%" PRIu32 " final=0x%02x ready_us=%" PRId64 " stale_us=%" PRId64 "\n",
           names[op], delay_us, early_poll, busy_reads, status, end - start, stale_us);
    TEST_ASSERT_EQUAL_HEX8(0, status & STAT_BUSY);
    return stale_us;
}

/* Zbit keeps reporting BUSY after a polling gap, even when the operation finished long ago:
 * without an earlier STATUS read the stale window is about one operation time. READY
 * polling must confirm a timeout for longer than this. */
TEST_CASE("P1 stale BUSY reads after delayed polling", "[nand][raw][p1][auto][destructive]")
{
    static const struct {
        uint32_t clock_hz;
        spi_nand_flash_io_mode_t mode;
        bool poll_short;
    } configs[] = {
        {80000000U, SPI_NAND_IO_MODE_QIO, true},
        {80000000U, SPI_NAND_IO_MODE_QIO, false},
        {40000000U, SPI_NAND_IO_MODE_SIO, true},
    };
    static const uint32_t delays_us[] = {0, 250, 1000, 5000, 20000, 90000};
    int64_t max_stale_us[PROBE_OP_COUNT] = {0};
    uint32_t expected_us[PROBE_OP_COUNT] = {0};
    for (size_t c = 0; c < sizeof(configs) / sizeof(configs[0]); ++c) {
        TEST_ESP_OK(nand_test_raw_open(&s_raw, configs[c].clock_hz, configs[c].mode, configs[c].poll_short));
        uint32_t block = 0;
        TEST_ESP_OK(nand_test_find_good_block(&s_raw, s_raw.block_count, &block));
        TEST_ESP_OK(nand_wrap_erase_block(s_raw.flash, block));
        expected_us[PROBE_READ] = s_raw.flash->chip.read_page_delay_us;
        expected_us[PROBE_PROGRAM] = s_raw.flash->chip.program_page_delay_us;
        expected_us[PROBE_ERASE] = s_raw.flash->chip.erase_block_delay_us;
        uint8_t *data = heap_caps_malloc(s_raw.page_size, MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
        TEST_ASSERT_NOT_NULL(data);
        uint32_t first = block * s_raw.pages_per_block, next = first;
        printf("delayed_ready clock_hz=%" PRIu32 " mode=%d poll_short=%d block=%" PRIu32 "\n",
               configs[c].clock_hz, configs[c].mode, configs[c].poll_short, block);
        for (probe_op_t op = PROBE_READ; op < PROBE_OP_COUNT; ++op) {
            for (size_t i = 0; i < sizeof(delays_us) / sizeof(delays_us[0]); ++i) {
                for (int early_poll = 0; early_poll <= 1; ++early_poll) {
                    nand_test_fill_random(data, s_raw.page_size, next);
                    int64_t stale_us = probe_delayed_ready(&s_raw, op, op == PROBE_PROGRAM ? next++ : first, data, delays_us[i], early_poll);
                    /* Every operation finishes well within 5 ms, so later BUSY reads are stale. */
                    if (delays_us[i] >= 5000 && stale_us > max_stale_us[op]) max_stale_us[op] = stale_us;
                }
            }
        }
        free(data);
        nand_test_raw_close(&s_raw);
    }
    for (probe_op_t op = PROBE_READ; op < PROBE_OP_COUNT; ++op) {
        printf("stale_busy op=%d max_us=%" PRId64 " expected_us=%" PRIu32 "\n", op, max_stale_us[op], expected_us[op]);
        TEST_ASSERT_LESS_OR_EQUAL_UINT32(expected_us[op] * NAND_TEST_STALE_BUSY_OP_MULT, (uint32_t)max_stale_us[op]);
    }
}

TEST_CASE("P1 SPI clocks modes and DMA", "[nand][raw][p1][manual][destructive]")
{
    const uint32_t clocks[] = {20000000U, 40000000U, 80000000U};
    const spi_nand_flash_io_mode_t modes[] = {SPI_NAND_IO_MODE_SIO, SPI_NAND_IO_MODE_QIO};
    for (size_t mode = 0; mode < sizeof(modes) / sizeof(modes[0]); ++mode) {
        for (size_t clock = 0; clock < sizeof(clocks) / sizeof(clocks[0]); ++clock) {
            TEST_ESP_OK(nand_test_raw_open(&s_raw, clocks[clock], modes[mode], true));
            uint32_t block = 0;
            TEST_ESP_OK(nand_test_find_good_block(&s_raw, s_raw.block_count, &block));
            uint8_t *expected = heap_caps_aligned_alloc(64, s_raw.page_size, MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
            uint8_t *actual = heap_caps_aligned_alloc(64, s_raw.page_size, MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
            TEST_ASSERT_NOT_NULL(expected);
            TEST_ASSERT_NOT_NULL(actual);
            nand_test_fill_random(expected, s_raw.page_size, clocks[clock] ^ (uint32_t)modes[mode]);
            TEST_ESP_OK(nand_wrap_erase_block(s_raw.flash, block));
            TEST_ESP_OK(nand_wrap_prog(s_raw.flash, block * s_raw.pages_per_block, expected));
            TEST_ESP_OK(nand_wrap_read(s_raw.flash, block * s_raw.pages_per_block, 0, s_raw.page_size, actual));
            TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, actual, s_raw.page_size);
            printf("mode=%d clock=%" PRIu32 " passed\n", modes[mode], clocks[clock]);
            free(expected);
            free(actual);
            nand_test_raw_close(&s_raw);
        }
    }
}

static int cmp_u32(const void *a, const void *b)
{
    uint32_t va = *(const uint32_t *)a;
    uint32_t vb = *(const uint32_t *)b;
    return (va > vb) - (va < vb);
}

TEST_CASE("P1 raw read timing and clock characterization", "[nand][raw][diag]")
{
    static const struct {
        uint32_t clock_hz;
        bool poll_short;
    } configs[] = {
        {40000000U, true},
        {80000000U, true},
        {80000000U, false},
    };
    enum { SAMPLE_PAGES = 128U, CRC_PAGES = 256U };
    uint32_t *trd_us = calloc(SAMPLE_PAGES, sizeof(uint32_t));
    uint32_t *crc40 = calloc(CRC_PAGES, sizeof(uint32_t));
    TEST_ASSERT_NOT_NULL(trd_us);
    TEST_ASSERT_NOT_NULL(crc40);

    for (size_t c = 0; c < sizeof(configs) / sizeof(configs[0]); ++c) {
        TEST_ESP_OK(nand_test_raw_open(&s_raw, configs[c].clock_hz, SPI_NAND_IO_MODE_QIO, configs[c].poll_short));
        int actual_khz = 0;
        TEST_ESP_OK(spi_device_get_actual_freq(s_raw.spi, &actual_khz));
        printf("diag_chip name=%s mid=0x%02x did=0x%04x blocks=%" PRIu32 " page=%" PRIu32 " ppb=%" PRIu32
               " read_delay_us=%" PRIu32 " prog_delay_us=%" PRIu32 " erase_delay_us=%" PRIu32
               " flags=0x%" PRIx32 " qio_dummy=%u req_hz=%" PRIu32 " actual_khz=%d poll_short=%d\n",
               nand_test_chip_name(&s_raw), nand_test_manufacturer_id(&s_raw), nand_test_device_id(&s_raw),
               s_raw.block_count, s_raw.page_size, s_raw.pages_per_block,
               s_raw.flash->chip.read_page_delay_us, s_raw.flash->chip.program_page_delay_us,
               s_raw.flash->chip.erase_block_delay_us, s_raw.flash->chip.flags,
               (unsigned)s_raw.flash->qio_dummy_cycles, configs[c].clock_hz, actual_khz, configs[c].poll_short);

        uint8_t *buf = heap_caps_aligned_alloc(64, s_raw.page_size, MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
        TEST_ASSERT_NOT_NULL(buf);

        uint64_t trd_sum = 0;
        for (uint32_t i = 0; i < SAMPLE_PAGES; ++i) {
            uint8_t st = 0;
            uint32_t dt = 0;
            TEST_ESP_OK(nand_test_load_page(&s_raw, i, &st, &dt));
            trd_us[i] = dt;
            trd_sum += dt;
        }
        qsort(trd_us, SAMPLE_PAGES, sizeof(trd_us[0]), cmp_u32);

        int64_t t0 = esp_timer_get_time();
        for (uint32_t i = 0; i < SAMPLE_PAGES; ++i) {
            esp_err_t err = nand_wrap_read(s_raw.flash, i, 0, 132, buf);
            TEST_ASSERT_TRUE(err == ESP_OK || err == ESP_FAIL);
        }
        int64_t meta_total_us = esp_timer_get_time() - t0;

        t0 = esp_timer_get_time();
        for (uint32_t i = 0; i < SAMPLE_PAGES; ++i) {
            esp_err_t err = nand_wrap_read(s_raw.flash, i, 0, s_raw.page_size, buf);
            TEST_ASSERT_TRUE(err == ESP_OK || err == ESP_FAIL);
        }
        int64_t page_total_us = esp_timer_get_time() - t0;

        TEST_ESP_OK(nand_test_load_page(&s_raw, 0, NULL, NULL));
        t0 = esp_timer_get_time();
        for (uint32_t i = 0; i < SAMPLE_PAGES; ++i) TEST_ESP_OK(nand_test_read_cache(&s_raw, 0, buf, 132));
        int64_t cache132_total_us = esp_timer_get_time() - t0;

        t0 = esp_timer_get_time();
        for (uint32_t i = 0; i < SAMPLE_PAGES; ++i) TEST_ESP_OK(nand_test_read_cache(&s_raw, 0, buf, s_raw.page_size));
        int64_t cache2k_total_us = esp_timer_get_time() - t0;
        uint32_t crc_intr = nand_test_crc32(buf, s_raw.page_size);

        printf("diag_raw clock_hz=%" PRIu32 " poll=%d trd_min=%" PRIu32 " trd_avg=%.1f trd_p95=%" PRIu32
               " trd_max=%" PRIu32 " drv_meta132_us=%.1f drv_page2k_us=%.1f drv_page2k_kib_s=%.1f"
               " cache132_us=%.1f cache2k_us=%.1f\n",
               configs[c].clock_hz, configs[c].poll_short, trd_us[0], (double)trd_sum / SAMPLE_PAGES,
               trd_us[(SAMPLE_PAGES * 95U) / 100U], trd_us[SAMPLE_PAGES - 1U],
               (double)meta_total_us / SAMPLE_PAGES, (double)page_total_us / SAMPLE_PAGES,
               (double)SAMPLE_PAGES * s_raw.page_size * 1000000.0 / page_total_us / 1024.0,
               (double)cache132_total_us / SAMPLE_PAGES, (double)cache2k_total_us / SAMPLE_PAGES);

        if (c == 1) {
            static const uint32_t wait_delays[] = {0, 100, 130, 150, 200, 250};
            enum { MATRIX_PAGES = 32U };
            for (int early_poll = 0; early_poll <= 1; ++early_poll) {
                for (size_t d = 0; d < sizeof(wait_delays) / sizeof(wait_delays[0]); ++d) {
                    uint64_t sum_us = 0, sum_polls = 0;
                    for (uint32_t i = 0; i < MATRIX_PAGES; ++i) {
                        uint8_t st = 0;
                        uint32_t polls = 0;
                        int64_t wt0 = esp_timer_get_time();
                        TEST_ESP_OK(spi_nand_read_page(s_raw.flash, i));
                        if (early_poll) TEST_ESP_OK(spi_nand_read_register(s_raw.flash, REG_STATUS, &st));
                        if (wait_delays[d] > 0) esp_rom_delay_us(wait_delays[d]);
                        do {
                            TEST_ESP_OK(spi_nand_read_register(s_raw.flash, REG_STATUS, &st));
                            ++polls;
                            if (!(st & STAT_BUSY)) break;
                            esp_rom_delay_us(5);
                        } while (esp_timer_get_time() - wt0 < 20000);
                        TEST_ASSERT_EQUAL_HEX8(0, st & STAT_BUSY);
                        sum_us += (uint64_t)(esp_timer_get_time() - wt0);
                        sum_polls += polls;
                    }
                    printf("diag_wait_matrix early=%d delay=%" PRIu32 " avg_us=%.1f avg_polls=%.2f\n",
                           early_poll, wait_delays[d], (double)sum_us / MATRIX_PAGES, (double)sum_polls / MATRIX_PAGES);
                }
            }

            TEST_ESP_OK(nand_test_load_page(&s_raw, 0, NULL, NULL));
            spi_transaction_ext_t ext = {
                .base = {
                    .flags = SPI_TRANS_VARIABLE_ADDR | SPI_TRANS_VARIABLE_CMD | SPI_TRANS_VARIABLE_DUMMY |
                             SPI_TRANS_MODE_QIO | SPI_TRANS_MULTILINE_ADDR | SPI_TRANS_DMA_BUFFER_ALIGN_MANUAL,
                    .cmd = 0xEB,
                    .addr = 0,
                    .rxlength = s_raw.page_size * 8U,
                    .rx_buffer = buf,
                },
                .address_bits = 16,
                .command_bits = 8,
                .dummy_bits = s_raw.flash->qio_dummy_cycles,
            };
            t0 = esp_timer_get_time();
            for (uint32_t i = 0; i < SAMPLE_PAGES; ++i) {
                TEST_ESP_OK(spi_device_polling_transmit(s_raw.spi, (spi_transaction_t *)&ext));
            }
            int64_t poll_2k_us = esp_timer_get_time() - t0;
            uint32_t crc_poll = nand_test_crc32(buf, s_raw.page_size);

            ext.base.rxlength = 192U * 8U;
            t0 = esp_timer_get_time();
            for (uint32_t i = 0; i < SAMPLE_PAGES; ++i) {
                TEST_ESP_OK(spi_device_polling_transmit(s_raw.spi, (spi_transaction_t *)&ext));
            }
            int64_t poll_132_us = esp_timer_get_time() - t0;
            printf("diag_spi_poll clk=80M poll_2k_us=%.1f poll_132_us=%.1f crc_match=%d\n",
                   (double)poll_2k_us / SAMPLE_PAGES, (double)poll_132_us / SAMPLE_PAGES, crc_poll == crc_intr);
            TEST_ASSERT_EQUAL_HEX32(crc_intr, crc_poll);
        }

        if (c == 0 || c == 1) {
            uint32_t ecc_errs = 0;
            for (uint32_t i = 0; i < CRC_PAGES; ++i) {
                esp_err_t err = nand_wrap_read(s_raw.flash, i, 0, s_raw.page_size, buf);
                if (err != ESP_OK) {
                    ++ecc_errs;
                    memset(buf, 0xEE, s_raw.page_size);
                }
                uint32_t crc = nand_test_crc32(buf, s_raw.page_size);
                if (c == 0) {
                    crc40[i] = crc;
                } else {
                    if (crc40[i] != crc) {
                        printf("CRC_MISMATCH page=%" PRIu32 " crc40=0x%08" PRIx32 " crc80=0x%08" PRIx32 "\n",
                               i, crc40[i], crc);
                        TEST_FAIL_MESSAGE("80 MHz QIO read CRC mismatch vs 40 MHz");
                    }
                }
            }
            printf("diag_crc clock_hz=%" PRIu32 " pages=%u ecc_or_read_errs=%" PRIu32 "\n",
                   configs[c].clock_hz, CRC_PAGES, ecc_errs);
            TEST_ASSERT_EQUAL_UINT32(0, ecc_errs);
        }

        if (c == 0) {
            uint32_t bad_count = 0;
            for (uint32_t blk = 0; blk < s_raw.block_count; ++blk) {
                bool bad = false;
                TEST_ESP_OK(nand_wrap_is_bad(s_raw.flash, blk, &bad));
                if (bad) ++bad_count;
            }
            printf("diag_bad_blocks=%" PRIu32 " of %" PRIu32 "\n", bad_count, s_raw.block_count);
        }

        free(buf);
        nand_test_raw_close(&s_raw);
    }

    free(crc40);
    free(trd_us);
}

TEST_CASE("P1 raw program erase copy timing", "[nand][raw][perf][destructive]")
{
    TEST_ESP_OK(nand_test_raw_open(&s_raw, 80000000U, SPI_NAND_IO_MODE_QIO, true));
    uint32_t blk_a = 0, blk_b = 0;
    adjacent_good_blocks(&blk_a, &blk_b);

    uint8_t *tx = heap_caps_aligned_alloc(64, s_raw.page_size, MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
    uint8_t *rx = heap_caps_aligned_alloc(64, s_raw.page_size, MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
    uint8_t *oob_marker = heap_caps_aligned_alloc(64, 64, MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
    TEST_ASSERT_NOT_NULL(tx);
    TEST_ASSERT_NOT_NULL(rx);
    TEST_ASSERT_NOT_NULL(oob_marker);

    enum { ERASE_RUNS = 4U, PROG_PAGES = 32U };
    int64_t t0 = esp_timer_get_time();
    for (uint32_t i = 0; i < ERASE_RUNS; ++i) TEST_ESP_OK(nand_wrap_erase_block(s_raw.flash, blk_a));
    int64_t drv_erase_us = (esp_timer_get_time() - t0) / ERASE_RUNS;

    uint64_t raw_tbers_sum = 0;
    for (uint32_t i = 0; i < ERASE_RUNS; ++i) {
        int64_t e0 = esp_timer_get_time();
        TEST_ESP_OK(spi_nand_write_enable(s_raw.flash));
        TEST_ESP_OK(spi_nand_erase_block(s_raw.flash, blk_a * s_raw.pages_per_block));
        uint8_t st = 0;
        TEST_ESP_OK(nand_test_wait_ready(&s_raw, 100000U, &st, NULL));
        TEST_ASSERT_EQUAL_HEX8(0, st & STAT_ERASE_FAILED);
        raw_tbers_sum += (uint64_t)(esp_timer_get_time() - e0);
    }
    int64_t raw_tbers_us = (int64_t)(raw_tbers_sum / ERASE_RUNS);

    uint32_t base_a = blk_a * s_raw.pages_per_block;
    TEST_ESP_OK(nand_wrap_erase_block(s_raw.flash, blk_a));
    t0 = esp_timer_get_time();
    for (uint32_t i = 0; i < PROG_PAGES; ++i) {
        nand_test_fill_random(tx, s_raw.page_size, 0x70000000U + i);
        TEST_ESP_OK(nand_wrap_prog(s_raw.flash, base_a + i, tx));
    }
    int64_t drv_prog_total_us = esp_timer_get_time() - t0;

    TEST_ESP_OK(nand_wrap_erase_block(s_raw.flash, blk_a));
    static const uint8_t dirty[4] = {0xAA, 0x55, 0xAA, 0x55};
    memcpy(oob_marker, dirty, 4);
    TEST_ESP_OK(spi_nand_program_load(s_raw.flash, oob_marker, (uint16_t)s_raw.page_size, 4));

    const uint8_t used_markers[4] = {0xFF, 0xFF, 0x00, 0x00};
    uint64_t raw_tprog_sum = 0;
    t0 = esp_timer_get_time();
    for (uint32_t i = 0; i < PROG_PAGES; ++i) {
        nand_test_fill_random(tx, s_raw.page_size, 0x80000000U + i);
        TEST_ESP_OK(spi_nand_write_enable(s_raw.flash));
        spi_nand_transaction_t load_main = {
            .command = 0x32,
            .address_bytes = 2,
            .address = 0,
            .mosi_len = s_raw.page_size,
            .mosi_data = tx,
            .flags = SPI_TRANS_MODE_QIO | SPI_TRANS_DMA_BUFFER_ALIGN_MANUAL,
        };
        TEST_ESP_OK(spi_nand_execute_transaction(s_raw.flash, &load_main));
        memcpy(oob_marker, used_markers, 4);
        TEST_ESP_OK(spi_nand_program_load(s_raw.flash, oob_marker, (uint16_t)s_raw.page_size, 4));
        int64_t p0 = esp_timer_get_time();
        TEST_ESP_OK(spi_nand_program_execute(s_raw.flash, base_a + i));
        uint8_t st = 0;
        TEST_ESP_OK(nand_test_wait_ready(&s_raw, 100000U, &st, NULL));
        TEST_ASSERT_EQUAL_HEX8(0, st & STAT_PROGRAM_FAILED);
        raw_tprog_sum += (uint64_t)(esp_timer_get_time() - p0);
    }
    int64_t fast_prog_total_us = esp_timer_get_time() - t0;

    for (uint32_t i = 0; i < PROG_PAGES; ++i) {
        nand_test_fill_random(tx, s_raw.page_size, 0x80000000U + i);
        TEST_ESP_OK(nand_wrap_read(s_raw.flash, base_a + i, 0, s_raw.page_size, rx));
        TEST_ASSERT_EQUAL(NAND_ECC_OK, nand_test_ecc_status(&s_raw));
        TEST_ASSERT_EQUAL_UINT8_ARRAY(tx, rx, s_raw.page_size);
    }

    uint8_t oob[16] = {0};
    TEST_ESP_OK(nand_test_load_page(&s_raw, base_a, NULL, NULL));
    TEST_ESP_OK(nand_test_read_cache(&s_raw, (uint16_t)s_raw.page_size, oob, sizeof(oob)));
    bool oob_clean = memcmp(oob, used_markers, 4) == 0 && oob[4] == 0xFF && oob[5] == 0xFF && oob[6] == 0xFF && oob[7] == 0xFF;
    printf("perf_oob0: %02x %02x %02x %02x %02x %02x %02x %02x\n",
           oob[0], oob[1], oob[2], oob[3], oob[4], oob[5], oob[6], oob[7]);
    TEST_ASSERT_TRUE(oob_clean);

    uint32_t base_b = blk_b * s_raw.pages_per_block;
    TEST_ESP_OK(nand_wrap_erase_block(s_raw.flash, blk_b));
    t0 = esp_timer_get_time();
    for (uint32_t i = 0; i < PROG_PAGES; ++i) TEST_ESP_OK(nand_wrap_copy(s_raw.flash, base_a + i, base_b + i));
    int64_t drv_copy_total_us = esp_timer_get_time() - t0;

    for (uint32_t i = 0; i < PROG_PAGES; ++i) {
        nand_test_fill_random(tx, s_raw.page_size, 0x80000000U + i);
        TEST_ESP_OK(nand_wrap_read(s_raw.flash, base_b + i, 0, s_raw.page_size, rx));
        TEST_ASSERT_EQUAL_UINT8_ARRAY(tx, rx, s_raw.page_size);
    }

    double drv_prog_us = (double)drv_prog_total_us / PROG_PAGES;
    double fast_prog_us = (double)fast_prog_total_us / PROG_PAGES;
    printf("perf_raw_wr drv_erase_us=%" PRId64 " raw_tbers_us=%" PRId64
           " drv_prog_us=%.1f drv_prog_kib_s=%.1f fast_prog_us=%.1f raw_tprog_us=%.1f"
           " fast_prog_kib_s=%.1f drv_copy_us=%.1f oob_clean=%d\n",
           drv_erase_us, raw_tbers_us, drv_prog_us,
           (double)PROG_PAGES * s_raw.page_size * 1000000.0 / drv_prog_total_us / 1024.0,
           fast_prog_us, (double)raw_tprog_sum / PROG_PAGES,
           (double)PROG_PAGES * s_raw.page_size * 1000000.0 / fast_prog_total_us / 1024.0,
           (double)drv_copy_total_us / PROG_PAGES, oob_clean);

    free(oob_marker);
    free(rx);
    free(tx);
    nand_test_raw_close(&s_raw);
}
