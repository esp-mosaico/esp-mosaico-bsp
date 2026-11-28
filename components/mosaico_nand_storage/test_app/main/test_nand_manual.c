/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */
#include <errno.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "esp_heap_caps.h"
#include "esp_rom_sys.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "mosaico_nand_storage.h"
#include "nand_private/nand_impl_wrap.h"
#include "nand_test_common.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "unity.h"

#define RELIABILITY_FILE "/nand/reliability.bin"
#define RELIABILITY_SIZE (256U * 1024U)

/* Production storage configuration: QIO at 80 MHz with polled short commands. */
#define STALL_CLOCK_HZ 80000000U
#define STALL_WORKER_PRIORITY 5
#define STALL_WORKER_STACK 6144
#define STALL_US 90000U
#define STALL_COUNT 20U
#define STALL_GAP_MS 200U
#define FS_STALL_COUNT 100U
#define FS_STALL_FILES 16U
#define FS_STALL_FILE_SIZE (32U * 1024U)
#define FS_STALL_CHUNK 2048U
#define FS_STALL_MAX_CONSECUTIVE_FAILURES 20U

typedef struct {
    uint32_t magic;
    uint32_t size;
    uint32_t crc;
    uint32_t seed;
} reliability_record_t;

/* Static: tearDown closes the active context after a failed assertion unwinds the test. */
static nand_test_raw_t s_raw;

static void save_record(const char *key, const reliability_record_t *record)
{
    TEST_ESP_OK(nvs_flash_init());
    nvs_handle_t nvs;
    TEST_ESP_OK(nvs_open("nand_test", NVS_READWRITE, &nvs));
    TEST_ESP_OK(nvs_set_blob(nvs, key, record, sizeof(*record)));
    TEST_ESP_OK(nvs_commit(nvs));
    nvs_close(nvs);
}

static reliability_record_t load_record(const char *key)
{
    TEST_ESP_OK(nvs_flash_init());
    nvs_handle_t nvs;
    reliability_record_t record = {0};
    size_t size = sizeof(record);
    TEST_ESP_OK(nvs_open("nand_test", NVS_READONLY, &nvs));
    TEST_ESP_OK(nvs_get_blob(nvs, key, &record, &size));
    nvs_close(nvs);
    TEST_ASSERT_EQUAL_size_t(sizeof(record), size);
    TEST_ASSERT_EQUAL_HEX32(0x4E414E44, record.magic);
    return record;
}

static reliability_record_t write_reliability_file(uint32_t seed)
{
    TEST_ESP_OK(mosaico_nand_storage_format(NULL));
    uint8_t *buffer = malloc(2048);
    TEST_ASSERT_NOT_NULL(buffer);
    FILE *file = fopen(RELIABILITY_FILE, "wb");
    TEST_ASSERT_NOT_NULL(file);
    uint32_t crc = UINT32_MAX;
    for (uint32_t offset = 0; offset < RELIABILITY_SIZE; offset += 2048) {
        nand_test_fill_random(buffer, 2048, seed + offset);
        TEST_ASSERT_EQUAL_size_t(2048, fwrite(buffer, 1, 2048, file));
        crc ^= nand_test_crc32(buffer, 2048) + offset;
    }
    TEST_ASSERT_EQUAL(0, fflush(file));
    TEST_ASSERT_EQUAL(0, fsync(fileno(file)));
    TEST_ASSERT_EQUAL(0, fclose(file));
    free(buffer);
    return (reliability_record_t){.magic = 0x4E414E44, .size = RELIABILITY_SIZE, .crc = crc, .seed = seed};
}

static void verify_reliability_file(const reliability_record_t *record)
{
    TEST_ESP_OK(mosaico_nand_storage_mount(NULL));
    uint8_t *buffer = malloc(2048);
    TEST_ASSERT_NOT_NULL(buffer);
    FILE *file = fopen(RELIABILITY_FILE, "rb");
    TEST_ASSERT_NOT_NULL(file);
    uint32_t crc = UINT32_MAX;
    for (uint32_t offset = 0; offset < record->size; offset += 2048) {
        TEST_ASSERT_EQUAL_size_t(2048, fread(buffer, 1, 2048, file));
        crc ^= nand_test_crc32(buffer, 2048) + offset;
    }
    TEST_ASSERT_EQUAL(0, fclose(file));
    free(buffer);
    TEST_ASSERT_EQUAL_HEX32(record->crc, crc);
}

TEST_CASE("P0 power-loss recovery prepare", "[nand][reliability][p0][manual][destructive][power]")
{
    reliability_record_t record = write_reliability_file(0x504F5745);
    save_record("power", &record);
    printf("POWER_CUT_READY: remove power now, then boot and run the verify test.\n");
    while (true) vTaskDelay(pdMS_TO_TICKS(1000));
}

TEST_CASE("P0 power-loss recovery verify", "[nand][reliability][p0][manual][power]")
{
    reliability_record_t record = load_record("power");
    verify_reliability_file(&record);
}

TEST_CASE("P1 data retention prepare", "[nand][reliability][p1][manual][destructive][retention]")
{
    reliability_record_t record = write_reliability_file(0x52455441);
    save_record("retention", &record);
    printf("RETENTION_READY: power off for the required retention interval, then run the verify test.\n");
}

TEST_CASE("P1 data retention verify", "[nand][reliability][p1][manual][retention]")
{
    reliability_record_t record = load_record("retention");
    verify_reliability_file(&record);
}

TEST_CASE("P1 long random read write", "[nand][reliability][p1][manual][destructive][stress]")
{
    TEST_ESP_OK(mosaico_nand_storage_format(NULL));
    const uint32_t slots = 128;
    const uint32_t operations = 10000;
    uint32_t *seeds = calloc(slots, sizeof(*seeds));
    uint8_t *expected = malloc(2048);
    uint8_t *actual = malloc(2048);
    TEST_ASSERT_NOT_NULL(seeds);
    TEST_ASSERT_NOT_NULL(expected);
    TEST_ASSERT_NOT_NULL(actual);
    FILE *file = fopen("/nand/random.bin", "w+b");
    TEST_ASSERT_NOT_NULL(file);
    memset(expected, 0xFF, 2048);
    for (uint32_t slot = 0; slot < slots; ++slot) TEST_ASSERT_EQUAL_size_t(2048, fwrite(expected, 1, 2048, file));
    uint32_t state = 0x31415926;
    int64_t max_us = 0;
    for (uint32_t operation = 1; operation <= operations; ++operation) {
        state = state * 1664525U + 1013904223U;
        uint32_t slot = state % slots;
        seeds[slot] = state;
        nand_test_fill_random(expected, 2048, state);
        TEST_ASSERT_EQUAL(0, fseek(file, (long)(slot * 2048U), SEEK_SET));
        int64_t start = esp_timer_get_time();
        TEST_ASSERT_EQUAL_size_t(2048, fwrite(expected, 1, 2048, file));
        TEST_ASSERT_EQUAL(0, fflush(file));
        TEST_ASSERT_EQUAL(0, fseek(file, (long)(slot * 2048U), SEEK_SET));
        TEST_ASSERT_EQUAL_size_t(2048, fread(actual, 1, 2048, file));
        int64_t elapsed = esp_timer_get_time() - start;
        if (elapsed > max_us) max_us = elapsed;
        TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, actual, 2048);
        if (!(operation % 1000)) printf("stress_progress=%" PRIu32 "/%" PRIu32 " max_us=%" PRId64 "\n", operation, operations, max_us);
    }
    TEST_ASSERT_EQUAL(0, fclose(file));
    free(seeds);
    free(expected);
    free(actual);
}

static uint32_t count_bad_blocks(nand_test_raw_t *raw)
{
    uint32_t count = 0;
    for (uint32_t block = 0; block < raw->block_count; ++block) {
        bool bad = false;
        TEST_ESP_OK(nand_wrap_is_bad(raw->flash, block, &bad));
        if (bad) ++count;
    }
    return count;
}

TEST_CASE("P1 erase endurance and bad-block growth", "[nand][reliability][p1][manual][destructive][endurance]")
{
    TEST_ESP_OK(nand_test_raw_open(&s_raw, 40000000, SPI_NAND_IO_MODE_SIO, true));
    uint32_t block = 0;
    TEST_ESP_OK(nand_test_find_good_block(&s_raw, s_raw.block_count, &block));
    uint32_t bad_before = count_bad_blocks(&s_raw);
    uint8_t *expected = heap_caps_malloc(s_raw.page_size, MALLOC_CAP_8BIT);
    uint8_t *actual = heap_caps_malloc(s_raw.page_size, MALLOC_CAP_8BIT);
    TEST_ASSERT_NOT_NULL(expected);
    TEST_ASSERT_NOT_NULL(actual);
    for (uint32_t cycle = 1; cycle <= 1000; ++cycle) {
        nand_test_fill_random(expected, s_raw.page_size, cycle);
        TEST_ESP_OK(nand_wrap_erase_block(s_raw.flash, block));
        TEST_ESP_OK(nand_wrap_prog(s_raw.flash, block * s_raw.pages_per_block, expected));
        TEST_ESP_OK(nand_wrap_read(s_raw.flash, block * s_raw.pages_per_block, 0, s_raw.page_size, actual));
        TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, actual, s_raw.page_size);
        if (!(cycle % 100)) printf("endurance_cycle=%" PRIu32 "/1000\n", cycle);
    }
    uint32_t bad_after = count_bad_blocks(&s_raw);
    printf("bad_blocks_before=%" PRIu32 " bad_blocks_after=%" PRIu32 "\n", bad_before, bad_after);
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(bad_before, bad_after);
    free(expected);
    free(actual);
    nand_test_raw_close(&s_raw);
}

typedef struct {
    SemaphoreHandle_t done;
    volatile bool stop;
} stall_worker_t;

static void stall_worker_exit(stall_worker_t *worker)
{
    xSemaphoreGive(worker->done);
    vTaskDelete(NULL);
}

/* Run the worker on this task's core while this higher-priority task busy-waits there,
 * emulating field stalls of 86-106 ms (Wi-Fi start, flash writes). Returns whether the
 * worker ran; aborts if it hangs, since tearDown would free what it still uses. */
static bool run_with_stalls(TaskFunction_t entry, stall_worker_t *worker, uint32_t stalls)
{
    const BaseType_t core = xTaskGetCoreID(NULL);
    TEST_ASSERT_NOT_EQUAL_MESSAGE(tskNO_AFFINITY, core, "stalls need the test task pinned to a core");
    worker->done = xSemaphoreCreateBinary();
    if (!worker->done) return false;
    UBaseType_t priority = uxTaskPriorityGet(NULL);
    vTaskPrioritySet(NULL, STALL_WORKER_PRIORITY + 1);
    BaseType_t created = xTaskCreatePinnedToCore(entry, "nand_stall", STALL_WORKER_STACK, worker, STALL_WORKER_PRIORITY, NULL, core);
    for (uint32_t i = 0; created == pdPASS && i < stalls; ++i) {
        /* Vary the gap so stalls do not phase-lock with the worker loop. */
        vTaskDelay(pdMS_TO_TICKS(STALL_GAP_MS + (i * 37U) % 100U));
        esp_rom_delay_us(STALL_US);
    }
    worker->stop = true;
    if (created == pdPASS && xSemaphoreTake(worker->done, pdMS_TO_TICKS(30000)) != pdTRUE) {
        printf("nand_stall worker hung: a NAND call did not return within 30 s\n");
        abort();
    }
    vTaskPrioritySet(NULL, priority);
    vTaskDelay(pdMS_TO_TICKS(20));
    vSemaphoreDelete(worker->done);
    worker->done = NULL;
    return created == pdPASS;
}

typedef struct {
    stall_worker_t worker;
    nand_test_raw_t *raw;
    uint32_t page;
    const uint8_t *expected;
    uint8_t *actual;
    uint32_t reads;
    uint32_t timeouts;
    uint32_t failures;
    uint32_t mismatches;
    int64_t max_us;
} stall_monitor_t;

static void stall_monitor_task(void *arg)
{
    stall_monitor_t *monitor = arg;
    while (!monitor->worker.stop) {
        int64_t start = esp_timer_get_time();
        esp_err_t err = nand_wrap_read(monitor->raw->flash, monitor->page, 0, monitor->raw->page_size, monitor->actual);
        int64_t elapsed = esp_timer_get_time() - start;
        ++monitor->reads;
        if (elapsed > monitor->max_us) monitor->max_us = elapsed;
        if (err == ESP_ERR_TIMEOUT) ++monitor->timeouts;
        else if (err != ESP_OK) ++monitor->failures;
        else if (memcmp(monitor->expected, monitor->actual, monitor->raw->page_size)) ++monitor->mismatches;
    }
    stall_worker_exit(&monitor->worker);
}

TEST_CASE("P1 READY polling under task stalls", "[nand][reliability][p1][manual]")
{
    TEST_ESP_OK(nand_test_raw_open(&s_raw, STALL_CLOCK_HZ, SPI_NAND_IO_MODE_QIO, true));
    uint32_t block = 0;
    TEST_ESP_OK(nand_test_find_good_block(&s_raw, s_raw.block_count, &block));
    uint8_t *expected = heap_caps_malloc(s_raw.page_size, MALLOC_CAP_8BIT);
    uint8_t *actual = heap_caps_malloc(s_raw.page_size, MALLOC_CAP_8BIT);
    TEST_ASSERT_NOT_NULL(expected);
    TEST_ASSERT_NOT_NULL(actual);
    stall_monitor_t monitor = {
        .raw = &s_raw,
        .page = block * s_raw.pages_per_block,
        .expected = expected,
        .actual = actual,
    };
    TEST_ESP_OK(nand_wrap_read(s_raw.flash, monitor.page, 0, s_raw.page_size, expected));

    bool ran = run_with_stalls(stall_monitor_task, &monitor.worker, STALL_COUNT);
    printf("stall_us=%u stalls=%u reads=%" PRIu32 " timeouts=%" PRIu32 " failures=%" PRIu32 " mismatches=%" PRIu32 " max_us=%" PRId64 "\n",
           STALL_US, STALL_COUNT, monitor.reads, monitor.timeouts, monitor.failures, monitor.mismatches, monitor.max_us);
    nand_test_raw_close(&s_raw);
    free(expected);
    free(actual);

    TEST_ASSERT_TRUE(ran);
    TEST_ASSERT_NOT_EQUAL(0, monitor.reads);
    /* A read that spanned a stall proves the stalls preempted the worker. */
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(STALL_US, (uint32_t)monitor.max_us);
    TEST_ASSERT_EQUAL_UINT32(0, monitor.timeouts);
    TEST_ASSERT_EQUAL_UINT32(0, monitor.failures);
    TEST_ASSERT_EQUAL_UINT32(0, monitor.mismatches);
}

typedef struct {
    stall_worker_t worker;
    uint8_t *buffer;
    uint32_t writes;
    uint32_t failures;
    uint32_t committed[FS_STALL_FILES];
    /* A failed write may or may not have reached the media. */
    bool uncertain[FS_STALL_FILES];
} fs_writer_t;

static void stall_file_path(char *path, size_t size, uint32_t slot)
{
    snprintf(path, size, "/nand/stall-%02" PRIu32 ".bin", slot);
}

static bool write_seeded_file(const char *path, uint8_t *buffer, uint32_t seed)
{
    FILE *file = fopen(path, "wb");
    if (!file) return false;
    bool ok = true;
    for (uint32_t offset = 0; ok && offset < FS_STALL_FILE_SIZE; offset += FS_STALL_CHUNK) {
        nand_test_fill_random(buffer, FS_STALL_CHUNK, seed + offset);
        ok = fwrite(buffer, 1, FS_STALL_CHUNK, file) == FS_STALL_CHUNK;
    }
    return fclose(file) == 0 && ok;
}

static uint32_t seeded_file_crc(uint8_t *buffer, uint32_t seed)
{
    uint32_t crc = 0;
    for (uint32_t offset = 0; offset < FS_STALL_FILE_SIZE; offset += FS_STALL_CHUNK) {
        nand_test_fill_random(buffer, FS_STALL_CHUNK, seed + offset);
        crc = crc * 31U + nand_test_crc32(buffer, FS_STALL_CHUNK);
    }
    return crc;
}

/* ESP_ERR_NOT_FOUND: no file, ESP_ERR_INVALID_SIZE: short file, ESP_FAIL: read error. */
static esp_err_t read_file_crc(const char *path, uint8_t *buffer, uint32_t *crc)
{
    FILE *file = fopen(path, "rb");
    if (!file) return errno == ENOENT ? ESP_ERR_NOT_FOUND : ESP_FAIL;
    esp_err_t err = ESP_OK;
    *crc = 0;
    for (uint32_t offset = 0; err == ESP_OK && offset < FS_STALL_FILE_SIZE; offset += FS_STALL_CHUNK) {
        if (fread(buffer, 1, FS_STALL_CHUNK, file) != FS_STALL_CHUNK) err = ferror(file) ? ESP_FAIL : ESP_ERR_INVALID_SIZE;
        else *crc = *crc * 31U + nand_test_crc32(buffer, FS_STALL_CHUNK);
    }
    if (fclose(file) != 0 && err == ESP_OK) err = ESP_FAIL;
    return err;
}

static void fs_writer_task(void *arg)
{
    fs_writer_t *writer = arg;
    uint32_t state = 0x46535354, consecutive = 0;
    char path[32];
    while (!writer->worker.stop && consecutive < FS_STALL_MAX_CONSECUTIVE_FAILURES) {
        state = state * 1664525U + 1013904223U;
        uint32_t slot = (state >> 8) % FS_STALL_FILES;
        uint32_t seed = state | 1U;
        stall_file_path(path, sizeof(path), slot);
        ++writer->writes;
        if (write_seeded_file(path, writer->buffer, seed)) {
            writer->committed[slot] = seed;
            writer->uncertain[slot] = false;
            consecutive = 0;
        } else {
            writer->uncertain[slot] = true;
            ++writer->failures;
            ++consecutive;
        }
    }
    stall_worker_exit(&writer->worker);
}

static void erase_good_blocks(nand_test_raw_t *raw)
{
    for (uint32_t block = 0; block < raw->block_count; ++block) {
        bool bad = false;
        TEST_ESP_OK(nand_wrap_is_bad(raw->flash, block, &bad));
        if (!bad) TEST_ESP_OK(nand_wrap_erase_block(raw->flash, block));
    }
}

static uint32_t count_uncorrectable_pages(nand_test_raw_t *raw, uint8_t *buffer)
{
    uint32_t count = 0;
    for (uint32_t block = 0; block < raw->block_count; ++block) {
        bool bad = false;
        TEST_ESP_OK(nand_wrap_is_bad(raw->flash, block, &bad));
        for (uint32_t page = block * raw->pages_per_block; !bad && page < (block + 1) * raw->pages_per_block; ++page) {
            esp_err_t err = nand_wrap_read(raw->flash, page, 0, 4, buffer);
            if (err == ESP_OK) continue;
            /* Only ESP_FAIL refreshes the ECC status; any other error is a driver failure. */
            TEST_ESP_ERR(ESP_FAIL, err);
            TEST_ASSERT_EQUAL(NAND_ECC_NOT_CORRECTED, nand_test_ecc_status(raw));
            if (count++ < 16) printf("uncorrectable_page=%" PRIu32 "\n", page);
        }
    }
    return count;
}

/* A false program timeout leaves the Dhara journal head in place, so the next write
 * programs the same page again; Zbit then reports success but stores an uncorrectable page. */
TEST_CASE("P1 filesystem writes under task stalls", "[nand][reliability][p1][manual][destructive]")
{
    uint8_t *buffer = heap_caps_malloc(FS_STALL_CHUNK, MALLOC_CAP_8BIT);
    TEST_ASSERT_NOT_NULL(buffer);
    TEST_ESP_OK(nand_test_raw_open(&s_raw, STALL_CLOCK_HZ, SPI_NAND_IO_MODE_QIO, true));
    erase_good_blocks(&s_raw);
    uint32_t bad_before = count_bad_blocks(&s_raw);
    nand_test_raw_close(&s_raw);

    TEST_ESP_OK(mosaico_nand_storage_format(NULL));
    fs_writer_t writer = {.buffer = buffer};
    TEST_ASSERT_TRUE(run_with_stalls(fs_writer_task, &writer.worker, FS_STALL_COUNT));
    TEST_ESP_OK(mosaico_nand_storage_unmount());

    TEST_ESP_OK(nand_test_raw_open(&s_raw, STALL_CLOCK_HZ, SPI_NAND_IO_MODE_QIO, true));
    uint32_t bad_after = count_bad_blocks(&s_raw);
    uint32_t uncorrectable = count_uncorrectable_pages(&s_raw, buffer);
    nand_test_raw_close(&s_raw);

    uint32_t read_errors = 0, corrupt = 0;
    esp_err_t mount = mosaico_nand_storage_mount(NULL);
    for (uint32_t slot = 0; mount == ESP_OK && slot < FS_STALL_FILES; ++slot) {
        if (!writer.committed[slot] && !writer.uncertain[slot]) continue;
        char path[32];
        uint32_t crc = 0;
        stall_file_path(path, sizeof(path), slot);
        esp_err_t err = read_file_crc(path, buffer, &crc);
        if (err == ESP_FAIL) ++read_errors;
        else if (!writer.uncertain[slot] && (err != ESP_OK || crc != seeded_file_crc(buffer, writer.committed[slot]))) ++corrupt;
    }
    printf("fs_stall stalls=%u writes=%" PRIu32 " write_failures=%" PRIu32 " bad_blocks_before=%" PRIu32 " bad_blocks_after=%" PRIu32
           " uncorrectable_pages=%" PRIu32 " mount=%s read_errors=%" PRIu32 " corrupt=%" PRIu32 "\n",
           FS_STALL_COUNT, writer.writes, writer.failures, bad_before, bad_after, uncorrectable, esp_err_to_name(mount), read_errors, corrupt);
    if (mount == ESP_OK) TEST_ESP_OK(mosaico_nand_storage_unmount());
    free(buffer);

    TEST_ASSERT_NOT_EQUAL(0, writer.writes);
    TEST_ASSERT_EQUAL_UINT32(0, writer.failures);
    TEST_ASSERT_EQUAL_UINT32(bad_before, bad_after);
    TEST_ASSERT_EQUAL_UINT32(0, uncorrectable);
    TEST_ESP_OK(mount);
    TEST_ASSERT_EQUAL_UINT32(0, read_errors);
    TEST_ASSERT_EQUAL_UINT32(0, corrupt);
}
