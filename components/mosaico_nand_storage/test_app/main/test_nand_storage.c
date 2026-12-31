/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */
#include <dirent.h>
#include <errno.h>
#include <inttypes.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#include <utime.h>
#include "bsp/nand_flash.h"
#include "bsp/power.h"
#include "esp_heap_caps.h"
#include "esp_littlefs.h"
#include "esp_nand_blockdev.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mosaico_nand_storage.h"
#include "nand_test_common.h"
#include "storage_blockdev.h"
#include "storage_prewarm.h"
#include "unity.h"

#define TEST_PATH "/nand"
#define TEST_CHUNK 2048U

static void format_storage(void)
{
    TEST_ESP_OK(mosaico_nand_storage_format(NULL));
}

static void write_all(FILE *file, const void *data, size_t size)
{
    TEST_ASSERT_EQUAL_size_t(size, fwrite(data, 1, size, file));
}

static void read_all(FILE *file, void *data, size_t size)
{
    TEST_ASSERT_EQUAL_size_t(size, fread(data, 1, size, file));
}

TEST_CASE("P0 block-device address boundaries and arguments", "[nand][storage][p0][auto]")
{
    esp_blockdev_handle_t device = NULL;
    TEST_ESP_OK(bsp_nand_flash_init_blockdev(NULL, &device));
    TEST_ASSERT_NOT_NULL(device);
    esp_blockdev_cmd_arg_nand_flash_info_t flash = {0};
    TEST_ESP_OK(device->ops->ioctl(device, ESP_BLOCKDEV_CMD_GET_NAND_FLASH_INFO, &flash));
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, bsp_nand_flash_get_info(NULL));
    uint8_t *buffer = malloc(device->geometry.read_size);
    TEST_ASSERT_NOT_NULL(buffer);
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, device->ops->read(device, NULL, device->geometry.read_size, 0, device->geometry.read_size));
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_SIZE, device->ops->read(device, buffer, device->geometry.read_size, 1, device->geometry.read_size));
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_SIZE, device->ops->read(device, buffer, device->geometry.read_size, device->geometry.disk_size, device->geometry.read_size));
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, device->ops->write(device, NULL, 0, device->geometry.write_size));
    /* Cutting VCC_3V3 latches rail-off until full release and remount. */
    TEST_ESP_OK(bsp_power_set_vcc_3v3(false));
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_STATE, device->ops->read(device, buffer, device->geometry.read_size, 0, device->geometry.read_size));
    TEST_ESP_OK(bsp_power_set_vcc_3v3(true));
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_STATE, device->ops->read(device, buffer, device->geometry.read_size, 0, device->geometry.read_size));
    TEST_ESP_OK(device->ops->release(device));
    device = NULL;
    TEST_ESP_OK(bsp_nand_flash_init_blockdev(NULL, &device));
    TEST_ASSERT_NOT_NULL(device);
    TEST_ESP_OK(device->ops->read(device, buffer, device->geometry.read_size, 0, device->geometry.read_size));
    free(buffer);
    buffer = NULL;
    TEST_ESP_OK(device->ops->release(device));
    device = NULL;

    /* Mount failure also releases the block device before the caller can query it. */
    nand_device_info_t info = {0};
    TEST_ESP_OK(bsp_nand_flash_get_info(&info));
    TEST_ASSERT_EQUAL_UINT8(flash.device_info.manufacturer_id, info.manufacturer_id);
    TEST_ASSERT_EQUAL_UINT16(flash.device_info.device_id, info.device_id);
    TEST_ASSERT_EQUAL_STRING(flash.device_info.chip_name, info.chip_name);

    mosaico_nand_storage_config_t invalid = MOSAICO_NAND_STORAGE_DEFAULT_CONFIG();
    invalid.base_path = "relative";
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, mosaico_nand_storage_mount(&invalid));
}

/* Format leaves 2% of the blocks unmapped so bad blocks up to that allowance keep the volume mountable. */
static uint64_t expected_volume_bytes(void)
{
    (void)mosaico_nand_storage_unmount();
    esp_blockdev_handle_t device = NULL;
    TEST_ESP_OK(bsp_nand_flash_init_blockdev(NULL, &device));
    esp_blockdev_cmd_arg_nand_flash_info_t info = {0};
    const esp_err_t err = device->ops->ioctl(device, ESP_BLOCKDEV_CMD_GET_NAND_FLASH_INFO, &info);
    const uint64_t capacity = device->geometry.disk_size;
    TEST_ESP_OK(device->ops->release(device));
    TEST_ESP_OK(err);
    const uint64_t reserve = (uint64_t)(info.geometry.num_blocks / 50U) * info.geometry.block_size;
    TEST_ASSERT_TRUE(reserve > 0 && reserve < capacity);
    printf("ftl_capacity=%" PRIu64 " bad_block_reserve=%" PRIu64 "\n", capacity, reserve);
    return capacity - reserve;
}

TEST_CASE("P1 filesystem format mount unmount and recovery", "[nand][storage][p1][auto][destructive]")
{
    const uint64_t volume = expected_volume_bytes();
    format_storage();
    uint8_t expected[TEST_CHUNK];
    uint8_t actual[TEST_CHUNK];
    nand_test_fill_random(expected, sizeof(expected), 0x10203040);
    FILE *file = fopen(TEST_PATH "/recover.bin", "wb");
    TEST_ASSERT_NOT_NULL(file);
    write_all(file, expected, sizeof(expected));
    TEST_ASSERT_EQUAL(0, fflush(file));
    TEST_ASSERT_EQUAL(0, fsync(fileno(file)));
    TEST_ASSERT_EQUAL(0, fclose(file));
    TEST_ESP_OK(mosaico_nand_storage_unmount());
    TEST_ESP_OK(mosaico_nand_storage_mount(NULL));
    file = fopen(TEST_PATH "/recover.bin", "rb");
    TEST_ASSERT_NOT_NULL(file);
    read_all(file, actual, sizeof(actual));
    TEST_ASSERT_EQUAL(0, fclose(file));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, actual, sizeof(expected));
    uint64_t total = 0, used = 0;
    TEST_ESP_OK(mosaico_nand_storage_info(&total, &used));
    printf("filesystem_total=%" PRIu64 " expected=%" PRIu64 " used=%" PRIu64 "\n", total, volume, used);
    TEST_ASSERT_TRUE(total == volume);
    TEST_ASSERT_TRUE(used <= total);

    /* Verify O(1) CTZ block accounting across multi-block allocation and deletion. */
    uint8_t *bulk = calloc(1, 32768U);
    TEST_ASSERT_NOT_NULL(bulk);
    nand_test_fill_random(bulk, 32768U, 0xCAFEBABEU);
    file = fopen(TEST_PATH "/multi_block.bin", "wb");
    TEST_ASSERT_NOT_NULL(file);
    write_all(file, bulk, 32768U);
    TEST_ASSERT_EQUAL(0, fclose(file));
    free(bulk);
    uint64_t used_with_file = 0;
    TEST_ESP_OK(mosaico_nand_storage_info(&total, &used_with_file));
    TEST_ASSERT_TRUE(used_with_file >= used + 32768U);
    TEST_ASSERT_EQUAL(0, unlink(TEST_PATH "/multi_block.bin"));
    uint64_t used_after_del = 0;
    TEST_ESP_OK(mosaico_nand_storage_info(&total, &used_after_del));
    TEST_ASSERT_TRUE(used_after_del == used);

    /* Cross-firmware warm handoff: pollute volatile registers and read-busy OIP between profiles. */
    TEST_ESP_OK(mosaico_nand_storage_unmount());
    TEST_ESP_OK(nand_test_pollute_registers(true, true));
    mosaico_nand_storage_config_t sio_cfg = MOSAICO_NAND_STORAGE_DEFAULT_CONFIG();
    sio_cfg.flash.clock_speed_hz = 20000000;
    sio_cfg.flash.io_mode = SPI_NAND_IO_MODE_SIO;
    sio_cfg.flash.poll_short_commands = false;
    sio_cfg.read_cache_bytes = 0;
    TEST_ESP_OK(mosaico_nand_storage_mount(&sio_cfg));
    file = fopen(TEST_PATH "/recover.bin", "rb");
    TEST_ASSERT_NOT_NULL(file);
    read_all(file, actual, sizeof(actual));
    TEST_ASSERT_EQUAL(0, fclose(file));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, actual, sizeof(expected));
    file = fopen(TEST_PATH "/sio_fw.bin", "wb");
    TEST_ASSERT_NOT_NULL(file);
    write_all(file, expected, sizeof(expected));
    TEST_ASSERT_EQUAL(0, fflush(file));
    TEST_ASSERT_EQUAL(0, fsync(fileno(file)));
    TEST_ASSERT_EQUAL(0, fclose(file));
    TEST_ESP_OK(mosaico_nand_storage_unmount());

    TEST_ESP_OK(nand_test_pollute_registers(true, true));
    mosaico_nand_storage_config_t dout_cfg = MOSAICO_NAND_STORAGE_DEFAULT_CONFIG();
    dout_cfg.flash.clock_speed_hz = 40000000;
    dout_cfg.flash.io_mode = SPI_NAND_IO_MODE_DOUT;
    dout_cfg.flash.poll_short_commands = true;
    dout_cfg.read_cache_bytes = 16U * 1024U;
    TEST_ESP_OK(mosaico_nand_storage_mount(&dout_cfg));
    file = fopen(TEST_PATH "/sio_fw.bin", "rb");
    TEST_ASSERT_NOT_NULL(file);
    read_all(file, actual, sizeof(actual));
    TEST_ASSERT_EQUAL(0, fclose(file));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, actual, sizeof(expected));
    TEST_ASSERT_EQUAL(0, unlink(TEST_PATH "/sio_fw.bin"));
}

TEST_CASE("P0 non-aligned filesystem writes", "[nand][storage][p0][auto][destructive]")
{
    format_storage();
    static const size_t chunks[] = {1, 3, 7, 63, 511, 513, 2047, 2053};
    uint8_t *expected = malloc(8192);
    uint8_t *actual = malloc(8192);
    TEST_ASSERT_NOT_NULL(expected);
    TEST_ASSERT_NOT_NULL(actual);
    nand_test_fill_random(expected, 8192, 0x55667788);
    FILE *file = fopen(TEST_PATH "/unaligned.bin", "wb");
    TEST_ASSERT_NOT_NULL(file);
    size_t written = 0;
    for (size_t i = 0; i < sizeof(chunks) / sizeof(chunks[0]); ++i) {
        write_all(file, expected + written, chunks[i]);
        written += chunks[i];
    }
    TEST_ASSERT_EQUAL(0, fclose(file));
    file = fopen(TEST_PATH "/unaligned.bin", "rb");
    TEST_ASSERT_NOT_NULL(file);
    read_all(file, actual, written);
    TEST_ASSERT_EQUAL(0, fclose(file));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, actual, written);
    free(expected);
    free(actual);
}

typedef struct {
    unsigned index;
    TaskHandle_t parent;
    esp_err_t result;
} worker_t;

static void concurrent_worker(void *arg)
{
    worker_t *worker = arg;
    char path[48];
    snprintf(path, sizeof(path), TEST_PATH "/worker-%u.bin", worker->index);
    uint8_t data[257];
    nand_test_fill_random(data, sizeof(data), 0xABC00000U + worker->index);
    FILE *file = fopen(path, "wb");
    if (!file) {
        worker->result = ESP_FAIL;
        goto done;
    }
    for (unsigned i = 0; i < 64; ++i) {
        if (fwrite(data, 1, sizeof(data), file) != sizeof(data)) {
            worker->result = ESP_FAIL;
            break;
        }
    }
    if (fclose(file) != 0) worker->result = ESP_FAIL;
done:
    xTaskNotifyGive(worker->parent);
    vTaskDelete(NULL);
}

TEST_CASE("P1 concurrent filesystem access", "[nand][storage][p1][auto][destructive]")
{
    format_storage();
    worker_t workers[2] = {{.index = 0, .parent = xTaskGetCurrentTaskHandle(), .result = ESP_OK},
                           {.index = 1, .parent = xTaskGetCurrentTaskHandle(), .result = ESP_OK}};
    TEST_ASSERT_EQUAL(pdPASS, xTaskCreate(concurrent_worker, "nand_worker_0", 4096, &workers[0], 4, NULL));
    TEST_ASSERT_EQUAL(pdPASS, xTaskCreate(concurrent_worker, "nand_worker_1", 4096, &workers[1], 4, NULL));
    TEST_ASSERT_GREATER_THAN_UINT32(0, ulTaskNotifyTake(pdFALSE, pdMS_TO_TICKS(30000)));
    TEST_ASSERT_GREATER_THAN_UINT32(0, ulTaskNotifyTake(pdFALSE, pdMS_TO_TICKS(30000)));
    TEST_ESP_OK(workers[0].result);
    TEST_ESP_OK(workers[1].result);
    for (unsigned worker = 0; worker < 2; ++worker) {
        char path[48];
        snprintf(path, sizeof(path), TEST_PATH "/worker-%u.bin", worker);
        struct stat info;
        TEST_ASSERT_EQUAL(0, stat(path, &info));
        TEST_ASSERT_EQUAL_UINT32(64 * 257, (uint32_t)info.st_size);
    }
}

TEST_CASE("P1 sequential random throughput and maximum latency", "[nand][storage][p1][auto][destructive][performance]")
{
    format_storage();
    const size_t chunks = 512;
    uint8_t *buffer = heap_caps_aligned_alloc(64, TEST_CHUNK, MALLOC_CAP_8BIT);
    TEST_ASSERT_NOT_NULL(buffer);
    nand_test_fill_random(buffer, TEST_CHUNK, 0xDEADBEEF);
    FILE *file = fopen(TEST_PATH "/perf.bin", "w+b");
    TEST_ASSERT_NOT_NULL(file);
    int64_t write_total = 0, read_total = 0, write_max = 0, read_max = 0;
    for (size_t i = 0; i < chunks; ++i) {
        int64_t start = esp_timer_get_time();
        write_all(file, buffer, TEST_CHUNK);
        int64_t elapsed = esp_timer_get_time() - start;
        write_total += elapsed;
        if (elapsed > write_max) write_max = elapsed;
    }
    TEST_ASSERT_EQUAL(0, fflush(file));
    TEST_ASSERT_EQUAL(0, fsync(fileno(file)));
    for (size_t i = 0; i < 128; ++i) {
        uint32_t index = (uint32_t)((i * 2654435761U) % chunks);
        TEST_ASSERT_EQUAL(0, fseek(file, (long)(index * TEST_CHUNK), SEEK_SET));
        int64_t start = esp_timer_get_time();
        read_all(file, buffer, TEST_CHUNK);
        int64_t elapsed = esp_timer_get_time() - start;
        read_total += elapsed;
        if (elapsed > read_max) read_max = elapsed;
    }
    TEST_ASSERT_EQUAL(0, fclose(file));
    printf("write_kib_s=%.1f write_max_us=%" PRId64 " random_read_kib_s=%.1f read_max_us=%" PRId64 "\n",
           (double)(chunks * TEST_CHUNK) * 1000000.0 / write_total / 1024.0, write_max,
           (double)(128 * TEST_CHUNK) * 1000000.0 / read_total / 1024.0, read_max);
    free(buffer);
}

TEST_CASE("P1 mount cycles memory and deadlock", "[nand][storage][p1][manual][destructive]")
{
    format_storage();
    TEST_ESP_OK(mosaico_nand_storage_unmount());
    size_t before = heap_caps_get_free_size(MALLOC_CAP_8BIT);
    for (unsigned i = 0; i < 10; ++i) {
        TEST_ESP_OK(mosaico_nand_storage_mount(NULL));
        TEST_ESP_OK(mosaico_nand_storage_unmount());
    }
    size_t after = heap_caps_get_free_size(MALLOC_CAP_8BIT);
    printf("heap_before=%zu heap_after=%zu delta=%zd\n", before, after, (ssize_t)after - (ssize_t)before);
    TEST_ASSERT_TRUE(after + 1024 >= before);
}

typedef struct {
    uint32_t dirs;
    uint32_t files;
    uint32_t large_files;
    uint64_t total_file_bytes;
    uint64_t max_size;
    char max_path[256];
} tree_stats_t;

static void scan_volume_tree(const char *root, tree_stats_t *stats)
{
    enum { QUEUE_CAP = 128 };
    memset(stats, 0, sizeof(*stats));
    char **queue = calloc(QUEUE_CAP, sizeof(char *));
    char *entry_path = malloc(512);
    TEST_ASSERT_NOT_NULL(queue);
    TEST_ASSERT_NOT_NULL(entry_path);

    size_t head = 0, tail = 0;
    queue[tail++] = strdup(root);
    TEST_ASSERT_NOT_NULL(queue[0]);

    while (head < tail) {
        char *dir_path = queue[head++];
        DIR *dir = opendir(dir_path);
        if (dir) {
            struct dirent *ent;
            while ((ent = readdir(dir)) != NULL) {
                if (!strcmp(ent->d_name, ".") || !strcmp(ent->d_name, "..")) continue;
                int n = snprintf(entry_path, 512, "%s/%s", dir_path, ent->d_name);
                if (n <= 0 || n >= 512) continue;
                struct stat st;
                if (stat(entry_path, &st) != 0) continue;
                if (S_ISDIR(st.st_mode)) {
                    ++stats->dirs;
                    if (tail < QUEUE_CAP) {
                        queue[tail] = strdup(entry_path);
                        if (queue[tail]) ++tail;
                    }
                } else if (S_ISREG(st.st_mode)) {
                    ++stats->files;
                    uint64_t sz = (uint64_t)st.st_size;
                    stats->total_file_bytes += sz;
                    if (sz >= 1024ULL * 1024ULL) ++stats->large_files;
                    if (sz > stats->max_size) {
                        stats->max_size = sz;
                        snprintf(stats->max_path, sizeof(stats->max_path), "%s", entry_path);
                    }
                }
            }
            closedir(dir);
        }
        free(dir_path);
    }
    free(entry_path);
    free(queue);
}

static void print_perf_stats(const char *tag, uint32_t clock_mhz, int64_t elapsed_us, const nand_perf_stats_t *st)
{
    double avg_meta = st->map_read_calls ? (double)st->read_meta_calls / st->map_read_calls : 0.0;
    printf("diag_perf tag=%s clk=%" PRIu32 "M elapsed_ms=%.1f map_read=%" PRIu64 " unique=%" PRIu64
           " map_read_ms=%.1f meta_calls=%" PRIu64 " meta_ms=%.1f avg_meta=%.2f same_cp=%" PRIu64
           " lru16=%" PRIu64 " nand_meta=%" PRIu64 " nand_meta_ms=%.1f nand_data=%" PRIu64
           " nand_data_ms=%.1f\n",
           tag, clock_mhz, (double)elapsed_us / 1000.0,
           st->map_read_calls, st->unique_sectors, (double)st->map_read_us / 1000.0,
           st->read_meta_calls, (double)st->read_meta_us / 1000.0, avg_meta,
           st->read_meta_same_cp_hits, st->read_meta_lru16_hits,
           st->nand_read_meta_calls, (double)st->nand_read_meta_us / 1000.0,
           st->nand_read_data_calls, (double)st->nand_read_data_us / 1000.0);
}

TEST_CASE("P1 mounted volume read-only traversal and amplification profile", "[nand][storage][diag]")
{
    static const uint32_t clocks_mhz[] = {40, 80};
    uint8_t *buf = heap_caps_aligned_alloc(64, TEST_CHUNK, MALLOC_CAP_8BIT);
    TEST_ASSERT_NOT_NULL(buf);

    for (size_t c = 0; c < sizeof(clocks_mhz) / sizeof(clocks_mhz[0]); ++c) {
        mosaico_nand_storage_config_t cfg = MOSAICO_NAND_STORAGE_DEFAULT_CONFIG();
        cfg.flash.clock_speed_hz = (int)(clocks_mhz[c] * 1000000U);
        cfg.read_cache_bytes = 128U * 1024U;

        int64_t t0 = esp_timer_get_time();
        TEST_ESP_OK(mosaico_nand_storage_mount(&cfg));
        int64_t mount_us = esp_timer_get_time() - t0;

        nand_perf_stats_t st = {0};
        nand_perf_probe_reset();
        nand_perf_probe_enable(true);
        t0 = esp_timer_get_time();
        uint64_t total = 0, used = 0;
        TEST_ESP_OK(mosaico_nand_storage_info(&total, &used));
        int64_t info_us = esp_timer_get_time() - t0;
        nand_perf_probe_enable(false);
        nand_perf_probe_get(&st);

        printf("diag_mount clk=%" PRIu32 "M mount_ms=%.1f total=%" PRIu64 " used=%" PRIu64
               " used_blocks=%" PRIu64 "\n",
               clocks_mhz[c], (double)mount_us / 1000.0, total, used, used / TEST_CHUNK);
        print_perf_stats("info", clocks_mhz[c], info_us, &st);

        if (c == 0) {
            tree_stats_t *tree = malloc(sizeof(*tree));
            TEST_ASSERT_NOT_NULL(tree);
            scan_volume_tree(TEST_PATH, tree);
            printf("diag_tree dirs=%" PRIu32 " files=%" PRIu32 " large_1m=%" PRIu32
                   " total_file_bytes=%" PRIu64 " max_size=%" PRIu64 " max_path=%s\n",
                   tree->dirs, tree->files, tree->large_files, tree->total_file_bytes,
                   tree->max_size, tree->max_path);

            if (tree->max_size >= 512ULL * 1024ULL) {
                FILE *f = fopen(tree->max_path, "rb");
                TEST_ASSERT_NOT_NULL(f);
                size_t seq_bytes = tree->max_size < 1024ULL * 1024ULL ? (size_t)(tree->max_size & ~(size_t)(TEST_CHUNK - 1U)) : 1024U * 1024U;
                size_t seq_chunks = seq_bytes / TEST_CHUNK;

                nand_perf_probe_reset();
                nand_perf_probe_enable(true);
                t0 = esp_timer_get_time();
                for (size_t i = 0; i < seq_chunks; ++i) read_all(f, buf, TEST_CHUNK);
                int64_t seq_us = esp_timer_get_time() - t0;
                nand_perf_probe_enable(false);
                nand_perf_probe_get(&st);
                printf("diag_seq_read clk=%" PRIu32 "M bytes=%zu kib_s=%.1f\n",
                       clocks_mhz[c], seq_bytes, (double)seq_bytes * 1000000.0 / seq_us / 1024.0);
                print_perf_stats("seq_read", clocks_mhz[c], seq_us, &st);
                printf("diag_seq_sectors:");
                for (uint32_t i = 0; i < st.sample_count; ++i) printf(" %" PRIu32, st.sample_sectors[i]);
                printf("\n");

                size_t file_chunks = (size_t)(tree->max_size / TEST_CHUNK);
                const size_t rand_ops = 256U;
                int64_t rand_max_us = 0;
                nand_perf_probe_reset();
                nand_perf_probe_enable(true);
                t0 = esp_timer_get_time();
                for (size_t i = 0; i < rand_ops; ++i) {
                    uint32_t idx = (uint32_t)((i * 2654435761U) % file_chunks);
                    TEST_ASSERT_EQUAL(0, fseek(f, (long)(idx * TEST_CHUNK), SEEK_SET));
                    int64_t r0 = esp_timer_get_time();
                    read_all(f, buf, TEST_CHUNK);
                    int64_t dt = esp_timer_get_time() - r0;
                    if (dt > rand_max_us) rand_max_us = dt;
                }
                int64_t rand_us = esp_timer_get_time() - t0;
                nand_perf_probe_enable(false);
                nand_perf_probe_get(&st);
                printf("diag_rand_read clk=%" PRIu32 "M ops=%zu kib_s=%.1f max_us=%" PRId64 "\n",
                       clocks_mhz[c], rand_ops, (double)(rand_ops * TEST_CHUNK) * 1000000.0 / rand_us / 1024.0, rand_max_us);
                print_perf_stats("rand_read", clocks_mhz[c], rand_us, &st);
                TEST_ASSERT_EQUAL(0, fclose(f));
            }
            free(tree);
        } else {
            tree_stats_t *tree = malloc(sizeof(*tree));
            TEST_ASSERT_NOT_NULL(tree);
            scan_volume_tree(TEST_PATH, tree);
            if (tree->max_size >= 512ULL * 1024ULL) {
                FILE *f = fopen(tree->max_path, "rb");
                TEST_ASSERT_NOT_NULL(f);
                size_t file_chunks = (size_t)(tree->max_size / TEST_CHUNK);
                const size_t rand_ops = 256U;
                int64_t rand_max_us = 0;
                nand_perf_probe_reset();
                nand_perf_probe_enable(true);
                t0 = esp_timer_get_time();
                for (size_t i = 0; i < rand_ops; ++i) {
                    uint32_t idx = (uint32_t)((i * 2654435761U) % file_chunks);
                    TEST_ASSERT_EQUAL(0, fseek(f, (long)(idx * TEST_CHUNK), SEEK_SET));
                    int64_t r0 = esp_timer_get_time();
                    read_all(f, buf, TEST_CHUNK);
                    int64_t dt = esp_timer_get_time() - r0;
                    if (dt > rand_max_us) rand_max_us = dt;
                }
                int64_t rand_us = esp_timer_get_time() - t0;
                nand_perf_probe_enable(false);
                nand_perf_probe_get(&st);
                printf("diag_rand_read clk=%" PRIu32 "M ops=%zu kib_s=%.1f max_us=%" PRId64 "\n",
                       clocks_mhz[c], rand_ops, (double)(rand_ops * TEST_CHUNK) * 1000000.0 / rand_us / 1024.0, rand_max_us);
                print_perf_stats("rand_read", clocks_mhz[c], rand_us, &st);
                TEST_ASSERT_EQUAL(0, fclose(f));
            }
            free(tree);
        }

        TEST_ESP_OK(mosaico_nand_storage_unmount());
    }

    free(buf);
}

TEST_CASE("P1 large volume traversal first-write and throughput benchmark", "[nand][storage][perf][destructive]")
{
    mosaico_nand_storage_config_t cfg = MOSAICO_NAND_STORAGE_DEFAULT_CONFIG();
    cfg.flash.clock_speed_hz = 80000000;
    printf("perf_50m_cfg clock_hz=%d read_cache_bytes=%zu\n", cfg.flash.clock_speed_hz, cfg.read_cache_bytes);

    TEST_ESP_OK(mosaico_nand_storage_format(&cfg));
    TEST_ASSERT_EQUAL(0, mkdir(TEST_PATH "/music", 0755));
    TEST_ASSERT_EQUAL(0, mkdir(TEST_PATH "/files", 0755));

    const size_t io_size = 32U * 1024U;
    uint8_t *io_buf = heap_caps_malloc(io_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    TEST_ASSERT_NOT_NULL(io_buf);
    nand_test_fill_random(io_buf, io_size, 0x504D4231U);

    int64_t fill_t0 = esp_timer_get_time();
    uint64_t filled_bytes = 0;
    for (unsigned i = 0; i < 8; ++i) {
        char path[64];
        snprintf(path, sizeof(path), TEST_PATH "/music/track_%u.bin", i);
        FILE *f = fopen(path, "wb");
        TEST_ASSERT_NOT_NULL(f);
        const size_t track_bytes = 4608U * 1024U; /* 4.5 MiB */
        for (size_t off = 0; off < track_bytes; off += io_size) {
            write_all(f, io_buf, io_size);
        }
        TEST_ASSERT_EQUAL(0, fclose(f));
        filled_bytes += track_bytes;
    }
    for (unsigned i = 0; i < 140; ++i) {
        char path[64];
        snprintf(path, sizeof(path), TEST_PATH "/files/f_%03u.bin", i);
        FILE *f = fopen(path, "wb");
        TEST_ASSERT_NOT_NULL(f);
        const size_t file_bytes = 100U * 1024U;
        size_t rem = file_bytes;
        while (rem) {
            size_t chunk = rem > io_size ? io_size : rem;
            write_all(f, io_buf, chunk);
            rem -= chunk;
        }
        TEST_ASSERT_EQUAL(0, fclose(f));
        filled_bytes += file_bytes;
    }
    int64_t fill_us = esp_timer_get_time() - fill_t0;
    printf("perf_50m_fill bytes=%" PRIu64 " elapsed_ms=%.1f fill_kib_s=%.1f\n",
           filled_bytes, (double)fill_us / 1000.0, (double)filled_bytes * 1000000.0 / fill_us / 1024.0);
    TEST_ESP_OK(mosaico_nand_storage_unmount());

    /* Cold boot A: mount then immediate first mkdir (EC-96564 first allocation latency). */
    int64_t t0 = esp_timer_get_time();
    TEST_ESP_OK(mosaico_nand_storage_mount(&cfg));
    int64_t mount1_us = esp_timer_get_time() - t0;

    nand_perf_stats_t st = {0};
    nand_perf_probe_reset();
    nand_perf_probe_enable(true);
    t0 = esp_timer_get_time();
    TEST_ASSERT_EQUAL(0, mkdir(TEST_PATH "/first_dir", 0755));
    int64_t first_mkdir_us = esp_timer_get_time() - t0;
    nand_perf_probe_enable(false);
    nand_perf_probe_get(&st);
    printf("perf_50m_mount1 ms=%.1f\n", (double)mount1_us / 1000.0);
    print_perf_stats("first_mkdir", 80, first_mkdir_us, &st);

    nand_perf_probe_reset();
    nand_perf_probe_enable(true);
    t0 = esp_timer_get_time();
    TEST_ASSERT_EQUAL(0, mkdir(TEST_PATH "/second_dir", 0755));
    int64_t second_mkdir_us = esp_timer_get_time() - t0;
    nand_perf_probe_enable(false);
    nand_perf_probe_get(&st);
    print_perf_stats("second_mkdir", 80, second_mkdir_us, &st);

    TEST_ASSERT_EQUAL(0, rmdir(TEST_PATH "/first_dir"));
    TEST_ASSERT_EQUAL(0, rmdir(TEST_PATH "/second_dir"));
    TEST_ESP_OK(mosaico_nand_storage_unmount());

    /* Cold boot B: mount then info(), sequential/random reads, sync write, delete and rewrite. */
    t0 = esp_timer_get_time();
    TEST_ESP_OK(mosaico_nand_storage_mount(&cfg));
    int64_t mount2_us = esp_timer_get_time() - t0;

    uint64_t total = 0, used = 0;
    nand_perf_probe_reset();
    nand_perf_probe_enable(true);
    t0 = esp_timer_get_time();
    TEST_ESP_OK(mosaico_nand_storage_info(&total, &used));
    int64_t info_us = esp_timer_get_time() - t0;
    nand_perf_probe_enable(false);
    nand_perf_probe_get(&st);
    printf("perf_50m_mount2 ms=%.1f total=%" PRIu64 " used=%" PRIu64 " used_blocks=%" PRIu64 "\n",
           (double)mount2_us / 1000.0, total, used, used / TEST_CHUNK);
    TEST_ASSERT_TRUE(used >= filled_bytes && used <= filled_bytes + 1024ULL * 1024ULL);
    print_perf_stats("info_50m", 80, info_us, &st);

    uint8_t *rw_buf = heap_caps_aligned_alloc(64, 4096U, MALLOC_CAP_8BIT);
    TEST_ASSERT_NOT_NULL(rw_buf);
    FILE *f = fopen(TEST_PATH "/music/track_0.bin", "rb");
    TEST_ASSERT_NOT_NULL(f);

    nand_perf_probe_reset();
    nand_perf_probe_enable(true);
    t0 = esp_timer_get_time();
    for (size_t i = 0; i < 512U; ++i) read_all(f, rw_buf, 4096U); /* 2 MiB */
    int64_t seq_us = esp_timer_get_time() - t0;
    nand_perf_probe_enable(false);
    nand_perf_probe_get(&st);
    printf("perf_50m_seq_read kib_s=%.1f\n", (double)(512U * 4096U) * 1000000.0 / seq_us / 1024.0);
    print_perf_stats("seq_read_50m", 80, seq_us, &st);

    const size_t track_chunks = (4608U * 1024U) / TEST_CHUNK;
    int64_t rand_max_us = 0;
    nand_perf_probe_reset();
    nand_perf_probe_enable(true);
    t0 = esp_timer_get_time();
    for (size_t i = 0; i < 256U; ++i) {
        uint32_t idx = (uint32_t)((i * 2654435761U) % track_chunks);
        TEST_ASSERT_EQUAL(0, fseek(f, (long)(idx * TEST_CHUNK), SEEK_SET));
        int64_t r0 = esp_timer_get_time();
        read_all(f, rw_buf, TEST_CHUNK);
        int64_t dt = esp_timer_get_time() - r0;
        if (dt > rand_max_us) rand_max_us = dt;
    }
    int64_t rand_us = esp_timer_get_time() - t0;
    nand_perf_probe_enable(false);
    nand_perf_probe_get(&st);
    printf("perf_50m_rand_read kib_s=%.1f max_us=%" PRId64 "\n",
           (double)(256U * TEST_CHUNK) * 1000000.0 / rand_us / 1024.0, rand_max_us);
    print_perf_stats("rand_read_50m", 80, rand_us, &st);
    TEST_ASSERT_EQUAL(0, fclose(f));

    f = fopen(TEST_PATH "/write_bench.bin", "wb");
    TEST_ASSERT_NOT_NULL(f);
    int64_t wmax_us = 0;
    t0 = esp_timer_get_time();
    for (size_t i = 0; i < 64U; ++i) { /* 256 KiB */
        int64_t w0 = esp_timer_get_time();
        write_all(f, io_buf, 4096U);
        int64_t dt = esp_timer_get_time() - w0;
        if (dt > wmax_us) wmax_us = dt;
    }
    TEST_ASSERT_EQUAL(0, fflush(f));
    TEST_ASSERT_EQUAL(0, fsync(fileno(f)));
    TEST_ASSERT_EQUAL(0, fclose(f));
    int64_t write_us = esp_timer_get_time() - t0;
    printf("perf_50m_write_fsync bytes=262144 ms=%.1f kib_s=%.1f max_us=%" PRId64 "\n",
           (double)write_us / 1000.0, 256.0 * 1000000.0 / write_us, wmax_us);

    TEST_ASSERT_EQUAL(0, unlink(TEST_PATH "/write_bench.bin"));
    TEST_ASSERT_EQUAL(0, unlink(TEST_PATH "/music/track_7.bin"));
    uint64_t total_after_del = 0, used_after_del = 0;
    TEST_ESP_OK(mosaico_nand_storage_info(&total_after_del, &used_after_del));
    TEST_ASSERT_TRUE(used_after_del < used);

    /* Rewriting a 4.5 MiB file after unlink must succeed without explicit reclaim. */
    f = fopen(TEST_PATH "/music/track_7.bin", "wb");
    TEST_ASSERT_NOT_NULL(f);
    t0 = esp_timer_get_time();
    for (size_t off = 0; off < 4608U * 1024U; off += io_size) {
        write_all(f, io_buf, io_size);
    }
    TEST_ASSERT_EQUAL(0, fflush(f));
    TEST_ASSERT_EQUAL(0, fsync(fileno(f)));
    TEST_ASSERT_EQUAL(0, fclose(f));
    int64_t rewrite_us = esp_timer_get_time() - t0;
    printf("perf_50m_rewrite_after_del bytes=%u ms=%.1f kib_s=%.1f\n",
           4608U * 1024U, (double)rewrite_us / 1000.0, 4608.0 * 1000000.0 / rewrite_us);

    TEST_ESP_OK(mosaico_nand_storage_unmount());
    free(rw_buf);
    free(io_buf);
}

typedef struct {
    TaskHandle_t parent;
    const uint8_t *payload;
    size_t payload_size;
    int result;
} prewarm_writer_ctx_t;

static void prewarm_writer_task(void *arg)
{
    prewarm_writer_ctx_t *ctx = arg;
    ctx->result = 0;
    xTaskNotifyGive(ctx->parent);

    if (mkdir(TEST_PATH "/pw_dir", 0755) != 0) {
        ctx->result = -1;
        goto done;
    }
    FILE *f = fopen(TEST_PATH "/pw_dir/out.tmp", "wb");
    if (!f) {
        ctx->result = -2;
        goto done;
    }
    if (fwrite(ctx->payload, 1, ctx->payload_size, f) != ctx->payload_size) {
        ctx->result = -3;
    }
    if (fflush(f) != 0 && !ctx->result) ctx->result = -4;
    if (fsync(fileno(f)) != 0 && !ctx->result) ctx->result = -5;
    if (fclose(f) != 0 && !ctx->result) ctx->result = -6;
    if (!ctx->result && rename(TEST_PATH "/pw_dir/out.tmp", TEST_PATH "/pw_dir/out.bin") != 0) {
        ctx->result = -7;
    }
done:
    xTaskNotifyGive(ctx->parent);
    vTaskDelete(NULL);
}

TEST_CASE("P1 background lookahead prewarm concurrency and cancel", "[nand][storage][p1][auto][destructive]")
{
    format_storage();

    const size_t io_size = 16U * 1024U;
    uint8_t *io_buf = heap_caps_malloc(io_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!io_buf) {
        io_buf = malloc(io_size);
    }
    TEST_ASSERT_NOT_NULL(io_buf);
    nand_test_fill_random(io_buf, io_size, 0x91A2B3C4U);

    static const char meta_text[] = "{\"version\":1,\"status\":\"ok\"}";
    FILE *mf = fopen(TEST_PATH "/meta.json", "wb");
    TEST_ASSERT_NOT_NULL(mf);
    write_all(mf, meta_text, sizeof(meta_text) - 1U);
    TEST_ASSERT_EQUAL(0, fclose(mf));

    /* Populate ~2 MiB across multiple files so cold mount runs non-trivial prewarm. */
    for (unsigned i = 0; i < 16U; ++i) {
        char path[48];
        snprintf(path, sizeof(path), TEST_PATH "/blob_%02u.bin", i);
        FILE *f = fopen(path, "wb");
        TEST_ASSERT_NOT_NULL(f);
        for (unsigned k = 0; k < 8U; ++k) {
            write_all(f, io_buf, io_size);
        }
        TEST_ASSERT_EQUAL(0, fclose(f));
    }
    TEST_ESP_OK(mosaico_nand_storage_unmount());

    /* Cold mount: immediately start concurrent write while foreground keeps calling stat/read. */
    TEST_ESP_OK(mosaico_nand_storage_mount(NULL));
    prewarm_writer_ctx_t wctx = {
        .parent = xTaskGetCurrentTaskHandle(),
        .payload = io_buf,
        .payload_size = io_size,
        .result = 0,
    };
    TEST_ASSERT_EQUAL(pdPASS, xTaskCreate(prewarm_writer_task, "pw_writer", 4096, &wctx, 5, NULL));
    TEST_ASSERT_EQUAL(1, ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5000)));

    int64_t max_stat_us = 0;
    char read_buf[sizeof(meta_text)] = {0};
    bool done = false;
    bool fg_ok = true;
    while (!done) {
        struct stat st = {0};
        int64_t t0 = esp_timer_get_time();
        if (stat(TEST_PATH "/meta.json", &st) != 0) {
            fg_ok = false;
        } else {
            int64_t dt = esp_timer_get_time() - t0;
            if (dt > max_stat_us) max_stat_us = dt;
            if ((uint32_t)st.st_size != (uint32_t)(sizeof(meta_text) - 1U)) fg_ok = false;
        }

        FILE *rf = fopen(TEST_PATH "/meta.json", "rb");
        if (!rf) {
            fg_ok = false;
        } else {
            size_t got = fread(read_buf, 1, sizeof(meta_text) - 1U, rf);
            if (fclose(rf) != 0 || got != sizeof(meta_text) - 1U ||
                memcmp(meta_text, read_buf, sizeof(meta_text) - 1U) != 0) {
                fg_ok = false;
            }
        }

        done = (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20)) > 0);
    }
    /* Assert only after pw_writer has exited so Unity longjmp cannot orphan wctx on the stack. */
    TEST_ASSERT_TRUE(fg_ok);
    TEST_ASSERT_EQUAL(0, wctx.result);
    /* Foreground stat() must remain responsive without waiting for full volume scan. */
    TEST_ASSERT_TRUE(max_stat_us < 200000LL);

    struct stat out_st = {0};
    TEST_ASSERT_EQUAL(0, stat(TEST_PATH "/pw_dir/out.bin", &out_st));
    TEST_ASSERT_EQUAL_UINT32((uint32_t)io_size, (uint32_t)out_st.st_size);
    TEST_ESP_OK(mosaico_nand_storage_unmount());

    /* Rapid mid-prewarm cancel cycles must never deadlock or leak memory. */
    size_t heap_before = esp_get_free_internal_heap_size();
    for (unsigned i = 0; i < 5U; ++i) {
        TEST_ESP_OK(mosaico_nand_storage_mount(NULL));
        vTaskDelay(pdMS_TO_TICKS(25));
        TEST_ESP_OK(mosaico_nand_storage_unmount());
    }
    /* Let IDLE reclaim deleted prewarm task TCB/stack before checking heap delta. */
    vTaskDelay(pdMS_TO_TICKS(50));
    size_t heap_after = esp_get_free_internal_heap_size();
    TEST_ASSERT_TRUE(heap_after + 512U >= heap_before);

    free(io_buf);
    io_buf = NULL;
}

#define MOCK_PAGE_SIZE   256U
#define MOCK_PAGE_COUNT  8U

typedef struct {
    uint8_t data[MOCK_PAGE_COUNT * MOCK_PAGE_SIZE];
    uint32_t read_count;
    uint32_t write_count;
    uint32_t erase_count;
    uint32_t sync_count;
    uint32_t ioctl_count;
    uint64_t last_erase_addr;
    size_t last_erase_len;
    esp_err_t fail_write_err;
    uint32_t fail_write_after;
    esp_err_t fail_erase_err;
} mock_bd_state_t;

static esp_err_t mock_bd_read(esp_blockdev_handle_t dev, uint8_t *dst, size_t cap, uint64_t addr, size_t size)
{
    mock_bd_state_t *st = dev->ctx;
    if (!dst || cap < size || addr + size > sizeof(st->data)) {
        return ESP_ERR_INVALID_ARG;
    }
    memcpy(dst, st->data + addr, size);
    st->read_count++;
    return ESP_OK;
}

static esp_err_t mock_bd_write(esp_blockdev_handle_t dev, const uint8_t *src, uint64_t addr, size_t size)
{
    mock_bd_state_t *st = dev->ctx;
    if (!src || addr + size > sizeof(st->data)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (st->fail_write_after > 0) {
        if (--st->fail_write_after == 0) {
            return ESP_FAIL;
        }
    }
    if (st->fail_write_err != ESP_OK) {
        return st->fail_write_err;
    }
    memcpy(st->data + addr, src, size);
    st->write_count++;
    return ESP_OK;
}

static esp_err_t mock_bd_erase(esp_blockdev_handle_t dev, uint64_t addr, size_t size)
{
    mock_bd_state_t *st = dev->ctx;
    if (addr + size > sizeof(st->data)) {
        return ESP_ERR_INVALID_ARG;
    }
    if (st->fail_erase_err != ESP_OK) {
        return st->fail_erase_err;
    }
    memset(st->data + addr, 0xFF, size);
    st->erase_count++;
    st->last_erase_addr = addr;
    st->last_erase_len = size;
    return ESP_OK;
}

static esp_err_t mock_bd_sync(esp_blockdev_handle_t dev)
{
    mock_bd_state_t *st = dev->ctx;
    st->sync_count++;
    return ESP_OK;
}

static esp_err_t mock_bd_ioctl(esp_blockdev_handle_t dev, const uint8_t cmd, void *args)
{
    mock_bd_state_t *st = dev->ctx;
    st->ioctl_count++;
    if (cmd == ESP_BLOCKDEV_CMD_GET_NAND_FLASH_INFO) {
        (void)args;
        return ESP_OK;
    }
    if (cmd == ESP_BLOCKDEV_CMD_MARK_DELETED && args) {
        const esp_blockdev_cmd_arg_erase_t *range = args;
        if (range->start_addr + range->erase_len > sizeof(st->data)) {
            return ESP_ERR_INVALID_ARG;
        }
        memset(st->data + range->start_addr, 0xFF, range->erase_len);
        return ESP_OK;
    }
    return ESP_ERR_NOT_SUPPORTED;
}

static esp_err_t mock_bd_release(esp_blockdev_handle_t dev)
{
    (void)dev;
    return ESP_OK;
}

static const esp_blockdev_ops_t s_mock_bd_ops = {
    .read = mock_bd_read,
    .write = mock_bd_write,
    .erase = mock_bd_erase,
    .sync = mock_bd_sync,
    .ioctl = mock_bd_ioctl,
    .release = mock_bd_release,
};

TEST_CASE("P0 logical blockdev cache and pending erase coalescing", "[nand][storage][p0][auto]")
{
    mock_bd_state_t st = {0};
    esp_blockdev_t raw = {
        .ctx = &st,
        .ops = &s_mock_bd_ops,
        .geometry = {
            .disk_size = sizeof(st.data),
            .read_size = MOCK_PAGE_SIZE,
            .write_size = MOCK_PAGE_SIZE,
            .erase_size = MOCK_PAGE_SIZE,
        },
    };
    memset(st.data, 0x5A, sizeof(st.data));

    esp_blockdev_handle_t wrapped = NULL;
    TEST_ESP_OK(storage_blockdev_wrap(&raw, MOCK_PAGE_SIZE * 4U, &wrapped));
    TEST_ASSERT_NOT_NULL(wrapped);

    uint8_t page_buf[MOCK_PAGE_SIZE];
    uint8_t ff_buf[MOCK_PAGE_SIZE];
    uint8_t new_buf[2U * MOCK_PAGE_SIZE];
    memset(ff_buf, 0xFF, sizeof(ff_buf));
    memset(new_buf, 0xA3, sizeof(new_buf));

    /* Single-page erase is deferred and reads back as 0xFF via both read paths. */
    TEST_ESP_OK(wrapped->ops->erase(wrapped, 0, MOCK_PAGE_SIZE));
    TEST_ASSERT_EQUAL_UINT32(0U, st.erase_count);
    TEST_ESP_OK(wrapped->ops->read(wrapped, page_buf, sizeof(page_buf), 0, MOCK_PAGE_SIZE));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(ff_buf, page_buf, MOCK_PAGE_SIZE);
    TEST_ESP_OK(storage_blockdev_read_bg_ro(wrapped, page_buf, sizeof(page_buf), 0, MOCK_PAGE_SIZE));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(ff_buf, page_buf, MOCK_PAGE_SIZE);
    TEST_ASSERT_EQUAL_UINT32(0U, st.erase_count);

    /* Coalesce erase+overwrite on the same page: skip redundant underlying erase. */
    TEST_ESP_OK(wrapped->ops->write(wrapped, new_buf, 0, MOCK_PAGE_SIZE));
    TEST_ASSERT_EQUAL_UINT32(0U, st.erase_count);
    TEST_ASSERT_EQUAL_UINT32(1U, st.write_count);
    TEST_ESP_OK(wrapped->ops->read(wrapped, page_buf, sizeof(page_buf), 0, MOCK_PAGE_SIZE));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(new_buf, page_buf, MOCK_PAGE_SIZE);

    /* Read-only info ioctl must not flush pending erase, bump generation, or invalidate cache. */
    TEST_ESP_OK(wrapped->ops->read(wrapped, page_buf, sizeof(page_buf), MOCK_PAGE_SIZE, MOCK_PAGE_SIZE));
    const uint32_t reads_before_ioctl = st.read_count;
    TEST_ESP_OK(wrapped->ops->erase(wrapped, 0, MOCK_PAGE_SIZE));
    const uint32_t gen_before_ioctl = storage_blockdev_generation();
    esp_blockdev_cmd_arg_nand_flash_info_t info = {0};
    TEST_ESP_OK(wrapped->ops->ioctl(wrapped, ESP_BLOCKDEV_CMD_GET_NAND_FLASH_INFO, &info));
    TEST_ASSERT_EQUAL_UINT32(gen_before_ioctl, storage_blockdev_generation());
    TEST_ASSERT_EQUAL_UINT32(0U, st.erase_count);
    TEST_ESP_OK(wrapped->ops->read(wrapped, page_buf, sizeof(page_buf), MOCK_PAGE_SIZE, MOCK_PAGE_SIZE));
    TEST_ASSERT_EQUAL_UINT32(reads_before_ioctl, st.read_count);

    /* Write error covering pending erase must retain pending erase semantics. */
    st.fail_write_err = ESP_FAIL;
    TEST_ASSERT_EQUAL(ESP_FAIL, wrapped->ops->write(wrapped, new_buf, 0, MOCK_PAGE_SIZE));
    st.fail_write_err = ESP_OK;
    TEST_ESP_OK(wrapped->ops->read(wrapped, page_buf, sizeof(page_buf), 0, MOCK_PAGE_SIZE));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(ff_buf, page_buf, MOCK_PAGE_SIZE);

    /* Multi-page write covering pending erase clears it as soon as that page succeeds. */
    st.fail_write_after = 2U;
    TEST_ASSERT_EQUAL(ESP_FAIL, wrapped->ops->write(wrapped, new_buf, 0, 2U * MOCK_PAGE_SIZE));
    st.fail_write_after = 0;
    TEST_ESP_OK(wrapped->ops->sync(wrapped));
    TEST_ESP_OK(wrapped->ops->read(wrapped, page_buf, sizeof(page_buf), 0, MOCK_PAGE_SIZE));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(new_buf, page_buf, MOCK_PAGE_SIZE);
    TEST_ASSERT_EQUAL_UINT32(0U, st.erase_count);
    TEST_ESP_OK(wrapped->ops->erase(wrapped, 0, MOCK_PAGE_SIZE));

    /* Multi-page erase error covering pending erase must retain pending erase semantics. */
    st.fail_erase_err = ESP_FAIL;
    TEST_ASSERT_EQUAL(ESP_FAIL, wrapped->ops->erase(wrapped, 0, 2U * MOCK_PAGE_SIZE));
    st.fail_erase_err = ESP_OK;
    TEST_ESP_OK(wrapped->ops->read(wrapped, page_buf, sizeof(page_buf), 0, MOCK_PAGE_SIZE));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(ff_buf, page_buf, MOCK_PAGE_SIZE);

    /* Full-device MARK_DELETED covering pending erase skips pre-flush and clears it on ESP_OK. */
    st.fail_erase_err = ESP_FAIL;
    esp_blockdev_cmd_arg_erase_t trim_all = {
        .start_addr = 0,
        .erase_len = sizeof(st.data),
    };
    TEST_ESP_OK(wrapped->ops->ioctl(wrapped, ESP_BLOCKDEV_CMD_MARK_DELETED, &trim_all));
    st.fail_erase_err = ESP_OK;
    TEST_ESP_OK(wrapped->ops->sync(wrapped));
    TEST_ASSERT_EQUAL_UINT32(0U, st.erase_count);

    /* Write on a different page flushes the earlier pending erase first. */
    TEST_ESP_OK(wrapped->ops->erase(wrapped, 0, MOCK_PAGE_SIZE));
    TEST_ESP_OK(wrapped->ops->write(wrapped, new_buf, MOCK_PAGE_SIZE, MOCK_PAGE_SIZE));
    TEST_ASSERT_EQUAL_UINT32(1U, st.erase_count);
    TEST_ASSERT_EQUAL_UINT32(0U, (uint32_t)st.last_erase_addr);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(ff_buf, st.data, MOCK_PAGE_SIZE);

    /* Sync flushes any pending erase. */
    TEST_ESP_OK(wrapped->ops->erase(wrapped, 2U * MOCK_PAGE_SIZE, MOCK_PAGE_SIZE));
    TEST_ASSERT_EQUAL_UINT32(1U, st.erase_count);
    TEST_ESP_OK(wrapped->ops->sync(wrapped));
    TEST_ASSERT_EQUAL_UINT32(2U, st.erase_count);
    TEST_ASSERT_EQUAL_UINT32(2U * MOCK_PAGE_SIZE, (uint32_t)st.last_erase_addr);
    TEST_ASSERT_EQUAL_UINT32(3U, st.sync_count);

    /* Read-only wrapper rejects erase requests. */
    wrapped->device_flags.read_only = 1;
    TEST_ASSERT_EQUAL(ESP_ERR_NOT_SUPPORTED, wrapped->ops->erase(wrapped, 3U * MOCK_PAGE_SIZE, MOCK_PAGE_SIZE));
    TEST_ASSERT_EQUAL_UINT32(2U, st.erase_count);
    wrapped->device_flags.read_only = 0;

    /* Release flushes the final pending erase before releasing the source device. */
    TEST_ESP_OK(wrapped->ops->erase(wrapped, 3U * MOCK_PAGE_SIZE, MOCK_PAGE_SIZE));
    TEST_ASSERT_EQUAL_UINT32(2U, st.erase_count);
    TEST_ESP_OK(wrapped->ops->release(wrapped));
    TEST_ASSERT_NULL(wrapped);
    TEST_ASSERT_EQUAL_UINT32(3U, st.erase_count);
    TEST_ASSERT_EQUAL_UINT32(3U * MOCK_PAGE_SIZE, (uint32_t)st.last_erase_addr);
}

typedef struct {
    atomic_bool stop;
    TaskHandle_t parent;
    uint8_t *src;
    uint8_t *dst;
    size_t len;
} psram_churn_ctx_t;

static void psram_churn_task(void *arg)
{
    psram_churn_ctx_t *ctx = arg;
    uint32_t iter = 0;
    while (!atomic_load_explicit(&ctx->stop, memory_order_relaxed)) {
        memcpy(ctx->dst, ctx->src, ctx->len);
        if ((++iter & 7U) == 0U) {
            vTaskDelay(1);
        } else {
            taskYIELD();
        }
    }
    xTaskNotifyGive(ctx->parent);
    vTaskDelete(NULL);
}

TEST_CASE("P0 readonly concurrent NAND DMA read coherency", "[nand][storage][p0][auto]")
{
    esp_blockdev_handle_t device = NULL;
    TEST_ESP_OK(bsp_nand_flash_init_blockdev(NULL, &device));
    TEST_ASSERT_NOT_NULL(device);
    device->device_flags.read_only = 1;

    esp_blockdev_handle_t raw_bdl = (esp_blockdev_handle_t)device->ctx;
    esp_blockdev_cmd_arg_nand_flash_info_t info = {0};
    esp_err_t fail_err = (raw_bdl && raw_bdl->ops && raw_bdl->ops->read && raw_bdl->ops->ioctl)
                             ? raw_bdl->ops->ioctl(raw_bdl, ESP_BLOCKDEV_CMD_GET_NAND_FLASH_INFO, &info)
                             : ESP_ERR_INVALID_STATE;

    const size_t page_size = device->geometry.read_size;
    const uint32_t max_pages = 4U;
    uint32_t test_pages[4] = {0};
    uint32_t num_pages = 0U;
    uint32_t bad_iter = UINT32_MAX;
    const uint32_t churn_len = 64U * 1024U;
    uint8_t *ref_buf = heap_caps_malloc(max_pages * page_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    uint8_t *psram_buf = heap_caps_malloc(page_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    uint8_t *dma_buf = heap_caps_aligned_alloc(64U, page_size, MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
    uint8_t *churn_src = heap_caps_malloc(churn_len, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    uint8_t *churn_dst = heap_caps_malloc(churn_len, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    bool alloc_ok = ref_buf && psram_buf && dma_buf && churn_src && churn_dst;
    bool churn_started = false;
    bool churn_stopped = true;
    int mismatch = 0;

    if (fail_err == ESP_OK && alloc_ok) {
        memset(churn_src, 0x3C, churn_len);
        const uint32_t ppb = 1U << info.geometry.log2_ppb;
        const uint32_t cp_offset = (ppb > 15U) ? 15U : 0U;
        for (uint32_t blk = 0; blk < info.geometry.num_blocks && num_pages < max_pages; ++blk) {
            esp_blockdev_cmd_arg_status_t bad_arg = { .num = blk };
            if (raw_bdl->ops->ioctl(raw_bdl, ESP_BLOCKDEV_CMD_IS_BAD_BLOCK, &bad_arg) != ESP_OK || bad_arg.status) {
                continue;
            }
            const uint32_t candidates[2] = { blk * ppb + cp_offset, blk * ppb };
            const size_t cand_count = (cp_offset != 0U) ? 2U : 1U;
            for (size_t c = 0; c < cand_count; ++c) {
                const uint32_t page = candidates[c];
                if (raw_bdl->ops->read(raw_bdl, ref_buf + num_pages * page_size, page_size,
                                       (uint64_t)page * page_size, page_size) == ESP_OK) {
                    test_pages[num_pages++] = page;
                    break;
                }
            }
        }
        if (num_pages == 0U) {
            fail_err = ESP_ERR_NOT_FOUND;
        }
    }

    if (fail_err == ESP_OK && alloc_ok) {
        psram_churn_ctx_t churn = {
            .parent = xTaskGetCurrentTaskHandle(),
            .src = churn_src,
            .dst = churn_dst,
            .len = churn_len,
        };
        atomic_init(&churn.stop, false);
        const BaseType_t churn_core = (portNUM_PROCESSORS > 1) ? 1 : 0;
        if (xTaskCreatePinnedToCore(psram_churn_task, "psram_churn", 3072, &churn,
                                    uxTaskPriorityGet(NULL), NULL, churn_core) == pdPASS) {
            churn_started = true;
            churn_stopped = false;
            for (uint32_t i = 0; i < 256U; ++i) {
                const uint32_t idx = i % num_pages;
                uint8_t *dst = (i & 1U) ? psram_buf : dma_buf;
                memset(dst, 0x55, page_size);
                esp_err_t rerr = raw_bdl->ops->read(raw_bdl, dst, page_size,
                                                    (uint64_t)test_pages[idx] * page_size, page_size);
                if (rerr != ESP_OK) {
                    fail_err = rerr;
                    bad_iter = i;
                    break;
                }
                if (memcmp(ref_buf + idx * page_size, dst, page_size) != 0) {
                    mismatch = 1;
                    bad_iter = i;
                    break;
                }
            }
            atomic_store_explicit(&churn.stop, true, memory_order_relaxed);
            churn_stopped = (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5000)) == 1);
            vTaskDelay(pdMS_TO_TICKS(20));
        } else {
            fail_err = ESP_ERR_NO_MEM;
        }
    }

    free(churn_dst);
    churn_dst = NULL;
    free(churn_src);
    churn_src = NULL;
    free(dma_buf);
    dma_buf = NULL;
    free(psram_buf);
    psram_buf = NULL;
    free(ref_buf);
    ref_buf = NULL;
    const esp_err_t rel_err = device->ops->release(device);
    device = NULL;

    TEST_ASSERT_TRUE(alloc_ok);
    TEST_ESP_OK(fail_err);
    TEST_ASSERT_TRUE(churn_started);
    TEST_ASSERT_TRUE(churn_stopped);
    TEST_ASSERT_EQUAL_UINT32(0U, (uint32_t)mismatch);
    TEST_ASSERT_EQUAL_UINT32(UINT32_MAX, bad_iter);
    TEST_ESP_OK(rel_err);
}

#define RAM_LFS_BLOCK_SIZE   2048U
#define RAM_LFS_BLOCK_COUNT  64U
#define RAM_LFS_SIZE         (RAM_LFS_BLOCK_SIZE * RAM_LFS_BLOCK_COUNT)
#define RAM_LFS_MOUNT        "/lfs_mock"
#define RAM_LFS_FILE_COUNT   45U

typedef struct {
    uint8_t *data;
    size_t size;
    uint32_t read_count;
    atomic_uint erase_count;
    atomic_uint sync_count;
    uint32_t pre_write_calls;
    esp_err_t fail_read_err;
} ram_bd_state_t;

static esp_err_t ram_bd_read(esp_blockdev_handle_t dev, uint8_t *dst, size_t cap, uint64_t addr, size_t size)
{
    ram_bd_state_t *st = dev->ctx;
    if (!st || !st->data || !dst || cap < size || addr + size > st->size) {
        return ESP_ERR_INVALID_ARG;
    }
    if (st->fail_read_err != ESP_OK) {
        return st->fail_read_err;
    }
    memcpy(dst, st->data + addr, size);
    st->read_count++;
    return ESP_OK;
}

static esp_err_t ram_bd_write(esp_blockdev_handle_t dev, const uint8_t *src, uint64_t addr, size_t size)
{
    ram_bd_state_t *st = dev->ctx;
    if (!st || !st->data || !src || addr + size > st->size) {
        return ESP_ERR_INVALID_ARG;
    }
    memcpy(st->data + addr, src, size);
    return ESP_OK;
}

static esp_err_t ram_bd_erase(esp_blockdev_handle_t dev, uint64_t addr, size_t size)
{
    ram_bd_state_t *st = dev->ctx;
    if (!st || !st->data || addr + size > st->size) {
        return ESP_ERR_INVALID_ARG;
    }
    memset(st->data + addr, 0xFF, size);
    atomic_fetch_add_explicit(&st->erase_count, 1U, memory_order_relaxed);
    return ESP_OK;
}

static esp_err_t ram_bd_sync(esp_blockdev_handle_t dev)
{
    ram_bd_state_t *st = dev->ctx;
    if (st) {
        atomic_fetch_add_explicit(&st->sync_count, 1U, memory_order_relaxed);
    }
    return ESP_OK;
}

static esp_err_t ram_bd_release(esp_blockdev_handle_t dev)
{
    (void)dev;
    return ESP_OK;
}

static void ram_lfs_pre_write_cb(void *ctx)
{
    ram_bd_state_t *st = ctx;
    if (st) {
        st->pre_write_calls++;
    }
}

static const esp_blockdev_ops_t s_ram_bd_ops = {
    .read = ram_bd_read,
    .write = ram_bd_write,
    .erase = ram_bd_erase,
    .sync = ram_bd_sync,
    .release = ram_bd_release,
};

TEST_CASE("P0 littlefs VFS metadata fast paths", "[nand][storage][p0][auto]")
{
    uint8_t *backing = heap_caps_malloc(RAM_LFS_SIZE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!backing) {
        backing = malloc(RAM_LFS_SIZE);
    }
    TEST_ASSERT_NOT_NULL(backing);
    memset(backing, 0xFF, RAM_LFS_SIZE);

    ram_bd_state_t st = {
        .data = backing,
        .size = RAM_LFS_SIZE,
    };
    atomic_init(&st.erase_count, 0U);
    atomic_init(&st.sync_count, 0U);
    esp_blockdev_t bdl = {
        .ctx = &st,
        .ops = &s_ram_bd_ops,
        .geometry = {
            .disk_size = RAM_LFS_SIZE,
            .read_size = RAM_LFS_BLOCK_SIZE,
            .write_size = RAM_LFS_BLOCK_SIZE,
            .erase_size = RAM_LFS_BLOCK_SIZE,
        },
        .device_flags = {
            /* Match real NAND Dhara WL BDL logical mode (overwrite-capable). */
            .erase_before_write = 0,
            .default_val_after_erase = 1,
        },
    };

    const esp_vfs_littlefs_conf_t conf = {
        .base_path = RAM_LFS_MOUNT,
        .blockdev = &bdl,
        .format_if_mount_failed = 1,
    };
    TEST_ESP_OK(esp_vfs_littlefs_register(&conf));
    TEST_ESP_OK(esp_littlefs_blockdev_set_pre_write_cb(&bdl, ram_lfs_pre_write_cb, &st));

    const char *dir_path = RAM_LFS_MOUNT "/photos";
    TEST_ASSERT_EQUAL(0, mkdir(dir_path, 0755));

    /* Populate enough files to split the LittleFS directory across multiple metadata block pairs. */
    char path[300];
    uint8_t payload[64];
    memset(payload, 0x5A, sizeof(payload));
    for (unsigned i = 0; i < RAM_LFS_FILE_COUNT; ++i) {
        snprintf(path, sizeof(path), "%s/IMG_%05u.jpg", dir_path, i);
        FILE *f = fopen(path, "wb");
        TEST_ASSERT_NOT_NULL(f);
        size_t len = (i % sizeof(payload)) + 1U;
        TEST_ASSERT_EQUAL_size_t(len, fwrite(payload, 1, len, f));
        TEST_ASSERT_EQUAL(0, fclose(f));
        struct utimbuf times = {
            .actime = (time_t)(1700000000 + i * 10U),
            .modtime = (time_t)(1700000000 + i * 10U),
        };
        TEST_ASSERT_EQUAL(0, utime(path, &times));
    }

    /* Cold remount so lookahead is empty, matching the precondition of get_alloc_state(). */
    const esp_vfs_littlefs_conf_t remount_bdl_conf = {
        .base_path = RAM_LFS_MOUNT,
        .blockdev = &bdl,
        .format_if_mount_failed = 0,
    };
    TEST_ESP_OK(esp_littlefs_blockdev_set_pre_write_cb(&bdl, NULL, NULL));
    TEST_ESP_OK(esp_vfs_littlefs_unregister_blockdev(&bdl));
    TEST_ESP_OK(esp_vfs_littlefs_register(&remount_bdl_conf));
    TEST_ESP_OK(esp_littlefs_blockdev_set_pre_write_cb(&bdl, ram_lfs_pre_write_cb, &st));

    /* Existing-directory mkdir must fail with EEXIST without invoking pre_write_cb or bumping write_gen. */
    uint32_t gen_before = 0, start_before = 0, bsize = 0, bcount = 0;
    size_t la_bytes = 0;
    TEST_ESP_OK(esp_littlefs_blockdev_get_alloc_state(&bdl, &gen_before, &start_before, &bsize, &bcount, &la_bytes));
    const uint32_t pw_before = st.pre_write_calls;
    errno = 0;
    TEST_ASSERT_EQUAL(-1, mkdir(dir_path, 0755));
    TEST_ASSERT_EQUAL(EEXIST, errno);
    TEST_ASSERT_EQUAL_UINT32(pw_before, st.pre_write_calls);
    uint32_t gen_after = 0, start_after = 0;
    TEST_ESP_OK(esp_littlefs_blockdev_get_alloc_state(&bdl, &gen_after, &start_after, &bsize, &bcount, &la_bytes));
    TEST_ASSERT_EQUAL_UINT32(gen_before, gen_after);

    /* Open-file fstat and fseek(SEEK_END) must perform zero block reads and reflect uncommitted writes. */
    snprintf(path, sizeof(path), "%s/IMG_%05u.jpg", dir_path, 42U);
    FILE *rf = fopen(path, "rb");
    TEST_ASSERT_NOT_NULL(rf);
    const uint32_t reads_before_fstat = st.read_count;
    struct stat fst = {0};
    TEST_ASSERT_EQUAL(0, fstat(fileno(rf), &fst));
    TEST_ASSERT_EQUAL_UINT32(reads_before_fstat, st.read_count);
    TEST_ASSERT_EQUAL(S_IFREG, fst.st_mode & S_IFMT);
    TEST_ASSERT_EQUAL_INT((int)((42U % sizeof(payload)) + 1U), (int)fst.st_size);
    TEST_ASSERT_EQUAL(0, fseek(rf, 0, SEEK_END));
    TEST_ASSERT_EQUAL_INT((int)((42U % sizeof(payload)) + 1U), (int)ftell(rf));
    TEST_ASSERT_EQUAL_UINT32(reads_before_fstat, st.read_count);
    TEST_ASSERT_EQUAL(0, fclose(rf));

    FILE *wf = fopen(path, "r+b");
    TEST_ASSERT_NOT_NULL(wf);
    TEST_ASSERT_EQUAL(0, fseek(wf, 0, SEEK_END));
    TEST_ASSERT_EQUAL_size_t(10U, fwrite(payload, 1, 10U, wf));
    TEST_ASSERT_EQUAL(0, fflush(wf));
    const uint32_t reads_before_wfstat = st.read_count;
    TEST_ASSERT_EQUAL(0, fstat(fileno(wf), &fst));
    TEST_ASSERT_EQUAL_UINT32(reads_before_wfstat, st.read_count);
    TEST_ASSERT_EQUAL_INT((int)((42U % sizeof(payload)) + 11U), (int)fst.st_size);
    TEST_ASSERT_EQUAL(0, fclose(wf));

    /* Immediate stat() after readdir() must hit the dir cache with zero block reads and match fresh stat(). */
    DIR *dir = opendir(dir_path);
    TEST_ASSERT_NOT_NULL(dir);
    struct stat *cached_stats = calloc(RAM_LFS_FILE_COUNT, sizeof(*cached_stats));
    char (*cached_names)[32] = calloc(RAM_LFS_FILE_COUNT, sizeof(*cached_names));
    TEST_ASSERT_NOT_NULL(cached_stats);
    TEST_ASSERT_NOT_NULL(cached_names);
    unsigned seen = 0U;
    struct dirent *ent = NULL;
    while ((ent = readdir(dir)) != NULL) {
        if (strcmp(ent->d_name, ".") == 0 || strcmp(ent->d_name, "..") == 0) {
            continue;
        }
        TEST_ASSERT_TRUE(seen < RAM_LFS_FILE_COUNT);
        snprintf(path, sizeof(path), "%s/%s", dir_path, ent->d_name);
        const uint32_t reads_before_stat = st.read_count;
        struct stat entry_st = {0};
        TEST_ASSERT_EQUAL(0, stat(path, &entry_st));
        TEST_ASSERT_EQUAL_UINT32(reads_before_stat, st.read_count);
        strncpy(cached_names[seen], ent->d_name, sizeof(cached_names[seen]) - 1U);
        cached_names[seen][sizeof(cached_names[seen]) - 1U] = '\0';
        cached_stats[seen] = entry_st;
        seen++;
    }
    TEST_ASSERT_EQUAL(0, closedir(dir));
    TEST_ASSERT_EQUAL_UINT32(RAM_LFS_FILE_COUNT, seen);

    for (unsigned i = 0; i < seen; ++i) {
        snprintf(path, sizeof(path), "%s/%s", dir_path, cached_names[i]);
        struct stat fresh_st = {0};
        TEST_ASSERT_EQUAL(0, stat(path, &fresh_st));
        TEST_ASSERT_EQUAL(fresh_st.st_mode, cached_stats[i].st_mode);
        TEST_ASSERT_EQUAL(fresh_st.st_size, cached_stats[i].st_size);
        TEST_ASSERT_EQUAL(fresh_st.st_mtime, cached_stats[i].st_mtime);
    }
    free(cached_stats);
    cached_stats = NULL;
    free(cached_names);
    cached_names = NULL;

    /* Mutating a directory entry must invalidate the open-directory stat cache via write_gen. */
    dir = opendir(dir_path);
    TEST_ASSERT_NOT_NULL(dir);
    ent = readdir(dir);
    TEST_ASSERT_NOT_NULL(ent);
    snprintf(path, sizeof(path), "%s/%s", dir_path, ent->d_name);
    struct utimbuf bumped = { .actime = 1700099999, .modtime = 1700099999 };
    TEST_ASSERT_EQUAL(0, utime(path, &bumped));
    struct stat updated_st = {0};
    TEST_ASSERT_EQUAL(0, stat(path, &updated_st));
    TEST_ASSERT_EQUAL((time_t)1700099999, updated_st.st_mtime);
    TEST_ASSERT_EQUAL(0, closedir(dir));

    /* lfs_fs_size() read errors must fail info() instead of overflowing used_bytes to total_bytes. */
    size_t info_total = 0, info_used = 0;
    TEST_ESP_OK(esp_littlefs_blockdev_info(&bdl, &info_total, &info_used));
    st.fail_read_err = ESP_FAIL;
    TEST_ASSERT_EQUAL(ESP_FAIL, esp_littlefs_blockdev_info(&bdl, &info_total, &info_used));
    st.fail_read_err = ESP_OK;

    /* Cold remount then leave a dirty file open; prewarm must refuse to run with pending state. */
    TEST_ESP_OK(esp_littlefs_blockdev_set_pre_write_cb(&bdl, NULL, NULL));
    TEST_ESP_OK(esp_vfs_littlefs_unregister_blockdev(&bdl));
    TEST_ESP_OK(esp_vfs_littlefs_register(&remount_bdl_conf));
    TEST_ESP_OK(esp_littlefs_blockdev_set_pre_write_cb(&bdl, ram_lfs_pre_write_cb, &st));
    TEST_ESP_OK(esp_littlefs_blockdev_get_alloc_state(&bdl, &gen_after, &start_after, &bsize, &bcount, &la_bytes));
    /* Read-only open/close must not invoke pre_write_cb; truncate() must bump write_gen. */
    const uint32_t pw_ro_before = st.pre_write_calls;
    FILE *ro_f = fopen(path, "rb");
    TEST_ASSERT_NOT_NULL(ro_f);
    TEST_ASSERT_EQUAL(0, fclose(ro_f));
    TEST_ASSERT_EQUAL_UINT32(pw_ro_before, st.pre_write_calls);
    uint32_t gen_trunc_before = gen_after;
    TEST_ASSERT_EQUAL(0, truncate(path, 1));
    uint32_t gen_trunc_after = 0;
    TEST_ESP_OK(esp_littlefs_blockdev_get_alloc_state(&bdl, &gen_trunc_after, &start_after, &bsize, &bcount, &la_bytes));
    TEST_ASSERT_TRUE(gen_trunc_after > gen_trunc_before);
    FILE *dirty_f = fopen(path, "r+b");
    TEST_ASSERT_NOT_NULL(dirty_f);
    TEST_ASSERT_EQUAL_size_t(4U, fwrite(payload, 1, 4U, dirty_f));
    TEST_ASSERT_EQUAL(0, fflush(dirty_f));
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_STATE,
                      esp_littlefs_blockdev_get_alloc_state(&bdl, &gen_after, &start_after, &bsize, &bcount, &la_bytes));
    TEST_ASSERT_EQUAL(0, fclose(dirty_f));

    /* Leaving an open DIR across unregister must free dir_list cleanly without crashing or leaking. */
    DIR *open_dir = opendir(dir_path);
    TEST_ASSERT_NOT_NULL(open_dir);
    TEST_ASSERT_NOT_NULL(readdir(open_dir));

    TEST_ESP_OK(esp_littlefs_blockdev_set_pre_write_cb(&bdl, NULL, NULL));
    TEST_ESP_OK(esp_vfs_littlefs_unregister_blockdev(&bdl));

    /* Verify background progressive ghost-block TRIM on wrapped logical blockdev. */
    memset(backing, 0xFF, RAM_LFS_SIZE);
    atomic_store_explicit(&st.erase_count, 0U, memory_order_relaxed);
    atomic_store_explicit(&st.sync_count, 0U, memory_order_relaxed);
    st.fail_read_err = ESP_OK;
    esp_blockdev_handle_t wrapped = NULL;
    TEST_ESP_OK(storage_blockdev_wrap(&bdl, RAM_LFS_BLOCK_SIZE * 4U, &wrapped));
    const esp_vfs_littlefs_conf_t wrap_conf = {
        .base_path = RAM_LFS_MOUNT,
        .blockdev = wrapped,
        .format_if_mount_failed = 1,
        .lookahead_size = 64,
    };
    TEST_ESP_OK(esp_vfs_littlefs_register(&wrap_conf));

    FILE *keep = fopen(RAM_LFS_MOUNT "/keep.txt", "wb");
    TEST_ASSERT_NOT_NULL(keep);
    static const char keep_msg[] = "survives-bg-trim";
    TEST_ASSERT_EQUAL_size_t(sizeof(keep_msg) - 1U, fwrite(keep_msg, 1, sizeof(keep_msg) - 1U, keep));
    TEST_ASSERT_EQUAL(0, fclose(keep));

    FILE *ghost = fopen(RAM_LFS_MOUNT "/ghost.bin", "wb");
    TEST_ASSERT_NOT_NULL(ghost);
    /* Reuse the small stack payload buffer to keep the Unity main task within its 0x2200 stack. */
    const unsigned ghost_chunks = 8U * (RAM_LFS_BLOCK_SIZE / sizeof(payload));
    for (unsigned i = 0; i < ghost_chunks; ++i) {
        TEST_ASSERT_EQUAL_size_t(sizeof(payload), fwrite(payload, 1, sizeof(payload), ghost));
    }
    TEST_ASSERT_EQUAL(0, fclose(ghost));
    TEST_ASSERT_EQUAL(0, unlink(RAM_LFS_MOUNT "/ghost.bin"));
    TEST_ESP_OK(esp_vfs_littlefs_unregister_blockdev(wrapped));
    TEST_ASSERT_NULL(wrapped);

    /* Remount idle and let background prewarm + Phase 2 TRIM reclaim deleted ghost blocks. */
    atomic_store_explicit(&st.erase_count, 0U, memory_order_relaxed);
    atomic_store_explicit(&st.sync_count, 0U, memory_order_relaxed);
    TEST_ESP_OK(storage_blockdev_wrap(&bdl, RAM_LFS_BLOCK_SIZE * 4U, &wrapped));
    const esp_vfs_littlefs_conf_t remount_conf = {
        .base_path = RAM_LFS_MOUNT,
        .blockdev = wrapped,
        .format_if_mount_failed = 0,
        .lookahead_size = 64,
    };
    TEST_ESP_OK(esp_vfs_littlefs_register(&remount_conf));
    storage_prewarm_t *pw = NULL;
    TEST_ESP_OK(storage_prewarm_start(wrapped, &pw));
    uint32_t last_erases = 0;
    unsigned stable_ticks = 0;
    for (unsigned i = 0; i < 150U; ++i) {
        vTaskDelay(pdMS_TO_TICKS(10));
        const uint32_t er = atomic_load_explicit(&st.erase_count, memory_order_relaxed);
        const uint32_t sy = atomic_load_explicit(&st.sync_count, memory_order_relaxed);
        if (er > 0U && er == last_erases && sy > 0U) {
            if (++stable_ticks >= 5U) {
                break;
            }
        } else {
            last_erases = er;
            stable_ticks = 0;
        }
    }
    storage_prewarm_stop(&pw);
    TEST_ASSERT_TRUE(atomic_load_explicit(&st.erase_count, memory_order_relaxed) >= 8U);
    TEST_ASSERT_TRUE(atomic_load_explicit(&st.sync_count, memory_order_relaxed) > 0U);

    char keep_buf[sizeof(keep_msg)] = {0};
    keep = fopen(RAM_LFS_MOUNT "/keep.txt", "rb");
    TEST_ASSERT_NOT_NULL(keep);
    TEST_ASSERT_EQUAL_size_t(sizeof(keep_msg) - 1U, fread(keep_buf, 1, sizeof(keep_msg) - 1U, keep));
    TEST_ASSERT_EQUAL(0, fclose(keep));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(keep_msg, keep_buf, sizeof(keep_msg) - 1U);
    TEST_ESP_OK(esp_vfs_littlefs_unregister_blockdev(wrapped));
    TEST_ASSERT_NULL(wrapped);

    /* Foreground write immediately after prewarm start must not stall, and TRIM must resume when idle. */
    TEST_ESP_OK(storage_blockdev_wrap(&bdl, RAM_LFS_BLOCK_SIZE * 4U, &wrapped));
    TEST_ESP_OK(esp_vfs_littlefs_register(&remount_conf));
    ghost = fopen(RAM_LFS_MOUNT "/ghost2.bin", "wb");
    TEST_ASSERT_NOT_NULL(ghost);
    for (unsigned i = 0; i < ghost_chunks; ++i) {
        TEST_ASSERT_EQUAL_size_t(sizeof(payload), fwrite(payload, 1, sizeof(payload), ghost));
    }
    TEST_ASSERT_EQUAL(0, fclose(ghost));
    TEST_ASSERT_EQUAL(0, unlink(RAM_LFS_MOUNT "/ghost2.bin"));
    TEST_ESP_OK(esp_vfs_littlefs_unregister_blockdev(wrapped));
    TEST_ASSERT_NULL(wrapped);

    atomic_store_explicit(&st.erase_count, 0U, memory_order_relaxed);
    atomic_store_explicit(&st.sync_count, 0U, memory_order_relaxed);
    TEST_ESP_OK(storage_blockdev_wrap(&bdl, RAM_LFS_BLOCK_SIZE * 4U, &wrapped));
    TEST_ESP_OK(esp_vfs_littlefs_register(&remount_conf));
    TEST_ESP_OK(storage_prewarm_start(wrapped, &pw));
    bool fg_write_ok = false;
    FILE *fg = fopen(RAM_LFS_MOUNT "/fg.txt", "wb");
    if (fg) {
        size_t written = fwrite(keep_msg, 1, sizeof(keep_msg) - 1U, fg);
        if (fclose(fg) == 0 && written == sizeof(keep_msg) - 1U) {
            fg_write_ok = true;
        }
    }
    last_erases = 0;
    stable_ticks = 0;
    for (unsigned i = 0; i < 200U; ++i) {
        vTaskDelay(pdMS_TO_TICKS(10));
        const uint32_t er = atomic_load_explicit(&st.erase_count, memory_order_relaxed);
        const uint32_t sy = atomic_load_explicit(&st.sync_count, memory_order_relaxed);
        if (er >= 8U && er == last_erases && sy > 0U) {
            if (++stable_ticks >= 5U) {
                break;
            }
        } else {
            last_erases = er;
            stable_ticks = 0;
        }
    }
    const uint32_t resumed_erases = atomic_load_explicit(&st.erase_count, memory_order_relaxed);
    const uint32_t resumed_syncs = atomic_load_explicit(&st.sync_count, memory_order_relaxed);

    /* Creating a brand-new file with mtime enabled must not trigger idle background TRIM. */
    uint32_t new_file_erases = UINT32_MAX;
    bool rt_unlink_ok = false;
    atomic_store_explicit(&st.erase_count, 0U, memory_order_relaxed);
    atomic_store_explicit(&st.sync_count, 0U, memory_order_relaxed);
    FILE *rtu = fopen(RAM_LFS_MOUNT "/rt_unlink.bin", "wb");
    if (rtu) {
        bool wrote = true;
        for (unsigned i = 0; i < ghost_chunks; ++i) {
            if (fwrite(payload, 1, sizeof(payload), rtu) != sizeof(payload)) {
                wrote = false;
                break;
            }
        }
        if (fclose(rtu) == 0 && wrote) {
            vTaskDelay(pdMS_TO_TICKS(450));
            new_file_erases = atomic_load_explicit(&st.erase_count, memory_order_relaxed);
            atomic_store_explicit(&st.erase_count, 0U, memory_order_relaxed);
            atomic_store_explicit(&st.sync_count, 0U, memory_order_relaxed);
            rt_unlink_ok = (unlink(RAM_LFS_MOUNT "/rt_unlink.bin") == 0);
        }
    }
    last_erases = 0;
    stable_ticks = 0;
    for (unsigned i = 0; i < 200U && rt_unlink_ok; ++i) {
        vTaskDelay(pdMS_TO_TICKS(10));
        const uint32_t er = atomic_load_explicit(&st.erase_count, memory_order_relaxed);
        const uint32_t sy = atomic_load_explicit(&st.sync_count, memory_order_relaxed);
        if (er >= 8U && er == last_erases && sy > 0U) {
            if (++stable_ticks >= 5U) {
                break;
            }
        } else {
            last_erases = er;
            stable_ticks = 0;
        }
    }
    const uint32_t unlink_erases = atomic_load_explicit(&st.erase_count, memory_order_relaxed);
    const uint32_t unlink_syncs = atomic_load_explicit(&st.sync_count, memory_order_relaxed);

    /* Runtime O_TRUNC overwrite without remounting must also re-trigger idle background TRIM. */
    bool rt_trunc_ok = false;
    FILE *rtt = fopen(RAM_LFS_MOUNT "/rt_trunc.bin", "wb");
    if (rtt) {
        bool wrote = true;
        for (unsigned i = 0; i < ghost_chunks; ++i) {
            if (fwrite(payload, 1, sizeof(payload), rtt) != sizeof(payload)) {
                wrote = false;
                break;
            }
        }
        if (fclose(rtt) == 0 && wrote) {
            atomic_store_explicit(&st.erase_count, 0U, memory_order_relaxed);
            atomic_store_explicit(&st.sync_count, 0U, memory_order_relaxed);
            rtt = fopen(RAM_LFS_MOUNT "/rt_trunc.bin", "wb");
            if (rtt) {
                size_t written = fwrite(keep_msg, 1, sizeof(keep_msg) - 1U, rtt);
                if (fclose(rtt) == 0 && written == sizeof(keep_msg) - 1U) {
                    rt_trunc_ok = true;
                }
            }
        }
    }
    last_erases = 0;
    stable_ticks = 0;
    for (unsigned i = 0; i < 200U && rt_trunc_ok; ++i) {
        vTaskDelay(pdMS_TO_TICKS(10));
        const uint32_t er = atomic_load_explicit(&st.erase_count, memory_order_relaxed);
        const uint32_t sy = atomic_load_explicit(&st.sync_count, memory_order_relaxed);
        if (er >= 7U && er == last_erases && sy > 0U) {
            if (++stable_ticks >= 5U) {
                break;
            }
        } else {
            last_erases = er;
            stable_ticks = 0;
        }
    }
    const uint32_t trunc_erases = atomic_load_explicit(&st.erase_count, memory_order_relaxed);
    const uint32_t trunc_syncs = atomic_load_explicit(&st.sync_count, memory_order_relaxed);

    /* Always stop prewarm before asserting so background task cannot outlive stack locals. */
    storage_prewarm_stop(&pw);
    TEST_ASSERT_TRUE(fg_write_ok);
    TEST_ASSERT_TRUE(resumed_erases >= 8U);
    TEST_ASSERT_TRUE(resumed_syncs > 0U);
    TEST_ASSERT_EQUAL_UINT32(0U, new_file_erases);
    TEST_ASSERT_TRUE(rt_unlink_ok);
    TEST_ASSERT_TRUE(unlink_erases >= 8U);
    TEST_ASSERT_TRUE(unlink_syncs > 0U);
    TEST_ASSERT_TRUE(rt_trunc_ok);
    TEST_ASSERT_TRUE(trunc_erases >= 7U);
    TEST_ASSERT_TRUE(trunc_syncs > 0U);

    memset(keep_buf, 0, sizeof(keep_buf));
    fg = fopen(RAM_LFS_MOUNT "/fg.txt", "rb");
    TEST_ASSERT_NOT_NULL(fg);
    TEST_ASSERT_EQUAL_size_t(sizeof(keep_msg) - 1U, fread(keep_buf, 1, sizeof(keep_msg) - 1U, fg));
    TEST_ASSERT_EQUAL(0, fclose(fg));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(keep_msg, keep_buf, sizeof(keep_msg) - 1U);

    memset(keep_buf, 0, sizeof(keep_buf));
    rtt = fopen(RAM_LFS_MOUNT "/rt_trunc.bin", "rb");
    TEST_ASSERT_NOT_NULL(rtt);
    TEST_ASSERT_EQUAL_size_t(sizeof(keep_msg) - 1U, fread(keep_buf, 1, sizeof(keep_msg) - 1U, rtt));
    TEST_ASSERT_EQUAL(0, fclose(rtt));
    TEST_ASSERT_EQUAL_UINT8_ARRAY(keep_msg, keep_buf, sizeof(keep_msg) - 1U);

    TEST_ESP_OK(esp_vfs_littlefs_unregister_blockdev(wrapped));
    TEST_ASSERT_NULL(wrapped);

    free(backing);
    backing = NULL;
}
