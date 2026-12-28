/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */
#include <dirent.h>
#include <errno.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#include "bsp/nand_flash.h"
#include "esp_heap_caps.h"
#include "esp_nand_blockdev.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mosaico_nand_storage.h"
#include "nand_test_common.h"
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
    while (!done) {
        struct stat st = {0};
        int64_t t0 = esp_timer_get_time();
        TEST_ASSERT_EQUAL(0, stat(TEST_PATH "/meta.json", &st));
        int64_t dt = esp_timer_get_time() - t0;
        if (dt > max_stat_us) max_stat_us = dt;
        TEST_ASSERT_EQUAL_UINT32((uint32_t)(sizeof(meta_text) - 1U), (uint32_t)st.st_size);

        FILE *rf = fopen(TEST_PATH "/meta.json", "rb");
        TEST_ASSERT_NOT_NULL(rf);
        read_all(rf, read_buf, sizeof(meta_text) - 1U);
        TEST_ASSERT_EQUAL(0, fclose(rf));
        TEST_ASSERT_EQUAL_UINT8_ARRAY(meta_text, read_buf, sizeof(meta_text) - 1U);

        done = (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20)) > 0);
    }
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
