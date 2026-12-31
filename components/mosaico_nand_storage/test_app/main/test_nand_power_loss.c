/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 * SPDX-License-Identifier: Apache-2.0
 */
#include <dirent.h>
#include <errno.h>
#include <inttypes.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_rom_serial_output.h"
#include "esp_rom_sys.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "mosaico_nand_storage.h"
#include "nand_private/nand_impl_wrap.h"
#include "nand_test_common.h"
#include "unity.h"

#define PLR_MAGIC 0x504C5241U
#define PLR_WAL_MAGIC 0x57414C31U
#define PLR_CANARY_TAG 0x43414E00U
#define PLR_ATOM_TAG 0x41544F00U
#define PLR_BALLAST_TAG 0x42414C00U
#define PLR_MUT_TAG 0x4D555400U
#define PLR_WAL_TAG 0x57414C00U
#define PLR_CHURN_TAG 0x43485200U
#define PLR_DTREE_TAG 0x44545200U
#define PLR_BGW_TAG 0x42475700U

#define PLR_ATOM_SLOTS 8U
#define PLR_BALLAST_SLOTS 32U
#define PLR_MUT_SLOTS 4U
#define PLR_BGW_SLOTS 4U
#define PLR_CHURN_FILES 4U
#define PLR_CHUNK 2048U
#define PLR_BALLAST_PAYLOAD (512U * 1024U)
#define PLR_MAX_PAYLOAD PLR_BALLAST_PAYLOAD
#define PLR_WAL_MAX_PAYLOAD 8192U
#define PLR_WAL_ROTATE_BYTES (32U * 1024U)
#define PLR_CHURN_PAYLOAD (32U * 1024U)
#define PLR_UART_SETTLE_MS 20U
#define PLR_MAX_ORPHANS 64U
#define PLR_RAW_CLOCK_HZ 80000000U
#define PLR_STALL_US 50000U

static const char *TAG = "nand_plr";

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint32_t slot;
    uint32_t gen;
    uint32_t payload_size;
} plr_header_t;

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint32_t seq;
    uint32_t payload_size;
    uint32_t reserved;
} plr_wal_hdr_t;

typedef struct {
    bool present;
    bool corrupt;
    uint32_t gen;
    uint32_t size;
    uint32_t payload_size;
    uint32_t crc;
    int err;
} plr_file_result_t;

typedef struct {
    char orphan_paths[PLR_MAX_ORPHANS][300];
    size_t orphan_count;
    bool mut_corrupt[PLR_MUT_SLOTS];
    bool mut_valid[PLR_MUT_SLOTS];
    uint32_t mut_payload[PLR_MUT_SLOTS];
    uint32_t max_gen;
    bool wal_present;
    bool wal_torn;
    uint32_t wal_last_seq;
    uint32_t wal_valid_bytes;
    uint32_t wal_file_bytes;
    bool dtree_dirty;
} plr_verify_ctx_t;

typedef struct {
    const char *rel_name;
    const char *full_path;
    uint32_t slot;
    uint32_t payload;
} plr_canary_def_t;

typedef struct {
    uint8_t *actual_buf;
    uint8_t *expected_buf;
    uint8_t *bgw_buf;
    uint8_t *bgw_verify_buf;
    SemaphoreHandle_t reader_paused_sem;
    SemaphoreHandle_t reader_resume_sem;
    SemaphoreHandle_t reader_done_sem;
    SemaphoreHandle_t meta_paused_sem;
    SemaphoreHandle_t meta_resume_sem;
    SemaphoreHandle_t meta_done_sem;
    SemaphoreHandle_t bgw_paused_sem;
    SemaphoreHandle_t bgw_resume_sem;
    SemaphoreHandle_t bgw_done_sem;
    SemaphoreHandle_t stall_done_sem;
    atomic_bool pause_req;
    atomic_bool stall_inhibit;
    atomic_bool stop_req;
    atomic_bool error;
    atomic_uint_fast32_t reads;
    atomic_uint_fast32_t meta_ops;
    atomic_uint_fast32_t bg_writes;
    atomic_uint_fast32_t stalls;
} plr_bg_ctx_t;

static nand_test_raw_t s_raw;

static const char *const s_subdirs[] = {
    "d0", "d1", "d1/sub", "stage", "mut", "logs", "churn", "ballast", "dtree", "bgw",
};

static const plr_canary_def_t s_canaries[] = {
    {"canary_small.bin", "/nand/canary_small.bin", 0U, 3077U},
    {"canary_large.bin", "/nand/canary_large.bin", 1U, 65536U},
    {"d1/sub/canary_deep.bin", "/nand/d1/sub/canary_deep.bin", 2U, 65536U},
};

static const uint32_t s_atom_sizes[] = {127U, 513U, 2047U, 4099U, 16387U, 65536U, 131075U, 262144U};
static const uint32_t s_mut_sizes[] = {257U, 2048U, 4097U, 32768U};
static const uint32_t s_wal_sizes[] = {113U, 509U, 1024U, 2051U, 4096U, 6144U};
static const uint32_t s_bgw_sizes[] = {193U, 1537U, 4099U, 12289U};

static void atom_path(char *buf, size_t len, uint32_t slot)
{
    snprintf(buf, len, slot < 4U ? "/nand/d0/atom_%" PRIu32 ".bin" : "/nand/d1/sub/atom_%" PRIu32 ".bin", slot);
}

static void atom_tmp_path(char *buf, size_t len, uint32_t slot)
{
    snprintf(buf, len, "/nand/stage/atom_%" PRIu32 ".tmp", slot);
}

static void ballast_path(char *buf, size_t len, uint32_t slot)
{
    snprintf(buf, len, "/nand/ballast/b_%02" PRIu32 ".bin", slot);
}

static void ballast_tmp_path(char *buf, size_t len, uint32_t slot)
{
    snprintf(buf, len, "/nand/stage/ballast_%02" PRIu32 ".tmp", slot);
}

static void mut_path(char *buf, size_t len, uint32_t slot)
{
    snprintf(buf, len, "/nand/mut/mut_%" PRIu32 ".bin", slot);
}

static uint32_t plr_seed(uint32_t tag, uint32_t slot, uint32_t gen)
{
    return tag ^ (slot << 20) ^ (gen * 2654435761U);
}

static uint32_t crc32_update(uint32_t crc, const void *data, size_t size)
{
    const uint8_t *bytes = (const uint8_t *)data;
    for (size_t i = 0; i < size; ++i) {
        crc ^= bytes[i];
        for (unsigned bit = 0; bit < 8; ++bit) {
            crc = (crc >> 1) ^ (0xEDB88320U & (0U - (crc & 1U)));
        }
    }
    return crc;
}

static void plr_compute_meta(uint32_t tag, uint32_t slot, uint32_t gen, uint32_t payload_size,
                             uint8_t *buf, uint32_t *out_total_size, uint32_t *out_crc)
{
    const plr_header_t hdr = {
        .magic = PLR_MAGIC,
        .slot = slot,
        .gen = gen,
        .payload_size = payload_size,
    };
    const uint32_t seed = plr_seed(tag, slot, gen);
    uint32_t crc = crc32_update(UINT32_MAX, &hdr, sizeof(hdr));
    for (uint32_t offset = 0; offset < payload_size; offset += PLR_CHUNK) {
        uint32_t chunk = payload_size - offset;
        if (chunk > PLR_CHUNK) chunk = PLR_CHUNK;
        nand_test_fill_random(buf, chunk, seed + offset);
        crc = crc32_update(crc, buf, chunk);
    }
    *out_total_size = (uint32_t)sizeof(hdr) + payload_size + (uint32_t)sizeof(uint32_t);
    *out_crc = ~crc;
}

static void plr_compute_wal_meta(uint32_t seq, uint32_t payload_size, uint8_t *buf,
                                 uint32_t *out_total_size, uint32_t *out_crc)
{
    const plr_wal_hdr_t hdr = {
        .magic = PLR_WAL_MAGIC,
        .seq = seq,
        .payload_size = payload_size,
        .reserved = 0U,
    };
    const uint32_t seed = plr_seed(PLR_WAL_TAG, 0U, seq);
    uint32_t crc = crc32_update(UINT32_MAX, &hdr, sizeof(hdr));
    for (uint32_t offset = 0; offset < payload_size; offset += PLR_CHUNK) {
        uint32_t chunk = payload_size - offset;
        if (chunk > PLR_CHUNK) chunk = PLR_CHUNK;
        nand_test_fill_random(buf, chunk, seed + offset);
        crc = crc32_update(crc, buf, chunk);
    }
    *out_total_size = (uint32_t)sizeof(hdr) + payload_size + (uint32_t)sizeof(uint32_t);
    *out_crc = ~crc;
}

static bool plr_write_file_body(const char *path, uint32_t tag, uint32_t slot, uint32_t gen,
                                uint32_t payload_size, uint8_t *buf, uint32_t expected_crc)
{
    FILE *file = fopen(path, "wb");
    if (!file) {
        ESP_LOGE(TAG, "fopen write failed: %s errno=%d", path, errno);
        return false;
    }
    const plr_header_t hdr = {
        .magic = PLR_MAGIC,
        .slot = slot,
        .gen = gen,
        .payload_size = payload_size,
    };
    bool ok = fwrite(&hdr, 1, sizeof(hdr), file) == sizeof(hdr);
    const uint32_t seed = plr_seed(tag, slot, gen);
    for (uint32_t offset = 0; ok && offset < payload_size; offset += PLR_CHUNK) {
        uint32_t chunk = payload_size - offset;
        if (chunk > PLR_CHUNK) chunk = PLR_CHUNK;
        nand_test_fill_random(buf, chunk, seed + offset);
        ok = fwrite(buf, 1, chunk, file) == chunk;
    }
    if (ok) ok = fwrite(&expected_crc, 1, sizeof(expected_crc), file) == sizeof(expected_crc);
    if (ok) ok = (fflush(file) == 0);
    if (ok) ok = (fsync(fileno(file)) == 0);
    if (fclose(file) != 0) ok = false;
    return ok;
}

static bool write_payload_range(FILE *file, uint32_t seed, uint32_t payload_size,
                                uint32_t start, uint32_t end, uint8_t *buf)
{
    for (uint32_t offset = 0; offset < payload_size; offset += PLR_CHUNK) {
        uint32_t chunk = payload_size - offset;
        if (chunk > PLR_CHUNK) chunk = PLR_CHUNK;
        uint32_t seg_start = offset > start ? offset : start;
        uint32_t seg_end = (offset + chunk) < end ? (offset + chunk) : end;
        if (seg_start >= seg_end) continue;
        nand_test_fill_random(buf, chunk, seed + offset);
        size_t len = seg_end - seg_start;
        if (fwrite(buf + (seg_start - offset), 1, len, file) != len) return false;
    }
    return true;
}

/* Overwrite an existing MUT file in-place out-of-order without truncation to stress CTZ updates. */
static bool plr_patch_file_inplace(const char *path, uint32_t slot, uint32_t gen,
                                   uint32_t payload_size, uint32_t split, uint8_t *buf, uint32_t expected_crc)
{
    FILE *file = fopen(path, "r+b");
    if (!file) {
        ESP_LOGE(TAG, "fopen r+b failed: %s errno=%d", path, errno);
        return false;
    }
    const plr_header_t hdr = {
        .magic = PLR_MAGIC,
        .slot = slot,
        .gen = gen,
        .payload_size = payload_size,
    };
    const uint32_t seed = plr_seed(PLR_MUT_TAG, slot, gen);
    bool ok = fseek(file, (long)(sizeof(hdr) + split), SEEK_SET) == 0;
    if (ok) ok = write_payload_range(file, seed, payload_size, split, payload_size, buf);
    if (ok) ok = fseek(file, 0, SEEK_SET) == 0;
    if (ok) ok = fwrite(&hdr, 1, sizeof(hdr), file) == sizeof(hdr);
    if (ok) ok = write_payload_range(file, seed, payload_size, 0U, split, buf);
    if (ok) ok = fseek(file, (long)(sizeof(hdr) + payload_size), SEEK_SET) == 0;
    if (ok) ok = fwrite(&expected_crc, 1, sizeof(expected_crc), file) == sizeof(expected_crc);
    if (ok) ok = (fflush(file) == 0);
    if (ok) ok = (fsync(fileno(file)) == 0);
    if (fclose(file) != 0) ok = false;
    return ok;
}

/* Split-flush appends flush header + first half before writing the tail to widen torn-tail exposure. */
static bool plr_append_wal_record(const char *path, const char *mode, uint32_t seq,
                                  uint32_t payload_size, uint8_t *buf, uint32_t expected_crc, bool split_flush)
{
    FILE *file = fopen(path, mode);
    if (!file) {
        ESP_LOGE(TAG, "fopen wal failed: %s errno=%d", path, errno);
        return false;
    }
    const plr_wal_hdr_t hdr = {
        .magic = PLR_WAL_MAGIC,
        .seq = seq,
        .payload_size = payload_size,
        .reserved = 0U,
    };
    bool ok = fwrite(&hdr, 1, sizeof(hdr), file) == sizeof(hdr);
    const uint32_t seed = plr_seed(PLR_WAL_TAG, 0U, seq);
    const uint32_t split = payload_size / 2U;
    bool flushed_mid = false;

    for (uint32_t offset = 0; ok && offset < payload_size; offset += PLR_CHUNK) {
        uint32_t chunk = payload_size - offset;
        if (chunk > PLR_CHUNK) chunk = PLR_CHUNK;
        nand_test_fill_random(buf, chunk, seed + offset);
        if (split_flush && !flushed_mid && offset + chunk > split) {
            uint32_t first = split - offset;
            if (first > 0) ok = fwrite(buf, 1, first, file) == first;
            if (ok) ok = (fflush(file) == 0);
            if (ok) ok = (fsync(fileno(file)) == 0);
            flushed_mid = true;
            if (ok) vTaskDelay(pdMS_TO_TICKS(15));
            if (ok && chunk > first) ok = fwrite(buf + first, 1, chunk - first, file) == (chunk - first);
        } else {
            ok = fwrite(buf, 1, chunk, file) == chunk;
        }
    }
    if (ok) ok = fwrite(&expected_crc, 1, sizeof(expected_crc), file) == sizeof(expected_crc);
    if (ok) ok = (fflush(file) == 0);
    if (ok) ok = (fsync(fileno(file)) == 0);
    if (fclose(file) != 0) ok = false;
    return ok;
}

static void plr_verify_file_mode(const char *path, uint32_t tag, uint32_t slot, bool full_check,
                                 uint8_t *actual_buf, uint8_t *expected_buf, plr_file_result_t *res)
{
    memset(res, 0, sizeof(*res));
    struct stat st;
    if (stat(path, &st) != 0) {
        if (errno == ENOENT) return;
        res->present = true;
        res->corrupt = true;
        res->err = errno;
        return;
    }
    res->present = true;
    res->size = (uint32_t)st.st_size;

    FILE *file = fopen(path, "rb");
    if (!file) {
        res->corrupt = true;
        res->err = errno;
        return;
    }

    plr_header_t hdr = {0};
    if (fread(&hdr, 1, sizeof(hdr), file) != sizeof(hdr)) {
        res->corrupt = true;
        res->err = ferror(file) ? errno : EIO;
        fclose(file);
        return;
    }
    if (hdr.magic != PLR_MAGIC || hdr.slot != slot || hdr.gen == 0 ||
        hdr.payload_size == 0 || hdr.payload_size > PLR_MAX_PAYLOAD) {
        res->corrupt = true;
        res->gen = (hdr.magic == PLR_MAGIC) ? hdr.gen : 0;
        res->err = EINVAL;
        fclose(file);
        return;
    }
    res->gen = hdr.gen;
    const uint64_t expected_total = (uint64_t)sizeof(hdr) + hdr.payload_size + sizeof(uint32_t);
    if ((uint64_t)st.st_size != expected_total) {
        res->corrupt = true;
        res->err = EMSGSIZE;
        fclose(file);
        return;
    }

    uint32_t crc = 0;
    if (full_check) {
        const uint32_t seed = plr_seed(tag, slot, hdr.gen);
        crc = crc32_update(UINT32_MAX, &hdr, sizeof(hdr));
        for (uint32_t offset = 0; offset < hdr.payload_size; offset += PLR_CHUNK) {
            uint32_t chunk = hdr.payload_size - offset;
            if (chunk > PLR_CHUNK) chunk = PLR_CHUNK;
            if (fread(actual_buf, 1, chunk, file) != chunk) {
                res->corrupt = true;
                res->err = ferror(file) ? errno : EIO;
                fclose(file);
                return;
            }
            nand_test_fill_random(expected_buf, chunk, seed + offset);
            if (memcmp(actual_buf, expected_buf, chunk) != 0) {
                res->corrupt = true;
                res->err = EILSEQ;
                fclose(file);
                return;
            }
            crc = crc32_update(crc, actual_buf, chunk);
        }
    } else if (fseek(file, (long)(sizeof(hdr) + hdr.payload_size), SEEK_SET) != 0) {
        res->corrupt = true;
        res->err = errno;
        fclose(file);
        return;
    }

    uint32_t file_crc = 0;
    if (fread(&file_crc, 1, sizeof(file_crc), file) != sizeof(file_crc)) {
        res->corrupt = true;
        res->err = ferror(file) ? errno : EIO;
        fclose(file);
        return;
    }
    if (fgetc(file) != EOF || ferror(file)) {
        res->corrupt = true;
        res->err = EMSGSIZE;
        fclose(file);
        return;
    }
    if (fclose(file) != 0) {
        res->corrupt = true;
        res->err = errno;
        return;
    }
    if (full_check && file_crc != ~crc) {
        res->corrupt = true;
        res->err = EBADMSG;
        return;
    }
    res->size = (uint32_t)expected_total;
    res->payload_size = hdr.payload_size;
    res->crc = file_crc;
}

static void plr_verify_file(const char *path, uint32_t tag, uint32_t slot,
                            uint8_t *actual_buf, uint8_t *expected_buf, plr_file_result_t *res)
{
    plr_verify_file_mode(path, tag, slot, true, actual_buf, expected_buf, res);
}

static bool plr_verify_wal(uint8_t *actual_buf, uint8_t *expected_buf, plr_verify_ctx_t *vctx)
{
    struct stat st;
    if (stat("/nand/logs/wal.log", &st) != 0) {
        if (errno == ENOENT) {
            printf("PLR_WAL_STATE present=0 first_seq=0 last_seq=0 count=0 valid_bytes=0 file_bytes=0 torn_tail=0 chain_crc=0x00000000\n");
            return true;
        }
        printf("PLR_WAL_STATE present=1 first_seq=0 last_seq=0 count=0 valid_bytes=0 file_bytes=0 torn_tail=1 chain_crc=0x00000000\n");
        return false;
    }

    vctx->wal_present = true;
    vctx->wal_file_bytes = (uint32_t)st.st_size;
    FILE *file = fopen("/nand/logs/wal.log", "rb");
    if (!file) {
        printf("PLR_WAL_STATE present=1 first_seq=0 last_seq=0 count=0 valid_bytes=0 file_bytes=%" PRIu32 " torn_tail=1 chain_crc=0x00000000\n",
               vctx->wal_file_bytes);
        return false;
    }

    uint32_t first_seq = 0, last_seq = 0, count = 0, valid_bytes = 0, chain_crc = 0;
    bool torn = false;

    for (;;) {
        plr_wal_hdr_t hdr = {0};
        size_t n = fread(&hdr, 1, sizeof(hdr), file);
        if (n == 0 && feof(file) && !ferror(file)) break;
        if (n != sizeof(hdr) || hdr.magic != PLR_WAL_MAGIC || hdr.seq == 0 ||
            hdr.payload_size == 0 || hdr.payload_size > PLR_WAL_MAX_PAYLOAD ||
            (count > 0 && hdr.seq != last_seq + 1U)) {
            torn = true;
            break;
        }

        const uint32_t seed = plr_seed(PLR_WAL_TAG, 0U, hdr.seq);
        uint32_t crc = crc32_update(UINT32_MAX, &hdr, sizeof(hdr));
        bool body_ok = true;
        for (uint32_t offset = 0; offset < hdr.payload_size; offset += PLR_CHUNK) {
            uint32_t chunk = hdr.payload_size - offset;
            if (chunk > PLR_CHUNK) chunk = PLR_CHUNK;
            if (fread(actual_buf, 1, chunk, file) != chunk) {
                body_ok = false;
                break;
            }
            nand_test_fill_random(expected_buf, chunk, seed + offset);
            if (memcmp(actual_buf, expected_buf, chunk) != 0) {
                body_ok = false;
                break;
            }
            crc = crc32_update(crc, actual_buf, chunk);
        }
        if (!body_ok) {
            torn = true;
            break;
        }

        uint32_t rec_crc = 0;
        if (fread(&rec_crc, 1, sizeof(rec_crc), file) != sizeof(rec_crc) || rec_crc != ~crc) {
            torn = true;
            break;
        }

        if (count == 0) first_seq = hdr.seq;
        last_seq = hdr.seq;
        ++count;
        chain_crc = chain_crc * 31U + rec_crc;
        valid_bytes += (uint32_t)sizeof(hdr) + hdr.payload_size + (uint32_t)sizeof(uint32_t);
    }

    fclose(file);
    vctx->wal_torn = torn;
    vctx->wal_valid_bytes = valid_bytes;
    vctx->wal_last_seq = last_seq;
    printf("PLR_WAL_STATE present=1 first_seq=%" PRIu32 " last_seq=%" PRIu32 " count=%" PRIu32
           " valid_bytes=%" PRIu32 " file_bytes=%" PRIu32 " torn_tail=%d chain_crc=0x%08" PRIx32 "\n",
           first_seq, last_seq, count, valid_bytes, vctx->wal_file_bytes, torn ? 1 : 0, chain_crc);
    return true;
}

static bool has_suffix(const char *str, const char *suffix)
{
    size_t len = strlen(str);
    size_t slen = strlen(suffix);
    if (len < slen) return false;
    return memcmp(str + len - slen, suffix, slen) == 0;
}

static bool scan_dir_entries(const char *fs_dir, const char *rel_prefix, plr_verify_ctx_t *vctx,
                             bool collect_orphans, int depth)
{
    if (depth > 3) {
        printf("PLR_VERIFY_FAIL reason=dir_depth path=%s\n", fs_dir);
        return false;
    }
    DIR *dir = opendir(fs_dir);
    if (!dir) {
        printf("PLR_VERIFY_FAIL reason=opendir path=%s errno=%d\n", fs_dir, errno);
        return false;
    }
    struct dirent *ent = NULL;
    while ((ent = readdir(dir)) != NULL) {
        if (strcmp(ent->d_name, ".") == 0 || strcmp(ent->d_name, "..") == 0) continue;
        char rel_path[280];
        char child_full[300];
        if (rel_prefix[0] != '\0') snprintf(rel_path, sizeof(rel_path), "%.48s/%.220s", rel_prefix, ent->d_name);
        else snprintf(rel_path, sizeof(rel_path), "%s", ent->d_name);
        snprintf(child_full, sizeof(child_full), "/nand/%.280s", rel_path);
        printf("PLR_DIR path=%s\n", rel_path);

        if (strcmp(rel_prefix, "dtree") == 0 || strncmp(rel_prefix, "dtree/", 6) == 0) {
            vctx->dtree_dirty = true;
            struct stat st;
            if (stat(child_full, &st) == 0 && S_ISDIR(st.st_mode)) {
                if (!scan_dir_entries(child_full, rel_path, vctx, false, depth + 1)) {
                    closedir(dir);
                    return false;
                }
            }
        } else if (collect_orphans &&
                   ((strcmp(rel_prefix, "stage") == 0 && has_suffix(ent->d_name, ".tmp")) ||
                    strcmp(rel_prefix, "churn") == 0 ||
                    strcmp(rel_prefix, "bgw") == 0)) {
            if (vctx->orphan_count < PLR_MAX_ORPHANS) {
                snprintf(vctx->orphan_paths[vctx->orphan_count], sizeof(vctx->orphan_paths[0]), "%s", child_full);
                ++vctx->orphan_count;
            }
        }
    }
    closedir(dir);
    return true;
}

static bool cleanup_dtree_dir(const char *dir_path, int depth, uint32_t *removed)
{
    if (depth > 4) return false;
    DIR *dir = opendir(dir_path);
    if (!dir) return errno == ENOENT;
    char child[320];
    struct dirent *ent = NULL;
    bool ok = true;
    while (ok && (ent = readdir(dir)) != NULL) {
        if (strcmp(ent->d_name, ".") == 0 || strcmp(ent->d_name, "..") == 0) continue;
        snprintf(child, sizeof(child), "%.240s/%.64s", dir_path, ent->d_name);
        struct stat st;
        if (stat(child, &st) != 0) {
            ok = false;
            break;
        }
        if (S_ISDIR(st.st_mode)) {
            ok = cleanup_dtree_dir(child, depth + 1, removed);
            if (ok && rmdir(child) == 0) ++(*removed);
            else if (ok) ok = false;
        } else {
            if (unlink(child) == 0) ++(*removed);
            else ok = false;
        }
    }
    closedir(dir);
    return ok;
}

static bool plr_verify_volume(uint8_t *actual_buf, uint8_t *expected_buf, plr_verify_ctx_t *vctx, bool full_ballast,
                              const mosaico_nand_storage_config_t *mount_cfg)
{
    memset(vctx, 0, sizeof(*vctx));
    printf("PLR_BOOT reset_reason=%d uptime_ms=%" PRId64 "\n",
           (int)esp_reset_reason(), esp_timer_get_time() / 1000);
    fflush(stdout);

    esp_err_t mnt = mosaico_nand_storage_mount(mount_cfg);
    esp_err_t serr = mosaico_nand_storage_error();
    mosaico_nand_storage_recoverability_t recov = mosaico_nand_storage_recoverability();
    printf("PLR_MOUNT err=0x%x storage_err=0x%x recov=%d\n", (unsigned)mnt, (unsigned)serr, (int)recov);
    fflush(stdout);
    if (mnt != ESP_OK || serr != ESP_OK || recov != MOSAICO_NAND_STORAGE_FORMAT_NOT_NEEDED) {
        printf("PLR_VERIFY_FAIL reason=mount\n");
        fflush(stdout);
        return false;
    }

    char path[64];
    for (size_t i = 0; i < sizeof(s_subdirs) / sizeof(s_subdirs[0]); ++i) {
        struct stat st;
        snprintf(path, sizeof(path), "/nand/%s", s_subdirs[i]);
        if (stat(path, &st) != 0 || !S_ISDIR(st.st_mode)) {
            printf("PLR_VERIFY_FAIL reason=missing_dir path=%s errno=%d\n", s_subdirs[i], errno);
            fflush(stdout);
            return false;
        }
    }

    for (size_t i = 0; i < sizeof(s_canaries) / sizeof(s_canaries[0]); ++i) {
        plr_file_result_t res;
        plr_verify_file(s_canaries[i].full_path, PLR_CANARY_TAG, s_canaries[i].slot, actual_buf, expected_buf, &res);
        uint32_t exp_size = 0, exp_crc = 0;
        plr_compute_meta(PLR_CANARY_TAG, s_canaries[i].slot, 1U, s_canaries[i].payload,
                         expected_buf, &exp_size, &exp_crc);
        bool ok = res.present && !res.corrupt && res.gen == 1U && res.size == exp_size && res.crc == exp_crc;
        printf("PLR_CANARY name=%s ok=%d size=%" PRIu32 " crc=0x%08" PRIx32 "\n",
               s_canaries[i].rel_name, ok ? 1 : 0, res.size, res.crc);
    }

    if (!scan_dir_entries("/nand", "", vctx, false, 0)) return false;
    for (size_t i = 0; i < sizeof(s_subdirs) / sizeof(s_subdirs[0]); ++i) {
        snprintf(path, sizeof(path), "/nand/%s", s_subdirs[i]);
        if (!scan_dir_entries(path, s_subdirs[i], vctx, true, 1)) return false;
    }

    for (uint32_t i = 0; i < PLR_ATOM_SLOTS; ++i) {
        plr_file_result_t res;
        atom_path(path, sizeof(path), i);
        plr_verify_file(path, PLR_ATOM_TAG, i, actual_buf, expected_buf, &res);
        if (res.gen > vctx->max_gen) vctx->max_gen = res.gen;
        printf("PLR_STATE op=ATOM slot=%" PRIu32 " present=%d corrupt=%d gen=%" PRIu32 " size=%" PRIu32 " crc=0x%08" PRIx32 " err=%d\n",
               i, res.present ? 1 : 0, res.corrupt ? 1 : 0, res.gen, res.size, res.crc, res.err);
    }

    uint32_t rot_a = (uint32_t)(esp_random() % PLR_BALLAST_SLOTS);
    uint32_t rot_b = (rot_a + 13U) % PLR_BALLAST_SLOTS;
    for (uint32_t i = 0; i < PLR_BALLAST_SLOTS; ++i) {
        plr_file_result_t res;
        ballast_path(path, sizeof(path), i);
        bool do_full = full_ballast || i == rot_a || i == rot_b;
        plr_verify_file_mode(path, PLR_BALLAST_TAG, i, do_full, actual_buf, expected_buf, &res);
        if (res.gen > vctx->max_gen) vctx->max_gen = res.gen;
        printf("PLR_STATE op=BALLAST slot=%" PRIu32 " present=%d corrupt=%d gen=%" PRIu32 " size=%" PRIu32
               " crc=0x%08" PRIx32 " err=%d checked=%d\n",
               i, res.present ? 1 : 0, res.corrupt ? 1 : 0, res.gen, res.size, res.crc, res.err, do_full ? 1 : 0);
    }

    for (uint32_t i = 0; i < PLR_MUT_SLOTS; ++i) {
        plr_file_result_t res;
        mut_path(path, sizeof(path), i);
        plr_verify_file(path, PLR_MUT_TAG, i, actual_buf, expected_buf, &res);
        if (res.gen > vctx->max_gen) vctx->max_gen = res.gen;
        vctx->mut_corrupt[i] = res.corrupt;
        vctx->mut_valid[i] = res.present && !res.corrupt;
        vctx->mut_payload[i] = res.payload_size;
        printf("PLR_STATE op=MUT slot=%" PRIu32 " present=%d corrupt=%d gen=%" PRIu32 " size=%" PRIu32 " crc=0x%08" PRIx32 " err=%d\n",
               i, res.present ? 1 : 0, res.corrupt ? 1 : 0, res.gen, res.size, res.crc, res.err);
    }

    if (!plr_verify_wal(actual_buf, expected_buf, vctx)) return false;

    uint64_t total = 0, used = 0;
    esp_err_t info_err = mosaico_nand_storage_info(&total, &used);
    printf("PLR_INFO err=0x%x total=%" PRIu64 " used=%" PRIu64 "\n", (unsigned)info_err, total, used);

    serr = mosaico_nand_storage_error();
    recov = mosaico_nand_storage_recoverability();
    printf("PLR_VERIFY_DONE max_gen=%" PRIu32 " storage_err=0x%x recov=%d\n",
           vctx->max_gen, (unsigned)serr, (int)recov);
    fflush(stdout);
    return info_err == ESP_OK && serr == ESP_OK && recov == MOSAICO_NAND_STORAGE_FORMAT_NOT_NEEDED;
}

static bool plr_cleanup_volume(plr_verify_ctx_t *vctx)
{
    uint32_t removed = 0;
    for (size_t i = 0; i < vctx->orphan_count; ++i) {
        if (unlink(vctx->orphan_paths[i]) == 0) ++removed;
    }
    char path[64];
    for (uint32_t i = 0; i < PLR_MUT_SLOTS; ++i) {
        if (vctx->mut_corrupt[i]) {
            mut_path(path, sizeof(path), i);
            if (unlink(path) == 0) {
                ++removed;
                vctx->mut_valid[i] = false;
                vctx->mut_payload[i] = 0U;
            }
        }
    }
    if (vctx->dtree_dirty) {
        if (!cleanup_dtree_dir("/nand/dtree", 0, &removed)) {
            printf("PLR_VERIFY_FAIL reason=dtree_cleanup errno=%d\n", errno);
            fflush(stdout);
            return false;
        }
    }
    if (vctx->wal_present && vctx->wal_torn) {
        if (truncate("/nand/logs/wal.log", (off_t)vctx->wal_valid_bytes) != 0) {
            printf("PLR_VERIFY_FAIL reason=wal_truncate errno=%d\n", errno);
            fflush(stdout);
            return false;
        }
        vctx->wal_file_bytes = vctx->wal_valid_bytes;
        printf("PLR_WAL_TRUNCATED bytes=%" PRIu32 "\n", vctx->wal_valid_bytes);
    }
    printf("PLR_CLEANUP removed=%" PRIu32 "\n", removed);
    fflush(stdout);
    return true;
}

static void plr_reader_task(void *arg)
{
    plr_bg_ctx_t *ctx = arg;
    uint32_t prng = esp_random() ^ 0x52454144U;

    while (!atomic_load(&ctx->stop_req)) {
        if (atomic_load(&ctx->pause_req)) {
            xSemaphoreGive(ctx->reader_paused_sem);
            xSemaphoreTake(ctx->reader_resume_sem, portMAX_DELAY);
            if (atomic_load(&ctx->stop_req)) break;
        }

        prng = prng * 1664525U + 1013904223U;
        const plr_canary_def_t *c = &s_canaries[prng % (sizeof(s_canaries) / sizeof(s_canaries[0]))];
        uint32_t len = 17U + ((prng >> 8) % (PLR_CHUNK - 16U));
        if (len > c->payload) len = c->payload;
        uint32_t max_off = c->payload - len;
        uint32_t off = max_off ? ((prng >> 16) % (max_off + 1U)) : 0U;

        FILE *file = fopen(c->full_path, "rb");
        if (!file) {
            atomic_store(&ctx->error, true);
            printf("PLR_WORKLOAD_ERROR step=CONCURRENT_READ_OPEN path=%s errno=%d\n", c->rel_name, errno);
            fflush(stdout);
            break;
        }
        bool ok = fseek(file, (long)(sizeof(plr_header_t) + off), SEEK_SET) == 0 &&
                  fread(ctx->actual_buf, 1, len, file) == len;
        if (fclose(file) != 0) ok = false;

        if (!ok) {
            atomic_store(&ctx->error, true);
            printf("PLR_WORKLOAD_ERROR step=CONCURRENT_READ_IO path=%s off=%" PRIu32 " len=%" PRIu32 " errno=%d\n",
                   c->rel_name, off, len, errno);
            fflush(stdout);
            break;
        }

        /* Reconstruct expected bytes from the chunk-aligned PRNG stream used at creation. */
        const uint32_t seed = plr_seed(PLR_CANARY_TAG, c->slot, 1U);
        uint32_t chunk_off = (off / PLR_CHUNK) * PLR_CHUNK;
        uint32_t end_off = off + len;
        uint32_t pos = 0;
        while (chunk_off < end_off) {
            uint32_t chunk = c->payload - chunk_off;
            if (chunk > PLR_CHUNK) chunk = PLR_CHUNK;
            nand_test_fill_random(ctx->expected_buf, chunk, seed + chunk_off);
            uint32_t s = off > chunk_off ? off : chunk_off;
            uint32_t e = end_off < (chunk_off + chunk) ? end_off : (chunk_off + chunk);
            uint32_t slice = e - s;
            if (memcmp(ctx->actual_buf + pos, ctx->expected_buf + (s - chunk_off), slice) != 0) {
                atomic_store(&ctx->error, true);
                printf("PLR_WORKLOAD_ERROR step=CONCURRENT_READ_CMP path=%s off=%" PRIu32 " len=%" PRIu32 "\n",
                       c->rel_name, s, slice);
                fflush(stdout);
                break;
            }
            pos += slice;
            chunk_off += PLR_CHUNK;
        }
        if (atomic_load(&ctx->error)) break;

        atomic_fetch_add(&ctx->reads, 1U);
        vTaskDelay(pdMS_TO_TICKS(15));
    }

    xSemaphoreGive(ctx->reader_done_sem);
    vTaskDelete(NULL);
}

static void plr_meta_task(void *arg)
{
    plr_bg_ctx_t *ctx = arg;
    uint32_t iter = 0;
    while (!atomic_load(&ctx->stop_req)) {
        if (atomic_load(&ctx->pause_req)) {
            xSemaphoreGive(ctx->meta_paused_sem);
            xSemaphoreTake(ctx->meta_resume_sem, portMAX_DELAY);
            if (atomic_load(&ctx->stop_req)) break;
        }

        struct stat st;
        if (stat("/nand/d0", &st) != 0 || !S_ISDIR(st.st_mode) ||
            stat("/nand/d1/sub", &st) != 0 || !S_ISDIR(st.st_mode) ||
            stat("/nand/canary_large.bin", &st) != 0 || !S_ISREG(st.st_mode)) {
            atomic_store(&ctx->error, true);
            printf("PLR_WORKLOAD_ERROR step=META_STAT errno=%d\n", errno);
            fflush(stdout);
            break;
        }
        atomic_fetch_add(&ctx->meta_ops, 1U);

        /* Throttle full-volume info scans (~3.9s each) to avoid starving main workload writes. */
        if ((++iter % 80U) == 0U && !atomic_load(&ctx->pause_req) && !atomic_load(&ctx->stop_req)) {
            uint64_t t = 0, u = 0;
            esp_err_t err = mosaico_nand_storage_info(&t, &u);
            if (err == ESP_OK) {
                if (t == 0 || u > t) {
                    atomic_store(&ctx->error, true);
                    printf("PLR_WORKLOAD_ERROR step=META_INFO total=%" PRIu64 " used=%" PRIu64 "\n", t, u);
                    fflush(stdout);
                    break;
                }
                atomic_fetch_add(&ctx->meta_ops, 1U);
            } else if (err != ESP_ERR_INVALID_STATE) {
                atomic_store(&ctx->error, true);
                printf("PLR_WORKLOAD_ERROR step=META_INFO err=0x%x\n", (unsigned)err);
                fflush(stdout);
                break;
            }
        }

        vTaskDelay(pdMS_TO_TICKS(30));
    }

    xSemaphoreGive(ctx->meta_done_sem);
    vTaskDelete(NULL);
}

/* Periodically preempt the core with a 50 ms spin to stress READY polling under CPU stalls. */
static void plr_stall_task(void *arg)
{
    plr_bg_ctx_t *ctx = arg;
    uint32_t prng = esp_random() ^ 0x5354414CU;
    while (!atomic_load(&ctx->stop_req)) {
        prng = prng * 1664525U + 1013904223U;
        uint32_t wait_ms = 1200U + (prng % 1000U);
        vTaskDelay(pdMS_TO_TICKS(wait_ms));
        if (atomic_load(&ctx->stop_req)) break;
        if (!atomic_load(&ctx->stall_inhibit)) {
            esp_rom_delay_us(PLR_STALL_US);
            atomic_fetch_add(&ctx->stalls, 1U);
        }
    }
    xSemaphoreGive(ctx->stall_done_sem);
    vTaskDelete(NULL);
}

/* Concurrent writer performing unaligned atomic write, byte verify, and unlink under lock contention. */
static void plr_bg_writer_task(void *arg)
{
    plr_bg_ctx_t *ctx = arg;
    uint32_t prng = esp_random() ^ 0x42475752U;
    uint32_t gen = 1U;
    char tmp_path[64];
    char dst_path[64];

    while (!atomic_load(&ctx->stop_req)) {
        if (atomic_load(&ctx->pause_req)) {
            xSemaphoreGive(ctx->bgw_paused_sem);
            xSemaphoreTake(ctx->bgw_resume_sem, portMAX_DELAY);
            if (atomic_load(&ctx->stop_req)) break;
        }

        prng = prng * 1664525U + 1013904223U;
        uint32_t slot = prng % PLR_BGW_SLOTS;
        uint32_t payload = s_bgw_sizes[(prng >> 8) % (sizeof(s_bgw_sizes) / sizeof(s_bgw_sizes[0]))];
        snprintf(tmp_path, sizeof(tmp_path), "/nand/bgw/w_%" PRIu32 ".tmp", slot);
        snprintf(dst_path, sizeof(dst_path), "/nand/bgw/w_%" PRIu32 ".bin", slot);

        uint32_t sz = 0, crc = 0;
        plr_compute_meta(PLR_BGW_TAG, slot, gen, payload, ctx->bgw_buf, &sz, &crc);
        if (!plr_write_file_body(tmp_path, PLR_BGW_TAG, slot, gen, payload, ctx->bgw_buf, crc) ||
            rename(tmp_path, dst_path) != 0) {
            atomic_store(&ctx->error, true);
            printf("PLR_WORKLOAD_ERROR step=BGW_WRITE slot=%" PRIu32 " errno=%d\n", slot, errno);
            fflush(stdout);
            break;
        }

        plr_file_result_t res;
        plr_verify_file(dst_path, PLR_BGW_TAG, slot, ctx->bgw_buf, ctx->bgw_verify_buf, &res);
        if (!res.present || res.corrupt || res.gen != gen || res.size != sz || res.crc != crc) {
            atomic_store(&ctx->error, true);
            printf("PLR_WORKLOAD_ERROR step=BGW_VERIFY slot=%" PRIu32 " present=%d corrupt=%d gen=%" PRIu32 " err=%d\n",
                   slot, res.present ? 1 : 0, res.corrupt ? 1 : 0, res.gen, res.err);
            fflush(stdout);
            break;
        }

        if ((gen & 1U) == 0U && unlink(dst_path) != 0 && errno != ENOENT) {
            atomic_store(&ctx->error, true);
            printf("PLR_WORKLOAD_ERROR step=BGW_UNLINK slot=%" PRIu32 " errno=%d\n", slot, errno);
            fflush(stdout);
            break;
        }

        atomic_fetch_add(&ctx->bg_writes, 1U);
        ++gen;
        vTaskDelay(pdMS_TO_TICKS(60));
    }

    xSemaphoreGive(ctx->bgw_done_sem);
    vTaskDelete(NULL);
}

static void plr_bg_stop(plr_bg_ctx_t *ctx)
{
    if (!ctx) return;
    atomic_store(&ctx->stop_req, true);
    atomic_store(&ctx->pause_req, false);
    xSemaphoreGive(ctx->reader_resume_sem);
    xSemaphoreGive(ctx->meta_resume_sem);
    xSemaphoreGive(ctx->bgw_resume_sem);
    (void)xSemaphoreTake(ctx->reader_done_sem, pdMS_TO_TICKS(5000));
    (void)xSemaphoreTake(ctx->meta_done_sem, pdMS_TO_TICKS(5000));
    (void)xSemaphoreTake(ctx->bgw_done_sem, pdMS_TO_TICKS(5000));
    (void)xSemaphoreTake(ctx->stall_done_sem, pdMS_TO_TICKS(5000));
    vSemaphoreDelete(ctx->reader_paused_sem);
    vSemaphoreDelete(ctx->reader_resume_sem);
    vSemaphoreDelete(ctx->reader_done_sem);
    vSemaphoreDelete(ctx->meta_paused_sem);
    vSemaphoreDelete(ctx->meta_resume_sem);
    vSemaphoreDelete(ctx->meta_done_sem);
    vSemaphoreDelete(ctx->bgw_paused_sem);
    vSemaphoreDelete(ctx->bgw_resume_sem);
    vSemaphoreDelete(ctx->bgw_done_sem);
    vSemaphoreDelete(ctx->stall_done_sem);
    free(ctx->actual_buf);
    ctx->actual_buf = NULL;
    free(ctx->expected_buf);
    ctx->expected_buf = NULL;
    free(ctx->bgw_buf);
    ctx->bgw_buf = NULL;
    free(ctx->bgw_verify_buf);
    ctx->bgw_verify_buf = NULL;
    free(ctx);
}

static void plr_read_command(char *dst, size_t len)
{
    if (!dst || len == 0) return;
    for (;;) {
        size_t idx = 0;
        for (;;) {
            uint8_t ch = 0;
            if (esp_rom_output_rx_one_char(&ch) != 0) {
                vTaskDelay(pdMS_TO_TICKS(1));
                continue;
            }
            if (ch == '\r' || ch == '\n') {
                dst[idx] = '\0';
                break;
            }
            if (idx < len - 1 && ch >= 0x20 && ch <= 0x7E) {
                dst[idx++] = (char)ch;
            }
        }
        if (idx > 0) return;
    }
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
            if (count++ < 16) printf("PLR_UNCORRECTABLE page=%" PRIu32 "\n", page);
        }
    }
    return count;
}

TEST_CASE("P0 power-loss cycle init", "[nand][reliability][p0][manual][destructive][plr_init]")
{
    uint8_t *buf = heap_caps_malloc(PLR_CHUNK, MALLOC_CAP_8BIT);
    TEST_ASSERT_NOT_NULL(buf);

    TEST_ESP_OK(mosaico_nand_storage_format(NULL));
    TEST_ESP_OK(mosaico_nand_storage_error());
    TEST_ASSERT_EQUAL(MOSAICO_NAND_STORAGE_FORMAT_NOT_NEEDED, mosaico_nand_storage_recoverability());

    char path[64];
    for (size_t i = 0; i < sizeof(s_subdirs) / sizeof(s_subdirs[0]); ++i) {
        snprintf(path, sizeof(path), "/nand/%s", s_subdirs[i]);
        TEST_ASSERT_EQUAL(0, mkdir(path, 0775));
    }

    for (size_t i = 0; i < sizeof(s_canaries) / sizeof(s_canaries[0]); ++i) {
        uint32_t total_size = 0, crc = 0;
        plr_compute_meta(PLR_CANARY_TAG, s_canaries[i].slot, 1U, s_canaries[i].payload, buf, &total_size, &crc);
        TEST_ASSERT_TRUE(plr_write_file_body(s_canaries[i].full_path, PLR_CANARY_TAG, s_canaries[i].slot, 1U,
                                             s_canaries[i].payload, buf, crc));
        printf("PLR_CANARY_INIT name=%s size=%" PRIu32 " crc=0x%08" PRIx32 "\n",
               s_canaries[i].rel_name, total_size, crc);
    }

    for (uint32_t i = 0; i < PLR_ATOM_SLOTS; ++i) {
        uint32_t payload = s_atom_sizes[i % (sizeof(s_atom_sizes) / sizeof(s_atom_sizes[0]))];
        uint32_t total_size = 0, crc = 0;
        plr_compute_meta(PLR_ATOM_TAG, i, 1U, payload, buf, &total_size, &crc);
        atom_path(path, sizeof(path), i);
        TEST_ASSERT_TRUE(plr_write_file_body(path, PLR_ATOM_TAG, i, 1U, payload, buf, crc));
        printf("PLR_COMMIT op=ATOM slot=%" PRIu32 " gen=1 size=%" PRIu32 " crc=0x%08" PRIx32 "\n", i, total_size, crc);
    }

    for (uint32_t i = 0; i < PLR_BALLAST_SLOTS; ++i) {
        uint32_t total_size = 0, crc = 0;
        plr_compute_meta(PLR_BALLAST_TAG, i, 1U, PLR_BALLAST_PAYLOAD, buf, &total_size, &crc);
        ballast_path(path, sizeof(path), i);
        TEST_ASSERT_TRUE(plr_write_file_body(path, PLR_BALLAST_TAG, i, 1U, PLR_BALLAST_PAYLOAD, buf, crc));
        printf("PLR_COMMIT op=BALLAST slot=%" PRIu32 " gen=1 size=%" PRIu32 " crc=0x%08" PRIx32 "\n", i, total_size, crc);
    }

    for (uint32_t i = 0; i < PLR_MUT_SLOTS; ++i) {
        uint32_t payload = s_mut_sizes[i % (sizeof(s_mut_sizes) / sizeof(s_mut_sizes[0]))];
        uint32_t total_size = 0, crc = 0;
        plr_compute_meta(PLR_MUT_TAG, i, 1U, payload, buf, &total_size, &crc);
        mut_path(path, sizeof(path), i);
        TEST_ASSERT_TRUE(plr_write_file_body(path, PLR_MUT_TAG, i, 1U, payload, buf, crc));
        printf("PLR_COMMIT op=MUT slot=%" PRIu32 " gen=1 size=%" PRIu32 " crc=0x%08" PRIx32 "\n", i, total_size, crc);
    }

    uint32_t wal_len = 0, wal_crc = 0;
    plr_compute_wal_meta(1U, s_wal_sizes[0], buf, &wal_len, &wal_crc);
    TEST_ASSERT_TRUE(plr_append_wal_record("/nand/logs/wal.log", "wb", 1U, s_wal_sizes[0], buf, wal_crc, false));
    printf("PLR_COMMIT op=WAL seq=1 offset=0 len=%" PRIu32 " crc=0x%08" PRIx32 "\n", wal_len, wal_crc);

    TEST_ESP_OK(mosaico_nand_storage_error());
    TEST_ASSERT_EQUAL(MOSAICO_NAND_STORAGE_FORMAT_NOT_NEEDED, mosaico_nand_storage_recoverability());

    uint64_t total = 0, used = 0;
    TEST_ESP_OK(mosaico_nand_storage_info(&total, &used));
    TEST_ESP_OK(mosaico_nand_storage_unmount());

    free(buf);
    buf = NULL;
    printf("PLR_INIT_OK total=%" PRIu64 " used=%" PRIu64 "\n", total, used);
    fflush(stdout);
}

static bool run_dtree_cycle(uint32_t seq, uint8_t *buf)
{
    char d_orig[48], d_leaf[64], d_ren[48], f_a[64], f_b[80], f_c[64];
    snprintf(d_orig, sizeof(d_orig), "/nand/dtree/g_%" PRIu32, seq);
    snprintf(d_leaf, sizeof(d_leaf), "/nand/dtree/g_%" PRIu32 "/leaf", seq);
    snprintf(d_ren, sizeof(d_ren), "/nand/dtree/r_%" PRIu32, seq);

    if (mkdir(d_orig, 0775) != 0) return false;
    if (mkdir(d_leaf, 0775) != 0) return false;

    snprintf(f_a, sizeof(f_a), "%s/a.bin", d_orig);
    snprintf(f_b, sizeof(f_b), "%s/b.bin", d_leaf);
    uint32_t sz = 0, crc = 0;
    plr_compute_meta(PLR_DTREE_TAG, 0U, seq, 256U, buf, &sz, &crc);
    if (!plr_write_file_body(f_a, PLR_DTREE_TAG, 0U, seq, 256U, buf, crc)) return false;
    plr_compute_meta(PLR_DTREE_TAG, 1U, seq, 512U, buf, &sz, &crc);
    if (!plr_write_file_body(f_b, PLR_DTREE_TAG, 1U, seq, 512U, buf, crc)) return false;

    if (rename(d_orig, d_ren) != 0) return false;

    snprintf(f_a, sizeof(f_a), "%s/a.bin", d_ren);
    snprintf(d_leaf, sizeof(d_leaf), "%s/leaf", d_ren);
    snprintf(f_b, sizeof(f_b), "%s/b.bin", d_leaf);
    snprintf(f_c, sizeof(f_c), "%s/c.bin", d_ren);
    plr_compute_meta(PLR_DTREE_TAG, 2U, seq, 300U, buf, &sz, &crc);
    if (!plr_write_file_body(f_c, PLR_DTREE_TAG, 2U, seq, 300U, buf, crc)) return false;

    if (unlink(f_c) != 0 || unlink(f_b) != 0 || rmdir(d_leaf) != 0 || unlink(f_a) != 0 || rmdir(d_ren) != 0) {
        return false;
    }
    return true;
}

typedef struct {
    const char *name;
    uint32_t clock_hz;
    spi_nand_flash_io_mode_t io_mode;
    bool poll_short;
    size_t read_cache_bytes;
} plr_fw_profile_t;

static const plr_fw_profile_t s_fw_profiles[] = {
    {"qio80_c128_poll", 80000000U, SPI_NAND_IO_MODE_QIO,  true,  128U * 1024U},
    {"sio20_c0_irq",    20000000U, SPI_NAND_IO_MODE_SIO,  false, 0U},
    {"dout40_c16_poll", 40000000U, SPI_NAND_IO_MODE_DOUT, true,  16U * 1024U},
    {"qout80_c0_irq",   80000000U, SPI_NAND_IO_MODE_QOUT, false, 0U},
};

static void plr_run_session(const mosaico_nand_storage_config_t *mount_cfg)
{
    uint8_t *actual_buf = heap_caps_malloc(PLR_CHUNK, MALLOC_CAP_8BIT);
    uint8_t *expected_buf = heap_caps_malloc(PLR_CHUNK, MALLOC_CAP_8BIT);
    plr_verify_ctx_t *vctx = calloc(1, sizeof(*vctx));
    TEST_ASSERT_NOT_NULL(actual_buf);
    TEST_ASSERT_NOT_NULL(expected_buf);
    TEST_ASSERT_NOT_NULL(vctx);

    bool verified = plr_verify_volume(actual_buf, expected_buf, vctx, false, mount_cfg);

    bool recover_only = false;
    bool rogue_restart = false;
    char cmd[32];
    for (;;) {
        plr_read_command(cmd, sizeof(cmd));
        if (strcmp(cmd, "STOP") == 0) {
            (void)mosaico_nand_storage_unmount();
            free(actual_buf); actual_buf = NULL;
            free(expected_buf); expected_buf = NULL;
            free(vctx); vctx = NULL;
            TEST_ASSERT_TRUE(verified);
            return;
        }
        if (strcmp(cmd, "RECOVER") == 0) {
            recover_only = true;
            break;
        }
        if (strcmp(cmd, "ROGUE_RESTART") == 0) {
            rogue_restart = true;
            break;
        }
        if (strcmp(cmd, "GO") == 0) {
            break;
        }
    }

    if (!verified || !plr_cleanup_volume(vctx)) {
        (void)mosaico_nand_storage_unmount();
        free(actual_buf); actual_buf = NULL;
        free(expected_buf); expected_buf = NULL;
        free(vctx); vctx = NULL;
        TEST_FAIL_MESSAGE("GO/RECOVER failed verification or cleanup");
    }

    if (rogue_restart) {
        TEST_ESP_OK(mosaico_nand_storage_unmount());
        free(actual_buf); actual_buf = NULL;
        free(expected_buf); expected_buf = NULL;
        free(vctx); vctx = NULL;
        printf("PLR_ROGUE_RESTART\n");
        fflush(stdout);
        esp_rom_delay_us(4000);
        TEST_ESP_OK(nand_test_pollute_registers(true, true));
        esp_restart();
        return;
    }

    if (recover_only) {
        TEST_ESP_OK(mosaico_nand_storage_unmount());
        free(actual_buf); actual_buf = NULL;
        free(expected_buf); expected_buf = NULL;
        free(vctx); vctx = NULL;
        printf("PLR_RECOVER_OK\n");
        fflush(stdout);
        return;
    }

    esp_err_t serr = mosaico_nand_storage_error();
    mosaico_nand_storage_recoverability_t recov = mosaico_nand_storage_recoverability();
    uint64_t total = 0, used = 0;
    esp_err_t info_err = mosaico_nand_storage_info(&total, &used);
    if (serr != ESP_OK || recov != MOSAICO_NAND_STORAGE_FORMAT_NOT_NEEDED || info_err != ESP_OK) {
        printf("PLR_VERIFY_FAIL reason=go_state storage_err=0x%x recov=%d info_err=0x%x\n",
               (unsigned)serr, (int)recov, (unsigned)info_err);
        fflush(stdout);
        (void)mosaico_nand_storage_unmount();
        free(actual_buf); actual_buf = NULL;
        free(expected_buf); expected_buf = NULL;
        free(vctx); vctx = NULL;
        TEST_FAIL_MESSAGE("Post-cleanup storage state check failed");
    }
    printf("PLR_GO_OK err=0x%x total=%" PRIu64 " used=%" PRIu64 "\n", (unsigned)info_err, total, used);

    plr_bg_ctx_t *bg = calloc(1, sizeof(*bg));
    TEST_ASSERT_NOT_NULL(bg);
    bg->actual_buf = heap_caps_malloc(PLR_CHUNK, MALLOC_CAP_8BIT);
    bg->expected_buf = heap_caps_malloc(PLR_CHUNK, MALLOC_CAP_8BIT);
    bg->bgw_buf = heap_caps_malloc(PLR_CHUNK, MALLOC_CAP_8BIT);
    bg->bgw_verify_buf = heap_caps_malloc(PLR_CHUNK, MALLOC_CAP_8BIT);
    bg->reader_paused_sem = xSemaphoreCreateBinary();
    bg->reader_resume_sem = xSemaphoreCreateBinary();
    bg->reader_done_sem = xSemaphoreCreateBinary();
    bg->meta_paused_sem = xSemaphoreCreateBinary();
    bg->meta_resume_sem = xSemaphoreCreateBinary();
    bg->meta_done_sem = xSemaphoreCreateBinary();
    bg->bgw_paused_sem = xSemaphoreCreateBinary();
    bg->bgw_resume_sem = xSemaphoreCreateBinary();
    bg->bgw_done_sem = xSemaphoreCreateBinary();
    bg->stall_done_sem = xSemaphoreCreateBinary();
    TEST_ASSERT_NOT_NULL(bg->actual_buf);
    TEST_ASSERT_NOT_NULL(bg->expected_buf);
    TEST_ASSERT_NOT_NULL(bg->bgw_buf);
    TEST_ASSERT_NOT_NULL(bg->bgw_verify_buf);
    TEST_ASSERT_NOT_NULL(bg->reader_paused_sem);
    TEST_ASSERT_NOT_NULL(bg->reader_resume_sem);
    TEST_ASSERT_NOT_NULL(bg->reader_done_sem);
    TEST_ASSERT_NOT_NULL(bg->meta_paused_sem);
    TEST_ASSERT_NOT_NULL(bg->meta_resume_sem);
    TEST_ASSERT_NOT_NULL(bg->meta_done_sem);
    TEST_ASSERT_NOT_NULL(bg->bgw_paused_sem);
    TEST_ASSERT_NOT_NULL(bg->bgw_resume_sem);
    TEST_ASSERT_NOT_NULL(bg->bgw_done_sem);
    TEST_ASSERT_NOT_NULL(bg->stall_done_sem);

    const BaseType_t core = xTaskGetCoreID(NULL);
    UBaseType_t main_prio = uxTaskPriorityGet(NULL);
    TEST_ASSERT_EQUAL(pdPASS, xTaskCreate(plr_reader_task, "plr_reader", 4096, bg, main_prio, NULL));
    TEST_ASSERT_EQUAL(pdPASS, xTaskCreate(plr_meta_task, "plr_meta", 4096, bg, main_prio, NULL));
    TEST_ASSERT_EQUAL(pdPASS, xTaskCreate(plr_bg_writer_task, "plr_bgw", 4096, bg, main_prio, NULL));
    TEST_ASSERT_EQUAL(pdPASS, xTaskCreatePinnedToCore(plr_stall_task, "plr_stall", 2048, bg, main_prio + 1, NULL,
                                                      core == tskNO_AFFINITY ? 0 : core));

    printf("PLR_WORKLOAD_START\n");
    fflush(stdout);

    uint32_t next_gen = vctx->max_gen + 1U;
    uint32_t wal_seq = vctx->wal_last_seq + 1U;
    uint32_t wal_bytes = vctx->wal_file_bytes;
    uint32_t prng = esp_random() ^ (uint32_t)esp_timer_get_time() ^ next_gen ^ wal_seq;
    if (prng == 0) prng = 0x12345678U;
    uint32_t op_seq = 0;
    char path[64];
    char tmp_path[64];

    for (;;) {
        if (atomic_load(&bg->error)) break;

        prng = prng * 1664525U + 1013904223U;
        uint32_t choice = (prng >> 16) % 100U;
        ++op_seq;

        if (choice < 32U) {
            uint32_t gen = next_gen++;
            uint32_t slot = (prng >> 8) % PLR_ATOM_SLOTS;
            uint32_t payload = s_atom_sizes[((prng >> 24) + op_seq) % (sizeof(s_atom_sizes) / sizeof(s_atom_sizes[0]))];
            uint32_t total_size = 0, crc = 0;
            plr_compute_meta(PLR_ATOM_TAG, slot, gen, payload, expected_buf, &total_size, &crc);
            atom_tmp_path(tmp_path, sizeof(tmp_path), slot);
            atom_path(path, sizeof(path), slot);

            printf("PLR_BEGIN op=ATOM slot=%" PRIu32 " gen=%" PRIu32 " size=%" PRIu32 " crc=0x%08" PRIx32 "\n",
                   slot, gen, total_size, crc);
            fflush(stdout);
            vTaskDelay(pdMS_TO_TICKS(PLR_UART_SETTLE_MS));

            bool ok = plr_write_file_body(tmp_path, PLR_ATOM_TAG, slot, gen, payload, expected_buf, crc);
            if (ok && rename(tmp_path, path) != 0) {
                ESP_LOGE(TAG, "rename failed: %s errno=%d", path, errno);
                ok = false;
            }
            if (!ok) {
                printf("PLR_WORKLOAD_ERROR step=ATOM err=%d storage_err=0x%x recov=%d\n",
                       errno, (unsigned)mosaico_nand_storage_error(), (int)mosaico_nand_storage_recoverability());
                fflush(stdout);
                break;
            }
            printf("PLR_COMMIT op=ATOM slot=%" PRIu32 " gen=%" PRIu32 " size=%" PRIu32 " crc=0x%08" PRIx32 "\n",
                   slot, gen, total_size, crc);
            fflush(stdout);
        } else if (choice < 50U) {
            uint32_t gen = next_gen++;
            uint32_t slot = (prng >> 8) % PLR_BALLAST_SLOTS;
            uint32_t total_size = 0, crc = 0;
            plr_compute_meta(PLR_BALLAST_TAG, slot, gen, PLR_BALLAST_PAYLOAD, expected_buf, &total_size, &crc);
            ballast_tmp_path(tmp_path, sizeof(tmp_path), slot);
            ballast_path(path, sizeof(path), slot);

            printf("PLR_BEGIN op=BALLAST slot=%" PRIu32 " gen=%" PRIu32 " size=%" PRIu32 " crc=0x%08" PRIx32 "\n",
                   slot, gen, total_size, crc);
            fflush(stdout);
            vTaskDelay(pdMS_TO_TICKS(PLR_UART_SETTLE_MS));

            bool ok = plr_write_file_body(tmp_path, PLR_BALLAST_TAG, slot, gen, PLR_BALLAST_PAYLOAD, expected_buf, crc);
            if (ok && rename(tmp_path, path) != 0) {
                ESP_LOGE(TAG, "ballast rename failed: %s errno=%d", path, errno);
                ok = false;
            }
            if (!ok) {
                printf("PLR_WORKLOAD_ERROR step=BALLAST err=%d storage_err=0x%x recov=%d\n",
                       errno, (unsigned)mosaico_nand_storage_error(), (int)mosaico_nand_storage_recoverability());
                fflush(stdout);
                break;
            }
            printf("PLR_COMMIT op=BALLAST slot=%" PRIu32 " gen=%" PRIu32 " size=%" PRIu32 " crc=0x%08" PRIx32 "\n",
                   slot, gen, total_size, crc);
            fflush(stdout);
        } else if (choice < 78U) {
            uint32_t seq = wal_seq++;
            uint32_t payload = s_wal_sizes[((prng >> 24) + op_seq) % (sizeof(s_wal_sizes) / sizeof(s_wal_sizes[0]))];
            uint32_t rec_len = 0, rec_crc = 0;
            plr_compute_wal_meta(seq, payload, expected_buf, &rec_len, &rec_crc);

            if (wal_bytes >= PLR_WAL_ROTATE_BYTES) {
                printf("PLR_BEGIN op=WAL_ROT seq=%" PRIu32 " offset=0 len=%" PRIu32 " crc=0x%08" PRIx32 "\n",
                       seq, rec_len, rec_crc);
                fflush(stdout);
                vTaskDelay(pdMS_TO_TICKS(PLR_UART_SETTLE_MS));

                bool ok = plr_append_wal_record("/nand/stage/wal.tmp", "wb", seq, payload, expected_buf, rec_crc, false);
                if (ok && rename("/nand/stage/wal.tmp", "/nand/logs/wal.log") != 0) ok = false;
                if (!ok) {
                    printf("PLR_WORKLOAD_ERROR step=WAL_ROT err=%d storage_err=0x%x recov=%d\n",
                           errno, (unsigned)mosaico_nand_storage_error(), (int)mosaico_nand_storage_recoverability());
                    fflush(stdout);
                    break;
                }
                wal_bytes = rec_len;
                printf("PLR_COMMIT op=WAL_ROT seq=%" PRIu32 " offset=0 len=%" PRIu32 " crc=0x%08" PRIx32 "\n",
                       seq, rec_len, rec_crc);
                fflush(stdout);
            } else {
                printf("PLR_BEGIN op=WAL seq=%" PRIu32 " offset=%" PRIu32 " len=%" PRIu32 " crc=0x%08" PRIx32 "\n",
                       seq, wal_bytes, rec_len, rec_crc);
                fflush(stdout);
                vTaskDelay(pdMS_TO_TICKS(PLR_UART_SETTLE_MS));

                if (!plr_append_wal_record("/nand/logs/wal.log", "ab", seq, payload, expected_buf, rec_crc, true)) {
                    printf("PLR_WORKLOAD_ERROR step=WAL err=%d storage_err=0x%x recov=%d\n",
                           errno, (unsigned)mosaico_nand_storage_error(), (int)mosaico_nand_storage_recoverability());
                    fflush(stdout);
                    break;
                }
                printf("PLR_COMMIT op=WAL seq=%" PRIu32 " offset=%" PRIu32 " len=%" PRIu32 " crc=0x%08" PRIx32 "\n",
                       seq, wal_bytes, rec_len, rec_crc);
                fflush(stdout);
                wal_bytes += rec_len;
            }
        } else {
            uint32_t gen = next_gen++;
            uint32_t slot = (prng >> 8) % PLR_MUT_SLOTS;
            mut_path(path, sizeof(path), slot);
            uint32_t mode = (prng >> 24) % 4U;

            if (mode == 0U) {
                printf("PLR_BEGIN op=MUT_DEL slot=%" PRIu32 " gen=%" PRIu32 " size=0 crc=0x00000000\n", slot, gen);
                fflush(stdout);
                vTaskDelay(pdMS_TO_TICKS(PLR_UART_SETTLE_MS));

                if (unlink(path) != 0 && errno != ENOENT) {
                    printf("PLR_WORKLOAD_ERROR step=MUT_DEL err=%d storage_err=0x%x recov=%d\n",
                           errno, (unsigned)mosaico_nand_storage_error(), (int)mosaico_nand_storage_recoverability());
                    fflush(stdout);
                    break;
                }
                vctx->mut_valid[slot] = false;
                vctx->mut_payload[slot] = 0U;
                printf("PLR_COMMIT op=MUT_DEL slot=%" PRIu32 " gen=%" PRIu32 " size=0 crc=0x00000000\n", slot, gen);
                fflush(stdout);
            } else if (mode == 1U && vctx->mut_valid[slot] && vctx->mut_payload[slot] >= 64U) {
                uint32_t payload = vctx->mut_payload[slot];
                uint32_t split = 1U + ((prng >> 12) % (payload - 1U));
                uint32_t total_size = 0, crc = 0;
                plr_compute_meta(PLR_MUT_TAG, slot, gen, payload, expected_buf, &total_size, &crc);

                printf("PLR_BEGIN op=MUT slot=%" PRIu32 " gen=%" PRIu32 " size=%" PRIu32 " crc=0x%08" PRIx32 "\n",
                       slot, gen, total_size, crc);
                fflush(stdout);
                vTaskDelay(pdMS_TO_TICKS(PLR_UART_SETTLE_MS));

                if (!plr_patch_file_inplace(path, slot, gen, payload, split, expected_buf, crc)) {
                    printf("PLR_WORKLOAD_ERROR step=MUT_PATCH err=%d storage_err=0x%x recov=%d\n",
                           errno, (unsigned)mosaico_nand_storage_error(), (int)mosaico_nand_storage_recoverability());
                    fflush(stdout);
                    break;
                }
                printf("PLR_COMMIT op=MUT slot=%" PRIu32 " gen=%" PRIu32 " size=%" PRIu32 " crc=0x%08" PRIx32 "\n",
                       slot, gen, total_size, crc);
                fflush(stdout);
            } else {
                uint32_t payload = s_mut_sizes[((prng >> 24) + op_seq) % (sizeof(s_mut_sizes) / sizeof(s_mut_sizes[0]))];
                uint32_t total_size = 0, crc = 0;
                plr_compute_meta(PLR_MUT_TAG, slot, gen, payload, expected_buf, &total_size, &crc);

                printf("PLR_BEGIN op=MUT slot=%" PRIu32 " gen=%" PRIu32 " size=%" PRIu32 " crc=0x%08" PRIx32 "\n",
                       slot, gen, total_size, crc);
                fflush(stdout);
                vTaskDelay(pdMS_TO_TICKS(PLR_UART_SETTLE_MS));

                if (!plr_write_file_body(path, PLR_MUT_TAG, slot, gen, payload, expected_buf, crc)) {
                    printf("PLR_WORKLOAD_ERROR step=MUT err=%d storage_err=0x%x recov=%d\n",
                           errno, (unsigned)mosaico_nand_storage_error(), (int)mosaico_nand_storage_recoverability());
                    fflush(stdout);
                    break;
                }
                vctx->mut_valid[slot] = true;
                vctx->mut_payload[slot] = payload;
                printf("PLR_COMMIT op=MUT slot=%" PRIu32 " gen=%" PRIu32 " size=%" PRIu32 " crc=0x%08" PRIx32 "\n",
                       slot, gen, total_size, crc);
                fflush(stdout);
            }
        }

        if ((op_seq % 2U) == 0U) {
            printf("PLR_READER_STATS reads=%" PRIu32 " meta_ops=%" PRIu32 " bg_writes=%" PRIu32 " stalls=%" PRIu32 "\n",
                   (uint32_t)atomic_load(&bg->reads), (uint32_t)atomic_load(&bg->meta_ops),
                   (uint32_t)atomic_load(&bg->bg_writes), (uint32_t)atomic_load(&bg->stalls));
            fflush(stdout);
        }

        if ((op_seq % 4U) == 0U) {
            printf("PLR_PHASE phase=DTREE_START seq=%" PRIu32 "\n", op_seq);
            fflush(stdout);
            if (!run_dtree_cycle(op_seq, expected_buf)) {
                printf("PLR_WORKLOAD_ERROR step=DTREE err=%d storage_err=0x%x recov=%d\n",
                       errno, (unsigned)mosaico_nand_storage_error(), (int)mosaico_nand_storage_recoverability());
                fflush(stdout);
                break;
            }
            printf("PLR_PHASE phase=DTREE_DONE seq=%" PRIu32 "\n", op_seq);
            fflush(stdout);
        }

        if ((op_seq % 5U) == 0U) {
            printf("PLR_PHASE phase=CHURN_START seq=%" PRIu32 "\n", op_seq);
            fflush(stdout);
            bool churn_ok = true;
            for (uint32_t ci = 0; churn_ok && ci < PLR_CHURN_FILES; ++ci) {
                snprintf(path, sizeof(path), "/nand/churn/c_%" PRIu32 ".bin", ci);
                uint32_t c_size = 0, c_crc = 0;
                plr_compute_meta(PLR_CHURN_TAG, ci, op_seq + ci, PLR_CHURN_PAYLOAD, expected_buf, &c_size, &c_crc);
                churn_ok = plr_write_file_body(path, PLR_CHURN_TAG, ci, op_seq + ci, PLR_CHURN_PAYLOAD, expected_buf, c_crc);
            }
            for (uint32_t ci = 0; churn_ok && ci < PLR_CHURN_FILES; ++ci) {
                snprintf(path, sizeof(path), "/nand/churn/c_%" PRIu32 ".bin", ci);
                if (unlink(path) != 0 && errno != ENOENT) churn_ok = false;
            }
            if (!churn_ok) {
                printf("PLR_WORKLOAD_ERROR step=CHURN err=%d storage_err=0x%x recov=%d\n",
                       errno, (unsigned)mosaico_nand_storage_error(), (int)mosaico_nand_storage_recoverability());
                fflush(stdout);
                break;
            }
            printf("PLR_PHASE phase=CHURN_DONE seq=%" PRIu32 "\n", op_seq);
            fflush(stdout);
        }
    }

    plr_bg_stop(bg);
    bg = NULL;
    (void)mosaico_nand_storage_unmount();
    free(actual_buf); actual_buf = NULL;
    free(expected_buf); expected_buf = NULL;
    free(vctx); vctx = NULL;
    TEST_FAIL_MESSAGE("Power-loss workload aborted due to runtime storage error");
}

TEST_CASE("P0 power-loss cycle run", "[nand][reliability][p0][manual][destructive][plr_run]")
{
    plr_run_session(NULL);
}

TEST_CASE("P0 cross-firmware warm-reset cycle run", "[nand][reliability][p0][manual][destructive][plr_fw_run]")
{
    printf("PLR_FW_PROMPT\n");
    fflush(stdout);

    char cmd[48];
    unsigned profile_id = 0;
    unsigned pollute = 0;
    for (;;) {
        plr_read_command(cmd, sizeof(cmd));
        if (strcmp(cmd, "STOP") == 0) return;
        if (sscanf(cmd, "PROFILE %u %u", &profile_id, &pollute) == 2 &&
            profile_id < (sizeof(s_fw_profiles) / sizeof(s_fw_profiles[0]))) {
            break;
        }
    }

    const plr_fw_profile_t *p = &s_fw_profiles[profile_id];
    if (pollute) {
        TEST_ESP_OK(nand_test_pollute_registers(true, true));
    }

    mosaico_nand_storage_config_t cfg = MOSAICO_NAND_STORAGE_DEFAULT_CONFIG();
    cfg.flash.clock_speed_hz = (int)p->clock_hz;
    cfg.flash.io_mode = p->io_mode;
    cfg.flash.poll_short_commands = p->poll_short;
    cfg.read_cache_bytes = p->read_cache_bytes;

    printf("PLR_PROFILE id=%u name=%s clk_mhz=%" PRIu32 " io_mode=%d poll=%d cache_kib=%zu polluted=%u\n",
           profile_id, p->name, p->clock_hz / 1000000U, (int)p->io_mode,
           p->poll_short ? 1 : 0, p->read_cache_bytes / 1024U, pollute ? 1U : 0U);
    fflush(stdout);

    plr_run_session(&cfg);
}

TEST_CASE("P0 power-loss cycle verify", "[nand][reliability][p0][manual][plr_verify]")
{
    uint8_t *actual_buf = heap_caps_malloc(PLR_CHUNK, MALLOC_CAP_8BIT);
    uint8_t *expected_buf = heap_caps_malloc(PLR_CHUNK, MALLOC_CAP_8BIT);
    plr_verify_ctx_t *vctx = calloc(1, sizeof(*vctx));
    TEST_ASSERT_NOT_NULL(actual_buf);
    TEST_ASSERT_NOT_NULL(expected_buf);
    TEST_ASSERT_NOT_NULL(vctx);

    bool verified = plr_verify_volume(actual_buf, expected_buf, vctx, true, NULL);
    if (!verified || !plr_cleanup_volume(vctx)) {
        (void)mosaico_nand_storage_unmount();
        free(actual_buf); actual_buf = NULL;
        free(expected_buf); expected_buf = NULL;
        free(vctx); vctx = NULL;
        TEST_FAIL_MESSAGE("Volume verification failed");
    }

    uint64_t total = 0, used = 0;
    esp_err_t info_err = mosaico_nand_storage_info(&total, &used);
    esp_err_t serr = mosaico_nand_storage_error();
    mosaico_nand_storage_recoverability_t recov = mosaico_nand_storage_recoverability();
    TEST_ESP_OK(mosaico_nand_storage_unmount());

    TEST_ESP_OK(info_err);
    TEST_ESP_OK(serr);
    TEST_ASSERT_EQUAL(MOSAICO_NAND_STORAGE_FORMAT_NOT_NEEDED, recov);
    printf("PLR_STORAGE_VERIFY_OK total=%" PRIu64 " used=%" PRIu64 "\n", total, used);

    TEST_ESP_OK(nand_test_raw_open(&s_raw, PLR_RAW_CLOCK_HZ, SPI_NAND_IO_MODE_QIO, true));
    uint32_t bad_blocks = count_bad_blocks(&s_raw);
    uint32_t uncorrectable = count_uncorrectable_pages(&s_raw, actual_buf);
    nand_test_raw_close(&s_raw);

    free(actual_buf); actual_buf = NULL;
    free(expected_buf); expected_buf = NULL;
    free(vctx); vctx = NULL;

    printf("PLR_HEALTH bad_blocks=%" PRIu32 " uncorrectable_pages=%" PRIu32 "\n", bad_blocks, uncorrectable);
    fflush(stdout);
}
