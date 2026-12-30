/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "cal_recorder.h"

#include <ctype.h>
#include <dirent.h>
#include <errno.h>
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#include "cal_gauge.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mosaico_nand_storage.h"

#define CAL_CUTOFF_CONSECUTIVE_HITS 3
#define CAL_CHARGE_STOP_MA          0
#define CAL_CHARGE_CONSECUTIVE_HITS 3
#define CAL_READ_ERR_MAX            5
#define CAL_PATH_MAX                128
#define CAL_LINE_MAX                192
#define CAL_DOD_POINTS              11

static const char *TAG = "cal_recorder";
static bool s_mounted;

static bool is_safe_filename(const char *name)
{
    if (!name || name[0] == '\0' || name[0] == '.') {
        return false;
    }
    for (const char *p = name; *p; ++p) {
        if (*p == '/' || *p == '\\') {
            return false;
        }
    }
    return true;
}

static bool has_csv_ext(const char *name)
{
    size_t len = strlen(name);
    return len > 4 && strcmp(name + len - 4, ".csv") == 0;
}

static esp_err_t build_file_path(const char *filename, char *path, size_t path_size)
{
    ESP_RETURN_ON_FALSE(is_safe_filename(filename), ESP_ERR_INVALID_ARG, TAG, "invalid filename");
    int written = snprintf(path, path_size, "%s/%s", CAL_LOG_DIR, filename);
    ESP_RETURN_ON_FALSE(written > 0 && (size_t)written < path_size, ESP_ERR_INVALID_SIZE, TAG, "path too long");
    return ESP_OK;
}

static esp_err_t ensure_log_dir(void)
{
    if (mkdir(CAL_LOG_DIR, 0755) == 0 || errno == EEXIST) {
        return ESP_OK;
    }
    ESP_LOGE(TAG, "mkdir %s failed: errno=%d", CAL_LOG_DIR, errno);
    return ESP_FAIL;
}

/* Extract the numeric suffix from names like "low_003.csv" or "load_012.csv". */
static int parse_file_seq(const char *name)
{
    const char *underscore = strrchr(name, '_');
    if (!underscore) {
        return -1;
    }
    char *end = NULL;
    long seq = strtol(underscore + 1, &end, 10);
    if (end == underscore + 1 || !end || strcmp(end, ".csv") != 0 || seq < 0 || seq > 99999) {
        return -1;
    }
    return (int)seq;
}

static esp_err_t next_log_filename(cal_discharge_mode_t mode, char *out_name, size_t out_size)
{
    DIR *dir = opendir(CAL_LOG_DIR);
    ESP_RETURN_ON_FALSE(dir != NULL, ESP_FAIL, TAG, "open %s failed", CAL_LOG_DIR);

    int max_seq = 0;
    struct dirent *ent = NULL;
    while ((ent = readdir(dir)) != NULL) {
        if (!has_csv_ext(ent->d_name)) {
            continue;
        }
        int seq = parse_file_seq(ent->d_name);
        if (seq > max_seq) {
            max_seq = seq;
        }
    }
    closedir(dir);
    dir = NULL;

    const char *prefix = (mode == CAL_MODE_DISPLAY_LOAD) ? "load" : "low";
    int written = snprintf(out_name, out_size, "%s_%03d.csv", prefix, max_seq + 1);
    ESP_RETURN_ON_FALSE(written > 0 && (size_t)written < out_size, ESP_ERR_INVALID_SIZE, TAG, "filename too long");
    return ESP_OK;
}

/* Read one full line; discard trailing bytes if a line exceeds buf_size - 1. */
static bool read_full_line(FILE *fp, char *buf, size_t buf_size)
{
    if (!fgets(buf, (int)buf_size, fp)) {
        return false;
    }
    const size_t len = strlen(buf);
    if (len > 0 && buf[len - 1] != '\n') {
        int ch;
        while ((ch = fgetc(fp)) != EOF && ch != '\n') {
        }
    }
    return true;
}

static bool parse_csv_row(const char *line, int32_t *elapsed_s, int32_t *voltage_mv,
                          int32_t *current_ma, int32_t *avg_current_ma, float *temp_c)
{
    if (!line || line[0] == '\0' || line[0] == '#' || !isdigit((unsigned char)line[0])) {
        return false;
    }
    int parsed = sscanf(line, "%" SCNd32 ",%" SCNd32 ",%" SCNd32 ",%" SCNd32 ",%f",
                        elapsed_s, voltage_mv, current_ma, avg_current_ma, temp_c);
    if (parsed != 5) {
        return false;
    }
    return *voltage_mv > 0 && *voltage_mv <= 6000;
}

static uint16_t clamp_u16(double value)
{
    if (value <= 0.0) {
        return 0;
    }
    if (value >= 65535.0) {
        return 65535;
    }
    return (uint16_t)llround(value);
}

static uint16_t parse_header_cutoff_mv(const char *line)
{
    const char *tag = strstr(line, "cutoff_mv=");
    if (!tag) {
        return 0;
    }
    char *end = NULL;
    long val = strtol(tag + 10, &end, 10);
    if (end == tag + 10 || val < 2500 || val > 4200) {
        return 0;
    }
    return (uint16_t)val;
}

esp_err_t cal_storage_mount(void)
{
    if (s_mounted) {
        return ESP_OK;
    }
    esp_err_t ret = mosaico_nand_storage_mount(NULL);
    if (ret != ESP_OK) {
        mosaico_nand_storage_recoverability_t rec = mosaico_nand_storage_recoverability();
        ESP_LOGE(TAG, "NAND mount failed: %s (recoverability=%d)", esp_err_to_name(ret), (int)rec);
        return ret;
    }
    ret = ensure_log_dir();
    if (ret != ESP_OK) {
        (void)mosaico_nand_storage_unmount();
        return ret;
    }
    s_mounted = true;
    return ESP_OK;
}

esp_err_t cal_storage_unmount(void)
{
    if (!s_mounted) {
        return ESP_OK;
    }
    esp_err_t ret = mosaico_nand_storage_unmount();
    if (ret == ESP_OK) {
        s_mounted = false;
    }
    return ret;
}

esp_err_t cal_storage_format(void)
{
    ESP_RETURN_ON_ERROR(cal_storage_unmount(), TAG, "unmount before format failed");
    esp_err_t ret = mosaico_nand_storage_format(NULL);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "NAND format failed: %s", esp_err_to_name(ret));
        s_mounted = false;
        return ret;
    }
    ret = ensure_log_dir();
    if (ret != ESP_OK) {
        (void)mosaico_nand_storage_unmount();
        s_mounted = false;
        return ret;
    }
    s_mounted = true;
    return ESP_OK;
}

bool cal_storage_is_mounted(void)
{
    return s_mounted;
}

static void wait_until_us(int64_t target_us, bool (*stop_requested)(void))
{
    while (true) {
        if (stop_requested && stop_requested()) {
            return;
        }
        int64_t rem_us = target_us - esp_timer_get_time();
        if (rem_us <= 0) {
            return;
        }
        uint32_t rem_ms = (uint32_t)((rem_us + 999LL) / 1000LL);
        uint32_t slice = rem_ms > 200 ? 200 : rem_ms;
        vTaskDelay(pdMS_TO_TICKS(slice));
    }
}

esp_err_t cal_recorder_run(const cal_record_config_t *cfg, char *out_filename, size_t out_size,
                           cal_stop_reason_t *out_reason)
{
    if (out_reason) {
        *out_reason = CAL_STOP_ERROR;
    }
    ESP_RETURN_ON_FALSE(cfg != NULL, ESP_ERR_INVALID_ARG, TAG, "record config is null");
    ESP_RETURN_ON_FALSE(s_mounted, ESP_ERR_INVALID_STATE, TAG, "NAND storage not mounted");
    ESP_RETURN_ON_FALSE(cfg->interval_ms >= 1000, ESP_ERR_INVALID_ARG, TAG, "interval_ms must be >= 1000");

    char filename[48] = {0};
    char path[CAL_PATH_MAX] = {0};
    ESP_RETURN_ON_ERROR(next_log_filename(cfg->mode, filename, sizeof(filename)), TAG, "allocate filename failed");
    ESP_RETURN_ON_ERROR(build_file_path(filename, path, sizeof(path)), TAG, "build path failed");

    FILE *fp = fopen(path, "w");
    ESP_RETURN_ON_FALSE(fp != NULL, ESP_FAIL, TAG, "open %s failed: errno=%d", path, errno);

    const char *mode_str = (cfg->mode == CAL_MODE_DISPLAY_LOAD) ? "load" : "low";
    int hdr = fprintf(fp, "# model=DHDC-501220-65mAh,mode=%s,cutoff_mv=%u,interval_ms=%" PRIu32 "\n"
                          "ElapsedTime,Voltage,Current,AvgCurrent,Temperature,SOC,RM,FCC,Flags\n",
                      mode_str, cfg->cutoff_mv, cfg->interval_ms);
    if (hdr < 0 || fflush(fp) != 0 || fsync(fileno(fp)) != 0) {
        ESP_LOGE(TAG, "write CSV header to %s failed", path);
        fclose(fp);
        fp = NULL;
        (void)unlink(path);
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "Recording %s (mode=%s cutoff=%u mV interval=%" PRIu32 " ms sync=%" PRIu32 ")",
             path, mode_str, cfg->cutoff_mv, cfg->interval_ms, cfg->sync_every_samples);

    const int64_t interval_us = (int64_t)cfg->interval_ms * 1000LL;
    const int64_t start_us = esp_timer_get_time();
    int64_t next_sample_us = start_us;
    uint32_t sample_count = 0;
    uint32_t unsynced = 0;
    uint32_t cutoff_hits = 0;
    uint32_t charge_hits = 0;
    uint32_t read_errors = 0;
    double discharged_mah = 0.0;
    int64_t prev_sample_us = 0;
    int16_t prev_current_ma = 0;
    bool has_prev = false;
    cal_stop_reason_t reason = CAL_STOP_USER;
    esp_err_t ret = ESP_OK;

    while (true) {
        if (cfg->stop_requested && cfg->stop_requested()) {
            ESP_LOGI(TAG, "Recording stopped by user after %" PRIu32 " samples", sample_count);
            reason = CAL_STOP_USER;
            break;
        }

        const int64_t sample_us = esp_timer_get_time();
        cal_gauge_sample_t s = {0};
        esp_err_t read_ret = cal_gauge_read(&s);

        /* Advance absolute schedule; on overrun, wait a full interval to stay within BQ27220 2 Hz limit. */
        next_sample_us += interval_us;
        const int64_t now_us = esp_timer_get_time();
        if (next_sample_us <= now_us) {
            next_sample_us = now_us + interval_us;
        }

        if (read_ret != ESP_OK) {
            read_errors++;
            ESP_LOGW(TAG, "gauge read error %" PRIu32 "/%d: %s", read_errors, CAL_READ_ERR_MAX, esp_err_to_name(read_ret));
            if (read_errors >= CAL_READ_ERR_MAX) {
                ESP_LOGE(TAG, "aborting capture after %d consecutive gauge errors", CAL_READ_ERR_MAX);
                ret = read_ret;
                reason = CAL_STOP_ERROR;
                break;
            }
            wait_until_us(next_sample_us, cfg->stop_requested);
            continue;
        }
        read_errors = 0;

        /* Drop non-discharging samples and exit cleanly if external 5 V power is plugged in. */
        if (s.current_ma >= CAL_CHARGE_STOP_MA) {
            charge_hits++;
            if (charge_hits >= CAL_CHARGE_CONSECUTIVE_HITS) {
                ESP_LOGI(TAG, "External power detected (I=%d mA >= %d mA), stopping capture",
                         s.current_ma, CAL_CHARGE_STOP_MA);
                reason = CAL_STOP_CHARGING;
                break;
            }
            wait_until_us(next_sample_us, cfg->stop_requested);
            continue;
        }
        charge_hits = 0;

        const int32_t elapsed_s = (int32_t)((sample_us - start_us + 500000LL) / 1000000LL);
        if (has_prev && sample_us > prev_sample_us) {
            const double i0 = prev_current_ma < 0 ? -(double)prev_current_ma : 0.0;
            const double i1 = s.current_ma < 0 ? -(double)s.current_ma : 0.0;
            discharged_mah += 0.5 * (i0 + i1) * ((double)(sample_us - prev_sample_us) / 3.6e9);
        }
        prev_sample_us = sample_us;
        prev_current_ma = s.current_ma;
        has_prev = true;

        int n = fprintf(fp, "%" PRId32 ",%u,%d,%d,%.1f,%u,%u,%u,0x%04X\n",
                        elapsed_s, s.voltage_mv, s.current_ma, s.avg_current_ma,
                        s.temperature_c, s.soc_pct, s.rem_cap_mah, s.fcc_mah, s.battery_status);
        if (n < 0) {
            ESP_LOGE(TAG, "CSV write failed at sample %" PRIu32, sample_count);
            ret = ESP_FAIL;
            reason = CAL_STOP_ERROR;
            break;
        }

        sample_count++;
        unsynced++;

        if (unsynced >= cfg->sync_every_samples) {
            if (fflush(fp) != 0 || fsync(fileno(fp)) != 0) {
                ESP_LOGE(TAG, "NAND fsync failed at sample %" PRIu32, sample_count);
                ret = ESP_FAIL;
                reason = CAL_STOP_ERROR;
                break;
            }
            unsynced = 0;
            ESP_LOGI(TAG, "t=%" PRId32 "s V=%u mV I=%d mA T=%.1f C Q=%.2f mAh (%s)",
                     elapsed_s, s.voltage_mv, s.current_ma, s.temperature_c, discharged_mah, filename);
        }

        if (s.voltage_mv <= cfg->cutoff_mv) {
            cutoff_hits++;
            if (cutoff_hits >= CAL_CUTOFF_CONSECUTIVE_HITS) {
                ESP_LOGI(TAG, "Cutoff reached: V=%u mV <= %u mV (Q=%.2f mAh, %" PRIu32 " samples)",
                         s.voltage_mv, cfg->cutoff_mv, discharged_mah, sample_count);
                reason = CAL_STOP_CUTOFF;
                break;
            }
        } else {
            cutoff_hits = 0;
        }

        wait_until_us(next_sample_us, cfg->stop_requested);
    }

    if (sample_count == 0) {
        fclose(fp);
        fp = NULL;
        (void)unlink(path);
        if (out_filename && out_size > 0) {
            out_filename[0] = '\0';
        }
        if (out_reason) {
            *out_reason = reason;
        }
        return ret;
    }

    if (fflush(fp) != 0 || fsync(fileno(fp)) != 0) {
        ESP_LOGE(TAG, "final fsync for %s failed", path);
        if (ret == ESP_OK) {
            ret = ESP_FAIL;
            reason = CAL_STOP_ERROR;
        }
    }
    fclose(fp);
    fp = NULL;

    if (out_filename && out_size > 0) {
        snprintf(out_filename, out_size, "%s", filename);
    }
    if (out_reason) {
        *out_reason = reason;
    }
    return ret;
}

esp_err_t cal_recorder_list_files(void)
{
    ESP_RETURN_ON_FALSE(s_mounted, ESP_ERR_INVALID_STATE, TAG, "NAND storage not mounted");

    uint64_t total = 0;
    uint64_t used = 0;
    if (mosaico_nand_storage_info(&total, &used) == ESP_OK) {
        printf("\n--- NAND Storage (%s): used=%" PRIu64 " / %" PRIu64 " bytes ---\n", CAL_LOG_DIR, used, total);
    }

    DIR *dir = opendir(CAL_LOG_DIR);
    ESP_RETURN_ON_FALSE(dir != NULL, ESP_FAIL, TAG, "open %s failed", CAL_LOG_DIR);

    uint32_t count = 0;
    struct dirent *ent = NULL;
    while ((ent = readdir(dir)) != NULL) {
        if (!has_csv_ext(ent->d_name)) {
            continue;
        }
        char path[CAL_PATH_MAX] = {0};
        struct stat st = {0};
        if (build_file_path(ent->d_name, path, sizeof(path)) == ESP_OK && stat(path, &st) == 0) {
            printf("  %-18s %8ld bytes\n", ent->d_name, (long)st.st_size);
            count++;
        }
    }
    closedir(dir);
    dir = NULL;

    if (count == 0) {
        printf("  (no calibration CSV files)\n");
    }
    return ESP_OK;
}

esp_err_t cal_recorder_find_latest(char *out_filename, size_t out_size)
{
    ESP_RETURN_ON_FALSE(s_mounted, ESP_ERR_INVALID_STATE, TAG, "NAND storage not mounted");
    ESP_RETURN_ON_FALSE(out_filename != NULL && out_size > 0, ESP_ERR_INVALID_ARG, TAG, "output buffer invalid");

    DIR *dir = opendir(CAL_LOG_DIR);
    ESP_RETURN_ON_FALSE(dir != NULL, ESP_FAIL, TAG, "open %s failed", CAL_LOG_DIR);

    int best_seq = -1;
    char best_name[64] = {0};
    struct dirent *ent = NULL;
    while ((ent = readdir(dir)) != NULL) {
        if (!has_csv_ext(ent->d_name)) {
            continue;
        }
        int seq = parse_file_seq(ent->d_name);
        if (seq > best_seq || (seq == best_seq && strcmp(ent->d_name, best_name) > 0)) {
            int n = snprintf(best_name, sizeof(best_name), "%s", ent->d_name);
            if (n > 0 && (size_t)n < sizeof(best_name)) {
                best_seq = seq;
            }
        }
    }
    closedir(dir);
    dir = NULL;

    if (best_name[0] == '\0') {
        return ESP_ERR_NOT_FOUND;
    }
    int written = snprintf(out_filename, out_size, "%s", best_name);
    ESP_RETURN_ON_FALSE(written > 0 && (size_t)written < out_size, ESP_ERR_INVALID_SIZE, TAG, "filename truncated");
    return ESP_OK;
}

esp_err_t cal_recorder_dump_file(const char *filename, bool gpc_only)
{
    ESP_RETURN_ON_FALSE(s_mounted, ESP_ERR_INVALID_STATE, TAG, "NAND storage not mounted");
    char path[CAL_PATH_MAX] = {0};
    ESP_RETURN_ON_ERROR(build_file_path(filename, path, sizeof(path)), TAG, "invalid filename");

    FILE *fp = fopen(path, "r");
    ESP_RETURN_ON_FALSE(fp != NULL, ESP_ERR_NOT_FOUND, TAG, "open %s failed", path);

    printf("\n=== BEGIN %s (%s) ===\n", filename, gpc_only ? "GPC_4COL" : "FULL_CSV");
    if (gpc_only) {
        printf("ElapsedTime,Voltage,Current,Temperature\n");
    }
    char line[CAL_LINE_MAX];
    while (read_full_line(fp, line, sizeof(line))) {
        if (!gpc_only) {
            fputs(line, stdout);
        } else {
            int32_t t_s = 0, v_mv = 0, i_ma = 0, avg_i_ma = 0;
            float temp_c = 0.0f;
            if (parse_csv_row(line, &t_s, &v_mv, &i_ma, &avg_i_ma, &temp_c)) {
                printf("%" PRId32 ",%" PRId32 ",%" PRId32 ",%.1f\n", t_s, v_mv, i_ma, temp_c);
            }
        }
    }
    printf("=== END %s ===\n", filename);
    fclose(fp);
    fp = NULL;
    return ESP_OK;
}

static uint16_t interpolate_mv(double q0, int32_t v0, double q1, int32_t v1, double q_target)
{
    if (q1 <= q0) {
        return clamp_u16((double)v1);
    }
    double ratio = (q_target - q0) / (q1 - q0);
    if (ratio < 0.0) {
        ratio = 0.0;
    } else if (ratio > 1.0) {
        ratio = 1.0;
    }
    const double v = (double)v0 + ratio * ((double)v1 - (double)v0);
    return clamp_u16(v);
}

esp_err_t cal_recorder_analyze_file(const char *filename)
{
    ESP_RETURN_ON_FALSE(s_mounted, ESP_ERR_INVALID_STATE, TAG, "NAND storage not mounted");
    char path[CAL_PATH_MAX] = {0};
    ESP_RETURN_ON_ERROR(build_file_path(filename, path, sizeof(path)), TAG, "invalid filename");

    FILE *fp = fopen(path, "r");
    ESP_RETURN_ON_FALSE(fp != NULL, ESP_ERR_NOT_FOUND, TAG, "open %s failed", path);

    /* Pass 1: integrate total discharged capacity and compute summary statistics. */
    char line[CAL_LINE_MAX];
    uint32_t rows = 0;
    uint16_t header_cutoff_mv = 0;
    int32_t first_t = 0, last_t = 0, first_v = 0, last_v = 0;
    int32_t prev_t = 0, prev_i = 0, prev_avg_i = 0;
    double q_inst_mah = 0.0;
    double q_avg_mah = 0.0;
    double sum_i_ma = 0.0;
    double sum_temp_c = 0.0;

    while (read_full_line(fp, line, sizeof(line))) {
        if (line[0] == '#' && header_cutoff_mv == 0) {
            header_cutoff_mv = parse_header_cutoff_mv(line);
            continue;
        }
        int32_t t_s = 0, v_mv = 0, i_ma = 0, avg_i_ma = 0;
        float temp_c = 0.0f;
        if (!parse_csv_row(line, &t_s, &v_mv, &i_ma, &avg_i_ma, &temp_c)) {
            continue;
        }
        if (rows == 0) {
            first_t = t_s;
            first_v = v_mv;
        } else if (t_s > prev_t) {
            const double dt_h = (double)(t_s - prev_t) / 3600.0;
            const double i0 = prev_i < 0 ? -(double)prev_i : 0.0;
            const double i1 = i_ma < 0 ? -(double)i_ma : 0.0;
            const double ai0 = prev_avg_i < 0 ? -(double)prev_avg_i : 0.0;
            const double ai1 = avg_i_ma < 0 ? -(double)avg_i_ma : 0.0;
            q_inst_mah += 0.5 * (i0 + i1) * dt_h;
            q_avg_mah += 0.5 * (ai0 + ai1) * dt_h;
        }
        prev_t = t_s;
        prev_i = i_ma;
        prev_avg_i = avg_i_ma;
        last_t = t_s;
        last_v = v_mv;
        sum_i_ma += (double)i_ma;
        sum_temp_c += (double)temp_c;
        rows++;
    }

    if (rows < 2 || q_inst_mah < 0.5) {
        fclose(fp);
        fp = NULL;
        printf("\n[%s] Insufficient discharge data (rows=%" PRIu32 ", Q=%.2f mAh)\n",
               filename, rows, q_inst_mah);
        return ESP_ERR_INVALID_STATE;
    }

    /* Pass 2: interpolate DOD0..DOD100 and EDV2(7%)/EDV1(3%)/EDV0(0%) along the curve. */
    rewind(fp);
    uint16_t dod_mv[CAL_DOD_POINTS] = {0};
    bool dod_done[CAL_DOD_POINTS] = {false};
    uint16_t edv2_mv = clamp_u16((double)last_v);
    uint16_t edv1_mv = clamp_u16((double)last_v);
    const uint16_t edv0_mv = clamp_u16((double)last_v);
    bool edv2_done = false;
    bool edv1_done = false;
    const double q_edv2 = q_inst_mah * 0.93; /* 7% remaining SOC (default Battery Low %). */
    const double q_edv1 = q_inst_mah * 0.97; /* 3% remaining SOC. */

    dod_mv[0] = clamp_u16((double)first_v);
    dod_done[0] = true;
    dod_mv[CAL_DOD_POINTS - 1] = clamp_u16((double)last_v);
    dod_done[CAL_DOD_POINTS - 1] = true;

    double q_cur = 0.0;
    int32_t prev_v = first_v;
    bool first_row = true;
    while (read_full_line(fp, line, sizeof(line))) {
        int32_t t_s = 0, v_mv = 0, i_ma = 0, avg_i_ma = 0;
        float temp_c = 0.0f;
        if (!parse_csv_row(line, &t_s, &v_mv, &i_ma, &avg_i_ma, &temp_c)) {
            continue;
        }
        if (first_row) {
            prev_t = t_s;
            prev_v = v_mv;
            prev_i = i_ma;
            first_row = false;
            continue;
        }
        double q_prev = q_cur;
        if (t_s > prev_t) {
            const double i0 = prev_i < 0 ? -(double)prev_i : 0.0;
            const double i1 = i_ma < 0 ? -(double)i_ma : 0.0;
            q_cur += 0.5 * (i0 + i1) * (double)(t_s - prev_t) / 3600.0;
        }
        for (int k = 1; k < CAL_DOD_POINTS - 1; ++k) {
            if (!dod_done[k]) {
                double q_target = q_inst_mah * ((double)k / 10.0);
                if (q_cur >= q_target) {
                    dod_mv[k] = interpolate_mv(q_prev, prev_v, q_cur, v_mv, q_target);
                    dod_done[k] = true;
                }
            }
        }
        if (!edv2_done && q_cur >= q_edv2) {
            edv2_mv = interpolate_mv(q_prev, prev_v, q_cur, v_mv, q_edv2);
            edv2_done = true;
        }
        if (!edv1_done && q_cur >= q_edv1) {
            edv1_mv = interpolate_mv(q_prev, prev_v, q_cur, v_mv, q_edv1);
            edv1_done = true;
        }
        prev_t = t_s;
        prev_v = v_mv;
        prev_i = i_ma;
    }

    fclose(fp);
    fp = NULL;

    const uint16_t fcc_est = clamp_u16(q_inst_mah);
    const uint16_t near_full_est = fcc_est >= 20 ? clamp_u16((double)fcc_est * 0.08) : 5;
    printf("\n=== Analysis: %s ===\n", filename);
    printf("Samples=%" PRIu32 "  Duration=%" PRId32 " s  StartV=%" PRId32 " mV  EndV=%" PRId32 " mV\n",
           rows, last_t - first_t, first_v, last_v);
    if (header_cutoff_mv > 0 && last_v > (int32_t)header_cutoff_mv + 50) {
        printf("[WARN] Incomplete discharge: EndV=%" PRId32 " mV > cutoff=%u mV; estimates below are partial.\n",
               last_v, header_cutoff_mv);
    }
    printf("AvgCurrent=%.1f mA  AvgTemp=%.1f C\n", sum_i_ma / (double)rows, sum_temp_c / (double)rows);
    printf("Integrated Q (Current)=%.2f mAh  (AvgCurrent)=%.2f mAh\n", q_inst_mah, q_avg_mah);
    printf("Suggested Fixed-EDV (from load run): EDV2(7%%)=%u mV  EDV1(3%%)=%u mV  EDV0(0%%)=%u mV\n",
           edv2_mv, edv1_mv, edv0_mv);
    printf("Loaded terminal DOD voltages (apply dual-rate R_dc IR compensation before filling OCV table):\n");
    printf("    .full_charge_cap = %u,\n", fcc_est);
    printf("    /* .design_cap = <keep cell datasheet rated capacity, e.g. 65>, */\n");
    printf("    .near_full = %u,\n", near_full_est);
    printf("    .EDV0 = %u,\n    .EDV1 = %u,\n    .EDV2 = %u,\n", edv0_mv, edv1_mv, edv2_mv);
    for (int k = 0; k < CAL_DOD_POINTS; ++k) {
        printf("    .DOD%d = %u,\n", k * 10, dod_mv[k]);
    }
    return ESP_OK;
}

esp_err_t cal_recorder_analyze_all(void)
{
    ESP_RETURN_ON_FALSE(s_mounted, ESP_ERR_INVALID_STATE, TAG, "NAND storage not mounted");
    DIR *dir = opendir(CAL_LOG_DIR);
    ESP_RETURN_ON_FALSE(dir != NULL, ESP_FAIL, TAG, "open %s failed", CAL_LOG_DIR);

    uint32_t count = 0;
    struct dirent *ent = NULL;
    while ((ent = readdir(dir)) != NULL) {
        if (!has_csv_ext(ent->d_name)) {
            continue;
        }
        (void)cal_recorder_analyze_file(ent->d_name);
        count++;
    }
    closedir(dir);
    dir = NULL;

    if (count == 0) {
        printf("\n(no CSV files to analyze)\n");
    }
    return ESP_OK;
}

esp_err_t cal_recorder_remove_file(const char *filename)
{
    ESP_RETURN_ON_FALSE(s_mounted, ESP_ERR_INVALID_STATE, TAG, "NAND storage not mounted");
    char path[CAL_PATH_MAX] = {0};
    ESP_RETURN_ON_ERROR(build_file_path(filename, path, sizeof(path)), TAG, "invalid filename");
    if (unlink(path) != 0) {
        ESP_LOGE(TAG, "unlink %s failed: errno=%d", path, errno);
        return ESP_FAIL;
    }
    printf("Removed %s\n", filename);
    return ESP_OK;
}

esp_err_t cal_recorder_clear_all(void)
{
    ESP_RETURN_ON_FALSE(s_mounted, ESP_ERR_INVALID_STATE, TAG, "NAND storage not mounted");
    DIR *dir = opendir(CAL_LOG_DIR);
    ESP_RETURN_ON_FALSE(dir != NULL, ESP_FAIL, TAG, "open %s failed", CAL_LOG_DIR);

    uint32_t removed = 0;
    struct dirent *ent = NULL;
    while ((ent = readdir(dir)) != NULL) {
        if (!has_csv_ext(ent->d_name)) {
            continue;
        }
        char path[CAL_PATH_MAX] = {0};
        if (build_file_path(ent->d_name, path, sizeof(path)) == ESP_OK && unlink(path) == 0) {
            removed++;
        }
    }
    closedir(dir);
    dir = NULL;
    printf("Cleared %" PRIu32 " CSV file(s)\n", removed);
    return ESP_OK;
}
