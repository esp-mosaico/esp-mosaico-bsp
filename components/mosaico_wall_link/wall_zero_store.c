/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */
#include "wall_zero_store.h"

#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "nvs.h"
#include "nvs_flash.h"

#define ZERO_PARTITION "sysmeta"
#define ZERO_NAMESPACE "shared"
#define ZERO_KEY "wall_zero"
#define SHARED_USER_MAX 16U

/* Reject saturated or non-finite readings, including values edited in Vibe Mode. */
static bool valid_zero(const wall_zero_values_t *z)
{
    return fabsf(z->right_y) < 1200.0f && fabsf(z->right_x) < 1200.0f && fabsf(z->left_x) < 1200.0f;
}

bool wall_zero_encode(const wall_zero_values_t *zero, char *text, size_t capacity)
{
    if (!zero || !text || !capacity || !valid_zero(zero)) return false;
    /* Nine significant digits round-trip the measured single-precision means. */
    int n = snprintf(text, capacity, "v1,%.9g,%.9g,%.9g",
                     (double)zero->right_y, (double)zero->right_x, (double)zero->left_x);
    return n > 0 && (size_t)n < capacity;
}

static bool read_axis(const char **p, char delimiter, float *value)
{
    const char *start = *p;
    char *end;
    errno = 0;
    *value = strtof(start, &end);
    if (errno || end == start || *end != delimiter) return false;
    *p = end + 1;
    return true;
}

bool wall_zero_decode(const char *text, wall_zero_values_t *out)
{
    if (!text || !out || strncmp(text, "v1,", 3) != 0) return false;
    const char *p = text + 3;
    /* No whitespace, hexadecimal values, or special floating-point literals. */
    if (p[strspn(p, "0123456789+-.eE,")]) return false;
    wall_zero_values_t z;
    if (!read_axis(&p, ',', &z.right_y) || !read_axis(&p, ',', &z.right_x) ||
        !read_axis(&p, '\0', &z.left_x) || !valid_zero(&z)) return false;
    *out = z;
    return true;
}

static esp_err_t open_shared(nvs_open_mode_t mode, nvs_handle_t *nvs)
{
    /* Other apps and services own this partition too. Never erase or deinit it. */
    esp_err_t err = nvs_flash_init_partition(ZERO_PARTITION);
    if (err != ESP_OK) return err;
    return nvs_open_from_partition(ZERO_PARTITION, ZERO_NAMESPACE, mode, nvs);
}

esp_err_t wall_zero_load(wall_zero_values_t *out)
{
    if (!out) return ESP_ERR_INVALID_ARG;
    nvs_handle_t nvs;
    esp_err_t err = open_shared(NVS_READONLY, &nvs);
    if (err != ESP_OK) return err;
    char text[WALL_ZERO_TEXT_SIZE];
    size_t len = sizeof(text);
    err = nvs_get_str(nvs, ZERO_KEY, text, &len);
    nvs_close(nvs);
    if (err != ESP_OK) return err;
    if (!len || len > sizeof(text) || text[len - 1] != '\0' || strlen(text) + 1 != len ||
        !wall_zero_decode(text, out)) return ESP_ERR_INVALID_RESPONSE;
    return ESP_OK;
}

/* Vibe Mode reserves two additional entries for Wi-Fi. An existing calibration
 * can always be updated, even when all 16 user slots are occupied. */
static esp_err_t check_slot(nvs_handle_t nvs)
{
    size_t len;
    esp_err_t err = nvs_get_str(nvs, ZERO_KEY, NULL, &len);
    if (err != ESP_ERR_NVS_NOT_FOUND) return err;
    nvs_iterator_t it = NULL;
    unsigned used = 0;
    err = nvs_entry_find(ZERO_PARTITION, ZERO_NAMESPACE, NVS_TYPE_STR, &it);
    while (err == ESP_OK) {
        nvs_entry_info_t info;
        err = nvs_entry_info(it, &info);
        if (err != ESP_OK) break;
        if (strcmp(info.key, "wifi_ssid") && strcmp(info.key, "wifi_password")) ++used;
        err = nvs_entry_next(&it);
    }
    nvs_release_iterator(it);
    if (err != ESP_ERR_NVS_NOT_FOUND) return err;
    return used < SHARED_USER_MAX ? ESP_OK : ESP_ERR_NVS_NOT_ENOUGH_SPACE;
}

esp_err_t wall_zero_save(const wall_zero_values_t *zero)
{
    char text[WALL_ZERO_TEXT_SIZE];
    if (!wall_zero_encode(zero, text, sizeof(text))) return ESP_ERR_INVALID_ARG;
    nvs_handle_t nvs;
    esp_err_t err = open_shared(NVS_READWRITE, &nvs);
    if (err != ESP_OK) return err;
    err = check_slot(nvs);
    if (err == ESP_OK) err = nvs_set_str(nvs, ZERO_KEY, text);
    if (err == ESP_OK) err = nvs_commit(nvs);
    nvs_close(nvs);
    return err;
}
