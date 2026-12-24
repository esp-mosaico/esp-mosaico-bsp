/*
 * SPDX-FileCopyrightText: 2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include "mosaico_peer_link.h"
#include "mosaico_peer_wire.h"
#include "mosaico_peer_link/internal/queue.h"

#include <string.h>
#include "esp_check.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs_flash.h"

static const char *TAG = "mosaico_peer";

_Static_assert(sizeof(peer_wire_message_t) <= ESP_NOW_MAX_DATA_LEN, "peer frame exceeds ESP-NOW limit");

typedef struct {
    uint8_t source_mac[6];
    int8_t rssi;
    mosaico_peer_message_t message;
} peer_rx_item_t;

typedef struct {
    mosaico_queue_t receive_queue;
    mosaico_queue_t diagnostic_queue;
    SemaphoreHandle_t send_lock;
    SemaphoreHandle_t tx_done;
    TaskHandle_t worker_task;
    mosaico_peer_receive_cb_t receive_cb;
    void *user_ctx;
    uint64_t device_id;
    uint32_t boot_id;
    uint32_t network_id;
    uint32_t sequence;
    uint8_t default_copies;
    bool fixed_rate_6m;
    uint32_t pending_tx;
    bool wifi_owned;
    bool netif_owned;
    esp_netif_t *sta_netif;
} peer_link_context_t;

static peer_link_context_t s_link;

/* The guard outlives the queues and mutexes, including callers waiting for send_lock. */
static portMUX_TYPE s_guard = portMUX_INITIALIZER_UNLOCKED;
static enum { LINK_IDLE, LINK_STARTING, LINK_RUNNING, LINK_STOPPING } s_state;
static unsigned s_users;
enum { RX_READY = 1U, RX_STOP = 2U };

static bool link_enter(void)
{
    portENTER_CRITICAL(&s_guard);
    const bool running = s_state == LINK_RUNNING;
    if (running) {
        ++s_users;
    }
    portEXIT_CRITICAL(&s_guard);
    return running;
}

static void link_leave(void)
{
    portENTER_CRITICAL(&s_guard);
    --s_users;
    portEXIT_CRITICAL(&s_guard);
}

static void link_set_idle(void)
{
    memset(&s_link, 0, sizeof(s_link));
    portENTER_CRITICAL(&s_guard);
    s_state = LINK_IDLE;
    portEXIT_CRITICAL(&s_guard);
}

static const uint8_t s_broadcast_mac[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};

static uint64_t device_id_from_mac(const uint8_t mac[6])
{
    uint64_t id = 0;
    for (int i = 0; i < 6; ++i) {
        id = (id << 8) | mac[i];
    }
    return id;
}

static void mac_from_device_id(uint64_t device_id, uint8_t mac[6])
{
    for (int i = 5; i >= 0; --i) {
        mac[i] = (uint8_t)device_id;
        device_id >>= 8;
    }
}

static void configure_peer_rate(const uint8_t mac[6])
{
    if (!s_link.fixed_rate_6m) {
        return;
    }
    esp_now_rate_config_t rate_cfg = {
        .phymode = WIFI_PHY_MODE_11G,
        .rate = WIFI_PHY_RATE_6M,
        .ersu = false,
        .dcm = false,
    };
    const esp_err_t ret = esp_now_set_peer_rate_config(mac, &rate_cfg);
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "set 6 Mbps peer rate failed: %s", esp_err_to_name(ret));
    }
}

static void send_callback(const esp_now_send_info_t *tx_info, esp_now_send_status_t status)
{
    (void)tx_info;
    (void)status;
    if (!link_enter()) {
        return;
    }
    if (__atomic_exchange_n(&s_link.pending_tx, 0, __ATOMIC_ACQ_REL)) {
        xSemaphoreGive(s_link.tx_done);
    }
    link_leave();
}

static esp_err_t ensure_unicast_peer(uint64_t device_id, uint8_t mac[6])
{
    mac_from_device_id(device_id, mac);
    if (esp_now_is_peer_exist(mac)) {
        return ESP_OK;
    }
    esp_now_peer_info_t peer = {
        .channel = 0,
        .ifidx = WIFI_IF_STA,
        .encrypt = false,
    };
    memcpy(peer.peer_addr, mac, sizeof(peer.peer_addr));
    const esp_err_t ret = esp_now_add_peer(&peer);
    if (ret == ESP_OK || ret == ESP_ERR_ESPNOW_EXIST) {
        configure_peer_rate(mac);
        return ESP_OK;
    }
    return ret;
}

static void enqueue_received(
    const esp_now_recv_info_t *info,
    const uint8_t *data,
    int data_len)
{
    if (!info || !info->src_addr) {
        return;
    }
    peer_rx_item_t item = {0};
    if (data_len < 0 || !peer_wire_decode(s_link.network_id, data, (size_t)data_len, &item.message)) {
        ESP_LOGD(TAG, "ignored invalid frame: length=%d", data_len);
        return;
    }
    if (device_id_from_mac(info->src_addr) != item.message.source_id) {
        ESP_LOGW(TAG, "ignored frame with mismatched source identity");
        return;
    }
    memcpy(item.source_mac, info->src_addr, sizeof(item.source_mac));
    item.rssi = info->rx_ctrl ? info->rx_ctrl->rssi : INT8_MIN;
    item.message.rx_us = esp_timer_get_time();
    QueueHandle_t queue = item.message.type == MOSAICO_PEER_MSG_DIAGNOSTIC ?
                          s_link.diagnostic_queue.handle : s_link.receive_queue.handle;
    if (xQueueSend(queue, &item, 0) != pdTRUE) {
        if (item.message.type == MOSAICO_PEER_MSG_DIAGNOSTIC) {
            ESP_LOGD(TAG, "diagnostic queue full: source=%012llx sequence=%lu",
                     (unsigned long long)item.message.source_id,
                     (unsigned long)item.message.sequence);
        } else {
            ESP_LOGW(TAG, "receive queue full: source=%012llx sequence=%lu",
                     (unsigned long long)item.message.source_id,
                     (unsigned long)item.message.sequence);
        }
    } else {
        xTaskNotify(s_link.worker_task, RX_READY, eSetBits);
    }
}

static void receive_callback(const esp_now_recv_info_t *info, const uint8_t *data, int data_len)
{
    if (link_enter()) {
        enqueue_received(info, data, data_len);
        link_leave();
    }
}

static void receive_worker(void *arg)
{
    (void)arg;
    peer_rx_item_t item;
    for (;;) {
        uint32_t events = 0;
        (void)xTaskNotifyWait(0, UINT32_MAX, &events, portMAX_DELAY);
        if (events & RX_STOP) {
            break;
        }
        while (xQueueReceive(s_link.receive_queue.handle, &item, 0) == pdTRUE) {
            s_link.receive_cb(
                item.source_mac, item.rssi, &item.message, s_link.user_ctx);
        }
        if (xQueueReceive(s_link.diagnostic_queue.handle, &item, 0) == pdTRUE) {
            s_link.receive_cb(
                item.source_mac, item.rssi, &item.message, s_link.user_ctx);
        }
        if (uxQueueMessagesWaiting(s_link.diagnostic_queue.handle) != 0) {
            xTaskNotify(xTaskGetCurrentTaskHandle(), RX_READY, eSetBits);
        }
    }
    __atomic_store_n(&s_link.worker_task, NULL, __ATOMIC_RELEASE);
    vTaskDelete(NULL);
}

static esp_err_t start_wifi(uint8_t channel, const char country[3])
{
    esp_err_t ret = nvs_flash_init();
    if (ret != ESP_OK) {
        return ret;
    }
    ret = esp_netif_init();
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        return ret;
    }
    ret = esp_event_loop_create_default();
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        return ret;
    }
    s_link.sta_netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    if (!s_link.sta_netif) {
        s_link.sta_netif = esp_netif_create_default_wifi_sta();
        if (!s_link.sta_netif) {
            return ESP_ERR_NO_MEM;
        }
        s_link.netif_owned = true;
    }

    wifi_init_config_t wifi_config = WIFI_INIT_CONFIG_DEFAULT();
    ret = esp_wifi_init(&wifi_config);
    if (ret == ESP_OK) {
        s_link.wifi_owned = true;
    } else if (ret != ESP_ERR_WIFI_INIT_STATE) {
        return ret;
    }
    ESP_RETURN_ON_ERROR(esp_wifi_set_storage(WIFI_STORAGE_RAM), TAG,
                        "use volatile Wi-Fi configuration failed");
    ESP_RETURN_ON_ERROR(esp_wifi_set_mode(WIFI_MODE_STA), TAG, "set Wi-Fi station mode failed");
    ret = esp_wifi_start();
    if (ret != ESP_OK && ret != ESP_ERR_WIFI_NOT_STOPPED) {
        return ret;
    }
    if (country && country[0]) {
        ESP_RETURN_ON_ERROR(esp_wifi_set_country_code(country, true), TAG,
                            "set Wi-Fi country code failed");
    } else if (channel >= 12) {
        ESP_LOGE(TAG, "channel %u requires an explicit regulatory country code", (unsigned)channel);
        return ESP_ERR_INVALID_ARG;
    }
    return esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE);
}

static esp_err_t verify_existing_wifi(uint8_t channel)
{
    uint8_t current_channel = 0;
    wifi_second_chan_t second = WIFI_SECOND_CHAN_NONE;
    const esp_err_t ret = esp_wifi_get_channel(&current_channel, &second);
    if (ret != ESP_OK) {
        return ret;
    }
    return current_channel == channel ? ESP_OK : ESP_ERR_INVALID_STATE;
}

esp_err_t mosaico_peer_link_init(
    const mosaico_peer_link_config_t *config,
    mosaico_peer_receive_cb_t receive_cb,
    void *user_ctx)
{
    ESP_RETURN_ON_FALSE(receive_cb, ESP_ERR_INVALID_ARG, TAG, "receive callback is null");
    const mosaico_peer_link_config_t active =
        config ? *config : (mosaico_peer_link_config_t)MOSAICO_PEER_LINK_CONFIG_DEFAULT();
    ESP_RETURN_ON_FALSE(active.channel >= 1 && active.channel <= 14 &&
                        (!active.manage_wifi || (active.country[0] ?
                            active.country[1] != '\0' && active.country[2] == '\0' : active.channel <= 11)) &&
                        active.network_id != 0 &&
                        active.receive_queue_depth > 0 &&
                        active.worker_stack_size >= 2048 && active.worker_priority < configMAX_PRIORITIES,
                        ESP_ERR_INVALID_ARG, TAG, "invalid peer link configuration");

    portENTER_CRITICAL(&s_guard);
    const bool idle = s_state == LINK_IDLE;
    if (idle) {
        s_state = LINK_STARTING;
    }
    portEXIT_CRITICAL(&s_guard);
    ESP_RETURN_ON_FALSE(idle, ESP_ERR_INVALID_STATE, TAG, "peer link is busy");
    s_link.receive_cb = receive_cb;
    s_link.user_ctx = user_ctx;
    s_link.network_id = active.network_id;
    s_link.default_copies = active.copies ? active.copies : 1;
    s_link.fixed_rate_6m = active.fixed_rate_6m;
    esp_err_t ret = ESP_OK;
    s_link.send_lock = xSemaphoreCreateMutex();
    s_link.tx_done = xSemaphoreCreateBinary();
    if (!s_link.send_lock || !s_link.tx_done ||
        !mosaico_queue_init(&s_link.receive_queue, active.receive_queue_depth, sizeof(peer_rx_item_t)) ||
        !mosaico_queue_init(&s_link.diagnostic_queue, active.receive_queue_depth, sizeof(peer_rx_item_t))) {
        ESP_LOGE(TAG, "create receive queues failed");
        ret = ESP_ERR_NO_MEM;
        goto fail;
    }

    ret = active.manage_wifi ? start_wifi(active.channel, active.country) :
        verify_existing_wifi(active.channel);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "prepare Wi-Fi failed: managed=%d channel=%u error=%s",
                 active.manage_wifi, active.channel, esp_err_to_name(ret));
        goto fail;
    }
    ret = esp_now_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "initialize ESP-NOW failed: %s", esp_err_to_name(ret));
        goto fail;
    }
    ret = esp_now_register_recv_cb(receive_callback);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "register ESP-NOW receive callback failed: %s", esp_err_to_name(ret));
        goto fail_now;
    }
    ret = esp_now_register_send_cb(send_callback);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "register ESP-NOW send callback failed: %s", esp_err_to_name(ret));
        goto fail_now;
    }

    const esp_now_peer_info_t broadcast_peer = {
        /* Channel 0 follows the fixed active STA channel. */
        .channel = 0,
        .ifidx = WIFI_IF_STA,
        .encrypt = false,
    };
    esp_now_peer_info_t peer = broadcast_peer;
    memcpy(peer.peer_addr, s_broadcast_mac, sizeof(peer.peer_addr));
    ret = esp_now_add_peer(&peer);
    if (ret != ESP_OK && ret != ESP_ERR_ESPNOW_EXIST) {
        ESP_LOGE(TAG, "add broadcast peer failed: %s", esp_err_to_name(ret));
        goto fail_now;
    }
    configure_peer_rate(s_broadcast_mac);

    uint8_t mac[6];
    ret = esp_wifi_get_mac(WIFI_IF_STA, mac);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "read station MAC failed: %s", esp_err_to_name(ret));
        goto fail_now;
    }
    s_link.device_id = device_id_from_mac(mac);
    do {
        s_link.boot_id = esp_random();
    } while (s_link.boot_id == 0);
    if (xTaskCreate(receive_worker, "mosaico_peer", active.worker_stack_size, NULL,
                    active.worker_priority, &s_link.worker_task) != pdPASS) {
        ret = ESP_ERR_NO_MEM;
        goto fail_now;
    }
    ESP_LOGI(TAG, "started: device=%012llx boot=%08lx network=%08lx channel=%u",
             (unsigned long long)s_link.device_id,
             (unsigned long)s_link.boot_id,
             (unsigned long)active.network_id, active.channel);
    portENTER_CRITICAL(&s_guard);
    s_state = LINK_RUNNING;
    portEXIT_CRITICAL(&s_guard);
    return ESP_OK;

fail_now:
    (void)esp_now_unregister_send_cb();
    (void)esp_now_unregister_recv_cb();
    (void)esp_now_deinit();
fail:
    if (s_link.wifi_owned) {
        (void)esp_wifi_stop();
        (void)esp_wifi_deinit();
    }
    if (s_link.netif_owned) {
        esp_netif_destroy_default_wifi(s_link.sta_netif);
    }
    mosaico_queue_deinit(&s_link.diagnostic_queue);
    mosaico_queue_deinit(&s_link.receive_queue);
    if (s_link.tx_done) {
        vSemaphoreDelete(s_link.tx_done);
    }
    if (s_link.send_lock) {
        vSemaphoreDelete(s_link.send_lock);
    }
    link_set_idle();
    return ret;
}

esp_err_t mosaico_peer_link_deinit(void)
{
    const TaskHandle_t caller = xTaskGetCurrentTaskHandle();
    portENTER_CRITICAL(&s_guard);
    if (s_state != LINK_RUNNING || s_link.worker_task == caller) {
        const esp_err_t ret = s_state == LINK_IDLE ? ESP_OK : ESP_ERR_INVALID_STATE;
        portEXIT_CRITICAL(&s_guard);
        return ret;
    }
    s_state = LINK_STOPPING;
    portEXIT_CRITICAL(&s_guard);

    /* No new callback or sender can acquire resources after the state transition. */
    for (;;) {
        portENTER_CRITICAL(&s_guard);
        const bool drained = s_users == 0;
        portEXIT_CRITICAL(&s_guard);
        if (drained) {
            break;
        }
        vTaskDelay(1);
    }
    esp_err_t ret = esp_now_unregister_recv_cb();
    xTaskNotify(s_link.worker_task, RX_STOP, eSetBits);
    while (__atomic_load_n(&s_link.worker_task, __ATOMIC_ACQUIRE)) {
        vTaskDelay(1);
    }
    const esp_err_t send_ret = esp_now_unregister_send_cb();
    if (ret == ESP_OK) {
        ret = send_ret;
    }
    esp_err_t dret = esp_now_deinit();
    if (ret == ESP_OK && dret != ESP_OK) {
        ret = dret;
    }
    if (s_link.wifi_owned) {
        esp_err_t wret = esp_wifi_stop();
        if (ret == ESP_OK && wret != ESP_OK) {
            ret = wret;
        }
        wret = esp_wifi_deinit();
        if (ret == ESP_OK && wret != ESP_OK) {
            ret = wret;
        }
    }
    if (s_link.netif_owned) {
        esp_netif_destroy_default_wifi(s_link.sta_netif);
    }
    mosaico_queue_deinit(&s_link.diagnostic_queue);
    mosaico_queue_deinit(&s_link.receive_queue);
    vSemaphoreDelete(s_link.tx_done);
    vSemaphoreDelete(s_link.send_lock);
    link_set_idle();
    ESP_LOGI(TAG, "stopped");
    return ret;
}

uint64_t mosaico_peer_link_get_device_id(void)
{
    portENTER_CRITICAL(&s_guard);
    const uint64_t id = s_state == LINK_RUNNING ? s_link.device_id : 0;
    portEXIT_CRITICAL(&s_guard);
    return id;
}

uint32_t mosaico_peer_link_get_boot_id(void)
{
    portENTER_CRITICAL(&s_guard);
    const uint32_t id = s_state == LINK_RUNNING ? s_link.boot_id : 0;
    portEXIT_CRITICAL(&s_guard);
    return id;
}

esp_err_t mosaico_peer_link_send_broadcast(
    mosaico_peer_message_type_t type,
    uint32_t session_id,
    mosaico_edge_t local_edge,
    mosaico_edge_t peer_edge,
    uint16_t relative_rotation,
    const void *payload,
    size_t payload_len)
{
    return mosaico_peer_link_send_broadcast_to(
        type, 0, session_id, local_edge, peer_edge, relative_rotation,
        payload, payload_len);
}

static esp_err_t send_frame(
    mosaico_peer_message_type_t type,
    uint64_t target_id,
    uint32_t session_id,
    mosaico_edge_t local_edge,
    mosaico_edge_t peer_edge,
    uint16_t relative_rotation,
    const void *payload,
    size_t payload_len,
    uint8_t copies)
{
    ESP_RETURN_ON_FALSE(type >= MOSAICO_PEER_MSG_HELLO &&
                        type <= MOSAICO_PEER_MSG_DIAGNOSTIC &&
                        payload_len <= MOSAICO_PEER_PAYLOAD_SIZE &&
                        (!payload_len || payload) &&
                        relative_rotation <= 270 &&
                        relative_rotation % 90 == 0,
                        ESP_ERR_INVALID_ARG, TAG, "invalid broadcast arguments");
    ESP_RETURN_ON_FALSE(link_enter(), ESP_ERR_INVALID_STATE, TAG, "peer link is not running");
    if (copies == 0) {
        copies = target_id == 0 ? s_link.default_copies : 1;
    }
    xSemaphoreTake(s_link.send_lock, portMAX_DELAY);
    peer_wire_message_t wire = {
        .magic = MOSAICO_PEER_MAGIC,
        .network_id = s_link.network_id,
        .version = MOSAICO_PEER_VERSION,
        .type = (uint8_t)type,
        .local_edge = (uint8_t)local_edge,
        .peer_edge = (uint8_t)peer_edge,
        .source_id = s_link.device_id,
        .source_boot_id = s_link.boot_id,
        .target_id = target_id,
        .session_id = session_id,
        .sequence = ++s_link.sequence,
        .relative_rotation = relative_rotation,
        .payload_len = payload_len,
    };
    if (payload_len) {
        memcpy(wire.payload, payload, payload_len);
    }
    uint8_t target_mac[6];
    const uint8_t *destination_mac = s_broadcast_mac;
    esp_err_t ret = ESP_OK;
    if (target_id != 0) {
        ret = ensure_unicast_peer(target_id, target_mac);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "prepare unicast peer failed: target=%012llx error=%s",
                     (unsigned long long)target_id, esp_err_to_name(ret));
            goto done;
        }
        destination_mac = target_mac;
    }
    for (unsigned c = 0; c < copies; ++c) {
        /* Forwarded data and ACKs arrive in separate calls, often in bursts.
         * Keep one frame in flight across all callers. Always recheck pending_tx
         * because the previous callback may have left a semaphore token. */
        const TickType_t start = xTaskGetTickCount();
        const TickType_t timeout = pdMS_TO_TICKS(120) + 1;
        for (;;) {
            portENTER_CRITICAL(&s_guard);
            const bool running = s_state == LINK_RUNNING;
            portEXIT_CRITICAL(&s_guard);
            if (!running) {
                ret = ESP_ERR_INVALID_STATE;
                goto done;
            }
            if (!__atomic_load_n(&s_link.pending_tx, __ATOMIC_ACQUIRE)) {
                break;
            }
            const TickType_t elapsed = xTaskGetTickCount() - start;
            if (elapsed >= timeout) {
                ret = ESP_ERR_TIMEOUT;
                goto done;
            }
            (void)xSemaphoreTake(s_link.tx_done, timeout - elapsed);
        }
        __atomic_store_n(&s_link.pending_tx, 1, __ATOMIC_RELEASE);
        ret = esp_now_send(destination_mac, (const uint8_t *)&wire, peer_wire_size(&wire));
        if (ret != ESP_OK) {
            __atomic_store_n(&s_link.pending_tx, 0, __ATOMIC_RELEASE);
            ESP_LOGE(TAG, "send peer frame failed: type=%u target=%012llx sequence=%lu error=%s (0x%x)",
                     type, (unsigned long long)target_id,
                     (unsigned long)wire.sequence, esp_err_to_name(ret), (unsigned)ret);
            break;
        }
    }
done:
    xSemaphoreGive(s_link.send_lock);
    link_leave();
    return ret;
}

esp_err_t mosaico_peer_link_send_broadcast_to(
    mosaico_peer_message_type_t type,
    uint64_t target_id,
    uint32_t session_id,
    mosaico_edge_t local_edge,
    mosaico_edge_t peer_edge,
    uint16_t relative_rotation,
    const void *payload,
    size_t payload_len)
{
    return send_frame(type, target_id, session_id, local_edge, peer_edge,
                      relative_rotation, payload, payload_len, 0);
}

esp_err_t mosaico_peer_link_send_broadcast_copies(
    mosaico_peer_message_type_t type,
    uint32_t session_id,
    mosaico_edge_t local_edge,
    mosaico_edge_t peer_edge,
    uint16_t relative_rotation,
    const void *payload,
    size_t payload_len,
    uint8_t copies)
{
    return send_frame(type, 0, session_id, local_edge, peer_edge,
                      relative_rotation, payload, payload_len, copies ? copies : 1);
}
