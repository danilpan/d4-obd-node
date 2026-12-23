#include "espnow_link.h"
#include "d4_protocol.h"
#include "d4_secret.h"

#include <stdio.h>
#include <string.h>

#include "esp_event.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "link_crypto.h"
#include "nvs_flash.h"

// Формат кадра и криптография - link_crypto.c (AES-128-CCM, тег 8 байт):
//   DATA : [0x01][session 8][ctr u32 LE][шифртекст сообщения][tag 8]
//   HELLO: [0x02][session 8][tag 8], тег подписывает и MAC отправителя
// session - случайные 8 байт, новые при каждом старте прошивки; ctr растёт на
// каждое сообщение сессии. Всё поверх ESP-NOW без его собственного шифрования.
#define SESSION_LEN LC_SESSION_LEN
#define DATA_HDR    LC_DATA_HDR
#define TAG_LEN     LC_TAG_LEN
#define HELLO_PERIOD_MS 10000
#define HELLO_REPLY_MIN_MS 300
#define RX_QUEUE_LEN 8

static const uint8_t SECRET[16] = D4_SECRET_KEY;
static const uint8_t BROADCAST_MAC[ESP_NOW_ETH_ALEN] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

typedef struct {
    uint8_t mac[ESP_NOW_ETH_ALEN];
    uint8_t len;
    uint8_t data[ESP_NOW_MAX_DATA_LEN];
} rx_item_t;

static SemaphoreHandle_t s_lock;
static QueueHandle_t s_rx_queue;
static espnow_link_rx_cb_t s_user_rx_cb;
static esp_timer_handle_t s_hello_timer;
static uint8_t s_own_mac[ESP_NOW_ETH_ALEN];
static uint8_t s_session[SESSION_LEN];
static uint32_t s_tx_ctr;

static bool s_peer_known;
static uint8_t s_peer_mac[ESP_NOW_ETH_ALEN];
static uint8_t s_peer_session[SESSION_LEN];
static bool s_peer_session_valid;
static uint32_t s_peer_last_ctr;
static int64_t s_peer_last_auth_us = -1;
static int64_t s_last_hello_reply_us;

static void ensure_peer(const uint8_t *mac) {
    // Одноадресный peer без шифрования ESP-NOW: подлинность и секретность дают
    // наши AES-CCM-кадры, а одноадресная отправка даёт подтверждение/повтор на уровне MAC.
    esp_now_peer_info_t p = {0};
    memcpy(p.peer_addr, mac, ESP_NOW_ETH_ALEN);
    p.channel = D4_ESPNOW_CHANNEL;
    p.ifidx = WIFI_IF_STA;
    p.encrypt = false;
    esp_err_t e = esp_now_add_peer(&p);
    if (e != ESP_OK && e != ESP_ERR_ESPNOW_EXIST) printf("# espnow: add_peer failed (%s)\n", esp_err_to_name(e));
}

static void send_hello(void) {
    uint8_t frame[LC_HELLO_LEN];
    if (lc_hello_make(s_session, s_own_mac, frame)) esp_now_send(BROADCAST_MAC, frame, sizeof(frame));
}

static void hello_timer_cb(void *arg) {
    (void)arg;
    send_hello();
}

// Запоминает вторую сторону по подлинному кадру. true - адрес или сессия новые.
static bool note_authentic(const uint8_t *mac, const uint8_t *session, bool new_session_resets_ctr) {
    bool changed = false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (!s_peer_known || memcmp(s_peer_mac, mac, ESP_NOW_ETH_ALEN) != 0) {
        if (s_peer_known) esp_now_del_peer(s_peer_mac);
        memcpy(s_peer_mac, mac, ESP_NOW_ETH_ALEN);
        s_peer_known = true;
        changed = true;
    }
    if (!s_peer_session_valid || memcmp(s_peer_session, session, SESSION_LEN) != 0) {
        memcpy(s_peer_session, session, SESSION_LEN);
        s_peer_session_valid = true;
        if (new_session_resets_ctr) s_peer_last_ctr = 0;
        changed = true;
    }
    s_peer_last_auth_us = esp_timer_get_time();
    xSemaphoreGive(s_lock);
    if (changed) {
        ensure_peer(mac);
        printf("# espnow: peer %02x:%02x:%02x:%02x:%02x:%02x authenticated\n", mac[0], mac[1], mac[2], mac[3], mac[4],
               mac[5]);
    }
    return changed;
}

static void handle_hello(const rx_item_t *it) {
    if (!lc_hello_verify(it->data, it->len, it->mac)) return; // чужой или подделанный HELLO
    if (note_authentic(it->mac, it->data + 1, true)) {
        // Вторая сторона новая (или перезапустилась) - ответить своим HELLO, чтобы она узнала наш адрес.
        int64_t now = esp_timer_get_time();
        if (now - s_last_hello_reply_us > (int64_t)HELLO_REPLY_MIN_MS * 1000) {
            s_last_hello_reply_us = now;
            send_hello();
        }
    }
}

static void handle_data(const rx_item_t *it) {
    uint8_t session[SESSION_LEN];
    uint32_t ctr;
    if (!lc_data_header(it->data, it->len, session, &ctr)) return;

    // Повтор в рамках известной сессии - отбрасываем, не тратя время на расшифровку.
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool same = s_peer_session_valid && memcmp(s_peer_session, session, SESSION_LEN) == 0;
    uint32_t last = s_peer_last_ctr;
    xSemaphoreGive(s_lock);
    if (same && ctr <= last) return;

    uint8_t pt[ESPNOW_LINK_MAX_PAYLOAD];
    int pl = lc_data_open(it->data, it->len, pt, sizeof(pt));
    if (pl < 0) return; // не наш ключ / подделка / битый кадр

    // Подлинный кадр: новая сессия (перезапуск второй стороны) принимается, счётчик
    // начинается заново; повтор записи старой сессии показал бы лишь устаревшее значение.
    note_authentic(it->mac, session, true);
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (ctr > s_peer_last_ctr) s_peer_last_ctr = ctr;
    xSemaphoreGive(s_lock);
    if (s_user_rx_cb && pl > 0) s_user_rx_cb(pt, (size_t)pl);
}

static void rx_task(void *arg) {
    (void)arg;
    rx_item_t it;
    for (;;) {
        if (xQueueReceive(s_rx_queue, &it, portMAX_DELAY) != pdTRUE) continue;
        if (it.len < 1) continue;
        if (it.data[0] == LC_KIND_HELLO) handle_hello(&it);
        else if (it.data[0] == LC_KIND_DATA) handle_data(&it);
    }
}

static void recv_cb(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    // Контекст Wi-Fi-таска: только копия в очередь, вся криптография - в rx_task.
    if (len < 1 || len > ESP_NOW_MAX_DATA_LEN) return;
    rx_item_t it;
    memcpy(it.mac, info->src_addr, ESP_NOW_ETH_ALEN);
    it.len = (uint8_t)len;
    memcpy(it.data, data, (size_t)len);
    xQueueSend(s_rx_queue, &it, 0);
}

esp_err_t espnow_link_init(espnow_link_rx_cb_t on_rx) {
    s_user_rx_cb = on_rx;
    s_lock = xSemaphoreCreateMutex();
    s_rx_queue = xQueueCreate(RX_QUEUE_LEN, sizeof(rx_item_t));
    if (s_lock == NULL || s_rx_queue == NULL) return ESP_ERR_NO_MEM;

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    if (err != ESP_OK) return err;

    if (!lc_init(SECRET)) return ESP_FAIL;
    esp_fill_random(s_session, sizeof(s_session));

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    // Без энергосбережения: в режиме MIN_MODEM широковещательные кадры принимаются плохо (особенно рядом с BLE).
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_channel(D4_ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE));
    err = esp_wifi_get_mac(WIFI_IF_STA, s_own_mac);
    if (err != ESP_OK) return err;

    err = esp_now_init();
    if (err != ESP_OK) return err;
    err = esp_now_register_recv_cb(recv_cb);
    if (err != ESP_OK) return err;
    ensure_peer(BROADCAST_MAC);

    if (xTaskCreate(rx_task, "espnow_rx", 6144, NULL, 5, NULL) != pdPASS) return ESP_ERR_NO_MEM;

    const esp_timer_create_args_t ta = {.callback = hello_timer_cb, .name = "d4_hello"};
    err = esp_timer_create(&ta, &s_hello_timer);
    if (err != ESP_OK) return err;
    err = esp_timer_start_periodic(s_hello_timer, (uint64_t)HELLO_PERIOD_MS * 1000ULL);
    if (err != ESP_OK) return err;
    send_hello(); // сразу, не ждать первого периода
    printf("# espnow: secure link up (AES-CCM, shared key)\n");
    return ESP_OK;
}

bool espnow_link_is_paired(void) {
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool k = s_peer_known;
    xSemaphoreGive(s_lock);
    return k;
}

uint32_t espnow_link_peer_age_ms(void) {
    xSemaphoreTake(s_lock, portMAX_DELAY);
    int64_t t = s_peer_last_auth_us;
    xSemaphoreGive(s_lock);
    if (t < 0) return UINT32_MAX;
    int64_t age = (esp_timer_get_time() - t) / 1000;
    return age > 0x7FFFFFFF ? 0x7FFFFFFF : (uint32_t)age;
}

esp_err_t espnow_link_send(const void *data, size_t len) {
    if (len == 0 || len > ESPNOW_LINK_MAX_PAYLOAD) return ESP_ERR_INVALID_ARG;
    uint8_t frame[DATA_HDR + ESPNOW_LINK_MAX_PAYLOAD + TAG_LEN];
    xSemaphoreTake(s_lock, portMAX_DELAY);
    uint32_t ctr = ++s_tx_ctr;
    uint8_t mac[ESP_NOW_ETH_ALEN];
    memcpy(mac, s_peer_known ? s_peer_mac : BROADCAST_MAC, ESP_NOW_ETH_ALEN);
    xSemaphoreGive(s_lock);

    size_t n = lc_data_seal(s_session, ctr, data, len, frame, sizeof(frame));
    if (n == 0) return ESP_FAIL;
    return esp_now_send(mac, frame, n);
}
