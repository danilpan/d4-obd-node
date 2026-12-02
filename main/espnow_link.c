#include "espnow_link.h"
#include "d4_protocol.h"

#include <stdio.h>
#include <string.h>

#include "esp_event.h"
#include "esp_netif.h"
#include "esp_now.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "nvs.h"
#include "nvs_flash.h"

// Не секрет сам по себе - используется вместе с LMK в AES-CCM деривации
// ESP-NOW (API esp_now_set_pmk требует общий PMK на обеих сторонах). Реальный
// секрет - LMK, генерируется при пэйринге (см. ниже) и никогда не коммитится.
static const uint8_t PMK[ESP_NOW_KEY_LEN] = {
    'D', '4', 'R', 'o', 'u', 'n', 'd', 'D', 'i', 's', 'p', 'l', 'a', 'y', 0, 0,
};

#define NVS_NAMESPACE "d4link"
#define NVS_KEY_MAC   "peer_mac"
#define NVS_KEY_LMK   "peer_lmk"
#define PAIR_BROADCAST_PERIOD_MS 1000

static const uint8_t BROADCAST_MAC[ESP_NOW_ETH_ALEN] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

static SemaphoreHandle_t s_lock;
static bool s_paired = false;
static uint8_t s_peer_mac[ESP_NOW_ETH_ALEN];
static uint8_t s_own_mac[ESP_NOW_ETH_ALEN];
static espnow_link_rx_cb_t s_user_rx_cb = NULL;
static esp_timer_handle_t s_pair_timer = NULL;

static esp_err_t save_peer(const uint8_t *mac, const uint8_t *lmk) {
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_blob(h, NVS_KEY_MAC, mac, ESP_NOW_ETH_ALEN);
    if (err == ESP_OK) {
        err = nvs_set_blob(h, NVS_KEY_LMK, lmk, ESP_NOW_KEY_LEN);
    }
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    return err;
}

static esp_err_t load_peer(uint8_t *mac, uint8_t *lmk) {
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &h);
    if (err != ESP_OK) {
        return err;
    }
    size_t mac_len = ESP_NOW_ETH_ALEN;
    size_t lmk_len = ESP_NOW_KEY_LEN;
    err = nvs_get_blob(h, NVS_KEY_MAC, mac, &mac_len);
    if (err == ESP_OK) {
        err = nvs_get_blob(h, NVS_KEY_LMK, lmk, &lmk_len);
    }
    nvs_close(h);
    return err;
}

static void erase_saved_peer(void) {
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK) {
        return;
    }
    nvs_erase_all(h);
    nvs_commit(h);
    nvs_close(h);
}

static esp_err_t add_encrypted_peer(const uint8_t *mac, const uint8_t *lmk) {
    esp_now_peer_info_t peer = {0};
    memcpy(peer.peer_addr, mac, ESP_NOW_ETH_ALEN);
    memcpy(peer.lmk, lmk, ESP_NOW_KEY_LEN);
    peer.channel = D4_ESPNOW_CHANNEL;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = true;
    return esp_now_add_peer(&peer);
}

static void send_pair_request(void) {
    d4_pair_msg_t msg = {.type = D4_MSG_PAIR_REQUEST};
    esp_fill_random(msg.nonce, sizeof(msg.nonce));
    esp_now_send(BROADCAST_MAC, (const uint8_t *)&msg, sizeof(msg));
}

static esp_err_t enter_pairing_mode(void) {
    esp_now_peer_info_t bcast_peer = {0};
    memcpy(bcast_peer.peer_addr, BROADCAST_MAC, ESP_NOW_ETH_ALEN);
    bcast_peer.channel = D4_ESPNOW_CHANNEL;
    bcast_peer.ifidx = WIFI_IF_STA;
    bcast_peer.encrypt = false;
    esp_err_t err = esp_now_add_peer(&bcast_peer);
    if (err != ESP_OK && err != ESP_ERR_ESPNOW_EXIST) {
        return err;
    }

    err = esp_timer_start_periodic(s_pair_timer, (uint64_t)PAIR_BROADCAST_PERIOD_MS * 1000ULL);
    if (err != ESP_OK) {
        return err;
    }
    send_pair_request(); // не ждать первого периода таймера
    printf("# espnow: pairing mode, broadcasting every %dms\n", PAIR_BROADCAST_PERIOD_MS);
    return ESP_OK;
}

static void pair_timer_cb(void *arg) {
    (void)arg;
    send_pair_request();
}

// Завершает пэйринг с данным peer'ом: сохраняет в NVS, поднимает
// зашифрованного peer'а, останавливает broadcast-режим. Вызывается и когда
// МЫ сгенерировали LMK (ответили на чей-то PAIR_REQUEST), и когда приняли
// готовый LMK в PAIR_RESPONSE от второй стороны.
static void finish_pairing(const uint8_t *mac, const uint8_t *lmk) {
    if (s_paired) {
        return; // уже решено - игнорируем повторные попадания в окне пэйринга
    }

    esp_timer_stop(s_pair_timer);
    esp_now_del_peer(BROADCAST_MAC);

    if (add_encrypted_peer(mac, lmk) != ESP_OK) {
        printf("# espnow: failed to add paired peer\n");
        return;
    }
    save_peer(mac, lmk);

    xSemaphoreTake(s_lock, portMAX_DELAY);
    memcpy(s_peer_mac, mac, ESP_NOW_ETH_ALEN);
    s_paired = true;
    xSemaphoreGive(s_lock);

    printf("# espnow: paired with %02x:%02x:%02x:%02x:%02x:%02x\n",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

static void recv_cb(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
    if (s_paired) {
        if (memcmp(info->src_addr, s_peer_mac, ESP_NOW_ETH_ALEN) != 0) {
            return; // кадр не от нашего peer'а - игнор
        }
        if (s_user_rx_cb) {
            s_user_rx_cb(data, (size_t)len);
        }
        return;
    }

    if (len < 1) {
        return;
    }
    uint8_t type = data[0];

    if (type == D4_MSG_PAIR_REQUEST && (size_t)len >= sizeof(d4_pair_msg_t)) {
        // Детерминированный тай-брейк: отвечает (генерирует LMK) только
        // сторона с "большим" MAC. Без этого при одновременном broadcast'е
        // обе стороны сгенерировали бы РАЗНЫЕ ключи и пэйринг не сошёлся бы.
        if (memcmp(s_own_mac, info->src_addr, ESP_NOW_ETH_ALEN) <= 0) {
            return;
        }

        uint8_t lmk[ESP_NOW_KEY_LEN];
        esp_fill_random(lmk, sizeof(lmk));

        esp_now_peer_info_t tmp_peer = {0};
        memcpy(tmp_peer.peer_addr, info->src_addr, ESP_NOW_ETH_ALEN);
        tmp_peer.channel = D4_ESPNOW_CHANNEL;
        tmp_peer.ifidx = WIFI_IF_STA;
        tmp_peer.encrypt = false;
        esp_now_add_peer(&tmp_peer); // открытым текстом, только чтобы отправить ответ

        d4_pair_msg_t resp = {.type = D4_MSG_PAIR_RESPONSE};
        memcpy(resp.lmk, lmk, sizeof(lmk));
        esp_now_send(info->src_addr, (const uint8_t *)&resp, sizeof(resp));
        esp_now_del_peer(info->src_addr);

        finish_pairing(info->src_addr, lmk);
    } else if (type == D4_MSG_PAIR_RESPONSE && (size_t)len >= sizeof(d4_pair_msg_t)) {
        const d4_pair_msg_t *resp = (const d4_pair_msg_t *)data;
        finish_pairing(info->src_addr, resp->lmk);
    }
}

esp_err_t espnow_link_init(espnow_link_rx_cb_t on_rx) {
    s_user_rx_cb = on_rx;
    s_lock = xSemaphoreCreateMutex();
    if (s_lock == NULL) {
        return ESP_ERR_NO_MEM;
    }

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    if (err != ESP_OK) {
        return err;
    }

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_channel(D4_ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE));

    err = esp_wifi_get_mac(WIFI_IF_STA, s_own_mac);
    if (err != ESP_OK) {
        return err;
    }

    err = esp_now_init();
    if (err != ESP_OK) {
        return err;
    }
    err = esp_now_set_pmk(PMK);
    if (err != ESP_OK) {
        return err;
    }
    err = esp_now_register_recv_cb(recv_cb);
    if (err != ESP_OK) {
        return err;
    }

    const esp_timer_create_args_t timer_args = {
        .callback = pair_timer_cb,
        .name = "d4_pair",
    };
    err = esp_timer_create(&timer_args, &s_pair_timer);
    if (err != ESP_OK) {
        return err;
    }

    uint8_t saved_mac[ESP_NOW_ETH_ALEN];
    uint8_t saved_lmk[ESP_NOW_KEY_LEN];
    if (load_peer(saved_mac, saved_lmk) == ESP_OK &&
        add_encrypted_peer(saved_mac, saved_lmk) == ESP_OK) {
        memcpy(s_peer_mac, saved_mac, ESP_NOW_ETH_ALEN);
        s_paired = true;
        printf("# espnow: restored pairing with %02x:%02x:%02x:%02x:%02x:%02x\n",
               saved_mac[0], saved_mac[1], saved_mac[2], saved_mac[3], saved_mac[4], saved_mac[5]);
        return ESP_OK;
    }

    printf("# espnow: no saved peer, entering pairing mode\n");
    return enter_pairing_mode();
}

bool espnow_link_is_paired(void) {
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool paired = s_paired;
    xSemaphoreGive(s_lock);
    return paired;
}

esp_err_t espnow_link_send(const void *data, size_t len) {
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool paired = s_paired;
    uint8_t mac[ESP_NOW_ETH_ALEN];
    memcpy(mac, s_peer_mac, ESP_NOW_ETH_ALEN);
    xSemaphoreGive(s_lock);

    if (!paired) {
        return ESP_ERR_INVALID_STATE;
    }
    return esp_now_send(mac, (const uint8_t *)data, len);
}

esp_err_t espnow_link_repair(void) {
    uint8_t old_mac[ESP_NOW_ETH_ALEN];
    xSemaphoreTake(s_lock, portMAX_DELAY);
    memcpy(old_mac, s_peer_mac, ESP_NOW_ETH_ALEN);
    s_paired = false;
    xSemaphoreGive(s_lock);

    esp_now_del_peer(old_mac);
    erase_saved_peer();
    printf("# espnow: re-pairing requested\n");
    return enter_pairing_mode();
}
