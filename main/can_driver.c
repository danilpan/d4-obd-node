#include "can_driver.h"
#include "board.h"

#include <stdatomic.h>
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_twai.h"
#include "esp_twai_onchip.h"
#include "freertos/queue.h"
#include "freertos/task.h"

// Параметры автоподбора скорости - см. пояснение в d4-sniffer/main/can_driver.c.
#define PROBE_WINDOW_MS   400
#define PROBE_POLL_MS     20
#define PROBE_MIN_FRAMES  3

#define RX_QUEUE_LEN      32

static const uint32_t kProbeBitrates[] = {500000, 250000, 125000, 1000000};

static twai_node_handle_t s_node = NULL;
static QueueHandle_t s_rx_queue = NULL;
static volatile uint32_t s_last_rx_time_s = 0;

void can_driver_rs_init(void) {
    gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << BOARD_CAN_RS_GPIO,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&cfg);
    gpio_set_level(BOARD_CAN_RS_GPIO, BOARD_CAN_RS_STANDBY);
}

// --- Автоподбор скорости (чистый listen-only, RS в standby) ---

typedef struct {
    atomic_uint frame_count;
    atomic_bool error_seen;
} probe_ctx_t;

static bool IRAM_ATTR probe_rx_cb(twai_node_handle_t handle, const twai_rx_done_event_data_t *edata, void *user_ctx) {
    probe_ctx_t *ctx = (probe_ctx_t *)user_ctx;
    uint8_t scratch[8];
    twai_frame_t rx = {.buffer = scratch, .buffer_len = sizeof(scratch)};
    if (twai_node_receive_from_isr(handle, &rx) == ESP_OK) {
        atomic_fetch_add(&ctx->frame_count, 1);
    }
    return false;
}

static bool IRAM_ATTR probe_error_cb(twai_node_handle_t handle, const twai_error_event_data_t *edata, void *user_ctx) {
    probe_ctx_t *ctx = (probe_ctx_t *)user_ctx;
    atomic_store(&ctx->error_seen, true);
    return false;
}

static bool probe_one(uint32_t bitrate) {
    probe_ctx_t ctx = {0};
    twai_node_handle_t node = NULL;

    twai_onchip_node_config_t cfg = {
        .io_cfg = {
            .tx = BOARD_CAN_TX_GPIO,
            .rx = BOARD_CAN_RX_GPIO,
            .quanta_clk_out = GPIO_NUM_NC,
            .bus_off_indicator = GPIO_NUM_NC,
        },
        .bit_timing.bitrate = bitrate,
        .flags.enable_listen_only = true,
    };
    if (twai_new_node_onchip(&cfg, &node) != ESP_OK) {
        return false;
    }

    twai_event_callbacks_t cbs = {
        .on_rx_done = probe_rx_cb,
        .on_error = probe_error_cb,
    };
    twai_node_register_event_callbacks(node, &cbs, &ctx);

    if (twai_node_enable(node) != ESP_OK) {
        twai_node_delete(node);
        return false;
    }

    TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(PROBE_WINDOW_MS);
    bool accepted = false;
    while (xTaskGetTickCount() < deadline) {
        vTaskDelay(pdMS_TO_TICKS(PROBE_POLL_MS));
        if (atomic_load(&ctx.error_seen)) {
            break;
        }
        if (atomic_load(&ctx.frame_count) >= PROBE_MIN_FRAMES) {
            accepted = true;
            break;
        }
    }
    if (atomic_load(&ctx.error_seen)) {
        accepted = false;
    }

    twai_node_disable(node);
    twai_node_delete(node);
    return accepted;
}

uint32_t can_driver_autodetect(void) {
    for (;;) {
        for (size_t i = 0; i < sizeof(kProbeBitrates) / sizeof(kProbeBitrates[0]); i++) {
            printf("# autobaud: probing %lu\n", (unsigned long)kProbeBitrates[i]);
            if (probe_one(kProbeBitrates[i])) {
                printf("# autobaud: locked %lu\n", (unsigned long)kProbeBitrates[i]);
                return kProbeBitrates[i];
            }
        }
        printf("# autobaud: no valid bus speed found, retrying\n");
    }
}

// --- Активный узел (TX+RX, RS снят со standby) ---

// Пассивно запоминаем последний режим Terrain Response из широковещательного
// кадра 0x422 (байт 7) - без запросов в шину. Пишется из ISR, читается из задачи.
static volatile uint8_t s_terrain_raw;
static volatile uint32_t s_terrain_time_s; // 0 - ещё не было кадра

static bool IRAM_ATTR active_rx_cb(twai_node_handle_t handle, const twai_rx_done_event_data_t *edata, void *user_ctx) {
    uint8_t scratch[8];
    twai_frame_t rx = {.buffer = scratch, .buffer_len = sizeof(scratch)};
    BaseType_t woken = pdFALSE;
    if (twai_node_receive_from_isr(handle, &rx) == ESP_OK) {
        can_rx_item_t item = {
            .id = rx.header.id,
            .extd = rx.header.ide,
            .dlc = (uint8_t)rx.header.dlc,
        };
        memcpy(item.data, scratch, sizeof(item.data));
        if (item.id == 0x422 && !item.extd && item.dlc >= 8) {
            s_terrain_raw = item.data[7];
            s_terrain_time_s = (uint32_t)(esp_timer_get_time() / 1000000) + 1;
        }
        xQueueSendFromISR(s_rx_queue, &item, &woken);
        s_last_rx_time_s = (uint32_t)(esp_timer_get_time() / 1000000);
    }
    return woken == pdTRUE;
}

static bool IRAM_ATTR active_error_cb(twai_node_handle_t handle, const twai_error_event_data_t *edata, void *user_ctx) {
    printf("# can: bus error 0x%x\n", (unsigned)edata->err_flags.val);
    return false;
}

static bool IRAM_ATTR active_state_cb(twai_node_handle_t handle, const twai_state_change_event_data_t *edata, void *user_ctx) {
    if (edata->new_sta == TWAI_ERROR_BUS_OFF) {
        printf("# can: bus-off\n");
    }
    return false;
}

esp_err_t can_driver_start_active(uint32_t bitrate) {
    if (s_rx_queue == NULL) {
        s_rx_queue = xQueueCreate(RX_QUEUE_LEN, sizeof(can_rx_item_t));
        if (s_rx_queue == NULL) {
            return ESP_ERR_NO_MEM;
        }
    }

    twai_onchip_node_config_t cfg = {
        .io_cfg = {
            .tx = BOARD_CAN_TX_GPIO,
            .rx = BOARD_CAN_RX_GPIO,
            .quanta_clk_out = GPIO_NUM_NC,
            .bus_off_indicator = GPIO_NUM_NC,
        },
        .bit_timing.bitrate = bitrate,
        .fail_retry_cnt = 3,
        .tx_queue_depth = 4,
    };
    esp_err_t err = twai_new_node_onchip(&cfg, &s_node);
    if (err != ESP_OK) {
        return err;
    }

    twai_event_callbacks_t cbs = {
        .on_rx_done = active_rx_cb,
        .on_error = active_error_cb,
        .on_state_change = active_state_cb,
    };
    err = twai_node_register_event_callbacks(s_node, &cbs, NULL);
    if (err != ESP_OK) {
        twai_node_delete(s_node);
        s_node = NULL;
        return err;
    }

    err = twai_node_enable(s_node);
    if (err != ESP_OK) {
        twai_node_delete(s_node);
        s_node = NULL;
        return err;
    }

    s_last_rx_time_s = (uint32_t)(esp_timer_get_time() / 1000000);
    gpio_set_level(BOARD_CAN_RS_GPIO, BOARD_CAN_RS_ACTIVE);
    return ESP_OK;
}

void can_driver_stop_active(void) {
    gpio_set_level(BOARD_CAN_RS_GPIO, BOARD_CAN_RS_STANDBY);
    if (s_node != NULL) {
        twai_node_disable(s_node);
        twai_node_delete(s_node);
        s_node = NULL;
    }
}

bool can_driver_receive(can_rx_item_t *out, TickType_t timeout) {
    if (s_rx_queue == NULL) {
        return false;
    }
    return xQueueReceive(s_rx_queue, out, timeout) == pdTRUE;
}

bool can_driver_is_bus_off(void) {
    if (s_node == NULL) {
        return false;
    }
    twai_node_status_t status;
    if (twai_node_get_info(s_node, &status, NULL) != ESP_OK) {
        return false;
    }
    return status.state == TWAI_ERROR_BUS_OFF;
}

uint32_t can_driver_seconds_since_last_rx(void) {
    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000000);
    return now - s_last_rx_time_s;
}

// --- Передача с проверкой белого списка диагностических сервисов ---

static bool service_allowed(uint8_t service) {
    switch (service) {
        case 0x01: // текущие данные
        case 0x03: // сохранённые DTC
        case 0x04: // стирание DTC (разрешено на уровне CAN; когда и как его
                   // вызывать - решается выше, см. dtc.h)
        case 0x07: // DTC в режиме ожидания
        case 0x22: // UDS: чтение по идентификатору данных
        case 0x3E: // UDS: tester present
            return true;
        default:
            return false;
    }
}

esp_err_t can_driver_transmit_obd(uint32_t id, uint8_t service, const uint8_t *payload, size_t payload_len) {
    if (!service_allowed(service)) {
        printf("# can: REJECTED service 0x%02X (not in whitelist)\n", service);
        return ESP_ERR_NOT_SUPPORTED;
    }
    if (s_node == NULL || payload_len > 6) {
        return ESP_ERR_INVALID_ARG;
    }

    uint8_t data[8] = {0};
    data[0] = (uint8_t)(1 + payload_len); // PCI: service + payload
    data[1] = service;
    if (payload != NULL && payload_len > 0) {
        memcpy(&data[2], payload, payload_len);
    }

    twai_frame_t frame = {
        .header.id = id,
        .buffer = data,
        .buffer_len = sizeof(data),
    };
    esp_err_t err = twai_node_transmit(s_node, &frame, 100);
    if (err != ESP_OK) {
        return err;
    }
    // Ждём завершения передачи, не возвращаясь раньше: data лежит на стеке,
    // а драйвер держит указатель на него до реальной отправки по шине.
    return twai_node_transmit_wait_all_done(s_node, 200);
}

bool can_driver_terrain(uint8_t *raw) {
    uint32_t t = s_terrain_time_s;
    uint32_t now = (uint32_t)(esp_timer_get_time() / 1000000) + 1;
    if (t == 0 || now - t > 3) return false; // кадр 0x422 шлют часто; 3 с тишины = нет данных
    *raw = s_terrain_raw;
    return true;
}
