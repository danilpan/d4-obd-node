// Прошивка OBD-узла D4 (CAN -> ESP-NOW). См. CLAUDE.md в корне репозитория.
//
// Автоподбор скорости шины в чистом LISTEN_ONLY (как в d4-sniffer), затем
// активный режим: round-robin опрос PID уровня 1 (режим 0x01) + периодическая
// проверка DTC (режим 0x03). Все передачи идут через can_driver_transmit_obd(),
// которая проверяет сервис по белому списку - см. CLAUDE.md "Правила
// безопасности для шины".
//
// ESP-NOW к дисплею пока НЕ реализован: формат сообщений не согласован (см.
// CLAUDE.md "Открытые вопросы"). Результаты пока только печатаются в консоль.
// Сон по тишине на шине / низкому напряжению - реализован.

#include <stdio.h>
#include "esp_err.h"
#include "esp_sleep.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "battery_adc.h"
#include "board.h"
#include "can_driver.h"
#include "dtc.h"
#include "obd_pid.h"

#define PID_RESPONSE_TIMEOUT_MS 150
#define DTC_CHECK_PERIOD_MS     10000
#define STATUS_PERIOD_MS        5000
#define BUS_SILENCE_SLEEP_S     30
#define VBAT_SLEEP_THRESHOLD    13.0f
#define DEEP_SLEEP_RECHECK_S    60
#define START_RETRY_SLEEP_S     10

static void go_to_sleep(uint32_t seconds) {
    printf("# sleep: deep sleep for %lus\n", (unsigned long)seconds);
    can_driver_stop_active();
    esp_sleep_enable_timer_wakeup((uint64_t)seconds * 1000000ULL);
    esp_deep_sleep_start(); // не возвращается
}

// Запрашивает и печатает сохранённые DTC, ждёт ответ не дольше timeout.
static void poll_dtc_once(void) {
    if (dtc_request_stored() != ESP_OK) {
        return;
    }
    TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(PID_RESPONSE_TIMEOUT_MS);
    while (xTaskGetTickCount() < deadline) {
        can_rx_item_t frame;
        if (!can_driver_receive(&frame, pdMS_TO_TICKS(20))) {
            continue;
        }
        dtc_list_t dtcs;
        if (dtc_try_parse(&frame, &dtcs)) {
            if (dtcs.count == 0) {
                printf("# dtc: none stored\n");
            } else {
                for (uint8_t i = 0; i < dtcs.count; i++) {
                    printf("# dtc: %s\n", dtcs.codes[i]);
                }
            }
            return;
        }
    }
}

// Запрашивает один PID уровня 1 и печатает значение, если ECU ответил вовремя.
static void poll_pid_once(obd_pid_t pid) {
    if (obd_pid_request(pid) != ESP_OK) {
        return;
    }
    TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(PID_RESPONSE_TIMEOUT_MS);
    while (xTaskGetTickCount() < deadline) {
        can_rx_item_t frame;
        if (!can_driver_receive(&frame, pdMS_TO_TICKS(20))) {
            continue;
        }
        float value;
        if (obd_pid_try_parse(&frame, pid, &value)) {
            printf("%s=%.1f%s\n", obd_pid_name(pid), value, obd_pid_unit(pid));
            return;
        }
    }
}

void app_main(void) {
    printf("# D4 OBD-node v0.1 starting...\n");

    can_driver_rs_init();
    battery_adc_init();

    uint32_t bitrate = can_driver_autodetect();
    if (can_driver_start_active(bitrate) != ESP_OK) {
        printf("# can: failed to start active node\n");
        go_to_sleep(START_RETRY_SLEEP_S);
        return;
    }
    printf("# D4 OBD-node active, bus speed %lu\n", (unsigned long)bitrate);

    size_t pid_index = 0;
    TickType_t next_dtc_check = xTaskGetTickCount();
    TickType_t next_status = xTaskGetTickCount();

    for (;;) {
        poll_pid_once(obd_pid_level1_list[pid_index]);
        pid_index = (pid_index + 1) % obd_pid_level1_count;

        if ((int32_t)(xTaskGetTickCount() - next_dtc_check) >= 0) {
            poll_dtc_once();
            next_dtc_check = xTaskGetTickCount() + pdMS_TO_TICKS(DTC_CHECK_PERIOD_MS);
        }

        if ((int32_t)(xTaskGetTickCount() - next_status) >= 0) {
            float vbat = battery_adc_read_voltage();
            uint32_t silence_s = can_driver_seconds_since_last_rx();
            printf("# status: vbat=%.2fV bus_silence=%lus\n", vbat, (unsigned long)silence_s);
            next_status = xTaskGetTickCount() + pdMS_TO_TICKS(STATUS_PERIOD_MS);

            if (silence_s >= BUS_SILENCE_SLEEP_S || vbat < VBAT_SLEEP_THRESHOLD) {
                go_to_sleep(DEEP_SLEEP_RECHECK_S);
                return; // не достигается - esp_deep_sleep_start() не возвращается
            }
        }

        if (can_driver_is_bus_off()) {
            printf("# can: bus-off, re-running autobaud\n");
            can_driver_stop_active();
            bitrate = can_driver_autodetect();
            if (can_driver_start_active(bitrate) != ESP_OK) {
                printf("# can: failed to restart active node\n");
                go_to_sleep(START_RETRY_SLEEP_S);
                return;
            }
        }
    }
}
