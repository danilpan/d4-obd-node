// Прошивка OBD-узла D4 (CAN -> ESP-NOW). См. CLAUDE.md в корне репозитория.
//
// Автоподбор скорости шины в чистом LISTEN_ONLY (как в d4-sniffer), затем
// активный режим: round-robin опрос PID уровня 1 (режим 0x01) + периодическая
// проверка DTC (режим 0x03). Все передачи идут через can_driver_transmit_obd(),
// которая проверяет сервис по белому списку - см. CLAUDE.md "Правила
// безопасности для шины".
//
// Результаты опроса (телеметрия + DTC) кэшируются и отправляются по ESP-NOW
// дисплею после каждого полного цикла опроса / проверки DTC - см.
// espnow_link.h и d4_protocol.h (формат согласован, CLAUDE.md -> "Формат
// сообщений ESP-NOW"). Пока дисплей не запэйрен, espnow_link_send() просто
// возвращает ESP_ERR_INVALID_STATE и не отправляет ничего - в консоль
// результаты печатаются независимо от этого.
// Сон по тишине на шине / низкому напряжению - реализован.

#include <stdio.h>
#include <string.h>
#include "esp_err.h"
#include "esp_sleep.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "battery_adc.h"
#include "board.h"
#include "can_driver.h"
#include "d4_protocol.h"
#include "dtc.h"
#include "espnow_link.h"
#include "health.h"
#include "obd_pid.h"
#include "susp_uds.h"
#include "trans_uds.h"
#include "air_uds.h"

#define PID_RESPONSE_TIMEOUT_MS 150
#define DTC_CHECK_PERIOD_MS     10000
#define STATUS_PERIOD_MS        5000
#define BUS_SILENCE_SLEEP_S     30
#define VBAT_SLEEP_THRESHOLD    13.0f
#define DEEP_SLEEP_RECHECK_S    60
#define START_RETRY_SLEEP_S     10

static d4_telemetry_msg_t s_telemetry = {.type = D4_MSG_TELEMETRY};
static d4_suspension_msg_t s_susp = {.type = D4_MSG_SUSPENSION};
static d4_terrain_msg_t s_terrain_msg = {.type = D4_MSG_TERRAIN};
static d4_air_msg_t s_air_msg = {.type = D4_MSG_AIR};
static d4_trans_temp_msg_t s_trans_msg = {.type = D4_MSG_TRANS_TEMP};
static float s_last_vbat = 0.0f;

static void go_to_sleep(uint32_t seconds) {
    printf("# sleep: deep sleep for %lus\n", (unsigned long)seconds);
    can_driver_stop_active();
    esp_sleep_enable_timer_wakeup((uint64_t)seconds * 1000000ULL);
    esp_deep_sleep_start(); // не возвращается
}

static void update_telemetry_field(obd_pid_t pid, float value) {
    switch (pid) {
    case OBD_PID_ENGINE_LOAD:
        s_telemetry.engine_load_pct = value;
        s_telemetry.valid_mask |= D4_VALID_ENGINE_LOAD;
        break;
    case OBD_PID_COOLANT_TEMP:
        s_telemetry.coolant_temp_c = value;
        s_telemetry.valid_mask |= D4_VALID_COOLANT_TEMP;
        break;
    case OBD_PID_INTAKE_MAP:
        s_telemetry.intake_map_kpa = value;
        s_telemetry.valid_mask |= D4_VALID_INTAKE_MAP;
        break;
    case OBD_PID_RPM:
        s_telemetry.rpm = value;
        s_telemetry.valid_mask |= D4_VALID_RPM;
        break;
    case OBD_PID_VEHICLE_SPEED:
        s_telemetry.vehicle_speed_kmh = value;
        s_telemetry.valid_mask |= D4_VALID_VEHICLE_SPEED;
        break;
    case OBD_PID_TIMING_ADVANCE:
        s_telemetry.timing_advance_deg = value;
        s_telemetry.valid_mask |= D4_VALID_TIMING_ADVANCE;
        break;
    case OBD_PID_INTAKE_AIR_TEMP:
        s_telemetry.intake_air_temp_c = value;
        s_telemetry.valid_mask |= D4_VALID_INTAKE_AIR_TEMP;
        break;
    case OBD_PID_THROTTLE_POS:
        s_telemetry.throttle_pos_pct = value;
        s_telemetry.valid_mask |= D4_VALID_THROTTLE_POS;
        break;
    }
}

static void send_dtc_message(uint8_t source, const dtc_list_t *dtcs) {
    d4_dtc_msg_t msg = {.type = D4_MSG_DTC, .source = source, .count = dtcs->count};
    _Static_assert(sizeof(msg.codes) == sizeof(dtcs->codes), "d4_dtc_msg_t.codes must match dtc_list_t.codes layout");
    memcpy(msg.codes, dtcs->codes, sizeof(msg.codes));
    espnow_link_send(&msg, sizeof(msg));
}

// Запрашивает и печатает сохранённые DTC, ждёт ответ не дольше timeout.
// Обновляет s_telemetry.dtc_count и шлёт d4_dtc_msg_t дисплею при ответе.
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
            s_telemetry.dtc_count = dtcs.count;
            send_dtc_message(0x03, &dtcs);
            return;
        }
    }
}

// Запрашивает один PID уровня 1, печатает значение и кэширует его в
// s_telemetry, если ECU ответил вовремя.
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
            update_telemetry_field(pid, value);
            return;
        }
    }
}

// Опрашивает высоты четырёх углов и шлёт снимок дисплею. Если первый же угол
// не ответил (блок молчит/спит) - остальные пропускаются, чтобы не тормозить
// опрос PID на 4*таймаут; valid_mask тогда нулевой, дисплей покажет "--".
static void poll_suspension(void) {
    s_susp.valid_mask = 0;
    for (int c = 0; c < SUSP_CORNER_COUNT; c++) {
        bool got = false;
        if (susp_uds_request((susp_corner_t)c) == ESP_OK) {
            TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(PID_RESPONSE_TIMEOUT_MS);
            while (!got && xTaskGetTickCount() < deadline) {
                can_rx_item_t frame;
                if (!can_driver_receive(&frame, pdMS_TO_TICKS(20))) {
                    continue;
                }
                float h;
                if (susp_uds_try_parse(&frame, (susp_corner_t)c, &h)) {
                    s_susp.height[c] = h;
                    s_susp.valid_mask |= (uint8_t)(1u << c);
                    got = true;
                }
            }
        }
        if (!got && c == 0) {
            break;
        }
    }
    printf("suspension FL=%.0f FR=%.0f RL=%.0f RR=%.0f valid=0x%02x\n", s_susp.height[0], s_susp.height[1],
           s_susp.height[2], s_susp.height[3], s_susp.valid_mask);
    s_susp.seq++;
    espnow_link_send(&s_susp, sizeof(s_susp));
}

// Опрашивает температуру масла АКПП (блок 0x7E1) и шлёт дисплею; при молчании
// блока valid=0 и дисплей покажет "--".
static void poll_trans_temp(void) {
    float t = 0.0f;
    bool got = false;
    if (trans_uds_request() == ESP_OK) {
        TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(PID_RESPONSE_TIMEOUT_MS);
        while (!got && xTaskGetTickCount() < deadline) {
            can_rx_item_t frame;
            if (!can_driver_receive(&frame, pdMS_TO_TICKS(20))) {
                continue;
            }
            got = trans_uds_try_parse(&frame, &t);
        }
    }
    s_trans_msg.valid = got ? 1 : 0;
    if (got) {
        s_trans_msg.temp_c = t;
    }
    printf("trans temp=%.0f valid=%u\n", s_trans_msg.temp_c, s_trans_msg.valid);
    s_trans_msg.seq++;
    espnow_link_send(&s_trans_msg, sizeof(s_trans_msg));
}

// Опрашивает давление в канале и температуру компрессора (блок 0x7D3). Если
// первый параметр не ответил - второй пропускается (блок молчит).
static void poll_air(void) {
    s_air_msg.valid_mask = 0;
    for (int p = 0; p < AIR_PARAM_COUNT; p++) {
        bool got = false;
        float v = 0.0f;
        if (air_uds_request((air_param_t)p) == ESP_OK) {
            TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(PID_RESPONSE_TIMEOUT_MS);
            while (!got && xTaskGetTickCount() < deadline) {
                can_rx_item_t frame;
                if (!can_driver_receive(&frame, pdMS_TO_TICKS(20))) {
                    continue;
                }
                got = air_uds_try_parse(&frame, (air_param_t)p, &v);
            }
        }
        if (got && p == AIR_PARAM_PRESSURE) {
            s_air_msg.pressure_raw = (uint16_t)v;
            s_air_msg.valid_mask |= D4_AIR_PRESSURE;
        } else if (got) {
            s_air_msg.comp_temp_c = v;
            s_air_msg.valid_mask |= D4_AIR_COMP_TEMP;
        }
        if (!got && p == 0) {
            break;
        }
    }
    printf("air pressure=%u comp=%.0f valid=0x%02x\n", s_air_msg.pressure_raw, s_air_msg.comp_temp_c,
           s_air_msg.valid_mask);
    s_air_msg.seq++;
    espnow_link_send(&s_air_msg, sizeof(s_air_msg));
}

void app_main(void) {
    printf("# D4 OBD-node v0.1 starting...\n");

    can_driver_rs_init();
    battery_adc_init();
    if (espnow_link_init(NULL) != ESP_OK) {
        printf("# espnow: init failed, continuing without it\n");
    }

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

        if (pid_index == 0) {
            // Полный цикл опроса PID уровня 1 завершён - шлём снимок дисплею.
            s_telemetry.seq++;
            s_telemetry.vbat_v = s_last_vbat;
            s_telemetry.flags = 0;
            if (s_telemetry.dtc_count > 0) {
                s_telemetry.flags |= D4_FLAG_DTC_PRESENT;
            }
            if (s_last_vbat > 0.0f && s_last_vbat < VBAT_SLEEP_THRESHOLD) {
                s_telemetry.flags |= D4_FLAG_LOW_BATTERY;
            }
            espnow_link_send(&s_telemetry, sizeof(s_telemetry));
            poll_suspension();
            poll_trans_temp();
            poll_air();
            s_terrain_msg.valid = can_driver_terrain(&s_terrain_msg.raw) ? 1 : 0;
            s_terrain_msg.seq++;
            espnow_link_send(&s_terrain_msg, sizeof(s_terrain_msg));
        }

        if ((int32_t)(xTaskGetTickCount() - next_dtc_check) >= 0) {
            poll_dtc_once();
            next_dtc_check = xTaskGetTickCount() + pdMS_TO_TICKS(DTC_CHECK_PERIOD_MS);
        }

        if ((int32_t)(xTaskGetTickCount() - next_status) >= 0) {
            s_last_vbat = battery_adc_read_voltage();
            uint32_t silence_s = can_driver_seconds_since_last_rx();
            health_tick(s_telemetry.seq);
            printf("# status: vbat=%.2fV bus_silence=%lus\n", s_last_vbat, (unsigned long)silence_s);
            next_status = xTaskGetTickCount() + pdMS_TO_TICKS(STATUS_PERIOD_MS);

            if (silence_s >= BUS_SILENCE_SLEEP_S || s_last_vbat < VBAT_SLEEP_THRESHOLD) {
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
