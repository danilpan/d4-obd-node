#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"

// OBD-II: функциональный запрос (всем ECU сразу) и диапазон ответов.
#define CAN_OBD_FUNCTIONAL_REQUEST_ID 0x7DFu
#define CAN_OBD_RESPONSE_ID_MIN       0x7E8u
#define CAN_OBD_RESPONSE_ID_MAX       0x7EFu

// Принятый кадр, скопированный из ISR в очередь для обработки в задаче.
typedef struct {
    uint32_t id;
    bool extd;
    uint8_t dlc;
    uint8_t data[8];
} can_rx_item_t;

// Настраивает RS трансивера на GPIO6 как выход и сразу переводит его в
// standby. Вызывать один раз при старте, до всего остального.
void can_driver_rs_init(void);

// Слушает шину в чистом LISTEN_ONLY (RS остаётся в standby, в шину ничего не
// передаётся), перебирая 500k/250k/125k/1M, пока не найдёт рабочую скорость.
// Крутится бесконечно, если шина молчит. Возвращает скорость в бит/с.
uint32_t can_driver_autodetect(void);

// Поднимает активный узел (TX+RX) на найденной скорости и снимает RS со
// standby. Вызывать после can_driver_autodetect().
esp_err_t can_driver_start_active(uint32_t bitrate);

// Останавливает активный узел и возвращает RS в standby (перед сном или
// перед повторным автоподбором после bus-off).
void can_driver_stop_active(void);

// Принять один кадр из внутренней очереди (наполняется в ISR), блокируясь
// не дольше timeout. true, если кадр получен.
bool can_driver_receive(can_rx_item_t *out, TickType_t timeout);

// Единственный путь передачи в шину - см. "Правила безопасности для шины" в
// CLAUDE.md. Собирает кадр [PCI][service][payload...], дополняет нулями до
// 8 байт и передаёт, ТОЛЬКО если service входит в белый список диагностических
// сервисов (OBD 0x01/0x03/0x04/0x07, UDS 0x22/0x3E). Иначе - ESP_ERR_NOT_SUPPORTED,
// кадр не уходит в шину. Это единственная функция передачи в модуле - вызывающий
// код не может собрать и отправить кадр в обход проверки.
esp_err_t can_driver_transmit_obd(uint32_t id, uint8_t service, const uint8_t *payload, size_t payload_len);

// true, если контроллер ушёл в BUS_OFF.
bool can_driver_is_bus_off(void);

// Секунды с момента последнего принятого кадра - для детектора тишины шины
// (критерий сна наряду с напряжением АКБ, см. CLAUDE.md).
uint32_t can_driver_seconds_since_last_rx(void);

// Последний режим Terrain Response (кадр 0x422, байт 7), пойманный пассивно.
// false - кадра не было последние ~3 с.
bool can_driver_terrain(uint8_t *raw);
