#pragma once

#include <stdbool.h>
#include "can_driver.h"

// Пневмосистема через UDS 0x22 к блоку 0x7D3 (ответ 0x7DB), подтверждено
// сверкой с ThinkDiag 2026-12-21 (см. CLAUDE.md):
//   0x3B07 - давление в канале, 2 байта, raw как есть (единицы не определены)
//   0xD11A - температура компрессора, 1 байт, raw - 40 °C
// Только чтение: сервис 0x22 в белом списке can_driver.
typedef enum {
    AIR_PARAM_PRESSURE = 0,
    AIR_PARAM_COMPRESSOR_TEMP,
    AIR_PARAM_COUNT,
} air_param_t;

esp_err_t air_uds_request(air_param_t p);

// Разбирает кадр как ответ на запрос параметра. *out - сырое давление
// (AIR_PARAM_PRESSURE) или °C (AIR_PARAM_COMPRESSOR_TEMP).
bool air_uds_try_parse(const can_rx_item_t *frame, air_param_t p, float *out);
