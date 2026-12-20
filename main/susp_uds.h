#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "can_driver.h"

// Высота подвески по углам через UDS 0x22 (ReadDataByIdentifier) к блоку
// 0x7D3, ответ с 0x7DB - см. CLAUDE.md "Высота подвески и угол руля через
// UDS на 7D3/7DB". Только чтение: сервис 0x22 в белом списке can_driver.
#define SUSP_UDS_REQUEST_ID  0x7D3u
#define SUSP_UDS_RESPONSE_ID 0x7DBu

typedef enum {
    SUSP_CORNER_FL = 0, // DID 0x3B03
    SUSP_CORNER_FR,     // DID 0x3B04
    SUSP_CORNER_RL,     // DID 0x3B05
    SUSP_CORNER_RR,     // DID 0x3B06 - не подтверждён
    SUSP_CORNER_COUNT,
} susp_corner_t;

// Запрашивает DID угла (однокадровый 03 22 hi lo).
esp_err_t susp_uds_request(susp_corner_t corner);

// Разбирает кадр как положительный ответ (62 hi lo A B) на запрос угла;
// *out_height = raw - 200. false, если кадр не тот или значение вне
// разумного диапазона (единичные выбросы блока, см. CLAUDE.md).
bool susp_uds_try_parse(const can_rx_item_t *frame, susp_corner_t corner, float *out_height);
