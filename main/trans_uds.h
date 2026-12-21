#pragma once

#include <stdbool.h>
#include "can_driver.h"

// Температура масла АКПП через UDS 0x22 к блоку 0x7E1 (ответ 0x7E9), DID
// 0x1E69, значение = raw - 40 °C (подтверждено сверкой с ThinkDiag
// 2026-12-21, см. CLAUDE.md). Только чтение: сервис 0x22 в белом списке.
#define TRANS_UDS_REQUEST_ID  0x7E1u
#define TRANS_UDS_RESPONSE_ID 0x7E9u

esp_err_t trans_uds_request(void);

// Разбирает кадр [04][62][1E][69][A] как ответ; *out_temp_c = A - 40.
// false - кадр не тот или значение вне разумных границ.
bool trans_uds_try_parse(const can_rx_item_t *frame, float *out_temp_c);
