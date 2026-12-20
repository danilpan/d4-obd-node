#include "susp_uds.h"

#define UDS_READ_DID          0x22
#define UDS_READ_DID_POSITIVE 0x62
#define SUSP_HEIGHT_OFFSET    200
// Отсечка выбросов: на стоящей машине значения около 0..~100; блок изредка
// отвечает мусором (см. выброс 0x132B на руле). Границы с запасом.
#define SUSP_HEIGHT_MIN (-150.0f)
#define SUSP_HEIGHT_MAX (400.0f)

static const uint16_t s_did[SUSP_CORNER_COUNT] = {0x3B03, 0x3B04, 0x3B05, 0x3B06};

esp_err_t susp_uds_request(susp_corner_t corner) {
    if (corner >= SUSP_CORNER_COUNT) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t payload[2] = {(uint8_t)(s_did[corner] >> 8), (uint8_t)(s_did[corner] & 0xFF)};
    return can_driver_transmit_obd(SUSP_UDS_REQUEST_ID, UDS_READ_DID, payload, sizeof(payload));
}

bool susp_uds_try_parse(const can_rx_item_t *frame, susp_corner_t corner, float *out_height) {
    if (corner >= SUSP_CORNER_COUNT || frame->id != SUSP_UDS_RESPONSE_ID || frame->dlc < 6) {
        return false;
    }
    // [PCI=05][62][hi][lo][A][B]
    if (frame->data[0] != 0x05 || frame->data[1] != UDS_READ_DID_POSITIVE ||
        frame->data[2] != (uint8_t)(s_did[corner] >> 8) ||
        frame->data[3] != (uint8_t)(s_did[corner] & 0xFF)) {
        return false;
    }
    uint16_t raw = (uint16_t)((frame->data[4] << 8) | frame->data[5]);
    float h = (float)raw - SUSP_HEIGHT_OFFSET;
    if (h < SUSP_HEIGHT_MIN || h > SUSP_HEIGHT_MAX) {
        return false;
    }
    *out_height = h;
    return true;
}
