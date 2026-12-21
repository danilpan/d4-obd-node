#include "air_uds.h"

#define UDS_READ_DID          0x22
#define UDS_READ_DID_POSITIVE 0x62
#define AIR_UDS_REQUEST_ID    0x7D3u
#define AIR_UDS_RESPONSE_ID   0x7DBu

static const uint16_t s_did[AIR_PARAM_COUNT] = {0x3B07, 0xD11A};

esp_err_t air_uds_request(air_param_t p) {
    if (p >= AIR_PARAM_COUNT) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t payload[2] = {(uint8_t)(s_did[p] >> 8), (uint8_t)(s_did[p] & 0xFF)};
    return can_driver_transmit_obd(AIR_UDS_REQUEST_ID, UDS_READ_DID, payload, sizeof(payload));
}

bool air_uds_try_parse(const can_rx_item_t *frame, air_param_t p, float *out) {
    if (p >= AIR_PARAM_COUNT || frame->id != AIR_UDS_RESPONSE_ID || frame->dlc < 5) {
        return false;
    }
    if (frame->data[1] != UDS_READ_DID_POSITIVE || frame->data[2] != (uint8_t)(s_did[p] >> 8) ||
        frame->data[3] != (uint8_t)(s_did[p] & 0xFF)) {
        return false;
    }
    if (p == AIR_PARAM_PRESSURE) {
        if (frame->data[0] != 0x05 || frame->dlc < 6) {
            return false;
        }
        *out = (float)((frame->data[4] << 8) | frame->data[5]);
        return true;
    }
    if (frame->data[0] != 0x04) {
        return false;
    }
    float t = (float)frame->data[4] - 40.0f;
    if (t < -40.0f || t > 200.0f) {
        return false;
    }
    *out = t;
    return true;
}
