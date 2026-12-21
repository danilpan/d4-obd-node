#include "trans_uds.h"

#define UDS_READ_DID          0x22
#define UDS_READ_DID_POSITIVE 0x62
#define TRANS_DID_HI          0x1E
#define TRANS_DID_LO          0x69
#define TRANS_TEMP_OFFSET     40
#define TRANS_TEMP_MIN        (-40.0f)
#define TRANS_TEMP_MAX        (200.0f)

esp_err_t trans_uds_request(void) {
    uint8_t payload[2] = {TRANS_DID_HI, TRANS_DID_LO};
    return can_driver_transmit_obd(TRANS_UDS_REQUEST_ID, UDS_READ_DID, payload, sizeof(payload));
}

bool trans_uds_try_parse(const can_rx_item_t *frame, float *out_temp_c) {
    if (frame->id != TRANS_UDS_RESPONSE_ID || frame->dlc < 5) {
        return false;
    }
    if (frame->data[0] != 0x04 || frame->data[1] != UDS_READ_DID_POSITIVE || frame->data[2] != TRANS_DID_HI ||
        frame->data[3] != TRANS_DID_LO) {
        return false;
    }
    float t = (float)frame->data[4] - TRANS_TEMP_OFFSET;
    if (t < TRANS_TEMP_MIN || t > TRANS_TEMP_MAX) {
        return false;
    }
    *out_temp_c = t;
    return true;
}
