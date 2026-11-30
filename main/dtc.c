#include "dtc.h"

#include <stdio.h>

#define OBD_MODE_03_REQUEST   0x03
#define OBD_MODE_03_RESPONSE  0x43
#define OBD_MODE_07_REQUEST   0x07
#define OBD_MODE_07_RESPONSE  0x47

esp_err_t dtc_request_stored(void) {
    return can_driver_transmit_obd(CAN_OBD_FUNCTIONAL_REQUEST_ID, OBD_MODE_03_REQUEST, NULL, 0);
}

esp_err_t dtc_request_pending(void) {
    return can_driver_transmit_obd(CAN_OBD_FUNCTIONAL_REQUEST_ID, OBD_MODE_07_REQUEST, NULL, 0);
}

// Один DTC кодируется двумя байтами (SAE J2012):
// b0[7:6] = буква (00=P,01=C,10=B,11=U), b0[5:4] = первая цифра (0-3),
// b0[3:0] = вторая цифра, b1 = третья и четвёртая цифры (целый байт).
static void decode_one(uint8_t b0, uint8_t b1, char out[DTC_CODE_LEN]) {
    static const char letters[4] = {'P', 'C', 'B', 'U'};
    snprintf(out, DTC_CODE_LEN, "%c%u%X%02X", letters[(b0 >> 6) & 0x3], (b0 >> 4) & 0x3, b0 & 0x0F, b1);
}

bool dtc_try_parse(const can_rx_item_t *frame, dtc_list_t *out) {
    if (frame->id < CAN_OBD_RESPONSE_ID_MIN || frame->id > CAN_OBD_RESPONSE_ID_MAX) {
        return false;
    }
    if (frame->dlc < 1) {
        return false;
    }
    uint8_t mode = frame->data[1];
    if (mode != OBD_MODE_03_RESPONSE && mode != OBD_MODE_07_RESPONSE) {
        return false;
    }

    uint8_t pci = frame->data[0];
    if (pci < 1) {
        return false;
    }
    uint8_t data_len = pci - 1; // байт после mode
    if (data_len % 2 != 0) {
        return false; // некорректный ответ - коды идут парами байт
    }

    uint8_t count = data_len / 2;
    if (count > DTC_MAX_CODES) {
        // Многокадровый ISO-TP ответ (first frame) - пока не разбираем, см. dtc.h.
        return false;
    }

    out->count = count;
    for (uint8_t i = 0; i < count; i++) {
        decode_one(frame->data[2 + i * 2], frame->data[3 + i * 2], out->codes[i]);
    }
    return true;
}
