#include "obd_pid.h"

#include <stddef.h>

#define OBD_MODE_01_REQUEST  0x01
#define OBD_MODE_01_RESPONSE 0x41

const obd_pid_t obd_pid_level1_list[] = {
    OBD_PID_RPM,
    OBD_PID_VEHICLE_SPEED,
    OBD_PID_COOLANT_TEMP,
    OBD_PID_INTAKE_MAP,
    OBD_PID_INTAKE_AIR_TEMP,
    OBD_PID_ENGINE_LOAD,
    OBD_PID_THROTTLE_POS,
    OBD_PID_TIMING_ADVANCE,
};
const size_t obd_pid_level1_count = sizeof(obd_pid_level1_list) / sizeof(obd_pid_level1_list[0]);

const char *obd_pid_name(obd_pid_t pid) {
    switch (pid) {
        case OBD_PID_ENGINE_LOAD:    return "engine_load";
        case OBD_PID_COOLANT_TEMP:   return "coolant_temp";
        case OBD_PID_INTAKE_MAP:     return "intake_map";
        case OBD_PID_RPM:            return "rpm";
        case OBD_PID_VEHICLE_SPEED:  return "speed";
        case OBD_PID_TIMING_ADVANCE: return "timing_advance";
        case OBD_PID_INTAKE_AIR_TEMP:return "intake_air_temp";
        case OBD_PID_THROTTLE_POS:   return "throttle_pos";
        default:                     return "?";
    }
}

const char *obd_pid_unit(obd_pid_t pid) {
    switch (pid) {
        case OBD_PID_ENGINE_LOAD:
        case OBD_PID_THROTTLE_POS:
            return "%";
        case OBD_PID_COOLANT_TEMP:
        case OBD_PID_INTAKE_AIR_TEMP:
            return "C";
        case OBD_PID_INTAKE_MAP:
            return "kPa";
        case OBD_PID_RPM:
            return "rpm";
        case OBD_PID_VEHICLE_SPEED:
            return "km/h";
        case OBD_PID_TIMING_ADVANCE:
            return "deg";
        default:
            return "";
    }
}

esp_err_t obd_pid_request(obd_pid_t pid) {
    uint8_t payload[1] = {(uint8_t)pid};
    return can_driver_transmit_obd(CAN_OBD_FUNCTIONAL_REQUEST_ID, OBD_MODE_01_REQUEST, payload, sizeof(payload));
}

// Формулы по SAE J1979 для режима 0x01. A = data[0], B = data[1] (байты
// после эхо-PID).
static bool decode(obd_pid_t pid, const uint8_t *data, uint8_t len, float *out_value) {
    switch (pid) {
        case OBD_PID_RPM:
            if (len < 2) return false;
            *out_value = ((data[0] * 256) + data[1]) / 4.0f;
            return true;
        case OBD_PID_VEHICLE_SPEED:
            if (len < 1) return false;
            *out_value = data[0];
            return true;
        case OBD_PID_COOLANT_TEMP:
        case OBD_PID_INTAKE_AIR_TEMP:
            if (len < 1) return false;
            *out_value = (float)data[0] - 40.0f;
            return true;
        case OBD_PID_INTAKE_MAP:
            if (len < 1) return false;
            *out_value = data[0];
            return true;
        case OBD_PID_ENGINE_LOAD:
        case OBD_PID_THROTTLE_POS:
            if (len < 1) return false;
            *out_value = data[0] * 100.0f / 255.0f;
            return true;
        case OBD_PID_TIMING_ADVANCE:
            if (len < 1) return false;
            *out_value = data[0] / 2.0f - 64.0f;
            return true;
        default:
            return false;
    }
}

bool obd_pid_try_parse(const can_rx_item_t *frame, obd_pid_t pid, float *out_value) {
    if (frame->id < CAN_OBD_RESPONSE_ID_MIN || frame->id > CAN_OBD_RESPONSE_ID_MAX) {
        return false;
    }
    // data: [PCI][0x41][echoed PID][A][B]...
    if (frame->dlc < 3) {
        return false;
    }
    if (frame->data[1] != OBD_MODE_01_RESPONSE || frame->data[2] != (uint8_t)pid) {
        return false;
    }
    uint8_t pci = frame->data[0];
    uint8_t avail = (pci >= 2) ? (uint8_t)(pci - 2) : 0; // байтов данных после PID
    return decode(pid, &frame->data[3], avail, out_value);
}
