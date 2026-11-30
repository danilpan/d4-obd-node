#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "can_driver.h"

// PID уровня 1 (см. CLAUDE.md -> "Данные"), режим 0x01 ("текущие данные").
typedef enum {
    OBD_PID_ENGINE_LOAD = 0x04,     // %
    OBD_PID_COOLANT_TEMP = 0x05,    // °C
    OBD_PID_INTAKE_MAP = 0x0B,      // кПа
    OBD_PID_RPM = 0x0C,             // об/мин
    OBD_PID_VEHICLE_SPEED = 0x0D,   // км/ч
    OBD_PID_TIMING_ADVANCE = 0x0E,  // ° до ВМТ
    OBD_PID_INTAKE_AIR_TEMP = 0x0F, // °C
    OBD_PID_THROTTLE_POS = 0x11,    // %
} obd_pid_t;

// Список опрашиваемых PID уровня 1, в порядке round-robin опроса.
extern const obd_pid_t obd_pid_level1_list[];
extern const size_t obd_pid_level1_count;

const char *obd_pid_name(obd_pid_t pid);
const char *obd_pid_unit(obd_pid_t pid);

// Отправляет функциональный запрос режима 0x01 для данного PID.
esp_err_t obd_pid_request(obd_pid_t pid);

// Пытается разобрать принятый кадр как положительный ответ на запрос pid
// (ID в диапазоне ответов ECU, режим 0x41, эхо PID). true и *out_value при
// успехе, false если кадр - не тот ответ (не ошибка, просто "не это").
bool obd_pid_try_parse(const can_rx_item_t *frame, obd_pid_t pid, float *out_value);
