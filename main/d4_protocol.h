#pragma once

#include <stdint.h>

// Протокол ESP-NOW узел (d4-obd-node) <-> дисплей (d4-display). См. CLAUDE.md
// -> "Формат сообщений ESP-NOW".
//
// ВНИМАНИЕ: этот файл должен быть побайтово одинаковым в d4-obd-node и
// d4-display - это два отдельных git-репозитория без общей библиотеки,
// синхронизировать вручную при изменении формата.

#define D4_ESPNOW_CHANNEL 1

typedef enum {
    D4_MSG_TELEMETRY     = 0x01, // узел -> дисплей, раз в полный цикл опроса PID уровня 1
    D4_MSG_DTC           = 0x02, // узел -> дисплей, после каждой проверки DTC (режим 0x03)
    D4_MSG_SUSPENSION    = 0x03, // узел -> дисплей, раз в цикл опроса высот подвески (UDS 0x22 к 0x7D3)
    D4_MSG_TERRAIN       = 0x04, // узел -> дисплей, режим Terrain Response (широковещательный кадр 0x422)
    D4_MSG_TRANS_TEMP    = 0x05, // узел -> дисплей, температура масла АКПП (UDS 0x22 к 0x7E1)
    D4_MSG_AIR           = 0x06, // узел -> дисплей, давление в канале и температура компрессора (UDS 0x22 к 0x7D3)
    D4_MSG_PAIR_REQUEST  = 0x10, // broadcast, открытым текстом, только в режиме пэйринга
    D4_MSG_PAIR_RESPONSE = 0x11, // unicast, открытым текстом, только в режиме пэйринга
} d4_msg_type_t;

// Биты valid_mask - в порядке obd_pid_level1_list узла (main.c). Бит не
// установлен = ECU ещё не ответил на этот PID с момента старта узла (поле
// хранит последнее известное значение, но на него пока нельзя полагаться).
#define D4_VALID_ENGINE_LOAD     (1 << 0)
#define D4_VALID_COOLANT_TEMP    (1 << 1)
#define D4_VALID_INTAKE_MAP      (1 << 2)
#define D4_VALID_RPM             (1 << 3)
#define D4_VALID_VEHICLE_SPEED   (1 << 4)
#define D4_VALID_TIMING_ADVANCE  (1 << 5)
#define D4_VALID_INTAKE_AIR_TEMP (1 << 6)
#define D4_VALID_THROTTLE_POS    (1 << 7)

#define D4_FLAG_DTC_PRESENT (1 << 0) // dtc_count > 0 на момент отправки
#define D4_FLAG_LOW_BATTERY (1 << 1) // vbat_v ниже порога сна узла (см. CLAUDE.md)
#define D4_FLAG_BUS_QUIET   (1 << 2) // шина молчит, узел скоро уйдёт в сон

typedef struct __attribute__((packed)) {
    uint8_t type;      // D4_MSG_TELEMETRY
    uint8_t seq;        // инкремент на каждое сообщение - детект потерь/протухания на дисплее
    uint8_t valid_mask; // см. D4_VALID_* выше
    float engine_load_pct;    // PID 0x04
    float coolant_temp_c;     // PID 0x05
    float intake_map_kpa;     // PID 0x0B
    float rpm;                // PID 0x0C
    float vehicle_speed_kmh;  // PID 0x0D
    float timing_advance_deg; // PID 0x0E
    float intake_air_temp_c;  // PID 0x0F
    float throttle_pos_pct;   // PID 0x11
    float vbat_v;
    uint8_t dtc_count;
    uint8_t flags; // см. D4_FLAG_* выше
} d4_telemetry_msg_t;

#define D4_DTC_MAX_CODES 3 // совпадает с DTC_MAX_CODES в dtc.h узла
#define D4_DTC_CODE_LEN  6 // "P0301" + '\0', совпадает с DTC_CODE_LEN в dtc.h узла

typedef struct __attribute__((packed)) {
    uint8_t type;   // D4_MSG_DTC
    uint8_t source; // 0x03 (текущие) или 0x07 (ожидающие) - как dtc_request_stored()/dtc_request_pending()
    uint8_t count;  // 0..D4_DTC_MAX_CODES
    char codes[D4_DTC_MAX_CODES][D4_DTC_CODE_LEN];
} d4_dtc_msg_t;

// Высота подвески по углам. Источник - UDS 0x22 к блоку 0x7D3 (ответ 0x7DB),
// DID 0x3B03 (FL), 0x3B04 (FR), 0x3B05 (RL), 0x3B06 (RR, НЕ подтверждён - см.
// CLAUDE.md "Высота подвески и угол руля через UDS"). Значение = raw - 200,
// единицы (мм или условные) не определены. Бит valid_mask установлен, только
// если угол ответил в ЭТОМ цикле опроса (в отличие от telemetry - не "когда-либо").
#define D4_SUSP_FL (1 << 0)
#define D4_SUSP_FR (1 << 1)
#define D4_SUSP_RL (1 << 2)
#define D4_SUSP_RR (1 << 3)

typedef struct __attribute__((packed)) {
    uint8_t type;       // D4_MSG_SUSPENSION
    uint8_t seq;
    uint8_t valid_mask; // D4_SUSP_*
    float height[4];    // FL, FR, RL, RR
} d4_suspension_msg_t;

// Режим Terrain Response - из широковещательного кадра ID 0x422, байт 7 (см.
// CLAUDE.md "Кандидаты сигналов"). Узел не запрашивает его, а пассивно
// запоминает последнее значение.
#define D4_TERRAIN_RAW_GENERAL 0x60 // обычный
#define D4_TERRAIN_RAW_GGS     0x61 // трава/гравий/снег
#define D4_TERRAIN_RAW_SAND    0x63
#define D4_TERRAIN_RAW_MUD     0x64 // грязь/колея
#define D4_TERRAIN_RAW_ROCK    0x6B // камни

typedef struct __attribute__((packed)) {
    uint8_t type;  // D4_MSG_TERRAIN
    uint8_t seq;
    uint8_t valid; // 1 - кадр 0x422 был недавно; 0 - нет данных
    uint8_t raw;   // D4_TERRAIN_RAW_*; неизвестное значение дисплей показывает как "--"
} d4_terrain_msg_t;

// Температура масла АКПП, °C. Источник: UDS 0x22, блок 0x7E1/0x7E9, DID
// 0x1E69, raw-40. Узел шлёт после каждого полного цикла опроса PID.
typedef struct __attribute__((packed)) {
    uint8_t type;  // D4_MSG_TRANS_TEMP
    uint8_t seq;
    uint8_t valid; // 1 - значение свежее
    float temp_c;
} d4_trans_temp_msg_t;

// Пневмосистема. valid_mask: бит0 - давление, бит1 - температура компрессора
// (установлен, только если параметр ответил в этом цикле). Давление - сырое
// значение DID 0x3B07 (единицы не определены, на покое ~300); температура °C.
#define D4_AIR_PRESSURE (1 << 0)
#define D4_AIR_COMP_TEMP (1 << 1)

typedef struct __attribute__((packed)) {
    uint8_t type; // D4_MSG_AIR
    uint8_t seq;
    uint8_t valid_mask;
    uint16_t pressure_raw;
    float comp_temp_c;
} d4_air_msg_t;

#define D4_PAIR_NONCE_LEN 8
#define D4_PAIR_LMK_LEN   16 // = ESP_NOW_KEY_LEN

// Пэйринг идёт открытым текстом (см. espnow_link.c) - это осознанный
// компромисс: безопасность держится на физическом присутствии в узком окне
// пэйринга, а не на секретности самого обмена. nonce в PAIR_REQUEST сейчас не
// проверяется на стороне получателя (анти-replay не требуется в этой модели
// угроз) - зарезервирован на будущее.
typedef struct __attribute__((packed)) {
    uint8_t type;                    // D4_MSG_PAIR_REQUEST / D4_MSG_PAIR_RESPONSE
    uint8_t nonce[D4_PAIR_NONCE_LEN]; // только в PAIR_REQUEST
    uint8_t lmk[D4_PAIR_LMK_LEN];     // только в PAIR_RESPONSE; в PAIR_REQUEST - нули
} d4_pair_msg_t;
