#pragma once

// Распиновка ESP32-C3 SuperMini, см. CLAUDE.md -> "Распиновка ESP32-C3 SuperMini"
// (та же, что у сниффера - модуль узла использует ту же схему).
#define BOARD_CAN_TX_GPIO   GPIO_NUM_4   // -> CTX трансивера
#define BOARD_CAN_RX_GPIO   GPIO_NUM_5   // <- CRX трансивера
#define BOARD_CAN_RS_GPIO   GPIO_NUM_6   // -> RS трансивера (ножка 8 SN65HVD230)
#define BOARD_VBAT_ADC_GPIO GPIO_NUM_3   // <- делитель напряжения АКБ

// RS=1 -> standby (передатчик выключен, приёмник работает), RS=0 -> нормальный режим.
// В отличие от сниффера, узел не только слушает, но и передаёт диагностические
// запросы - поэтому standby снимается после того, как автоподбор скорости (в
// чистом listen-only) нашёл рабочую скорость шины, и возвращается перед сном.
#define BOARD_CAN_RS_STANDBY 1
#define BOARD_CAN_RS_ACTIVE  0
