#pragma once

// Настраивает ADC1 на GPIO3 (делитель напряжения АКБ, см. board.h).
void battery_adc_init(void);

// Напряжение АКБ в вольтах с учётом коэффициента делителя (6x).
// Возвращает -1.0f при ошибке чтения.
float battery_adc_read_voltage(void);
