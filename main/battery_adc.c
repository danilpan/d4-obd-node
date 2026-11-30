#include "battery_adc.h"

#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

// Коэффициент делителя 100кОм + 20кОм на массу (см. CLAUDE.md, "Модуль питания
// OBD-узла"): (100к+20к)/20к = 6. 12,6В -> ~2,1В, 14,4В -> ~2,4В на входе АЦП.
#define BATTERY_DIVIDER_RATIO 6.0f
#define BATTERY_ADC_CHANNEL   ADC_CHANNEL_3
#define BATTERY_ADC_ATTEN     ADC_ATTEN_DB_12

static adc_oneshot_unit_handle_t s_adc_handle;
static adc_cali_handle_t s_cali_handle;
static bool s_cali_ok = false;

void battery_adc_init(void) {
    adc_oneshot_unit_init_cfg_t unit_cfg = {.unit_id = ADC_UNIT_1};
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &s_adc_handle));

    adc_oneshot_chan_cfg_t chan_cfg = {
        .bitwidth = ADC_BITWIDTH_DEFAULT,
        .atten = BATTERY_ADC_ATTEN,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc_handle, BATTERY_ADC_CHANNEL, &chan_cfg));

    adc_cali_curve_fitting_config_t cali_cfg = {
        .unit_id = ADC_UNIT_1,
        .chan = BATTERY_ADC_CHANNEL,
        .atten = BATTERY_ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH_DEFAULT,
    };
    s_cali_ok = adc_cali_create_scheme_curve_fitting(&cali_cfg, &s_cali_handle) == ESP_OK;
}

float battery_adc_read_voltage(void) {
    int raw = 0;
    if (adc_oneshot_read(s_adc_handle, BATTERY_ADC_CHANNEL, &raw) != ESP_OK) {
        return -1.0f;
    }

    if (s_cali_ok) {
        int mv = 0;
        if (adc_cali_raw_to_voltage(s_cali_handle, raw, &mv) == ESP_OK) {
            return (mv / 1000.0f) * BATTERY_DIVIDER_RATIO;
        }
    }

    // Без калибровки - грубая оценка по номинальному питанию 3,3В.
    return (raw / 4095.0f) * 3.3f * BATTERY_DIVIDER_RATIO;
}
