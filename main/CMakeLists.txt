idf_component_register(
    SRCS "main.c" "can_driver.c" "obd_pid.c" "dtc.c" "battery_adc.c"
    INCLUDE_DIRS "."
    REQUIRES esp_driver_twai esp_driver_gpio esp_adc esp_timer esp_hw_support
)
