idf_component_register(
    SRCS "main.c" "can_driver.c" "obd_pid.c" "dtc.c" "susp_uds.c" "trans_uds.c" "air_uds.c" "health.c" "battery_adc.c" "espnow_link.c" "link_crypto.c"
    INCLUDE_DIRS "."
    REQUIRES mbedtls esp_driver_twai esp_driver_gpio esp_adc esp_timer esp_hw_support
              esp_wifi esp_event esp_netif nvs_flash
)
