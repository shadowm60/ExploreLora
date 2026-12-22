idf_component_register(
    SRCS "zwave.c" "sensors.c" "spectrum.c" "sensors.c" "zwave.c" "wmbus.c" "web.c" "wifi_mgr.c" "ota.c" "main.c" "sx1276.c" "sh1106.c"
    INCLUDE_DIRS "."
    REQUIRES esp_driver_spi esp_driver_i2c esp_driver_gpio esp_timer
             esp_wifi esp_netif esp_event nvs_flash esp_http_server
             app_update esp_app_format bootloader_support
)
