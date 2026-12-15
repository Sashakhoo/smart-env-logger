idf_component_register(
    SRCS "main.c" "sensors.c" "cloud.c" "connectivity.c" "ui.c"
    INCLUDE_DIRS "."
    REQUIRES board oled dht22 esp_adc esp_timer esp_wifi nvs_flash
             esp_rainmaker rmaker_app_network rmaker_app_insights)
