idf_component_register(SRCS "main.c" "vision_yolo.cpp"
                       INCLUDE_DIRS "."
                       REQUIRES driver esp_adc esp_wifi esp_netif esp_event nvs_flash
                                espressif__mqtt espressif__cjson esp_timer esp_psram mbedtls)