idf_component_register(SRCS "main.c" "vision.c"
                       INCLUDE_DIRS "."
                       REQUIRES esp_driver_gpio esp_driver_i2c esp_driver_spi esp_driver_ledc
                                esp_adc esp_wifi esp_netif esp_event esp_timer nvs_flash lwip
                                mbedtls espressif__mqtt espressif__cjson joltwallet__littlefs
                                espressif__esp_new_jpeg)
