idf_component_register(SRCS main.cpp audio.cpp vision.cpp pc_link.cpp INCLUDE_DIRS .
    EMBED_FILES ../voice/voice.bin
    REQUIRES shared esp_driver_uart esp_driver_i2s esp_driver_gpio esp_wifi esp_netif
             esp_event nvs_flash esp_timer console lwip esp-sr esp32-camera pedestrian_detect)
