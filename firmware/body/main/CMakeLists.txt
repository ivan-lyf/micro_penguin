idf_component_register(SRCS main.cpp hardware.cpp INCLUDE_DIRS .
    REQUIRES shared esp_driver_uart esp_driver_i2c esp_driver_gpio esp_driver_ledc
             esp_adc esp_partition esp_timer console)
