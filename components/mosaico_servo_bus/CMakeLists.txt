idf_component_register(SRCS "servo_wire.c" "servo_ff.c" "servo_hd1910.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_gpio esp_driver_uart freertos
    PRIV_REQUIRES esp_hal_uart esp_hal_gpio esp_hw_support esp_rom log)
