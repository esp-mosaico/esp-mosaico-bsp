idf_component_register(
    SRCS "mosaico_module_dual_nfc.c"
    INCLUDE_DIRS "include"
    REQUIRES
        esp_driver_gpio
        esp_driver_i2c
        esp_driver_rmt
        esp_timer
        led_strip
)
