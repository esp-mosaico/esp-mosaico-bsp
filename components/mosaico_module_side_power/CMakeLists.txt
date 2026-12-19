idf_component_register(
    SRCS "mosaico_module_side_power.c"
    INCLUDE_DIRS "include"
    REQUIRES
        esp_adc
        esp_driver_gpio
        esp_timer
)
