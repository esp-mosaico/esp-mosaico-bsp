idf_component_register(
    SRCS "mosaico_module_lighting_ctrl_1.c"
    INCLUDE_DIRS "include"
    REQUIRES
        esp_adc
        esp_driver_gpio
        esp_driver_ledc
        esp_driver_rmt
        led_strip
)
