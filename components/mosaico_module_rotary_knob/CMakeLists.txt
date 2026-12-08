idf_component_register(
    SRCS "mosaico_module_rotary_knob.c"
    INCLUDE_DIRS "include"
    REQUIRES
        esp_driver_gpio
        esp_driver_rmt
        esp_timer
        led_strip
)
