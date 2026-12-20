idf_component_register(
    SRCS "mosaico_module_touch_exp.c"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES esp_timer
    REQUIRES
        esp_adc
        esp_driver_gpio
        esp_driver_rmt
        esp_driver_touch_sens
        hal
        led_strip
)
