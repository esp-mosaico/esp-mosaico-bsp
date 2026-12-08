idf_component_register(
    SRCS "mosaico_module_key_array.c"
    INCLUDE_DIRS "include"
    REQUIRES
        esp_driver_gpio
        esp_driver_rmt
        esp_rom
        led_strip
)
