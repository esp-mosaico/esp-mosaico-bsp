idf_component_register(
    SRCS "mosaico_module_ir_env.c"
    INCLUDE_DIRS "include"
    REQUIRES
        esp_adc
        esp_driver_gpio
        esp_driver_i2c
        esp_driver_rmt
        esp_timer
)
