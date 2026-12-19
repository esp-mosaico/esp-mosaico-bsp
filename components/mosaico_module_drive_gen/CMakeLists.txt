idf_component_register(
    SRCS "mosaico_module_drive_gen.c"
    INCLUDE_DIRS "include"
    REQUIRES
        esp_adc
        esp_driver_gpio
        esp_driver_mcpwm
        esp_driver_pcnt
        esp_timer
)
