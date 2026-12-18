idf_component_register(
    SRCS "mosaico_module_motion_ctrl.c"
    INCLUDE_DIRS "include"
    REQUIRES
        esp_driver_gpio
        esp_driver_ledc
        esp_driver_mcpwm
)
