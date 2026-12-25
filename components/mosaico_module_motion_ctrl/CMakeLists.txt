idf_component_register(
    SRCS
        "mosaico_module_motion_ctrl.c"
        "servo_bus/servo_wire.c"
        "servo_bus/servo_ff.c"
        "servo_bus/servo_hd1910.c"
    INCLUDE_DIRS "include"
    REQUIRES
        esp_driver_gpio
        esp_driver_ledc
        esp_driver_mcpwm
        esp_driver_uart
    PRIV_REQUIRES freertos esp_hal_uart esp_hal_gpio esp_hw_support esp_rom log
)
