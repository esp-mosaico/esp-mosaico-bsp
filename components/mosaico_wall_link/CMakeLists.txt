idf_component_register(
    SRCS
        "wall_link.c"
        "wall_radio_state.c"
        "wall_tilt.c"
        "wall_magnetometer.c"
        "wall_sensor_bus.c"
    INCLUDE_DIRS "include"
    REQUIRES mosaico_wall_layout mosaico_network esp-mosaico-bsp
    PRIV_REQUIRES mosaico_interaction mosaico_peer_link esp_driver_gpio esp_driver_i2c esp_timer
        esp_hw_support esp_rom freertos heap log nvs_flash
)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Werror)
