idf_component_register(
    SRCS
        "wall_link.c"
        "wall_link_decide.c"
        "wall_link_radio.c"
        "wall_link_sensor.c"
        "wall_zero_store.c"
        "wall_radio_state.c"
        "wall_tilt.c"
        "wall_magnetometer.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "private_include"
    REQUIRES mosaico_interaction mosaico_wall_layout mosaico_network esp-mosaico-bsp
    PRIV_REQUIRES mosaico_peer_link esp_timer esp_hw_support esp_rom freertos heap log nvs_flash
)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Werror)
