idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES esp-mosaico-bsp mosaico_wall_link mosaico_wall_touch esp_driver_gpio esp_timer heap nvs_flash
)
