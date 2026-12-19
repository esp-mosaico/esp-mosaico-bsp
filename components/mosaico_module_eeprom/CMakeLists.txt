idf_component_register(
    SRCS "eeprom_program.c"
    INCLUDE_DIRS "include"
    REQUIRES esp_driver_i2c mosaico_module_mgr
    PRIV_REQUIRES esp-mosaico-bsp
)
