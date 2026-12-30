idf_component_register(
    SRCS "main.c" "cal_gauge.c" "cal_recorder.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES
        esp-mosaico-bsp
        mosaico_nand_storage
        esp_driver_i2c
        esp_lcd
        esp_pm
        esp_timer
        heap
)
