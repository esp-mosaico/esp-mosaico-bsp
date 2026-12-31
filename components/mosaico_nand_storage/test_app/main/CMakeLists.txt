idf_component_register(
    SRCS "test_app_main.c" "nand_test_common.c" "test_nand_raw.c" "test_nand_storage.c" "test_nand_manual.c"
         "test_nand_copy_faults.c" "test_nand_power_loss.c"
    PRIV_INCLUDE_DIRS "." "../../private" "../../../espressif__spi_nand_flash/priv_include"
    PRIV_REQUIRES unity esp_timer esp_driver_spi esp_driver_gpio nvs_flash mosaico_nand_storage espressif__spi_nand_flash espressif__dhara joltwallet__littlefs
    WHOLE_ARCHIVE
)

# Fault injection for test_nand_copy_faults.c; the wrappers pass through when no test is active.
foreach(symbol nand_copy nand_prog nand_read nand_mark_bad nand_is_bad spi_nand_read_page spi_nand_program_load spi_nand_program_execute
               spi_nand_erase_block spi_nand_read_register spi_nand_reset dhara_map_read dhara_journal_read_meta
               dhara_nand_read dhara_nand_prog dhara_nand_copy dhara_nand_erase dhara_nand_is_bad dhara_nand_is_free dhara_nand_mark_bad)
    target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=${symbol}")
endforeach()
