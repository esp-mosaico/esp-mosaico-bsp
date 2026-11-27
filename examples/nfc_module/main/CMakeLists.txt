idf_component_register(
    SRCS
        "main.c"
        "ndef_type2.c"
        "nfc_driver.c"
        "nfc_ui.c"
        "fsv9512.c"
        "ws1850s.c"
    INCLUDE_DIRS "."
)

if(CONFIG_ULP_COPROC_TYPE_LP_CORE)
    set(ulp_app_name lp_core_nfc)
    set(ulp_lp_core_sources "lp_core/main.c")
    set(ulp_exp_dep_srcs "main.c")
    ulp_embed_binary(${ulp_app_name} "${ulp_lp_core_sources}" "${ulp_exp_dep_srcs}")
endif()
