idf_component_register(
    SRCS
        "main.c"
        "edu_kit_common.c"
        "mod_key_array.c"
        "mod_touch_exp.c"
        "mod_motion_ctrl.c"
        "mod_lighting_ctrl_1.c"
        "mod_rotary_knob.c"
        "mod_drive_gen.c"
        "mod_ir_env.c"
        "mod_lighting_ctrl_2.c"
        "mod_side_power.c"
        "mod_dual_nfc.c"
    INCLUDE_DIRS
        "."
    PRIV_REQUIRES mosaico_module_eeprom
)
