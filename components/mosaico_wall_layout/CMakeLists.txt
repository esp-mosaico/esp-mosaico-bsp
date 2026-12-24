idf_component_register(
    SRCS
        "wall_side.c"
        "wall_state.c"
        "wall_layout.c"
        "wall_layout_view.c"
        "wall_layout_search.c"
        "wall_layout_result.c"
        "wall_layout_evidence.c"
        "wall_layout_job.c"
        "wall_layout_rssi.c"
        "wall_layout_yaw.c"
        "wall_layout_swipe.c"
        "wall_layout_prompt.c"
        "wall_zero_check.c"
        "wall_layout_engine.c"
    INCLUDE_DIRS "include"
    PRIV_INCLUDE_DIRS "private_include"
    REQUIRES mosaico_interaction
    PRIV_REQUIRES esp_common heap pthread
)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Werror -ffp-contract=off)
