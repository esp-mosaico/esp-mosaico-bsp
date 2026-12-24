idf_component_register(
    SRCS "wall_touch.c"
    INCLUDE_DIRS "include"
    REQUIRES mosaico_interaction
)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Werror)
