idf_component_register(
    SRCS "test_wall_layout.c"
    INCLUDE_DIRS "."
    PRIV_INCLUDE_DIRS "../private_include"
    REQUIRES unity mosaico_wall_layout
)
