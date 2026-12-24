idf_component_register(
    SRCS "test_wall_link.c"
    INCLUDE_DIRS "."
    PRIV_INCLUDE_DIRS "../private_include"
    REQUIRES unity mosaico_wall_link
)
