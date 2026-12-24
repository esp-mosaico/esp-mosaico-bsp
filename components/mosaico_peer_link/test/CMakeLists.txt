idf_component_register(
    SRCS
        "test_mosaico_peer_session.c"
        "test_mosaico_mesh.c"
        "test_mosaico_peer_wire.c"
        "test_mosaico_queue.c"
    INCLUDE_DIRS "."
    PRIV_INCLUDE_DIRS "../private_include"
    REQUIRES unity mosaico_peer_link
    PRIV_REQUIRES esp_hw_support heap
)
