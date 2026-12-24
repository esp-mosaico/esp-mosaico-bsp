# `mosaico_wall_touch`

Portable C cross-screen swipe detector for ESP-Mosaico magnetic walls (`include/mosaico_wall_touch.h`).

Feed screen-local touch samples into `mosaico_wall_touch_sample()` and convert emitted edge events into crossing records (`MOSAICO_EDGE_TOP..MOSAICO_EDGE_LEFT`) via `mosaico_wall_touch_crossings()` for `mosaico_wall_link_edge_swipe()`.
