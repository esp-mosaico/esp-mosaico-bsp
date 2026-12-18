# mosaico_wall_touch

Portable C cross-screen edge-crossing swipe detector for magnetic wall disambiguation.

Feed panel touch coordinates into `wall_touch_sample()`, then convert returned `WALL_TOUCH_EDGE_OUT`, `WALL_TOUCH_EDGE_IN`, `WALL_TOUCH_EDGE_THROUGH`, or `WALL_TOUCH_EDGE_PASS` events with `wall_touch_crossings()` and forward each crossing to `wall_link_edge_swipe()`.

Unit tests live under `test/`.
