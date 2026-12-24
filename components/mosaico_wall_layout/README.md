# `mosaico_wall_layout`

Portable C magnetic wall observer and branch-and-bound layout solver for up to 12 ESP-Mosaico screens (`include/mosaico_wall_layout.h`).

## Overview

- **Public entry point**: `mosaico_wall_engine_create()` / `mosaico_wall_engine_destroy()` manages per-engine solver buffers (PSRAM preferred on ESP-IDF) and exposes a single `mosaico_edge_t`-consistent facade for local magnetic sampling, wire `'Q'`/`'L'` coding, and lock-free async job snapshotting.
- **Internal modules** (`private_include/`): dual-BMM150 observation and 0°/180° ambient zero calibration (`wall_state`, `wall_side`, `wall_zero_check`), Redelmeier ternary branch-and-bound search (`wall_layout`, `wall_layout_search`, `wall_layout_result`, `wall_layout_job`, `wall_layout_view`), and multi-modal disambiguation (`wall_layout_rssi`, `wall_layout_yaw`, `wall_layout_swipe`, `wall_layout_prompt`).
- **Tests**: Unity unit tests live in `test/test_wall_layout.c`.

## Wire format and concurrency

All boards use observation version 8 (`Q`, 91 bytes) and decision version 2
(`L`). Decisions store each screen tag and its uncertainty and prompt flags
once. Each seam then uses two indexed endpoints. A 3×4 assembly with all
17 seams takes 75 bytes, including uncertainty flags for every endpoint.

Each engine owns its working buffers and cancellation flag. One owner calls
`mosaico_wall_engine_begin_async()` and keeps sampling while a worker calls
`mosaico_wall_engine_run_async()`. Finish the matching request on the owner
before beginning the next one, even after cancellation. Stop and join the
worker before destroying the engine.
