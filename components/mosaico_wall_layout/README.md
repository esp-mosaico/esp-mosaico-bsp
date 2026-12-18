# mosaico_wall_layout

Portable C layout solver for multi-screen ESP-Mosaico magnetic walls (up to `WALL_LAYOUT_SCREENS = 12`). Infers physical seams and 2D grid poses from dual-BMM150 magnetic measurements, contact timing, remembered partners, peer RSSI, continuous IMU yaw, coplanar tilt unification, and cross-screen swipe gestures.

## Modules

- `wall_common.h` — panel geometry, physical edge enum (`wall_edge_t`), topology structs, calibration states.
- `wall_side.h` — debounced side-edge contact detection and onset timestamps from X-axis overflow.
- `wall_state.h` — per-screen magnetic levels relative to its zero point, including 0°/180° Earth/ambient field cancellation.
- `wall_zero_check.h` — disturbance detection and automatic recovery for right-Y readings without discarding stored zero points.
- `wall_layout.h` — screen state (`'Q'`) and leader decision (`'L'`) wire codecs, likelihood model, leader election, and layout queries.
- `wall_layout_rssi.h` — relative RSSI distance penalty and TOP-to-TOP antenna proximity scoring.
- `wall_layout_yaw.h` — continuous IMU yaw heading constraints, leader reference groups, and coplanar tilt unification.
- `wall_layout_swipe.h` / `wall_layout_prompt.h` — bilateral cross-screen swipe evidence and one-swipe disambiguation prompts.
- `wall_layout_job.h` — resumable background search controller (quick proposal followed by full proof).

## Memory and tests

Search tables and job scratch use `EXT_RAM_BSS_ATTR` on ESP-IDF (`CONFIG_SPIRAM_ALLOW_BSS_SEG_EXTERNAL_MEMORY=y`). Unit tests live under `test/`.
