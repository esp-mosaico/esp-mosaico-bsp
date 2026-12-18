# Magnetic Wall

Multi-screen ESP-Mosaico magnetic layout demo (up to 12 screens). Each board displays the last four hex digits of its device ID, pulses amber on touching edges, turns steady green with a short buzz once joined, and shows a directional swipe prompt whenever magnetic readings alone are symmetric.

## Zero-point calibration

Lay a board down alone away from other screens and metal, then double-click **BOOT** (short buzz: saved to NVS `sw_ref1`; long buzz: rejected or needs repeat confirmation).

## Build and flash

```bash
idf.py --preview set-target esp32s31
idf.py build flash monitor
```

Set `CONFIG_MAGNETIC_WALL_ESPNOW_CHANNEL` (1–13, default 11; channels 12–13 set country `"CN"` automatically) via `idf.py menuconfig`.
