# Magnetic Wall

Multi-screen ESP-Mosaico magnetic layout demo (up to 12 screens). Each board displays the last four hex digits of its device ID, pulses amber on touching edges, turns steady green with a short buzz once joined, and shows a directional swipe prompt whenever magnetic readings alone are symmetric.

Use the same v6 firmware, network ID (default `0x4D57414C`) and radio channel
on every board. The wall service supports application messages up to 128 bytes.

## Zero-point calibration

Lay one screen flat away from the others and from metal. Double-click **BOOT**
(GPIO 61, active low) with less than 450 ms between clicks. The button driver
runs independently of display refresh. Once the screen shows `Calibrating...`,
release the board and leave it still. Within six seconds the IMU must warm up
and the board must remain unpaired and stable for 400 ms.

`Zero point saved` and a short buzz confirm a write to Vibe Mode shared
information (`sysmeta/shared/wall_zero`). The calibration survives application
replacement when the system metadata partition is preserved. If the
new reading differs substantially or only the bottom sensor indicates a
possible contact, verify the board is alone and double-click again within
the 15-second prompt. A long buzz indicates a request for confirmation or
a failure. A paired screen or active side contact blocks calibration.

## Check a three-screen wall

Join two side edges in a row, then add the third screen to the free end.
All three displays should report three screens. Remove one end. The separate
screen should report one screen and the others two. Separate the remaining
pair and check that all green bars clear. A joined side tolerates a brief
loss of magnetic contact and releases after 250 ms of continuous absence.

Repeat with the screens above one another. A bottom sensor can flip on
an isolated screen. An automatic top-to-bottom join also needs evidence on
the top edge. Check that pressing BOOT on separate boards does not create
a vertical session. After calibration, reboot each board and check for
`loaded NVS zero` in the serial log.

## Build and flash

The standalone table uses the product offsets for `sysmeta` and `nvs`.
On a board with Vibe Mode installed, keep its bootloader and partition table.
Use the product update workflow with a matching app layout. The following
commands install the standalone example on a development board.

```bash
idf.py --preview set-target esp32s31
idf.py build flash monitor
```

Set `CONFIG_MAGNETIC_WALL_ESPNOW_CHANNEL` (1–13, default 11; channels 12–13 set country `"CN"` automatically) via `idf.py menuconfig`.

## Memory placement

The example enables external BSS for the solver lookup tables and supported
ESP-IDF libraries. The queue data buffers and network context prefer PSRAM
and fall back to internal memory if needed. FreeRTOS queue control blocks,
locks and the NVS-writing sampler stack stay in internal RAM. Check the
`before wall start` and `wall ready` log lines for free internal heap, the
largest internal block and free PSRAM on the board. These figures include
changes made by Wi-Fi, sensors and the UI during startup.
