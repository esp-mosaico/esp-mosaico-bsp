# Mosaico Key Array Module

`mosaico_module_key_array` discovers and claims a **Module Key Array** (`MOSAICO_BOARD_TYPE_KEY_ARRAY`) subboard through `mosaico_module_mgr`.

## Hardware Summary

- **Column decoder**: `74HC138` (`COL_A0` on pin 12, `COL_A1` on pin 8) driving active-low `COL0..COL3`.
- **Row inputs**: `ROW0..ROW3` on pins 2, 4, 6, and 11 with 10 kOhm pull-ups and per-key `1N5819WS` Schottky diodes for full 16-key rollover (NKRO).
- **RGB backlight**: 16 chained `WS2812B` LEDs (`RGB_DATA` on pin 13: left `GPIO33` / `USJ_DN`, right `GPIO59` / `U0RXD`), powered from `5V` through an automatic `VCC_3V3`-gated high-side switch.
- **3x3 variant**: `MOSAICO_KEY_ARRAY_VARIANT_3X3` switches to the direct diode matrix (`ROW0..2` on pins 2/4/6, `COL0..2` on pins 8/12/11). Right-slot key indices are rotated with `8 - index`.

Note: Enabling the RGB LED strip uses `GPIO33` in the left slot (shared with USB Serial/JTAG D-) or `GPIO59` in the right slot (shared with `UART0` RX). The default keeps this pin free. Set `enable_leds = true` when it is available.
