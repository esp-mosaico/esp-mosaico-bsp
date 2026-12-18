# Mosaico Rotary Knob Module

`mosaico_module_rotary_knob` discovers and claims a **Module Rotary Knob** (`MOSAICO_BOARD_TYPE_ROTARY_KNOB`) subboard through `mosaico_module_mgr`.

## Hardware Summary

- **Rotary encoder**: `EC11E15244G1` (15 pulses / 30 detents per revolution, quadrature `ENC_A` on pin 2, `ENC_B` on pin 4, active-low push switch `ENC_SW` on pin 6, each with 4.7 kOhm pull-ups to `VCC_3V3`).
- **RGB LED ring**: `_1` hardware has 6 chained `WS2812B` LEDs and the standard revision has 8 (`RGB_DATA` on pin 11: left `GPIO15`, right `GPIO38`). Select the physical count with `ring_led_count` or `mosaico_rotary_knob_set_led_count()`.
