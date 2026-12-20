# Mosaico Lighting Control Module (Variant 1, `board_id = 1`)

`mosaico_module_lighting_ctrl_1` discovers and claims **Module Lighting Control_1 V1.0** (`MOSAICO_BOARD_TYPE_LIGHTING_CTRL`, `board_id = 1`) through `mosaico_module_mgr`.

## Hardware Summary

- **Onboard 4x4 WS2812B matrix**: 16 pixels on `RGB_DATA0` (pin 4: left `GPIO48`, right `GPIO47`).
- **External 5 V addressable RGB strip (`J1`)**: Level-shifted via `SN74AHCT1G125` on `RGB_DATA1` (pin 6: left `GPIO13`, right `GPIO11`). Enabled when `ext_strip_leds > 0`.
- **3-channel 5 V low-side MOSFET PWM (`J601`)**: `AO3400A` channels `RGB_PWM0..2` on pins 11, 8, and 12 (left `GPIO15`, `GPIO12`, `GPIO4`; right `GPIO38`, `GPIO10`, `GPIO5`).
- **Pass-through Side Power header (`U1`)**: Routes external 5 V into the `SY7088` 5 V boost stage and forwards `VBAT_ADC` onto pin 2 (left `GPIO53`, right `GPIO46`).
