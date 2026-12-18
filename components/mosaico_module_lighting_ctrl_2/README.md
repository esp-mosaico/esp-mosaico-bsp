# Mosaico Lighting Control Module (Variant 2, `board_id = 2`)

`mosaico_module_lighting_ctrl_2` discovers and claims **Module Lighting Control_2 V1.0** (`MOSAICO_BOARD_TYPE_LIGHTING_CTRL`, `board_id = 2`) through `mosaico_module_mgr`.

## Hardware Summary

- **Onboard 16x16 per-dot PWM LED matrix**: Driven by two `HTR3229SQER` (IS31FL3729-compatible) constant-current drivers on the subboard I2C bus (`U2` @ `0x34` for columns `0..7`, `U3` @ `0x37` for columns `8..15`), with shared hardware shutdown `SDB` on pin 4 (left `GPIO48`, right `GPIO47`). Only one variant-2 module may be active at a time because the I2C addresses are fixed.
- **External 5 V addressable RGB strip (`J1`)**: Level-shifted via `SN74AHCT1G125` on `RGB_DATA1` (pin 6: left `GPIO13`, right `GPIO11`). Set `ext_strip_leds` to the connected length. The default is zero. The education demo explicitly enables 512 LEDs.
- **3-channel 5 V low-side MOSFET PWM (`J601`)**: `AO3400A` channels `PWM_0..2` on pins 11, 8, and 12 (left `GPIO15`, `GPIO12`, `GPIO4`; right `GPIO38`, `GPIO10`, `GPIO5`).
- **Pass-through Side Power header (`U1`)**: Forwards `VBAT_ADC` onto pin 2 (left `GPIO53`, right `GPIO46`).
