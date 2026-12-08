# Mosaico Touch Expansion Module

`mosaico_module_touch_exp` discovers and claims a **Module Touch Expansion** (`MOSAICO_BOARD_TYPE_TOUCH_EXP`) subboard through `mosaico_module_mgr`.

## Hardware Summary

- **Left slot only (`H2`, `0x50`)**: `U400` (`AT24C02`) ties `A0..A2` to `GND`, and `TOUCH1..TOUCH8` require ESP32-S31 capacitive touch pads (`GPIO19`, `GPIO13`, `GPIO18`, `GPIO12`, `GPIO17`, `GPIO14`, `GPIO16`, `GPIO15`). `TOUCH6` reuses `GPIO14`, so the slot is claimed with `MOSAICO_MODULE_CLAIM_USE_SLOT_CONTROL_GPIO | MOSAICO_MODULE_CLAIM_PROBE_WHILE_CLAIMED`.
- **8 capacitive touch channels + 4x4 touchpad**: `TOUCH1..4` (`ROW1..4`) and `TOUCH5..8` (`COL1..4`) connect to both the `4x4` cross-touchpad (`U10`) and 8 conductive M2 standoffs (`U1..U8`).
- **4-screw dual-hand touch bridge**: A `5 x 1 MOhm` resistor ladder biases four insulated corner screws (`SCREW_P1..P4`), buffered by `MCP6002` onto `ADC_BUTTON1` (`GPIO53`) and `ADC_BUTTON2` (`GPIO55`). Opposite-polarity excursions (`dV1 < 0`, `dV2 > 0`) detect two-hand bridging while rejecting single-hand ground leakage.
- **8 WS2812B LEDs**: Chained on `RGB_DATA` (pin 4, `GPIO48`).

## Touch processing

The driver uses the ESP32-S31 Touch V3 API directly with the three proven sample
configurations from the original `touch_subboard_test`. `open()` performs full
benchmark calibration, eight-frame software-baseline capture, and idle-noise
measurement. Each read uses the median delta of the three hopping frequencies,
1.5% default threshold, 65% release hysteresis, and two-frame debounce.

Use `mosaico_touch_exp_calibrate()` to recapture touch and screw baselines, and
`mosaico_touch_exp_set_threshold_permille()` to set 5..80 permille sensitivity.
