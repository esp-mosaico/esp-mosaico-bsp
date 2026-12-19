# Mosaico Touch Expansion Module

`mosaico_module_touch_exp` discovers and claims a **Module Touch Expansion** (`MOSAICO_BOARD_TYPE_TOUCH_EXP`) subboard through `mosaico_module_mgr`.

## Hardware Summary

- **Left slot only (`H2`, `0x50`)**: `U400` (`AT24C02`) ties `A0..A2` to `GND`, and `TOUCH1..TOUCH8` require ESP32-S31 capacitive touch pads (`GPIO19`, `GPIO13`, `GPIO18`, `GPIO12`, `GPIO17`, `GPIO14`, `GPIO16`, `GPIO15`). `TOUCH6` reuses `GPIO14`, so the slot is claimed with `MOSAICO_MODULE_CLAIM_USE_SLOT_CONTROL_GPIO | MOSAICO_MODULE_CLAIM_PROBE_WHILE_CLAIMED`.
- **8 conductive standoff sensors**: `TOUCH1..TOUCH8` independently report the eight conductive M2 standoffs (`U1..U8`).
- **4x4 touch matrix**: The same eight lines are reused by the cross-touchpad (`U10`): `TOUCH1..4` are `ROW1..4`, and `TOUCH5..8` are `COL1..4`. In addition to row/column masks, the driver computes continuous 0..1000 row and column coordinates from the strength-weighted centroid of all eight channels.
- **4-point human-body conduction bridge**: `R414 = 3.3 MOhm` and `R415..R418 = 1 MOhm` bias the four edge points (`SCREW_P1..P4`), buffered by `MCP6002`. `ADC1 = GPIO53` has a typical idle baseline of `1.808 V`; `ADC2 = GPIO55` has a typical idle baseline of `0.452 V`.
- **8 WS2812B LEDs**: Chained on `RGB_DATA` (pin 4, `GPIO48`).

## Touch processing

The driver uses the ESP32-S31 Touch V3 API directly with the three proven sample
configurations from the original `touch_subboard_test`. `open()` performs full
benchmark calibration, eight-frame software-baseline capture, and idle-noise
measurement. Each read uses the median delta of the three hopping frequencies,
1.5% default threshold, 65% release hysteresis, and two-frame debounce.

Use `mosaico_touch_exp_calibrate()` to recapture touch and four-point bridge baselines, and
`mosaico_touch_exp_set_threshold_permille()` to set 5..80 permille sensitivity.

At 1000 Hz the default 10 samples per window use a 2 ms task period. The minimum period is one RTOS tick.
The body-conduction path discards 32 conversions after each high-impedance ADC
channel switch, applies a five-sample median, a non-blocking 20 ms average, and
a five-window (100 ms) moving average before calculating
`d1 = ADC1 - baseline1` and `d2 = ADC2 - baseline2`:

- No touch: `|d1| < 30 mV` and `|d2| < 35 mV`.
- Valid two-point touch: `d1 < -35 mV`, `d2 > 8 mV`, and the balance error
  `d1 + 3.3*d2` is smaller than `max(50 mV, 0.60*|d1|)`.
- Single-point or ground interference: `d1 < -35 mV` and `d2 < -40 mV`.
- Three consecutive valid 20 ms windows are required before asserting a touch.
- Five consecutive idle windows are required to release it.
- A confirmed two-point state is held across transient ambiguous windows and is
  released only by stable idle, a single/ground signature, or a fault.
- Baselines track by `baseline += (sample - baseline) / 1024` only after stable idle.
- Startup uses 50 filtered windows and enters `FAULT` unless ADC1 is
  `1.65..1.95 V`, ADC2 is `0.35..0.55 V`, and ADC1 is approximately four times ADC2.

The approximate span uses `|d1|`: below `150 mV` is adjacent, below `360 mV`
is one point apart, and larger excursions are classified as `P1-P4`. The
hardware cannot identify the exact pair.
