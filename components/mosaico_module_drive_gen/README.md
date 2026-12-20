# Mosaico Drive & Generate Module

`mosaico_module_drive_gen` discovers and claims a **Module Drive & Generate** (`MOSAICO_BOARD_TYPE_DRIVE_GEN`) subboard through `mosaico_module_mgr`.

## Hardware Summary

- **Drive / Harvest hardware interlock (`DRIVE_CMD`, pin 4: left `GPIO48`, right `GPIO47`)**:
  - `HARVEST` (`DRIVE_CMD = 0`, default): Disables `TMI8837` (`EN = 0`) and enables the Schottky bridge rectifier into the `0.47 F / 5.5 V` supercapacitor (`U1`), with `CJ431` 5.25 V shunt clamping and `MT3608` 5.10 V boost back to `HOST_5V_IN`.
  - `DRIVE` (`DRIVE_CMD = 1`): Isolates the rectifier/supercapacitor path via `Q903`/`Q901` and enables the `TMI8837` H-bridge (`PWM1` on pin 6, `PWM2` on pin 8).
- **Quadrature Hall encoder (`CN1`)**: `ENC_A` on pin 11 (left `GPIO15`, right `GPIO38`), `ENC_B` on pin 12 (left `GPIO4`, right `GPIO5`).
- **Supercapacitor telemetry (`VBUF_ADC`)**: Pin 2 (left `GPIO53`, right `GPIO46`) with a `220 kOhm / 100 kOhm` divider (`Vbuf = 3.2 * Vadc`).
