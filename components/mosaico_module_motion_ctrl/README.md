# Mosaico Motion Control Module

`mosaico_module_motion_ctrl` discovers and claims a **Module Motion Control** (`MOSAICO_BOARD_TYPE_MOTION_CTRL`) subboard through `mosaico_module_mgr`.

## Hardware Summary

- **Dual H-bridge DC motor driver (`U500`, `DRV8833PWPR`)**:
  - Motor A (`CN2`): `AIN1` on pin 8 (left `GPIO12`, right `GPIO10`), `AIN2` on pin 6 (left `GPIO13`, right `GPIO11`).
  - Motor B (`CN1`): `BIN1` on pin 2 (left `GPIO53`, right `GPIO46`), `BIN2` on pin 4 (left `GPIO48`, right `GPIO47`).
  - Hardware current limit set to 1.0 A per bridge via 200 mOhm sense resistors; driven by `MCPWM` at 20 kHz.
- **4x 50 Hz servo headers (`SERVO1..SERVO4`)**:
  - `SERVO1` (`J505`): pin 12 (left `GPIO4`, right `GPIO5`)
  - `SERVO2` (`J502`): pin 11 (left `GPIO15`, right `GPIO38`)
  - `SERVO3` (`J504`): pin 13 (left `GPIO33` / `USJ_DN`, right `GPIO59` / `U0RXD`)
  - `SERVO4` (`J501`): pin 15 (left `GPIO34` / `USJ_DP`, right `GPIO58` / `U0TXD`)
  - Driven by 14-bit `LEDC` channels at 50 Hz. The default mask `0x03` leaves console pins untouched. Enable all four outputs with `0x0F` when those pins are available.
- **Power stage**: `SY7088` 5 V boost converter with `TL431B` + `AO3401A` 5.5 V active regeneration clamp and pass-through Side Power header (`U1`).

## Using an alternate peripheral on a servo header

Choose the PWM channels before opening the board. With `servo_enable_mask = 0x02`,
SERVO2 remains a PWM output and SERVO1 is available to the application.
With `servo_enable_mask = 0`, the driver skips LEDC setup entirely. Both
settings still initialize the two DC motor bridges.

Call `mosaico_motion_ctrl_get_servo_gpio(handle, 0, &pin)` to resolve SERVO1
on the claimed slot. An enabled PWM port returns `ESP_ERR_INVALID_STATE`,
including when its pulse width is zero. The query only returns the GPIO.
Keep one owner for the header, detach the alternate peripheral before closing
the handle and avoid a second claim on the same slot.

See [servo_bus_dial](../../examples/servo_bus_dial) for single-wire UART use.
