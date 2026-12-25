# Mosaico Motion Control Module

`mosaico_module_motion_ctrl` discovers and claims a **Module Motion Control** (`MOSAICO_BOARD_TYPE_MOTION_CTRL`) subboard through `mosaico_module_mgr`.

## Hardware Summary

- **Dual H-bridge DC motor driver (`U500`, `DRV8833PWPR`)**:
  - Motor A (`CN2`): `AIN1` on pin 8 (left `GPIO12`, right `GPIO10`), `AIN2` on pin 6 (left `GPIO13`, right `GPIO11`).
  - Motor B (`CN1`): `BIN1` on pin 2 (left `GPIO53`, right `GPIO46`), `BIN2` on pin 4 (left `GPIO48`, right `GPIO47`).
  - Hardware current limit set to 1.0 A per bridge via 200 mOhm sense resistors; driven by `MCPWM` at 20 kHz.
- **Four configurable servo headers (`SERVO1..SERVO4`)**:
  - `SERVO1` (`J505`): pin 12 (left `GPIO4`, right `GPIO5`)
  - `SERVO2` (`J502`): pin 11 (left `GPIO15`, right `GPIO38`)
  - `SERVO3` (`J504`): pin 13 (left `GPIO33` / `USJ_DN`, right `GPIO59` / `U0RXD`)
  - `SERVO4` (`J501`): pin 15 (left `GPIO34` / `USJ_DP`, right `GPIO58` / `U0TXD`)
  - PWM uses 14-bit LEDC at 50 Hz. UART uses one GPIO for TX and RX. Check USB and console pin use before enabling SERVO3 or SERVO4.
- **Power stage**: `SY7088` 5 V boost converter with `TL431B` + `AO3401A` 5.5 V active regeneration clamp and pass-through Side Power header (`U1`).

## Registering servo ports

Set `servo_ports[0..3]` before calling `mosaico_motion_ctrl_open()`. The
configuration is copied at open. Each header has one mode until close.

| Mode | Effect |
| --- | --- |
| `MOSAICO_MOTION_SERVO_DEFAULT` | Use the corresponding bit of `servo_enable_mask`. A set bit selects PWM and a clear bit disables the port. |
| `MOSAICO_MOTION_SERVO_PWM` | Reserve the LEDC channel for this header, regardless of the mask. |
| `MOSAICO_MOTION_SERVO_UART` | Reserve a dedicated half-duplex UART. No LEDC channel is allocated for the header. |
| `MOSAICO_MOTION_SERVO_DISABLED` | Leave the header free. Only this mode allows `mosaico_motion_ctrl_get_servo_gpio()`. |

Existing applications can keep using `servo_enable_mask`. Its default
`0x03` enables PWM on SERVO1 and SERVO2. The two DC bridges are independent
of the servo modes. The example below selects UART on SERVO1, PWM on SERVO2
and leaves SERVO3 and SERVO4 free.

```c
#include "mosaico_module_motion_ctrl.h"

mosaico_motion_ctrl_config_t cfg = MOSAICO_MOTION_CTRL_DEFAULT_CONFIG();
cfg.slot = MOSAICO_MODULE_MGR_SLOT_RIGHT;
cfg.servo_enable_mask = 0;
cfg.servo_ports[0] = (mosaico_motion_servo_port_config_t) {
    .mode = MOSAICO_MOTION_SERVO_UART,
    .uart = UART_NUM_1,
    .baud_rate = 1000000,
    .drive_tx = true,
};
cfg.servo_ports[1].mode = MOSAICO_MOTION_SERVO_PWM;

mosaico_motion_ctrl_handle_t board = NULL;
ESP_ERROR_CHECK(mosaico_motion_ctrl_open(&cfg, &board));
servo_ff_t *bus = NULL;
ESP_ERROR_CHECK(mosaico_motion_ctrl_get_servo_bus(board, 0, &bus));
// Use the bus here. The existing PWM APIs accept index 1.
ESP_ERROR_CHECK(mosaico_motion_ctrl_close(board));
```

- Query an effective mode with `mosaico_motion_ctrl_get_servo_mode()`.
  The query resolves DEFAULT. PWM setters reject UART and disabled ports.
  Zero PWM duty keeps the port reserved.
- Each UART header needs a distinct, available high-performance UART.
  The console UART is unavailable. Choose GPIOs and pull-ups compatible
  with the device. `drive_tx = true` actively drives TX during a request.
  The default open-drain setting requires a suitable pull-up.
- Opening the board samples each UART line and sends no packets. A line
  held low, duplicate assignment or unavailable UART causes open to fail.
  The driver cleans up partial initialization and keeps the slot claimed
  until all owned outputs are detached.
- Serialize access to each borrowed bus. Before closing, finish all transfers,
  release serial servo torque as needed, and detach any application peripherals
  from disabled pins. Closing sends no serial commands. If close fails, retry
  close with the same handle. Reopen to change the port assignments.

See the [serial protocol guide](servo_bus) and the
[servo dial example](../../examples/servo_bus_dial) for packet handling,
encoder feedback and verified torque release.
