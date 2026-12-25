# Single-wire servo dial

This standalone ESP-IDF example controls one HD-1910-C001 from the Mosaico
touchscreen. The round white thumb marks the target. Blue shows the measured angle
from the encoder relative to the position at activation.

<img src="docs/idle.png" alt="Hold the center to enable" width="300"> <img src="docs/moving.png" alt="Tracking 90 degrees while dragging, simulated encoder at 30 degrees" width="300">

These previews use the example's LVGL code and simulated input and feedback.
The dial has a 448 px outer diameter and a 52 px rim. You can start a drag
128–234 px from the center, including just inside the visible rim.

## Hardware

- ESP-Mosaico CoreBoard, ESP32-S31 and ESP-IDF 6.2 or later.
- Motion Control module with a valid EEPROM descriptor in the **right** slot.
- One HD-1910-C001 on **SERVO1** (J505), ID 1, 1 Mbaud, mode 4.
  Disconnect power before wiring. Verify signal, power and ground against the
  connector labels and confirm 3.3 V GPIO compatibility in both directions.
  Use suitable level translation if required.
- Leave the horn unloaded and clear its full travel. Keep a hardware power
  disconnect within reach. Software stop depends on a working serial link.

## Build

From this directory in an activated ESP-IDF environment, run

```sh
idf.py -B build-ci build
```

The project uses the adjacent repository components. To install the standalone
firmware on a development board, run `idf.py -B build-ci -p PORT flash monitor`
with its actual port. Flashing replaces the installed application and partition table.

## Use the dial

1. Hold the center for one second and release to enable. The app checks the
   board, model, operating mode, torque and position before accepting a target.
   Activation captures zero and sends no position command.
2. Drag around the rim. Motion starts **while your finger is down**. Reverse
   direction or grab again while the motor is catching up. Releasing the rim
   or sliding into the center ends tracking at the last valid angle. A tap
   on the rim sends no target. The motor can continue toward that angle after release.
3. Tap **STEP** to cycle through 0.1°, 0.5°, 1° and 5°. Tap **−** or **+**
   to adjust the current target by one step. Dragging also uses this step
   relative to the target at touch-down. Changing the preset alone sends no
   motion command. The setting survives idle release and resets on reboot.
4. Once the servo settles, tap **0°** at bottom left to return to the
   activation position. Press the red square at bottom right to request
   immediate torque release.
5. An idle session ends after 30 seconds. The servo can move freely once
   torque is off. If the display says **CHECK SERVO POWER**, disconnect power
   and verify torque and travel settings before continuing.

To change presets, edit `dial_steps` in [dial.h](main/dial.h). Each entry
is a positive number of tenths of a degree. The first entry is the default.
Use the buttons for fine adjustments. Dragging one pixel can cross several
steps. The control task rounds the target to the nearest encoder count
relative to the origin. Physical accuracy depends on the servo and load.

A small step can fall within the servo's deadband. Before showing HOLDING,
the controller checks the goal register in the same reply as the encoder.
If the goal differs from the command, it reports WRITE FAIL and requests
torque release. The blue reading always shows measured position.

The example supports up to ±720°. Opposite endpoints can be 1440° apart.
For the factory 0–4095 range, it verifies the write lock, temporarily selects
multi-turn operation and restores the range after releasing torque. It leaves
custom single-turn limits in place. It never unlocks EEPROM. On loss of
communication neither release nor restoration can be guaranteed.

### Re-enabling after idle release

Some HD-1910-C001 units keep reporting a signed multi-turn position after
the upper bound returns to 4095. For example, 0x995A encodes −6490 counts.
With the factory bounds, write lock set, torque off and normal telemetry,
the app checks two stationary samples 60 ms apart. It uses that signed
reference to verify position continuity when it re-enters multi-turn mode.
Custom single-turn bounds still apply.

## Code path

- [main.c](main/main.c) registers SERVO1 as a 1 Mbaud half-duplex UART
  through [Motion Control](../../components/mosaico_module_motion_ctrl).
  SERVO2–4 are disabled in this example. The zero-based header index,
  UART controller number and servo ID are independent. The board owns the
  UART until close. The example borrows the bus and handles torque release.
- [gesture.h](main/gesture.h) and [dial_ui.c](main/dial_ui.c) handle LVGL input,
  live target updates and release. The display task never waits for serial I/O.
- [session.c](main/session.c) checks the servo, steps toward targets, watches
  encoder progress and verifies cleanup. The Motion Control
  [serial driver](../../components/mosaico_module_motion_ctrl/servo_bus)
  implements the transport, packet codec and HD-1910 register adapter.

## Host tests

Run `test/run.sh` with a C11 compiler or `SANITIZE=1 test/run.sh` with
AddressSanitizer and UndefinedBehaviorSanitizer. Tests use synthesized replies,
a captured register snapshot and simulated motion. Check physical turnaround
timing, signal levels and travel on hardware separately.
