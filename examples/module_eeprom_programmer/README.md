# Module EEPROM Programmer

A touchscreen example for programming and verifying the AT24C02 EEPROM on Mosaico modules. It shares the `mosaico_module_eeprom` component with the Education Kit Hub.

## Requirements

- ESP-Mosaico core board V1.0 or V1.2; the BSP selects the hardware mapping automatically.
- One module connected to an expansion slot.
- ESP-IDF 6.2 or later with ESP32-S31 support.

## Build and Flash

Activate your ESP-IDF environment, then run:

```bash
cd examples/module_eeprom_programmer
idf.py build
idf.py -p /dev/ttyACM1 -b 1152000 flash monitor
```

Replace `/dev/ttyACM1` with your board's serial port.

## Download and Flash Prebuilt Firmware

Download `module_eeprom_programmer-<commit SHA>` from **Artifacts** in a successful `master` run of [GitHub Actions](https://github.com/esp-mosaico/esp-mosaico-bsp/actions/workflows/build-examples.yml). Artifacts are retained for **8 weeks**. Extract the ZIP, open [Mosaico Firmware Update](https://mosaico.espressif.com/firmware-update/), select **Local firmware**, and choose `module_eeprom_programmer-merged.bin` to flash the device following the page instructions.

## Usage

1. Connect one module at a time.
2. Select its board type on the touchscreen.
3. Tap **Start Write**.
4. Check for **Write and verify OK** after the EEPROM is read back and compared.

Supported profiles: Camera, Button LED, Sensor, TOF, Matrix LED, Thermal, Relay, IO Test, Interaction, Module Key Array, Module Rotary Knob, Module Lighting Control (board_id 1 & 2), Module Side Power, Module Touch Expansion, Module Motion Control, Module IR & Environmental Sensing, Module Drive & Generate, and Module Dual-Mode NFC.

The example probes `0x50` first, then `0x51` if no device responds. It does not write automatically at startup.

Profiles use module hardware version V1.2, software version V1.0, and vendor ID, board ID, and serial number of `1`. These values are independent of the core board revision. Adjust the defaults in `main/eeprom_program.c` as needed.
