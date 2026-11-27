# NFC Module (FSV9512 / WS1850S, Direct I2C)

Touchscreen full-protocol NFC reader and NFC Forum Type 2 NDEF tag writer/verifier for **FSV9512** (default) and **WS1850S** 13.56 MHz modules on ESP-Mosaico (direct I2C, no EEPROM).

## Supported Transceiver ICs

Both **FSV9512** and **WS1850S** share the same 7-bit I2C slave address range (`0x28 ~ 0x2F` when `I2C=1, EA=0`, default `0x28`). Select the populated IC in `idf.py menuconfig` -> `NFC Module (FSV9512 / WS1850S) Demo` -> `NFC transceiver IC`:

- **`FSV9512` (Default)**: PN512-compatible full NFC transceiver (`ControlReg.Initiator=1` reader init, ISO/IEC 14443-A/B, FeliCa 212 kbps, MIFARE Classic, ISO 14443-4, plus `Config` command helper for Target/Card Emulation).
- **`WS1850S`**: Retained driver for WS1850S ISO/IEC 14443-A/B reader/writer modules.

## Features

- **All-card read mode (default)**:
  - **NFC Forum Type 2** (`SAK = 0x00`, NTAG213/215/216, MIFARE Ultralight): reads UID, Capability Container (page 3), and decodes NDEF URI / Text records.
  - **MIFARE Classic** (`SAK = 0x08/0x09/0x18/0x28/0x38`, 1K / 4K / Mini): reads UID/ATQA/SAK, attempts hardware Crypto1 `MFAUTHENT` with common default keys (`FF..FF`, `A0..A5`, `D3..F7`) to dump Sector 0 blocks, and cleanly reports encrypted custom-key cards.
  - **ISO/IEC 14443-4 / Type 4A** (`SAK & 0x20`, DESFire / Smart Card / HCE): reads UID/ATQA/SAK and issues `RATS` to retrieve ATS bytes (followed by `DESELECT`).
  - **ISO/IEC 14443-B**: automatically probes Type B framing support and interleaves `WUPB` polling to read 4-byte PUPI, Application Data, and Protocol Info.
  - **FeliCa 212 kbps (FSV9512)**: interleaves `SENSF_REQ` polling to read 8-byte IDm, 8-byte PMm, and System Code.
  - **Other ISO/IEC 14443-A cards** (4/7/10-byte UIDs): displays UID, ATQA, SAK, and card type.
- **Explicit arm-to-write**: Select one of four presets on the 480 x 480 touchscreen, tap **WRITE** to arm, then tap a Type 2 tag onto the antenna:
  1. **NDEF URI** (`https://espressif.com`)
  2. **NDEF Text** (`Hello ESP-Mosaico!`)
  3. **Bilibili Web Play** (`https://player.bilibili.com/player.html?bvid=BV1hW411t754&autoplay=1`, tap tag with phone to play *Jingle Bells* in browser)
  4. **Clear Tag** (formats back to empty NDEF `03 00 FE`)
- **Hardware safety & verification**:
  - Refuses to write pages `< 4` (protects UID, static lock bytes, and Capability Container)
  - Checks Capability Container (`0xE1` magic, write-enable nibble, and user capacity) before writing
  - Uses Type 2 `WRITE (0xA2)` with 4-bit ACK (`0x0A`) checking and full read-back verification

## Build and Run

```bash
idf.py --preview set-target esp32s31
idf.py menuconfig   # Optional: switch between FSV9512 (default) and WS1850S
idf.py build
idf.py -p PORT flash monitor
```
