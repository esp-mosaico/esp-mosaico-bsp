# Mosaico Dual-Mode NFC Module

`mosaico_module_dual_nfc` discovers and claims a **Module Dual-Mode NFC** (`MOSAICO_BOARD_TYPE_DUAL_NFC`) subboard through `mosaico_module_mgr`.

## Hardware Summary

- **NFC transceiver (`U3`, `FSV9512`, NXP `PN512`-compatible)**:
  - Host bus: Shared subboard I2C (`SDA=GPIO0`, `SCL=GPIO1`), strapped with `A1=VCC_3V3` and `A0(EA)=GND` for 7-bit address `0x28..0x2F` (auto-probed at startup). Only one Dual-Mode NFC module is supported on the shared bus by default (the peer-slot check during auto-probe is a best-effort diagnostic, not hardware bus isolation). If two boards are hardware-strapped to distinct addresses and opened with explicit `i2c_addr`, the caller must ensure each `i2c_addr` matches the claimed slot. Stop RF and close the driver before hot-swapping modules.
  - Interrupt output (`NFC_IRQ`): Pin 12 (left `GPIO4`, right `GPIO5`).
- **Dual operating modes**:
  1. **Reader / Writer (Initiator)**: ISO/IEC 14443A 106 kbps polling, Cascade Level 1/2/3 anticollision (4-, 7- and 10-byte UIDs), and NTAG / MIFARE Ultralight page read/write.
  2. **Card Emulation (Passive Target)**: Configures the 25-byte `AutoColl` buffer (`SENS_RES`, `0x08` + 3-byte `NFCID1`, `SEL_RES`) and emulates an ISO14443A / NFC Forum Type 2 Tag memory map readable by smartphones or NFC readers.
- **Status RGB LED (`U4`, `WS2812B`)**: Pin 8 (left `GPIO12`, right `GPIO10`).
