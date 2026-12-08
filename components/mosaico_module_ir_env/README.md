# Mosaico IR & Environmental Sensing Module

`mosaico_module_ir_env` discovers and claims a **Module IR & Environmental Sensing** (`MOSAICO_BOARD_TYPE_IR_ENV`) subboard through `mosaico_module_mgr`.

## Hardware Summary

- **Temperature & humidity (`U1002`, `AHT30`)**: On the subboard I2C bus at `0x38` with CRC-8 validation. Only one module may be active at a time because `0x38` is fixed.
- **Ambient light (`Q1001`, `ALS-PT243-3C/L177`)**: Phototransistor with 22 kOhm emitter load on `LDR_ADC` (pin 2: left `GPIO53`, right `GPIO46`).
- **8-LED 940 nm IR transmitter**: Driven at 38 kHz via `AO3400A` on `IR_TX` (pin 6: left `GPIO13`, right `GPIO11`).
- **38 kHz IR receiver (`U1001`, `XL-IRM0038Q`)**: Active-low demodulated output on `IR_RX` (pin 8: left `GPIO12`, right `GPIO10`) decoded into NEC frames, repeat codes, and raw Mark/Space pulse timings.

## Infrared Capabilities

- **Standard & Extended NEC TX/RX**: `mosaico_ir_env_send_nec()`, `mosaico_ir_env_send_nec_ext()`, and queued `mosaico_ir_env_receive_nec()`.
- **Universal 38 kHz IR Learning & Replay**: `mosaico_ir_env_learn_start()`, `mosaico_ir_env_learn_poll()`, `mosaico_ir_env_learn_wait()`, and `mosaico_ir_env_send_learned()` capture and replay raw microsecond Mark/Space sequences (`mosaico_ir_env_learned_code_t`, POD/NVS-storable) alongside decoded NEC fields.
- **Optical TX → RX Self-Loopback Test**: `mosaico_ir_env_loopback_test()`, `mosaico_ir_env_loopback_learned()`, and `mosaico_ir_env_set_rx_during_tx()` keep `XL-IRM0038Q` active during RMT transmission to verify the 8-LED optical transmit/receive path and measure end-to-end latency.
