# Battery Calibration (Room-Temperature NAND Logger)

Offline room-temperature BQ27220 discharge logger and analyzer for ESP-Mosaico, configured for the **DHDC 501220 3.7 V 65 mAh** battery (`PCM G3J` over-discharge cutoff `3.00 ± 0.05 V` without auto-recovery).

CSV logs are stored on SPI NAND LittleFS under `/nand/batcal/` so the board can discharge completely untethered without USB VBUS interference.

## Build and Flash

The console is bound exclusively to **UART0** (USB Serial/JTAG secondary console is disabled so BBPLL 480 MHz is not held active during low-load capture). Flash and monitor over the onboard UART bridge port:

```bash
idf.py --preview set-target esp32s31
idf.py build
idf.py -p PORT flash monitor
```

## Workflow

1. **First-time NAND preparation (USB connected)**:
   - Open `idf.py monitor` on UART0. If NAND has not been formatted for LittleFS yet, type `format confirm` (or long-press the AI button).
   - Check the printed `BQ27220 Live Status` and `Data Memory Snapshot` (verify voltage, current polarity, and temperature).
2. **Low-load capture (`low_NNN.csv`) — for `FCC` and `DOD0..DOD100`**:
   - Fully charge the battery to 4.2 V and let it rest for 15–30 minutes.
   - Disconnect USB and power on the board on battery alone.
   - The motor pulses once (`low` mode, display off). Logging starts automatically after 3 s and shuts the board down safely once voltage stays `<= 3300 mV` (`CONFIG_BATCAL_CUTOFF_MV`) for 3 consecutive samples.
3. **Typical-load capture (`load_NNN.csv`) — for `EDV2` / `EDV1` / `EDV0`**:
   - Fully charge the battery again, disconnect USB, and power on.
   - Within 3 s of boot, single-click the AI button to switch to `load` mode (two motor pulses, CO5300 OLED filled white at fixed `CONFIG_BATCAL_LOAD_BRIGHTNESS`, default `80%`).
   - Wait until the board shuts down automatically at cutoff (or long-press AI / send `stop` over UART0 to stop early and flush safely).
4. **Export and apply parameters (USB connected)**:
   - Reconnect USB and open `idf.py monitor` on UART0.
   - The app automatically prints the file list and analyzes the latest CSV.
   - Use UART0 commands (`help`, `status`, `list`, `analyze <file>`, `analyze_all`, `dump <file>`, `dump_gpc <file>`, `start [low|load]`, `stop` during recording, `apply`, `rm <file>`, `clear`, `format confirm`) or AI button shortcuts:
     - Single click: dump latest CSV
     - Double click: analyze all CSV files
     - Long press: format uninitialized NAND (only when mount failed with format-recoverable error)
   - Copy `full_charge_cap`, `near_full`, and `DOD0..DOD100` from the `low_*.csv` analysis and `EDV0`/`EDV1`/`EDV2` from the `load_*.csv` analysis into `s_default_cedv` in `components/esp-mosaico-bsp/onboard/battery.c` (keep `design_cap` at the datasheet rated capacity, `65 mAh`). Run `apply` to verify the BSP profile directly on the gauge.
