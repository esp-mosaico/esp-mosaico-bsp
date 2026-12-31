# Mosaico NAND storage test application

This ESP-IDF test application validates the board SPI NAND, the patched NAND driver, Dhara BDL, and LittleFS integration on ESP32-S31.

> **Warning:** tests tagged `[destructive]` erase physical NAND blocks or recreate the LittleFS volume. Back up required NAND data before running them. The endurance test deliberately consumes erase cycles.

## Build and run

```bash
source <IDF_PATH>/export.sh
idf.py --preview set-target esp32s31
idf.py --preview build
idf.py --preview -p <PORT> -b 460800 flash monitor
```

At the Unity menu, enter `[auto]` to run the bounded automated suite. Tests tagged `[manual]` are excluded and must be selected explicitly by name or tag.

## Test matrix

| Category | Item | Priority | Test case / handling |
| --- | --- | --- | --- |
| Basic | JEDEC ID / device detection | P0 | `P0 JEDEC ID and geometry` |
| Basic | Reset / Busy status | P0 | `P0 reset and busy status` |
| Basic | Stale BUSY after delayed STATUS polling | P1 | `P1 stale BUSY reads after delayed polling` (erases the last good block); after a polling gap Zbit reports stale BUSY for up to about one operation time (read 120 us, program 540 us, erase none), which must stay within 2x the expected operation time |
| Basic | Page Read / Program / Block Erase | P0 | `P0 page program read and block erase` |
| Basic | Cross-page and cross-block | P0 | `P0 cross-page and cross-block access` |
| Basic | Address boundaries / arguments | P0 | `P0 block-device address boundaries and arguments` |
| Integrity | Deterministic random data | P0 | `P0 deterministic random data` |
| Integrity | 00 / FF / AA / 55 | P0 | `P0 fixed data patterns` |
| Integrity | Unaligned access | P0 | Raw partial-read and filesystem unaligned-write cases |
| NAND | Corrected / uncorrectable ECC | P0 | `P0 ECC status decoding` validates the status map. Zbit does not expose its ECC parity, so real bit errors cannot be injected to verify correction |
| NAND | Factory bad blocks | P0 | Scans every factory bad-block marker without modifying it |
| NAND | Program / Erase failure | P0 | Protects the array and verifies failure propagation |
| FTL | Copy / program failure before or after Program Execute | P0 | `P0 copy failing before Program Execute keeps the block`, `P0 recovery resumes at its source page after a copy failure`, `P0 copy failing after Program Execute never reprograms the page`, `P0 program failing before Program Execute keeps the block`, `P0 checkpoint failing before Program Execute is retried in place`, `P0 checkpoint failing repeatedly before Program Execute retires the block`; linker-wrapped fault injection clears the Dhara map, records bad-block marks instead of writing them, and checks that no page is programmed twice |
| FTL | ECC read-refresh | P0 | `P0 ECC refresh relocates live pages of weak data block`, `P0 ECC refresh relocates block on weak checkpoint metapage`, `P0 ECC refresh skips read-only device and survives refresh failure` (`[auto][destructive]`) |
| NAND | Illegal repeated program | P1 | Manual QIO characterization. Zbit: repeating identical data is harmless; different data reports program success, stores `first AND second`, and leaves the page uncorrectable |
| NAND | OOB / spare area | P1 | Programs and reads a controlled OOB range in an expendable block |
| Reliability | Power-loss recovery | P0 | Two-phase manual prepare/verify; physically remove power at `POWER_CUT_READY` |
| Reliability | Automated random power-loss | P0 | `power_loss_test.py` with `[plr_init]`/`[plr_run]`/`[plr_verify]` (multi-cycle hardware power cuts via `uhubctl`) |
| Reliability | Cross-firmware warm-reset cycling | P0 | `power_loss_test.py --reset-mode warm_rts` with `[plr_fw_run]` (cycles QIO/SIO/DOUT/QOUT, cache/polling profiles, dirty `OTP_EN`/`ECC_EN`/`QE`/`BP` + `OIP=1` handoffs, `ROGUE_RESTART`, and mid-I/O `EN` resets) |
| Reliability | Long random read/write | P1 | 10,000 deterministic random update/readback operations |
| Reliability | Endurance / bad-block growth | P1 | 1,000 erase/program/read cycles and before/after bad-block scans |
| Reliability | Data retention | P1 | Two-phase manual prepare/verify around the required powered-off interval |
| Reliability | READY polling under task stalls | P1 | Manual `P1 READY polling under task stalls`; 20 preemptions of 90 ms during page reads must not time out |
| Reliability | Filesystem writes under task stalls | P1 | Manual destructive `P1 filesystem writes under task stalls`; erases the whole NAND, injects 100 preemptions of 90 ms during LittleFS writes, then requires no write error, no uncorrectable page and a clean remount |
| Integration | Concurrent access | P1 | Two VFS writer tasks with size/result verification |
| Integration | Filesystem mount/recovery | P1 | Format, durable write, unmount/remount, readback and usage |
| Performance | Sequential/random throughput | P1 | Reports KiB/s for 1 MiB sequential writes and random reads |
| Performance | Maximum latency | P1 | Reports maximum per-operation latency in microseconds |
| Performance | Memory leak / deadlock | P1 | Ten mount/unmount cycles with heap delta and bounded waits |
| Performance | 50 MiB & raw benchmarks | P1 | `[diag]` (raw read timing/clock characterization and mounted read-only traversal profile) and `[perf]` (raw erase/program/copy and 50 MiB mount/first-write/throughput benchmarks) |
| Hardware | SPI frequency / mode / DMA | P1 | Manual SIO/QIO at 20/40/80 MHz with DMA-capable buffers |

## Reliability procedure

Power-loss recovery is intentionally split into two tests. Run `P0 power-loss recovery prepare`, wait for `POWER_CUT_READY`, then remove power without using reset. After reboot, run `P0 power-loss recovery verify`.

Data retention follows the same pattern with `P1 data retention prepare` and `P1 data retention verify`. Record the unpowered interval, board, NAND lot, voltage, and ambient temperature externally.

The automated suite uses the final good physical blocks as disposable raw-test space and recreates the logical filesystem for storage tests. It does not mark blocks bad or erase the whole chip.
