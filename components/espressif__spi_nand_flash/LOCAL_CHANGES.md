# Local changes

Baseline: `espressif/spi_nand_flash` **1.5.1**, commit `7946a76258622b0bf5d3fa7a55725b8d94bfa67e`.
This is a modified local copy; the manifest version denotes the upstream baseline. Original licenses are retained.

- Verify QE bit readback in `enable_quad_io_mode()` after updating `REG_CONFIG`.
- Opt-in, per-device polling for page-load and READY commands (`spi_nand_transfer.h`, appended `poll_short_commands` defaulting to `false`); skip the initial timer sleep for short (`<= 1000 us`) waits and latch `OIP` with a 20 us delay after `CMD_PROGRAM_EXECUTE`, while keeping upstream 1.5.1 fixed 400 ms hang bounds and pre-STATUS sampling. Periodically yield for 150 us every 50 ms during polled waits (overlapping NAND `tRD`) so long bursts never starve IDLE tasks or trigger Task WDT.
- Fast-path full-device `ESP_BLOCKDEV_CMD_MARK_DELETED` to `dhara_map_clear()` + `dhara_map_sync()` via internal `nand_wl_clear_map()`.
- Remove forced GC after logical erase; retain TRIM, erased reads as FF, and Dhara automatic GC.
- Add 2-bit-per-block RAM bad-block table (BBT) to avoid repeated spare-area OOB reads on `is_bad` queries; update entries on `mark_bad` and free on deinit.
- Use full-page program-load opcodes (`0x02` / `0x32` reset cache) in `nand_prog()` to eliminate redundant pre-reads; reuse `read_buffer` in `nand_copy()` RAM path when `VERIFY_WRITE` is disabled.
- Attach Dhara PSRAM caches (4-way checkpoint metapage cache and compact 2B/4B L2P table) and remove redundant bounce copy in `dhara_read()`.
- Replace single-sector read-refresh rewrite in `nand.c` with block-level ECC refresh (`dhara_map_refresh_block`) covering both data and checkpoint pages, skipped on read-only handles and unmapped `0xFF` reads; suppress stale refresh requests during `dhara_map_resume()` and set 8-bit ECC GigaDevice refresh threshold to 5 bits.
- Verify ECC status, all 4 OOB marker bytes, and all main-area words are erased in `nand_is_free()` so early power-loss torn pages with `0xFF` OOB markers are never reprogrammed.
- Wait for `STAT_BUSY` (`OIP=0`) before chip detection in `nand_init_device()` using yielding timer waits; escalate to `CMD_RESET (0xFF)` and, if OIP remains latched across soft reset, a read-only `CMD_PAGE_READ (0x13)` on page 0 followed by a post-recovery `0xFF` reset.
- Propagate non-ECC NAND I/O errors during `dhara_map_resume()` out of `dhara_init()` and `spi_nand_flash_init_device()`, short-circuiting remaining resume scans once latched so timeouts fail fast and never masquerade as an empty chip requiring format.
- Omit upstream `test_app` and `host_test` trees.

Selected by the BSP/storage manifests with same-repository `override_path` dependencies. Reapply patches and rerun storage tests/builds when upgrading;
80MHz requires validation for each chip and board.

Original SHA-256 (1.5.1 upstream):

- `include/spi_nand_flash.h`: `efe279fe6c42c7505340c2e9e4fa414827b4bc4dbee1c92ebb388c283a0e55da`
- `priv_include/nand.h`: `93dc7dc8cd6bf0ec611ccba3d27cf3fdc908c823d81c5f17b1e006ebefd5cefb`
- `src/nand.c`: `0d02400a529ac69d4fe473a5aec2a0d7e4af0cd7f95555ba5c7619beb10a335b`
- `src/nand_impl.c`: `9276f57b8b74c3be7099e215e85e282cc7a0e86fb7d0b933fb12c496ed35adca`
- `src/spi_nand_oper.c`: `6b51a203d0f7034971bada8e143b520d717c61bba9a64aae6fb5b534925cb9fe`
- `src/dhara_glue.c`: `de56b8fb0c675977493337202ae9cc6a8c6544536b1b8f051848fb4aa7f7549d`
- `src/nand_wl_blockdev.c`: `f640110679df68c9ae85b86b91bae3674334bd9035603a69db27a83dde932cd4`
- `src/devices/nand_gigadevice.c`: `e65aac4c21bb16e5b7da333b7cf5cdfb0569cf360116c4b159ce2420c1bbe2b4`

Local additions:

- `priv_include/spi_nand_transfer.h`: polled short-command SPI transfer helper.
