# Local changes

Baseline: `joltwallet/littlefs` **1.23.4**, commit `999328e76f1af43e8c12ba5e26dbce48a757eb9c`.
LittleFS core: `6cb4e86540eca0d9ba62500a298385c9d863c8be`.
This is a modified local copy; the manifest version denotes the upstream baseline. Original licenses are retained.

An optional per-blockdev `lookahead_size` mount field avoids changing other volumes' Kconfig defaults.
`lfs_fs_size_()` computes committed CTZ block counts directly from directory metadata (`lfs_ctz_index`) instead of reading file data blocks, with zero custom APIs and zero disk format changes.
Optional blockdev pre-write hook (`esp_littlefs_blockdev_set_pre_write_cb`, invoked outside `efs->lock` on mutating VFS entry points only) and validated lookahead injection APIs (`esp_littlefs_blockdev_get_alloc_state`, `esp_littlefs_blockdev_inject_lookahead`) enable lock-free background lookahead pre-warming without modifying `lfs.c` or on-disk format.
Internal single-traversal metadata helpers (`esp_lfs_stat_attr`, `esp_lfs_dir_read_attr`), an open-directory last-entry cache invalidated by `write_gen`, O(1) `lfs_file_size()` in `vfs_littlefs_fstat()`, and a read-only existence check in `vfs_littlefs_mkdir()` eliminate redundant directory metadata scans and avoid stalling read-only `EEXIST` probes on pre-write hooks.
Reliability fixes: reject background lookahead pre-warm/injection while `gstate`/`gdisk`/`gdelta` or open dirty files are pending; propagate `lfs_fs_size()` errors instead of overflowing to `total_bytes`; map `LFS_ERR_NOMEM` mount failure to `ESP_ERR_NO_MEM`; fail `vfs_littlefs_open()` when initial sync fails so `LFS_F_ERRED` files are never returned; allocate `lfs_buffer` dynamically per `cfg.cache_size` so small Kconfig defaults and 4 KiB pages mount; disable LittleFS `block_cycles` on logical BDL devices; wait for pre-write hooks on `vfs_littlefs_close()`, drain pre-write hooks under `_efs_lock` on blockdev unregister, flush/close remaining open files/dirs and free `dir_list` on unmount; pass POSIX `O_RDWR` and propagate open errors in `vfs_littlefs_truncate()`.
Upstream test apps/fixtures are omitted; whitespace is normalized.

Selected by the BSP/storage manifests with same-repository `override_path` dependencies. Reapply patches and rerun storage tests/builds when upgrading.

Original SHA-256:

- `src/esp_littlefs.c`: `a310a8e45e741d355420360d5e76fe2145edd75836c4eebb5497e3eadfdf70e3`
- `src/littlefs_api.h`: `7dd052205000ac7b706465abd41a5bc9bcc886d170de2ea2d39ff2d9bd32561c`
- `src/littlefs/lfs.c`: `a36d6a095785ddea9571d541d68d3e4ef01d5b255a99d17d3f07fb6ea60ea132`
- `include/esp_littlefs.h`: `10a959dd91584563f4bcd396dfdc5abe6fd76633eeb7f6f1711bdf7db6a2127a`
