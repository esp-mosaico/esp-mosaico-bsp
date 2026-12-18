# Local changes

Baseline: `joltwallet/littlefs` **1.23.4**, commit `999328e76f1af43e8c12ba5e26dbce48a757eb9c`.
LittleFS core: `6cb4e86540eca0d9ba62500a298385c9d863c8be`.
This is a modified local copy; the manifest version denotes the upstream baseline. Original licenses are retained.

An optional per-blockdev `lookahead_size` mount field avoids changing other volumes' Kconfig defaults.
`lfs_fs_size_()` computes committed CTZ block counts directly from directory metadata (`lfs_ctz_index`) instead of reading file data blocks, with zero custom APIs and zero disk format changes.
Upstream test apps/fixtures are omitted; whitespace is normalized.

Selected by the BSP/storage manifests with same-repository `override_path` dependencies. Reapply patches and rerun storage tests/builds when upgrading.

Original SHA-256:

- `src/esp_littlefs.c`: `a310a8e45e741d355420360d5e76fe2145edd75836c4eebb5497e3eadfdf70e3`
- `src/littlefs/lfs.c`: `a36d6a095785ddea9571d541d68d3e4ef01d5b255a99d17d3f07fb6ea60ea132`
- `include/esp_littlefs.h`: `10a959dd91584563f4bcd396dfdc5abe6fd76633eeb7f6f1711bdf7db6a2127a`
