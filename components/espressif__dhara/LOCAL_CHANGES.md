# Local changes

Baseline: `espressif/dhara` **1.1.0**, commit `4d842853e0bd625aa9a1e86366955b8feb676c27`.
This is a modified local copy; the manifest version denotes the upstream baseline. Original licenses are retained.

`dhara_map_trim()` skips GC for unmapped sectors. Mapped trims retain automatic GC; disk format is unchanged.

A recovery stopped before the current page was programmed, by a transient driver failure (`E_NONE`,
e.g. a READY timeout before a copy's Program Execute) or by `E_TOO_BAD`, resumes at the same page:
`try_recover()` rewinds the enumeration with the new `dhara_journal_retry_recoverable()` and pauses
the recovery (`dhara_map.recovery_paused`). Write, page copy, sector copy (before its lookup), trim,
sync and GC finish a paused recovery first. Upstream skipped that page, so the failing block could be
retired with live data still on it. Other errors (e.g. `E_ECC`) still skip the page and do not pause.
`dhara_journal_clear()` retires the failing block of a pending recovery, and `dump_meta()` retries the
same block after `E_NONE` instead of dropping the buffered metadata. `push_meta()` retries a checkpoint
program that failed with `E_NONE` up to `DHARA_MAX_RETRIES` times, then relocates as for
`E_BAD_BLOCK`: returning `E_NONE` would make the caller program the user page before it again. Disk
format is unchanged.
Selected by the BSP/storage manifests with same-repository `override_path` dependencies. Reapply patches and rerun storage tests/builds when upgrading.

Original SHA-256:

- `dhara/dhara/map.c`: `38c321f0885e5925e5fc8daddfee5817774ba222d698a8389c5dcd93bd599355`
- `dhara/dhara/map.h`: `b80007168bf2118a6191bdc4fe05348c2b10b41d4e1137f8ec638374b5396539`
- `dhara/dhara/journal.c`: `4df190a1f6b58f347ff770b7f3bffc3363a1cd826094eba6590555c75894f003`
- `dhara/dhara/journal.h`: `01f842c70bb04c7074e91ac15f66bc5cb0ad4f069e84c1d9414c87f5f13aab93`
