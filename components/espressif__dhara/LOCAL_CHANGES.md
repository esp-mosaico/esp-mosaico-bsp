# Local changes

Baseline: `espressif/dhara` **1.1.1**, commit `cb05e5b9cbf9087a97357600851b8aee93095519`.
This is a modified local copy; the manifest version denotes the upstream baseline. Original licenses are retained.

`dhara_map_trim()` skips GC for unmapped sectors. Mapped trims retain automatic GC; disk format is unchanged.

A recovery stopped before the current page was programmed, by a transient driver failure (`E_NONE`,
e.g. a READY timeout before a copy's Program Execute) or by `E_TOO_BAD`, resumes at the same page:
`try_recover()` rewinds the enumeration with the new `dhara_journal_retry_recoverable()` and pauses
the recovery (`dhara_map.recovery_paused`). Write, page copy, sector copy (before its lookup), trim,
sync and GC finish a paused recovery first. Upstream skipped that page, so the failing block could be
retired with live data still on it. Other errors (e.g. `E_ECC`) still skip the page and do not pause.
`dhara_journal_clear()` retires the failing block of a pending recovery, and `dump_meta()` retries the
same block after `E_NONE` instead of dropping the buffered metadata. Disk
format is unchanged.

Optional caller-injected PSRAM caches (zero disk format changes):
- `dhara_journal_set_meta_cache()` attaches a 4-way set-associative checkpoint metapage cache (Tree-PLRU replacement, default 64 pages / 128 KiB PSRAM, range 0–256) invalidated on erase/clear/resume and populated on read/checkpoint commit.
- `trace_path()` populates intermediate radix nodes into `l2p_cache` and skips the redundant `depth == DHARA_RADIX_DEPTH - 1` metadata read (zero disk format changes).
- `dhara_map_set_l2p_cache()` attaches a full logical-to-physical map (2-byte compact entries for chips with <= 65536 pages, 4-byte otherwise) updated on lookups, writes, copies, deletes, padding and GC, and invalidated during recovery.
- `dhara_map_refresh_block()` relocates live user pages of a physical block to the journal head (zero disk format changes) for block-level ECC read-refresh.
- `dhara_journal_resume()` advances `head` to the next erase block only when an erasable block exists strictly before `tail` (otherwise stays in a verified-free group of `last` or parks `head` at the last page of `last` with `DHARA_JOURNAL_F_HEAD_PARKED` so `tail` live data is never skipped and dropped); `dhara_journal_read_meta()` skips buffered `page_buf` while parked, `auto_gc()` advances `tail_sync` until `dhara_journal_can_unpark()` permits unparking, `dhara_journal_clear()` unparks onto the next block so full-device discard still resets cleanly, and `prepare_head()` probes read-only before mutating `F_DIRTY`/`bb_current`. `raw_gc()` and `dhara_map_refresh_block()` skip unreadable (`E_ECC`) or invalid-magic (`E_CORRUPT_MAP`) checkpoint groups outside recovery (zero disk format changes).
- `dhara_journal_read_meta()` validates `"Dha"` checkpoint magic before caching into `meta_cache_pages` and on the uncached fallback path, `trace_path()`/`try_delete()` reject out-of-range or checkpoint-slot physical page pointers with `DHARA_E_CORRUPT_MAP`, and `auto_gc()` stops once `dhara_journal_size()` drops below `dhara_map_capacity()`.
- Harden full-journal and recovery paths: `reset_journal()` invalidates `meta_cache`; `dhara_journal_capacity()` guards against unsigned underflow; `find_root()` validates restored `tail` and `bb_*` bounds; `dhara_journal_read_meta()` rejects checkpoint-slot addresses before computing metadata offsets; `prepare_head()` probes ahead past bad blocks before consuming the final user page or mutating state, evaluates `j->tail` for checkpoint-committing final user pages, and blocks erasing `tail_sync`; `dhara_journal_dequeue()` lands on parked `head` when draining its preceding user page; `dhara_journal_clear()` syncs `tail_sync` when block-aligned; `DHARA_JOURNAL_F_NEED_DUMP_META` preserves buffered root metadata if `dump_meta()`/`skip_block()` fails during `recover_from()` (handling active recovery, block-aligned `mark_bad()`, `bb_current`, and parking past the failed page); `try_recover()` rewinds `DHARA_E_JOURNAL_FULL` and pauses whenever `F_RECOVERY` remains set on error; `auto_gc()` maintains 2 free good blocks via `dhara_journal_free_blocks_before_tail()` with bounded per-write steps; `dhara_map_trim()` unifies `count == 1` inside the recovery loop; `dhara_map_clear()`/`dhara_map_resume()` reset `recovery_paused` (and invalidate path cache on resume failure); `dhara_map_refresh_block()` syncs and advances out of an unparked active open block and continues rescuing remaining pages past individual `DHARA_E_ECC` errors.

Selected by the BSP/storage manifests with same-repository `override_path` dependencies. Reapply patches and rerun storage tests/builds when upgrading.

Original SHA-256:

- `dhara/dhara/map.c`: `38c321f0885e5925e5fc8daddfee5817774ba222d698a8389c5dcd93bd599355`
- `dhara/dhara/map.h`: `b80007168bf2118a6191bdc4fe05348c2b10b41d4e1137f8ec638374b5396539`
- `dhara/dhara/journal.c`: `15c8b0359e7e3c1cc78831937199eb6239a540c7430043dd399be6f3ff2dedaa`
- `dhara/dhara/journal.h`: `01f842c70bb04c7074e91ac15f66bc5cb0ad4f069e84c1d9414c87f5f13aab93`
