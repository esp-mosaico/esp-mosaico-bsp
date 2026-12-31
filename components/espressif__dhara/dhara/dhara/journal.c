/* Dhara - NAND flash management layer
 * Copyright (C) 2013 Daniel Beer <dlbeer@gmail.com>
 *
 * Permission to use, copy, modify, and/or distribute this software for any
 * purpose with or without fee is hereby granted, provided that the above
 * copyright notice and this permission notice appear in all copies.
 *
 * THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 * WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 * MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 * ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 * WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 * ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 * OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
 */

#include <string.h>
#include "journal.h"
#include "bytes.h"

/************************************************************************
 * Metapage binary format
 */

/* Does the page buffer contain a valid checkpoint page? */
static inline int hdr_has_magic(const uint8_t *buf)
{
    return (buf[0] == 'D') &&
           (buf[1] == 'h') &&
           (buf[2] == 'a');
}

static inline void hdr_put_magic(uint8_t *buf)
{
    buf[0] = 'D';
    buf[1] = 'h';
    buf[2] = 'a';
}

/* What epoch is this page? */
static inline uint8_t hdr_get_epoch(const uint8_t *buf)
{
    return buf[3];
}

static inline void hdr_set_epoch(uint8_t *buf, uint8_t e)
{
    buf[3] = e;
}

static inline dhara_page_t hdr_get_tail(const uint8_t *buf)
{
    return dhara_r32(buf + 4);
}

static inline void hdr_set_tail(uint8_t *buf, dhara_page_t tail)
{
    dhara_w32(buf + 4, tail);
}

static inline dhara_page_t hdr_get_bb_current(const uint8_t *buf)
{
    return dhara_r32(buf + 8);
}

static inline void hdr_set_bb_current(uint8_t *buf, dhara_page_t count)
{
    dhara_w32(buf + 8, count);
}

static inline dhara_page_t hdr_get_bb_last(const uint8_t *buf)
{
    return dhara_r32(buf + 12);
}

static inline void hdr_set_bb_last(uint8_t *buf, dhara_page_t count)
{
    dhara_w32(buf + 12, count);
}

/* Clear user metadata */
static inline void hdr_clear_user(uint8_t *buf, uint8_t log2_page_size)
{
    memset(buf + DHARA_HEADER_SIZE + DHARA_COOKIE_SIZE, 0xff,
           (1 << log2_page_size) - DHARA_HEADER_SIZE - DHARA_COOKIE_SIZE);
}

/* Obtain pointers to user data */
static inline size_t hdr_user_offset(uint8_t which)
{
    return DHARA_HEADER_SIZE + DHARA_COOKIE_SIZE +
           which * DHARA_META_SIZE;
}

/************************************************************************
 * Page geometry helpers
 */

/* Is this page index aligned to N bits? */
static inline int is_aligned(dhara_page_t p, int n)
{
    return !(p & ((1 << n) - 1));
}

/* Are these two pages from the same alignment group? */
static inline int align_eq(dhara_page_t a, dhara_page_t b,
                           int n)
{
    return !((a ^ b) >> n);
}

/* What is the successor of this block? */
static dhara_block_t next_block(const struct dhara_nand *n, dhara_block_t blk)
{
    blk++;
    if (blk >= n->num_blocks) {
        blk = 0;
    }

    return blk;
}

static dhara_page_t next_upage(const struct dhara_journal *j,
                               dhara_page_t p)
{
    p++;
    if (is_aligned(p + 1, j->log2_ppc)) {
        p++;
    }

    if (p >= (j->nand->num_blocks << j->nand->log2_ppb)) {
        p = 0;
    }

    return p;
}

/* Calculate a checkpoint period: the largest value of ppc such that
 * (2**ppc - 1) metadata blocks can fit on a page with one journal
 * header.
 */
static int choose_ppc(int log2_page_size, int max)
{
    const int max_meta = (1 << log2_page_size) -
                         DHARA_HEADER_SIZE - DHARA_COOKIE_SIZE;
    int total_meta = DHARA_META_SIZE;
    int ppc = 1;

    while (ppc < max) {
        total_meta <<= 1;
        total_meta += DHARA_META_SIZE;

        if (total_meta > max_meta) {
            break;
        }

        ppc++;
    }

    return ppc;
}

/************************************************************************
 * Journal setup/resume
 */

/* Clear recovery status */
static void clear_recovery(struct dhara_journal *j)
{
    j->recover_next = DHARA_PAGE_NONE;
    j->recover_root = DHARA_PAGE_NONE;
    j->recover_meta = DHARA_PAGE_NONE;
    j->flags &= ~(DHARA_JOURNAL_F_BAD_META |
                  DHARA_JOURNAL_F_RECOVERY |
                  DHARA_JOURNAL_F_ENUM_DONE |
                  DHARA_JOURNAL_F_NEED_DUMP_META);
}

#define META_CACHE_WAYS 4U
#define META_CACHE_PLRU_MAX_SETS DHARA_META_CACHE_PLRU_MAX_SETS

/* 3-bit tree pseudo-LRU per 4-way set: bit0 selects half, bit1/bit2 select way within half. */
static inline void meta_cache_plru_touch(struct dhara_journal *j, uint32_t set, uint32_t way)
{
    if (set >= META_CACHE_PLRU_MAX_SETS) {
        return;
    }
    uint8_t p = j->meta_cache_plru[set];
    if (way < 2U) {
        p |= 1U;
        p = (way == 0U) ? (uint8_t)(p | 2U) : (uint8_t)(p & ~2U);
    } else {
        p &= (uint8_t)~1U;
        p = (way == 2U) ? (uint8_t)(p | 4U) : (uint8_t)(p & ~4U);
    }
    j->meta_cache_plru[set] = p;
}

static inline uint32_t meta_cache_plru_victim(struct dhara_journal *j, uint32_t set)
{
    if (set >= META_CACHE_PLRU_MAX_SETS) {
        return j->meta_cache_clock++ & (META_CACHE_WAYS - 1U);
    }
    const uint8_t p = j->meta_cache_plru[set];
    const uint32_t half = p & 1U;
    return (half << 1) | ((p >> (1U + half)) & 1U);
}

static void meta_cache_invalidate_all(struct dhara_journal *j)
{
    if (!j->meta_cache_sets || !j->meta_cache_tags) {
        return;
    }

    const uint32_t total = j->meta_cache_sets * META_CACHE_WAYS;
    uint32_t i;

    for (i = 0; i < total; i++) {
        j->meta_cache_tags[i] = DHARA_PAGE_NONE;
    }
    j->meta_cache_clock = 0;
    const uint32_t plru_sets = j->meta_cache_sets < META_CACHE_PLRU_MAX_SETS
            ? j->meta_cache_sets : META_CACHE_PLRU_MAX_SETS;
    memset(j->meta_cache_plru, 0, plru_sets);
}

static inline uint32_t meta_cache_set_index(const struct dhara_journal *j,
                                            dhara_page_t cp)
{
    uint32_t h = (cp >> j->log2_ppc) * 2654435761U;
    return (h ^ (h >> 16)) & (j->meta_cache_sets - 1U);
}

static void meta_cache_invalidate_block(struct dhara_journal *j,
                                        dhara_block_t blk)
{
    if (!j->meta_cache_sets || !j->meta_cache_tags) {
        return;
    }

    const uint32_t num_groups = 1U << (j->nand->log2_ppb - j->log2_ppc);
    const dhara_page_t ppc_mask = (1U << j->log2_ppc) - 1U;
    uint32_t g;

    for (g = 0; g < num_groups; g++) {
        const dhara_page_t cp = (blk << j->nand->log2_ppb) |
                                (g << j->log2_ppc) | ppc_mask;
        const uint32_t base = meta_cache_set_index(j, cp) * META_CACHE_WAYS;
        uint32_t w;

        for (w = 0; w < META_CACHE_WAYS; w++) {
            if (j->meta_cache_tags[base + w] == cp) {
                j->meta_cache_tags[base + w] = DHARA_PAGE_NONE;
            }
        }
    }
}

static void meta_cache_insert(struct dhara_journal *j, dhara_page_t cp,
                              const uint8_t *page_data)
{
    if (!j->meta_cache_sets || !j->meta_cache_tags || !j->meta_cache_pages) {
        return;
    }

    const size_t page_bytes = 1U << j->nand->log2_page_size;
    const uint32_t set = meta_cache_set_index(j, cp);
    const uint32_t base = set * META_CACHE_WAYS;
    uint32_t way = 0;
    uint32_t w;
    int found_empty = 0;

    for (w = 0; w < META_CACHE_WAYS; w++) {
        if (j->meta_cache_tags[base + w] == cp) {
            way = w;
            found_empty = 1;
            break;
        }
        if (!found_empty && (j->meta_cache_tags[base + w] == DHARA_PAGE_NONE)) {
            way = w;
            found_empty = 1;
        }
    }

    if (!found_empty) {
        way = meta_cache_plru_victim(j, set);
    }

    const uint32_t slot = base + way;
    j->meta_cache_tags[slot] = DHARA_PAGE_NONE;
    memcpy(j->meta_cache_pages + ((size_t)slot * page_bytes), page_data, page_bytes);
    j->meta_cache_tags[slot] = cp;
    meta_cache_plru_touch(j, set, way);
}

/* Set up an empty journal */
static void reset_journal(struct dhara_journal *j)
{
    /* We don't yet have a bad block estimate, so make a
     * conservative guess.
     */
    j->epoch = 0;
    j->bb_last = j->nand->num_blocks >> 6;
    j->bb_current = 0;

    j->flags = 0;

    /* Empty journal */
    j->head = 0;
    j->tail = 0;
    j->tail_sync = 0;
    j->root = DHARA_PAGE_NONE;

    /* No recovery required */
    clear_recovery(j);

    /* Empty metadata buffer */
    memset(j->page_buf, 0xff, 1 << j->nand->log2_page_size);
    meta_cache_invalidate_all(j);
}

static void roll_stats(struct dhara_journal *j)
{
    j->bb_last = j->bb_current;
    j->bb_current = 0;
    j->epoch++;
}

void dhara_journal_init(struct dhara_journal *j,
                        const struct dhara_nand *n,
                        uint8_t *page_buf)
{
    /* Set fixed parameters */
    j->nand = n;
    j->page_buf = page_buf;
    j->log2_ppc = choose_ppc(n->log2_page_size, n->log2_ppb);
    j->meta_cache_tags = NULL;
    j->meta_cache_pages = NULL;
    j->meta_cache_sets = 0;
    j->meta_cache_clock = 0;
    memset(j->meta_cache_plru, 0, sizeof(j->meta_cache_plru));

    reset_journal(j);
}

void dhara_journal_set_meta_cache(struct dhara_journal *j,
                                  dhara_page_t *tags,
                                  uint8_t *pages,
                                  uint32_t slot_count)
{
    if (!tags || !pages || (slot_count < META_CACHE_WAYS)) {
        j->meta_cache_tags = NULL;
        j->meta_cache_pages = NULL;
        j->meta_cache_sets = 0;
        j->meta_cache_clock = 0;
        return;
    }

    uint32_t sets = 1U;
    const uint32_t max_sets = slot_count / META_CACHE_WAYS;

    while ((sets << 1) <= max_sets) {
        sets <<= 1;
    }

    j->meta_cache_tags = tags;
    j->meta_cache_pages = pages;
    j->meta_cache_sets = sets;
    meta_cache_invalidate_all(j);
}

/* Find the first checkpoint-containing block. If a block contains any
 * checkpoints at all, then it must contain one in the first checkpoint
 * location -- otherwise, we would have considered the block eraseable.
 */
static int find_checkblock(struct dhara_journal *j,
                           dhara_block_t blk, dhara_block_t *where,
                           dhara_error_t *err)
{
    int i;

    for (i = 0; (blk < j->nand->num_blocks) &&
            (i < DHARA_MAX_RETRIES); i++) {
        const dhara_page_t p =
            (blk << j->nand->log2_ppb) |
            ((1 << j->log2_ppc) - 1);

        if (!(dhara_nand_is_bad(j->nand, blk) ||
                dhara_nand_read(j->nand, p,
                                0, 1 << j->nand->log2_page_size,
                                j->page_buf, err)) &&
                hdr_has_magic(j->page_buf)) {
            *where = blk;
            return 0;
        }

        blk++;
    }

    dhara_set_error(err, DHARA_E_TOO_BAD);
    return -1;
}

static dhara_block_t find_last_checkblock(struct dhara_journal *j,
        dhara_block_t first)
{
    dhara_block_t low = first;
    dhara_block_t high = j->nand->num_blocks - 1;

    while (low <= high) {
        const dhara_block_t mid = (low + high) >> 1;
        dhara_block_t found;

        if ((find_checkblock(j, mid, &found, NULL) < 0) ||
                (hdr_get_epoch(j->page_buf) != j->epoch)) {
            if (!mid) {
                return first;
            }

            high = mid - 1;
        } else {
            dhara_block_t nf;

            if (((found + 1) >= j->nand->num_blocks) ||
                    (find_checkblock(j, found + 1,
                                     &nf, NULL) < 0) ||
                    (hdr_get_epoch(j->page_buf) != j->epoch)) {
                return found;
            }

            low = nf;
        }
    }

    return first;
}

/* Test whether a checkpoint group is in a state fit for reprogramming,
 * but allow for the fact that is_free() might not have any way of
 * distinguishing between an unprogrammed page, and a page programmed
 * with all-0xff bytes (but if so, it must be ok to reprogram such a
 * page).
 *
 * We used to test for an unprogrammed checkpoint group by checking to
 * see if the first user-page had been programmed since last erase (by
 * testing only the first page with is_free). This works if is_free is
 * precise, because the pages are written in order.
 *
 * If is_free is imprecise, we need to check all pages in the group.
 * That also works, because the final page in a checkpoint group is
 * guaranteed to contain non-0xff bytes. Therefore, we return 1 only if
 * the group is truly unprogrammed, or if it was partially programmed
 * with some all-0xff user pages (which changes nothing for us).
 */
static int cp_free(struct dhara_journal *j, dhara_page_t first_user)
{
    const int count = 1 << j->log2_ppc;
    int i;

    for (i = 0; i < count; i++)
        if (!dhara_nand_is_free(j->nand, first_user + i)) {
            return 0;
        }

    return 1;
}

static dhara_page_t find_last_group(struct dhara_journal *j,
                                    dhara_block_t blk)
{
    const int num_groups = 1 << (j->nand->log2_ppb - j->log2_ppc);
    int low = 0;
    int high = num_groups - 1;

    /* If a checkpoint group is completely unprogrammed, everything
     * following it will be completely unprogrammed also.
     *
     * Therefore, binary search checkpoint groups until we find the
     * last programmed one.
     */
    while (low <= high) {
        int mid = (low + high) >> 1;
        const dhara_page_t p = (mid << j->log2_ppc) |
                               (blk << j->nand->log2_ppb);

        if (cp_free(j, p)) {
            high = mid - 1;
        } else if (((mid + 1) >= num_groups) ||
                   cp_free(j, p + (1 << j->log2_ppc))) {
            return p;
        } else {
            low = mid + 1;
        }
    }

    return blk << j->nand->log2_ppb;
}

static int find_root(struct dhara_journal *j, dhara_page_t start,
                     dhara_error_t *err)
{
    const dhara_block_t blk = start >> j->nand->log2_ppb;
    int i = (start & ((1 << j->nand->log2_ppb) - 1)) >> j->log2_ppc;

    while (i >= 0) {
        const dhara_page_t p = (blk << j->nand->log2_ppb) +
                               ((i + 1) << j->log2_ppc) - 1;

        if (!dhara_nand_read(j->nand, p,
                             0, 1 << j->nand->log2_page_size,
                             j->page_buf, err) &&
                hdr_has_magic(j->page_buf) &&
                (hdr_get_epoch(j->page_buf) == j->epoch)) {
            const dhara_page_t tail = hdr_get_tail(j->page_buf);
            const dhara_block_t bb_cur = hdr_get_bb_current(j->page_buf);
            const dhara_block_t bb_last = hdr_get_bb_last(j->page_buf);

            if (dhara_journal_is_user_page(j, tail) &&
                    (bb_cur <= j->nand->num_blocks) &&
                    (bb_last <= j->nand->num_blocks)) {
                j->root = p - 1;
                return 0;
            }
        }

        i--;
    }

    dhara_set_error(err, DHARA_E_TOO_BAD);
    return -1;
}

static void find_head(struct dhara_journal *j, dhara_block_t last)
{
    const dhara_block_t tail_blk = j->tail >> j->nand->log2_ppb;
    const dhara_block_t first_next = next_block(j->nand, last);
    dhara_block_t probe = first_next;
    int has_good_blk = 0;
    int i;

    /* Verify at least one erasable block exists strictly before tail_blk
     * before abandoning the remainder of last. */
    for (i = 0; (i < DHARA_MAX_RETRIES) && (probe != tail_blk); i++) {
        if (!dhara_nand_is_bad(j->nand, probe)) {
            has_good_blk = 1;
            break;
        }
        probe = next_block(j->nand, probe);
    }

    if (has_good_blk) {
        /* Never resume programming into the last open block when a free
         * erase block is available: an early power cut during PROGRAM_EXECUTE
         * can leave sub-threshold partial charge in a page that still reads
         * as 0xFF/ECC_OK. prepare_head() erases the target block fresh. */
        j->head = first_next << j->nand->log2_ppb;
        if (!j->head) {
            roll_stats(j);
        }
        return;
    }

    /* No free block precedes tail_blk: stay in last at the next verified-free
     * checkpoint group instead of advancing j->tail over live data. */
    dhara_page_t grp = j->root + 2;
    while (align_eq(grp, last << j->nand->log2_ppb, j->nand->log2_ppb)) {
        if (cp_free(j, grp)) {
            j->head = grp;
            return;
        }
        grp += ((dhara_page_t)1U << j->log2_ppc);
    }

    /* No free group in last and no good block before tail_blk: park head so
     * prepare_head() fails cleanly with JOURNAL_FULL/TOO_BAD without erasing
     * tail_blk or reprogramming last. */
    j->head = ((last + 1U) << j->nand->log2_ppb) - 1U;
    j->flags |= DHARA_JOURNAL_F_HEAD_PARKED;
}

int dhara_journal_resume(struct dhara_journal *j, dhara_error_t *err)
{
    dhara_block_t first, last;
    dhara_page_t last_group;

    /* Find the first checkpoint-containing block */
    if (find_checkblock(j, 0, &first, err) < 0) {
        reset_journal(j);
        return -1;
    }

    /* Find the last checkpoint-containing block in this epoch */
    j->epoch = hdr_get_epoch(j->page_buf);
    last = find_last_checkblock(j, first);

    /* Find the last programmed checkpoint group in the block */
    last_group = find_last_group(j, last);

    /* Perform a linear scan to find the last good checkpoint (and
     * therefore the root).
     */
    if (find_root(j, last_group, err) < 0) {
        reset_journal(j);
        return -1;
    }

    /* Restore settings from checkpoint */
    j->tail = hdr_get_tail(j->page_buf);
    j->bb_current = hdr_get_bb_current(j->page_buf);
    j->bb_last = hdr_get_bb_last(j->page_buf);
    hdr_clear_user(j->page_buf, j->nand->log2_page_size);

    /* Advance head past the last open block so torn pages are never reprogrammed */
    j->flags = 0;
    find_head(j, last);

    j->tail_sync = j->tail;

    clear_recovery(j);
    meta_cache_invalidate_all(j);
    return 0;
}

/**************************************************************************
 * Public interface
 */

dhara_page_t dhara_journal_capacity(const struct dhara_journal *j)
{
    const dhara_block_t max_bad = j->bb_last > j->bb_current ?
                                  j->bb_last : j->bb_current;
    if (!j->nand->num_blocks || max_bad >= j->nand->num_blocks - 1U) {
        return 0;
    }
    const dhara_block_t good_blocks = j->nand->num_blocks - max_bad - 1;
    const int log2_cpb = j->nand->log2_ppb - j->log2_ppc;
    const dhara_page_t good_cps = good_blocks << log2_cpb;

    /* Good checkpoints * (checkpoint period - 1) */
    return (good_cps << j->log2_ppc) - good_cps;
}

dhara_page_t dhara_journal_size(const struct dhara_journal *j)
{
    /* Find the number of raw pages, and the number of checkpoints
     * between the head and the tail. The difference between the two
     * is the number of user pages (upper limit).
     */
    dhara_page_t num_pages = j->head;
    dhara_page_t num_cps = j->head >> j->log2_ppc;

    if (j->head < j->tail_sync) {
        const dhara_page_t total_pages =
            j->nand->num_blocks << j->nand->log2_ppb;

        num_pages += total_pages;
        num_cps += total_pages >> j->log2_ppc;
    }

    num_pages -= j->tail_sync;
    num_cps -= j->tail_sync >> j->log2_ppc;

    return num_pages - num_cps;
}

/* Probe strictly between start_blk and tail_blk without mutating journal state.
 * Returns 1 if an erasable block exists, 0 if tail_blk is reached first, or -1 if
 * DHARA_MAX_RETRIES consecutive bad blocks are encountered. */
static int probe_erasable_before(const struct dhara_journal *j,
                                 dhara_block_t start_blk,
                                 dhara_block_t tail_blk,
                                 dhara_block_t *found_blk)
{
    dhara_block_t probe = start_blk;
    int i;

    for (i = 0; i < DHARA_MAX_RETRIES; i++) {
        if (probe == tail_blk) {
            return 0;
        }
        if (!dhara_nand_is_bad(j->nand, probe)) {
            if (found_blk) {
                *found_blk = probe;
            }
            return 1;
        }
        probe = next_block(j->nand, probe);
    }

    return -1;
}

int dhara_journal_free_blocks_before_tail(const struct dhara_journal *j, int limit)
{
    const dhara_block_t tail_blk = j->tail_sync >> j->nand->log2_ppb;
    dhara_block_t probe = next_block(j->nand, j->head >> j->nand->log2_ppb);
    int good = 0;
    int bad_run = 0;

    while ((probe != tail_blk) && (good < limit) && (bad_run < DHARA_MAX_RETRIES)) {
        if (!dhara_nand_is_bad(j->nand, probe)) {
            good++;
            bad_run = 0;
        } else {
            bad_run++;
        }
        probe = next_block(j->nand, probe);
    }

    return good;
}

int dhara_journal_can_unpark(const struct dhara_journal *j)
{
    if (!(j->flags & DHARA_JOURNAL_F_HEAD_PARKED)) {
        return 1;
    }

    const dhara_block_t tail_blk = j->tail_sync >> j->nand->log2_ppb;
    const dhara_block_t first_next = next_block(j->nand, j->head >> j->nand->log2_ppb);

    return probe_erasable_before(j, first_next, tail_blk, NULL) > 0;
}

int dhara_journal_read_meta(struct dhara_journal *j, dhara_page_t p,
                            uint8_t *buf, dhara_error_t *err)
{
    if (!dhara_journal_is_user_page(j, p)) {
        dhara_set_error(err, DHARA_E_CORRUPT_MAP);
        return -1;
    }

    /* Offset of metadata within the metadata page */
    const dhara_page_t ppc_mask = (1 << j->log2_ppc) - 1;
    const size_t offset = hdr_user_offset(p & ppc_mask);

    /* Buffered metadata retained while dump_meta() is pending during paused recovery. */
    if ((j->flags & DHARA_JOURNAL_F_NEED_DUMP_META) &&
            (j->recover_root != DHARA_PAGE_NONE) &&
            align_eq(p, j->recover_root, j->log2_ppc)) {
        memcpy(buf, j->page_buf + offset, DHARA_META_SIZE);
        return 0;
    }

    /* Special case: buffered metadata (never valid while head is parked) */
    if (!(j->flags & DHARA_JOURNAL_F_HEAD_PARKED) &&
            align_eq(p, j->head, j->log2_ppc)) {
        memcpy(buf, j->page_buf + offset, DHARA_META_SIZE);
        return 0;
    }

    /* Special case: incomplete metadata dumped at start of
     * recovery.
     */
    if ((j->recover_meta != DHARA_PAGE_NONE) &&
            align_eq(p, j->recover_root, j->log2_ppc))
        return dhara_nand_read(j->nand, j->recover_meta,
                               offset, DHARA_META_SIZE,
                               buf, err);

    /* General case: fetch from checkpoint metapage cache or flash. */
    const dhara_page_t cp = p | ppc_mask;

    if (j->meta_cache_sets && j->meta_cache_tags && j->meta_cache_pages) {
        const size_t page_bytes = 1U << j->nand->log2_page_size;
        const uint32_t set = meta_cache_set_index(j, cp);
        const uint32_t base = set * META_CACHE_WAYS;
        uint32_t way = 0;
        uint32_t w;
        int found_empty = 0;

        for (w = 0; w < META_CACHE_WAYS; w++) {
            const dhara_page_t tag = j->meta_cache_tags[base + w];

            if (tag == cp) {
                meta_cache_plru_touch(j, set, w);
                memcpy(buf, j->meta_cache_pages + ((size_t)(base + w) * page_bytes) + offset,
                       DHARA_META_SIZE);
                return 0;
            }
            if (!found_empty && (tag == DHARA_PAGE_NONE)) {
                way = w;
                found_empty = 1;
            }
        }

        if (!found_empty) {
            way = meta_cache_plru_victim(j, set);
        }

        const uint32_t victim = base + way;
        uint8_t *dst_page = j->meta_cache_pages + ((size_t)victim * page_bytes);

        j->meta_cache_tags[victim] = DHARA_PAGE_NONE;
        if (dhara_nand_read(j->nand, cp, 0, page_bytes, dst_page, err) < 0) {
            return -1;
        }
        if (!hdr_has_magic(dst_page)) {
            dhara_set_error(err, DHARA_E_CORRUPT_MAP);
            return -1;
        }
        j->meta_cache_tags[victim] = cp;
        meta_cache_plru_touch(j, set, way);
        memcpy(buf, dst_page + offset, DHARA_META_SIZE);
        return 0;
    }

    uint8_t hdr[4];

    if (dhara_nand_read(j->nand, cp, 0, sizeof(hdr), hdr, err) < 0) {
        return -1;
    }
    if (!hdr_has_magic(hdr)) {
        dhara_set_error(err, DHARA_E_CORRUPT_MAP);
        return -1;
    }
    return dhara_nand_read(j->nand, cp,
                           offset, DHARA_META_SIZE,
                           buf, err);
}

dhara_page_t dhara_journal_peek(struct dhara_journal *j)
{
    if (j->head == j->tail) {
        return DHARA_PAGE_NONE;
    }

    if (is_aligned(j->tail, j->nand->log2_ppb)) {
        dhara_block_t blk = j->tail >> j->nand->log2_ppb;
        int i;

        for (i = 0; i < DHARA_MAX_RETRIES; i++) {
            if ((blk == (j->head >> j->nand->log2_ppb)) ||
                    !dhara_nand_is_bad(j->nand, blk)) {
                j->tail = blk << j->nand->log2_ppb;

                if (j->tail == j->head) {
                    j->root = DHARA_PAGE_NONE;
                }

                return j->tail;
            }

            blk = next_block(j->nand, blk);
        }
    }

    return j->tail;
}

static dhara_page_t wrap(dhara_page_t a, dhara_page_t b)
{
    return a >= b ? (a - b) : a;
}

void dhara_journal_dequeue(struct dhara_journal *j)
{
    if (j->head == j->tail) {
        return;
    }

    /* When head is parked at the last checkpoint slot of a block, draining the
     * preceding user page must land on head rather than wrapping past it. */
    if ((j->flags & DHARA_JOURNAL_F_HEAD_PARKED) && (j->tail + 1U == j->head)) {
        j->tail = j->head;
    } else {
        j->tail = next_upage(j, j->tail);
    }

    /* If the journal is clean at the time of dequeue, then this
     * data was always obsolete, and can be reused immediately.
     */
    if (!(j->flags & (DHARA_JOURNAL_F_DIRTY | DHARA_JOURNAL_F_RECOVERY))) {
        j->tail_sync = j->tail;
    }

    const dhara_page_t chip_size = j->nand->num_blocks << j->nand->log2_ppb;
    const dhara_page_t raw_size = wrap(j->head + chip_size - j->tail,
                                       chip_size);
    const dhara_page_t root_offset = wrap(j->head + chip_size - j->root,
                                          chip_size);

    if (root_offset > raw_size) {
        j->root = DHARA_PAGE_NONE;
    }
}

static void finish_recovery(struct dhara_journal *j);

void dhara_journal_clear(struct dhara_journal *j)
{
    /* Discarded pages need no relocation, but the failing block must
     * still be retired: a later recovery would restore the old root.
     */
    if (dhara_journal_in_recovery(j)) {
        finish_recovery(j);
    }

    if (j->flags & DHARA_JOURNAL_F_HEAD_PARKED) {
        j->flags &= (uint8_t)~DHARA_JOURNAL_F_HEAD_PARKED;
        j->head = next_block(j->nand, j->head >> j->nand->log2_ppb) << j->nand->log2_ppb;
        if (!j->head) {
            roll_stats(j);
        }
        j->tail_sync = j->head;
    } else {
        const dhara_page_t next = next_upage(j, j->head);

        if (is_aligned(j->head, j->nand->log2_ppb) ||
                (align_eq(next, j->tail_sync, j->nand->log2_ppb) &&
                 !align_eq(next, j->head, j->nand->log2_ppb))) {
            j->tail_sync = j->head;
        }
    }

    j->tail = j->head;
    j->root = DHARA_PAGE_NONE;
    j->flags |= DHARA_JOURNAL_F_DIRTY;

    hdr_clear_user(j->page_buf, j->nand->log2_page_size);
    meta_cache_invalidate_all(j);
}

static int skip_block(struct dhara_journal *j, dhara_error_t *err)
{
    const dhara_block_t next = next_block(j->nand,
                                          j->head >> j->nand->log2_ppb);

    /* We can't roll onto the same block as the tail */
    if ((j->tail_sync >> j->nand->log2_ppb) == next) {
        dhara_set_error(err, DHARA_E_JOURNAL_FULL);
        return -1;
    }

    j->head = next << j->nand->log2_ppb;
    if (!j->head) {
        roll_stats(j);
    }

    return 0;
}

/* Make sure the head pointer is on a ready-to-program page. */
static int prepare_head(struct dhara_journal *j, dhara_error_t *err)
{
    if (j->flags & DHARA_JOURNAL_F_HEAD_PARKED) {
        const dhara_block_t tail_blk = j->tail_sync >> j->nand->log2_ppb;
        const dhara_block_t first_next = next_block(j->nand, j->head >> j->nand->log2_ppb);
        dhara_block_t probe = first_next;
        const int probe_res = probe_erasable_before(j, first_next, tail_blk, &probe);

        if (probe_res == 0) {
            dhara_set_error(err, DHARA_E_JOURNAL_FULL);
            return -1;
        }
        if (probe_res < 0) {
            dhara_set_error(err, DHARA_E_TOO_BAD);
            return -1;
        }

        dhara_block_t walk = first_next;
        while (walk != probe) {
            if (walk == 0) {
                roll_stats(j);
            }
            j->bb_current++;
            walk = next_block(j->nand, walk);
        }
        if (probe == 0) {
            roll_stats(j);
        }
        j->flags &= (uint8_t)~DHARA_JOURNAL_F_HEAD_PARKED;
        j->head = probe << j->nand->log2_ppb;
    }

    const dhara_page_t next = next_upage(j, j->head);
    int i;

    /* A final user page outside recovery commits the checkpoint and updates tail_sync. */
    const int commits_cp = is_aligned(j->head + 2U, j->log2_ppc) &&
                           !(j->flags & DHARA_JOURNAL_F_RECOVERY);
    const dhara_page_t effective_tail = commits_cp ? j->tail : j->tail_sync;

    /* Before consuming the last user page of a block, verify at least one good
     * block exists strictly before effective_tail so bad-block runs cannot wedge GC. */
    if (!align_eq(next, j->head, j->nand->log2_ppb)) {
        const int probe_res = probe_erasable_before(
            j, next >> j->nand->log2_ppb, effective_tail >> j->nand->log2_ppb, NULL);

        if (probe_res == 0) {
            dhara_set_error(err, DHARA_E_JOURNAL_FULL);
            return -1;
        }
        if (probe_res < 0) {
            dhara_set_error(err, DHARA_E_TOO_BAD);
            return -1;
        }
    }

    if (!is_aligned(j->head, j->nand->log2_ppb)) {
        j->flags |= DHARA_JOURNAL_F_DIRTY;
        return 0;
    }

    if (align_eq(j->head, j->tail_sync, j->nand->log2_ppb) &&
            (j->head != j->tail_sync || j->root != DHARA_PAGE_NONE)) {
        dhara_set_error(err, DHARA_E_JOURNAL_FULL);
        return -1;
    }

    /* Probe read-only before mutating bb_current or F_DIRTY.
     * Skip when head and tail_sync share the empty initial block. */
    if (!align_eq(j->head, j->tail_sync, j->nand->log2_ppb)) {
        const int probe_res = probe_erasable_before(
            j, j->head >> j->nand->log2_ppb, j->tail_sync >> j->nand->log2_ppb, NULL);

        if (probe_res == 0) {
            dhara_set_error(err, DHARA_E_JOURNAL_FULL);
            return -1;
        }
        if (probe_res < 0) {
            dhara_set_error(err, DHARA_E_TOO_BAD);
            return -1;
        }
    }

    for (i = 0; i < DHARA_MAX_RETRIES; i++) {
        const dhara_block_t blk = j->head >> j->nand->log2_ppb;

        if (!dhara_nand_is_bad(j->nand, blk)) {
            meta_cache_invalidate_block(j, blk);
            if (dhara_nand_erase(j->nand, blk, err) < 0) {
                return -1;
            }
            j->flags |= DHARA_JOURNAL_F_DIRTY;
            return 0;
        }

        j->bb_current++;
        if (skip_block(j, err) < 0) {
            return -1;
        }
    }

    dhara_set_error(err, DHARA_E_TOO_BAD);
    return -1;
}

static void restart_recovery(struct dhara_journal *j, dhara_page_t old_head)
{
    /* Mark the current head bad immediately, unless we're also
     * using it to hold our dumped metadata (it will then be marked
     * bad at the end of recovery).
     */
    if ((j->recover_meta == DHARA_PAGE_NONE) ||
            !align_eq(j->recover_meta, old_head, j->nand->log2_ppb)) {
        dhara_nand_mark_bad(j->nand, old_head >> j->nand->log2_ppb);
    } else {
        j->flags |= DHARA_JOURNAL_F_BAD_META;
    }

    /* Start recovery again. Reset the source enumeration to
     * the start of the original bad block, and reset the
     * destination enumeration to the newly found good
     * block.
     */
    j->flags &= ~DHARA_JOURNAL_F_ENUM_DONE;
    j->recover_next =
        j->recover_root & ~((1 << j->nand->log2_ppb) - 1);

    j->root = j->recover_root;
}

static int dump_meta(struct dhara_journal *j, dhara_error_t *err)
{
    int i;

    /* We've just begun recovery on a new erasable block, but we
     * have buffered metadata from the failed block.
     */
    for (i = 0; i < DHARA_MAX_RETRIES; i++) {
        dhara_error_t my_err;

        /* Try to dump metadata on this page */
        if (!(prepare_head(j, &my_err) ||
                dhara_nand_prog(j->nand, j->head,
                                j->page_buf, &my_err))) {
            j->recover_meta = j->head;
            j->flags &= (uint8_t)~DHARA_JOURNAL_F_NEED_DUMP_META;
            j->head = next_upage(j, j->head);
            if (!j->head) {
                roll_stats(j);
            }
            hdr_clear_user(j->page_buf, j->nand->log2_page_size);
            return 0;
        }

        /* A transient failure (E_NONE) retries this block: returning it
         * would drop the buffered metadata.
         */
        if (my_err == DHARA_E_NONE) {
            continue;
        }

        /* Report fatal errors */
        if (my_err != DHARA_E_BAD_BLOCK) {
            dhara_set_error(err, my_err);
            return -1;
        }

        dhara_nand_mark_bad(j->nand, j->head >> j->nand->log2_ppb);

        if (skip_block(j, err) < 0) {
            return -1;
        }
        j->bb_current++;
    }

    dhara_set_error(err, DHARA_E_TOO_BAD);
    return -1;
}

int dhara_journal_ensure_meta_dumped(struct dhara_journal *j, dhara_error_t *err)
{
    if (!(j->flags & DHARA_JOURNAL_F_NEED_DUMP_META)) {
        return 0;
    }
    return dump_meta(j, err);
}

int dhara_journal_advance_block(struct dhara_journal *j, dhara_error_t *err)
{
    if (!dhara_journal_is_clean(j) || (j->flags & DHARA_JOURNAL_F_HEAD_PARKED)) {
        dhara_set_error(err, DHARA_E_JOURNAL_FULL);
        return -1;
    }
    if (is_aligned(j->head, j->nand->log2_ppb)) {
        return 0;
    }
    return skip_block(j, err);
}

static int recover_from(struct dhara_journal *j,
                        dhara_error_t write_err,
                        dhara_error_t *err)
{
    const dhara_page_t old_head = j->head;

    if (write_err != DHARA_E_BAD_BLOCK) {
        dhara_set_error(err, write_err);
        return -1;
    }

    /* Advance to the next free page */
    if (skip_block(j, err) < 0) {
        if (dhara_journal_in_recovery(j)) {
            restart_recovery(j, old_head);
        } else if (is_aligned(old_head, j->nand->log2_ppb)) {
            dhara_nand_mark_bad(j->nand, old_head >> j->nand->log2_ppb);
        } else {
            /* Park past the failed page so retries never double-program it or drop buffered meta. */
            j->recover_root = j->root;
            j->recover_next = j->recover_root & ~((1U << j->nand->log2_ppb) - 1U);
            j->flags |= DHARA_JOURNAL_F_RECOVERY;
            if (!is_aligned(old_head, j->log2_ppc)) {
                j->flags |= DHARA_JOURNAL_F_NEED_DUMP_META;
            }
        }
        j->flags |= DHARA_JOURNAL_F_HEAD_PARKED;
        j->head = (((old_head >> j->nand->log2_ppb) + 1U) << j->nand->log2_ppb) - 1U;
        j->bb_current++;
        return -1;
    }
    j->bb_current++;

    /* Are we already in the middle of a recovery? */
    if (dhara_journal_in_recovery(j)) {
        restart_recovery(j, old_head);
        dhara_set_error(err, DHARA_E_RECOVER);
        return -1;
    }

    /* Were we block aligned? No recovery required! */
    if (is_aligned(old_head, j->nand->log2_ppb)) {
        dhara_nand_mark_bad(j->nand, old_head >> j->nand->log2_ppb);
        return 0;
    }

    j->recover_root = j->root;
    j->recover_next =
        j->recover_root & ~((1 << j->nand->log2_ppb) - 1);
    j->flags |= DHARA_JOURNAL_F_RECOVERY;

    /* Are we holding buffered metadata? Dump it first; retain NEED_DUMP_META on failure. */
    if (!is_aligned(old_head, j->log2_ppc)) {
        j->flags |= DHARA_JOURNAL_F_NEED_DUMP_META;
        if (dump_meta(j, err) < 0) {
            return -1;
        }
    }

    dhara_set_error(err, DHARA_E_RECOVER);
    return -1;
}

static void finish_recovery(struct dhara_journal *j)
{
    /* We just recovered the last page. Mark the recovered
     * block as bad.
     */
    dhara_nand_mark_bad(j->nand,
                        j->recover_root >> j->nand->log2_ppb);

    /* If we had to dump metadata, and the page on which we
     * did this also went bad, mark it bad too.
     */
    if (j->flags & DHARA_JOURNAL_F_BAD_META)
        dhara_nand_mark_bad(j->nand,
                            j->recover_meta >> j->nand->log2_ppb);

    /* Was the tail on this page? Skip it forward */
    clear_recovery(j);
}

static int push_meta(struct dhara_journal *j, const uint8_t *meta,
                     dhara_error_t *err)
{
    const dhara_page_t old_head = j->head;
    dhara_error_t my_err;
    int i;
    const size_t offset =
        hdr_user_offset(j->head & ((1 << j->log2_ppc) - 1));

    /* We've just written a user page. Add the metadata to the
     * buffer.
     */
    if (meta) {
        memcpy(j->page_buf + offset, meta, DHARA_META_SIZE);
    } else {
        memset(j->page_buf + offset, 0xff, DHARA_META_SIZE);
    }

    /* Unless we've filled the buffer, don't do any IO */
    if (!is_aligned(j->head + 2, j->log2_ppc)) {
        j->root = j->head;
        j->head++;
        return 0;
    }

    /* We don't need to check for immediate recover, because that'll
     * never happen -- we're not block-aligned.
     */
    hdr_put_magic(j->page_buf);
    hdr_set_epoch(j->page_buf, j->epoch);
    hdr_set_tail(j->page_buf, j->tail);
    hdr_set_bb_current(j->page_buf, j->bb_current);
    hdr_set_bb_last(j->page_buf, j->bb_last);

    /* The user page at j->head is already programmed: never leave
     * j->head there, or the next enqueue programs it twice.
     *
     * Only DHARA_E_BAD_BLOCK means the page may have been touched
     * (spi_nand_flash dhara_glue.c contract), so retry other errors in
     * place. If retries run out, retire the block: lost capacity is
     * better than corrupted data.
     */
    for (i = 0; i < DHARA_MAX_RETRIES; i++) {
        if (!dhara_nand_prog(j->nand, j->head + 1, j->page_buf,
                             &my_err)) {
            break;
        }

        if (my_err == DHARA_E_BAD_BLOCK) {
            return recover_from(j, my_err, err);
        }
    }

    if (i == DHARA_MAX_RETRIES) {
        return recover_from(j, DHARA_E_BAD_BLOCK, err);
    }

    j->flags &= ~DHARA_JOURNAL_F_DIRTY;

    meta_cache_insert(j, old_head + 1, j->page_buf);
    j->root = old_head;
    j->head = next_upage(j, j->head);

    if (!j->head) {
        roll_stats(j);
    }

    if (j->flags & DHARA_JOURNAL_F_ENUM_DONE) {
        finish_recovery(j);
    }

    if (!(j->flags & DHARA_JOURNAL_F_RECOVERY)) {
        j->tail_sync = j->tail;
    }

    return 0;
}

int dhara_journal_enqueue(struct dhara_journal *j,
                          const uint8_t *data, const uint8_t *meta,
                          dhara_error_t *err)
{
    dhara_error_t my_err;
    int i;

    for (i = 0; i < DHARA_MAX_RETRIES; i++) {
        if (!(prepare_head(j, &my_err) ||
                (data && dhara_nand_prog(j->nand, j->head, data,
                                         &my_err)))) {
            return push_meta(j, meta, err);
        }

        if (recover_from(j, my_err, err) < 0) {
            return -1;
        }
    }

    dhara_set_error(err, DHARA_E_TOO_BAD);
    return -1;
}

int dhara_journal_copy(struct dhara_journal *j,
                       dhara_page_t p, const uint8_t *meta,
                       dhara_error_t *err)
{
    dhara_error_t my_err;
    int i;

    for (i = 0; i < DHARA_MAX_RETRIES; i++) {
        if (!(prepare_head(j, &my_err) ||
                dhara_nand_copy(j->nand, p, j->head, &my_err))) {
            return push_meta(j, meta, err);
        }

        if (recover_from(j, my_err, err) < 0) {
            return -1;
        }
    }

    dhara_set_error(err, DHARA_E_TOO_BAD);
    return -1;
}

dhara_page_t dhara_journal_next_recoverable(struct dhara_journal *j)
{
    const dhara_page_t n = j->recover_next;

    if (!dhara_journal_in_recovery(j)) {
        return DHARA_PAGE_NONE;
    }

    if (j->flags & DHARA_JOURNAL_F_ENUM_DONE) {
        return DHARA_PAGE_NONE;
    }

    if (j->recover_next == j->recover_root) {
        j->flags |= DHARA_JOURNAL_F_ENUM_DONE;
    } else {
        j->recover_next = next_upage(j, j->recover_next);
    }

    return n;
}

void dhara_journal_retry_recoverable(struct dhara_journal *j,
                                     dhara_page_t p)
{
    if (p != DHARA_PAGE_NONE) {
        j->recover_next = p;
        j->flags &= ~DHARA_JOURNAL_F_ENUM_DONE;
    }
}
