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
#include "bytes.h"
#include "map.h"

static inline dhara_sector_t d_bit(int depth)
{
    return ((dhara_sector_t)1) << (DHARA_RADIX_DEPTH - depth - 1);
}

/************************************************************************
 * Metadata/cookie layout
 */

static inline void ck_set_count(uint8_t *cookie, dhara_sector_t count)
{
    dhara_w32(cookie, count);
}

static inline dhara_sector_t ck_get_count(const uint8_t *cookie)
{
    return dhara_r32(cookie);
}

static inline void meta_clear(uint8_t *meta)
{
    memset(meta, 0xff, DHARA_META_SIZE);
}

static inline dhara_sector_t meta_get_id(const uint8_t *meta)
{
    return dhara_r32(meta);
}

static inline void meta_set_id(uint8_t *meta, dhara_sector_t id)
{
    dhara_w32(meta, id);
}

static inline dhara_page_t meta_get_alt(const uint8_t *meta, int level)
{
    return dhara_r32(meta + 4 + (level << 2));
}

static inline void meta_set_alt(uint8_t *meta, int level, dhara_page_t alt)
{
    dhara_w32(meta + 4 + (level << 2), alt);
}

/************************************************************************
 * Public interface
 */

static void l2p_fill(struct dhara_map *m, dhara_page_t val)
{
    if (!m->l2p) {
        return;
    }

    if (m->l2p_entry_bytes == 2U) {
        uint16_t *t = (uint16_t *)m->l2p;
        const uint16_t v16 = (val == DHARA_PAGE_NONE) ? 0xFFFFU :
                             ((val == DHARA_L2P_UNKNOWN || val >= 0xFFFFU) ?
                              m->l2p16_unknown : (uint16_t)val);

        if (v16 == 0xFFFFU) {
            memset(t, 0xFF, (size_t)m->l2p_cap * sizeof(uint16_t));
            return;
        }
        for (dhara_sector_t i = 0; i < m->l2p_cap; i++) {
            t[i] = v16;
        }
        return;
    }

    dhara_page_t *t = (dhara_page_t *)m->l2p;
    for (dhara_sector_t i = 0; i < m->l2p_cap; i++) {
        t[i] = val;
    }
}

static inline dhara_page_t l2p_get(const struct dhara_map *m, dhara_sector_t s)
{
    if (!m->l2p || (s >= m->l2p_cap) || dhara_journal_in_recovery(&m->journal)) {
        return DHARA_L2P_UNKNOWN;
    }

    if (m->l2p_entry_bytes == 2U) {
        const uint16_t v = ((const uint16_t *)m->l2p)[s];

        if (v == 0xFFFFU) {
            return DHARA_PAGE_NONE;
        }
        if (v == m->l2p16_unknown) {
            return DHARA_L2P_UNKNOWN;
        }
        return (dhara_page_t)v;
    }

    return ((const dhara_page_t *)m->l2p)[s];
}

static inline void l2p_set(struct dhara_map *m, dhara_sector_t s,
                           dhara_page_t p)
{
    if (!m->l2p || (s >= m->l2p_cap) || dhara_journal_in_recovery(&m->journal)) {
        return;
    }

    if (m->l2p_entry_bytes == 2U) {
        uint16_t *t = (uint16_t *)m->l2p;

        if (p == DHARA_PAGE_NONE) {
            t[s] = 0xFFFFU;
        } else if ((p == DHARA_L2P_UNKNOWN) || (p >= 0xFFFFU) ||
                   ((uint16_t)p == m->l2p16_unknown)) {
            t[s] = m->l2p16_unknown;
        } else {
            t[s] = (uint16_t)p;
        }
        return;
    }

    ((dhara_page_t *)m->l2p)[s] = p;
}

void dhara_map_init(struct dhara_map *m, const struct dhara_nand *n,
                    uint8_t *page_buf, uint8_t gc_ratio)
{
    if (!gc_ratio) {
        gc_ratio = 1;
    }

    dhara_journal_init(&m->journal, n, page_buf);
    m->gc_ratio = gc_ratio;
    m->recovery_paused = 0;
    m->l2p = NULL;
    m->l2p_cap = 0;
    m->l2p16_unknown = 0;
    m->l2p_entry_bytes = 0;

#if CONFIG_DHARA_MAP_PATH_CACHE
    m->prev_target = DHARA_SECTOR_NONE;
    m->prev_root   = DHARA_PAGE_NONE;
#endif /* CONFIG_DHARA_MAP_PATH_CACHE */
}

void dhara_map_set_l2p_cache(struct dhara_map *m,
                             void *l2p,
                             dhara_sector_t capacity,
                             uint8_t entry_bytes)
{
    if (!l2p || !capacity || ((entry_bytes != 2U) && (entry_bytes != 4U))) {
        m->l2p = NULL;
        m->l2p_cap = 0;
        m->l2p16_unknown = 0;
        m->l2p_entry_bytes = 0;
        return;
    }

    if (entry_bytes == 2U) {
        const struct dhara_nand *n = m->journal.nand;
        const uint32_t total_pages = (uint32_t)n->num_blocks << n->log2_ppb;
        const uint8_t log2_ppc = m->journal.log2_ppc;

        /* 2B entries reserve 0xFFFF (UNMAPPED) and the prior checkpoint page
         * (UNKNOWN), neither of which can ever hold user sector data. */
        if ((total_pages > 65536U) || (log2_ppc < 1U) || (log2_ppc > 15U)) {
            m->l2p = NULL;
            m->l2p_cap = 0;
            m->l2p16_unknown = 0;
            m->l2p_entry_bytes = 0;
            return;
        }
        m->l2p16_unknown = (uint16_t)(0xFFFFU - (1U << log2_ppc));
    } else {
        m->l2p16_unknown = 0;
    }

    m->l2p = l2p;
    m->l2p_cap = capacity;
    m->l2p_entry_bytes = entry_bytes;
    l2p_fill(m, m->count ? DHARA_L2P_UNKNOWN : DHARA_PAGE_NONE);
}

int dhara_map_resume(struct dhara_map *m, dhara_error_t *err)
{
    m->recovery_paused = 0;
    if (dhara_journal_resume(&m->journal, err) < 0) {
        m->count = 0;
        l2p_fill(m, DHARA_PAGE_NONE);
#if CONFIG_DHARA_MAP_PATH_CACHE
        m->prev_target = DHARA_SECTOR_NONE;
        m->prev_root   = DHARA_PAGE_NONE;
#endif /* CONFIG_DHARA_MAP_PATH_CACHE */
        return -1;
    }

    m->count = ck_get_count(dhara_journal_cookie(&m->journal));
    l2p_fill(m, m->count ? DHARA_L2P_UNKNOWN : DHARA_PAGE_NONE);

#if CONFIG_DHARA_MAP_PATH_CACHE
    m->prev_target = DHARA_SECTOR_NONE;
    m->prev_root   = DHARA_PAGE_NONE;
#endif /* CONFIG_DHARA_MAP_PATH_CACHE */

    return 0;
}

void dhara_map_clear(struct dhara_map *m)
{
    m->recovery_paused = 0;
    if (m->count || dhara_journal_in_recovery(&m->journal) ||
            (m->journal.flags & DHARA_JOURNAL_F_HEAD_PARKED)) {
        m->count = 0;
        dhara_journal_clear(&m->journal);
#if CONFIG_DHARA_MAP_PATH_CACHE
        m->prev_target = DHARA_SECTOR_NONE;
        m->prev_root   = DHARA_PAGE_NONE;
#endif /* CONFIG_DHARA_MAP_PATH_CACHE */
    }
    l2p_fill(m, DHARA_PAGE_NONE);
}

dhara_sector_t dhara_map_capacity(const struct dhara_map *m)
{
    const dhara_sector_t cap = dhara_journal_capacity(&m->journal);
    const dhara_sector_t reserve = cap / (m->gc_ratio + 1);
    const dhara_sector_t safety_margin =
        DHARA_MAX_RETRIES << m->journal.nand->log2_ppb;

    if (reserve + safety_margin >= cap) {
        return 0;
    }

    return cap - reserve - safety_margin;
}

static inline int valid_user_page(const struct dhara_journal *j, dhara_page_t p)
{
    return dhara_journal_is_user_page(j, p);
}

/* Trace the path from the root to the given sector, emitting
 * alt-pointers and alt-full bits in the given metadata buffer. This
 * also returns the physical page containing the given sector, if it
 * exists.
 *
 * If the page can't be found, a suitable path will be constructed
 * (containing PAGE_NONE alt-pointers), and DHARA_E_NOT_FOUND will be
 * returned.
 */
static int trace_path(struct dhara_map *m, dhara_sector_t target,
                      dhara_page_t *loc, uint8_t *new_meta,
                      dhara_error_t *err)
{
    uint8_t meta[DHARA_META_SIZE];
    int depth = 0;
    dhara_page_t p = dhara_journal_root(&m->journal);
    dhara_page_t last_cached = DHARA_PAGE_NONE;

    if (new_meta) {
        meta_set_id(new_meta, target);
#if CONFIG_DHARA_MAP_PATH_CACHE
        m->prev_target = DHARA_SECTOR_NONE; /* write path; do not reuse read cache */
#endif /* CONFIG_DHARA_MAP_PATH_CACHE */
    }

    if (p == DHARA_PAGE_NONE) {
        goto not_found;
    }

    if (!valid_user_page(&m->journal, p)) {
#if CONFIG_DHARA_MAP_PATH_CACHE
        if (!new_meta) {
            m->prev_target = DHARA_SECTOR_NONE;
        }
#endif /* CONFIG_DHARA_MAP_PATH_CACHE */
        dhara_set_error(err, DHARA_E_CORRUPT_MAP);
        return -1;
    }

#if CONFIG_DHARA_MAP_PATH_CACHE
    /* Read-only fast path: reuse the last successful trace when the journal
     * root is unchanged and target shares a prefix with prev_target. Walk
     * depth while (target ^ prev_target) has no differing bit; then load
     * meta at prev_path[depth - 1] once and resume the loop below. */
    if (!new_meta &&
            m->prev_target != DHARA_SECTOR_NONE &&
            m->prev_root == p &&
            m->prev_epoch == m->journal.epoch) {
        const dhara_sector_t diff = target ^ m->prev_target;
        while (depth < DHARA_RADIX_DEPTH && !(diff & d_bit(depth))) {
            depth++;
        }
        if (depth > 0) {
            p = m->prev_path[depth - 1];
            if (p == DHARA_PAGE_NONE) {
                goto not_found;
            }
            if (!valid_user_page(&m->journal, p)) {
                m->prev_target = DHARA_SECTOR_NONE;
                dhara_set_error(err, DHARA_E_CORRUPT_MAP);
                return -1;
            }
            if (dhara_journal_read_meta(&m->journal, p, meta, err) < 0) {
                m->prev_target = DHARA_SECTOR_NONE;
                return -1;
            }
            goto resume;
        }
    }
#endif /* CONFIG_DHARA_MAP_PATH_CACHE */

    if (dhara_journal_read_meta(&m->journal, p, meta, err) < 0) {
#if CONFIG_DHARA_MAP_PATH_CACHE
        m->prev_target = DHARA_SECTOR_NONE;
#endif /* CONFIG_DHARA_MAP_PATH_CACHE */
        return -1;
    }

#if CONFIG_DHARA_MAP_PATH_CACHE
    /* Path cache entry: depth is first level where target != prev_target.
     * Only reachable via the "goto resume" above, guarded by
     * CONFIG_DHARA_MAP_PATH_CACHE; do not add other jumps to this label. */
resume:
#endif /* CONFIG_DHARA_MAP_PATH_CACHE */
    while (depth < DHARA_RADIX_DEPTH) {
        const dhara_sector_t id = meta_get_id(meta);

        if (id == DHARA_SECTOR_NONE) {
            goto not_found;
        }

        /* Every node reachable from journal.root is the active mapping for its sector. */
        if (p != last_cached) {
            l2p_set(m, id, p);
            last_cached = p;
        }

        if ((target ^ id) & d_bit(depth)) {
            if (new_meta) {
                meta_set_alt(new_meta, depth, p);
            }

            p = meta_get_alt(meta, depth);
            if (p == DHARA_PAGE_NONE) {
                depth++;
                goto not_found;
            }

            if (!valid_user_page(&m->journal, p)) {
#if CONFIG_DHARA_MAP_PATH_CACHE
                if (!new_meta) {
                    m->prev_target = DHARA_SECTOR_NONE;
                }
#endif /* CONFIG_DHARA_MAP_PATH_CACHE */
                dhara_set_error(err, DHARA_E_CORRUPT_MAP);
                return -1;
            }

            /* At the final radix level the loop terminates immediately, so meta is unused. */
            if (depth + 1 < DHARA_RADIX_DEPTH) {
                if (dhara_journal_read_meta(&m->journal, p,
                                            meta, err) < 0) {
#if CONFIG_DHARA_MAP_PATH_CACHE
                    if (!new_meta) {
                        m->prev_target = DHARA_SECTOR_NONE;
                    }
#endif /* CONFIG_DHARA_MAP_PATH_CACHE */
                    return -1;
                }
            }
        } else {
            if (new_meta) {
                meta_set_alt(new_meta, depth,
                             meta_get_alt(meta, depth));
            }
        }

#if CONFIG_DHARA_MAP_PATH_CACHE
        if (!new_meta) {
            m->prev_path[depth] = p; /* physical page at this radix level */
        }
#endif /* CONFIG_DHARA_MAP_PATH_CACHE */

        depth++;
    }

    if (loc) {
        *loc = p;
    }

#if CONFIG_DHARA_MAP_PATH_CACHE
    if (!new_meta) {
        m->prev_target = target;
        m->prev_root   = dhara_journal_root(&m->journal);
        m->prev_epoch  = m->journal.epoch;
    }
#endif /* CONFIG_DHARA_MAP_PATH_CACHE */

    return 0;

not_found:
#if CONFIG_DHARA_MAP_PATH_CACHE
    if (!new_meta) {
        m->prev_target = DHARA_SECTOR_NONE;
    }
#endif /* CONFIG_DHARA_MAP_PATH_CACHE */
    if (new_meta) {
        while (depth < DHARA_RADIX_DEPTH) {
            meta_set_alt(new_meta, depth++, DHARA_SECTOR_NONE);
        }
    }

    dhara_set_error(err, DHARA_E_NOT_FOUND);
    return -1;
}

int dhara_map_find(struct dhara_map *m, dhara_sector_t target,
                   dhara_page_t *loc, dhara_error_t *err)
{
    dhara_error_t my_err;
    dhara_page_t found;

    const dhara_page_t cached = l2p_get(m, target);

    if (cached == DHARA_PAGE_NONE) {
        dhara_set_error(err, DHARA_E_NOT_FOUND);
        return -1;
    }
    if (cached != DHARA_L2P_UNKNOWN) {
        if (loc) {
            *loc = cached;
        }
        return 0;
    }

    if (trace_path(m, target, &found, NULL, &my_err) < 0) {
        if (my_err == DHARA_E_NOT_FOUND) {
            l2p_set(m, target, DHARA_PAGE_NONE);
        }
        dhara_set_error(err, my_err);
        return -1;
    }

    l2p_set(m, target, found);
    if (loc) {
        *loc = found;
    }
    return 0;
}

int dhara_map_read(struct dhara_map *m, dhara_sector_t s,
                   uint8_t *data, dhara_error_t *err)
{
    const struct dhara_nand *n = m->journal.nand;
    dhara_error_t my_err;
    dhara_page_t p;

    if (dhara_map_find(m, s, &p, &my_err) < 0) {
        if (my_err == DHARA_E_NOT_FOUND) {
            memset(data, 0xff, 1 << n->log2_page_size);
            return 0;
        }

        dhara_set_error(err, my_err);
        return -1;
    }

    return dhara_nand_read(n, p, 0, 1 << n->log2_page_size, data, err);
}

/* Check the given page. If it's garbage, do nothing. Otherwise, rewrite
 * it at the front of the map. Return raw errors from the journal (do
 * not perform recovery).
 */
static int raw_gc(struct dhara_map *m, dhara_page_t src,
                  dhara_error_t *err)
{
    dhara_sector_t target;
    dhara_page_t current;
    dhara_error_t my_err;
    uint8_t meta[DHARA_META_SIZE];

    if (dhara_journal_read_meta(&m->journal, src, meta, &my_err) < 0) {
        /* Skip unreadable checkpoint groups (e.g. an uncommitted torn checkpoint
         * from a power cut) during normal GC/sync so the journal tail never wedges. */
        if (((my_err == DHARA_E_ECC) || (my_err == DHARA_E_CORRUPT_MAP)) &&
                !dhara_journal_in_recovery(&m->journal)) {
            return 0;
        }
        dhara_set_error(err, my_err);
        return -1;
    }

    /* Is the page just filler/garbage? */
    target = meta_get_id(meta);
    if (target == DHARA_SECTOR_NONE) {
        return 0;
    }

    /* Fast skip when L2P already knows src is obsolete. */
    const dhara_page_t cached = l2p_get(m, target);

    if ((cached != DHARA_L2P_UNKNOWN) && (cached != src)) {
        return 0;
    }

    /* Find out where the sector once represented by this page
     * currently resides (if anywhere).
     */
    if (trace_path(m, target, &current, meta, &my_err) < 0) {
        if (my_err == DHARA_E_NOT_FOUND) {
            l2p_set(m, target, DHARA_PAGE_NONE);
            return 0;
        }

        dhara_set_error(err, my_err);
        return -1;
    }

    /* Is this page still the most current representative? If not,
     * do nothing.
     */
    if (current != src) {
        l2p_set(m, target, current);
        return 0;
    }

    /* Rewrite it at the front of the journal with updated metadata */
    ck_set_count(dhara_journal_cookie(&m->journal), m->count);
    if (dhara_journal_copy(&m->journal, src, meta, err) < 0) {
        return -1;
    }

    l2p_set(m, target, dhara_journal_root(&m->journal));
    return 0;
}

static int pad_queue(struct dhara_map *m, dhara_error_t *err)
{
    dhara_page_t p = dhara_journal_root(&m->journal);
    uint8_t root_meta[DHARA_META_SIZE];

    ck_set_count(dhara_journal_cookie(&m->journal), m->count);

    if (p == DHARA_PAGE_NONE) {
        return dhara_journal_enqueue(&m->journal, NULL, NULL, err);
    }

    if (dhara_journal_read_meta(&m->journal, p, root_meta, err) < 0) {
        return -1;
    }

    if (dhara_journal_copy(&m->journal, p, root_meta, err) < 0) {
        return -1;
    }

    const dhara_sector_t root_id = meta_get_id(root_meta);

    if (root_id != DHARA_SECTOR_NONE) {
        l2p_set(m, root_id, dhara_journal_root(&m->journal));
    }
    return 0;
}

/* Attempt to recover the journal */
static int try_recover(struct dhara_map *m, dhara_error_t cause,
                       dhara_error_t *err)
{
    int restart_count = 0;

    if (cause != DHARA_E_RECOVER) {
        if (dhara_journal_in_recovery(&m->journal) &&
                ((cause == DHARA_E_NONE) || (cause == DHARA_E_TOO_BAD) ||
                 (cause == DHARA_E_JOURNAL_FULL))) {
            l2p_fill(m, DHARA_L2P_UNKNOWN);
            m->recovery_paused = 1;
        }
        dhara_set_error(err, cause);
        return -1;
    }

    /* Drop cached L2P during recovery; rebuild lazily afterwards. */
    l2p_fill(m, DHARA_L2P_UNKNOWN);
    m->recovery_paused = 0;
    while (dhara_journal_in_recovery(&m->journal)) {
        dhara_error_t my_err;
        if (dhara_journal_ensure_meta_dumped(&m->journal, &my_err) < 0) {
            if ((my_err == DHARA_E_NONE) || (my_err == DHARA_E_TOO_BAD) ||
                    (my_err == DHARA_E_JOURNAL_FULL)) {
                m->recovery_paused = 1;
            }
            dhara_set_error(err, my_err);
            return -1;
        }

        dhara_page_t p = dhara_journal_next_recoverable(&m->journal);
        int ret;

        if (p == DHARA_PAGE_NONE) {
            ret = pad_queue(m, &my_err);
        } else {
            ret = raw_gc(m, p, &my_err);
        }

        if (ret < 0) {
            if (my_err != DHARA_E_RECOVER) {
                /* E_NONE, E_TOO_BAD, and E_JOURNAL_FULL fail before p is programmed:
                 * rewind so the next write retries p. Other errors (e.g. E_ECC) skip p
                 * while still pausing recovery so F_RECOVERY never wedges permanently. */
                if ((my_err == DHARA_E_NONE) ||
                        (my_err == DHARA_E_TOO_BAD) ||
                        (my_err == DHARA_E_JOURNAL_FULL)) {
                    dhara_journal_retry_recoverable(&m->journal, p);
                }
                if (dhara_journal_in_recovery(&m->journal)) {
                    m->recovery_paused = 1;
                }

                dhara_set_error(err, my_err);
                return -1;
            }

            if (restart_count >= DHARA_MAX_RETRIES) {
                if (dhara_journal_in_recovery(&m->journal)) {
                    m->recovery_paused = 1;
                }
                dhara_set_error(err, DHARA_E_TOO_BAD);
                return -1;
            }

            l2p_fill(m, DHARA_L2P_UNKNOWN);
            restart_count++;
        }
    }

    return 0;
}

/* A recovery paused on a transient error must finish before anything
 * else is written, so every page of the failing block is relocated.
 */
static int resume_recovery(struct dhara_map *m, dhara_error_t *err)
{
    if (!m->recovery_paused || !dhara_journal_in_recovery(&m->journal)) {
        return 0;
    }

    return try_recover(m, DHARA_E_RECOVER, err);
}

static dhara_page_t journal_active_span(const struct dhara_journal *j)
{
    dhara_page_t num_pages = j->head;
    dhara_page_t num_cps = j->head >> j->log2_ppc;

    if (j->head < j->tail) {
        const dhara_page_t total_pages = j->nand->num_blocks << j->nand->log2_ppb;

        num_pages += total_pages;
        num_cps += total_pages >> j->log2_ppc;
    }

    num_pages -= j->tail;
    num_cps -= j->tail >> j->log2_ppc;
    return num_pages - num_cps;
}

static int auto_gc(struct dhara_map *m, dhara_error_t *err)
{
    int i;

    /* Unpark a full-resume journal before attempting any new write. */
    while ((m->journal.flags & DHARA_JOURNAL_F_HEAD_PARKED) &&
            !dhara_journal_can_unpark(&m->journal)) {
        if (!m->count) {
            dhara_map_clear(m);
            return 0;
        }
        const dhara_page_t prev_tail_sync = m->journal.tail_sync;
        if (dhara_map_gc(m, err) < 0) {
            return -1;
        }
        if (m->journal.tail_sync == prev_tail_sync) {
            dhara_set_error(err, DHARA_E_JOURNAL_FULL);
            return -1;
        }
    }

    if (dhara_journal_size(&m->journal) < dhara_map_capacity(m)) {
        return 0;
    }

    for (i = 0; i <= m->gc_ratio; i++) {
        if (dhara_map_gc(m, err) < 0) {
            return -1;
        }
        if (dhara_journal_size(&m->journal) < dhara_map_capacity(m)) {
            break;
        }
    }

    /* Keep at least 2 free good blocks before tail so abrupt resets do not strand head in F_HEAD_PARKED.
     * Bound per-write headroom GC steps to amortize live-page relocation stalls. */
    const dhara_page_t j_cap = dhara_journal_capacity(&m->journal);
    const dhara_page_t upages_per_blk =
        ((dhara_page_t)1U << (m->journal.nand->log2_ppb - m->journal.log2_ppc)) *
        (((dhara_page_t)1U << m->journal.log2_ppc) - 1U);
    if (j_cap > 2U * upages_per_blk) {
        const dhara_page_t low_headroom = j_cap - 2U * upages_per_blk;
        const dhara_page_t cp_period = (dhara_page_t)1U << m->journal.log2_ppc;
        const int low_free_blocks = (dhara_journal_free_blocks_before_tail(&m->journal, 2) < 2);

        if ((low_free_blocks || (dhara_journal_size(&m->journal) >= low_headroom)) &&
                (m->count < low_headroom)) {
            const dhara_page_t target_span = (low_headroom > cp_period) ? (low_headroom - cp_period) : 0U;
            const dhara_page_t max_steps = (dhara_page_t)((m->gc_ratio + 1U) * 4U);
            dhara_page_t steps = 0;

            /* Commit drained tail blocks first before spending spare space on extra GC. */
            if (((m->journal.tail >> m->journal.nand->log2_ppb) !=
                    (m->journal.tail_sync >> m->journal.nand->log2_ppb)) &&
                    !dhara_journal_is_clean(&m->journal)) {
                if (dhara_map_sync(m, err) < 0) {
                    return -1;
                }
            }

            while ((steps < max_steps) &&
                    (dhara_journal_size(&m->journal) < j_cap) &&
                    ((dhara_journal_free_blocks_before_tail(&m->journal, 2) < 2) ||
                     (journal_active_span(&m->journal) >= target_span)) &&
                    (dhara_journal_peek(&m->journal) != DHARA_PAGE_NONE)) {
                if (dhara_map_gc(m, err) < 0) {
                    return -1;
                }
                steps++;
            }
            if ((low_free_blocks || (dhara_journal_size(&m->journal) >= low_headroom)) &&
                    ((m->journal.tail >> m->journal.nand->log2_ppb) !=
                     (m->journal.tail_sync >> m->journal.nand->log2_ppb)) &&
                    !dhara_journal_is_clean(&m->journal)) {
                if (dhara_map_sync(m, err) < 0) {
                    return -1;
                }
            }
        }
    }

    return 0;
}

static int prepare_write(struct dhara_map *m, dhara_sector_t dst,
                         uint8_t *meta, dhara_error_t *err)
{
    dhara_error_t my_err;

    if (auto_gc(m, err) < 0) {
        return -1;
    }

    if (trace_path(m, dst, NULL, meta, &my_err) < 0) {
        if (my_err != DHARA_E_NOT_FOUND) {
            dhara_set_error(err, my_err);
            return -1;
        }

        if (m->count >= dhara_map_capacity(m)) {
            dhara_set_error(err, DHARA_E_MAP_FULL);
            return -1;
        }

        m->count++;
    }

    ck_set_count(dhara_journal_cookie(&m->journal), m->count);
    return 0;
}

int dhara_map_write(struct dhara_map *m, dhara_sector_t dst,
                    const uint8_t *data, dhara_error_t *err)
{
    if (resume_recovery(m, err) < 0) {
        return -1;
    }

    for (;;) {
        uint8_t meta[DHARA_META_SIZE];
        dhara_error_t my_err;
        const dhara_sector_t old_count = m->count;

        if (prepare_write(m, dst, meta, err) < 0) {
            return -1;
        }

        if (!dhara_journal_enqueue(&m->journal, data, meta, &my_err)) {
            break;
        }

        m->count = old_count;

        if (try_recover(m, my_err, err) < 0) {
            return -1;
        }
    }

    l2p_set(m, dst, dhara_journal_root(&m->journal));
    return 0;
}

int dhara_map_copy_page(struct dhara_map *m, dhara_page_t src,
                        dhara_sector_t dst, dhara_error_t *err)
{
    if (resume_recovery(m, err) < 0) {
        return -1;
    }

    for (;;) {
        uint8_t meta[DHARA_META_SIZE];
        dhara_error_t my_err;
        const dhara_sector_t old_count = m->count;

        if (prepare_write(m, dst, meta, err) < 0) {
            return -1;
        }

        if (!dhara_journal_copy(&m->journal, src, meta, &my_err)) {
            break;
        }

        m->count = old_count;

        if (try_recover(m, my_err, err) < 0) {
            return -1;
        }
    }

    l2p_set(m, dst, dhara_journal_root(&m->journal));
    return 0;
}

int dhara_map_copy_sector(struct dhara_map *m, dhara_sector_t src,
                          dhara_sector_t dst, dhara_error_t *err)
{
    dhara_error_t my_err;
    dhara_page_t p;

    /* Before the lookup: finishing a recovery retires the block p may
     * be on.
     */
    if (resume_recovery(m, err) < 0) {
        return -1;
    }

    if (dhara_map_find(m, src, &p, &my_err) < 0) {
        if (my_err == DHARA_E_NOT_FOUND) {
            return dhara_map_trim(m, dst, err);
        }

        dhara_set_error(err, my_err);
        return -1;
    }

    return dhara_map_copy_page(m, p, dst, err);
}

static int try_delete(struct dhara_map *m, dhara_sector_t s,
                      dhara_error_t *err)
{
    dhara_error_t my_err;
    uint8_t meta[DHARA_META_SIZE];
    dhara_page_t alt_page;
    uint8_t alt_meta[DHARA_META_SIZE];
    int level = DHARA_RADIX_DEPTH - 1;
    int i;

    if (trace_path(m, s, NULL, meta, &my_err) < 0) {
        if (my_err == DHARA_E_NOT_FOUND) {
            l2p_set(m, s, DHARA_PAGE_NONE);
            return 0;
        }

        dhara_set_error(err, my_err);
        return -1;
    }

    /* Select any of the closest cousins of this node which are
     * subtrees of at least the requested order.
     */
    while (level >= 0) {
        alt_page = meta_get_alt(meta, level);
        if (alt_page != DHARA_PAGE_NONE) {
            break;
        }
        level--;
    }

    /* Special case: deletion of last sector */
    if (level < 0) {
        m->count = 0;
        dhara_journal_clear(&m->journal);
        l2p_fill(m, DHARA_PAGE_NONE);
        return 0;
    }

    /* Rewrite the cousin with an up-to-date path which doesn't
     * point to the original node.
     */
    if (!valid_user_page(&m->journal, alt_page)) {
        dhara_set_error(err, DHARA_E_CORRUPT_MAP);
        return -1;
    }

    if (dhara_journal_read_meta(&m->journal, alt_page, alt_meta, err) < 0) {
        return -1;
    }

    const dhara_sector_t cousin_id = meta_get_id(alt_meta);

    meta_set_id(meta, cousin_id);

    meta_set_alt(meta, level, DHARA_PAGE_NONE);
    for (i = level + 1; i < DHARA_RADIX_DEPTH; i++) {
        meta_set_alt(meta, i, meta_get_alt(alt_meta, i));
    }

    meta_set_alt(meta, level, DHARA_PAGE_NONE);

    ck_set_count(dhara_journal_cookie(&m->journal), m->count - 1);
    if (dhara_journal_copy(&m->journal, alt_page, meta, err) < 0) {
        return -1;
    }

    m->count--;
    l2p_set(m, s, DHARA_PAGE_NONE);
    if (cousin_id != DHARA_SECTOR_NONE) {
        l2p_set(m, cousin_id, dhara_journal_root(&m->journal));
    }
    return 0;
}

int dhara_map_trim(struct dhara_map *m, dhara_sector_t s, dhara_error_t *err)
{

    /* Discard is idempotent. A no-op must not first perform gc_ratio+1
     * expensive GC steps on a nearly full journal. Probe under the same
     * driver mutex as the original trim; propagate actual media errors. */
    dhara_page_t existing;
    dhara_error_t lookup_error;
    if (dhara_map_find(m, s, &existing, &lookup_error) < 0) {
        if (lookup_error == DHARA_E_NOT_FOUND) return 0;
        dhara_set_error(err, lookup_error);
        return -1;
    }
    if (resume_recovery(m, err) < 0) {
        return -1;
    }
    for (;;) {
        dhara_error_t my_err;

        /* Deleting the last mapped sector clears the journal directly without writing a page. */
        if (m->count > 1U) {
            if (auto_gc(m, err) < 0) {
                return -1;
            }
        }

        if (!try_delete(m, s, &my_err)) {
            break;
        }

        if (try_recover(m, my_err, err) < 0) {
            return -1;
        }
    }

    return 0;
}

int dhara_map_sync(struct dhara_map *m, dhara_error_t *err)
{
    if (resume_recovery(m, err) < 0) {
        return -1;
    }

    while (!dhara_journal_is_clean(&m->journal)) {
        dhara_page_t p = dhara_journal_peek(&m->journal);
        dhara_error_t my_err;
        int ret;

        if (p == DHARA_PAGE_NONE) {
            ret = pad_queue(m, &my_err);
        } else {
            ret = raw_gc(m, p, &my_err);
            if (!ret) {
                dhara_journal_dequeue(&m->journal);
            }
        }

        if ((ret < 0) && (try_recover(m, my_err, err) < 0)) {
            return -1;
        }
    }

    return 0;
}

int dhara_map_gc(struct dhara_map *m, dhara_error_t *err)
{
    if (resume_recovery(m, err) < 0) {
        return -1;
    }

    if (!m->count) {
        return 0;
    }

    for (;;) {
        dhara_page_t tail = dhara_journal_peek(&m->journal);
        dhara_error_t my_err;

        if (tail == DHARA_PAGE_NONE) {
            break;
        }

        if (!raw_gc(m, tail, &my_err)) {
            dhara_journal_dequeue(&m->journal);
            break;
        }

        if (try_recover(m, my_err, err) < 0) {
            return -1;
        }
    }

    return 0;
}

static int journal_page_in_range(const struct dhara_journal *j, dhara_page_t p)
{
    if (j->tail == j->head) {
        return 0;
    }
    if (j->tail < j->head) {
        return (p >= j->tail) && (p < j->head);
    }
    return (p >= j->tail) || (p < j->head);
}

static int relocate_page_if_live(struct dhara_map *m, dhara_sector_t id,
                                 dhara_page_t q, dhara_error_t *err)
{
    for (;;) {
        dhara_page_t current;
        dhara_error_t my_err;
        uint8_t meta[DHARA_META_SIZE];

        if (auto_gc(m, err) < 0) {
            return -1;
        }

        if (trace_path(m, id, &current, meta, &my_err) < 0) {
            if (my_err == DHARA_E_NOT_FOUND) {
                l2p_set(m, id, DHARA_PAGE_NONE);
                return 0;
            }
            dhara_set_error(err, my_err);
            return -1;
        }

        if (current != q) {
            l2p_set(m, id, current);
            return 0;
        }

        ck_set_count(dhara_journal_cookie(&m->journal), m->count);
        if (!dhara_journal_copy(&m->journal, q, meta, &my_err)) {
            l2p_set(m, id, dhara_journal_root(&m->journal));
            return 0;
        }

        if (try_recover(m, my_err, err) < 0) {
            return -1;
        }
    }
}

int dhara_map_refresh_block(struct dhara_map *m, dhara_block_t b,
                            dhara_error_t *err)
{
    const struct dhara_nand *n = m->journal.nand;
    const dhara_page_t ppb = (dhara_page_t)1U << n->log2_ppb;
    const dhara_page_t start = b << n->log2_ppb;
    const dhara_page_t cp_mask = ((dhara_page_t)1U << m->journal.log2_ppc) - 1U;
    dhara_page_t end = start + ppb;

    if (b >= n->num_blocks) {
        dhara_set_error(err, DHARA_E_NONE);
        return -1;
    }

    if (resume_recovery(m, err) < 0) {
        return -1;
    }

    if (!m->count || dhara_nand_is_bad(n, b)) {
        return 0;
    }

    /* Flush and leave an active open block so weak pages never relocate into the same block. */
    if ((m->journal.head >> n->log2_ppb) == b) {
        if (!dhara_journal_is_clean(&m->journal)) {
            if (dhara_map_sync(m, err) < 0) {
                return -1;
            }
        }
        if ((m->journal.head >> n->log2_ppb) == b) {
            end = m->journal.head;
            if (!(m->journal.flags & DHARA_JOURNAL_F_HEAD_PARKED)) {
                if (dhara_journal_advance_block(&m->journal, err) < 0) {
                    return -1;
                }
            }
        }
    }

    int had_ecc = 0;
    for (dhara_page_t q = start; q < end; q++) {
        uint8_t meta[DHARA_META_SIZE];
        dhara_sector_t id;
        dhara_page_t current;
        dhara_error_t my_err;

        if (((q & cp_mask) == cp_mask) || !journal_page_in_range(&m->journal, q)) {
            continue;
        }

        if (dhara_journal_read_meta(&m->journal, q, meta, &my_err) < 0) {
            /* Skip unreadable checkpoint groups so remaining good pages can still be rescued. */
            if ((my_err == DHARA_E_ECC) || (my_err == DHARA_E_CORRUPT_MAP)) {
                had_ecc |= (my_err == DHARA_E_ECC);
                continue;
            }
            dhara_set_error(err, my_err);
            return -1;
        }

        id = meta_get_id(meta);
        if (id == DHARA_SECTOR_NONE) {
            continue;
        }

        if (dhara_map_find(m, id, &current, &my_err) < 0) {
            if (my_err == DHARA_E_NOT_FOUND) {
                continue;
            }
            if (my_err == DHARA_E_ECC) {
                had_ecc = 1;
                continue;
            }
            dhara_set_error(err, my_err);
            return -1;
        }

        if (current != q) {
            continue;
        }

        if (relocate_page_if_live(m, id, q, &my_err) < 0) {
            /* Keep rescuing subsequent readable pages even when one page is uncorrectable. */
            if (my_err == DHARA_E_ECC) {
                had_ecc = 1;
                continue;
            }
            dhara_set_error(err, my_err);
            return -1;
        }
    }

    if (had_ecc) {
        dhara_set_error(err, DHARA_E_ECC);
        return -1;
    }
    return 0;
}
