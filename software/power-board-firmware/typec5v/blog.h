/* v44 black box: 8 x 32 B records at the end of OTA meta page 7.
 * Written on enter_fault (and similar edges), not at 1 Hz. Survives J4.
 * Bootloader META records grow from the start of the page (0xFF terminator);
 * this log sits in the last 256 B and is skipped by META scan. */
#ifndef BLOG_H
#define BLOG_H
#include <stdint.h>
#include "ota.h"

#define BLOG_MAGIC  0x31474C42u   /* 'BLG1' */
#define BLOG_N      8u
#define BLOG_REC    32u
#define BLOG_BYTES  OTA_BLOG_BYTES
#define BLOG_BASE   (OTA_META_BASE + OTA_META_SIZE - BLOG_BYTES)

typedef struct {
    uint32_t magic;
    uint32_t t_s;
    uint16_t fault;
    uint16_t stage;
    uint8_t  sys_stat, sc2, gpio_in, gpio_out;
    int16_t  pack_ma, sys_ma, min_cell, ibat_ma;
    uint32_t chg_reason;
    uint16_t soc_pct;
    uint8_t  chg_in;
    uint8_t  rsv;
} blog_rec_t;

_Static_assert(sizeof(blog_rec_t) == 32, "blog rec");
_Static_assert((BLOG_N * BLOG_REC) == BLOG_BYTES, "blog size");
_Static_assert(BLOG_BASE >= OTA_META_BASE, "blog in meta page");
_Static_assert((BLOG_BASE & 7u) == 0u, "blog 8-byte aligned");

static inline int16_t blog_i16(int32_t v)
{
    if (v > 32767) return 32767;
    if (v < -32768) return -32768;
    return (int16_t)v;
}

static inline void blog_fill(blog_rec_t *r, uint32_t t_s, uint16_t fault, uint16_t stage,
    uint8_t sys_stat, uint8_t sc2, uint8_t gpio_in, uint8_t gpio_out,
    int32_t pack_ma, int32_t sys_ma, int32_t min_cell, int32_t ibat_ma, uint32_t chg_reason,
    uint16_t soc_pct, uint8_t chg_in)
{
    r->magic = BLOG_MAGIC;
    r->t_s = t_s;
    r->fault = fault;
    r->stage = stage;
    r->sys_stat = sys_stat;
    r->sc2 = sc2;
    r->gpio_in = gpio_in;
    r->gpio_out = gpio_out;
    r->pack_ma = blog_i16(pack_ma);
    r->sys_ma = blog_i16(sys_ma);
    r->min_cell = blog_i16(min_cell);
    r->ibat_ma = blog_i16(ibat_ma);
    r->chg_reason = chg_reason;
    r->soc_pct = soc_pct;
    r->chg_in = chg_in;
    r->rsv = 0;
}

/* First empty slot 0..7, or -1 if the ring is full (keep the 8). */
static inline int blog_next(const uint8_t *page)
{
    uint32_t i;
    for (i = 0u; i < BLOG_N; i++) {
        const blog_rec_t *r = (const blog_rec_t *)(const void *)(page + i * BLOG_REC);
        if (r->magic == 0xFFFFFFFFu) return (int)i;
    }
    return -1;
}

/* Latest valid record, 1 = found. */
static inline int blog_last(const uint8_t *page, blog_rec_t *out)
{
    int i, found = 0;
    for (i = 0; i < (int)BLOG_N; i++) {
        const blog_rec_t *r = (const blog_rec_t *)(const void *)(page + i * BLOG_REC);
        if (r->magic == BLOG_MAGIC) { *out = *r; found = 1; }
    }
    return found;
}

#endif
