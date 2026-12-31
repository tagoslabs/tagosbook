/* v39 in-system update. STM32G0B1RB 128 KB is single-bank: a bootloader that is
 * never erased, two 56 KB app slots, CRC-32, and a 3-boot rollback.
 * Pure logic: no MMIO. Used by boot/main.c, main.c, and host tests. */
#ifndef OTA_H
#define OTA_H
#include <stdint.h>

#define OTA_FLASH_BASE     0x08000000u
#define OTA_BOOT_SIZE      0x3800u          /* pages 0..6, 14 KB, never erased */
#define OTA_META_BASE      0x08003800u      /* page 7, 2 KB boot-count records */
#define OTA_META_SIZE      0x800u
#define OTA_BLOG_BYTES     256u             /* last 256 B: enter_fault black box, not META */
#define OTA_META_REC_MAX   ((OTA_META_SIZE - OTA_BLOG_BYTES) / 16u)
#define OTA_SLOT_SIZE      0xE000u          /* 56 KB = 28 pages */
#define OTA_TRLSZ          32u
#define OTA_PAYLOAD_MAX    (OTA_SLOT_SIZE - OTA_TRLSZ)
#define OTA_SLOT0_BASE     0x08004000u
#define OTA_SLOT1_BASE     0x08012000u
#define OTA_PAGE           2048u
#define OTA_APP_MAX        (OTA_SLOT_SIZE - 2u * OTA_PAGE) /* 0xD000: SOC-NV page; app CRC must not cover it */
#define OTA_ATTEMPTS_MAX   3u
#define OTA_CONFIRM_MS     5000u
#define OTA_RX_GAP_MS      2000u

#define OTA_MAGIC          0x3141544Fu      /* 'OTA1' */
#define OTA_MAGIC2         0x3241544Fu      /* 'OTA2' */
#define OTA_META_MAGIC     0x4154454Du      /* 'META' */

#define OTA_ERR_OK         0u
#define OTA_ERR_SIZE       1u
#define OTA_ERR_SEQ        2u
#define OTA_ERR_CRC        3u
#define OTA_ERR_FLASH      4u
#define OTA_ERR_TIMEOUT    5u
#define OTA_ERR_BUSY       6u
#define OTA_ERR_VEC        7u
#define OTA_ERR_PROT       8u
#define OTA_ERR_SLOT       9u

typedef struct {
    uint32_t magic;
    uint32_t size;
    uint32_t crc32;
    uint32_t version;
    uint32_t seq;
    uint32_t slot;
    uint32_t hdr_crc;
    uint32_t magic2;
} ota_trl_t;

typedef struct {
    uint32_t magic;
    uint32_t slot;
    uint32_t attempts;
    uint32_t seq;
} ota_meta_rec_t;

typedef struct {
    uint32_t ok;
    uint32_t slot;
    uint32_t seq;
    uint32_t version;
} ota_choice_t;

typedef struct {
    uint32_t kind;     /* PROD_CMD_* / OTA via prod.h */
    uint32_t size;
    uint32_t crc;
    uint32_t seq;
} ota_req_t;

_Static_assert(sizeof(ota_trl_t) == 32, "ota trailer");
_Static_assert(sizeof(ota_meta_rec_t) == 16, "ota meta");
_Static_assert((OTA_SLOT_SIZE % OTA_PAGE) == 0, "slot pages");
_Static_assert((OTA_BOOT_SIZE % OTA_PAGE) == 0, "boot pages");

static inline uint32_t ota_crc32(const uint8_t *p, uint32_t n)
{
    uint32_t c = 0xFFFFFFFFu;
    uint32_t i, b;
    for (i = 0; i < n; i++) {
        c ^= p[i];
        for (b = 0; b < 8u; b++) c = (c >> 1) ^ (0xEDB88320u & (uint32_t)-(int32_t)(c & 1u));
    }
    return ~c;
}

static inline uint32_t ota_slot_base(uint32_t slot)
{
    return slot ? OTA_SLOT1_BASE : OTA_SLOT0_BASE;
}

static inline uint32_t ota_page_of(uint32_t addr)
{
    return (addr - OTA_FLASH_BASE) / OTA_PAGE;
}

static inline int ota_addr_protected(uint32_t addr)
{
    return addr < OTA_META_BASE;
}

static inline uint32_t ota_hdr_crc(const ota_trl_t *t)
{
    return ota_crc32((const uint8_t *)(const void *)t, 24u);
}

static inline void ota_trl_fill(ota_trl_t *t, uint32_t size, uint32_t crc, uint32_t ver, uint32_t seq, uint32_t slot)
{
    t->magic = OTA_MAGIC;
    t->size = size;
    t->crc32 = crc;
    t->version = ver;
    t->seq = seq;
    t->slot = slot;
    t->hdr_crc = ota_hdr_crc(t);
    t->magic2 = OTA_MAGIC2;
}

static inline const ota_trl_t *ota_trl_at(const uint8_t *slot)
{
    return (const ota_trl_t *)(slot + OTA_SLOT_SIZE - OTA_TRLSZ);
}

static inline int ota_vec_ok(const uint8_t *slot, uint32_t size, uint32_t slot_id)
{
    uint32_t sp, rv, base, end;
    if (size < 8u || size > OTA_PAYLOAD_MAX) return 0;
    sp = *(const uint32_t *)(const void *)slot;
    rv = *(const uint32_t *)(const void *)(slot + 4);
    base = ota_slot_base(slot_id);
    end = base + size;
    if (sp < 0x20000000u || sp > 0x20024000u || (sp & 3u)) return 0;
    if (!(rv & 1u)) return 0;
    rv &= ~1u;
    return rv >= base && rv < end;
}

static inline int ota_trl_ok(const uint8_t *slot, uint32_t expect_id)
{
    const ota_trl_t *t = ota_trl_at(slot);
    if (t->magic != OTA_MAGIC || t->magic2 != OTA_MAGIC2) return 0;
    if (t->slot != expect_id || t->seq == 0u || t->seq == 0xFFFFFFFFu) return 0;
    if (t->size < 8u || t->size > OTA_PAYLOAD_MAX) return 0;
    if (t->hdr_crc != ota_hdr_crc(t)) return 0;
    if (t->crc32 != ota_crc32(slot, t->size)) return 0;
    if (!ota_vec_ok(slot, t->size, expect_id)) return 0;
    return 1;
}

static inline void ota_meta_scan(const uint8_t *page, uint32_t attempts[2], uint32_t *max_seq)
{
    uint32_t i;
    attempts[0] = attempts[1] = 0;
    *max_seq = 0;
    for (i = 0; i < OTA_META_REC_MAX; i++) {
        const ota_meta_rec_t *r = (const ota_meta_rec_t *)(const void *)(page + i * 16u);
        if (r->magic == 0xFFFFFFFFu) break;
        if (r->magic != OTA_META_MAGIC || r->slot > 1u) continue;
        attempts[r->slot] = r->attempts;
        if (r->seq > *max_seq) *max_seq = r->seq;
    }
}

static inline int ota_meta_next(const uint8_t *page)
{
    uint32_t i;
    for (i = 0; i < OTA_META_REC_MAX; i++) {
        const ota_meta_rec_t *r = (const ota_meta_rec_t *)(const void *)(page + i * 16u);
        if (r->magic == 0xFFFFFFFFu) return (int)i;
    }
    return -1;
}

/* Highest seq among trailers that CRC and whose boot-attempts are below the cap. */
static inline int ota_pick(const uint8_t *s0, const uint8_t *s1, const uint32_t attempts[2], ota_choice_t *out)
{
    ota_choice_t a, b;
    int ha, hb;
    a.ok = ota_trl_ok(s0, 0u) && attempts[0] < OTA_ATTEMPTS_MAX;
    b.ok = ota_trl_ok(s1, 1u) && attempts[1] < OTA_ATTEMPTS_MAX;
    if (a.ok) {
        const ota_trl_t *t = ota_trl_at(s0);
        a.slot = 0; a.seq = t->seq; a.version = t->version;
    }
    if (b.ok) {
        const ota_trl_t *t = ota_trl_at(s1);
        b.slot = 1; b.seq = t->seq; b.version = t->version;
    }
    ha = a.ok ? 1 : 0;
    hb = b.ok ? 1 : 0;
    if (!ha && !hb) { out->ok = 0; out->slot = 0; out->seq = 0; out->version = 0; return 0; }
    if (ha && hb) *out = (b.seq > a.seq) ? b : a;
    else *out = ha ? a : b;
    out->ok = 1;
    return 1;
}

static inline uint32_t ota_inactive(uint32_t run_slot)
{
    return run_slot ? 0u : 1u;
}

static inline uint32_t ota_accept_req(uint32_t size, uint32_t seq, uint32_t max_seq)
{
    if (size < 8u || size > OTA_PAYLOAD_MAX) return OTA_ERR_SIZE;
    if (seq == 0u || seq == 0xFFFFFFFFu || seq <= max_seq) return OTA_ERR_SEQ;
    return OTA_ERR_OK;
}

#endif
