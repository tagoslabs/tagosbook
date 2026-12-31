/* Coulomb snapshot in flash: second-to-last page of each app slot.
 * Survives J4 (VDD loss). Not 1 Hz: append when mAh/flags change, erase the page when full.
 * Boot pages 0–6 never touched. Trailer page of the slot is not this page.
 * v70: do not erase/write if the OTA payload size overlaps this page (CRC brick). */
#ifndef SOC_NV_H
#define SOC_NV_H
#include <stdint.h>
#include "ota.h"
#include "soc.h"

#define SOC_NV_REC  32u
#define SOC_NV_N    (OTA_PAGE / SOC_NV_REC)
#define SOC_NV_OFF  OTA_APP_MAX   /* 0xD000: second-to-last slot page, never inside payload CRC */

typedef struct {
    uint32_t w[5];     /* same packing as TAMP: magic, rem_mah, full, flags, crc */
    uint32_t seq;
    uint32_t rsv[2];
} soc_nv_rec_t;

_Static_assert(sizeof(soc_nv_rec_t) == SOC_NV_REC, "soc nv rec");
_Static_assert((SOC_NV_N * SOC_NV_REC) == OTA_PAGE, "soc nv page");
_Static_assert(SOC_NV_OFF == 0xD000u, "soc nv off");
_Static_assert((SOC_NV_OFF % OTA_PAGE) == 0u, "soc nv aligned");
_Static_assert(SOC_NV_OFF + OTA_PAGE <= OTA_SLOT_SIZE - OTA_TRLSZ, "not trailer");

/* 0 = writing SOC-NV would erase/program bytes inside the OTA payload (v61+ brick). */
static inline int soc_nv_fits_payload(uint32_t img_size)
{
    return (img_size >= 8u && img_size <= SOC_NV_OFF) ? 1 : 0;
}

static inline int soc_nv_next(const uint8_t *page)
{
    uint32_t i;
    for (i = 0u; i < SOC_NV_N; i++) {
        const soc_nv_rec_t *r = (const soc_nv_rec_t *)(const void *)(page + i * SOC_NV_REC);
        if (r->w[0] == 0xFFFFFFFFu) return (int)i;
    }
    return -1;
}

static inline int soc_nv_last(const uint8_t *page, soc_nv_rec_t *out)
{
    uint32_t i, best = 0u;
    int found = 0;
    soc_t tmp;
    for (i = 0u; i < SOC_NV_N; i++) {
        const soc_nv_rec_t *r = (const soc_nv_rec_t *)(const void *)(page + i * SOC_NV_REC);
        if (!soc_bkp_unpack(&tmp, r->w)) continue;
        if (!found || r->seq >= best) {
            best = r->seq;
            *out = *r;
            found = 1;
        }
    }
    return found;
}

static inline int soc_nv_pick(const uint8_t *a, const uint8_t *b, soc_nv_rec_t *out)
{
    soc_nv_rec_t ra, rb;
    int ha = soc_nv_last(a, &ra);
    int hb = soc_nv_last(b, &rb);
    if (ha && hb) {
        *out = (rb.seq >= ra.seq) ? rb : ra;
        return 1;
    }
    if (ha) { *out = ra; return 1; }
    if (hb) { *out = rb; return 1; }
    return 0;
}

static inline void soc_nv_fill(soc_nv_rec_t *r, const soc_t *s, uint32_t seq)
{
    soc_bkp_pack(s, r->w);
    r->seq = seq;
    r->rsv[0] = 0u;
    r->rsv[1] = 0u;
}

static inline int soc_nv_same(const soc_nv_rec_t *a, const soc_nv_rec_t *b)
{
    return a->w[1] == b->w[1] && a->w[2] == b->w[2] && a->w[3] == b->w[3];
}

#endif
