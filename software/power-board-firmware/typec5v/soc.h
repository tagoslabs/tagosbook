/* v43 coulomb / OCV fuel gauge. Pure logic: host tests (test_soc.c) and main.c.
 * BQ76920 CC: RS4 1 mOhm, LSB 8.44 µV → 8.44 mA over a 250 ms window.
 * ΔmAh = cc_counts * 8.44 * 0.25 / 3600. Sign matches pack_ma (+charge / −discharge). */
#ifndef SOC_H
#define SOC_H
#include <stdint.h>

#define SOC_MAGIC       0x43334353u   /* 'SCC3' */
#define SOC_FULL_MAH    30000u        /* BAK N21700 4S6P boot default */
#define SOC_REST_MA     200
#define SOC_REST_MS     600000u       /* 10 min at rest → OCV */
#define SOC_TTE_MIN     1u
#define SOC_TTE_MAX     2880u
#define SOC_I_DIV       300    /* ~30 s EWMA at a 100 ms sample; time uses this current */
#define SOC_SIGN_MA     200
#define SOC_CELL_FULL_MV 4150
#define SOC_SRC_NONE    0u
#define SOC_SRC_OCV     1u
#define SOC_SRC_CC      2u
#define SOC_F_SRC       0x3u
#define SOC_F_INV       0x4u
#define SOC_F_LOCK      0x8u

/* 4S pack rest OCV, BAK N21700-class NMC, SOC 0 / 10 / … / 100 %. */
static const int32_t soc_ocv_pack_mv[11] = {
    12000, 14000, 14480, 14800, 14960, 15120, 15280, 15480, 15800, 16280, 16800
};

typedef struct {
    int32_t  rem_milli;   /* remaining mAh * 1000 */
    uint32_t full_mah;
    uint32_t invert;
    uint32_t sign_lock;
    uint32_t rest_ms;
    int32_t  i_ma;        /* slow pack current for TTE/TTF, same sign as pack_ma */
    int32_t  i_q;         /* i_ma * SOC_I_DIV; integer EWMA must not freeze */
    uint32_t i_ok;
    uint32_t src;
    int32_t  last_cc;
} soc_t;

static inline uint32_t soc_ocv_pct(int32_t pack_mv)
{
    uint32_t i;
    if (pack_mv <= soc_ocv_pack_mv[0]) return 0u;
    if (pack_mv >= soc_ocv_pack_mv[10]) return 100u;
    for (i = 0; i < 10u; i++) {
        int32_t a = soc_ocv_pack_mv[i], b = soc_ocv_pack_mv[i + 1u], span;
        if (pack_mv >= b) continue;
        span = b - a;
        if (span <= 0) return i * 10u;
        return i * 10u + (uint32_t)(((pack_mv - a) * 10) / span);
    }
    return 100u;
}

static inline void soc_set_pct(soc_t *s, uint32_t pct)
{
    if (pct > 100u) pct = 100u;
    if (!s->full_mah) s->full_mah = SOC_FULL_MAH;
    s->rem_milli = (int32_t)((uint32_t)pct * s->full_mah * 10u);
}

static inline uint32_t soc_pct_floor(const soc_t *s)
{
    int64_t d;
    if (!s->full_mah || s->rem_milli <= 0) return 0u;
    d = (int64_t)s->rem_milli / ((int64_t)s->full_mah * 10);
    if (d < 0) return 0u;
    if (d > 100) return 100u;
    return (uint32_t)d;
}

/* Laptop display: nearest in 1..99. 0 only empty, 100 only rem >= full (not 99.5 %). */
static inline uint32_t soc_pct_of(const soc_t *s)
{
    int64_t den, num;
    uint32_t p;
    if (!s->full_mah) return 0u;
    if (s->rem_milli <= 0) return 0u;
    if (s->rem_milli >= (int32_t)s->full_mah * 1000) return 100u;
    den = (int64_t)s->full_mah * 10;
    num = (int64_t)s->rem_milli + den / 2;
    if (num < 0) return 0u;
    p = (uint32_t)(num / den);
    if (p < 1u) p = 1u;
    if (p > 99u) p = 99u;
    return p;
}

/* Follow charge up; drop only when truncated % is already below the shown value. */
static inline uint32_t soc_pct_hold(const soc_t *s, uint32_t *shown, uint8_t *ok)
{
    uint32_t p = soc_pct_of(s), fl = soc_pct_floor(s);
    if (!*ok) {
        *shown = p;
        *ok = 1u;
        return p;
    }
    if (p > *shown) *shown = p;
    else if (fl < *shown) *shown = p;
    return *shown;
}

static inline int32_t soc_capacity_mah(const soc_t *s)
{
    return s->rem_milli / 1000;
}

static inline void soc_clamp(soc_t *s)
{
    int32_t maxm;
    if (!s->full_mah) s->full_mah = SOC_FULL_MAH;
    maxm = (int32_t)s->full_mah * 1000;
    if (s->rem_milli < 0) s->rem_milli = 0;
    if (s->rem_milli > maxm) s->rem_milli = maxm;
}

static inline void soc_apply_ocv(soc_t *s, int32_t pack_mv)
{
    soc_set_pct(s, soc_ocv_pct(pack_mv));
    s->src = SOC_SRC_OCV;
}

static inline void soc_cc_accum(soc_t *s, int16_t raw, int32_t pack_ma)
{
    int32_t c = (int32_t)raw;
    if (s->invert) c = -c;
    if (!s->sign_lock && c != 0 && (pack_ma >= SOC_SIGN_MA || pack_ma <= -SOC_SIGN_MA)) {
        if ((c > 0) != (pack_ma > 0)) { s->invert = 1u; c = -c; }
        s->sign_lock = 1u;
    }
    s->last_cc = c;
    s->rem_milli += (int32_t)((int64_t)c * 211 / 360);   /* 8.44 mA * 0.25 s / 3600 * 1000 */
    soc_clamp(s);
    s->src = SOC_SRC_CC;
}

/* INA226 pack_ma, dt_ms. rem_milli is mAh*1000. Live board cannot use BQ CC_EN (OVRD kills the DSG FET). */
static inline void soc_ma_accum(soc_t *s, int32_t pack_ma, uint32_t dt_ms)
{
    s->last_cc = pack_ma;
    s->rem_milli += (int32_t)((int64_t)pack_ma * (int64_t)dt_ms / 3600);
    soc_clamp(s);
    s->src = SOC_SRC_CC;
}

static inline void soc_anchors(soc_t *s, int32_t pack_ma, int32_t max_cell_mv, uint32_t uv_hold)
{
    if (uv_hold) { s->rem_milli = 0; s->src = SOC_SRC_OCV; return; }
    if (pack_ma >= SOC_SIGN_MA && max_cell_mv >= SOC_CELL_FULL_MV) {
        soc_set_pct(s, 100u);
        s->src = SOC_SRC_CC;
    }
}

static inline void soc_rest_step(soc_t *s, int32_t pack_ma, int32_t pack_mv, uint32_t dt_ms)
{
    int32_t a = pack_ma;
    if (a < 0) a = -a;
    if (a < SOC_REST_MA) {
        s->rest_ms += dt_ms;
        if (s->rest_ms >= SOC_REST_MS) {
            s->rest_ms = SOC_REST_MS;
            /* Coulomb session: do not slam 20 % → 12 % after 10 min rest. OCV only if we never counted. */
            if (s->src != SOC_SRC_CC) soc_apply_ocv(s, pack_mv);
        }
    } else s->rest_ms = 0u;
}

static inline void soc_i_ewma(soc_t *s, int32_t pack_ma)
{
    int32_t div = (int32_t)SOC_I_DIV;
    if (!s->i_ok) {
        if (pack_ma <= (int32_t)SOC_SIGN_MA && pack_ma >= -(int32_t)SOC_SIGN_MA)
            return;
        s->i_ma = pack_ma;
        s->i_q = pack_ma * div;
        s->i_ok = 1u;
        return;
    }
    s->i_q += pack_ma - s->i_q / div;
    s->i_ma = s->i_q / div;
}

static inline uint32_t soc_clamp_min(int32_t m)
{
    if (m < (int32_t)SOC_TTE_MIN) m = (int32_t)SOC_TTE_MIN;
    if (m > (int32_t)SOC_TTE_MAX) m = (int32_t)SOC_TTE_MAX;
    return (uint32_t)m;
}

/* Minutes from remaining mAh and the same current that fills the coulomb counter.
 * Voltage / watts are not used: IR while charging must not change the clock. */
static inline void soc_tte_ttf(const soc_t *s, int32_t i_ma, uint32_t *tte, uint32_t *ttf)
{
    int32_t rem_mah = s->rem_milli / 1000;
    int32_t miss = (int32_t)s->full_mah - rem_mah;
    if (miss < 0) miss = 0;
    if (rem_mah < 0) rem_mah = 0;
    *tte = 0u;
    *ttf = 0u;
    if (i_ma > (int32_t)SOC_SIGN_MA)
        *ttf = soc_clamp_min((int32_t)(((int64_t)miss * 60) / i_ma));
    else if (i_ma < -(int32_t)SOC_SIGN_MA)
        *tte = soc_clamp_min((int32_t)(((int64_t)rem_mah * 60) / -i_ma));
}

static inline uint32_t soc_crc32_16(const uint32_t w[4])
{
    const uint8_t *p = (const uint8_t *)(const void *)w;
    uint32_t c = 0xFFFFFFFFu, i, b;
    for (i = 0; i < 16u; i++) {
        c ^= p[i];
        for (b = 0; b < 8u; b++) c = (c >> 1) ^ (0xEDB88320u & (uint32_t)-(int32_t)(c & 1u));
    }
    return ~c;
}

static inline void soc_bkp_pack(const soc_t *s, uint32_t out[5])
{
    uint32_t flags = (s->src & SOC_F_SRC) | (s->invert ? SOC_F_INV : 0u) | (s->sign_lock ? SOC_F_LOCK : 0u);
    out[0] = SOC_MAGIC;
    out[1] = (uint32_t)(s->rem_milli / 1000);
    out[2] = s->full_mah;
    out[3] = flags;
    out[4] = soc_crc32_16(out);
}

static inline int soc_bkp_unpack(soc_t *s, const uint32_t in[5])
{
    if (in[0] != SOC_MAGIC) return 0;
    if (soc_crc32_16(in) != in[4]) return 0;
    if (in[2] == 0u || in[2] > 200000u) return 0;
    s->full_mah = in[2];
    s->rem_milli = (int32_t)in[1] * 1000;
    soc_clamp(s);
    s->src = in[3] & SOC_F_SRC;
    s->invert = (in[3] & SOC_F_INV) ? 1u : 0u;
    s->sign_lock = (in[3] & SOC_F_LOCK) ? 1u : 0u;
    if (s->src == SOC_SRC_NONE) s->src = SOC_SRC_OCV;
    return 1;
}

#if defined(HOST_STM32G0XX_H) || !defined(STM32G0B1xx)
static uint32_t soc_tamp_mem[5];
static inline void soc_tamp_open(void) {}
static inline uint32_t soc_bkp_rd(uint32_t i) { return i < 5u ? soc_tamp_mem[i] : 0u; }
static inline void soc_bkp_wr(uint32_t i, uint32_t v) { if (i < 5u) soc_tamp_mem[i] = v; }
#else
static inline void soc_tamp_open(void)
{
    RCC->APBENR1 |= RCC_APBENR1_PWREN | RCC_APBENR1_RTCAPBEN;
    (void)RCC->APBENR1;
    PWR->CR1 |= PWR_CR1_DBP;
}
static inline uint32_t soc_bkp_rd(uint32_t i) { return *(&TAMP->BKP0R + i); }
static inline void soc_bkp_wr(uint32_t i, uint32_t v) { *(&TAMP->BKP0R + i) = v; }
#endif

static inline void soc_persist_save(const soc_t *s)
{
    uint32_t w[5];
    uint32_t i;
    soc_tamp_open();
    soc_bkp_pack(s, w);
    for (i = 0; i < 5u; i++) soc_bkp_wr(i, w[i]);
}

static inline int soc_persist_load(soc_t *s)
{
    uint32_t w[5];
    uint32_t i;
    soc_tamp_open();
    for (i = 0; i < 5u; i++) w[i] = soc_bkp_rd(i);
    return soc_bkp_unpack(s, w);
}

#endif
