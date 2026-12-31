/* v45 BQ76920 CELLBAL1: one physical cell, 4S map 1/2/3/5, never CB4.
 * External Q30–Q33 ~190 mA / 0.8 W. Host-testable, no MMIO. */
#ifndef BAL_H
#define BAL_H
#include <stdint.h>

#define BAL_ON_MV        3900
#define BAL_OFF_MV       3850
#define BAL_START_DV     20
#define BAL_STOP_DV      10
#define BAL_REST_IN_MA   150
#define BAL_REST_OUT_MA  300
#define BAL_HOLD_MS      1000u
#define BAL_DUTY_MS      5000u

typedef struct {
    uint8_t  rest;
    uint8_t  armed;
    uint8_t  duty_on;
    uint8_t  duty_run;
    uint8_t  mask;
    uint32_t duty_t0;
    uint32_t hold_ms;
} bal_st_t;

typedef struct {
    int32_t  cell_mv[4];   /* physical 1..4 = vc0, vc1, vc2, vc4 */
    int32_t  pack_ma;
    uint8_t  chg_on;
    uint8_t  fault;
    uint8_t  hot;
    uint8_t  cells_ok;
    uint32_t now_ms;
} bal_in_t;

static inline int bal_mask_ok(uint8_t m)
{
    return m == 0u || m == 0x01u || m == 0x02u || m == 0x04u || m == 0x10u;
}

static inline uint8_t bal_mask_of_phys(uint32_t phys)
{
    if (phys == 1u) return 0x01u;
    if (phys == 2u) return 0x02u;
    if (phys == 3u) return 0x04u;
    if (phys == 4u) return 0x10u;
    return 0u;
}

static inline uint32_t bal_phys_of_mask(uint8_t m)
{
    if (m == 0x01u) return 1u;
    if (m == 0x02u) return 2u;
    if (m == 0x04u) return 3u;
    if (m == 0x10u) return 4u;
    return 0u;
}

static inline int32_t bal_abs_ma(int32_t ma)
{
    return ma < 0 ? -ma : ma;
}

static inline void bal_minmax(const int32_t c[4], int32_t *mn, int32_t *mx, uint32_t *imax)
{
    uint32_t i, hi = 0u;
    int32_t lo = c[0], h = c[0];
    for (i = 1u; i < 4u; i++) {
        if (c[i] < lo) lo = c[i];
        if (c[i] > h) { h = c[i]; hi = i; }
    }
    *mn = lo; *mx = h;
    if (imax) *imax = hi;
}

static inline uint8_t bal_pick(const int32_t c[4])
{
    int32_t mn, mx;
    uint32_t imax;
    bal_minmax(c, &mn, &mx, &imax);
    return bal_mask_of_phys(imax + 1u);
}

static inline void bal_st_clear(bal_st_t *s)
{
    s->rest = 0;
    s->armed = 0;
    s->duty_on = 0;
    s->duty_run = 0;
    s->mask = 0;
    s->duty_t0 = 0;
    s->hold_ms = 0;
}

/* Next CELLBAL1 value. Immediate 0 on fault/hot. Rest current has 150/300 mA hysteresis. */
static inline uint8_t bal_step(bal_st_t *s, const bal_in_t *in, int32_t *dv_out)
{
    int32_t mn, mx, dv, ap;
    uint8_t pick, want, applied, volt_ok, mode_ok;

    bal_minmax(in->cell_mv, &mn, &mx, 0);
    dv = mx - mn;
    if (dv_out) *dv_out = dv;
    ap = bal_abs_ma(in->pack_ma);

    if (in->chg_on) {
        s->rest = 0;
        mode_ok = 1u;
    } else {
        if (s->rest) {
            if (ap >= BAL_REST_OUT_MA) s->rest = 0;
        } else if (ap <= BAL_REST_IN_MA) {
            s->rest = 1;
        }
        mode_ok = s->rest;
    }

    if (s->armed)
        volt_ok = (mx >= BAL_OFF_MV && dv >= BAL_STOP_DV) ? 1u : 0u;
    else
        volt_ok = (mx >= BAL_ON_MV && dv >= BAL_START_DV) ? 1u : 0u;

    want = (!in->fault && !in->hot && in->cells_ok && mode_ok && volt_ok) ? 1u : 0u;
    s->armed = want;

    if (!want) {
        s->duty_on = 0;
        s->duty_run = 0;
        s->duty_t0 = 0;
        s->mask = 0;
        return 0;
    }

    pick = bal_pick(in->cell_mv);
    if (!s->duty_run) {
        s->duty_run = 1u;
        s->duty_t0 = in->now_ms;
        s->duty_on = 1u;
    } else if ((in->now_ms - s->duty_t0) >= BAL_DUTY_MS) {
        s->duty_on = (uint8_t)(s->duty_on ? 0u : 1u);
        s->duty_t0 = in->now_ms;
    }
    applied = s->duty_on ? pick : 0u;
    if (applied && s->mask && applied != s->mask && (in->now_ms - s->hold_ms) < BAL_HOLD_MS)
        applied = s->mask;
    if (applied != s->mask) s->hold_ms = in->now_ms;
    s->mask = applied;
    return applied;
}

#endif
