/* v43 host tests for soc.h: OCV LUT, coulomb ΔmAh, sign invert, tte/ttf, TAMP magic/CRC. */
#define HOST_STM32G0XX_H
#include <stdio.h>
#include <string.h>
#include "../soc.h"

static int fails, checks;
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

int main(void)
{
    soc_t s;
    uint32_t w[5], tte, ttf;

    CHECK(soc_ocv_pct(11999) == 0u, "ocv empty");
    CHECK(soc_ocv_pct(16800) == 100u, "ocv full");
    CHECK(soc_ocv_pct(15120) == 50u, "ocv 50");
    CHECK(soc_ocv_pct(14480) == 20u, "ocv 20");

    memset(&s, 0, sizeof s);
    s.full_mah = SOC_FULL_MAH;
    soc_apply_ocv(&s, 15120);
    CHECK(s.src == SOC_SRC_OCV && soc_pct_of(&s) == 50u, "apply ocv pct %u src %u", soc_pct_of(&s), s.src);
    CHECK(soc_capacity_mah(&s) == 15000, "capacity %d", soc_capacity_mah(&s));

    /* 118 counts * 8.44 mA ≈ 1 A for 250 ms → ≈ 0.069 mAh */
    soc_ma_accum(&s, 1000, 3600u);   /* 1 A for 1 s → 1 mAh */
    CHECK(s.src == SOC_SRC_CC && soc_capacity_mah(&s) == 15001, "ina 1 A 1 s cap %d", soc_capacity_mah(&s));
    soc_cc_accum(&s, 118, 1000);
    CHECK(s.src == SOC_SRC_CC && s.sign_lock == 1u && s.invert == 0u, "charge sign lock inv %u", s.invert);
    CHECK(soc_capacity_mah(&s) >= 15000, "charge increased %d", soc_capacity_mah(&s));

    memset(&s, 0, sizeof s);
    s.full_mah = SOC_FULL_MAH;
    soc_set_pct(&s, 50u);
    soc_cc_accum(&s, 118, -1000);   /* BQ discharge-positive vs pack_ma negative → invert */
    CHECK(s.invert == 1u && s.sign_lock == 1u, "discharge invert");
    CHECK(soc_capacity_mah(&s) <= 15000, "discharge decreased %d", soc_capacity_mah(&s));

    memset(&s, 0, sizeof s);
    s.full_mah = SOC_FULL_MAH;
    soc_set_pct(&s, 40u);
    soc_anchors(&s, 500, 4150, 0u);
    CHECK(soc_pct_of(&s) == 100u, "full cell anchor %u", soc_pct_of(&s));
    soc_anchors(&s, 0, 3700, 1u);
    CHECK(soc_pct_of(&s) == 0u && soc_capacity_mah(&s) == 0, "UV anchor");

    memset(&s, 0, sizeof s);
    s.full_mah = SOC_FULL_MAH;
    soc_set_pct(&s, 50u);
    soc_tte_ttf(&s, -100, &tte, &ttf);
    CHECK(tte == 0u && ttf == 0u, "idle tte/ttf");
    soc_tte_ttf(&s, -1000, &tte, &ttf);
    CHECK(tte == 900u && ttf == 0u, "tte 15000 mAh / 1 A = 900 min, got %u", tte);
    soc_tte_ttf(&s, 1000, &tte, &ttf);
    CHECK(ttf == 900u && tte == 0u, "ttf 15000 mAh / 1 A = 900 min, got %u", ttf);
    soc_tte_ttf(&s, 1124, &tte, &ttf);
    CHECK(ttf == (uint32_t)((15000 * 60) / 1124) && tte == 0u, "ttf from pack_ma %u", ttf);

    memset(&s, 0, sizeof s);
    s.full_mah = SOC_FULL_MAH;
    soc_set_pct(&s, 50u);
    soc_i_ewma(&s, 0);
    CHECK(s.i_ok == 0u, "idle does not seed EWMA");
    soc_i_ewma(&s, 1174);
    CHECK(s.i_ok == 1u && s.i_ma == 1174, "seed on real current %d", s.i_ma);
    {
        soc_t z;
        uint32_t n;
        memset(&z, 0, sizeof z);
        z.i_ok = 1u;   /* reboot seeded 0: old /DIV froze ~300 mA below */
        for (n = 0; n < 3000u; n++) soc_i_ewma(&z, 1174);
        CHECK(z.i_ma >= 1172 && z.i_ma <= 1176, "q-EWMA reaches 1174 from 0, got %d", z.i_ma);
        z.i_ma = 875;
        z.i_q = 875 * (int32_t)SOC_I_DIV;
        z.i_ok = 1u;
        soc_i_ewma(&z, 1174);
        CHECK(z.i_q > 875 * (int32_t)SOC_I_DIV, "q-EWMA moves when |dI| < DIV");
    }

    memset(&s, 0, sizeof s);
    s.full_mah = SOC_FULL_MAH;
    soc_set_pct(&s, 33u);
    s.src = SOC_SRC_CC;
    s.invert = 1u;
    s.sign_lock = 1u;
    soc_bkp_pack(&s, w);
    CHECK(w[0] == SOC_MAGIC && w[4] == soc_crc32_16(w), "crc");
    {
        soc_t r;
        memset(&r, 0, sizeof r);
        CHECK(soc_bkp_unpack(&r, w) == 1, "unpack");
        CHECK(r.full_mah == SOC_FULL_MAH && r.invert == 1u && r.sign_lock == 1u && r.src == SOC_SRC_CC, "flags");
        CHECK(soc_capacity_mah(&r) == soc_capacity_mah(&s), "rem %d vs %d", soc_capacity_mah(&r), soc_capacity_mah(&s));
    }
    memset(&s, 0, sizeof s);
    s.full_mah = SOC_FULL_MAH;
    s.rem_milli = 3895 * 1000;   /* 12.983 % — was truncated to 12 */
    CHECK(soc_pct_of(&s) == 13u && soc_pct_floor(&s) == 12u, "3895 mAh -> 13 (floor 12)");
    s.rem_milli = 3749 * 1000;   /* 12.496 % */
    CHECK(soc_pct_of(&s) == 12u, "3749 mAh -> 12");
    s.rem_milli = 3750 * 1000;   /* 12.5 % */
    CHECK(soc_pct_of(&s) == 13u, "3750 mAh -> 13");
    s.rem_milli = 0;
    CHECK(soc_pct_of(&s) == 0u, "empty 0");
    s.rem_milli = 120 * 1000;    /* 0.4 % */
    CHECK(soc_pct_of(&s) == 1u, "0.4 %% still 1");
    s.rem_milli = 29880 * 1000;  /* 99.6 % */
    CHECK(soc_pct_of(&s) == 99u, "99.6 %% stays 99 until full");
    s.rem_milli = 30000 * 1000;
    CHECK(soc_pct_of(&s) == 100u, "full 100");
    {
        uint32_t shown = 13u;
        uint8_t ok = 1u;
        s.rem_milli = 3895 * 1000;
        CHECK(soc_pct_hold(&s, &shown, &ok) == 13u, "hold keeps 13 at 12.98 %%");
        s.rem_milli = 3700 * 1000;   /* 12.333 %, round 12, floor 12 */
        CHECK(soc_pct_hold(&s, &shown, &ok) == 12u, "hold drops when floor < shown");
    }

    memset(&s, 0, sizeof s);
    s.full_mah = SOC_FULL_MAH;
    soc_set_pct(&s, 50u);
    s.src = SOC_SRC_CC;
    soc_rest_step(&s, 0, 14000, SOC_REST_MS);
    CHECK(s.src == SOC_SRC_CC && soc_pct_of(&s) == 50u, "rest does not overwrite CC %u src %u", soc_pct_of(&s), s.src);
    s.src = SOC_SRC_NONE;
    soc_rest_step(&s, 0, 14480, 100u);
    CHECK(s.src == SOC_SRC_OCV && soc_pct_of(&s) == 20u, "non-CC rest applies OCV %u", soc_pct_of(&s));

    w[4] ^= 1u;
    CHECK(soc_bkp_unpack(&s, w) == 0, "bad crc");
    w[0] = 0;
    CHECK(soc_bkp_unpack(&s, w) == 0, "bad magic");

    printf("test_soc: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
