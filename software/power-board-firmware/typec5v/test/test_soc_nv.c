/* v49: flash ring of coulomb snapshots, no hardware. */
#include <stdio.h>
#include <string.h>
#include "../soc.h"
#include "../soc_nv.h"

static int fails, checks;
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

int main(void)
{
    uint8_t pa[OTA_PAGE], pb[OTA_PAGE];
    soc_nv_rec_t r, out;
    soc_t s;
    int i;

    CHECK(SOC_NV_N == 64u && SOC_NV_OFF == 0xD000u, "layout n %u off 0x%x", SOC_NV_N, SOC_NV_OFF);
    CHECK(soc_nv_fits_payload(50008u) == 1, "v53 fits");
    CHECK(soc_nv_fits_payload(SOC_NV_OFF) == 1, "exact page");
    CHECK(soc_nv_fits_payload(SOC_NV_OFF + 1u) == 0, "one past");
    CHECK(soc_nv_fits_payload(53944u) == 0, "v69 overlaps");
    CHECK(soc_nv_fits_payload(7u) == 0, "tiny");
    memset(pa, 0xFF, sizeof pa);
    memset(pb, 0xFF, sizeof pb);
    CHECK(soc_nv_next(pa) == 0, "empty next");
    CHECK(!soc_nv_last(pa, &out), "empty last");
    CHECK(!soc_nv_pick(pa, pb, &out), "empty pick");

    memset(&s, 0, sizeof s);
    s.full_mah = SOC_FULL_MAH;
    soc_set_pct(&s, 24u);
    s.src = SOC_SRC_CC;
    soc_nv_fill(&r, &s, 1u);
    CHECK(r.w[0] == SOC_MAGIC && r.seq == 1u, "fill");
    memcpy(pa, &r, 32);
    CHECK(soc_nv_next(pa) == 1, "next after 1");
    CHECK(soc_nv_last(pa, &out) && out.seq == 1u && out.w[1] == 7200u, "last rem %u", out.w[1]);

    soc_set_pct(&s, 25u);
    soc_nv_fill(&r, &s, 2u);
    memcpy(pa + 32, &r, 32);
    CHECK(soc_nv_last(pa, &out) && out.seq == 2u && out.w[1] == 7500u, "newer wins");

    soc_nv_fill(&r, &s, 9u);
    memcpy(pb, &r, 32);
    CHECK(soc_nv_pick(pa, pb, &out) && out.seq == 9u, "other slot seq %u", out.seq);

    memset(pa, 0xFF, sizeof pa);
    for (i = 0; i < (int)SOC_NV_N; i++) {
        soc_nv_fill(&r, &s, (uint32_t)(i + 1));
        memcpy(pa + (uint32_t)i * 32u, &r, 32);
    }
    CHECK(soc_nv_next(pa) == -1, "full");
    CHECK(soc_nv_last(pa, &out) && out.seq == SOC_NV_N, "last of full seq %u", out.seq);

    {
        soc_nv_rec_t a, b;
        soc_nv_fill(&a, &s, 1u);
        soc_nv_fill(&b, &s, 2u);
        CHECK(soc_nv_same(&a, &b), "same rem skips");
        soc_set_pct(&s, 26u);
        soc_nv_fill(&b, &s, 3u);
        CHECK(!soc_nv_same(&a, &b), "changed rem");
    }

    printf("test_soc_nv: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
