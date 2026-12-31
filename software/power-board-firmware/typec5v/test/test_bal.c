/* v45 CELLBAL pick / hysteresis / duty / whitelist. No hardware. */
#include <stdio.h>
#include <string.h>
#include "../bal.h"

static int fails, checks;
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static void cells(int32_t *c, int32_t a, int32_t b, int32_t d, int32_t e)
{
    c[0] = a; c[1] = b; c[2] = d; c[3] = e;
}

int main(void)
{
    bal_st_t s;
    bal_in_t in;
    int32_t dv;
    uint8_t m;

    CHECK(bal_mask_ok(0) && bal_mask_ok(0x01) && bal_mask_ok(0x02) && bal_mask_ok(0x04) && bal_mask_ok(0x10), "ok masks");
    CHECK(!bal_mask_ok(0x08) && !bal_mask_ok(0x03) && !bal_mask_ok(0x11) && !bal_mask_ok(0x05), "bad masks");
    CHECK(bal_mask_of_phys(1) == 0x01u && bal_mask_of_phys(4) == 0x10u && bal_mask_of_phys(3) == 0x04u, "map");
    CHECK(bal_phys_of_mask(0x10u) == 4u && bal_phys_of_mask(0x08u) == 0u, "phys");

    memset(&s, 0, sizeof s);
    memset(&in, 0, sizeof in);
    in.cells_ok = 1; in.chg_on = 1; in.now_ms = 0;
    cells(in.cell_mv, 3700, 3700, 3700, 3700);
    m = bal_step(&s, &in, &dv);
    CHECK(m == 0 && dv == 0, "below 3900: mask %u dv %d", m, dv);

    cells(in.cell_mv, 3910, 3900, 3900, 3900);
    m = bal_step(&s, &in, &dv);
    CHECK(m == 0 && dv == 10, "dv 10 < 20: mask %u dv %d", m, dv);

    cells(in.cell_mv, 4050, 3900, 3900, 3900);
    m = bal_step(&s, &in, &dv);
    CHECK(m == 0x01u && dv == 150 && s.armed, "cell1 CB1 mask 0x%02x dv %d", m, dv);

    cells(in.cell_mv, 3900, 3900, 3900, 4050);
    in.now_ms = 2000;
    m = bal_step(&s, &in, &dv);
    CHECK(m == 0x10u && bal_phys_of_mask(m) == 4u, "cell4 CB5 mask 0x%02x", m);

    cells(in.cell_mv, 3860, 3848, 3848, 3848);
    in.now_ms = 3000;
    m = bal_step(&s, &in, &dv);
    CHECK(m != 0 && s.armed && dv == 12, "hysteresis still on max 3860 dv %d mask 0x%02x", dv, m);

    cells(in.cell_mv, 3840, 3835, 3835, 3835);
    in.now_ms = 4000;
    m = bal_step(&s, &in, &dv);
    CHECK(m == 0 && !s.armed, "off below 3850 mask %u", m);

    /* rest current 150/300 */
    memset(&s, 0, sizeof s);
    in.chg_on = 0; in.pack_ma = 200; in.now_ms = 0;
    cells(in.cell_mv, 4050, 3900, 3900, 3900);
    m = bal_step(&s, &in, &dv);
    CHECK(m == 0 && !s.rest, "200 mA does not enter rest");
    in.pack_ma = 100;
    m = bal_step(&s, &in, &dv);
    CHECK(m == 0x01u && s.rest, "100 mA rest on");
    in.pack_ma = 200;
    in.now_ms = 100;
    m = bal_step(&s, &in, &dv);
    CHECK(m == 0x01u && s.rest, "200 mA stays in rest (no flicker) mask 0x%02x", m);
    in.pack_ma = 350;
    in.now_ms = 200;
    m = bal_step(&s, &in, &dv);
    CHECK(m == 0 && !s.rest, "350 mA leaves rest");

    in.fault = 1; in.chg_on = 1; in.pack_ma = 1000; in.now_ms = 300;
    cells(in.cell_mv, 4050, 3900, 3900, 3900);
    m = bal_step(&s, &in, &dv);
    CHECK(m == 0, "fault forces 0");
    in.fault = 0; in.hot = 1;
    m = bal_step(&s, &in, &dv);
    CHECK(m == 0, "hot forces 0");
    in.hot = 0; in.cells_ok = 0;
    m = bal_step(&s, &in, &dv);
    CHECK(m == 0, "cells_ok 0");

    /* duty 5 s / 5 s */
    memset(&s, 0, sizeof s);
    in.cells_ok = 1; in.chg_on = 1; in.hot = 0; in.pack_ma = 1500; in.now_ms = 0;
    cells(in.cell_mv, 4050, 3900, 3900, 3900);
    m = bal_step(&s, &in, &dv);
    CHECK(m == 0x01u && s.duty_on, "duty start on");
    in.now_ms = 4999;
    m = bal_step(&s, &in, &dv);
    CHECK(m == 0x01u, "still on at 4999");
    in.now_ms = 5000;
    m = bal_step(&s, &in, &dv);
    CHECK(m == 0 && !s.duty_on && s.armed, "duty off at 5 s mask %u armed %u", m, s.armed);
    in.now_ms = 10000;
    m = bal_step(&s, &in, &dv);
    CHECK(m == 0x01u && s.duty_on, "duty on again at 10 s");

    bal_st_clear(&s);
    CHECK(s.mask == 0 && s.armed == 0 && s.rest == 0 && s.duty_run == 0, "clear");

    printf("test_bal: %d checks, %d failed\n", checks, fails);
    return fails ? 1 : 0;
}
