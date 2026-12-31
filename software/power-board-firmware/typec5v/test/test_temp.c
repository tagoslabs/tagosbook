/* typec5v v23: host test of the temperature conversions of calc.h (the very code the firmware runs; pure integer maths, libm only here for the reference). */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "calc.h"

static int fails, checks;
#define CHECK(c, ...) do { checks++; if (!(c)) { fails++; printf("  FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static double exact_c(int raw)   /* Beta 3950, 10 k at 25 C, ratiometric 12-bit divider with the 10 k pull-up on top */
{
    double r = 10000.0 * raw / (4095.0 - raw);
    return 1.0 / (1.0 / 298.15 + log(r / 10000.0) / 3950.0) - 273.15;
}
static int raw_of_c(double c) { double x = exp(3950.0 * (1.0 / (c + 273.15) - 1.0 / 298.15)); return (int)lround(4095.0 * x / (1.0 + x)); }

int main(void)
{
    /* 1. NTC: every ADC code that reads -40..+150 C, against the exact Beta formula (spec: <= 0.2 C over -20..+125 C) */
    double worst_spec = 0.0, worst_all = 0.0; int n_spec = 0, n_all = 0;
    for (int raw = 1; raw < 4095; raw++) {
        int32_t c10; int cl = ntc_eval(raw, &c10);
        double ex = exact_c(raw);
        if (cl == 0) {
            double e = fabs(c10 / 10.0 - ex);
            if (e > worst_all) worst_all = e;
            n_all++;
            if (ex >= -20.0 && ex <= 125.0) { if (e > worst_spec) worst_spec = e; n_spec++; }
            CHECK(ex >= -40.1 && ex <= 150.1, "raw %d classed valid but %.1f C", raw, ex);
        } else if (cl == 3) {
            CHECK(ex < -39.5 || ex > 149.5, "raw %d out of range but %.1f C", raw, ex);
        }
    }
    printf("  NTC LUT: %d codes in -20..+125 C worst error %.3f C; %d codes in -40..+150 C worst %.3f C\n", n_spec, worst_spec, n_all, worst_all);
    CHECK(worst_spec <= 0.2, "NTC error %.3f C > 0.2 C over -20..+125 C", worst_spec);
    CHECK(worst_all <= 0.2, "NTC error %.3f C > 0.2 C over the whole table", worst_all);
    CHECK(n_spec > 2000, "only %d codes tested", n_spec);

    /* 2. nominal points of the part: 10 k at 25 C, 3950 K */
    struct { double c; } pt[] = { {-20.0}, {0.0}, {25.0}, {50.0}, {85.0}, {100.0}, {125.0} };
    for (unsigned i = 0; i < sizeof pt / sizeof pt[0]; i++) {
        int raw = raw_of_c(pt[i].c); int32_t c10; int cl = ntc_eval(raw, &c10);
        CHECK(cl == 0 && fabs(c10 / 10.0 - pt[i].c) <= 0.25, "%.0f C: raw %d -> class %d %.1f C", pt[i].c, raw, cl, c10 / 10.0);
    }
    {   int32_t c10; ntc_eval(2048, &c10); CHECK(c10 == 250, "10 k = 25.0 C, got %d", c10); }
    CHECK(ntc_ohm_from_raw(2048) >= 9995u && ntc_ohm_from_raw(2048) <= 10005u, "ohm at mid scale %u", ntc_ohm_from_raw(2048));
    CHECK(ntc_ohm_from_raw(4095) == NTC_OHM_OPEN && ntc_ohm_from_raw(0) == 0u && ntc_ohm_from_raw(-1) == 0u, "ohm edge values");

    /* 3. NTC open / short edge cases */
    { int32_t c10 = 0;
      CHECK(ntc_eval(4095, &c10) == 1 && c10 == TEMP_INVALID, "open at full scale");
      CHECK(ntc_eval(NTC_OPEN_RAW, &c10) == 1 && c10 == TEMP_INVALID, "open at the threshold");
      CHECK(ntc_eval(NTC_OPEN_RAW - 1, &c10) != 1, "open threshold is sharp");
      CHECK(ntc_eval(0, &c10) == 2 && c10 == TEMP_INVALID, "short at 0");
      CHECK(ntc_eval(NTC_SHORT_RAW, &c10) == 2 && c10 == TEMP_INVALID, "short at the threshold");
      CHECK(ntc_eval(NTC_SHORT_RAW + 1, &c10) != 2, "short threshold is sharp");
      CHECK(ntc_eval(raw_of_c(150.0), &c10) != 2, "+150 C (raw %d) must not read as short", raw_of_c(150.0));
      CHECK(ntc_eval(raw_of_c(-40.0), &c10) != 1, "-40 C (raw %d) must not read as open", raw_of_c(-40.0));
      CHECK(ntc_eval(-1, &c10) != 0 && c10 == TEMP_INVALID, "failed conversion is never valid"); }

    /* 4. STM32G0B1 die temperature + VDDA (typical calibration words, DS13560) */
    {
        const uint32_t cal1 = 1038, cal2 = 1381, vcal = 1655;
        CHECK(mcu_vdda_mv((int32_t)vcal, vcal) == 3000u, "VDDA at the calibration point %u", mcu_vdda_mv((int32_t)vcal, vcal));
        for (int vdda = 1800; vdda <= 3600; vdda += 100) {
            int32_t vr = (int32_t)lround(3000.0 * vcal / vdda);
            uint32_t got = mcu_vdda_mv(vr, vcal);
            CHECK(abs((int)got - vdda) <= vdda / 600 + 3, "VDDA %d mV read as %u", vdda, got);
        }
        CHECK(mcu_vdda_mv(0, vcal) == 0u && mcu_vdda_mv(-1, vcal) == 0u && mcu_vdda_mv(1655, 0) == 0u && mcu_vdda_mv(4095, vcal) == 0u, "VDDA invalid inputs");
        for (int t = -400; t <= 1250; t += 25) {
            for (int vdda = 3000; vdda <= 3600; vdda += 300) {
                int32_t ts = (int32_t)lround(((double)cal1 + (double)(cal2 - cal1) * (t / 10.0 - 30.0) / 100.0) * 3000.0 / vdda);
                uint32_t vd = mcu_vdda_mv((int32_t)lround(3000.0 * vcal / vdda), vcal);
                int32_t c10 = mcu_c10_from_raw(ts, vd, cal1, cal2);
                CHECK(c10 != TEMP_INVALID && abs(c10 - t) <= 12, "die %.1f C at VDDA %d: %.1f C", t / 10.0, vdda, c10 / 10.0);   /* 1 LSB = 0.29 C */
            }
        }
        CHECK(mcu_c10_from_raw((int32_t)cal1, 3000u, cal1, cal2) == 300, "TS_CAL1 = 30.0 C");
        CHECK(mcu_c10_from_raw((int32_t)cal2, 3000u, cal1, cal2) == 1300, "TS_CAL2 = 130.0 C");
        CHECK(mcu_c10_from_raw(1000, 0u, cal1, cal2) == TEMP_INVALID && mcu_c10_from_raw(-1, 3000u, cal1, cal2) == TEMP_INVALID, "die: invalid VDDA / conversion");
        CHECK(mcu_c10_from_raw(1000, 3000u, 0u, cal2) == TEMP_INVALID && mcu_c10_from_raw(1000, 3000u, cal2, cal1) == TEMP_INVALID && mcu_c10_from_raw(1000, 3000u, 1038u, 5000u) == TEMP_INVALID, "die: invalid calibration words");
        CHECK(mcu_c10_from_raw(0, 3000u, cal1, cal2) < 0, "die: ts_raw 0 is far below 30 C");
    }

    /* 5. BQ76920 TS1 (V_TSX = adc14 x 382 uV) */
    {
        CHECK(BQ_TS_TEMP_SEL(0x10) == 0u && BQ_TS_TEMP_SEL(0x18) == 1u, "TEMP_SEL decode");
        int32_t c = bq_die_c10(3141);   /* 1.1999 V = 25 C */
        CHECK(abs(c - 250) <= 1, "die mode 1.200 V = %d", c);
        CHECK(abs(bq_die_c10(2867) - 500) <= 5, "die mode 1.095 V = %d", bq_die_c10(2867));      /* 25 - (1.095-1.2)/0.0042 = 50 C */
        CHECK(abs(bq_die_c10(3416) - 0) <= 5, "die mode 1.305 V = %d", bq_die_c10(3416));         /* 0 C */
        CHECK(bq_die_c10(-1) == TEMP_INVALID, "die mode failed read");
        uint32_t ohm; int32_t c10;
        int cl = bq_ntc_eval(4319, &ohm, &c10);   /* 1.650 V = 10 k at REGOUT / 2 */
        CHECK(cl == 0 && ohm >= 9950u && ohm <= 10050u && abs(c10 - 250) <= 3, "thermistor mid scale: class %d %u ohm %d", cl, ohm, c10);
        cl = bq_ntc_eval(8600, &ohm, &c10); CHECK(cl == 1 && ohm == NTC_OHM_OPEN && c10 == TEMP_INVALID, "thermistor open (3.285 V)");
        cl = bq_ntc_eval(16383, &ohm, &c10); CHECK(cl == 1, "thermistor open at full scale");
        cl = bq_ntc_eval(2, &ohm, &c10); CHECK(cl == 2 && c10 == TEMP_INVALID && ohm == 0u, "thermistor short");
        cl = bq_ntc_eval(0, &ohm, &c10); CHECK(cl == 2, "thermistor short at 0");
        cl = bq_ntc_eval(-1, &ohm, &c10); CHECK(cl == 2 && c10 == TEMP_INVALID, "thermistor failed read");
        double worst = 0.0;
        for (int adc = 3000 / 4; adc <= 8500; adc += 7) {
            cl = bq_ntc_eval(adc, &ohm, &c10);
            if (cl != 0) continue;
            double v = adc * 382e-6, r = 10000.0 * v / (3.3 - v), ex = 1.0 / (1.0 / 298.15 + log(r / 10000.0) / 3950.0) - 273.15;
            double e = fabs(c10 / 10.0 - ex); if (e > worst) worst = e;
            CHECK(fabs((double)ohm - r) <= r * 0.002 + 2.0, "adc %d: %u ohm vs %.0f", adc, ohm, r);
        }
        printf("  BQ76920 thermistor mode: worst error %.3f C\n", worst);
        CHECK(worst <= 0.3, "BQ thermistor error %.3f C", worst);
    }
    printf("%s test_temp: %d checks, %d failures\n", fails ? "FAIL" : "ok  ", checks, fails);
    return fails ? 1 : 0;
}
