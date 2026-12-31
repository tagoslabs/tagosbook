/* Pure conversion functions, BQ76920 datasheet SLUSBK2I (see README). Host-testable. */
#ifndef CALC_H
#define CALC_H
#include <stdint.h>

/* GAIN [uV/LSB] = 365 + ADCGAIN<4:0>; ADCGAIN<4:3> = reg 0x50 bits 3:2, ADCGAIN<2:0> = reg 0x59 bits 7:5 */
static inline int32_t bq_gain_uv(uint8_t adcgain1, uint8_t adcgain2)
{
    return 365 + (int32_t)((((adcgain1 >> 2) & 3u) << 3) | ((adcgain2 >> 5) & 7u));
}

/* ADCOFFSET (reg 0x51): signed 8-bit, mV */
static inline int32_t bq_offset_mv(uint8_t adcoffset)
{
    return (int32_t)(int8_t)adcoffset;
}

/* V(cell) = GAIN * ADC + OFFSET; ADC = 14 bit (HI<13:8>, LO<7:0>); result in mV, rounded */
static inline int32_t bq_cell_mv(uint8_t hi, uint8_t lo, int32_t gain_uv, int32_t off_mv)
{
    int32_t adc = (int32_t)(((uint32_t)(hi & 0x3Fu) << 8) | lo);
    return (adc * gain_uv + 500) / 1000 + off_mv;
}

/* V(BAT) = 4 * GAIN * ADC(BAT) + n_cells * OFFSET; ADC = 16 bit; result in mV, rounded */
static inline int32_t bq_bat_mv(uint8_t hi, uint8_t lo, int32_t gain_uv, int32_t off_mv, int32_t n_cells)
{
    int32_t adc = (int32_t)(((uint32_t)hi << 8) | lo);
    return (4 * gain_uv * adc + 500) / 1000 + n_cells * off_mv;
}

/* ---- v23: temperatures (all in 0.1 C; TEMP_INVALID = not measurable). Pure integer maths, no libm. ---- */
#define TEMP_INVALID (-32768)

static inline int32_t div_round_i32(int32_t num, int32_t den)   /* round to nearest, ties away from 0; den > 0 */
{
    return (num >= 0) ? (num + den / 2) / den : -((-num + den / 2) / den);
}

/* NTC divider: 10 k pull-up to NTC_BIAS, NTC (MF52A103F3950: 10 k at 25 C, B = 3950 K) to GND, ADC ratiometric: raw / 4095 = R / (R + 10 k). */
#define NTC_OPEN_RAW 4070    /* >= : no sensor (R >= 1.6 M, far below -40 C where the part reads 3996) */
#define NTC_SHORT_RAW 8      /* <= : short (R <= 20 ohm; +150 C reads 80) */
#define NTC_OHM_OPEN 0xFFFFFFFFu
static inline uint32_t ntc_ohm_from_raw(int32_t raw)
{
    if (raw < 0) return 0u;
    if (raw >= 4095) return NTC_OHM_OPEN;
    return (uint32_t)(((uint32_t)raw * 10000u + (uint32_t)(4095 - raw) / 2u) / (uint32_t)(4095 - raw));
}
/* raw x 16 of the divider at -40.0 C ... +150.0 C every 2.5 C (test/gen_ntc_lut.py; exact Beta formula, interpolation error <= 0.09 C over every ADC code) */
#define NTC_LUT_N 77
#define NTC_LUT_T0_C10 (-400)
#define NTC_LUT_STEP_C10 25
static const uint16_t ntc_lut16[NTC_LUT_N] = {
    63929, 63625, 63273, 62867, 62403, 61874, 61274, 60599,
    59842, 58999, 58066, 57040, 55919, 54703, 53393, 51990,
    50500, 48928, 47282, 45571, 43806, 41999, 40161, 38306,
    36446, 34593, 32760, 30957, 29195, 27481, 25824, 24229,
    22701, 21242, 19856, 18542, 17302, 16134, 15036, 14008,
    13046, 12148, 11310, 10530,  9805,  9131,  8505,  7924,
     7385,  6885,  6422,  5993,  5595,  5226,  4883,  4566,
     4272,  3999,  3746,  3511,  3293,  3090,  2901,  2726,
     2563,  2411,  2270,  2138,  2015,  1900,  1793,  1693,
     1600,  1513,  1431,  1354,  1283,
};

/* raw16 = 16 x ADC code (12 bit) -> 0.1 C, linear interpolation between the 2.5 C points; TEMP_INVALID outside -40..+150 C */
static inline int32_t ntc_c10_from_raw16(uint32_t raw16)
{
    if (raw16 > ntc_lut16[0] || raw16 < ntc_lut16[NTC_LUT_N - 1]) return TEMP_INVALID;
    uint32_t lo = 0, hi = NTC_LUT_N - 1;                  /* ntc_lut16[lo] >= raw16 >= ntc_lut16[hi], decreasing table */
    while (hi - lo > 1u) { uint32_t m = (lo + hi) / 2u; if (ntc_lut16[m] >= raw16) lo = m; else hi = m; }
    uint32_t a = ntc_lut16[lo], b = ntc_lut16[lo + 1u];
    uint32_t f = ((a - raw16) * (uint32_t)NTC_LUT_STEP_C10 + (a - b) / 2u) / (a - b);
    return NTC_LUT_T0_C10 + (int32_t)(lo * (uint32_t)NTC_LUT_STEP_C10 + f);
}
/* NTC class of a 12-bit reading: 0 valid, 1 open, 2 short, 3 inside neither (reading outside the LUT); *c10 = TEMP_INVALID unless 0 */
static inline int ntc_eval(int32_t raw, int32_t *c10)
{
    *c10 = TEMP_INVALID;
    if (raw >= NTC_OPEN_RAW) return 1;
    if (raw <= NTC_SHORT_RAW) return 2;
    *c10 = ntc_c10_from_raw16((uint32_t)raw * 16u);
    return (*c10 == TEMP_INVALID) ? 3 : 0;
}

/* STM32G0B1 (DS13560): VDDA = 3.0 V x VREFINT_CAL / VREFINT_DATA (VREFINT_CAL taken at 3.0 V); die temperature from TS_CAL1 (30 C) / TS_CAL2 (130 C), both at 3.0 V:
 * T = 30 C + 100 C x (TS_DATA x VDDA / 3.0 V - TS_CAL1) / (TS_CAL2 - TS_CAL1). Returns 0 and TEMP_INVALID when an input is not plausible. */
static inline uint32_t mcu_vdda_mv(int32_t vrefint_raw, uint32_t vrefint_cal)
{
    if (vrefint_raw <= 0 || vrefint_cal < 500u || vrefint_cal > 4095u) return 0u;
    uint32_t v = (3000u * vrefint_cal + (uint32_t)vrefint_raw / 2u) / (uint32_t)vrefint_raw;
    return (v < 1800u || v > 3600u) ? 0u : v;
}
static inline int32_t mcu_c10_from_raw(int32_t ts_raw, uint32_t vdda_mv, uint32_t cal1, uint32_t cal2)
{
    if (ts_raw < 0 || vdda_mv == 0u || cal1 == 0u || cal1 >= 4095u || cal2 <= cal1 || cal2 > 4095u) return TEMP_INVALID;
    int64_t num = (int64_t)ts_raw * (int64_t)vdda_mv - (int64_t)cal1 * 3000;           /* ADC codes x mV: x 3.0 V */
    int64_t den = (int64_t)(cal2 - cal1) * 3000;
    int64_t t = num * 1000;                                                              /* 0.1 C per 1/1000 of the 100 C span */
    t = (t >= 0) ? (t + den / 2) / den : -((-t + den / 2) / den);
    return 300 + (int32_t)t;
}

/* BQ76920 TS1 (SLUSBK2I 7.3.3.2 / 8.3.x): ADC 14 bit, 382 uV per LSB (V_TSX = adc x 382 uV; the BQ76920 TSx pins are clamped by REGOUT 3.3 V in thermistor mode). */
#define BQ_TS_UV 382
#define BQ_TS_TEMP_SEL(sys_ctrl1) (((sys_ctrl1) >> 3) & 1u)
/* TEMP_SEL = 0: internal die temperature, TEMPDIE = 25 C - (V_TSX - 1.200 V) / 4.2 mV per C */
static inline int32_t bq_die_c10(int32_t adc14)
{
    if (adc14 < 0) return TEMP_INVALID;
    int32_t v_uv = adc14 * BQ_TS_UV;
    return 250 - div_round_i32(v_uv - 1200000, 420);
}
/* TEMP_SEL = 1: external 10 k Beta 3950 thermistor, 10 k to REGOUT (3.3 V): R_TS = 10 k x V_TSX / (3.3 V - V_TSX). Class and c10 as ntc_eval(); *ohm = 0 short / failed, NTC_OHM_OPEN open. */
static inline int bq_ntc_eval(int32_t adc14, uint32_t *ohm, int32_t *c10)
{
    *c10 = TEMP_INVALID; *ohm = 0u;
    if (adc14 < 0) return 2;
    uint32_t v10 = ((uint32_t)adc14 * BQ_TS_UV) / 10u;                                   /* units of 10 uV, 3.3 V = 330000 */
    if (v10 >= 325000u) { *ohm = NTC_OHM_OPEN; return 1; }                               /* >= 3.25 V: R >= 650 k, open */
    if (v10 < 1000u) return 2;                                                           /* < 10 mV: short */
    *ohm = (10000u * v10 + (330000u - v10) / 2u) / (330000u - v10);
    *c10 = ntc_c10_from_raw16((v10 * 4095u) / 20625u);                                   /* V / 3.3 V x 16 x 4095 */
    return (*c10 == TEMP_INVALID) ? 3 : 0;
}
#endif
