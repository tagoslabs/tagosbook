/* BQ25756 (U1, 7-bit I2C 0x6B) charger configuration with readback and CE (charge enable) gating. Pure logic: no register access, the bus is a pair of callbacks,
 * so test/test_chg.c runs exactly this code against a model of U1 (datasheet TI SLUSEN5A). Used by main.c (v26, v27: charge-enable sequence through the BQ76920 CHG FET). */
#ifndef CHG_H
#define CHG_H
#include <stdint.h>

#define U1_ADDR 0x6Bu

/* registers (16-bit registers are little-endian pairs, low byte at the even address) */
#define U1_VFB      0x00u   /* REG0x00/01 VFB_REG, bits 4:0, 1504 mV + 2 mV x code */
#define U1_ICHG     0x02u   /* REG0x02/03 ICHG_REG, bits 10:2, 50 mA LSB */
#define U1_IAC_DPM  0x06u   /* REG0x06/07 IAC_DPM, bits 12:2, 50 mA LSB, POR 20 A */
#define U1_VAC_DPM  0x08u   /* REG0x08/09 Input_Voltage_DPM_Limit, bits 13:2, 20 mV LSB */
#define U1_PRECHG   0x14u   /* REG0x14 bit 3 EN_TERM */
#define U1_TIMER    0x15u   /* REG0x15 bits 5:4 WATCHDOG */
#define U1_MPPT     0x1Au   /* REG0x1A MPPT_Control: bit7 FORCE_SWEEP, bits6:5 P_AND_O_TMR, bits2:1 FULL_SWEEP_TMR, bit0 EN_MPPT */
#define U1_MPP      0x1Fu   /* REG0x1F/20 VAC_Max_Power_Point_Detected, read-only */
#define U1_ST1      0x21u   /* REG0x21 charge status; 0x22 PG_STAT bit 7, TS_STAT bits 6:4; 0x23 / 0x24 fault status */
#define U1_ADCCTL   0x2Bu   /* REG0x2B ADC control */
#define U1_IAC      0x2Du   /* IAC ADC, 16 bit 2's complement, 0.8 mA */
#define U1_IBAT     0x2Fu   /* IBAT ADC, 16 bit 2's complement, 2 mA */
#define U1_VAC      0x31u   /* VAC ADC, 2 mV */
#define U1_VBAT     0x33u   /* VBAT ADC, 2 mV */
#define U1_TS       0x37u   /* TS ADC, 0.09765625 % of REGN per LSB */

/* the values v26 writes (README, bring-up log 2026-12-18) */
#define U1_V_TIMER  0x0Du     /* WATCHDOG = 00 (disabled), written FIRST: a 40 s expiry resets ICHG to 20 A and the ADC control to 0x20 */
#define U1_V_VFB    0x001Au   /* 1556 mV -> about 16.78 V with R112 196k / R113 20k */
#define U1_V_ICHG   0x0460u   /* 14.0 A: (14000 / 50) << 2 — board RICHG, not the old 5 A FW cap */
#define U1_V_PRECHG 0x07u     /* EN_TERM = 0, other bits default */
#define U1_V_MPPT   0x20u     /* MPPT off: reset value, EN_MPPT = 0 */
#define U1_V_MPPT_ON 0x21u    /* EN_MPPT = 1, P_AND_O_TMR = 01b (0.5 s), FULL_SWEEP_TMR = 00b (3 min) */
#define U1_V_ADCCTL 0xA0u     /* ADC on, continuous */
#define CHG_ICHG_MIN_MA 400u
#define CHG_ICHG_MAX_MA 14000u
#define CHG_ICHG_DEF_MA 14000u
#define U1_V_VAC_DPM 0x0348u  /* 4200 mV POR: (4200 / 20) << 2 */
#define CHG_VAC_DPM_MIN_MV 4200u
#define CHG_VAC_DPM_MAX_MV 30000u
#define CHG_VAC_DPM_DEF_MV 4200u
#define U1_V_IAC_DPM 0x0640u  /* 20 A POR: (20000 / 50) << 2 */
#define CHG_IAC_DPM_MIN_MA 500u
#define CHG_IAC_DPM_MAX_MA 20000u
#define CHG_IAC_DPM_DEF_MA 20000u

/* CE block reasons (g.v26.ce_block_mask, README) */
#define CHG_B_CFG    (1u << 0)   /* U1 configuration not verified this cycle (NACK, mismatch, or not checked for CHG_CFG_MAX_AGE_MS) */
#define CHG_B_STATUS (1u << 1)   /* REG0x21..0x24 not read within CHG_STATUS_MAX_AGE_MS */
#define CHG_B_PG     (1u << 2)   /* REG0x22 PG_STAT = 0 */
#define CHG_B_TS     (1u << 3)   /* REG0x22 TS_STAT cold (011) / hot (100+) — not JEITA warm/cool */
#define CHG_B_R23    (1u << 4)   /* REG0x23 fault bits (FSW_SYNC_STAT 5:4, REVERSE_STAT 2) */
#define CHG_B_R24    (1u << 5)   /* REG0x24 fault bits 7:1 */
#define CHG_B_BMS    (1u << 6)   /* BQ76920 not answering, SYS_STAT fault bits, ALERT, cold trip (v27: CHG_ON is no longer a block: the charge sequence sets it) */
#define CHG_B_PACK   (1u << 7)   /* v27: no cell readings, a cell < CHG_CELL_MIN_MV, or the stack (bat_mv_n5, independent of the BMS FETs) outside CHG_STACK_MIN_MV..CHG_STACK_MAX_MV */
#define CHG_B_CELL   (1u << 8)   /* no cell readings, or a cell >= CHG_CELL_MAX_MV */
#define CHG_B_NTC    (1u << 9)   /* NTC1..3 invalid or at / above the derate threshold (with the derate hysteresis) */
#define CHG_B_THERM  (1u << 10)  /* BQ76920 / STM32 die over its cut threshold, or the existing thermal logic holds the system */
#define CHG_B_FAULT  (1u << 11)  /* g.fault latched (or stage FAULT, or an off_fail) */

#define CHG_STACK_MIN_MV 10000   /* v27: bat_mv_n5 (BQ76920 BAT pin), valid with the FETs off */
#define CHG_STACK_MAX_MV 16800
#define CHG_CELL_MIN_MV 2500
#define CHG_CELL_MAX_MV 4150
#define CHG_CFG_MAX_AGE_MS 2500u      /* the 1 s check did not complete for this long: configuration is no longer "verified" */
#define CHG_STATUS_MAX_AGE_MS 500u    /* status is polled every 100 ms */
#define CHG_R23_FAULT_MASK 0x34u
#define CHG_R24_FAULT_MASK 0xFAu   /* v33: bit 2 CHG_TMR_STAT is handled by a CE restart, not a permanent CE block */
#define CHG_STAT_FAULT_MASK 0x37u  /* v33: SYS_STAT UV (bit 3) is a discharged pack, not a latched BMS fault */

typedef struct {
    int (*rd)(void *ctx, uint8_t reg, uint8_t *dst, uint32_t n);
    int (*wr)(void *ctx, uint8_t reg, const uint8_t *src, uint32_t n);
    void *ctx;
} chg_bus_t;

/* configuration sequence state: one bus transaction per chg_cfg_step() call */
#define CHG_STEP_BUSY 0
#define CHG_STEP_OK   1
#define CHG_STEP_FAIL 2

/* cfg_err: bits 7:0 = step (1-based, see chg_cfg_step), bits 15:8 = reason */
#define CHG_E_NACK     1u
#define CHG_E_MISMATCH 2u   /* v26..v30: REG0x1A != 0x20 before any write. v31 rewrites REG0x1A instead, so this reason is no longer raised */
#define CHG_E_VERIFY   3u   /* readback differs after the write sequence */

typedef struct {
    uint32_t ph;           /* next step */
    uint32_t wrote;        /* the write sequence ran in this cycle */
    uint32_t mism;         /* readback mismatch seen in the current verify pass */
    uint32_t cfg_err;      /* last failure, 0 = none */
    uint32_t nack_cnt;     /* U1 NACKs / bus failures since boot */
    uint32_t writes;       /* write sequences run since boot */
    uint8_t  rb15, rb14, rb1a, rb2b;   /* last readbacks */
    uint16_t rb00, rb02, rb08, rb06;
    uint8_t  st[4];        /* REG0x21..0x24 */
    int32_t  iac, ibat, vac, vbat, ts;  /* raw ADC: IAC / IBAT sign-extended, others unsigned */
    uint16_t ichg_want;    /* v31: REG0x02/03 value the next cycle must reach (0 = default U1_V_ICHG) */
    uint8_t  mppt_want;    /* v31: 1 = REG0x1A (bits 6:0) must be 0x21, 0 = 0x20 */
    uint16_t mpp;          /* v31: last REG0x1F/20 */
    uint16_t vac_dpm_want; /* v32: REG0x08/09 value the next cycle must reach (0 = default 0x0348) */
    uint16_t iac_dpm_want; /* v59: REG0x06/07 (0 = POR 20 A, not written on a clean start) */
} chg_t;

/* 0 -> 14000 mA; otherwise clamp to 400..14000 and floor to the 50 mA step */
static inline uint32_t chg_ichg_clamp_ma(uint32_t ma)
{
    if (ma == 0u) return CHG_ICHG_DEF_MA;
    if (ma < CHG_ICHG_MIN_MA) ma = CHG_ICHG_MIN_MA;
    if (ma > CHG_ICHG_MAX_MA) ma = CHG_ICHG_MAX_MA;
    return (ma / 50u) * 50u;
}
static inline uint16_t chg_ichg_code(uint32_t ma)
{
    return (uint16_t)((chg_ichg_clamp_ma(ma) / 50u) << 2);
}
static inline int chg_ichg_code_ok(uint16_t v)
{
    uint32_t ma;
    if (v & 3u) return 0;
    ma = ((uint32_t)v >> 2) * 50u;
    return ma >= CHG_ICHG_MIN_MA && ma <= CHG_ICHG_MAX_MA && chg_ichg_code(ma) == v;
}

/* 0 -> 4200 mV; otherwise clamp to 4200..30000 and floor to the 20 mV step */
static inline uint32_t chg_vac_dpm_clamp_mv(uint32_t mv)
{
    if (mv == 0u) return CHG_VAC_DPM_DEF_MV;
    if (mv < CHG_VAC_DPM_MIN_MV) mv = CHG_VAC_DPM_MIN_MV;
    if (mv > CHG_VAC_DPM_MAX_MV) mv = CHG_VAC_DPM_MAX_MV;
    return (mv / 20u) * 20u;
}
static inline uint16_t chg_vac_dpm_code(uint32_t mv)
{
    return (uint16_t)((chg_vac_dpm_clamp_mv(mv) / 20u) << 2);
}
static inline int chg_vac_dpm_code_ok(uint16_t v)
{
    uint32_t mv;
    if (v & 3u) return 0;
    mv = ((uint32_t)v >> 2) * 20u;
    return mv >= CHG_VAC_DPM_MIN_MV && mv <= CHG_VAC_DPM_MAX_MV && chg_vac_dpm_code(mv) == v;
}

/* 0 -> 20 A POR; otherwise clamp 500..20000 and floor to 50 mA. bits 12:2. */
static inline uint32_t chg_iac_dpm_clamp_ma(uint32_t ma)
{
    if (ma == 0u) return CHG_IAC_DPM_DEF_MA;
    if (ma < CHG_IAC_DPM_MIN_MA) ma = CHG_IAC_DPM_MIN_MA;
    if (ma > CHG_IAC_DPM_MAX_MA) ma = CHG_IAC_DPM_MAX_MA;
    return (ma / 50u) * 50u;
}
static inline uint16_t chg_iac_dpm_code(uint32_t ma)
{
    return (uint16_t)((chg_iac_dpm_clamp_ma(ma) / 50u) << 2);
}
static inline int chg_iac_dpm_code_ok(uint16_t v)
{
    uint32_t ma;
    if (v & 3u) return 0;
    if (v > U1_V_IAC_DPM) return 0;
    ma = ((uint32_t)v >> 2) * 50u;
    return ma >= CHG_IAC_DPM_MIN_MA && ma <= CHG_IAC_DPM_MAX_MA && chg_iac_dpm_code(ma) == v;
}

#define CHG_IDLE 0xFFFFu       /* ph value while no configuration cycle runs */
static inline void chg_cfg_begin(chg_t *c) { c->ph = 0u; c->wrote = 0u; c->mism = 0u; }

static inline int chg_wr(const chg_bus_t *b, chg_t *c, uint8_t reg, const uint8_t *d, uint32_t n, uint32_t step)
{
    /* whitelist: REG0x15 / 00 / 02 / 06 / 08 / 14 / 2B and, since v31, REG0x1A = 0x20 or 0x21. REG0x17 / 0x18 / 0x19 and everything else are never written. */
    int ok = 0;
    if (reg == U1_TIMER && n == 1u && d[0] == U1_V_TIMER) ok = 1;
    else if (reg == U1_VFB && n == 2u && d[0] == (U1_V_VFB & 0xFFu) && d[1] == (U1_V_VFB >> 8)) ok = 1;
    else if (reg == U1_ICHG && n == 2u && chg_ichg_code_ok((uint16_t)(d[0] | (d[1] << 8)))) ok = 1;
    else if (reg == U1_IAC_DPM && n == 2u && chg_iac_dpm_code_ok((uint16_t)(d[0] | (d[1] << 8)))) ok = 1;
    else if (reg == U1_VAC_DPM && n == 2u && chg_vac_dpm_code_ok((uint16_t)(d[0] | (d[1] << 8)))) ok = 1;
    else if (reg == U1_PRECHG && n == 1u && d[0] == U1_V_PRECHG) ok = 1;
    else if (reg == U1_ADCCTL && n == 1u && d[0] == U1_V_ADCCTL) ok = 1;
    else if (reg == U1_MPPT && n == 1u && (d[0] == U1_V_MPPT || d[0] == U1_V_MPPT_ON)) ok = 1;
    if (!ok || !b->wr(b->ctx, reg, d, n)) { c->nack_cnt++; c->cfg_err = (CHG_E_NACK << 8) | step; return 0; }
    return 1;
}

/* Write REG0x06/07 only. Do not start a full config cycle (that clears cfg_ok and drops CE). */
static inline int chg_iac_dpm_live(chg_t *c, const chg_bus_t *b, uint16_t want)
{
    uint8_t d[2];
    if (!want || !chg_iac_dpm_code_ok(want)) return 0;
    if (want == c->iac_dpm_want && want == c->rb06) return 1;
    d[0] = (uint8_t)(want & 0xFFu);
    d[1] = (uint8_t)(want >> 8);
    if (!chg_wr(b, c, U1_IAC_DPM, d, 2u, 18u)) return 0;
    c->iac_dpm_want = want;
    c->rb06 = want;
    return 1;
}

/* Steps (1-based in cfg_err):
 *  1..8   verify: REG15, REG00/01, REG02/03, REG14, REG1A, REG2B, REG08/09, REG06/07
 *  after step 8: all match -> telemetry 20..24; mismatch after writes -> FAIL; else the write sequence
 *  10 write REG15 = 0x0D (WATCHDOG off, FIRST)   11 read it back   12 write REG00/01   13 write REG02/03   14 write REG14
 *  15 write REG08/09 if it differs (POR 0x0348 is not written on a clean start)
 *  18 write REG06/07 if it differs (POR 0x0640 is not written on a clean start)
 *  16 MPPT off: write REG1A = 0x20 if needed; MPPT on: write REG2B = 0xA0 if needed and EN_MPPT is still 0
 *  17 MPPT off: write REG2B = 0xA0; MPPT on: write REG1A = 0x21 if bits 6:0 are not already 0x21
 *  then verify again (steps 1..8). While EN_MPPT = 1, REG0x2B is not checked and not written (the device owns the ADC). VAC_DPM / IAC_DPM are still checked.
 *  20 read IAC + IBAT   21 read VAC + VBAT   22 read TS   23 read REG21..24   24 read REG1F/20 -> OK */
static inline int chg_cfg_step(chg_t *c, const chg_bus_t *b)
{
    uint8_t d[4];
    uint32_t ph = c->ph;
    uint16_t ichg = c->ichg_want ? c->ichg_want : U1_V_ICHG;
    uint16_t vacd = c->vac_dpm_want ? c->vac_dpm_want : U1_V_VAC_DPM;
    uint16_t iacd = c->iac_dpm_want ? c->iac_dpm_want : U1_V_IAC_DPM;
    switch (ph) {
    case 0: case 1: case 2: case 3: case 4: case 5: case 6: case 7: {
        static const uint8_t reg[8] = {U1_TIMER, U1_VFB, U1_ICHG, U1_PRECHG, U1_MPPT, U1_ADCCTL, U1_VAC_DPM, U1_IAC_DPM};
        static const uint8_t len[8] = {1u, 2u, 2u, 1u, 1u, 1u, 2u, 2u};
        if (!b->rd(b->ctx, reg[ph], d, len[ph])) { c->nack_cnt++; c->cfg_err = (CHG_E_NACK << 8) | (ph + 1u); return CHG_STEP_FAIL; }
        if (ph == 0u) { c->mism = 0u; c->rb15 = d[0]; if (d[0] != U1_V_TIMER) c->mism = 1u; }
        else if (ph == 1u) { c->rb00 = (uint16_t)(d[0] | (d[1] << 8)); if (c->rb00 != U1_V_VFB) c->mism = 1u; }
        else if (ph == 2u) { c->rb02 = (uint16_t)(d[0] | (d[1] << 8)); if (c->rb02 != ichg) c->mism = 1u; }
        else if (ph == 3u) { c->rb14 = d[0]; if (d[0] != U1_V_PRECHG) c->mism = 1u; }
        else if (ph == 4u) {
            c->rb1a = d[0];
            if (c->mppt_want) { if ((d[0] & 0x7Fu) != U1_V_MPPT_ON) c->mism = 1u; }
            else if (d[0] != U1_V_MPPT) c->mism = 1u;
        } else if (ph == 5u) {
            c->rb2b = d[0];
            if (!c->mppt_want && d[0] != U1_V_ADCCTL) { if (!c->mism) c->mism = 1u; }   /* EN_MPPT = 1: the device owns the ADC, REG0x2B is not checked */
        } else if (ph == 6u) {
            c->rb08 = (uint16_t)(d[0] | (d[1] << 8));
            if (c->rb08 != vacd) { if (!c->mism) c->mism = 1u; }
        } else {
            c->rb06 = (uint16_t)(d[0] | (d[1] << 8));
            if (c->rb06 != iacd) { if (!c->mism) c->mism = 1u; }
        }
        if (ph < 7u) { c->ph = ph + 1u; return CHG_STEP_BUSY; }
        if (!c->mism) { c->ph = 20u; return CHG_STEP_BUSY; }
        if (c->wrote) { c->cfg_err = (CHG_E_VERIFY << 8) | 8u; return CHG_STEP_FAIL; }
        c->ph = 10u; return CHG_STEP_BUSY;
    }
    case 10: { d[0] = U1_V_TIMER; if (!chg_wr(b, c, U1_TIMER, d, 1u, 10u)) return CHG_STEP_FAIL; c->wrote = 1u; c->writes++; c->ph = 11u; return CHG_STEP_BUSY; }
    case 11:
        if (!b->rd(b->ctx, U1_TIMER, d, 1u)) { c->nack_cnt++; c->cfg_err = (CHG_E_NACK << 8) | 11u; return CHG_STEP_FAIL; }
        c->rb15 = d[0];
        if (d[0] != U1_V_TIMER) { c->cfg_err = (CHG_E_VERIFY << 8) | 11u; return CHG_STEP_FAIL; }
        c->ph = 12u; return CHG_STEP_BUSY;
    case 12: { d[0] = (uint8_t)(U1_V_VFB & 0xFFu); d[1] = (uint8_t)(U1_V_VFB >> 8); if (!chg_wr(b, c, U1_VFB, d, 2u, 12u)) return CHG_STEP_FAIL; c->ph = 13u; return CHG_STEP_BUSY; }
    case 13: { d[0] = (uint8_t)(ichg & 0xFFu); d[1] = (uint8_t)(ichg >> 8); if (!chg_wr(b, c, U1_ICHG, d, 2u, 13u)) return CHG_STEP_FAIL; c->ph = 14u; return CHG_STEP_BUSY; }
    case 14: { d[0] = U1_V_PRECHG; if (!chg_wr(b, c, U1_PRECHG, d, 1u, 14u)) return CHG_STEP_FAIL; c->ph = 15u; return CHG_STEP_BUSY; }
    case 15:
        if (c->rb08 != vacd) { d[0] = (uint8_t)(vacd & 0xFFu); d[1] = (uint8_t)(vacd >> 8); if (!chg_wr(b, c, U1_VAC_DPM, d, 2u, 15u)) return CHG_STEP_FAIL; }
        c->ph = 18u; return CHG_STEP_BUSY;
    case 18:
        if (c->rb06 != iacd) { d[0] = (uint8_t)(iacd & 0xFFu); d[1] = (uint8_t)(iacd >> 8); if (!chg_wr(b, c, U1_IAC_DPM, d, 2u, 18u)) return CHG_STEP_FAIL; }
        c->ph = 16u; return CHG_STEP_BUSY;
    case 16:
        if (c->mppt_want) {
            if (!(c->rb1a & 1u) && c->rb2b != U1_V_ADCCTL) { d[0] = U1_V_ADCCTL; if (!chg_wr(b, c, U1_ADCCTL, d, 1u, 16u)) return CHG_STEP_FAIL; }
        } else if (c->rb1a != U1_V_MPPT) { d[0] = U1_V_MPPT; if (!chg_wr(b, c, U1_MPPT, d, 1u, 16u)) return CHG_STEP_FAIL; }
        c->ph = 17u; return CHG_STEP_BUSY;
    case 17:
        if (c->mppt_want) {
            if ((c->rb1a & 0x7Fu) != U1_V_MPPT_ON) { d[0] = U1_V_MPPT_ON; if (!chg_wr(b, c, U1_MPPT, d, 1u, 17u)) return CHG_STEP_FAIL; }
        } else { d[0] = U1_V_ADCCTL; if (!chg_wr(b, c, U1_ADCCTL, d, 1u, 17u)) return CHG_STEP_FAIL; }
        c->ph = 0u; return CHG_STEP_BUSY;
    case 20:
        if (!b->rd(b->ctx, U1_IAC, d, 4u)) { c->nack_cnt++; c->cfg_err = (CHG_E_NACK << 8) | 20u; return CHG_STEP_FAIL; }
        c->iac = (int16_t)(d[0] | (d[1] << 8)); c->ibat = (int16_t)(d[2] | (d[3] << 8));
        c->ph = 21u; return CHG_STEP_BUSY;
    case 21:
        if (!b->rd(b->ctx, U1_VAC, d, 4u)) { c->nack_cnt++; c->cfg_err = (CHG_E_NACK << 8) | 21u; return CHG_STEP_FAIL; }
        c->vac = (int32_t)(uint16_t)(d[0] | (d[1] << 8)); c->vbat = (int32_t)(uint16_t)(d[2] | (d[3] << 8));
        c->ph = 22u; return CHG_STEP_BUSY;
    case 22:
        if (!b->rd(b->ctx, U1_TS, d, 2u)) { c->nack_cnt++; c->cfg_err = (CHG_E_NACK << 8) | 22u; return CHG_STEP_FAIL; }
        c->ts = (int32_t)(uint16_t)(d[0] | (d[1] << 8));
        c->ph = 23u; return CHG_STEP_BUSY;
    case 23:
        if (!b->rd(b->ctx, U1_ST1, d, 4u)) { c->nack_cnt++; c->cfg_err = (CHG_E_NACK << 8) | 23u; return CHG_STEP_FAIL; }
        for (uint32_t i = 0; i < 4u; i++) c->st[i] = d[i];
        c->ph = 24u; return CHG_STEP_BUSY;
    case 24:
        if (!b->rd(b->ctx, U1_MPP, d, 2u)) { c->nack_cnt++; c->cfg_err = (CHG_E_NACK << 8) | 24u; return CHG_STEP_FAIL; }
        c->mpp = (uint16_t)(d[0] | (d[1] << 8));
        c->cfg_err = 0u; return CHG_STEP_OK;
    default:
        c->cfg_err = (CHG_E_NACK << 8) | 0xFFu; return CHG_STEP_FAIL;
    }
}

/* status poll (every 100 ms): REG0x21..0x24 in one read. 1 = fresh, 0 = U1 did not answer */
static inline int chg_status_read(chg_t *c, const chg_bus_t *b)
{
    uint8_t d[4];
    if (!b->rd(b->ctx, U1_ST1, d, 4u)) { c->nack_cnt++; return 0; }
    for (uint32_t i = 0; i < 4u; i++) c->st[i] = d[i];
    if (!b->rd(b->ctx, U1_MPP, d, 2u)) { c->nack_cnt++; return 0; }
    c->mpp = (uint16_t)(d[0] | (d[1] << 8));
    return 1;
}

/* everything the CE decision needs, collected by main.c from the existing firmware state */
typedef struct {
    uint32_t cfg_ok;        /* configuration verified, and not older than CHG_CFG_MAX_AGE_MS */
    uint32_t status_ok;     /* REG0x21..0x24 read less than CHG_STATUS_MAX_AGE_MS ago */
    uint8_t  reg22, reg23, reg24;
    uint32_t bms_present;   /* the last BQ76920 pass succeeded and is recent */
    uint32_t sys_stat;      /* BQ76920 SYS_STAT */
    uint32_t gpio_in;       /* g.gpio_in: bit0 PF1 cold trip (0 = trip), bit1 PD9 ALERT (0 = asserted) */
    uint32_t alert_cc;      /* v43: ALERT is CC_READY / PD9 debounce / cc_fault: not CHG_B_BMS */
    uint32_t cells_valid;   /* the BQ76920 cell readings are current */
    int32_t  min_cell_mv;
    int32_t  max_cell_mv;
    int32_t  stack_mv;      /* g.bat_mv_n5 */
    uint32_t ntc_block;     /* NTC1..3: invalid, or hot (derate threshold, with hysteresis) */
    uint32_t therm_block;   /* BQ76920 / STM32 over their cut threshold, or the system thermal cutoff active */
    uint32_t fault;         /* g.fault != 0, stage FAULT, or off_fail */
} chg_in_t;

/* REG0x22 bits 6:4: 000 normal, 001 warm, 010 cool, 011 cold, 100 hot.
 * Warm/cool: BQ JEITA already derates. Dropping CE zeros a lab PSU. */
static inline uint32_t chg_ts_ce_block(uint8_t reg22)
{
    return (((uint32_t)reg22 >> 4) & 7u) >= 3u ? 1u : 0u;
}

static inline uint32_t chg_block_mask(const chg_in_t *in)
{
    uint32_t m = 0u;
    if (!in->cfg_ok) m |= CHG_B_CFG;
    if (!in->status_ok) m |= CHG_B_STATUS;
    else {
        if (!(in->reg22 & 0x80u)) m |= CHG_B_PG;
        if (chg_ts_ce_block(in->reg22)) m |= CHG_B_TS;
        if (in->reg23 & CHG_R23_FAULT_MASK) m |= CHG_B_R23;
        if (in->reg24 & CHG_R24_FAULT_MASK) m |= CHG_B_R24;
    }
    {
        uint32_t st = in->sys_stat & CHG_STAT_FAULT_MASK;
        if (in->alert_cc) st &= ~0x10u;   /* CC_READY latches OVRD 0x10; same window as F_SYS_STAT skip */
        if (!in->bms_present || st || !(in->gpio_in & 0x1u) || (!(in->gpio_in & 0x2u) && !in->alert_cc)) m |= CHG_B_BMS;
    }
    if (!in->cells_valid || in->min_cell_mv < CHG_CELL_MIN_MV || in->stack_mv < CHG_STACK_MIN_MV || in->stack_mv > CHG_STACK_MAX_MV) m |= CHG_B_PACK;
    if (!in->cells_valid || in->max_cell_mv >= CHG_CELL_MAX_MV) m |= CHG_B_CELL;
    if (in->ntc_block) m |= CHG_B_NTC;
    if (in->therm_block) m |= CHG_B_THERM;
    if (in->fault) m |= CHG_B_FAULT;
    return m;
}

/* ---- v27: charge path through the BQ76920 CHG FET ----
 * Charge current reaches the cells only with SYS_CTRL2 CHG_ON = 1 (the CHG bank body diode conducts BAT -> BUS_MID only). The BQ76920 never sets CHG_ON / DSG_ON by itself
 * (OV clears CHG_ON; UV / OCD / SCD clear DSG_ON), the host must set it. Order, always: charging disabled first (PC0 LOW), then SYS_CTRL2; charging is enabled (PC0 HIGH) only after SYS_CTRL2 reads back 0x03.
 * v29: PC0 (CHG_CE_MCU) drives Q26 (2N7002, N-MOSFET, inverting): PC0 HIGH -> Q26 on -> U1.7 (/CE, active LOW, R122 pull-up to REGN) LOW = charging ENABLED; PC0 LOW -> Q26 off -> /CE HIGH = charging DISABLED.
 * Everything here is hardware independent: main.c passes the three operations, test/test_chg.c passes a model and records the order of the events. */
#define CHG_SC2_OFF 0x00u
#define CHG_SC2_DSG 0x02u
#define CHG_SC2_CHG 0x03u    /* DSG_ON | CHG_ON: written ONLY by chg_ctl_step() while seq_open = 1 (0x01 = CHG without DSG is never written) */
#define CHG_SC2_CC  0x40u    /* v43: CC_EN, only with DSG */

/* SYS_CTRL2 write whitelist (main.c bq_write(0x05, v)). FET bits stay 0x00/0x02/0x03; CC_EN may be set with DSG. Never CHG without DSG (0x01 / 0x41). */
static inline int chg_sc2_ok(uint32_t v, uint32_t seq_open)
{
    return v == CHG_SC2_OFF || v == CHG_SC2_DSG || v == (CHG_SC2_DSG | CHG_SC2_CC) ||
           (seq_open && (v == CHG_SC2_CHG || v == (CHG_SC2_CHG | CHG_SC2_CC)));
}

/* last stop / refusal reasons (g.v26.chg_reason, sticky until the next one) */
#define CHG_R_BLOCK   (1u << 0)   /* a CE block (chg_block_mask) appeared while charging */
#define CHG_R_AFE     (1u << 1)   /* SYS_CTRL2 no longer 0x03 at a poll: the AFE cleared CHG_ON (OV) or DSG_ON */
#define CHG_R_STAT    (1u << 2)   /* SYS_STAT fault bit while charging */
#define CHG_R_STAGE   (1u << 3)   /* stage left DSG / DSG not wanted / g.fault / pack_ok() false while charging */
#define CHG_R_OC      (1u << 4)   /* charge current > CHG_OC_MA for more than CHG_OC_MS: latched until cmd 0 */
#define CHG_R_WR      (1u << 5)   /* the 0x03 write was refused or NACKed: not charging */
#define CHG_R_RB      (1u << 6)   /* SYS_CTRL2 did not read back 0x03: not charging */
#define CHG_R_LEAVE   (1u << 7)   /* chg_ctl_leave(): all_off() / enter_fault() / cmd change */

/* g.v26.chg_state bits (live) */
#define CHG_S_ON      (1u << 0)   /* charging: CHG_ON = 1 and PC0 HIGH (charging enabled) */
#define CHG_S_WAIT    (1u << 1)   /* every CE condition holds but stage DSG / SYS_CTRL2 0x02 / pack_ok() is missing: PC0 stays LOW (charging disabled), nothing is started */
#define CHG_S_OC      (1u << 2)   /* over-current latch set */
#define CHG_S_HOLD    (1u << 3)   /* restart hold-off after a stop */

#define CHG_OC_MA 16000     /* plan.md 16.3: I_charge > 16 A for more than 1 s -> CHG_ON = 0 */
#define CHG_OC_MS 1000u
#define CHG_RESTART_MS 1000u   /* no new CHG_ON sequence earlier than this after a stop (no FET chatter around a cell limit) */

typedef struct {
    int (*sc2_wr)(void *ctx, uint8_t v);      /* BQ76920 SYS_CTRL2 write: 1 = ACKed */
    int (*sc2_rd)(void *ctx, uint8_t *v);     /* BQ76920 SYS_CTRL2 read: 1 = ok */
    void (*ce)(void *ctx, int allow);         /* PC0 (via Q26, inverting): 1 = HIGH = charging enabled, 0 = LOW = charging disabled */
    void *ctx;
} chg_ops_t;

typedef struct {
    uint32_t on;          /* charging */
    uint32_t requested;   /* chg_on_requested: set BEFORE the 0x03 write, cleared when CHG_ON is written off */
    uint32_t seq_open;    /* 1 only around the 0x03 write */
    uint32_t sc2_rd;      /* last SYS_CTRL2 seen (poll or readback) */
    uint32_t wait;        /* CHG_S_WAIT */
    uint32_t oc_latch, oc_on, oc_t0, oc_ms;
    uint32_t hold_on, hold_t0;
    uint32_t reason, starts, stops;
    int32_t  ibat_ma;     /* |IBAT| at the last fast read */
} chg_ctl_t;

typedef struct {
    uint32_t now;         /* ms */
    uint32_t mask;        /* chg_block_mask() */
    uint32_t ready;       /* stage DSG, DSG wanted, no fault, pack_ok() */
    uint32_t sc2_ok;      /* SYS_CTRL2 of the last BQ76920 poll is exactly 0x02 (needed to start) */
    uint32_t poll;        /* 1 on the pass that follows a fresh BQ76920 poll (and only then) */
    uint32_t sc2;         /* SYS_CTRL2 of that poll */
    uint32_t sys_stat;    /* SYS_STAT of that poll */
    uint32_t want_dsg;    /* DSG should stay on after the stop: writes 0x02, else 0x00 */
    uint32_t alert_cc;    /* v43: CC_READY / PD9 debounce: leftover OVRD 0x10 is not CHG_R_STAT */
} chg_step_in_t;

/* every way out of charge, in this order: charging disabled (PC0 LOW), then CHG_ON off (0x02, or 0x00 when DSG is not wanted) */
static inline void chg_ctl_stop(chg_ctl_t *c, const chg_ops_t *o, uint32_t why, uint32_t want_dsg, uint32_t now)
{
    o->ce(o->ctx, 0);
    c->on = 0u;
    uint8_t v = want_dsg ? CHG_SC2_DSG : CHG_SC2_OFF;
    (void)o->sc2_wr(o->ctx, v);
    c->requested = 0u; c->oc_on = 0u; c->oc_ms = 0u;
    c->reason = why; c->stops++;
    c->hold_on = 1u; c->hold_t0 = now;
}

/* all_off() / enter_fault() / cmd change: charging disabled (PC0 LOW) always; CHG_ON off only when it was requested */
static inline void chg_ctl_leave(chg_ctl_t *c, const chg_ops_t *o, uint32_t want_dsg, uint32_t now)
{
    if (c->requested || c->on) { chg_ctl_stop(c, o, CHG_R_LEAVE, want_dsg, now); return; }
    o->ce(o->ctx, 0);
}

/* charge current monitor, called with every fresh IBAT read while charging (U1 REG0x2F, 2 mA per LSB, 2's complement; the magnitude is used so the sign convention can never hide a fault).
 * Returns 1 when the over-current trip fired (latched). */
static inline int chg_ctl_oc(chg_ctl_t *c, const chg_ops_t *o, int32_t ibat_raw, uint32_t now)
{
    int32_t ma = (ibat_raw < 0 ? -ibat_raw : ibat_raw) * 2;
    c->ibat_ma = ma;
    if (!c->on) { c->oc_on = 0u; c->oc_ms = 0u; return 0; }
    if (ma <= CHG_OC_MA) { c->oc_on = 0u; c->oc_ms = 0u; return 0; }
    if (!c->oc_on) { c->oc_on = 1u; c->oc_t0 = now; }
    c->oc_ms = now - c->oc_t0;
    if (c->oc_ms <= CHG_OC_MS) return 0;
    c->oc_latch = 1u;
    chg_ctl_stop(c, o, CHG_R_OC, 1u, now);
    return 1;
}

/* one step per main-loop pass */
static inline void chg_ctl_step(chg_ctl_t *c, const chg_ops_t *o, const chg_step_in_t *in)
{
    if (c->hold_on && (in->now - c->hold_t0) >= CHG_RESTART_MS) c->hold_on = 0u;
    if (in->poll) c->sc2_rd = in->sc2;
    if (c->on) {
        uint32_t why = 0u, st = in->sys_stat & CHG_STAT_FAULT_MASK;
        if (in->alert_cc) st &= ~0x10u;
        if (in->mask) why |= CHG_R_BLOCK;
        if (in->poll) {
            if ((in->sc2 & 3u) != 3u) why |= CHG_R_AFE;
            if (st) why |= CHG_R_STAT;
        }
        if (!in->ready) why |= CHG_R_STAGE;
        if (why) chg_ctl_stop(c, o, why, in->want_dsg && !st, in->now);
        c->wait = 0u;
        return;
    }
    c->wait = 0u;
    if (in->mask || c->oc_latch) return;
    if (!in->ready || !in->sc2_ok) { c->wait = 1u; return; }
    if (c->hold_on) return;
    o->ce(o->ctx, 0);                                   /* charging disabled (PC0 LOW) while SYS_CTRL2 changes */
    c->requested = 1u;                                  /* before the write: a HardFault / reset in between still knows CHG_ON may be set */
    c->seq_open = 1u;
    int wr = o->sc2_wr(o->ctx, CHG_SC2_CHG);
    c->seq_open = 0u;
    if (!wr) { chg_ctl_stop(c, o, CHG_R_WR, in->want_dsg, in->now); return; }
    uint8_t v = 0;
    int rd = o->sc2_rd(o->ctx, &v);
    if (rd) c->sc2_rd = v;
    if (!rd || (v & 0x03u) != CHG_SC2_CHG) { chg_ctl_stop(c, o, CHG_R_RB, in->want_dsg, in->now); return; }
    o->ce(o->ctx, 1);                                   /* only now (PC0 HIGH, charging enabled): CHG FET is on, charge current has a path to the cells */
    c->on = 1u; c->starts++; c->oc_on = 0u; c->oc_ms = 0u; c->reason = 0u;
}

/* clear the over-current latch (cmd 0 / cmd 8) */
static inline void chg_ctl_clear_latch(chg_ctl_t *c) { c->oc_latch = 0u; }

static inline uint32_t chg_ctl_state(const chg_ctl_t *c)
{
    return (c->on ? CHG_S_ON : 0u) | (c->wait ? CHG_S_WAIT : 0u) | (c->oc_latch ? CHG_S_OC : 0u) | (c->hold_on ? CHG_S_HOLD : 0u);
}

/* fast IBAT read while charging (every 100 ms with the status poll): 1 = fresh */
static inline int chg_ibat_read(chg_t *c, const chg_bus_t *b)
{
    uint8_t d[2];
    if (!b->rd(b->ctx, U1_IBAT, d, 2u)) { c->nack_cnt++; return 0; }
    c->ibat = (int16_t)(d[0] | (d[1] << 8));
    return 1;
}
#endif
