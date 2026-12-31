/* v33 TagosBook autonomous production helpers. Pure logic: no MMIO, no malloc.
 * Used by main.c and by host tests (test/test_prod.c). */
#ifndef PROD_H
#define PROD_H
#include <stdint.h>

#define PROD_DEB_MS        40u
#define PROD_START_MS      80u
#define PROD_SHORT_MIN_MS  100u
#define PROD_SHORT_MAX_MS  1500u
#define PROD_LONG_MS       4000u
#define PROD_IN_PRESENT_MV 4500
#define PROD_LOOP_NEAR_MV  1500
#define PROD_FAN_T0_DC     400     /* 40.0 C: quiet */
#define PROD_FAN_T1_DC     650     /* 65.0 C: 100 % */
#define PROD_FAN_HYST_DC   40      /* 4.0 C */
#define PROD_JSON_MAX      1400u
#define PROD_CMD_MAX       48u

#define PROD_BTN_NONE  0u
#define PROD_BTN_SHORT 1u
#define PROD_BTN_LONG  2u

#define PROD_WAKE_WUT  1u
#define PROD_WAKE_PB5  2u
#define PROD_WAKE_PB3  4u
#define PROD_WAKE_PD9  8u
#define PROD_STOP_HOLDOFF_MS 300u  /* v73: ADC telem 100 ms + short press; WUT must not re-sleep in 1 ms */
#define PROD_STOP_WUT_FAST   31u   /* (WUTR+1)/(LSI/16) ≈ 16 ms */
#define PROD_STOP_POLL_N     125u  /* ~2 s of fast WUT → return for ADC / J5 */

#define PROD_ST_OFF      0u
#define PROD_ST_STARTING 1u
#define PROD_ST_ON       2u
#define PROD_ST_STOPPING 3u

#define PROD_IN_NONE 0u
#define PROD_IN_J5   1u
#define PROD_IN_J1   2u

#define PROD_CMD_NONE     0u
#define PROD_CMD_PING     1u
#define PROD_CMD_POWEROFF 2u
#define PROD_CMD_FAN      3u
#define PROD_CMD_PORTS    4u
#define PROD_CMD_BAD      5u
#define PROD_CMD_UPDATE   6u
#define PROD_CMD_ABORT    7u
#define PROD_CMD_REBOOT   8u
#define PROD_CMD_DUMP     9u
#define PROD_CMD_M6T      10u

#define PROD_FAN_SOC_ON_DC  800     /* 80.0 C: force 100 %, do not clobber saved mode */
#define PROD_FAN_SOC_OFF_DC 750
#define PROD_FAN_NTC_ON_DC  600
#define PROD_FAN_NTC_OFF_DC 550
#define PROD_FAN_MAN0       101u    /* stored mode: manual 0 %. 0 = auto, 1..100 = manual % */
#define PROD_M6T_STALE_MS   8000u
#define PROD_M6T_MAX_DC     1500u

typedef struct {
    uint8_t raw_prev, stable, pressed, armed;
    uint32_t raw_ms, down_ms, up_ms;
    uint32_t hold_ms;
} prod_btn_t;

typedef struct {
    uint32_t kind;     /* PROD_CMD_* */
    uint32_t arg;      /* POWEROFF seconds, FAN 0..100, PORTS 0..3; FAN auto: arg = 0xFFFFFFFFu; UPDATE size; M6T 0.1 C */
    uint32_t arg2;     /* UPDATE crc32; FAN which: 0 both, 1 J7, 2 J18 */
    uint32_t arg3;     /* UPDATE seq */
} prod_cmd_t;

static inline void prod_btn_init(prod_btn_t *b)
{
    b->raw_prev = 1u; b->stable = 1u; b->pressed = 0u; b->armed = 0u;
    b->raw_ms = b->down_ms = b->up_ms = b->hold_ms = 0u;
}

/* pin: 1 = released (PB5 high), 0 = pressed. OFF: SHORT on press after debounce (power-button). ON: SHORT on release, LONG while held. */
static inline uint32_t prod_btn_step(prod_btn_t *b, uint32_t pin, uint32_t now, uint32_t sys_on)
{
    uint32_t raw = pin ? 1u : 0u;
    if (raw != b->raw_prev) { b->raw_prev = (uint8_t)raw; b->raw_ms = now; }
    if ((now - b->raw_ms) >= PROD_DEB_MS && raw != b->stable) {
        b->stable = (uint8_t)raw;
        if (!raw) {
            b->pressed = 1u; b->down_ms = now; b->armed = 1u;
            if (!sys_on) { b->armed = 0u; return PROD_BTN_SHORT; }
        } else if (b->pressed) {
            uint32_t held = now - b->down_ms;
            b->pressed = 0u; b->up_ms = now; b->hold_ms = held;
            if (!b->armed) return PROD_BTN_NONE;
            b->armed = 0u;
            if (!sys_on) return PROD_BTN_NONE;
            if (held >= PROD_LONG_MS) return PROD_BTN_LONG;
            if (held >= PROD_SHORT_MIN_MS && held <= PROD_SHORT_MAX_MS) return PROD_BTN_SHORT;
            return PROD_BTN_NONE;
        }
    }
    if (b->pressed && b->armed && sys_on && (now - b->down_ms) >= PROD_LONG_MS) {
        b->armed = 0u; b->hold_ms = now - b->down_ms;
        return PROD_BTN_LONG;
    }
    return PROD_BTN_NONE;
}

/* Charge with laptop off already has DSG: raise SYS_EN, do not all_off / precharge. */
static inline int prod_start_from_dsg(uint32_t stage, uint32_t dsg_on, uint32_t pack_mv, uint32_t pack_low_mv)
{
    return (stage == 4u) && dsg_on && (pack_mv >= pack_low_mv);
}

/* Stop wake: falling EXTI on PB5 while the pin is already high = tap finished in sleep. */
static inline uint32_t prod_wake_off_short(uint32_t wake_src, uint32_t pin_hi)
{
    return ((wake_src & PROD_WAKE_PB5) && pin_hi) ? 1u : 0u;
}

/* J1 wins when both inputs are present. Neither present: keep the last selection (boot J5).
 * v34: J1 is present from vusb_mv alone. ch224_pg stays in the signature for the bench decoder / callers. */
static inline uint32_t prod_in_sel(int32_t vusb_mv, uint32_t ch224_pg, int32_t vsol_mv, uint32_t last_sel)
{
    uint32_t j1, j5;
    (void)ch224_pg;
    j1 = (vusb_mv >= PROD_IN_PRESENT_MV) ? 1u : 0u;
    j5 = (vsol_mv >= PROD_IN_PRESENT_MV) ? 1u : 0u;
    if (j1) return 1u;          /* chg_in_sel 1 = J1 */
    if (j5) return 0u;          /* chg_in_sel 0 = J5 */
    return last_sel > 2u ? 0u : last_sel;
}

/* J1 VAC_DPM from the latched idle voltage. Below 6.5 V keep the 4.2 V floor; otherwise ~80 %,
 * capped at idle-2 V, floored at 4.2 V, then down to the 20 mV step.
 * 90 % / idle-1 V put 20 V Anker DPM at 18.0 V vs live 19.6 V — BQ PG_STAT trips.
 * 9000 -> 7000, 12000 -> 9600, 15000 -> 12000, 20000 -> 16000. */
static inline uint32_t prod_auto_vac_dpm_mv(int32_t vusb_idle_mv)
{
    uint32_t v, dpm, cap;
    if (vusb_idle_mv < 6500) return 4200u;
    v = (uint32_t)vusb_idle_mv;
    dpm = (v * 80u) / 100u;
    cap = v - 2000u;
    if (dpm > cap) dpm = cap;
    if (dpm < 4200u) dpm = 4200u;
    return (dpm / 20u) * 20u;
}

/* First plug, or a higher requested PDO that the bus has actually reached.
 * Sag, CE blink, and load dump inside an already latched contract must not recapture. */
static inline uint32_t prod_dpm_should_recapture(uint32_t dpm_ok, int32_t idle_mv, int32_t vusb_mv, uint32_t req_mv)
{
    if (vusb_mv < PROD_IN_PRESENT_MV) return 0u;
    if (!dpm_ok) return 1u;
    if (!req_mv) return 0u;
    if (req_mv <= (uint32_t)idle_mv + 1000u) return 0u;
    if (vusb_mv + 1500 < (int32_t)req_mv) return 0u;
    if (vusb_mv > idle_mv + 1000) return 1u;
    return 0u;
}

/* INA226 U14, RS3 = 2 mOhm: shunt 2.5 uV/LSB -> 1.25 mA/LSB. */
static inline int32_t prod_ina_sys_ma(int16_t shunt_raw)
{
    return ((int32_t)shunt_raw * 5) / 4;
}
static inline int32_t prod_ina_bus_mv(uint16_t bus_raw)
{
    return (int32_t)(((uint32_t)bus_raw * 5u) / 4u);
}
static inline int32_t prod_mw(int32_t mv, int32_t ma)
{
    return (int32_t)(((int64_t)mv * (int64_t)ma) / 1000);
}

/* JSON / dashboard only. Hunt, IAC_DPM register and CHG_OC stay in BQ analog counts
 * (ADC and DPM share RAC — they agree with each other, not with a lab PSU).
 * Bench 2026-12-26 J5 LBP 20 V / 2 A = 40 W: IAC JSON 4550 mA → 90 W, IBAT 3890 mA → 51 W. */
#define PROD_IAC_DISP_NUM 4
#define PROD_IAC_DISP_DEN 9    /* 4550 * 4/9 = 2022 mA → ~40 W at 19.7 V */
#define PROD_IBAT_DISP_NUM 7
#define PROD_IBAT_DISP_DEN 10  /* ~90 % of Pin after converter loss */
static inline int32_t prod_disp_ma(int32_t ma, int32_t num, int32_t den)
{
    return (int32_t)(((int64_t)ma * (int64_t)num) / (int64_t)den);
}
static inline int32_t prod_iac_disp_ma(int32_t iac_bq_ma)
{
    return prod_disp_ma(iac_bq_ma, PROD_IAC_DISP_NUM, PROD_IAC_DISP_DEN);
}
static inline int32_t prod_ibat_disp_ma(int32_t ibat_bq_ma)
{
    return prod_disp_ma(ibat_bq_ma, PROD_IBAT_DISP_NUM, PROD_IBAT_DISP_DEN);
}

/* Pack current while DSG is on: charger IBAT minus INA226 system current. +charge / -discharge. */
static inline int32_t prod_pack_ma(int32_t chg_ma, int32_t sys_ma)
{
    return chg_ma - sys_ma;
}

/* v36: 1 only when a cold-boot SYS_STAT / stuck ALERT is safe to clear once.
 * Hard AFE bits OCD 0x01, SCD 0x02, OV 0x04, DEVICE_XREADY 0x20 must be clear.
 * Transient OVRD_ALERT 0x10, UV 0x08, CC_READY 0x80, or SYS_STAT 0 with a stuck PD9, are allowed.
 * PF1 cold_ok must be 1, and every cell must sit in uv_thr+100 .. ov_thr-50. */
/* v36/v38: 1 = SYS_STAT may be cleared on a cold / idle-OFF recovery. Hard bits OCD/SCD/OV/DEVICE_XREADY (0x27) refuse.
 * v38 boot / idle path write-1-to-clear DEVICE_XREADY first, then call this on the remaining bits. */
static inline uint32_t prod_boot_stat_recoverable(uint8_t sys_stat, int32_t min_cell_mv, int32_t max_cell_mv, int32_t uv_thr_mv, int32_t ov_thr_mv, uint32_t cold_ok)
{
    if ((sys_stat & 0x27u) != 0u) return 0u;
    if (cold_ok != 1u) return 0u;
    if (min_cell_mv < (uv_thr_mv + 100)) return 0u;
    if (max_cell_mv > (ov_thr_mv - 50)) return 0u;
    return 1u;
}

/* v52: J1 waits for the best SPR PDO (SRCCAP) + PG at that voltage, or 2 s without PD.
 * ICHG from the contracted PDO; a dumb brick uses 1.5 A at the live voltage.
 * v53: unplug is 250 ms (PD hard-reset blip is not a new brick). Contracted sag
 * keeps U12 and the PDO — not a 2 s non-PD takeover at 12 V. */
#define PROD_ICHG_SOFT_MA  1000u
#define PROD_ICHG_MIN_MA    400u
#define PROD_ICHG_MAX_MA   14000u
#define PROD_J1_PD_WAIT_MS 2000u
#define PROD_J1_NONPD_MA   1500u
#define PROD_J1_SRCCAP_N     48u
#define PROD_J1_GONE_MS     250u
#define PROD_IAC_DPM_J5_MA 14000u          /* board RICHG / 200 W — hunt ceiling, not a slam */
#define PROD_IAC_DPM_J5_FLOOR_MA 1500u     /* same start as a dumb brick; climb to what J5 gives */
#define PROD_IAC_DPM_MIN_MA  500u
#define PROD_IAC_DPM_USB_MAX_MA 5000u
#define PROD_IAC_STEP_MA     100u
#define PROD_IAC_STEP_MS    1000u
#define PROD_IAC_RAIL_MA     100u
#define PROD_IAC_SAG_MV      800u
#define PROD_IAC_MISS_N        3u

typedef struct {
    uint32_t pdo_ma;
    uint32_t last_ma;
    uint8_t gone;
    uint8_t on_j1;
} prod_ichg_st_t;

static inline void prod_ichg_st_init(prod_ichg_st_t *s)
{
    s->pdo_ma = s->last_ma = 0u;
    s->gone = s->on_j1 = 0u;
}

static inline uint32_t prod_ichg_floor50(uint32_t ma)
{
    if (ma < PROD_ICHG_MIN_MA) ma = PROD_ICHG_MIN_MA;
    if (ma > PROD_ICHG_MAX_MA) ma = PROD_ICHG_MAX_MA;
    return (ma / 50u) * 50u;
}

/* CH224Q CURRENT_DATA: 50 mA per LSB, valid 10..100 (500..5000 mA). */
static inline uint32_t prod_pdo_reg_ma(uint8_t b)
{
    if (b < 10u || b > 100u) return 0u;
    return (uint32_t)b * 50u;
}

/* PDO input power into the pack: 85 % on boost (Vin+0.5 V < Vbat), else 95 %. vbat < 10 V uses 14.0 V. */
static inline uint32_t prod_ichg_from_pdo(int32_t vusb_idle_mv, uint32_t pdo_ma, int32_t bat_mv)
{
    int32_t vbat = (bat_mv >= 10000) ? bat_mv : 14000;
    int64_t p_in, ichg;
    uint32_t pct;
    if (vusb_idle_mv < 1 || pdo_ma == 0u || vbat < 1) return 0u;
    pct = ((uint32_t)vusb_idle_mv + 500u < (uint32_t)vbat) ? 85u : 95u;
    p_in = ((int64_t)vusb_idle_mv * (int64_t)pdo_ma) / 1000;
    ichg = ((p_in * (int64_t)pct) / 100) * 1000 / (int64_t)vbat;
    if (ichg < 0) ichg = 0;
    return prod_ichg_floor50((uint32_t)ichg);
}

/* Hunt floor: J5 1.5 A, J1 PDO or 1.5 A non-PD. Off: 0 = leave POR 20 A.
 * Ceiling is prod_iac_max_ma — hunt climbs from the floor. */
static inline uint32_t prod_iac_max_ma(uint32_t sel)
{
    if (sel == 0u) return PROD_IAC_DPM_J5_MA;
    if (sel == 1u) return PROD_IAC_DPM_USB_MAX_MA;
    return 0u;
}
static inline uint32_t prod_iac_dpm_ma(uint32_t sel, uint32_t pdo_ma)
{
    uint32_t ma, mx;
    if (sel == 0u) return PROD_IAC_DPM_J5_FLOOR_MA;
    if (sel != 1u) return 0u;
    ma = pdo_ma ? pdo_ma : PROD_J1_NONPD_MA;
    mx = prod_iac_max_ma(sel);
    if (ma < PROD_IAC_DPM_MIN_MA) ma = PROD_IAC_DPM_MIN_MA;
    if (ma > mx) ma = mx;
    return (ma / 50u) * 50u;
}

typedef struct {
    uint32_t dpm_ma;
    uint32_t t_ms;
    uint32_t peak_ma;   /* highest IAC while the bus was up */
    uint32_t cap_ma;    /* after a real overload sag: do not climb above this */
    uint8_t  hit;
    uint8_t  miss;      /* consecutive no-follow ticks; snap only after PROD_IAC_MISS_N */
    uint8_t  down;      /* 1 while VIN is in a sag: cap once, do not walk */
    uint8_t  chg_on;    /* last CE/CHG_ON: falling edge with bus up is a real dropout */
    uint8_t  huntsel;   /* 0xFF none; reset hunt when J1/J5 switches */
} prod_iac_st_t;

static inline void prod_iac_st_init(prod_iac_st_t *s)
{
    s->dpm_ma = s->t_ms = s->peak_ma = s->cap_ma = 0u;
    s->hit = s->miss = s->down = s->chg_on = 0u;
    s->huntsel = 0xFFu;
}

static inline uint32_t prod_iac_step50(uint32_t ma, uint32_t max_ma)
{
    if (ma < PROD_IAC_DPM_MIN_MA) ma = PROD_IAC_DPM_MIN_MA;
    if (ma > max_ma) ma = max_ma;
    return (ma / 50u) * 50u;
}

/* Take what the source actually gives. Floor is the start, not the cap.
 * Climb while IAC rides DPM; snap and hold if IAC does not follow or VIN sags. */
static inline uint32_t prod_iac_hunt(prod_iac_st_t *s, uint32_t sel, uint32_t pdo_ma,
                                     int32_t iac_ma, int32_t vusb_mv, int32_t idle_mv,
                                     uint32_t now, uint32_t drawing, uint32_t chg_on)
{
    uint32_t floor_ma, iac, cap, max_ma;
    if (sel != 0u && sel != 1u) { prod_iac_st_init(s); return 0u; }
    if (s->huntsel != (uint8_t)sel) {
        prod_iac_st_init(s);
        s->huntsel = (uint8_t)sel;
    }
    max_ma = prod_iac_max_ma(sel);
    floor_ma = prod_iac_dpm_ma(sel, pdo_ma);
    iac = (iac_ma > 0) ? (uint32_t)iac_ma : 0u;
    if (!s->cap_ma) s->cap_ma = max_ma;
    if (s->cap_ma > max_ma) s->cap_ma = max_ma;
    if (!s->dpm_ma) {
        s->dpm_ma = floor_ma;
        s->t_ms = now;
        s->hit = s->miss = 0u;
        s->chg_on = chg_on ? 1u : 0u;
        return s->dpm_ma;
    }
    if (floor_ma > s->dpm_ma) {
        s->dpm_ma = floor_ma;
        s->t_ms = now;
        s->hit = s->miss = 0u;
    }
    if (s->chg_on && !chg_on && vusb_mv >= (int32_t)PROD_IN_PRESENT_MV &&
        (idle_mv < (int32_t)PROD_IN_PRESENT_MV || vusb_mv + (int32_t)PROD_IAC_SAG_MV >= idle_mv) &&
        s->dpm_ma > floor_ma && s->peak_ma > floor_ma) {
        cap = s->dpm_ma;
        if (cap > PROD_IAC_STEP_MA) cap -= PROD_IAC_STEP_MA;
        if (cap < floor_ma) cap = floor_ma;
        cap = prod_iac_step50(cap, max_ma);
        if (cap < s->cap_ma) s->cap_ma = cap;
        s->dpm_ma = s->cap_ma;
        s->hit = 1u;
        s->t_ms = now;
    }
    s->chg_on = chg_on ? 1u : 0u;
    if (drawing && iac > s->peak_ma &&
        (idle_mv < (int32_t)PROD_IN_PRESENT_MV || vusb_mv + (int32_t)PROD_IAC_SAG_MV >= idle_mv))
        s->peak_ma = iac;
    if (idle_mv >= (int32_t)PROD_IN_PRESENT_MV && vusb_mv + (int32_t)PROD_IAC_SAG_MV < idle_mv) {
        /* PD start / CE blink at the floor is not a ceiling. One cap per dip. */
        if (!s->down) {
            s->down = 1u;
            if (s->peak_ma > floor_ma && s->dpm_ma > floor_ma) {
                cap = s->dpm_ma;
                if (cap > PROD_IAC_STEP_MA) cap -= PROD_IAC_STEP_MA;
                if (cap < floor_ma) cap = floor_ma;
                if (cap < s->cap_ma) s->cap_ma = prod_iac_step50(cap, max_ma);
                s->dpm_ma = s->cap_ma;
            }
        }
        s->miss = 0u;
        s->t_ms = now;
        return s->dpm_ma;
    }
    s->down = 0u;
    if (!drawing || s->hit) return s->dpm_ma;
    if ((now - s->t_ms) < PROD_IAC_STEP_MS) return s->dpm_ma;
    if (iac + PROD_IAC_RAIL_MA >= s->dpm_ma && s->dpm_ma < s->cap_ma) {
        s->dpm_ma = prod_iac_step50(s->dpm_ma + PROD_IAC_STEP_MA, max_ma);
        if (s->dpm_ma > s->cap_ma) s->dpm_ma = s->cap_ma;
        s->t_ms = now;
        s->miss = 0u;
        return s->dpm_ma;
    }
    if (iac + PROD_IAC_RAIL_MA < s->dpm_ma) {
        s->miss++;
        s->t_ms = now;
        if (s->miss >= PROD_IAC_MISS_N) {
            uint32_t snap = prod_iac_step50(iac + 50u, max_ma);
            if (snap < floor_ma) snap = floor_ma;
            if (snap < s->dpm_ma) s->dpm_ma = snap;
            s->hit = 1u;
        }
        return s->dpm_ma;
    }
    s->miss = 0u;
    return s->dpm_ma;
}

static inline void prod_ichg_reset_j1(prod_ichg_st_t *s)
{
    s->pdo_ma = 0u;
}

/* Charge only after SRCCAP pick + PG at that voltage, or 2 s with no PD.
 * PG alone is the CFG1 20 V default — not necessarily the best PDO.
 * contracted: already matched once this plug — sag must not drop U12. */
static inline uint32_t prod_j1_ready(int32_t vusb_mv, uint32_t ch224_pg, uint32_t present_ms,
                                     uint32_t picked, uint32_t req_mv, uint32_t contracted)
{
    int32_t d;
    if (vusb_mv < PROD_IN_PRESENT_MV) return 0u;
    if (contracted) return 1u;
    if (!picked) return present_ms >= PROD_J1_PD_WAIT_MS;
    if (!ch224_pg) return 0u;
    if (req_mv) {
        d = vusb_mv - (int32_t)req_mv;
        if (d < 0) d = -d;
        if ((uint32_t)d > 1500u) return 0u;
    }
    return 1u;
}

static inline uint32_t prod_j1_unplug_commit(uint32_t gone_for_ms)
{
    return (gone_for_ms >= PROD_J1_GONE_MS) ? 1u : 0u;
}

/* Wipe hunt only if we were hunting the port that unplugged.
 * J1 empty while J5 charges is normal (vusb residual ~1.7 V) — that must not reset J5 hunt. */
static inline uint32_t prod_iac_reset_on_unplug(uint8_t huntsel, uint32_t unplugged_sel)
{
    return (huntsel == (uint8_t)unplugged_sel) ? 1u : 0u;
}

/* CH224 0x0A: 0=5 V 1=9 V 2=12 V 3=15 V 4=20 V. Never 5/6/7 (28 V / PPS / AVS). */
static inline uint8_t prod_ch224_volt_code(uint32_t mv)
{
    if (mv == 5000u) return 0u;
    if (mv == 9000u) return 1u;
    if (mv == 12000u) return 2u;
    if (mv == 15000u) return 3u;
    if (mv == 20000u) return 4u;
    return 0xFFu;
}

static inline uint32_t prod_ch224_code_mv(uint8_t code)
{
    static const uint32_t v[5] = {5000u, 9000u, 12000u, 15000u, 20000u};
    return (code <= 4u) ? v[code] : 0u;
}

/* USB PD SPR Fixed PDO: type 00, voltage bits 19:10 (50 mV), current bits 9:0 (10 mA). */
static inline uint32_t prod_spr_fixed_ok(uint32_t pdo, uint32_t *mv, uint32_t *ma)
{
    uint32_t v, i;
    if ((pdo >> 30) != 0u) return 0u;
    v = ((pdo >> 10) & 0x3FFu) * 50u;
    i = (pdo & 0x3FFu) * 10u;
    if (v != 5000u && v != 9000u && v != 12000u && v != 15000u && v != 20000u) return 0u;
    if (i < 500u || i > 5000u) return 0u;
    *mv = v;
    *ma = i;
    return 1u;
}

/* CH224 0x60.. : little-endian USB PD header + Fixed PDOs. Pick max V×I among 5/9/12/15/20 V. */
static inline uint32_t prod_pd_best_spr(const uint8_t *src, uint32_t n, uint32_t *mv, uint32_t *ma)
{
    uint16_t hdr;
    uint32_t np, i, best_w = 0u, best_mv = 0u, best_ma = 0u;
    if (!src || n < 6u) return 0u;
    hdr = (uint16_t)src[0] | ((uint16_t)src[1] << 8);
    np = (hdr >> 12) & 7u;
    if (np == 0u || np > 7u) return 0u;
    if (n < 2u + np * 4u) return 0u;
    for (i = 0; i < np; i++) {
        const uint8_t *p = src + 2u + i * 4u;
        uint32_t pdo, v, a, w;
        pdo = (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
        if (!prod_spr_fixed_ok(pdo, &v, &a)) continue;
        w = v * a;
        if (w > best_w || (w == best_w && v > best_mv)) {
            best_w = w;
            best_mv = v;
            best_ma = a;
        }
    }
    if (!best_w) return 0u;
    *mv = best_mv;
    *ma = best_ma;
    return 1u;
}

/* sel 0 = J5, sel 1 = J1: pack ICHG is always 14 A (board RICHG / 200 W). Input is IAC_DPM.
 * Unplug resets PDO tracking unless contracted (PD hard-reset blip). */
static inline uint32_t prod_ichg_auto(prod_ichg_st_t *s, uint32_t sel, int32_t vusb_mv, int32_t vusb_idle_mv,
                                      uint32_t ch224_pg, int32_t bat_mv, uint32_t now, uint32_t contracted)
{
    uint32_t present = (vusb_mv >= PROD_IN_PRESENT_MV) ? 1u : 0u;
    (void)now;
    (void)vusb_idle_mv;
    (void)ch224_pg;
    (void)bat_mv;

    if (!present) {
        if (contracted) {
            s->gone = 1u;
            return s->last_ma ? s->last_ma : PROD_ICHG_SOFT_MA;
        }
        prod_ichg_reset_j1(s);
        s->gone = 1u;
        s->on_j1 = 0u;
        if (sel == 0u) {
            s->last_ma = PROD_ICHG_MAX_MA;
            return PROD_ICHG_MAX_MA;
        }
        return s->last_ma ? s->last_ma : PROD_ICHG_SOFT_MA;
    }
    s->gone = 0u;

    if (sel == 0u) {
        s->on_j1 = 0u;
        s->last_ma = PROD_ICHG_MAX_MA;
        return PROD_ICHG_MAX_MA;
    }
    if (sel != 1u) return s->last_ma ? s->last_ma : PROD_ICHG_MAX_MA;
    s->on_j1 = 1u;
    s->last_ma = PROD_ICHG_MAX_MA;
    return PROD_ICHG_MAX_MA;
}

static inline int prod_loop_suspect(int32_t vusb_mv, int32_t port_vbus_mv, uint32_t port_active)
{
    int32_t d;
    if (!port_active || vusb_mv < PROD_IN_PRESENT_MV || port_vbus_mv < PROD_IN_PRESENT_MV) return 0;
    d = vusb_mv - port_vbus_mv;
    if (d < 0) d = -d;
    return d <= PROD_LOOP_NEAR_MV;
}

static inline int prod_loop_match(int32_t vusb0, int32_t vusb1, int32_t dv_mv)
{
    int32_t d = vusb1 - vusb0;
    int32_t e = d - dv_mv;
    if (e < 0) e = -e;
    return e <= 80;             /* synchronous within 80 mV of the ±200 mV probe */
}

/* Quiet to 40 C (0 %), linear 40..65 C to 100 %, 4 C hysteresis on the way down. t_dc in 0.1 C. */
static inline uint32_t prod_fan_pct(int32_t t_dc, uint32_t prev_pct)
{
    int32_t t = t_dc;
    if (t == -32768) t = PROD_FAN_T1_DC;          /* invalid: run */
    if (prev_pct == 0u) {
        if (t < PROD_FAN_T0_DC) return 0u;
    } else {
        if (t < (PROD_FAN_T0_DC - PROD_FAN_HYST_DC)) return 0u;
        if (t < PROD_FAN_T0_DC) t = PROD_FAN_T0_DC;
    }
    if (t >= PROD_FAN_T1_DC) return 100u;
    if (t <= PROD_FAN_T0_DC) return prev_pct;
    return (uint32_t)((t - PROD_FAN_T0_DC) * 100 / (PROD_FAN_T1_DC - PROD_FAN_T0_DC));
}

/* UART FAN auto → 0xFFFFFFFF; FAN 0 → manual 0 % (not auto). */
static inline uint32_t prod_fan_mode_from_arg(uint32_t arg)
{
    if (arg == 0xFFFFFFFFu) return 0u;
    if (arg > 100u) return 0u;
    return arg ? arg : PROD_FAN_MAN0;
}

static inline uint32_t prod_fan_apply(uint32_t mode, int32_t t_dc, uint32_t prev_pct)
{
    if (mode == PROD_FAN_MAN0) return 0u;
    if (mode >= 1u && mode <= 100u) return mode;
    return prod_fan_pct(t_dc, prev_pct);
}

/* Latch: trip at thr_on, clear below thr_off. Invalid temp does not change the latch. */
static inline uint32_t prod_fan_trip(uint32_t on, int32_t t_dc, int32_t thr_on, int32_t thr_off)
{
    if (t_dc == -32768) return on;
    if (t_dc >= thr_on) return 1u;
    if (t_dc < thr_off) return 0u;
    return on;
}

/* J7 auto: 0 until first M6T; 100 % (invalid) if the Linux feed went stale. */
static inline int32_t prod_fan_m6_t(uint32_t got, int32_t c10, uint32_t now_ms, uint32_t ms)
{
    if (!got) return 0;
    if ((now_ms - ms) > PROD_M6T_STALE_MS) return -32768;
    return c10;
}

static inline uint32_t prod_fan_out(uint32_t mode, int32_t t_dc, uint32_t prev, uint32_t trip)
{
    uint32_t p = prod_fan_apply(mode, t_dc, prev);
    return trip ? 100u : p;
}

static inline int32_t prod_tmax4(int32_t a, int32_t b, int32_t c, int32_t d)
{
    int32_t m = a;
    if (b > m) m = b;
    if (c > m) m = c;
    if (d > m) m = d;
    return m;
}

/* v71: only AFE safety blocks the power button. Codes = F_* in main.c. */
static inline int prod_fault_blocks_start(uint32_t fault)
{
    return fault == 2u || fault == 4u || fault == 5u || fault == 6u; /* SYS_STAT CELL_RANGE COLD ALERT */
}

/* TCPP/TPS I2C on J2 or J3 — not a pack fault. Never all_off SYS_EN. Unused port still polled. */
static inline int prod_fault_keep_sys(uint32_t fault)
{
    return fault == 12u || fault == 13u || fault == 14u || fault == 19u
        || fault == 23u || fault == 24u || fault == 25u || fault == 36u;
}

#define PROD_LINUX_DEAD_MA 80

static inline int prod_linux_dead(int32_t sys_ma)
{
    if (sys_ma < 0) sys_ma = -sys_ma;
    return sys_ma < (int32_t)PROD_LINUX_DEAD_MA;
}

/* J5 jack up, U1 VAC dead: U11 stuck after MPPT sweep / LBP trip. Pulse EN. */
static inline int prod_j5_u11_stuck(int32_t vsol_mv, int32_t vac_mv)
{
    return (vsol_mv >= (int32_t)PROD_IN_PRESENT_MV && vac_mv < (int32_t)PROD_IN_PRESENT_MV) ? 1 : 0;
}

/* ---- tiny append helpers, no libc ---- */
static inline uint32_t prod_put(char *dst, uint32_t n, uint32_t cap, const char *s)
{
    while (*s && n + 1u < cap) dst[n++] = *s++;
    return n;
}
static inline uint32_t prod_put_u(char *dst, uint32_t n, uint32_t cap, uint32_t v)
{
    char tmp[10];
    uint32_t i = 0;
    if (v == 0u) return prod_put(dst, n, cap, "0");
    while (v && i < 10u) { tmp[i++] = (char)('0' + (v % 10u)); v /= 10u; }
    while (i && n + 1u < cap) dst[n++] = tmp[--i];
    return n;
}
static inline uint32_t prod_put_i(char *dst, uint32_t n, uint32_t cap, int32_t v)
{
    if (v < 0) { n = prod_put(dst, n, cap, "-"); v = -v; }
    return prod_put_u(dst, n, cap, (uint32_t)v);
}

typedef struct {
    uint32_t stage, sys_on;
    int32_t bat_mv, cells_mv[4], pack_mv, ibat_ma, iac_ma;
    const char *chg_in;          /* "none" / "j1" / "j5" */
    uint32_t chg_stat;
    int32_t j2_vbus, j2_iout, j3_vbus, j3_iout;
    uint32_t j2_fault, j3_fault;
    int32_t t_ntc1, t_ntc2, t_ntc3, t_stm32, t_bq;   /* 0.1 C, TEMP_INVALID allowed */
    uint32_t j13_ts_pct, fan_pwm, btn_event, fault, reset_reason;
    int32_t sys_ma, sys_mw, pack_ma, pack_mw;
    uint32_t ota_slot, ota_seq;
    uint32_t soc_pct, full_mah, cc_en, soc_src, tte_min, ttf_min, cc_fault;
    int32_t capacity_mah, cc_raw;
    uint32_t sys_stat, sc2, chg_reason, ce_block, gpio_in, gpio_out;
    uint32_t last_fault, last_sys_stat, last_t_s;
    uint32_t bal_mask, bal_cell;
    int32_t bal_dv_mv;
    uint32_t wake_src, wake_n;
    uint32_t fan2_pwm, fan1_mode, fan2_mode, fan_safe, fw;
    int32_t m6_c10;
    int32_t vusb_mv, vac_mv;
    uint32_t ichg_ma, pdo_ma, iac_dpm_ma, dpm_mv;
    uint32_t reg22, reg24;
} prod_telem_t;

static inline uint32_t prod_put_t(char *dst, uint32_t n, uint32_t cap, int32_t c10)
{
    if (c10 == -32768) return prod_put(dst, n, cap, "null");
    n = prod_put_i(dst, n, cap, c10 / 10);
    n = prod_put(dst, n, cap, ".");
    {
        int32_t f = c10 % 10;
        if (f < 0) f = -f;
        n = prod_put_u(dst, n, cap, (uint32_t)f);
    }
    return n;
}

/* One compact JSON object, '\n'-terminated. Returns length including '\n'. */
static inline uint32_t prod_json(char *dst, uint32_t cap, const prod_telem_t *t)
{
    uint32_t n = 0;
    if (cap < 8u) return 0;
    n = prod_put(dst, n, cap, "{\"stage\":"); n = prod_put_u(dst, n, cap, t->stage);
    n = prod_put(dst, n, cap, ",\"sys_on\":"); n = prod_put_u(dst, n, cap, t->sys_on);
    n = prod_put(dst, n, cap, ",\"bat_mv\":"); n = prod_put_i(dst, n, cap, t->bat_mv);
    n = prod_put(dst, n, cap, ",\"cells_mv\":[");
    n = prod_put_i(dst, n, cap, t->cells_mv[0]); n = prod_put(dst, n, cap, ",");
    n = prod_put_i(dst, n, cap, t->cells_mv[1]); n = prod_put(dst, n, cap, ",");
    n = prod_put_i(dst, n, cap, t->cells_mv[2]); n = prod_put(dst, n, cap, ",");
    n = prod_put_i(dst, n, cap, t->cells_mv[3]); n = prod_put(dst, n, cap, "]");
    n = prod_put(dst, n, cap, ",\"pack_mv\":"); n = prod_put_i(dst, n, cap, t->pack_mv);
    n = prod_put(dst, n, cap, ",\"ibat_ma\":"); n = prod_put_i(dst, n, cap, t->ibat_ma);
    n = prod_put(dst, n, cap, ",\"iac_ma\":"); n = prod_put_i(dst, n, cap, t->iac_ma);
    n = prod_put(dst, n, cap, ",\"chg_in\":\""); n = prod_put(dst, n, cap, t->chg_in ? t->chg_in : "none"); n = prod_put(dst, n, cap, "\"");
    n = prod_put(dst, n, cap, ",\"chg_stat\":"); n = prod_put_u(dst, n, cap, t->chg_stat);
    n = prod_put(dst, n, cap, ",\"j2\":{\"vbus_mv\":"); n = prod_put_i(dst, n, cap, t->j2_vbus);
    n = prod_put(dst, n, cap, ",\"iout_ma\":"); n = prod_put_i(dst, n, cap, t->j2_iout);
    n = prod_put(dst, n, cap, ",\"fault\":"); n = prod_put_u(dst, n, cap, t->j2_fault); n = prod_put(dst, n, cap, "}");
    n = prod_put(dst, n, cap, ",\"j3\":{\"vbus_mv\":"); n = prod_put_i(dst, n, cap, t->j3_vbus);
    n = prod_put(dst, n, cap, ",\"iout_ma\":"); n = prod_put_i(dst, n, cap, t->j3_iout);
    n = prod_put(dst, n, cap, ",\"fault\":"); n = prod_put_u(dst, n, cap, t->j3_fault); n = prod_put(dst, n, cap, "}");
    n = prod_put(dst, n, cap, ",\"temps_c\":{\"ntc1\":"); n = prod_put_t(dst, n, cap, t->t_ntc1);
    n = prod_put(dst, n, cap, ",\"ntc2\":"); n = prod_put_t(dst, n, cap, t->t_ntc2);
    n = prod_put(dst, n, cap, ",\"ntc3\":"); n = prod_put_t(dst, n, cap, t->t_ntc3);
    n = prod_put(dst, n, cap, ",\"stm32\":"); n = prod_put_t(dst, n, cap, t->t_stm32);
    n = prod_put(dst, n, cap, ",\"bq\":"); n = prod_put_t(dst, n, cap, t->t_bq); n = prod_put(dst, n, cap, "}");
    n = prod_put(dst, n, cap, ",\"j13_ts_pct\":"); n = prod_put_u(dst, n, cap, t->j13_ts_pct);
    n = prod_put(dst, n, cap, ",\"fan_pwm\":"); n = prod_put_u(dst, n, cap, t->fan_pwm);
    n = prod_put(dst, n, cap, ",\"fan2_pwm\":"); n = prod_put_u(dst, n, cap, t->fan2_pwm);
    n = prod_put(dst, n, cap, ",\"fan1_mode\":"); n = prod_put_u(dst, n, cap, t->fan1_mode);
    n = prod_put(dst, n, cap, ",\"fan2_mode\":"); n = prod_put_u(dst, n, cap, t->fan2_mode);
    n = prod_put(dst, n, cap, ",\"m6_c\":"); n = prod_put_t(dst, n, cap, t->m6_c10);
    n = prod_put(dst, n, cap, ",\"fan_safe\":"); n = prod_put_u(dst, n, cap, t->fan_safe);
    n = prod_put(dst, n, cap, ",\"fw\":"); n = prod_put_u(dst, n, cap, t->fw);
    n = prod_put(dst, n, cap, ",\"btn_event\":"); n = prod_put_u(dst, n, cap, t->btn_event);
    n = prod_put(dst, n, cap, ",\"fault\":"); n = prod_put_u(dst, n, cap, t->fault);
    n = prod_put(dst, n, cap, ",\"reset_reason\":"); n = prod_put_u(dst, n, cap, t->reset_reason);
    n = prod_put(dst, n, cap, ",\"sys_ma\":"); n = prod_put_i(dst, n, cap, t->sys_ma);
    n = prod_put(dst, n, cap, ",\"sys_mw\":"); n = prod_put_i(dst, n, cap, t->sys_mw);
    n = prod_put(dst, n, cap, ",\"pack_ma\":"); n = prod_put_i(dst, n, cap, t->pack_ma);
    n = prod_put(dst, n, cap, ",\"pack_mw\":"); n = prod_put_i(dst, n, cap, t->pack_mw);
    n = prod_put(dst, n, cap, ",\"ota_slot\":"); n = prod_put_u(dst, n, cap, t->ota_slot);
    n = prod_put(dst, n, cap, ",\"ota_seq\":"); n = prod_put_u(dst, n, cap, t->ota_seq);
    n = prod_put(dst, n, cap, ",\"soc_pct\":"); n = prod_put_u(dst, n, cap, t->soc_pct);
    n = prod_put(dst, n, cap, ",\"capacity_mah\":"); n = prod_put_i(dst, n, cap, t->capacity_mah);
    n = prod_put(dst, n, cap, ",\"full_mah\":"); n = prod_put_u(dst, n, cap, t->full_mah);
    n = prod_put(dst, n, cap, ",\"cc_en\":"); n = prod_put_u(dst, n, cap, t->cc_en);
    n = prod_put(dst, n, cap, ",\"soc_src\":"); n = prod_put_u(dst, n, cap, t->soc_src);
    n = prod_put(dst, n, cap, ",\"tte_min\":"); n = prod_put_u(dst, n, cap, t->tte_min);
    n = prod_put(dst, n, cap, ",\"ttf_min\":"); n = prod_put_u(dst, n, cap, t->ttf_min);
    n = prod_put(dst, n, cap, ",\"cc_raw\":"); n = prod_put_i(dst, n, cap, t->cc_raw);
    n = prod_put(dst, n, cap, ",\"cc_fault\":"); n = prod_put_u(dst, n, cap, t->cc_fault);
    n = prod_put(dst, n, cap, ",\"sys_stat\":"); n = prod_put_u(dst, n, cap, t->sys_stat);
    n = prod_put(dst, n, cap, ",\"sc2\":"); n = prod_put_u(dst, n, cap, t->sc2);
    n = prod_put(dst, n, cap, ",\"chg_reason\":"); n = prod_put_u(dst, n, cap, t->chg_reason);
    n = prod_put(dst, n, cap, ",\"ce_block\":"); n = prod_put_u(dst, n, cap, t->ce_block);
    n = prod_put(dst, n, cap, ",\"gpio_in\":"); n = prod_put_u(dst, n, cap, t->gpio_in);
    n = prod_put(dst, n, cap, ",\"gpio_out\":"); n = prod_put_u(dst, n, cap, t->gpio_out);
    n = prod_put(dst, n, cap, ",\"last_fault\":"); n = prod_put_u(dst, n, cap, t->last_fault);
    n = prod_put(dst, n, cap, ",\"last_sys_stat\":"); n = prod_put_u(dst, n, cap, t->last_sys_stat);
    n = prod_put(dst, n, cap, ",\"last_t\":"); n = prod_put_u(dst, n, cap, t->last_t_s);
    n = prod_put(dst, n, cap, ",\"bal_mask\":"); n = prod_put_u(dst, n, cap, t->bal_mask);
    n = prod_put(dst, n, cap, ",\"bal_cell\":"); n = prod_put_u(dst, n, cap, t->bal_cell);
    n = prod_put(dst, n, cap, ",\"bal_dv\":"); n = prod_put_i(dst, n, cap, t->bal_dv_mv);
    n = prod_put(dst, n, cap, ",\"wake_src\":"); n = prod_put_u(dst, n, cap, t->wake_src);
    n = prod_put(dst, n, cap, ",\"wake_n\":"); n = prod_put_u(dst, n, cap, t->wake_n);
    n = prod_put(dst, n, cap, ",\"vusb_mv\":"); n = prod_put_i(dst, n, cap, t->vusb_mv);
    n = prod_put(dst, n, cap, ",\"vac_mv\":"); n = prod_put_i(dst, n, cap, t->vac_mv);
    n = prod_put(dst, n, cap, ",\"ichg_ma\":"); n = prod_put_u(dst, n, cap, t->ichg_ma);
    n = prod_put(dst, n, cap, ",\"pdo_ma\":"); n = prod_put_u(dst, n, cap, t->pdo_ma);
    n = prod_put(dst, n, cap, ",\"iac_dpm_ma\":"); n = prod_put_u(dst, n, cap, t->iac_dpm_ma);
    n = prod_put(dst, n, cap, ",\"dpm_mv\":"); n = prod_put_u(dst, n, cap, t->dpm_mv);
    n = prod_put(dst, n, cap, ",\"reg22\":"); n = prod_put_u(dst, n, cap, t->reg22);
    n = prod_put(dst, n, cap, ",\"reg24\":"); n = prod_put_u(dst, n, cap, t->reg24);
    n = prod_put(dst, n, cap, "}\n");
    if (n < cap) dst[n] = 0;
    return n;
}

static inline int prod_eq(const char *a, const char *b)
{
    while (*a && *b && *a == *b) { a++; b++; }
    return *a == 0 && *b == 0;
}
static inline const char *prod_skip(const char *s)
{
    while (*s == ' ' || *s == '\t') s++;
    return s;
}
static inline int prod_parse_u(const char *s, uint32_t *out)
{
    uint32_t v = 0;
    int n = 0;
    s = prod_skip(s);
    while (*s >= '0' && *s <= '9') { v = v * 10u + (uint32_t)(*s - '0'); s++; n++; if (n > 6) return 0; }
    s = prod_skip(s);
    if (!n || *s) return 0;
    *out = v;
    return 1;
}
static inline const char *prod_u_tok(const char *s, uint32_t *out)
{
    uint32_t v = 0;
    int n = 0;
    s = prod_skip(s);
    while (*s >= '0' && *s <= '9') { v = v * 10u + (uint32_t)(*s - '0'); s++; n++; if (n > 8) return 0; }
    if (!n) return 0;
    *out = v;
    return s;
}
static inline const char *prod_x_tok(const char *s, uint32_t *out)
{
    uint32_t v = 0, d;
    int n = 0;
    s = prod_skip(s);
    for (;;) {
        char ch = *s;
        if (ch >= '0' && ch <= '9') d = (uint32_t)(ch - '0');
        else if (ch >= 'a' && ch <= 'f') d = (uint32_t)(ch - 'a' + 10);
        else if (ch >= 'A' && ch <= 'F') d = (uint32_t)(ch - 'A' + 10);
        else break;
        v = (v << 4) | d; s++; n++;
        if (n > 8) return 0;
    }
    if (!n) return 0;
    *out = v;
    return s;
}

/* line without the trailing '\n'. */
static inline void prod_parse_cmd(const char *line, prod_cmd_t *c)
{
    const char *s = prod_skip(line);
    c->kind = PROD_CMD_BAD; c->arg = 0; c->arg2 = 0; c->arg3 = 0;
    if (prod_eq(s, "PING")) { c->kind = PROD_CMD_PING; return; }
    if (prod_eq(s, "DUMP")) { c->kind = PROD_CMD_DUMP; return; }
    if (prod_eq(s, "ABORT")) { c->kind = PROD_CMD_ABORT; return; }
    if (prod_eq(s, "REBOOT")) { c->kind = PROD_CMD_REBOOT; return; }
    if (s[0] == 'P' && s[1] == 'O' && s[2] == 'W' && s[3] == 'E' && s[4] == 'R' && s[5] == 'O' && s[6] == 'F' && s[7] == 'F') {
        uint32_t v;
        if (!prod_parse_u(s + 8, &v) || v < 1u || v > 30u) return;
        c->kind = PROD_CMD_POWEROFF; c->arg = v; return;
    }
    if (s[0] == 'F' && s[1] == 'A' && s[2] == 'N') {
        uint32_t which = 0u, v;
        const char *a = s + 3;
        if ((*a == '1' || *a == '2') && (a[1] == 0 || a[1] == ' ' || a[1] == '\t')) {
            which = (uint32_t)(*a - '0');
            a++;
        }
        a = prod_skip(a);
        if (prod_eq(a, "auto")) { c->kind = PROD_CMD_FAN; c->arg = 0xFFFFFFFFu; c->arg2 = which; return; }
        if (!prod_parse_u(a, &v) || v > 100u) return;
        c->kind = PROD_CMD_FAN; c->arg = v; c->arg2 = which; return;
    }
    if (s[0] == 'M' && s[1] == '6' && s[2] == 'T') {
        uint32_t v;
        if (!prod_parse_u(s + 3, &v) || v > PROD_M6T_MAX_DC) return;
        c->kind = PROD_CMD_M6T; c->arg = v; return;
    }
    if (s[0] == 'P' && s[1] == 'O' && s[2] == 'R' && s[3] == 'T' && s[4] == 'S') {
        uint32_t v;
        if (!prod_parse_u(s + 5, &v) || v > 3u) return;
        c->kind = PROD_CMD_PORTS; c->arg = v; return;
    }
    if (s[0] == 'U' && s[1] == 'P' && s[2] == 'D' && s[3] == 'A' && s[4] == 'T' && s[5] == 'E') {
        const char *p = prod_u_tok(s + 6, &c->arg);
        if (!p) return;
        p = prod_x_tok(p, &c->arg2);
        if (!p) return;
        p = prod_u_tok(p, &c->arg3);
        if (!p || *prod_skip(p)) return;
        c->kind = PROD_CMD_UPDATE;
        return;
    }
}

#endif
