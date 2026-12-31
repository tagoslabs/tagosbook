/* v12 (2026-12-17): USB PD SOURCE on top of v11 (pd.c protocol layer + source policy engine, pd_phy.c UCPD PHY + TIM7 tick).
 *   PDOs: Fixed 5 V 3 A and Fixed 9 V 3 A only (no PPS, no 15/20 V); all PDO flag bits 0 (no DRP, no USB comm, not unconstrained: the source is the battery).
 *   Attach / vSafe5V exactly as v11; when PS_ON is reached the PE sends Source_Capabilities (nCapsCount 50, tTypeCSendSourceCap 150 ms). No PD sink: stays at 5 V.
 *   A valid Request (object position 1..2, operating current <= 3 A) is Accepted; tSrcTransition (30 ms) after the Accept's GoodCRC the main loop ramps the TPS REF
 *   (pd.ref_step LSB every pd.step_ms ms) to 0x334 (9 V, TPS Table 7-4) or back to 0x1A4, waits for VBUS in the window (9 V: 8.4..9.8 V; 5 V: 4.5..5.5 V, 3 reads)
 *   and only then lets the PE send PS_RDY. Invalid Request -> Reject. Hard Reset (either direction) -> VBUS to vSafe0V, tSrcRecover 800 ms, the v11 attach path again.
 *   THE TPS REF CAN EXCEED 0x1A4 ONLY through tps_write() -> ref_allowed(): port state PS_PDTRANS AND pd_hv_allowed() (PE in TRANS_PWR with an Accepted
 *   9 V Request whose Accept was GoodCRC'd and tSrcTransition elapsed). Lowering a REF that was raised that way is always allowed.
 *   pd.enable (0x380) = 0 at arm time: v11 behaviour (UCPD CFG1 as v11, PHY off, no interrupt ever enabled, IOUT_LIMIT clamp 60).
 *   New port faults: 37 F_PD_VBUS (VBUS not in the window after a PD transition), 38 F_PD_ERECOV (PE asked for ErrorRecovery). RAM grows to 1216 bytes (PD blocks at 0x380).
 *   HardFault/NMI/unused IRQ: TPS1_EN/TPS2_EN (PC3/PC6) low, then loop (v11 just looped).
 * TagosBook power board, bring-up step 7a: plain USB-C source, 5 V, NO USB-PD messaging, on both ports (UCPD1/J2 and UCPD2/J3).
 * Built on tps-out v3 (all of its BQ76920 / PCHG / DSG / cold-trip / ALERT / I2C logic and the TPS55289 REF ramp + OCP handling are kept; CHG is never turned on).
 *
 * Ports (final fab files 2026-11-30, checked with netq.py):
 *   port 1: UCPD1 CC1 = PA8 (R318 0R -> U6 pin 2), CC2 = PB15 (R319 -> U6 pin 4) | TCPP02 U6 I2C1 0x34 (FLGn pin 18 -> R536 -> PB14) |
 *           TPS55289 U4 I2C1 0x74 (EN PC3) | P1_VOUT -> RS5 -> P1_ISN -> Q14+Q27 (gate = U6 pin 6, common source = U6 pin 7) -> P1_RSH -> RS7 10 mR -> P1_VBUS -> J2
 *           ADC: PB0 = ADC_IN8 = P1_VBUS (100k/12k), PA0 = ADC_IN0 = IANA1 (U6 pin 5 via R520 1k; 0.42 V per A: gain 42 V/V * RS7 10 mR)
 *   port 2: UCPD2 CC1 = PD0 (R328 -> U7 pin 2), CC2 = PD2 (R329 -> U7 pin 4) | TCPP02 U7 I2C1 0x35 (FLGn -> R537 -> PD4, U3 pin 54) |
 *           TPS55289 U5 0x75 (EN PC6) | Q15+Q28 | RS8 | P2_VBUS -> J3 | PB1 = ADC_IN9 = P2_VBUS, PA1 = ADC_IN1 = IANA2 (R521)
 * v10: power-board cooler on J18 ("FAN2 PWR") ON at 100 % from boot (final fab files 2026-11-30): FAN5V_EN = U3 pin 39 = PC7
 *   (R460 100k pull-up to V3V3; U15 TPS62933 EN is active high, DS SLUSEA4D Table 7-1) -> high; FAN2_PWM = U3 pin 48 = PC8 -> R533 100R -> FAN2_G
 *   (Q35 AO3400A low side; R532 10k pull-up to V3V3) -> high; FAN1 (J7 "FAN1 M6") FAN1_PWM = U3 pin 58 = PB4 -> R509 -> FAN1_G (R508 10k pull-up) -> low = off.
 *   Nothing switches these off later (all_off does not touch them). Pins: STM32G0B1 DS13560 Rev 6 Table 12.
 * v11: v10 bench bug: U15 VIN = PACK_P, so with FAN5V_EN = 1 from boot the fan buck loaded PACK_P during precharge (PACK_P reached only 2.28 V,
 *   cmd 3 -> F_PACK_LOW). v11: FAN5V_EN = PC7 low at boot (as v9) and in every all_off() (cmd change, cmd 0, timeout, any global fault);
 *   PC7 = 1 only right after the DSG write succeeded and stage became STG_DSG (cmd 3 after precharge, cmd 4). PC8 high and PB4 low as in v10.
 *   PACK_P: PB2 = ADC_IN10 (R406 196k / R407 39k).  I2C1 = PB8/PB9 (pull-ups from PD8).  TPS_INT = PB7 (shared U4+U5).
 *   The INA226 U14 (0x40, I2C2) is NOT used: its shunt RS3 is between PACK_P and BUS_SH_P (system path), it does not see the converter output current.
 *
 * Per-port sequence (every register write has its datasheet reference in the code; DS = TCPP02-M18 DS13787 Rev 4, RM = RM0444 Rev 6, TPS = SLVSGA9A):
 *   arm port  -> TCPP02 ID check (read only) -> UCPD source mode, Rp advertised on CC1+CC2, pull-downs of dead battery removed (RM 38.4.6, SYSCFG_CFGR1 strobe)
 *             -> TCPP02 Low power (CC switches 17 ohm, signalling only, gate driver OFF)                                       [PS_UNATT]
 *   Rd on exactly one CC (the other open or Ra) stable 150 ms (tCCDebounce 100..200 ms) -> TCPP02 Normal mode (gate still OFF); VBUS must be < 0.8 V (vSafe0V)   [PS_CHECK]
 *             v9 PS_CHECK: VBUS > 0.8 V -> TCPP02 discharge 0x58 ON ONCE and kept on (no off/on toggling); vSafe0V is passed only after VBUS stayed < 0.8 V for 20 ms in a row
 *             (the window restarts whenever VBUS goes above 0.8 V); limit 650 ms from the moment the discharge came on. The discharge stays on during the TPS ramp and is released
 *             by the very write that closes the gate (0x58 -> 0x1C, one register write, DS13787 Fig. 7: VBUSD and GDP are independent bits of register 0).
 *   TPS55289 EN, REF ramp 0.8 V -> 5 V (software, 5 LSB per step_ms), ilim code 60 = 30 mV / 10 mR = 3 A (default)                    [PS_TPS]
 *   TCPP02 GDP = 1 (gate driver on), readback of the acknowledge bit; P?_VBUS must reach 4.5 V within 300 ms                           [PS_GATE, PS_RISE]
 *   hold; monitor TPS STATUS / INT, TCPP02 reg 1 (acks) and reg 2 (OCP/OVP/OTP flags), FLGn, VBUS window 4.0 .. 5.8 V, PACK_P >= 10.5 V    [PS_ON]
 *   Rd gone for >= 15 ms -> TCPP02 gate OFF + VBUS discharge, TPS off (MODE 0x30 + EN low), wait VBUS < 0.8 V, TCPP02 back to Low power  [PS_DETACH -> PS_UNATT]
 * v7 fault classes. GLOBAL fault (BQ, cold trip, ALERT, PACK_P < 10.5 V twice in a row, unknown command/parameter, any I2C failure, TCPP02 ID/ack mismatch, failed off write,
 * TPS no-ack / FS / readback / shared INT) -> all_off(): TCPP02 gate OFF + discharge, TPS off, TCPP02 Hibernate, UCPD disabled, then DSG off. Latched until g.cmd = 0.
 * PORT fault (only the port that caused it; see port_level_fault()): VBUS not 0 after 650 ms of discharge, VBUS rise/low/high, TPS SCP/OVP/persistent OCP, TCPP02 OCP/OVP_CC/OTP flag,
 * foreign VBUS in UNATT/TPS -> USB Type-C ErrorRecovery of that port only (v8, spec R2.4 4.5.2.2.2): gate OFF + VBUS discharge to vSafe0V (<= 650 ms), TPS off, then the TCPP02 goes to Hibernate
 * (DS13787 Table 11: CC switches OFF -> the connector CC pins are open, no Rp towards the sink) for tErrorRecovery (100 / 1000 / 3000 ms for the 1st / 2nd / 3rd consecutive fault; spec minimum 25 ms),
 * then Low power again (Rp visible again = Unattached.SRC) and the sink is detected and retried by itself. 4th consecutive fault: port latched (gate off, Low power) until the sink is removed.
 * Consecutive count is reset by a real detach, by 1 s without any Rd while unattached, or by 30 s of uninterrupted PS_ON. DSG, g.fault and the other port are never touched.

 * RESET STATE: TCPP02 Hibernate (boot writes 0x08 to both, = power-on value), gate driver OFF, TPS EN low, UCPD disabled, DSG off. Nothing turns on without a mailbox command.
 * Mailbox commands: g.cmd (0x08) as in pchg-dsg (3 = precharge then DSG; 0 = all off; 8 = clear SYS_STAT);  g.tc_cmd (0xB0): 0 off | 1 port 1 | 2 port 2 | 3 both.
 * tc_cmd is accepted only after stage == DSG; written earlier it waits (tc_stage = 1). ANY all_off() (cmd change, timeout, fault) clears tc_cmd to 0: re-arm explicitly.
 * Auto-off of the whole power path after timeout_s (default 600, clamp 5..600) since the cmd was applied unless g.refresh is changed.
 */
#include <stddef.h>
#include <stdint.h>
#include "stm32g0xx.h"
#include "calc.h"
#include "pd.h"
#include "pd_phy.h"

#define MAGIC        0x12C5CA16u
#define BQ_ADDR      0x08u
#define I2C_TIMINGR  0x30420F13u
#define OVERRIDE_KEY 0xA5A5A5A5u

#define ERR_BUS_STUCK 0x1u
#define ERR_TIMEOUT   0x2u
#define ERR_BERR_ARLO 0x4u
#define ERR_NACK      0x8u
#define ERR_I2C1      0x10u  /* the failing transaction was on I2C1 (TPS / TCPP02) */

/* stage */
#define STG_OFF 0u
#define STG_CP 1u
#define STG_PCHG 2u
#define STG_WAIT_DSG 3u
#define STG_DSG 4u
#define STG_FAULT 0x80u
/* fault codes (g.fault); 1..16, 18..20 as in tps-out v3, 17 unused */
#define F_BAD_CMD 1u
#define F_SYS_STAT 2u
#define F_CHG_ON 3u
#define F_CELL_RANGE 4u
#define F_COLD 5u
#define F_ALERT 6u
#define F_I2C 7u
#define F_PACK_LOW 8u
#define F_DSG_DROPPED 9u
#define F_ADC 10u
#define F_TPS_NOACK 12u
#define F_TPS_FS 13u
#define F_TPS_READBACK 14u
#define F_TPS_STATUS 15u
#define F_TPS_INT 16u
#define F_VBUS_LIVE 18u     /* VBUS > 1.5 V while the TCPP02 gate is off (foreign source or leaking switch) */
#define F_TPS_I2C 19u
#define F_TPS_OCP 20u
#define F_TC_BAD_CMD 21u    /* tc_cmd not 0..3 */
#define F_TC_BAD_PARAM 22u  /* rp_sel not 1 or 2, or diag_opt > 7 */
#define F_TC_ID 23u         /* TCPP02 register 2 bit 7..6 != 10 (not a TCPP02 / wrong register semantics) */
#define F_TC_ACK 24u        /* TCPP02 register 1 acknowledge differs from what was written */
#define F_TC_I2C 25u        /* TCPP02 does not answer */
#define F_TC_OCP_VBUS 26u   /* reg 2 bit 1 */
#define F_TC_OCP_VCONN 27u  /* reg 2 bit 0 */
#define F_TC_OVP_CC 28u     /* reg 2 bit 4 */
#define F_TC_OTP 29u        /* reg 2 bit 3 */
#define F_TC_VBUS_NOT0 30u  /* VBUS > 0.8 V 300 ms after attach, before the switch is closed */
#define F_TC_VBUS_RISE 31u  /* VBUS did not reach 4.5 V within 300 ms after GDP = 1 */
#define F_TC_VBUS_LOW 32u   /* VBUS < 4.0 V on 3 consecutive 100 ms reads while ON */
#define F_TC_VBUS_HIGH 33u  /* VBUS > 5.8 V */
#define F_TC_PACK_SAG 34u   /* PACK_P < 10.5 V on 2 consecutive 100 ms reads while a port is armed */
#define F_TC_PACK_START 35u /* PACK_P < 10.5 V or ADC failed when arming */
#define F_TC_OFF_FAIL 36u   /* final TCPP02 off write failed (see g.off_fail mask) */
#define F_PD_VBUS 37u       /* v12: VBUS not inside the window PD_SETTLE_MS after the REF reached the PD target */
#define F_PD_ERECOV 38u     /* v12: the PD policy engine asked for Type-C ErrorRecovery (NoResponse after hard resets, DataRole error) */
/* off reasons (g.off_reason) */
#define OFF_BOOT 1u
#define OFF_CMD0 2u
#define OFF_TIMEOUT 3u
#define OFF_FAULT 4u

#define MIN_CELL_MV 2700
#define MAX_CELL_MV 4150
#define PACK_MARGIN_MV 2000 /* DSG only if PACK_P >= BAT - 2 V (unchanged) */
#define PCHG_PULSE_MS 600u
#define PACK_LOW_MV 10500
#define VBUS_ZERO_MV 800    /* vSafe0V */
#define VBUS_LIVE_MV 1500
#define VBUS_UP_MV 4500
#define VBUS_LOW_MV 4000
#define VBUS_HIGH_MV 5800
#define ATTACH_MS 150u      /* tCCDebounce 100..200 ms (USB Type-C spec, Attached.SRC) */
#define DETACH_MS 15u       /* tSRCDisconnect <= 20 ms */
#define VBUS_DISCH_MS 650u  /* PS_CHECK waits up to this long for VBUS < 0.8 V with the TCPP02 VBUS discharge on (0x58) before a port fault: Type-C R2.4 Table 4-32 tVsafe0V / tVBUSOFF max 650 ms */
#define DETACH_DISCH_MS 650u/* detach / fault shutdown: gate off + VBUS discharge for at most this long (Type-C R2.4 Table 4-32 tVBUSOFF max 650 ms, same as DS13787 Table 15 tSafe0V), then discharge off */
#define MAX_RETRY 3u        /* v8: consecutive port faults that are retried automatically; the next one latches the port */
#define OK_RESET_MS 30000u  /* v8: uninterrupted PS_ON time that clears the consecutive fault count */
#define NOCC_RESET_MS 1000u /* v8: no Rd candidate for this long in PS_UNATT clears the consecutive count (sink was removed during recovery) */
#define PFAULT_MIN_MS 500u  /* v7: minimum time a port stays in PS_PFAULT */
#define SETTLE_MS 20u       /* v9: VBUS must stay < 0.8 V this long in a row (discharge on if it was needed) before the TPS is started; the window restarts when VBUS goes above 0.8 V */
#define TS_OFF 0u
#define TS_ACK 2u
#define TS_RAMP 3u
#define TS_HOLD 4u
#define TS_STOP 5u
#define REF_5V 0x1A4u       /* TPS table, INTFB = 0.0564: 5 V (VREF 282 mV) */
#define ILIM_MAX 60u        /* 30 mV / 10 mR = 3 A */
#define ILIM_MAX_PD 100u    /* v12, only with pd.enable = 1: 50 mV / 10 mR = 5 A, so the 4.2 A TCPP02 OCP test can be run with ilim > 60 */
#define REF_9V 0x334u       /* TPS Table 7-4: 011 00110100b = 508 mV; / 0.0564 = 9.007 V (bench tps-out v3, U5: 9.14 V) */
#define VBUS_9_LO 8400      /* v12: PD 9 V transition done when VBUS is inside 8.4 .. 9.8 V on 3 reads in a row */
#define VBUS_9_HI 9800
#define VBUS_5_HI 5500      /* v12: PD 5 V transition done when VBUS is inside 4.5 .. 5.5 V on 3 reads in a row */
#define VBUS_9_LOW 7500     /* v12: ON window with a 9 V contract (3 low reads / one high read) */
#define VBUS_9_HIGH 10200
#define PD_SETTLE_MS 120u   /* v12: REF at target -> VBUS in the window within this time, else F_PD_VBUS */
#define PD_SRC_RECOVER_MS 760u  /* v12: Hard Reset: VBUS < 0.8 V for this long (tSrcRecover 0.66..1.0 s, USB PD R3.3 Table 7.x source), counted from vSafe0V; the TPS ramps meanwhile behind the open switch, PS_GATE waits */

/* port states */
#define PS_OFF 0u
#define PS_UNATT 1u
#define PS_CHECK 2u
#define PS_TPS 3u
#define PS_GATE 4u
#define PS_RISE 5u
#define PS_ON 6u
#define PS_DETACH 7u
#define PS_PFAULT 8u        /* v8: LATCHED after MAX_RETRY consecutive port faults: gate off, TPS off, TCPP02 Low power, waiting for the sink to go away */
#define PS_PDTRANS 10u      /* v12: PD voltage transition: REF ramp to the accepted voltage and VBUS window check, then PS_ON */
#define PS_HRESET 11u       /* v12: PD Hard Reset: VBUS off, tSrcRecover, then PS_CHECK (the v11 attach path) */
#define PS_ERECOV 9u        /* v8: USB Type-C ErrorRecovery: TCPP02 Hibernate (CC switches open, no Rp on the connector) for tErrorRecovery, then back to PS_UNATT */

/* TCPP02 register 0 (write) = bit7 VCONND, bit6 VBUSD, bit5 PM2, bit4 PM1, bit3 = 1 (fixed), bit2 GDP, bit1 V2, bit0 V1  (DS 6.3, Figure 7)
 * PM2 PM1: 00 Hibernate, 10 Low power, 01 Normal, 11 not used (DS Table 10/11, Figure 7). VCONN bits (V1 V2 VCONND) are NEVER set: no VCONN is provided. */
#define TC_HIB  0x08u       /* PM=00, GDP=0 (also the OCP recovery word, DS 7.5 Table 13: 0 0 PM2 PM1 1 0 0 0) */
#define TC_LOW  0x28u       /* PM2=1 PM1=0 */
#define TC_NORM 0x18u       /* PM2=0 PM1=1, GDP=0 */
#define TC_GATE 0x1Cu       /* Normal + GDP=1 */
#define TC_DIS  0x58u       /* Normal + VBUSD=1, GDP=0 (VBUS discharge only exists in Normal, DS Table 11) */

typedef struct {
    uint32_t state;        /* 0x00 PS_* */
    uint32_t vstate;       /* 0x04 UCPD_SR TYPEC_VSTATE: bits 1:0 CC1, bits 3:2 CC2; source mode: 0 vRa, 1 vRd, 2 vOPEN, 3 N/A (RM0444 Table 248) */
    uint32_t cc_sel;       /* 0x08 0 none, 1 = Rd on CC1, 2 = Rd on CC2 (attach candidate / orientation) */
    uint32_t ucpd_cr;      /* 0x0C UCPD_CR readback */
    uint32_t ucpd_sr;      /* 0x10 UCPD_SR readback */
    int32_t  vbus_raw;     /* 0x14 */
    int32_t  vbus_mv;      /* 0x18 */
    int32_t  iana_raw;     /* 0x1C */
    int32_t  iana_mv;      /* 0x20 IANA pin voltage, 0 unless the TCPP02 is in Normal mode */
    int32_t  iout_ma;      /* 0x24 VBUS current = iana_mv / 0.42 (gain 42 V/V +-7 %, RS 10 mR, ADC reference 3316 mV assumed) */
    uint32_t tc_wr;        /* 0x28 last byte written to TCPP02 register 0 */
    uint8_t  tc_r1;        /* 0x2C TCPP02 register 1 (acknowledge) last read */
    uint8_t  tc_r2;        /* 0x2D TCPP02 register 2 (ID + flags) last read */
    uint8_t  flgn;         /* 0x2E FLGn pin level, 1 = no flag */
    uint8_t  vconn_ra;     /* 0x2F 1 = Ra seen on the other CC at attach (cable wants VCONN; none is supplied) */
    uint32_t t_state_ms;   /* 0x30 ms in the current state */
    uint32_t attach_n;     /* 0x34 times PS_ON was reached */
    uint32_t detach_n;     /* 0x38 detach sequences done */
    uint32_t fault;        /* 0x3C fault code that this port caused (0 = none) */
    uint32_t tps_stage;    /* 0x40 TS_* */
    uint32_t tps_ref;      /* 0x44 REF last written */
    int32_t  tps_vout_mv;  /* 0x48 computed from REF (NOT measured) */
    uint8_t  tps_regs[8];  /* 0x4C TPS regs 0..7 last read: REF_L REF_H IOUT_LIMIT VOUT_SR VOUT_FS CDC MODE STATUS */
    uint8_t  tps_def[8];   /* 0x54 first read after EN high */
    uint32_t tps_status_or;/* 0x5C OR of STATUS reads since enable (bit7 SCP bit6 OCP bit5 OVP) */
    uint32_t tps_on_ms;    /* 0x60 ms since EN high */
    uint32_t ocp_reads;    /* 0x64 */
    uint32_t ocp_run;      /* 0x68 */
    uint32_t ocp_max_run;  /* 0x6C */
    uint32_t int_low_reads;/* 0x70 */
    uint32_t tps_i2c_err;  /* 0x74 */
    uint32_t tc_i2c_err;   /* 0x78 */
    int32_t  vbus_max_mv;  /* 0x7C since PS_GATE */
    int32_t  iout_max_ma;  /* 0x80 since PS_GATE */
    uint32_t flgn_odd;     /* 0x84 reads with FLGn low in Normal mode but no error bit in reg 2 (only counted, not a fault) */
    uint32_t rise_ms;      /* 0x88 ms from GDP = 1 to VBUS >= 4.5 V */
    uint32_t tc_wr_n;      /* 0x8C number of successful TCPP02 writes */
    uint32_t vs_seen;      /* 0x90 diagnostics: bit n set = TYPEC_VSTATE nibble value n (CC2<<2 | CC1) was read at least once since arm */
    uint32_t sr_and;       /* 0x94 diagnostics: AND of every UCPD_SR read since arm (0xFFFFFFFF until the first read) */
    uint32_t sr_or;        /* 0x98 diagnostics: OR of every UCPD_SR read since arm */
    uint32_t sr_n;         /* 0x9C diagnostics: number of UCPD_SR reads since arm */
} port_t;                  /* 0xA0 */

/* raw register dumps for diagnosis (plain reads only: UCPD_SR flags are cleared through UCPD_ICR, which is never written) */
typedef struct {
    uint32_t rcc_cr;       /* 0x00 RCC_CR (HSION bit 8, HSIRDY bit 10) */
    uint32_t rcc_apbenr1;  /* 0x04 RCC_APBENR1: UCPD1EN bit 25, UCPD2EN bit 26 */
    uint32_t rcc_apbenr2;  /* 0x08 RCC_APBENR2: SYSCFGEN bit 0 */
    uint32_t rcc_iopenr;   /* 0x0C RCC_IOPENR: GPIOAEN bit 0, GPIOBEN bit 1, GPIODEN bit 3 */
    uint32_t syscfg_cfgr1; /* 0x10 SYSCFG_CFGR1: UCPD1_STROBE bit 9, UCPD2_STROBE bit 10 */
    uint32_t ucpd_cfg1[2]; /* 0x14, 0x18 UCPD1/UCPD2 UCPD_CFGR1 (UCPDEN bit 31) */
    uint32_t ucpd_cfg2[2]; /* 0x1C, 0x20 UCPD_CFGR2 */
    uint32_t ucpd_cr[2];   /* 0x24, 0x28 UCPD_CR */
    uint32_t ucpd_imr[2];  /* 0x2C, 0x30 UCPD_IMR */
    uint32_t ucpd_sr[2];   /* 0x34, 0x38 UCPD_SR (fresh read; for a disabled UCPD this is its idle value) */
    uint32_t moder[3];     /* 0x3C GPIOA, 0x40 GPIOB, 0x44 GPIOD MODER (PA8 bits 17:16, PB15 31:30, PD0 1:0, PD2 5:4; DBCC pins PA9 19:18, PA10 21:20, PD1 3:2, PD3 7:6) */
    uint32_t pupdr[3];     /* 0x48 GPIOA, 0x4C GPIOB, 0x50 GPIOD PUPDR (same bit positions) */
    uint32_t idr[3];       /* 0x54 GPIOA, 0x58 GPIOB, 0x5C GPIOD IDR */
} diag_t;                  /* 0x60 */

/* per port snapshot taken by port_arm (v6): CC pin probe before UCPD is enabled (diag_opt bit2) and the UCPD/SYSCFG registers 20 ms after the Rp is applied.
 * Written once per arm, so it survives the later fault/off (unlike the live dg dump, which shows the state after ports_off). */
typedef struct {
    uint32_t n;            /* 0x00 number of arms of this port since boot */
    uint32_t probe_n;      /* 0x04 samples taken by the CC probe (0 = probe not run, diag_opt bit2 = 0) */
    uint32_t probe_lo[2];  /* 0x08 CC1, 0x0C CC2: samples where the pin (GPIO input, pull-up ~40 k, UCPD OFF, TCPP02 Low power) read 0, i.e. a pull-down (Rd) is there */
    uint32_t syscfg_cfgr1; /* 0x10 SYSCFG_CFGR1 20 ms after ucpd_start */
    uint32_t ucpd_cfg1;    /* 0x14 UCPD_CFGR1 at that time (UCPDEN bit 31 must be 1) */
    uint32_t ucpd_cr;      /* 0x18 UCPD_CR at that time (expected 0x0C80 / 0x0D00) */
    uint32_t ucpd_sr;      /* 0x1C UCPD_SR at that time */
} arm_t;                   /* 0x20 */

/* v7 per port counters (appended at the end of the mailbox, all existing addresses unchanged) */
typedef struct {
    uint32_t pfault_n;     /* 0x00 port-level faults of this port since boot (port shut down alone, DSG and the other port untouched) */
    uint32_t pfault_last;  /* 0x04 code of the last port-level fault (0 = none) */
    uint32_t disch_n;      /* 0x08 times PS_CHECK found VBUS > 0.8 V and switched the TCPP02 VBUS discharge on (0x58) */
    uint32_t disch_ms;     /* 0x0C last such wait: ms from discharge on until VBUS < 0.8 V (if it ended in a port fault: the 1000 ms limit) */
    uint32_t disch_max_ms; /* 0x10 longest wait of that kind */
    uint32_t vbus_chk_mv;  /* 0x14 VBUS at the last entry to PS_CHECK */
    uint32_t det_disch_ms; /* 0x18 last detach: ms from gate off + discharge on until VBUS < 0.8 V first read (timeout: total time) */
    uint32_t det_disch_to; /* 0x1C detaches where VBUS was still >= 0.8 V after 700 ms (discharge then switched off anyway) */
} ext_t;                   /* 0x20 */

/* v8 ErrorRecovery bookkeeping per port (appended after ext[]) */
typedef struct {
    uint32_t retry_n;      /* 0x00 automatic retries done: ErrorRecovery finished and the port returned to Unattached.SRC */
    uint32_t consec_n;     /* 0x04 consecutive port faults without a reset (real detach / 1 s without Rd / 30 s PS_ON) */
    uint32_t latched;      /* 0x08 1 = port latched off after more than 3 consecutive faults, cleared by a real detach */
    uint32_t last_code;    /* 0x0C code of the last port-level fault */
    uint32_t erecov_n;     /* 0x10 ErrorRecovery entries (TCPP02 Hibernate hold) since boot */
    uint32_t hold_ms;      /* 0x14 tErrorRecovery hold used by the last ErrorRecovery (100 / 1000 / 3000) */
    uint32_t latch_n;      /* 0x18 times the port was latched since boot */
    uint32_t fault_disch_ms;/* 0x1C last port fault: ms until VBUS < 0.8 V first read (0xFFFFFFFF = not reached within 650 ms) */
} ext2_t;                  /* 0x20 */

/* v9 PS_CHECK diagnostics per port (appended after ext2[]) */
typedef struct {
    uint32_t chk_wr_last;  /* 0x00 TCPP02 register-0 writes done in the last PS_CHECK (clean attach 1 = Normal; with discharge 2 = Normal + 0x58) */
    uint32_t chk_wr_max;   /* 0x04 largest chk_wr_last since boot (v8 toggled the discharge ~155 times; now it must stay <= 2) */
    uint32_t dis_on_n;     /* 0x08 times the discharge 0x58 was switched on in PS_CHECK (at most once per CHECK) */
    uint32_t win_rst_n;    /* 0x0C times the 20 ms vSafe0V window was restarted because VBUS went back above 0.8 V */
    uint32_t pass_ms;      /* 0x10 ms from CHECK entry to the vSafe0V pass in the last CHECK that passed */
    uint32_t dis_pass_ms;  /* 0x14 ms from discharge on to the pass in the last CHECK that passed with the discharge (0 = no discharge was needed) */
    uint32_t gate_rel_n;   /* 0x18 gate steps that released a running discharge (0x58 -> 0x1C in one write) */
    uint32_t gate_vbus_mv; /* 0x1C VBUS read right before the last gate write (should be < 800 with the discharge on) */
} ext3_t;                  /* 0x20 */

typedef struct {
    uint32_t enable;      /* 0x380 WRITE: 1 (default) = USB PD source on ports armed afterwards; 0 = exactly v11 (Type-C 5 V, no PD, no interrupts) */
    uint32_t rev;         /* 0x384 WRITE: 3 (default) = PD 3.x headers; 2 = PD 2.0 */
    uint32_t max_mv;      /* 0x388 WRITE: 9000 (default) = PDOs 5 V + 9 V; 5000 = only the 5 V PDO */
    uint32_t step_ms;     /* 0x38C WRITE: ms between REF steps of a PD transition, default 2, clamp 1..20 */
    uint32_t ref_step;    /* 0x390 WRITE: REF LSB per step (1 LSB = 10 mV at VOUT), default 20, clamp 1..40 */
    uint32_t hr_max;      /* 0x394 WRITE: hard resets per attach before PD gives up (port stays at 5 V, PE Disabled), default 5, clamp 1..20 */
    uint32_t active;      /* 0x398 bit p = PD running on port p+1 (latched when the port was armed) */
    uint32_t isr_ucpd;    /* 0x39C UCPD interrupts */
    uint32_t isr_tim;     /* 0x3A0 TIM7 ticks (10 kHz) */
    uint32_t rx_err;      /* 0x3A4 received frames dropped by the PHY (RXERR / overrun / not SOP) */
    uint32_t ovr_und;     /* 0x3A8 b15..0 RXOVR, b31..16 TXUND */
    uint32_t gcrc_tx;     /* 0x3AC GoodCRC sent */
    uint32_t hv_writes[2];/* 0x3B0 REF writes above 0x1A4 per port */
    uint32_t hfault;      /* 0x3B8 incremented by the HardFault handler (TPS EN low) */
    uint32_t drop;        /* 0x3BC PHY events dropped (ring full) */
} pdcfg_t;                /* 0x40 */
typedef struct {
    uint32_t pe_state;    /* +0x00 PE_* (pd.h) */
    uint32_t info;        /* +0x04 b7..0 spec revision field in use (1 = 2.0, 2 = 3.x), b15..8 contract object position, b16 explicit contract, b31..24 PDOs offered */
    uint32_t contract_mv; /* +0x08 explicit contract voltage, 0 = none */
    uint32_t vbus_mv;     /* +0x0C voltage the main loop drives now (5000 / 9000) */
    uint32_t rdo_last;    /* +0x10 last Request data object */
    uint32_t counters;    /* +0x14 b7..0 CapsCounter, b15..8 HardResetCounter, b23..16 hard resets this attach, b26..24 tx MessageID, b31..28 last rx MessageID (0xF none) */
    uint32_t hdrs;        /* +0x18 b15..0 last rx header, b31..16 last tx header */
    uint32_t trans_ms;    /* +0x1C last transition: ms from the power request to VBUS in the window */
    uint32_t vbus_done_mv;/* +0x20 VBUS read when the last transition finished */
    uint32_t trans_n;     /* +0x24 transitions finished */
    uint32_t st[22];      /* +0x28 pd_stats_t: rx rx_bad dup tx tx_ok tx_fail retry tx_disc gcrc_stray caps req accept reject psrdy notsup sr_tx sr_rx hr_tx hr_rx erecov ignored err */
} pdport_t;               /* 0x80 */

typedef struct {
    uint32_t magic;       /* 0x00 */
    uint32_t version;     /* 0x04 = 11 */
    uint32_t cmd;         /* 0x08 WRITE: command word, boot value 0 */
    uint32_t refresh;     /* 0x0C WRITE: change it to restart the auto-off timer */
    uint32_t timeout_s;   /* 0x10 WRITE: auto-off seconds, default 600, clamped 5..600 */
    uint32_t override;    /* 0x14 WRITE: 0xA5A5A5A5 = skip the PACK_P-vs-BAT interlock for DSG only (the 10.5 V rule is never skipped) */
    uint32_t pass_count;  /* 0x18 */
    uint32_t stage;       /* 0x1C STG_* */
    uint32_t fault;       /* 0x20 F_* latched until cmd 0 */
    uint32_t pchg_phase;  /* 0x24 */
    uint32_t t_on_s;      /* 0x28 */
    uint32_t gpio_in;     /* 0x2C bit0 PF1=NET_32 (0 = cold trip), bit1 PD9=NET_26 (0 = ALERT asserted), bit2 PB7 TPS_INT */
    uint32_t gpio_out;    /* 0x30 bit0 PCHG_EN bit1 CP_EN bit2 FAN5V_EN bit3 TPS1_EN bit4 TPS2_EN bit5 SYS_EN bit6 CHG_CE_MCU bit7 dsg_wanted */
    uint32_t errors;      /* 0x34 sticky I2C ERR_* */
    uint32_t fail_passes; /* 0x38 */
    uint32_t pchg_count;  /* 0x3C */
    uint32_t off_reason;  /* 0x40 */
    uint32_t uptime_s;    /* 0x44 */
    uint32_t off_fail;    /* 0x48 bit p = the last TCPP02 off write of port p+1 FAILED (gate state unknown) */
    uint32_t fault_port;  /* 0x4C 0 = none / global, 1 or 2 = port that raised g.fault */
    uint8_t  raw_a[12];   /* 0x50 */
    uint8_t  raw_vc[10];  /* 0x5C */
    uint8_t  raw_bat[2];  /* 0x66 */
    uint8_t  adcgain1;    /* 0x68 */
    uint8_t  adcoffset;   /* 0x69 */
    uint8_t  adcgain2;    /* 0x6A */
    uint8_t  pad;         /* 0x6B */
    int32_t  gain_uv;     /* 0x6C */
    int32_t  offset_mv;   /* 0x70 */
    int32_t  vc_mv[5];    /* 0x74 */
    int32_t  bat_mv_n5;   /* 0x88 */
    int32_t  bat_mv_n4;   /* 0x8C */
    int32_t  sum_vc_mv;   /* 0x90 */
    int32_t  min_cell_mv; /* 0x94 */
    int32_t  max_cell_mv; /* 0x98 */
    int32_t  pack_adc_raw;/* 0x9C */
    int32_t  pack_mv;     /* 0xA0 */
    int32_t  uv_thr_mv;   /* 0xA4 */
    int32_t  ov_thr_mv;   /* 0xA8 */
    int32_t  pack_max_mv; /* 0xAC */
    uint32_t tc_cmd;      /* 0xB0 WRITE: 0 off | 1 port 1 | 2 port 2 | 3 both. Anything else = fault, everything off */
    uint32_t step_ms;     /* 0xB4 WRITE: ms per 5-LSB REF step (~50 mV), default 5, clamp 2..100 */
    uint32_t ilim;        /* 0xB8 WRITE: IOUT_LIMIT code (x 0.5 mV across 10 mR = x 50 mA), default 60 = 3 A, clamp 1..60 */
    uint32_t ocp_delay;   /* 0xBC WRITE: 0..3 = VOUT_SR[5:4] OCP_DELAY, default 0 (invalid -> 0) */
    uint32_t ocp_fatal_n; /* 0xC0 WRITE: TPS OCP flag fatal after this many consecutive 100 ms reads, default 5, clamp 2..50 */
    uint32_t rp_sel;      /* 0xC4 WRITE: 1 = Rp default USB (80 uA), 2 = Rp 1.5 A (180 uA); default 1; other values -> fault at arm */
    uint32_t tc_applied;  /* 0xC8 bit0 port 1 armed, bit1 port 2 armed */
    uint32_t tc_stage;    /* 0xCC 0 idle, 1 tc_cmd waiting for stage DSG, 2 at least one port armed */
    int32_t  pack_min_mv; /* 0xD0 min PACK_P (ADC) since a port was armed */
    uint32_t tps_int;     /* 0xD4 PB7 now (1 = no fault) */
    uint32_t pack_low_run;/* 0xD8 consecutive 100 ms reads with PACK_P < 10.5 V */
    uint32_t diag_opt;    /* 0xDC WRITE (diagnostics, default 0, write BEFORE arming): bit0 = TCPP02 Normal (0x18, gate OFF) instead of Low power (0x28) while no cable is attached; bit1 = drive the UCPD DBCC pins of the armed port low (port 1 PA9+PA10, port 2 PD1+PD3) as RM0444 38.4.6 requires for source-only use. bit2 (v6) = CC probe at arm: before UCPD is enabled, read the four CC pins as GPIO inputs with pull-up (as the cctest firmware) and store the result in arm[p]. Values > 7 -> fault 22 at arm */
    port_t   port[2];     /* 0xE0 port 1 (UCPD1/U6/U4/J2), 0x180 port 2 (UCPD2/U7/U5/J3) */
    diag_t   dg;          /* 0x220 raw register dumps, refreshed every 100 ms, always (also with both ports off) */
    arm_t    arm[2];      /* 0x280 (v6) snapshot of the last arm of port 1 / port 2 (0x2A0) */
    ext_t    ext[2];      /* 0x2C0 (v7) port 1 / port 2 (0x2E0) */
    ext2_t   ext2[2];     /* 0x300 (v8) port 1 / port 2 (0x320) */
    ext3_t   ext3[2];     /* 0x340 (v9) port 1 / port 2 (0x360) */
    pdcfg_t  pd;          /* 0x380 (v12) PD configuration (WRITE fields) and PHY counters */
    pdport_t pdp[2];      /* 0x3C0 (v12) port 1 / port 2 (0x440) PD state snapshot, refreshed every main loop pass */
} pd_state_t;             /* 1216 bytes */

_Static_assert(sizeof(port_t) == 0xA0, "port_t");
_Static_assert(sizeof(diag_t) == 0x60, "diag_t");
_Static_assert(sizeof(arm_t) == 0x20, "arm_t");
_Static_assert(sizeof(ext_t) == 0x20, "ext_t");
_Static_assert(sizeof(ext2_t) == 0x20, "ext2_t");
_Static_assert(sizeof(ext3_t) == 0x20, "ext3_t");
_Static_assert(sizeof(pd_state_t) == 1216, "size");
_Static_assert(offsetof(pd_state_t, pd) == 0x380, "pd");
_Static_assert(offsetof(pd_state_t, pdp) == 0x3C0, "pdp");
_Static_assert(sizeof(pdport_t) == 0x80, "pdport_t");
_Static_assert(sizeof(pd_stats_t) == 88, "pd_stats_t");
_Static_assert(offsetof(pd_state_t, ext3) == 0x340, "ext3");
_Static_assert(offsetof(pd_state_t, ext2) == 0x300, "ext2");
_Static_assert(offsetof(pd_state_t, ext) == 0x2C0, "ext");
_Static_assert(offsetof(pd_state_t, cmd) == 0x08, "cmd");
_Static_assert(offsetof(pd_state_t, arm) == 0x280, "arm");
_Static_assert(offsetof(pd_state_t, diag_opt) == 0xDC, "diag_opt");
_Static_assert(offsetof(pd_state_t, dg) == 0x220, "dg");
_Static_assert(offsetof(pd_state_t, tc_cmd) == 0xB0, "tc_cmd");
_Static_assert(offsetof(pd_state_t, rp_sel) == 0xC4, "rp_sel");
_Static_assert(offsetof(pd_state_t, port) == 0xE0, "port");
_Static_assert(offsetof(port_t, tps_regs) == 0x4C, "tps_regs");
_Static_assert(offsetof(port_t, vs_seen) == 0x90, "vs_seen");
_Static_assert(offsetof(pd_state_t, raw_a) == 0x50, "raw_a");
_Static_assert(offsetof(pd_state_t, gain_uv) == 0x6C, "gain");
_Static_assert(offsetof(pd_state_t, vc_mv) == 0x74, "vc");
_Static_assert(offsetof(pd_state_t, pack_mv) == 0xA0, "pack");

__attribute__((section(".pd_state"), used)) volatile pd_state_t g;
/* v12 PD glue state */
static uint8_t pd_act[2], pd_ever, pd_hr_wait[2], pd_low_run[2];
static uint32_t ts_cur_ref[2];
static uint32_t pd_cur_mv[2] = {5000u, 5000u}, pd_tgt_mv[2], pd_tgt_ref[2], pd_pwr_seen[2], pd_hr_seen[2], pd_t0[2], pd_last_step[2], pd_settle_t0[2], pd_ok_run[2], pd_hr_t0[2];
static uint32_t ilim_max(void) { return (g.pd.enable == 1u) ? ILIM_MAX_PD : ILIM_MAX; }
static int pd_hv_gate(uint32_t p);
static int ref_allowed(uint32_t p, uint32_t ref);

/* ---- time: free running SysTick -> ms ---- */
static uint32_t now_ms, acc_cyc, last_val;
static void time_update(void)
{
    uint32_t cur = SysTick->VAL;
    uint32_t d = (last_val - cur) & 0xFFFFFFu;
    last_val = cur;
    acc_cyc += d;
    while (acc_cyc >= 16000u) { acc_cyc -= 16000u; now_ms++; }
}
static void time_init(void)
{
    SysTick->LOAD = 0xFFFFFFu;
    SysTick->VAL = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_ENABLE_Msk;
    last_val = SysTick->VAL;
}
static void delay_ms(uint32_t ms)
{
    time_update();
    uint32_t end = now_ms + ms;
    while ((int32_t)(now_ms - end) < 0) time_update();
}

/* ---- gpio ---- */
static void gpio_mode(GPIO_TypeDef *p, uint32_t pin, uint32_t mode)
{
    p->MODER = (p->MODER & ~(3u << (pin * 2u))) | (mode << (pin * 2u));
}
static void out_low(GPIO_TypeDef *p, uint32_t pin)
{
    p->BSRR = 1u << (pin + 16u);
    gpio_mode(p, pin, 1u);
}
static void pin_set(GPIO_TypeDef *p, uint32_t pin, int v)
{
    p->BSRR = v ? (1u << pin) : (1u << (pin + 16u));
}
#define PCHG_EN(v)  pin_set(GPIOC, 9, (v))
#define CP_EN(v)    pin_set(GPIOC, 10, (v))

static void gpio_af6_od(GPIO_TypeDef *p, uint32_t pin)
{
    p->OTYPER |= 1u << pin;
    p->PUPDR &= ~(3u << (pin * 2u));
    uint32_t sh = (pin - 8u) * 4u;
    p->AFR[1] = (p->AFR[1] & ~(0xFu << sh)) | (6u << sh);
    gpio_mode(p, pin, 2u);
}

static void clock_init(void)
{
    RCC->CR |= RCC_CR_HSION;
    while (!(RCC->CR & RCC_CR_HSIRDY)) {}
    RCC->CR &= ~RCC_CR_HSIDIV;
    RCC->CFGR = 0;
    while (RCC->CFGR & RCC_CFGR_SWS) {}
    RCC->IOPENR |= RCC_IOPENR_GPIOAEN | RCC_IOPENR_GPIOBEN | RCC_IOPENR_GPIOCEN | RCC_IOPENR_GPIODEN | RCC_IOPENR_GPIOFEN;
    /* RM 5.4.x: UCPD1EN (APBENR1 bit 25), UCPD2EN (bit 26) and SYSCFGEN (APBENR2 bit 0) only give register access; UCPD stays disabled (UCPDEN = 0) until a port is armed */
    RCC->APBENR1 |= RCC_APBENR1_I2C1EN | RCC_APBENR1_I2C2EN | RCC_APBENR1_UCPD1EN | RCC_APBENR1_UCPD2EN;
    RCC->APBENR2 |= RCC_APBENR2_SYSCFGEN;
    (void)RCC->APBENR1;
}

/* every control output = defined LOW (all have pull-downs on the board anyway) */
static void outputs_init(void)
{
    out_low(GPIOC, 9);   /* PCHG_EN */
    out_low(GPIOC, 10);  /* CP_EN */
    /* v10: power-board cooler J18 ON at 100 % from boot. FAN5V_EN active high (U15 EN, R460 100k to V3V3); FAN2_G pulled up by R532,
     * so PC8 high = Q35 on; FAN1_G pulled up by R508, so PB4 must be driven low to keep FAN1 (J7) off. */
    out_low(GPIOC, 7);   /* v11: FAN5V_EN = PC7 low at boot (as v9); set high only when DSG is on (run_stage) */
    GPIOC->BSRR = 1u << 8;   /* FAN2_PWM = PC8 high (Q35 on = J18 cooler 100 %) */
    gpio_mode(GPIOC, 8, 1u);
    out_low(GPIOB, 4);       /* FAN1_PWM = PB4 low (J7 FAN1 off) */
    out_low(GPIOC, 3);   /* TPS1_EN */
    out_low(GPIOC, 6);   /* TPS2_EN */
    out_low(GPIOD, 1);   /* SYS_EN_MCU */
    out_low(GPIOC, 0);   /* CHG_CE_MCU */
    gpio_mode(GPIOF, 1, 0u); /* PF1 = NET_32 cold trip input */
    gpio_mode(GPIOD, 9, 0u); /* PD9 = NET_26 inverted ALERT input */
    gpio_mode(GPIOB, 7, 0u); /* PB7 = TPS_INT input */
    gpio_mode(GPIOB, 14, 0u); /* PB14 = FLGN1 input (R536 10k pull-up) */
    gpio_mode(GPIOD, 4, 0u);  /* PD4 = FLGN2 input (R537 10k pull-up) */
    GPIOD->BSRR = 1u << 8;   /* PD8 = I2C1_PU high */
    gpio_mode(GPIOD, 8, 1u);
}

/* ---- I2C1 (TPS) / I2C2 (BQ76920): one driver, "cur" selects the bus ---- */
static I2C_TypeDef *cur;
static void i2c_enable(void)
{
    cur->CR1 &= ~I2C_CR1_PE;
    while (cur->CR1 & I2C_CR1_PE) {}
    cur->TIMINGR = I2C_TIMINGR;
    cur->CR1 |= I2C_CR1_PE;
}
#define TMO 300000u
static int wait_flag(uint32_t mask)
{
    uint32_t t = TMO;
    for (;;) {
        time_update();
        uint32_t isr = cur->ISR;
        if (isr & mask) return 1;
        if (isr & I2C_ISR_NACKF) {
            g.errors |= ERR_NACK;
            cur->ICR = I2C_ICR_NACKCF;
            cur->CR2 |= I2C_CR2_STOP;
            uint32_t t2 = TMO;
            while (!(cur->ISR & I2C_ISR_STOPF) && --t2) {}
            cur->ICR = I2C_ICR_STOPCF;
            return 0;
        }
        if (isr & (I2C_ISR_BERR | I2C_ISR_ARLO)) {
            g.errors |= ERR_BERR_ARLO;
            cur->ICR = I2C_ICR_BERRCF | I2C_ICR_ARLOCF;
            i2c_enable();
            return 0;
        }
        if (!--t) { g.errors |= ERR_TIMEOUT; i2c_enable(); return 0; }
    }
}
static int bus_ready(void)
{
    uint32_t t = TMO;
    while ((cur->ISR & I2C_ISR_BUSY) && --t) {}
    if (!t) { g.errors |= ERR_BUS_STUCK; i2c_enable(); return 0; }
    cur->ICR = I2C_ICR_NACKCF | I2C_ICR_STOPCF | I2C_ICR_BERRCF | I2C_ICR_ARLOCF;
    return 1;
}
static int i2c_read(uint8_t addr, uint8_t reg, uint8_t *dst, uint32_t n)
{
    if (!bus_ready()) return 0;
    cur->CR2 = ((uint32_t)addr << 1) | (1u << I2C_CR2_NBYTES_Pos) | I2C_CR2_START;
    if (!wait_flag(I2C_ISR_TXIS)) return 0;
    cur->TXDR = reg;
    if (!wait_flag(I2C_ISR_TC)) return 0;
    cur->CR2 = ((uint32_t)addr << 1) | I2C_CR2_RD_WRN | (n << I2C_CR2_NBYTES_Pos) | I2C_CR2_AUTOEND | I2C_CR2_START;
    for (uint32_t i = 0; i < n; i++) {
        if (!wait_flag(I2C_ISR_RXNE)) return 0;
        dst[i] = (uint8_t)cur->RXDR;
    }
    if (!wait_flag(I2C_ISR_STOPF)) return 0;
    cur->ICR = I2C_ICR_STOPCF;
    return 1;
}
static int i2c_writen(uint8_t addr, uint8_t reg, const uint8_t *src, uint32_t n)
{
    if (!bus_ready()) return 0;
    cur->CR2 = ((uint32_t)addr << 1) | ((n + 1u) << I2C_CR2_NBYTES_Pos) | I2C_CR2_AUTOEND | I2C_CR2_START;
    if (!wait_flag(I2C_ISR_TXIS)) return 0;
    cur->TXDR = reg;
    for (uint32_t i = 0; i < n; i++) {
        if (!wait_flag(I2C_ISR_TXIS)) return 0;
        cur->TXDR = src[i];
    }
    if (!wait_flag(I2C_ISR_STOPF)) return 0;
    cur->ICR = I2C_ICR_STOPCF;
    return 1;
}
static int bq_read(uint8_t reg, uint8_t *dst, uint32_t n)
{
    cur = I2C2;
    return i2c_read(BQ_ADDR, reg, dst, n);
}
/* Whitelisted writes ONLY:
 *   0x00 SYS_STAT (write-1-to-clear, bits 5:0 only)
 *   0x04 SYS_CTRL1 (ADC_EN / TEMP_SEL only, SHUT bits 0)
 *   0x05 SYS_CTRL2 only 0x00 (all off) or 0x02 (DSG_ON). CHG_ON (bit 0) is NEVER written as 1. */
static int bq_write(uint8_t reg, uint8_t val)
{
    if (reg == 0x00) val &= 0x3Fu;
    else if (reg == 0x04) { if (val & ~0x18u) return 0; }
    else if (reg == 0x05) { if (val != 0x00u && val != 0x02u) return 0; }
    else return 0;
    cur = I2C2;
    return i2c_writen(BQ_ADDR, reg, &val, 1);
}


/* TPS55289 / TCPP02 access on I2C1. Whitelists: TPS only 0x74/0x75 (REF <= 5 V, IOUT_LIMIT 1..60, VOUT_SR OCP_DELAY bits, MODE 0x20/0xA0/0x30),
 * TCPP02 only 0x34/0x35 register 0 with the five bytes TC_HIB/TC_LOW/TC_NORM/TC_GATE/TC_DIS (VCONN bits never set), reads of registers 1 and 2. */
static int tps_read(uint32_t p, uint8_t reg, uint8_t *dst, uint32_t n)
{
    cur = I2C1;
    int ok = i2c_read(p ? 0x75u : 0x74u, reg, dst, n);
    if (!ok) { g.errors |= ERR_I2C1; g.port[p].tps_i2c_err++; }
    return ok;
}
/* TPS SLVSGA9A register map: 0x00/0x01 REF (11 bit), 0x02 IOUT_LIMIT (bit7 enable, bits 6:0 x 0.5 mV), 0x03 VOUT_SR (bits 5:4 OCP_DELAY), 0x06 MODE (bit7 OE, bit4 DISCHG, bit1 FPWM) */
static int tps_write(uint32_t p, uint8_t reg, const uint8_t *d, uint32_t n)
{
    if (reg == 0x00u) { if (n != 2u || d[1] > 7u || !ref_allowed(p, (uint32_t)(d[0] | (d[1] << 8)))) return 0; }   /* v12: <= 5 V always; up to 9 V only via the PD gate */
    else if (n != 1u) return 0;
    else if (reg == 0x02u) { if (!(d[0] & 0x80u) || (d[0] & 0x7Fu) < 1u || (d[0] & 0x7Fu) > ilim_max()) return 0; }
    else if (reg == 0x03u) { if (d[0] & ~0x30u) return 0; }
    else if (reg == 0x06u) { if (d[0] != 0x20u && d[0] != 0xA0u && d[0] != 0x30u) return 0; }
    else return 0;
    cur = I2C1;
    int ok = i2c_writen(p ? 0x75u : 0x74u, reg, d, n);
    if (!ok) { g.errors |= ERR_I2C1; g.port[p].tps_i2c_err++; }
    return ok;
}
/* TCPP02 (DS 6.3, Figure 7): there are three registers addressed by the first byte after the I2C address: 0 = write, 1 = read acknowledge, 2 = read ID/flags. */
static int tcpp_write(uint32_t p, uint8_t v)
{
    if (v != TC_HIB && v != TC_LOW && v != TC_NORM && v != TC_GATE && v != TC_DIS) return 0;
    cur = I2C1;
    int ok = i2c_writen(p ? 0x35u : 0x34u, 0x00u, &v, 1);
    if (ok) { g.port[p].tc_wr = v; g.port[p].tc_wr_n++; }
    else { g.errors |= ERR_I2C1; g.port[p].tc_i2c_err++; }
    return ok;
}
static int tcpp_read(uint32_t p, uint8_t reg, uint8_t *dst)
{
    if (reg != 1u && reg != 2u) return 0;
    cur = I2C1;
    int ok = i2c_read(p ? 0x35u : 0x34u, reg, dst, 1);
    if (!ok) { g.errors |= ERR_I2C1; g.port[p].tc_i2c_err++; }
    return ok;
}
/* write + verify: register 1 acknowledge bits 7,5,4,2,1,0 must equal the written bits (bit 3 = "0 at start-up else acknowledge", bit 6 VBUSD ack ignored) */
static uint32_t tcpp_set(uint32_t p, uint8_t v)
{
    if (!tcpp_write(p, v)) return F_TC_I2C;
    uint8_t r1 = 0;
    for (int i = 0; i < 4; i++) {
        delay_ms(i ? 5u : 3u);
        if (!tcpp_read(p, 1, &r1)) return F_TC_I2C;
        g.port[p].tc_r1 = r1;
        if ((r1 & 0xB7u) == (v & 0xB7u)) return 0;
    }
    return F_TC_ACK;
}
/* off path: 3 attempts; the failure is remembered in g.off_fail (gate state unknown) */
static int off_write(uint32_t p, uint8_t v)
{
    for (int i = 0; i < 3; i++) {
        if (tcpp_write(p, v)) { g.off_fail &= ~(1u << p); return 1; }
        delay_ms(3);
    }
    g.off_fail |= 1u << p;
    return 0;
}

/* ---- ADC: ascending channel scan 0 (PA0 IANA1), 1 (PA1 IANA2), 8 (PB0 VBUS1), 9 (PB1 VBUS2), 10 (PB2 PACK) ---- */
static int adc_ok;
static void adc_init(void)
{
    RCC->APBENR2 |= RCC_APBENR2_ADCEN;
    (void)RCC->APBENR2;
    gpio_mode(GPIOA, 0, 3u); gpio_mode(GPIOA, 1, 3u);   /* analog (reset state, set explicitly) */
    ADC1->CR = ADC_CR_ADVREGEN;
    delay_ms(2);
    ADC1->CR |= ADC_CR_ADCAL;
    uint32_t t = TMO;
    while ((ADC1->CR & ADC_CR_ADCAL) && --t) { time_update(); }
    if (!t) { adc_ok = 0; return; }
    ADC1->CFGR1 = 0;
    ADC1->CFGR2 = 0;
    ADC1->SMPR = 7u;                 /* SMP1 = 160.5 cycles */
    ADC1->CHSELR = ADC_CHSELR_CHSEL0 | ADC_CHSELR_CHSEL1 | ADC_CHSELR_CHSEL8 | ADC_CHSELR_CHSEL9 | ADC_CHSELR_CHSEL10;
    ADC1->ISR = 0xFFFFFFFFu;
    ADC1->CR |= ADC_CR_ADEN;
    t = TMO;
    while (!(ADC1->ISR & ADC_ISR_ADRDY) && --t) { time_update(); }
    adc_ok = t ? 1 : 0;
}
static void adc_scan(int32_t out[5])
{
    for (int i = 0; i < 5; i++) out[i] = -1;
    if (!adc_ok) return;
    ADC1->ISR = ADC_ISR_EOC | ADC_ISR_EOS | ADC_ISR_OVR;
    ADC1->CR |= ADC_CR_ADSTART;
    for (int i = 0; i < 5; i++) {
        uint32_t t = TMO;
        while (!(ADC1->ISR & ADC_ISR_EOC) && --t) { time_update(); }
        if (!t) return;
        out[i] = (int32_t)(ADC1->DR & 0xFFFu);
    }
}

/* ---- state ---- */
static uint32_t applied_cmd, cmd_start_ms, last_refresh, pchg_start_ms, pchg_end_ms, dsg_set_ms;
static int dsg_wanted, i2c_fail_run;
static uint32_t ts_state[2], ts_last_step[2], ts_en_ms[2], ts_fail_run[2], ts_sr[2], ts_int_run[2], ts_hold_ms[2], ts_last_mon[2];
static uint32_t st_since[2], deb_since[2], det_since[2], gate_ms[2], tc_fail[2], vlow_run[2], last_slow[2];
static uint8_t deb_pend[2], det_pend[2], ucpd_on[2], dis_run[2], pf_gone[2];
static uint32_t dis_t0[2], chk_settle[2], vb0_ms[2], nc_since[2], on_since[2], chk_t0[2], chk_wr0[2];   /* chk_settle = start of the 20 ms vSafe0V window (v9) */
static uint8_t nc_run[2], chk_win_run[2];

static void ports_off(uint32_t mask, uint32_t wait_ms);
static void pd_port_stop(uint32_t p);
static void read_pack(void);

static void hw_off(void)
{
    PCHG_EN(0);
    CP_EN(0);
}
static void dsg_off(void)
{
    dsg_wanted = 0;
    (void)bq_write(0x05, 0x00);
}
/* every exit path: ports first (TCPP02 gate off + discharge, TPS off, TCPP02 Hibernate, UCPD off), then the DSG path */
static void all_off(uint32_t reason)
{
    g.tc_cmd = 0;
    g.tc_stage = 0;
    ports_off(3u, reason == OFF_FAULT ? 150u : 300u);
    hw_off();
    GPIOC->BSRR = 1u << (7u + 16u);   /* v11: FAN5V_EN = PC7 low: fan buck off whenever the DSG path is switched off */
    dsg_off();
    g.stage = STG_OFF;
    g.pchg_phase = 0;
    g.off_reason = reason;
}
static void enter_fault(uint32_t code)
{
    all_off(OFF_FAULT);
    g.fault = code;
    g.stage = STG_FAULT;
}
static void global_port_fault(uint32_t p, uint32_t code)
{
    enter_fault(code);
    g.fault_port = p + 1u;
    g.port[p].fault = code;
}
static void enter_port_fault(uint32_t p, uint32_t code);   /* v7: port-level or global, defined after the port helpers */

static int do_pass(void)
{
    uint8_t a[12], vc[10], bat[2], g1, off, g2;
    if (!bq_read(0x00, a, 12)) return 0;
    if (!(a[4] & 0x10u)) {            /* ADC_EN missing: set it, keep TEMP_SEL */
        if (!bq_write(0x04, (uint8_t)((a[4] & 0x08u) | 0x10u))) return 0;
    }
    if (!bq_read(0x0C, vc, 10)) return 0;
    if (!bq_read(0x2A, bat, 2)) return 0;
    if (!bq_read(0x50, &g1, 1)) return 0;
    if (!bq_read(0x51, &off, 1)) return 0;
    if (!bq_read(0x59, &g2, 1)) return 0;
    for (int i = 0; i < 12; i++) g.raw_a[i] = a[i];
    for (int i = 0; i < 10; i++) g.raw_vc[i] = vc[i];
    g.raw_bat[0] = bat[0]; g.raw_bat[1] = bat[1];
    g.adcgain1 = g1; g.adcoffset = off; g.adcgain2 = g2;
    int32_t gain = bq_gain_uv(g1, g2), o = bq_offset_mv(off), sum = 0;
    g.gain_uv = gain; g.offset_mv = o;
    int32_t mn = 0x7FFFFFFF, mx = -0x7FFFFFFF;
    for (int i = 0; i < 5; i++) {
        int32_t v = bq_cell_mv(vc[2 * i], vc[2 * i + 1], gain, o);
        g.vc_mv[i] = v; sum += v;
        if (i != 3) { if (v < mn) mn = v; if (v > mx) mx = v; }
    }
    g.sum_vc_mv = sum; g.min_cell_mv = mn; g.max_cell_mv = mx;
    g.bat_mv_n5 = bq_bat_mv(bat[0], bat[1], gain, o, 5);
    g.bat_mv_n4 = bq_bat_mv(bat[0], bat[1], gain, o, 4);
    g.uv_thr_mv = ((int32_t)(0x1000u | ((uint32_t)a[10] << 4)) * gain + 500) / 1000 + o;
    g.ov_thr_mv = ((int32_t)(0x2000u | ((uint32_t)a[9] << 4) | 0x8u) * gain + 500) / 1000 + o;
    return 1;
}


static int pack_ok(void)
{
    if (g.override == OVERRIDE_KEY) return 1;
    if (g.pack_adc_raw < 0) return 0;
    return g.pack_mv + PACK_MARGIN_MV >= g.bat_mv_n5;
}



static void read_pack(void)
{
    int32_t sc[5];
    adc_scan(sc);
    for (uint32_t p = 0; p < 2u; p++) {
        volatile port_t *q = &g.port[p];
        int32_t v = sc[2u + p], ia = sc[p];
        q->vbus_raw = v;
        q->vbus_mv = (v < 0) ? 0 : (int32_t)(((uint32_t)v * 371392u) / 49140u);   /* *3316/4095*(100+12)/12 (R411/R412 100k, R421/R422 12k) */
        q->iana_raw = ia;
        /* IANA is valid only in Normal mode (DS 7.4); 0.42 V/A = gain 42 V/V * 10 mR */
        q->iana_mv = (ia < 0 || !(q->tc_wr & 0x10u)) ? 0 : (int32_t)(((uint32_t)ia * 3316u) / 4095u);
        q->iout_ma = (q->iana_mv * 50) / 21;
    }
    int32_t raw = sc[4];
    g.pack_adc_raw = raw;
    g.pack_mv = (raw < 0) ? 0 : (int32_t)(((uint32_t)raw * 779260u) / 159705u); /* *3316/4095*(196+39)/39 */
    if (g.pack_mv > g.pack_max_mv) g.pack_max_mv = g.pack_mv;
}

static void gpio_status(void)
{
    uint32_t in = 0, out = 0;
    in |= (GPIOF->IDR >> 1) & 1u;
    in |= ((GPIOD->IDR >> 9) & 1u) << 1;
    out |= (GPIOC->ODR >> 9) & 1u;
    out |= ((GPIOC->ODR >> 10) & 1u) << 1;
    out |= ((GPIOC->ODR >> 7) & 1u) << 2;
    out |= ((GPIOC->ODR >> 3) & 1u) << 3;
    out |= ((GPIOC->ODR >> 6) & 1u) << 4;
    out |= ((GPIOD->ODR >> 1) & 1u) << 5;
    out |= ((GPIOC->ODR >> 0) & 1u) << 6;
    out |= (uint32_t)(dsg_wanted ? 1u : 0u) << 7;
    in |= ((GPIOB->IDR >> 7) & 1u) << 2;
    g.gpio_in = in; g.gpio_out = out;
    g.tps_int = (GPIOB->IDR >> 7) & 1u;
}

static void apply_cmd_change(uint32_t cmd)
{
    if (cmd == 0u) g.off_fail = 0;          /* re-evaluated by the off path below */
    all_off(OFF_CMD0);
    applied_cmd = cmd;
    cmd_start_ms = now_ms;
    pchg_start_ms = pchg_end_ms = dsg_set_ms = 0;
    g.pack_max_mv = 0;
    if (cmd == 0u) { g.fault = 0; g.fault_port = 0; g.port[0].fault = 0; g.port[1].fault = 0; return; }
    if (cmd == 8u) {
        uint8_t a;
        if (bq_read(0x00, &a, 1)) (void)bq_write(0x00, a);
        g.fault = 0; g.fault_port = 0;
        g.cmd = 0; applied_cmd = 0;
        return;
    }
    if (cmd > 4u) { enter_fault(F_BAD_CMD); return; }
    /* g.fault != 0 keeps the stage in FAULT: the user must write cmd 0 first */
    if (g.fault) { g.stage = STG_FAULT; return; }
}

static void run_stage(int pass_ok)
{
    uint32_t cmd = applied_cmd;
    if (cmd == 0u) {
        if (pass_ok && g.raw_a[5] != 0u) (void)bq_write(0x05, 0x00); /* keep DSG/CHG off */
        return;
    }
    if (g.fault) return;

    if (!pass_ok) {
        if (++i2c_fail_run >= 3) enter_fault(F_I2C);
        return;
    }
    i2c_fail_run = 0;
    uint32_t stat = g.raw_a[0], sc2 = g.raw_a[5];
    uint32_t wants_dsg = (cmd == 3u || cmd == 4u);

    if (stat & 0x3Fu) { enter_fault(F_SYS_STAT); return; }
    if (sc2 & 0x01u) { enter_fault(F_CHG_ON); return; }
    if (g.min_cell_mv < MIN_CELL_MV || g.max_cell_mv > MAX_CELL_MV) { enter_fault(F_CELL_RANGE); return; }
    if (!(g.gpio_in & 0x2u)) { enter_fault(F_ALERT); return; }
    if (wants_dsg && !(g.gpio_in & 0x1u)) { enter_fault(F_COLD); return; }
    if (dsg_wanted && !(sc2 & 0x02u) && (now_ms - dsg_set_ms) > 400u) { enter_fault(F_DSG_DROPPED); return; }

    /* timeout */
    uint32_t to = g.timeout_s;
    if (to < 5u) to = 5u;
    if (to > 600u) to = 600u;
    if ((now_ms - cmd_start_ms) > to * 1000u) {
        all_off(OFF_TIMEOUT);
        g.cmd = 0; applied_cmd = 0;
        return;
    }

    if (cmd == 1u) { CP_EN(1); g.stage = STG_CP; return; }

    if (cmd == 2u || cmd == 3u) {
        if (cmd == 3u) CP_EN(1);
        if (g.pchg_phase == 0u) {
            PCHG_EN(1); pchg_start_ms = now_ms; g.pchg_phase = 1u; g.pchg_count++;
            g.stage = STG_PCHG;
        } else if (g.pchg_phase == 1u && (now_ms - pchg_start_ms) >= PCHG_PULSE_MS) {
            PCHG_EN(0); pchg_end_ms = now_ms; g.pchg_phase = 2u;
        }
        if (cmd == 3u && g.pchg_phase == 2u && !dsg_wanted) {
            g.stage = STG_WAIT_DSG;
            if ((now_ms - pchg_end_ms) >= 150u) {
                if (pack_ok()) {
                    if (bq_write(0x05, 0x02)) { dsg_wanted = 1; dsg_set_ms = now_ms; g.stage = STG_DSG; GPIOC->BSRR = 1u << 7; }   /* v11: FAN5V_EN on only with DSG */
                } else if ((now_ms - pchg_end_ms) > 2500u) {
                    enter_fault(F_PACK_LOW);
                }
            }
        }
        return;
    }

    if (cmd == 4u) {
        CP_EN(1);
        if (!dsg_wanted) {
            g.stage = STG_WAIT_DSG;
            if ((now_ms - cmd_start_ms) >= 200u) {
                if (pack_ok()) {
                    if (bq_write(0x05, 0x02)) { dsg_wanted = 1; dsg_set_ms = now_ms; g.stage = STG_DSG; GPIOC->BSRR = 1u << 7; }   /* v11: FAN5V_EN on only with DSG */
                } else {
                    enter_fault(F_PACK_LOW);
                }
            }
        }
    }
}



/* ---- TPS55289 control, one instance per port (U4 = port 1, U5 = port 2); only 5 V is ever requested ---- */
static void tps_en(uint32_t p, int v)
{
    if (p == 0u) pin_set(GPIOC, 3, v);
    else pin_set(GPIOC, 6, v);
}
static int32_t vout_for_ref(uint32_t ref) /* mV, TPS: VOUT = VREF / 0.0564, VREF = 45 mV + REF * 0.5645 mV */
{
    return (int32_t)((450000u + ref * 5645u) / 564u);
}
/* EN low at the end resets the chip (OE = 0). MODE 0x30 = OE 0 + DISCHG 1: the internal sink empties the output caps (TPS MODE register). */
static void tps_stop(uint32_t mask, uint32_t wait_ms)
{
    uint32_t any = 0;
    for (uint32_t p = 0; p < 2u; p++) {
        if (!((mask >> p) & 1u)) continue;
        uint32_t en = (GPIOC->ODR >> (p ? 6u : 3u)) & 1u;
        if (!en && ts_state[p] == 0u) { g.port[p].tps_stage = TS_OFF; continue; }
        any |= 1u << p;
        g.port[p].tps_stage = TS_STOP;
        uint8_t m = 0x30u;
        (void)tps_write(p, 0x06, &m, 1);
    }
    if (any) {                         /* v7: poll VBUS every 5 ms during the wait, vb0_ms = time until it was first < 0.8 V (diagnostics only) */
        time_update();
        uint32_t t0 = now_ms;
        for (uint32_t p = 0; p < 2u; p++) if ((any >> p) & 1u) vb0_ms[p] = 0xFFFFFFFFu;
        for (;;) {
            read_pack();
            time_update();
            for (uint32_t p = 0; p < 2u; p++)
                if (((any >> p) & 1u) && vb0_ms[p] == 0xFFFFFFFFu && g.port[p].vbus_mv < VBUS_ZERO_MV) vb0_ms[p] = now_ms - t0;
            if ((now_ms - t0) >= wait_ms) break;
            delay_ms(5);
        }
    }
    for (uint32_t p = 0; p < 2u; p++) {
        if (!((mask >> p) & 1u)) continue;
        tps_en(p, 0);
        ts_state[p] = 0;
        g.port[p].tps_stage = TS_OFF;
    }
}
static int tps_start(uint32_t p)
{
    volatile port_t *q = &g.port[p];
    q->tps_stage = TS_ACK;
    q->tps_status_or = 0;
    q->ocp_reads = q->ocp_run = q->ocp_max_run = q->int_low_reads = 0;
    ts_int_run[p] = 0; ts_cur_ref[p] = 0; ts_fail_run[p] = 0;
    tps_en(p, 1);
    time_update(); ts_en_ms[p] = now_ms;
    uint8_t r[8]; int ok = 0;
    uint32_t err0 = g.errors, cnt0 = q->tps_i2c_err;
    delay_ms(5);                       /* v1 log: the first poll 2 ms after EN was NACKed */
    for (int i = 0; i < 25 && !ok; i++) { ok = tps_read(p, 0x00, r, 8); if (!ok) delay_ms(2); }
    if (!ok) { enter_port_fault(p, F_TPS_NOACK); return 0; }
    g.errors = err0; q->tps_i2c_err = cnt0;
    for (int i = 0; i < 8; i++) { q->tps_def[i] = r[i]; q->tps_regs[i] = r[i]; }
    if (r[4] != 0x03u) { enter_port_fault(p, F_TPS_FS); return 0; }
    uint32_t il = g.ilim; if (il < 1u) il = 1u; if (il > ilim_max()) il = ilim_max();
    ts_sr[p] = (g.ocp_delay > 3u) ? 0u : (g.ocp_delay << 4);
    uint8_t ref0[2] = {0x00u, 0x00u}, lim = (uint8_t)(0x80u | il), sr = (uint8_t)ts_sr[p], mode = 0xA0u;
    if (!tps_write(p, 0x00, ref0, 2) || !tps_write(p, 0x02, &lim, 1) || !tps_write(p, 0x03, &sr, 1)) { enter_port_fault(p, F_TPS_I2C); return 0; }
    if (!tps_read(p, 0x00, r, 8) || r[0] != 0x00u || r[1] != 0x00u || r[2] != lim || r[3] != sr) { enter_port_fault(p, F_TPS_READBACK); return 0; }
    q->tps_ref = 0; q->tps_vout_mv = vout_for_ref(0);
    if (!tps_write(p, 0x06, &mode, 1)) { enter_port_fault(p, F_TPS_I2C); return 0; }   /* OE = 1, PFM, hiccup; output stays behind the open TCPP02 switch */
    ts_state[p] = 1; ts_last_step[p] = ts_last_mon[p] = now_ms;
    q->tps_stage = TS_RAMP;
    delay_ms(10);                      /* internal soft start from 0 to REF = 0 (0.8 V) */
    return 1;
}
static void tps_step(uint32_t p)
{
    if (ts_state[p] != 1u) return;
    uint32_t st = g.step_ms; if (st < 2u) st = 2u; if (st > 100u) st = 100u;
    if ((now_ms - ts_last_step[p]) < st) return;
    ts_last_step[p] = now_ms;
    uint32_t nr = ts_cur_ref[p] + 5u;
    if (nr > REF_5V) nr = REF_5V;
    if (nr != ts_cur_ref[p]) {
        uint8_t d[2] = {(uint8_t)(nr & 0xFFu), (uint8_t)(nr >> 8)};
        if (!tps_write(p, 0x00, d, 2)) { if (++ts_fail_run[p] >= 3u) enter_port_fault(p, F_TPS_I2C); return; }
        ts_cur_ref[p] = nr; g.port[p].tps_ref = nr; g.port[p].tps_vout_mv = vout_for_ref(nr);
    }
    if (ts_cur_ref[p] >= REF_5V) { ts_state[p] = 2u; ts_hold_ms[p] = now_ms; g.port[p].tps_stage = TS_HOLD; }
}
static void tps_monitor(uint32_t p)
{
    volatile port_t *q = &g.port[p];
    uint8_t r[8];
    if (!tps_read(p, 0x00, r, 8)) {
        if (++ts_fail_run[p] >= 3u) enter_port_fault(p, F_TPS_I2C);
        return;
    }
    ts_fail_run[p] = 0;
    uint32_t intl = (GPIOB->IDR >> 7) & 1u;   /* sampled right AFTER the STATUS read (the read clears SCP/OCP/OVP): low now = condition still present */
    for (int i = 0; i < 8; i++) q->tps_regs[i] = r[i];
    q->tps_status_or |= (uint32_t)(r[7] & 0xE0u);
    uint32_t ref = (uint32_t)r[0] | ((uint32_t)r[1] << 8);
    if (r[7] & 0xA0u) { enter_port_fault(p, F_TPS_STATUS); return; }   /* SCP or OVP: fatal at once */
    if (r[7] & 0x40u) {                                                 /* OCP: latched warning, fatal only when it persists (v3) */
        q->ocp_reads++; q->ocp_run++;
        if (q->ocp_run > q->ocp_max_run) q->ocp_max_run = q->ocp_run;
    } else {
        q->ocp_run = 0;
    }
    uint32_t nf = g.ocp_fatal_n; if (nf < 2u) nf = 2u; if (nf > 50u) nf = 50u;
    if (q->ocp_run >= nf) { enter_port_fault(p, F_TPS_OCP); return; }
    if (!intl) { q->int_low_reads++; ts_int_run[p]++; } else ts_int_run[p] = 0;
    if (ts_int_run[p] >= nf) { enter_port_fault(p, F_TPS_INT); return; }
    if (ref != ts_cur_ref[p] || (r[6] & 0x82u) != 0x80u || (r[4] & 0x83u) != 0x03u || r[3] != ts_sr[p]) { enter_port_fault(p, F_TPS_READBACK); return; }
}

/* ---- UCPD (RM chapter 38): Type-C detection only. No PD: RXORDSETEN = 0, PHYRXEN = 0, no Tx register is ever written. ---- */
static UCPD_TypeDef *ucpd_of(uint32_t p) { return p ? UCPD2 : UCPD1; }
/* SYSCFG_CFGR1 UCPDx_STROBE (RM SYSCFG_CFGR1 bits 9/10): "setting this bit applies the UCPD CC pin configuration"; with UCPDx disabled it disconnects the
 * dead-battery pull-downs that are connected at power-on. There is no UCPD_DBDIS bit in RM0444 for STM32G0B1 (verified: no such symbol in RM0444 Rev 6 / vendor header). */
static void ucpd_strobe(uint32_t p)
{
    uint32_t b = p ? SYSCFG_CFGR1_UCPD2_STROBE : SYSCFG_CFGR1_UCPD1_STROBE;
    SYSCFG->CFGR1 &= ~b;
    (void)SYSCFG->CFGR1;
    SYSCFG->CFGR1 |= b;
}
/* CC probe (diag_opt bit2): UCPD disabled, dead-battery pull-downs removed by the strobe (RM SYSCFG_CFGR1: UCPDx disabled + strobe = pull-downs disconnected),
 * the two CC pins of the port as GPIO inputs with pull-up (RM GPIOx_PUPDR 01), TCPP02 already in Low power (caller). Same measurement as the cctest firmware, but in the same run
 * and the same cable state as the UCPD detection that follows. Pins are put back to analog with no pull before UCPD is enabled. */
static void cc_probe(uint32_t p)
{
    GPIO_TypeDef *g1 = p ? GPIOD : GPIOA, *g2 = p ? GPIOD : GPIOB;
    uint32_t n1 = p ? 0u : 8u, n2 = p ? 2u : 15u;
    ucpd_strobe(p);
    g1->PUPDR = (g1->PUPDR & ~(3u << (n1 * 2u))) | (1u << (n1 * 2u));
    g2->PUPDR = (g2->PUPDR & ~(3u << (n2 * 2u))) | (1u << (n2 * 2u));
    gpio_mode(g1, n1, 0u); gpio_mode(g2, n2, 0u);
    delay_ms(5);
    uint32_t lo1 = 0, lo2 = 0, n = 0;
    for (uint32_t i = 0; i < 20u; i++) {
        if (!(g1->IDR & (1u << n1))) lo1++;
        if (!(g2->IDR & (1u << n2))) lo2++;
        n++;
        delay_ms(1);
    }
    gpio_mode(g1, n1, 3u); gpio_mode(g2, n2, 3u);
    g1->PUPDR &= ~(3u << (n1 * 2u));
    g2->PUPDR &= ~(3u << (n2 * 2u));
    g.arm[p].probe_n = n; g.arm[p].probe_lo[0] = lo1; g.arm[p].probe_lo[1] = lo2;
}
static void ucpd_start(uint32_t p, uint32_t rp)
{
    if (p == 0u) { gpio_mode(GPIOA, 8, 3u); gpio_mode(GPIOB, 15, 3u); }   /* CC1 PA8, CC2 PB15: analog (reset state, set explicitly) */
    else         { gpio_mode(GPIOD, 0, 3u); gpio_mode(GPIOD, 2, 3u); }    /* CC1 PD0, CC2 PD2 */
    UCPD_TypeDef *u = ucpd_of(p);
    if (g.diag_opt & 2u) {                                          /* diagnostics: RM 38.4.6 "DBCC1 and DBCC2 pins must both be tied to ground" (source-only); here driven low instead. PD1 is SYS_EN_MCU, already an output low */
        if (p == 0u) { out_low(GPIOA, 9); out_low(GPIOA, 10); }
        else         { out_low(GPIOD, 1); out_low(GPIOD, 3); }
    }
    u->CFG1 = 0;
    /* RM 38.8.1 UCPD_CFGR1: PSC_UCPDCLK[19:17] = 1 (HSI16 / 2 = 8 MHz), TRANSWIN[15:11] = 7, IFRGAP[10:6] = 17, HBITCLKDIV[5:0] = 12; only matter for PD traffic, which is never generated */
    u->CFG1 = (1u << 17) | (7u << 11) | (17u << 6) | 12u;
    if (pd_act[p]) { u->CFG1 = 0; u->CFG1 = PD_UCPD_CFG1; }           /* v12: PD clock dividers (ST LL defaults) + RXORDSETEN SOP|HardReset; v11 value when PD is off */
    u->CFG1 |= (1u << 31);                                          /* UCPDEN (RM 38.5.1 step 2) */
    /* RM 38.8.3 UCPD_CR: CCENABLE[11:10] = 3 (CC1+CC2 PHY), ANAMODE[9] = 0 (source), ANASUBMODE[8:7] = Rp (1 = default USB, 2 = 1.5 A), DBATTEN[15] = 0, CC1TCDIS/CC2TCDIS = 0 */
    u->CR = (3u << 10) | (rp << 7);
    ucpd_strobe(p);                                                 /* RM 38.4.6: ANAMODE/ANASUBMODE/CCENABLE take effect upon setting UCPDx_STROBE */
    ucpd_on[p] = 1u;
}
static void ucpd_stop(uint32_t p)
{
    UCPD_TypeDef *u = ucpd_of(p);
    u->CR = 0;
    u->CFG1 = 0;                                                    /* UCPDEN = 0: PHY off; CFGR1 is NOT reset (reads back 0x23C4C, RM: CFGR1 is writable only while UCPDEN = 0, the clear above only clears bit 31) */
    ucpd_strobe(p);                                                 /* disabled + strobe = CC pull-downs disconnected, CC pins high-Z */
    if (p == 0u) { gpio_mode(GPIOA, 9, 3u); gpio_mode(GPIOA, 10, 3u); }   /* DBCC pins back to analog (reset state), whatever diag_opt bit1 did; PD1 (SYS_EN_MCU) is never touched here */
    else         { gpio_mode(GPIOD, 3, 3u); }
    ucpd_on[p] = 0u;
}

/* ---- ports ---- */
/* TCPP02 byte used while no cable is attached: Low power (default) or, for diagnosis, Normal with the gate driver still OFF (GDP = 0) */
static uint8_t unatt_byte(void) { return (g.diag_opt & 1u) ? (uint8_t)TC_NORM : (uint8_t)TC_LOW; }
static void port_set(uint32_t p, uint32_t st) { g.port[p].state = st; time_update(); st_since[p] = now_ms; }

/* graceful or fault off for the ports in mask, same order always: gate off + VBUS discharge -> TPS off -> wait for VBUS -> TCPP02 Hibernate -> UCPD off */
static void ports_off(uint32_t mask, uint32_t wait_ms)
{
    uint32_t dis = 0;
    for (uint32_t p = 0; p < 2u; p++) {
        if (!((mask >> p) & 1u)) continue;
        pd_port_stop(p);                                                 /* v12: PE stopped, PHY off (no-op when PD is not active) */
        if (g.port[p].tc_wr & 0x10u) { (void)off_write(p, TC_DIS); dis |= 1u << p; }   /* Normal mode possibly with GDP: gate off (GDP = 0) + VBUSD = 1 */
    }
    tps_stop(mask, wait_ms);
    if (dis) {
        time_update();
        uint32_t t0 = now_ms;
        for (;;) {
            read_pack();
            int live = 0;
            for (uint32_t p = 0; p < 2u; p++) if (((dis >> p) & 1u) && g.port[p].vbus_mv >= VBUS_ZERO_MV) live = 1;
            time_update();
            if (!live || (now_ms - t0) > 250u) break;
            delay_ms(5);
        }
    }
    for (uint32_t p = 0; p < 2u; p++) {
        if (!((mask >> p) & 1u)) continue;
        if (g.port[p].tc_wr != TC_HIB) (void)off_write(p, TC_HIB);       /* Hibernate: gate driver off, CC switches off, no discharge (DS Table 11) */
        if (ucpd_on[p]) ucpd_stop(p);
        g.port[p].state = PS_OFF; g.port[p].cc_sel = 0; g.port[p].vconn_ra = 0;
        deb_pend[p] = 0; det_pend[p] = 0; tc_fail[p] = 0; vlow_run[p] = 0; dis_run[p] = 0; chk_settle[p] = 0; chk_win_run[p] = 0; pf_gone[p] = 0; nc_run[p] = 0; g.ext2[p].latched = 0; g.ext2[p].consec_n = 0;
        g.tc_applied &= ~(1u << p);
        pd_act[p] = 0u; g.pd.active &= ~(1u << p);
    }
}

/* source mode, default USB or 1.5 A Rp, RM0444 Table 248: TYPEC_VSTATE_CCx 0 = vRa, 1 = vRd, 2 = vOPEN, 3 = N/A. Attached = Rd on exactly one CC, the other open or Ra. */
static uint32_t cc_cand(uint32_t vs, uint32_t *ra)
{
    uint32_t a = vs & 3u, b = (vs >> 2) & 3u;
    *ra = 0;
    /* RM0444 Rev 6 Table 248, ANAMODE=0 (source): 00 = vRa, 01 = vRd, 10 = vOPEN, 11 = N/A.
       Sink attached = vRd on one CC, vOPEN (no cable VCONN) or vRa (cable wants VCONN) on the other. */
    if (a == 1u && (b == 2u || b == 0u)) { *ra = (b == 0u); return 1u; }
    if (b == 1u && (a == 2u || a == 0u)) { *ra = (a == 0u); return 2u; }
    return 0u;
}
static uint32_t tc_flag_fault(uint32_t r2)   /* DS Figure 7 register 2: bit 4 OVP_CC, bit 3 OTP, bit 1 OCP_VBUS, bit 0 OCP_VCONN */
{
    if (r2 & 0x02u) return F_TC_OCP_VBUS;
    if (r2 & 0x01u) return F_TC_OCP_VCONN;
    if (r2 & 0x10u) return F_TC_OVP_CC;
    if (r2 & 0x08u) return F_TC_OTP;
    return 0u;
}

/* v7: which faults shut down only the port that raised them. Every other code stays global (enter_fault -> all_off).
 *  PORT: F_TC_VBUS_NOT0/RISE/LOW/HIGH (this port's VBUS, gate and TPS only), F_VBUS_LIVE while this port is armed (foreign/leaking voltage on this port's VBUS),
 *        F_TPS_STATUS (SCP/OVP of this port's TPS output), F_TPS_OCP (persistent OCP of this TPS), F_TC_OCP_VBUS/OCP_VCONN/OVP_CC/OTP (this TCPP02 already switched its own gate off,
 *        DS 7.5/7.6: flags of this chip only). Shutdown = gate off + discharge, TPS off, TCPP02 Low power: nothing shared (pack, BQ, DSG, other port) is involved.
 *  GLOBAL: BQ/cold/alert/DSG/pack faults (shared source); F_TC_PACK_SAG/PACK_START; F_TC_BAD_CMD/BAD_PARAM; F_TC_I2C/F_TPS_I2C/F_I2C (shared I2C1 bus: cannot tell chip from bus);
 *        F_TC_ID/F_TC_ACK (TCPP02 state unknown: the gate may be on); F_TC_OFF_FAIL (an off write failed: gate state unknown); F_TPS_NOACK/FS/READBACK (TPS state unknown);
 *        F_TPS_INT (PB7 is wired-or of both TPS, cannot be attributed to a port); F_VBUS_LIVE on a port that is NOT armed. */
static int port_level_fault(uint32_t code)
{
    switch (code) {
    case F_VBUS_LIVE: case F_TPS_STATUS: case F_TPS_OCP:
    case F_TC_OCP_VBUS: case F_TC_OCP_VCONN: case F_TC_OVP_CC: case F_TC_OTP:
    case F_TC_VBUS_NOT0: case F_TC_VBUS_RISE: case F_TC_VBUS_LOW: case F_TC_VBUS_HIGH:
    case F_PD_VBUS: case F_PD_ERECOV:
        return 1;
    default:
        return 0;
    }
}

/* gate off + VBUS discharge, TPS off, wait for vSafe0V: at most DETACH_DISCH_MS (650 ms, Type-C R2.4 Table 4-32 tVBUSOFF / tVsafe0V; DS13787 7.8: 10 uF in < 220 ms).
 * Order: TCPP02 0x58 (Normal, GDP = 0, VBUSD = 1) -> TPS MODE 0x30 + EN low (VBUS polled every 5 ms meanwhile) -> poll until VBUS < 0.8 V.
 * Returns the ms until VBUS < 0.8 V was first read, 0xFFFFFFFF if not reached. The caller switches the discharge off by writing the next TCPP02 mode. */
static uint32_t vbus_off(uint32_t p, uint32_t tps_wait)
{
    volatile port_t *q = &g.port[p];
    time_update();
    uint32_t t0 = now_ms;
    vb0_ms[p] = 0xFFFFFFFFu;
    if (q->tc_wr & 0x10u) (void)off_write(p, TC_DIS);                  /* gate off (GDP = 0) + VBUS discharge (DS Table 11: only in Normal) */
    tps_stop(1u << p, tps_wait);
    for (;;) {
        read_pack();
        time_update();
        if (q->vbus_mv < VBUS_ZERO_MV) break;
        if ((now_ms - t0) > DETACH_DISCH_MS) return 0xFFFFFFFFu;
        delay_ms(5);
    }
    return (vb0_ms[p] != 0xFFFFFFFFu) ? vb0_ms[p] : (now_ms - t0);
}

/* tErrorRecovery used for the 1st, 2nd, 3rd consecutive fault. Type-C R2.4 Table 4-34: tErrorRecovery min 25 ms (240 ms only if VCONN was sourced: never here).
 * 100 ms = 4 x the minimum (the sink has lost VBUS already, the hold is only to make the removal of Rp unambiguous for slow CC detectors); 1 s and 3 s: hiccup backoff for TPS/TCPP02 cooling. */
static const uint32_t ERR_HOLD_MS[3] = {100u, 1000u, 3000u};

static void enter_port_fault(uint32_t p, uint32_t code)
{
    volatile port_t *q = &g.port[p];
    volatile ext2_t *x = &g.ext2[p];
    uint32_t st = q->state;
    if (!port_level_fault(code) || !ucpd_on[p] || st == PS_OFF || st == PS_DETACH) { global_port_fault(p, code); return; }
    if (st == PS_PFAULT || st == PS_ERECOV) return;                    /* already shut down */
    pd_port_stop(p);                                                   /* v12: PE stopped, PHY off before VBUS goes away */
    q->fault = code;
    g.ext[p].pfault_n++; g.ext[p].pfault_last = code; x->last_code = code;
    uint32_t n = ++x->consec_n;
    port_set(p, PS_ERECOV);
    deb_pend[p] = 0; det_pend[p] = 0; pf_gone[p] = 0; vlow_run[p] = 0; dis_run[p] = 0; chk_settle[p] = 0; chk_win_run[p] = 0; nc_run[p] = 0;
    x->fault_disch_ms = vbus_off(p, 150u);                             /* ErrorRecovery requirement: VBUS removed and discharged first (Type-C 4.5.2.2.2.1: shall not drive VBUS) */
    if (g.off_fail & (1u << p)) { global_port_fault(p, F_TC_OFF_FAIL); return; }
    uint32_t e;
    if (n > MAX_RETRY) {                                               /* too many in a row: latch. Low power keeps the CC visible so the sink removal can be seen */
        e = tcpp_set(p, unatt_byte());
        if (e) { global_port_fault(p, e); return; }
        x->latched = 1; x->latch_n++;
        port_set(p, PS_PFAULT);
        return;
    }
    e = tcpp_set(p, TC_HIB);                                           /* Hibernate (0x08): CC switches OFF = connector CC1c/CC2c open, so no Rp reaches the sink (DS Table 11); also the OCP recovery word (DS Table 13); gate off, no discharge */
    if (e) { global_port_fault(p, e); return; }
    x->hold_ms = ERR_HOLD_MS[n - 1u]; x->erecov_n++;
    time_update();
    st_since[p] = now_ms;                                              /* the hold counts from the moment the terminations are gone */
}

static void do_detach(uint32_t p)
{
    volatile port_t *q = &g.port[p];
    pd_port_stop(p);                                                   /* v12 */
    port_set(p, PS_DETACH);
    uint32_t t = vbus_off(p, 300u);                                    /* TPS: MODE 0x30, 300 ms, EN low */
    if (t == 0xFFFFFFFFu) { g.ext[p].det_disch_to++; g.ext[p].det_disch_ms = DETACH_DISCH_MS; } else g.ext[p].det_disch_ms = t;
    if (g.off_fail & (1u << p)) { enter_port_fault(p, F_TC_OFF_FAIL); return; }
    uint32_t e = tcpp_set(p, unatt_byte());                            /* discharge off (a timeout leaves the rest to the PS_CHECK discharge wait), gate off */
    if (e) { enter_port_fault(p, e); return; }
    q->detach_n++; q->cc_sel = 0; deb_pend[p] = 0; det_pend[p] = 0;
    g.ext2[p].consec_n = 0;                                            /* a real detach */
    port_set(p, PS_UNATT);
}

static int detach_seen(uint32_t p, uint32_t cand)
{
    if (cand == g.port[p].cc_sel) { det_pend[p] = 0; return 0; }
    if (!det_pend[p]) { det_pend[p] = 1; det_since[p] = now_ms; return 0; }
    return (now_ms - det_since[p]) >= DETACH_MS;
}

static void port_arm(uint32_t p)
{
    volatile port_t *q = &g.port[p];
    uint32_t rp = g.rp_sel;
    pd_act[p] = (uint8_t)(g.pd.enable == 1u);                          /* v12: PD latched per arm; 0 = v11 */
    if (pd_act[p]) { pd_ever = 1u; g.pd.active |= 1u << p; }
    if ((rp != 1u && rp != 2u) || g.diag_opt > 7u) { enter_port_fault(p, F_TC_BAD_PARAM); return; }
    if (g.pack_adc_raw < 0 || g.pack_mv < PACK_LOW_MV) { enter_port_fault(p, F_TC_PACK_START); return; }
    uint32_t e = tcpp_set(p, TC_HIB);                                  /* known state first (= power-on value) */
    if (e) { enter_port_fault(p, e); return; }
    uint8_t r2 = 0;
    if (!tcpp_read(p, 2, &r2)) { enter_port_fault(p, F_TC_I2C); return; }
    q->tc_r2 = r2;
    if ((r2 & 0xC0u) != 0x80u) { enter_port_fault(p, F_TC_ID); return; }   /* bit 7 = 1 TCPP02, bit 6 = 0 (DS Figure 7) */
    if (g.tc_applied == 0u) { g.pack_min_mv = g.pack_mv; g.pack_low_run = 0; }
    q->fault = 0; q->vbus_max_mv = 0; q->iout_max_ma = 0; q->rise_ms = 0; q->flgn_odd = 0; q->cc_sel = 0; q->vconn_ra = 0;
    deb_pend[p] = 0; det_pend[p] = 0; tc_fail[p] = 0; vlow_run[p] = 0; dis_run[p] = 0; chk_settle[p] = 0; chk_win_run[p] = 0; pf_gone[p] = 0; nc_run[p] = 0; g.ext2[p].latched = 0; g.ext2[p].consec_n = 0;
    q->vs_seen = 0; q->sr_and = 0xFFFFFFFFu; q->sr_or = 0; q->sr_n = 0;
    time_update(); last_slow[p] = now_ms;
    g.tc_applied |= 1u << p;
    g.arm[p].n++; g.arm[p].probe_n = 0; g.arm[p].probe_lo[0] = 0; g.arm[p].probe_lo[1] = 0;
    if (g.diag_opt & 4u) {                                             /* diagnostics: GPIO probe of the CC pins with UCPD still OFF, TCPP02 in the unattached mode */
        e = tcpp_set(p, unatt_byte());
        if (e) { enter_port_fault(p, e); return; }
        cc_probe(p);
    }
    ucpd_start(p, rp);                                                 /* Rp advertised; dead-battery pull-downs removed (CC switches of the TCPP02 are OFF unless the probe already closed them) */
    e = tcpp_set(p, unatt_byte());                                     /* Low power: CC switches ~17 ohm, signalling only, gate driver OFF (diagnostic diag_opt bit0: Normal, gate still OFF) */
    if (e) { enter_port_fault(p, e); return; }
    delay_ms(20);                                                      /* snapshot: what the UCPD/SYSCFG registers really hold while armed (the live dump only shows the state after ports_off) */
    g.arm[p].syscfg_cfgr1 = SYSCFG->CFGR1; g.arm[p].ucpd_cfg1 = ucpd_of(p)->CFG1; g.arm[p].ucpd_cr = ucpd_of(p)->CR; g.arm[p].ucpd_sr = ucpd_of(p)->SR;
    port_set(p, PS_UNATT);
}

/* ---- v12: USB PD glue, main-loop side. The PE runs in the TIM7 interrupt (pd_phy.c); here: mailbox, power stage, VBUS checks. ---- */
static int pd_hv_gate(uint32_t p)                                       /* the ONLY condition under which REF may go above 0x1A4 */
{
    if (!pd_act[p] || g.port[p].state != PS_PDTRANS || pd_tgt_ref[p] != REF_9V) return 0;
    uint32_t m = __get_PRIMASK();
    __disable_irq();
    int ok = pd_hv_allowed(&pd_pe[p]);                                  /* PE in TRANS_PWR, Accept GoodCRC'd, tSrcTransition elapsed, position 2 = 9 V */
    __set_PRIMASK(m);
    return ok;
}
static int ref_allowed(uint32_t p, uint32_t ref)
{
    if (ref <= REF_5V) return 1;                                        /* v11 rule */
    if (ref > REF_9V || !pd_act[p]) return 0;
    if (ref < ts_cur_ref[p]) return 1;                                  /* lowering a REF that was raised through the gate */
    return pd_hv_gate(p);
}
static void pd_port_stop(uint32_t p)
{
    if (!pd_act[p]) return;
    pd_cmd_stop(&pd_pe[p]);
    pd_phy_off(p);
    pd_hr_wait[p] = 0u; pd_cur_mv[p] = 5000u;
}
static void pd_on_enter(uint32_t p)                                     /* PS_RISE -> PS_ON: VBUS is at vSafe5V */
{
    pd_port_t *e = &pd_pe[p];
    pd_cur_mv[p] = 5000u; pd_low_run[p] = 0u;
    if (pd_hr_wait[p]) { pd_hr_wait[p] = 0u; pd_cmd_hr_done(e, pd_hr_seen[p]); return; }   /* end of a Hard Reset cycle */
    pd_cfg_t c;
    uint32_t hr = g.pd.hr_max;
    c.rev = (uint8_t)((g.pd.rev == 2u) ? 2u : 3u);
    c.hr_max = (uint8_t)(hr < 1u ? 1u : (hr > 20u ? 20u : hr));
    c.max_mv = (uint16_t)((g.pd.max_mv == 5000u) ? 5000u : 9000u);
    pd_pwr_seen[p] = e->pwr_req_seq; pd_hr_seen[p] = e->hr_req_seq;
    pd_phy_on(p, g.port[p].cc_sel);
    pd_cmd_start(e, &c);
}
static void pd_hard_reset_cycle(uint32_t p)                             /* PD Hard Reset: vSafe0V, tSrcRecover, then PS_CHECK -> ... -> PS_ON */
{
    pd_hr_seen[p] = pd_pe[p].hr_req_seq;
    port_set(p, PS_HRESET);
    time_update();
    uint32_t t_start = now_ms;
    uint32_t t = vbus_off(p, 150u);                                     /* TCPP02 0x58 (gate off + discharge), TPS MODE 0x30 + EN low, wait VBUS < 0.8 V */
    pd_cur_mv[p] = 5000u;
    if (g.off_fail & (1u << p)) { enter_port_fault(p, F_TC_OFF_FAIL); return; }
    if (t == 0xFFFFFFFFu) { enter_port_fault(p, F_TC_VBUS_NOT0); return; }
    pd_hr_t0[p] = t_start + t;   /* tSrcRecover counts from the first VBUS < 0.8 V read */
    pd_hr_wait[p] = 1u;
}
static int pd_on_task(uint32_t p)                                       /* PS_ON with PD: returns 1 if the state changed */
{
    pd_port_t *e = &pd_pe[p];
    if (e->erecov_req) { enter_port_fault(p, F_PD_ERECOV); return 1; }
    if (e->hr_req_seq != pd_hr_seen[p]) { pd_hard_reset_cycle(p); return 1; }
    uint32_t seq = e->pwr_req_seq;
    if (seq == pd_pwr_seen[p]) return 0;
    pd_pwr_seen[p] = seq;
    uint32_t mv = e->pwr_req_mv;
    pd_tgt_mv[p] = (mv == 9000u) ? 9000u : 5000u;
    pd_tgt_ref[p] = (mv == 9000u) ? REF_9V : REF_5V;
    time_update();
    pd_t0[p] = now_ms; pd_last_step[p] = now_ms - 1000u; pd_ok_run[p] = 0u; pd_settle_t0[p] = now_ms;
    port_set(p, PS_PDTRANS);
    return 1;
}
static void pd_task(uint32_t p, uint32_t cand)                          /* PS_PDTRANS and PS_HRESET */
{
    volatile port_t *q = &g.port[p];
    pd_port_t *e = &pd_pe[p];
    if (detach_seen(p, cand)) { do_detach(p); return; }
    if (q->state == PS_HRESET) {   /* the TPS restarts at once behind the open TCPP02 switch; PS_GATE keeps the switch open until tSrcRecover has elapsed */
        dis_run[p] = 0; chk_settle[p] = 0; chk_win_run[p] = 0; g.ext[p].vbus_chk_mv = (uint32_t)q->vbus_mv;   /* same as UNATT -> CHECK */
        chk_t0[p] = now_ms; chk_wr0[p] = q->tc_wr_n;
        port_set(p, PS_CHECK);
        return;
    }
    if (q->vbus_mv > VBUS_9_HIGH) { enter_port_fault(p, F_TC_VBUS_HIGH); return; }
    if (e->erecov_req) { enter_port_fault(p, F_PD_ERECOV); return; }
    if (e->hr_req_seq != pd_hr_seen[p]) { pd_hard_reset_cycle(p); return; }
    if ((now_ms - pd_t0[p]) > 400u) { enter_port_fault(p, F_PD_VBUS); return; }
    uint32_t tgt = pd_tgt_ref[p], cur = ts_cur_ref[p];
    if (cur != tgt) {
        uint32_t st = g.pd.step_ms; if (st < 1u) st = 1u; if (st > 20u) st = 20u;
        if ((now_ms - pd_last_step[p]) < st) return;
        uint32_t k = g.pd.ref_step; if (k < 1u) k = 1u; if (k > 40u) k = 40u;
        uint32_t nr = (tgt > cur) ? ((tgt - cur > k) ? cur + k : tgt) : ((cur - tgt > k) ? cur - k : tgt);
        if (nr > cur && (cand != q->cc_sel || !pd_hv_gate(p))) return;   /* never raise while the CC does not show the sink's Rd right now (detach pending) */                         /* gate closed: never raise; the PE hard-resets on its own timer */
        uint8_t d[2] = {(uint8_t)(nr & 0xFFu), (uint8_t)(nr >> 8)};
        if (!tps_write(p, 0x00, d, 2)) { if (++ts_fail_run[p] >= 3u) enter_port_fault(p, F_TPS_I2C); return; }
        pd_last_step[p] = now_ms; ts_fail_run[p] = 0u;
        if (nr > REF_5V) g.pd.hv_writes[p]++;
        ts_cur_ref[p] = nr; q->tps_ref = nr; q->tps_vout_mv = vout_for_ref(nr);
        if (nr == tgt) pd_settle_t0[p] = now_ms;
        return;
    }
    int32_t lo = (pd_tgt_mv[p] == 9000u) ? VBUS_9_LO : VBUS_UP_MV, hi = (pd_tgt_mv[p] == 9000u) ? VBUS_9_HI : VBUS_5_HI, v = q->vbus_mv;
    if (v >= lo && v <= hi) {
        if (++pd_ok_run[p] >= 3u) {
            pd_cur_mv[p] = pd_tgt_mv[p];
            g.pdp[p].trans_ms = now_ms - pd_t0[p]; g.pdp[p].vbus_done_mv = (uint32_t)v; g.pdp[p].trans_n++;
            vlow_run[p] = 0u; pd_low_run[p] = 0u;
            port_set(p, PS_ON);
            pd_cmd_power_done(e, pd_pwr_seen[p]);                       /* the PE sends PS_RDY */
        }
        return;
    }
    pd_ok_run[p] = 0u;
    if ((now_ms - pd_settle_t0[p]) > PD_SETTLE_MS) enter_port_fault(p, F_PD_VBUS);
}
static void pd_mirror(void)                                             /* RAM snapshot for openocd (may be torn by one tick: diagnostics only) */
{
    for (uint32_t p = 0; p < 2u; p++) {
        const pd_port_t *e = &pd_pe[p];
        volatile pdport_t *m = &g.pdp[p];
        m->pe_state = e->state;
        m->info = (uint32_t)e->rev | ((uint32_t)e->contract_pos << 8) | ((uint32_t)e->explicit_contract << 16) | ((uint32_t)e->pdo_n << 24);
        m->contract_mv = e->contract_mv;
        m->vbus_mv = pd_cur_mv[p];
        m->rdo_last = e->rdo_last;
        m->counters = (uint32_t)e->caps_cnt | ((uint32_t)e->hr_cnt << 8) | ((uint32_t)e->hr_total << 16) | ((uint32_t)(e->tx_id & 7u) << 24) |
                      ((uint32_t)(e->rx_id < 0 ? 0xFu : (uint32_t)e->rx_id) << 28);
        m->hdrs = (uint32_t)e->last_rx_hdr | ((uint32_t)e->last_tx_hdr << 16);
        const uint32_t *s = &e->st.rx;
        for (uint32_t i = 0; i < 22u; i++) m->st[i] = s[i];
    }
    g.pd.isr_ucpd = pd_phy_st.isr_ucpd; g.pd.isr_tim = pd_phy_st.isr_tim; g.pd.rx_err = pd_phy_st.rx_err;
    g.pd.ovr_und = (pd_phy_st.rx_ovr & 0xFFFFu) | (pd_phy_st.tx_und << 16); g.pd.gcrc_tx = pd_phy_st.gcrc_tx; g.pd.drop = pd_phy_st.drop;
}

/* v9: TCPP02 writes done since this CHECK began (diagnostic counter, see ext3_t) */
static void chk_stat(uint32_t p)
{
    volatile ext3_t *x3 = &g.ext3[p];
    uint32_t w = g.port[p].tc_wr_n - chk_wr0[p];
    x3->chk_wr_last = w;
    if (w > x3->chk_wr_max) x3->chk_wr_max = w;
}

static void port_task(uint32_t p)
{
    volatile port_t *q = &g.port[p];
    uint32_t st = q->state;
    if (st == PS_OFF || g.fault) return;
    UCPD_TypeDef *u = ucpd_of(p);
    uint32_t sr = u->SR;
    q->ucpd_sr = sr; q->ucpd_cr = u->CR;
    uint32_t vs = (sr >> 16) & 0xFu;                                   /* TYPEC_VSTATE_CC1 [17:16], CC2 [19:18] */
    q->vstate = vs;
    q->vs_seen |= 1u << vs; q->sr_and &= sr; q->sr_or |= sr; q->sr_n++;
    uint32_t ra, cand = cc_cand(vs, &ra);
    time_update();
    q->t_state_ms = now_ms - st_since[p];

    if (st == PS_PDTRANS || st == PS_HRESET) { pd_task(p, cand); return; }   /* v12 */
    if ((st == PS_UNATT && !cand) || st == PS_TPS) {                  /* v7: not with a sink present in UNATT/CHECK: its charge is removed by the PS_CHECK discharge wait */
        if (q->vbus_mv > VBUS_LIVE_MV) { enter_port_fault(p, F_VBUS_LIVE); return; }
    }
    switch (st) {
    case PS_UNATT:
        if (!cand) {
            deb_pend[p] = 0; q->cc_sel = 0;
            if (!nc_run[p]) { nc_run[p] = 1; nc_since[p] = now_ms; }
            else if (g.ext2[p].consec_n && (now_ms - nc_since[p]) >= NOCC_RESET_MS) g.ext2[p].consec_n = 0;   /* sink gone during ErrorRecovery */
            return;
        }
        nc_run[p] = 0;
        if (!deb_pend[p] || cand != q->cc_sel) { deb_pend[p] = 1; deb_since[p] = now_ms; q->cc_sel = cand; q->vconn_ra = (uint8_t)ra; return; }
        q->vconn_ra = (uint8_t)ra;
        if ((now_ms - deb_since[p]) >= ATTACH_MS) {
            dis_run[p] = 0; chk_settle[p] = 0; chk_win_run[p] = 0; g.ext[p].vbus_chk_mv = (uint32_t)q->vbus_mv;   /* v9: discharge timer and vSafe0V window start fresh in every CHECK */
            chk_t0[p] = now_ms; chk_wr0[p] = q->tc_wr_n;
            port_set(p, PS_CHECK);
        }
        return;
    case PS_CHECK: {
        volatile ext3_t *x3 = &g.ext3[p];
        if (detach_seen(p, cand)) { chk_stat(p); do_detach(p); return; }
        if (q->tc_wr != TC_NORM && q->tc_wr != TC_DIS) {
            uint32_t e = tcpp_set(p, TC_NORM);                         /* Normal: CC switches full, OCP + IANA active, gate still OFF */
            if (e) { enter_port_fault(p, e); return; }
            uint8_t r2 = 0;
            if (!tcpp_read(p, 2, &r2)) { enter_port_fault(p, F_TC_I2C); return; }
            q->tc_r2 = r2;
            uint32_t f = tc_flag_fault(r2);
            if (f) { enter_port_fault(p, f); return; }
        }
        /* v9: VBUS > 0.8 V (charge or a back-feeding sink): switch the TCPP02 VBUS discharge on (0x58: Normal, GDP = 0, VBUSD = 1) ONCE and keep it on. It is never switched off here:
         * v8 switched it off as soon as one sample was < 0.8 V, VBUS came back within ~4 ms and the loop wrote 0x18/0x58 about 155 times per attach (tc_wr_n in j2a/j2b). */
        if (q->vbus_mv > VBUS_ZERO_MV) {
            if (chk_win_run[p]) { chk_win_run[p] = 0; x3->win_rst_n++; } /* VBUS went back above 0.8 V: the vSafe0V window restarts */
            if (!dis_run[p]) {
                uint32_t e = tcpp_set(p, TC_DIS);
                if (e) { enter_port_fault(p, e); return; }
                time_update();
                dis_run[p] = 1; dis_t0[p] = now_ms; g.ext[p].disch_n++; x3->dis_on_n++;   /* tSafe0V 650 ms is counted from here, once per CHECK */
            }
            time_update();
            chk_stat(p);
            if ((now_ms - dis_t0[p]) > VBUS_DISCH_MS) { g.ext[p].disch_ms = now_ms - dis_t0[p]; if (g.ext[p].disch_ms > g.ext[p].disch_max_ms) g.ext[p].disch_max_ms = g.ext[p].disch_ms; enter_port_fault(p, F_TC_VBUS_NOT0); }
            return;
        }
        /* VBUS < 0.8 V: vSafe0V counts as reached only after SETTLE_MS (20 ms) in a row below 0.8 V, discharge left as it is (on if it was needed) */
        time_update();
        if (!chk_win_run[p]) { chk_win_run[p] = 1; chk_settle[p] = now_ms; chk_stat(p); return; }
        if ((now_ms - chk_settle[p]) < SETTLE_MS) return;
        chk_win_run[p] = 0;
        x3->pass_ms = now_ms - chk_t0[p];
        if (dis_run[p]) {
            x3->dis_pass_ms = now_ms - dis_t0[p];
            g.ext[p].disch_ms = x3->dis_pass_ms; if (g.ext[p].disch_ms > g.ext[p].disch_max_ms) g.ext[p].disch_max_ms = g.ext[p].disch_ms;
        } else x3->dis_pass_ms = 0;
        chk_stat(p);
        if (tps_start(p)) port_set(p, PS_TPS);                         /* the discharge (if on) stays on during the TPS ramp; PS_GATE releases it with the gate write */
        return; }
    case PS_TPS:
        if (detach_seen(p, cand)) { do_detach(p); return; }
        tps_step(p);
        if (g.fault) return;
        if (ts_state[p] == 2u && (now_ms - ts_hold_ms[p]) >= 20u) {
            tps_monitor(p);                                            /* STATUS + REF/MODE/FS/SR readback right before the switch closes (VOUT itself is not measured) */
            if (g.fault || q->state != PS_TPS) return;                 /* v7: a port-level fault leaves g.fault = 0 but moves the state to PS_PFAULT */
            port_set(p, PS_GATE);
        }
        return;
    case PS_GATE: {
        if (pd_act[p] && pd_hr_wait[p] && (now_ms - pd_hr_t0[p]) < PD_SRC_RECOVER_MS) {   /* v12 Hard Reset: VBUS stays at vSafe0V for tSrcRecover */
            if (detach_seen(p, cand)) { do_detach(p); return; }
            return;
        }
        gate_ms[p] = now_ms;
        g.ext3[p].gate_vbus_mv = (uint32_t)q->vbus_mv;
        if (q->tc_wr == TC_DIS) g.ext3[p].gate_rel_n++;                /* v9: 0x58 -> 0x1C: the same register write releases the discharge (VBUSD 1 -> 0) and closes the gate (GDP 0 -> 1) */
        uint32_t e = tcpp_set(p, TC_GATE);                             /* GDP = 1: TCPP02 closes Q14+Q27 / Q15+Q28 (DS 6.3, VGS 5 V) */
        if (e) { enter_port_fault(p, e); return; }
        q->vbus_max_mv = 0; q->iout_max_ma = 0;
        port_set(p, PS_RISE);
        return; }
    case PS_RISE:
        if (detach_seen(p, cand)) { do_detach(p); return; }
        if (q->vbus_mv >= VBUS_UP_MV) { q->rise_ms = now_ms - gate_ms[p]; q->attach_n++; vlow_run[p] = 0; on_since[p] = now_ms; port_set(p, PS_ON); if (pd_act[p]) pd_on_enter(p); return; }
        if ((now_ms - gate_ms[p]) > 300u) enter_port_fault(p, F_TC_VBUS_RISE);
        return;
    case PS_PFAULT:                                                    /* v7: gate off, TPS off, Low power; wait until the sink is gone (or was never there) */
        if (q->cc_sel != 0u && detach_seen(p, cand)) pf_gone[p] = 1;
        if ((now_ms - st_since[p]) < PFAULT_MIN_MS || q->vbus_mv >= VBUS_LIVE_MV) return;
        if (q->cc_sel != 0u && !pf_gone[p]) return;
        q->fault = 0; q->cc_sel = 0; deb_pend[p] = 0; det_pend[p] = 0; pf_gone[p] = 0; nc_run[p] = 0;
        g.ext2[p].latched = 0; g.ext2[p].consec_n = 0;                 /* the sink was removed: forget the faults */
        port_set(p, PS_UNATT);
        return;
    case PS_ERECOV:                                                    /* v8: CC open (Hibernate); after the hold go back to Unattached.SRC */
        if ((now_ms - st_since[p]) < g.ext2[p].hold_ms) return;
        {
            uint32_t e = tcpp_set(p, unatt_byte());                    /* Low power: CC switches close, the UCPD Rp (still enabled) reaches the connector again; gate stays off */
            if (e) { enter_port_fault(p, e); return; }
        }
        g.ext2[p].retry_n++;
        q->fault = 0; q->cc_sel = 0; deb_pend[p] = 0; det_pend[p] = 0; nc_run[p] = 0;
        port_set(p, PS_UNATT);
        return;
    case PS_ON:
        if (detach_seen(p, cand)) { do_detach(p); return; }
        if (q->vbus_mv > q->vbus_max_mv) q->vbus_max_mv = q->vbus_mv;
        if (q->iout_ma > q->iout_max_ma) q->iout_max_ma = q->iout_ma;
        if (q->vbus_mv > (pd_cur_mv[p] > 5000u ? VBUS_9_HIGH : VBUS_HIGH_MV)) { enter_port_fault(p, F_TC_VBUS_HIGH); return; }
        if (pd_act[p] && pd_cur_mv[p] > 5000u) {   /* v12: 9 V contract: two main-loop reads (~1 ms each) below 7.5 V = overload / brown-out: port off at once */
            if (q->vbus_mv < VBUS_9_LOW) { if (++pd_low_run[p] >= 2u) { enter_port_fault(p, F_TC_VBUS_LOW); return; } }
            else pd_low_run[p] = 0u;
        }
        if (pd_act[p] && pd_on_task(p)) return;                        /* v12: PD power request / hard reset / ErrorRecovery */
        if (g.ext2[p].consec_n && (now_ms - on_since[p]) >= OK_RESET_MS) g.ext2[p].consec_n = 0;   /* stable attach: forget earlier faults */
        return;
    default:
        return;
    }
}

/* every 100 ms per armed port: TCPP02 registers 1+2, FLGn, TPS STATUS, VBUS window */
static void port_slow(uint32_t p)
{
    volatile port_t *q = &g.port[p];
    uint32_t st = q->state;
    if (st == PS_OFF || g.fault) return;
    uint8_t r1 = 0, r2 = 0;
    int ok1 = tcpp_read(p, 1, &r1), ok2 = tcpp_read(p, 2, &r2);
    q->flgn = (uint8_t)((p == 0u) ? ((GPIOB->IDR >> 14) & 1u) : ((GPIOD->IDR >> 4) & 1u));
    if (!ok1 || !ok2) { if (++tc_fail[p] >= 3u) enter_port_fault(p, F_TC_I2C); return; }
    tc_fail[p] = 0;
    q->tc_r1 = r1; q->tc_r2 = r2;
    if (st >= PS_CHECK || q->tc_wr == TC_NORM) {                       /* Normal mode: FLGn reports errors, acknowledges must match what was written */
        if ((r1 & 0xB7u) != (q->tc_wr & 0xB7u)) { enter_port_fault(p, F_TC_ACK); return; }
        uint32_t f = (st == PS_PFAULT || st == PS_ERECOV) ? 0u : tc_flag_fault(r2);   /* the flag that caused the shutdown was already handled */
        if (f) { enter_port_fault(p, f); return; }
        if (!q->flgn) q->flgn_odd++;                                   /* FLGn low without an error bit: counted only (VBUS_OK meaning is not documented) */
    }
    if (ts_state[p] != 0u) {
        tps_monitor(p);
        if (g.fault || q->state != st) return;                         /* v7: port-level fault moved the state */
    }
    if (st == PS_ON) {
        if (q->vbus_mv < (pd_cur_mv[p] > 5000u ? VBUS_9_LOW : VBUS_LOW_MV)) { if (++vlow_run[p] >= 3u) { enter_port_fault(p, F_TC_VBUS_LOW); return; } }
        else vlow_run[p] = 0;
    }
}

/* refresh the raw register dumps (reads only) */
static void diag_update(void)
{
    volatile diag_t *d = &g.dg;
    d->rcc_cr = RCC->CR; d->rcc_apbenr1 = RCC->APBENR1; d->rcc_apbenr2 = RCC->APBENR2; d->rcc_iopenr = RCC->IOPENR;
    d->syscfg_cfgr1 = SYSCFG->CFGR1;
    for (uint32_t p = 0; p < 2u; p++) {
        UCPD_TypeDef *u = ucpd_of(p);
        d->ucpd_cfg1[p] = u->CFG1; d->ucpd_cfg2[p] = u->CFG2; d->ucpd_cr[p] = u->CR; d->ucpd_imr[p] = u->IMR; d->ucpd_sr[p] = u->SR;
    }
    d->moder[0] = GPIOA->MODER; d->moder[1] = GPIOB->MODER; d->moder[2] = GPIOD->MODER;
    d->pupdr[0] = GPIOA->PUPDR; d->pupdr[1] = GPIOB->PUPDR; d->pupdr[2] = GPIOD->PUPDR;
    d->idr[0] = GPIOA->IDR; d->idr[1] = GPIOB->IDR; d->idr[2] = GPIOD->IDR;
}

static void tc_poll(void)
{
    uint32_t req = g.tc_cmd;
    if (req > 3u) { enter_fault(F_TC_BAD_CMD); return; }              /* unknown command: everything off (all_off clears tc_cmd) */
    int allowed = (applied_cmd == 3u || applied_cmd == 4u) && g.stage == STG_DSG && !g.fault && dsg_wanted && i2c_fail_run == 0;
    uint32_t waiting = 0;
    for (uint32_t p = 0; p < 2u; p++) {
        uint32_t want = (req >> p) & 1u;
        if (!want && g.port[p].state != PS_OFF) { ports_off(1u << p, 300u); continue; }
        if (want && g.port[p].state == PS_OFF) {
            if (!allowed) { waiting = 1; continue; }
            port_arm(p);
            if (g.fault) return;
        }
    }
    g.tc_stage = g.tc_applied ? 2u : (waiting ? 1u : 0u);
}

int main(void)
{
    volatile uint8_t *pp = (volatile uint8_t *)&g;
    for (uint32_t i = 0; i < sizeof(g); i++) pp[i] = 0;
    g.version = 12;
    g.pd.enable = 1; g.pd.rev = 3; g.pd.max_mv = 9000; g.pd.step_ms = 2; g.pd.ref_step = 20; g.pd.hr_max = 5;
    pd_init(&pd_pe[0], 0u); pd_init(&pd_pe[1], 1u);
    g.step_ms = 5;
    g.ilim = ILIM_MAX;
    g.ocp_fatal_n = 5;
    g.rp_sel = 1;
    g.timeout_s = 600;
    g.pack_adc_raw = -1;

    clock_init();
    time_init();
    outputs_init();
    delay_ms(1);

    /* I2C1 first: the TCPP02 keeps its state across an MCU reset (it is powered from V3V3), so force Hibernate (gate driver OFF, CC switches OFF = its
       power-on value, DS Table 10/11) before anything else. A failure is only logged (tc_i2c_err); arming a port repeats the write and refuses on error. */
    gpio_mode(GPIOB, 8, 0u); gpio_mode(GPIOB, 9, 0u);
    delay_ms(2);
    gpio_af6_od(GPIOB, 8); gpio_af6_od(GPIOB, 9);
    cur = I2C1; i2c_enable();
    for (uint32_t p = 0; p < 2u; p++) {
        (void)tcpp_set(p, TC_HIB);
        uint8_t r2 = 0;
        if (tcpp_read(p, 2, &r2)) g.port[p].tc_r2 = r2;
    }

    /* AFE_BOOT pulse (PC11), as in bq-cells */
    GPIOC->BSRR = 1u << 11;
    gpio_mode(GPIOC, 11, 1u);
    delay_ms(30);
    gpio_mode(GPIOC, 11, 0u);
    delay_ms(300);

    gpio_mode(GPIOB, 10, 0u); gpio_mode(GPIOB, 11, 0u);
    delay_ms(2);
    gpio_af6_od(GPIOB, 10); gpio_af6_od(GPIOB, 11);
    cur = I2C2; i2c_enable();
    adc_init();

    /* the AFE keeps DSG_ON across an MCU reset: force it off first thing */
    for (int i = 0; i < 5; i++) {
        if (do_pass()) { if (g.raw_a[5] != 0u) (void)bq_write(0x05, 0x00); break; }
        delay_ms(50);
    }
    g.off_reason = OFF_BOOT;
    g.magic = MAGIC;
    last_refresh = g.refresh;

    uint32_t last_pass = now_ms;
    for (;;) {
        time_update();
        uint32_t cmd = g.cmd;
        if (cmd != applied_cmd) apply_cmd_change(cmd);
        if (g.refresh != last_refresh) { last_refresh = g.refresh; cmd_start_ms = now_ms; }

        if (g.tc_applied) read_pack();                                  /* fresh VBUS / IANA / PACK_P every ms while a port is armed */
        tc_poll();
        for (uint32_t p = 0; p < 2u; p++) port_task(p);

        if ((now_ms - last_pass) >= 100u) {
            last_pass = now_ms;
            diag_update();
            int ok = do_pass();
            if (!ok) g.fail_passes++;
            read_pack();
            gpio_status();
            run_stage(ok);
            if (g.tc_applied && !g.fault) {
                /* PACK_P rule: 10.5 V, two consecutive 100 ms reads (ADC reference assumed 3316 mV); ADC failure = fault */
                if (g.pack_adc_raw < 0) enter_fault(F_ADC);
                else {
                    if (g.pack_mv < g.pack_min_mv) g.pack_min_mv = g.pack_mv;
                    if (g.pack_mv < PACK_LOW_MV) { if (++g.pack_low_run >= 2u) enter_fault(F_TC_PACK_SAG); }
                    else g.pack_low_run = 0;
                }
                /* the port that is not on must not see a foreign voltage either */
                for (uint32_t p = 0; p < 2u && !g.fault; p++) {
                    uint32_t s = g.port[p].state;
                    if ((s == PS_OFF) && g.port[p].vbus_mv > VBUS_LIVE_MV) enter_port_fault(p, F_VBUS_LIVE);
                }
                for (uint32_t p = 0; p < 2u && !g.fault; p++) {
                    time_update();
                    if ((now_ms - last_slow[p]) >= 100u) { last_slow[p] = now_ms; port_slow(p); }
                }
            }
            if (g.off_fail && !g.fault) enter_fault(F_TC_OFF_FAIL);
            gpio_status();
            g.pass_count++;
            g.t_on_s = (applied_cmd != 0u) ? ((now_ms - cmd_start_ms) / 1000u) : 0u;
            g.uptime_s = now_ms / 1000u;
        }
        if (pd_ever) pd_mirror();                                       /* v12: never runs with pd.enable = 0 */
        delay_ms(1);
    }
}

/* v12: HardFault, NMI and every interrupt that is not used (startup.S Default_Handler branches here): both TPS55289 EN low
 * (PC3 TPS1_EN, PC6 TPS2_EN; TPS: EN low = converter off, registers reset), counter in RAM, then stop. v11 only looped. */
void HardFault_Handler(void)
{
    GPIOC->BSRR = (1u << (3u + 16u)) | (1u << (6u + 16u));
    g.pd.hfault++;
    for (;;) {}
}
