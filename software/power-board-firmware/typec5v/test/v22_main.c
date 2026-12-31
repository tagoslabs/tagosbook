/* v22 (2026-12-18): bench v21 (J3 + Anker 30 W, 1 ms forensic ring) proved two defects. (A) TPS55289 Current_Limit_EN = 1 on the J3 5 -> 9 V live step under 1.83 A: REF = 0x334 but VBUS stayed at 5.20 V with IANA 2647..2664 mA
 *   (peak 2992 mA) until F_PD_VBUS (code 37, 196 ms after the request); at a 9 V contract the Anker settled at 8.85 V / 2.66 A and the 100 ms tps_monitor read the OCP flag five times: F_TPS_OCP (20). The TPS limit (0xD0 = 40 mV / 10 mohm =
 *   4.0 A nominal) is far above 2.65 A, so the datasheet does not explain the clamp; it is the measured behaviour, the mechanism is not established. (B) After MAX_RETRY (3) consecutive recoverable faults the port latched PS_PFAULT until unplug.
 *   Changes: (1) tps_ilim_en_mask (0x4C0) default 0 and its meaning is now the same at 5 / 9 / 15 / 20 V (tps_start, PS_PDTRANS, PS_ON restore): bit p = 1 -> Current_Limit_EN = 1, bit p = 0 -> Current_Limit_EN = 0 (v17..v21: only > 9 V for J2).
 *   ilim_start / ilim_start_ms default 0 (no start-up limit, which forced Current_Limit_EN = 1). Protection that stays: TCPP02 OCP_VBUS (Rs 10 mohm: 3.5 / 4.2 / 4.5 A, 3..8 us, DS13787), SW_OCP (IANA, 3500 mA or op + 500 mA, 50 ms), TPS STATUS SCP / OVP
 *   (fatal at once), the TPS55289 internal 8 A average inductor limit + peak limit (SLVSGA9A 7.3.10, not switchable), VOUT OVP 23.5 V, BQ76920 SCD / OCD. NOT verified: SLVSGA9A 7.3.16 describes the SCP hiccup as "average inductor current reaches the SET limit and VOUT < 0.8 V";
 *   whether that still triggers with Current_Limit_EN = 0 is not stated, so a hard short is then cleared by the TCPP02 (it opens in us) and not by the TPS hiccup. (2) FPWM: PD ports write MODE = 0xA2 (OE bit 7, HICCUP bit 5, FPWM bit 1, SLVSGA9A Table 7-10; 0xA0 = PFM) when
 *   fpwm (0x6E0, default 1) = 1 at tps_start; the whitelist accepts 0xA2 only on PD ports with fpwm = 1; the monitor expects the MODE bit 1 it started with. FPWM lets the inductor current reverse (SLVSGA9A 7.4.1): the output energy of a down step goes back to PACK_P, which
 *   has no charge path (CHG FET never on); pack_max_mv (0x6E4) records the highest PACK_P read since arming. (3) Recoverable port faults (F_TC_OCP_VBUS, F_PD_VBUS, F_TPS_OCP, F_SW_OCP, F_PD_ERECOV, F_TC_VBUS_RISE, F_TC_VBUS_LOW) never latch PS_PFAULT: ErrorRecovery holds
 *   100 / 1000 / 3000 ms, then RECOV_LONG_MS = 5000 ms for every further fault while the sink stays (consec_n resets after OK_RESET_MS = 30 s of PS_ON or NOCC_RESET_MS = 1 s without Rd, as before; long_retry_n[p] counts the 5 s retries). Hardware-safety faults
 *   (F_TPS_STATUS SCP / OVP, F_VBUS_LIVE, F_TC_VBUS_NOT0, F_TC_VBUS_HIGH, F_TC_OCP_VCONN, F_TC_OVP_CC, F_TC_OTP) keep the latch after MAX_RETRY; shared-bus / unknown-state faults (F_TC_I2C, F_TC_ACK, F_TPS_I2C, F_TPS_NOACK / FS / READBACK ...) stay global
 *   (all off, as before). RAM 1792 B: new v22 block at 0x6E0 (fpwm, pack_max_mv, long_retry_n[2]); every address 0x000..0x6DF is unchanged. version = 22. */
/* v21 (2026-12-18): bench v20 J3 + Anker 30 W: cold start 5 V clean, the first live pd.max_mv 5 -> 9 V (recap, Request, Accept, REF ramp, no PS_RDY yet) tripped TC_OCP_VBUS (U7 reg 2 bit 1), then 3 retries tripped at the 5 V re-attach and J3 latched.
 *   Proven from the code and the datasheets: tSrcTransition (30 ms) is honoured; the REF ramp is 20 LSB (0.2 V) per 2 ms = 0.1 V/ms average (TPS55289 SR = 1.25 mV/us, i.e. at most 1.25 V/ms), so C * dV/dt needs ~2.8 mF at the sink for
 *   3.5 A; the v20 ilim_start was not the cause (v19 retries failed the same way). The TCPP02 flag (reg 2 / FLGn) was read only in port_slow every 100 ms: the REF ramp kept writing into the already open switch for up to 100 ms and the
 *   moment and the conditions of the trip were not recorded. The 4.0 A TPS limit (3.84..4.16 A) overlaps the TCPP02 window (Rs 10 mohm: 3.5 / 4.2 / 4.5 A min / typ / max) and cannot protect it; a charge surge from P2_ISN through Q15 / RS8 bypasses RS6.
 *   NOT proven: what exactly drew > 3.5 A. v21 therefore adds (a) fast_flg (0x510, default 1): FLGn polled every ms in PS_RISE / PS_ON / PS_PDTRANS of a PD port, TCPP02 reg 2 read on the falling edge, fault at once (v20: 0..100 ms late);
 *   (b) per port a transition record (from / to mV, Accept -> first REF write, REF writes, ramp ms, peak IANA, VBUS min / max), (c) a 16-sample 1 ms ring (IANA, REF, VBUS) frozen at the FIRST fault of a series, and a snapshot of the last fault
 *   (state, REF, VBUS, IANA, ms since request / PS_ON / last REF write). Behaviour of every v18..v20 path is unchanged. RAM 1760 B: new v21 block at 0x510 (xf[0] 0x520, xf[1] 0x600); every earlier offset is unchanged. version = 21. */
/* v20 (2026-12-17): (1) live Source_Capabilities re-advertisement: a change of pd.max_mv (0x388, valid 5000/9000/15000/20000) while a PD port is in PS_ON makes the policy engine send a fresh
 *   Source_Capabilities with the new PDO list from PE_READY (pd_cmd_recap, pd.c). The sink answers with a Request, then the normal Accept / REF ramp / PS_RDY (up or down, v17 Current_Limit_EN
 *   policy per voltage). No tc_cmd 0 and no teardown. PE_DISABLED (non-PD sink) / ErrorRecovery: nothing is sent, the 5 V output is not touched. Busy states: pending until PE_READY.
 *   (2) start-up IOUT_LIMIT: on a PD port tps_start writes ilim_start (0x500, default 40 = 2.0 A, Current_Limit_EN = 1) instead of the full limit; it holds through PS_GATE / PS_RISE, a 5 V
 *   contract and the first ilim_start_ms (0x504, default 200, clamp 0..400) of PS_ON, then the normal limit / v17 boost policy returns. A request above 5 V restores it before the REF ramp.
 *   RAM 1296 B: new v20 block at 0x500 (ilim_start, ilim_start_ms, ilim_start_run, recap_n); every earlier offset is unchanged. version = 20.
 * v19 (2026-12-17): cc_stat fix only (v18 soft gate close untouched). cc_run_on stayed 1 while the port left PS_UNATT (CHECK / TPS / RISE / ON / DETACH), so after a detach with the Rd still
 *   present the next UNATT sample continued the OLD run; and a run also continued across a CC1 <-> CC2 flip of the Rd (cand 1 <-> 2), which restarts the attach debounce (cand != cc_sel).
 *   Bench v18 J3 cc_stat 0x000902F9 (9 runs, longest 761 ms) therefore does NOT show a 761 ms steady Rd in PS_UNATT: a steady Rd >= ATTACH_MS 150 ms always leaves PS_UNATT for PS_CHECK.
 *   It was either (a) the span first Rd -> attach -> detach with Rd still present -> UNATT, or (b) Rd flipping between CC1 and CC2. From v19 a run ends when the state leaves PS_UNATT or
 *   when the polarity changes, so cc_stat is unambiguous. Port state machine behaviour unchanged. version = 19.
 * v18 (2026-12-17): v17 + soft gate close ("ramp through the switch") for PD ports, and CC-detect diagnostics.
 *   Bench (v17, J2/U6): after a software restart (tc_cmd 0 -> 1) or a re-attach after SW_OCP the TCPP02 hardware OCP_VBUS (RS7 10 mR, 42 mV = 4.2 A, 3 us typ / 8 us max,
 *   DS13787 Table 6) tripped at 5 V, with IOUT_LIMIT = 0xFF on U4 (Current_Limit_EN = 1) and VBUS max 5.14 V.
 *   Cause (netlist): the TPS ISP/ISN sense resistor RS5 sits between P1_VOUT and P1_ISN, the output caps C318/C319/C31B/C31C and the Q14 drain are on P1_ISN, Q14.S = P1_RSH = RS7.1,
 *   VBUSc = P1_VBUS = RS7.2. The current that charges the sink side through Q14 comes out of those caps (not through RS5), so the TPS current limit cannot see it; only RS7 / the
 *   TCPP02 OCP does. v17 closed the gate with REF = 5 V (0x1A4): a 5 V step across a switch with no gate-slew capacitor (the DS section 7.5 inrush control; none on P1_GDP).
 *   Fix (pd.enable = 1 ports only, mailbox g.v16.gate_ref 0x4CC, default 0): PS_TPS holds the TPS at REF = gate_ref (0 = 0.8 V, TPS Table 7-4) behind the open switch, PS_GATE closes
 *   the TCPP02 gate there (step ~0.8 V instead of ~5 V), PS_RISE ramps REF to 0x1A4 through the closed switch with pd.ref_step / pd.step_ms (20 LSB = 0.2 V per 2 ms, the same slew
 *   as every PD transition). First REF write 5 ms after the GDP write (TON 3 ms max). PS_RISE leaves for PS_ON when the ramp is done and VBUS >= 4.5 V (300 ms after the ramp ends,
 *   absolute guard 1500 ms). Side effect: attach to VBUS >= 4.5 V takes ~0.1 s instead of ~0.5 s (the 0.42 s 5-LSB / 5 ms pre-gate ramp is gone). gate_ref >= 0x1A4 = v17 order,
 *   pd.enable = 0 = v11 order, always (differential test unchanged).
 *   Unverified on the bench: the TCPP02 gate driver is specified for VBUSc 5..20 V only (VGS 4.5..5.5 V, DS Table 6); if it does not turn the FET on at 0.8 V, the FET conducts when the
 *   ramp has raised the source far enough (never worse than v17); gate_ref = 0x1A4 restores the v17 sequence at run time.
 *   Diagnostics: g.v16.cc_stat[p] (0x4F8 / 0x4FC) = (number of separate Rd-candidate runs << 16) | longest run in ms, PS_UNATT only, since arm. J3 / U7 bench: "UNATT, CC open, attaches 0" with
 *   the UNATT / UCPD2 / TCPP02 code byte-identical to v14..v17 (function text compared): cc_stat separates "Rd never present" (0) from "Rd comes and goes" (runs > 0, longest < ATTACH_MS 150).
 *   RAM layout unchanged (1280 B). version = 18.
 * v17 (2026-12-17): v16 + two bench fixes for the J2 TC_OCP_VBUS / ErrorRecovery loop:
 *   1. Boost-only tps_ilim_en_mask + rev1 J2 default (0x4C0 = 2: bit 0 = 0 for Port 1 / J2 boost workaround, bit 1 = 1 for Port 2 / J3):
 *      - TPS55289 Current_Limit_EN (IOUT_LIMIT bit 7) stays 1 at tps_start (5 V), gate close, PS_RISE, and whenever target VBUS <= 9000 mV
 *        (suppresses sub-ms 5 V inrush spikes from tripping TCPP02 OCP_VBUS). For a masked PD port with boot default g.ilim = 80, <= 9 V uses
 *        ilim = 127 (63.5 mV, ~3.5 A on rev1 J2 ~18 mR) so 5 V / 9 V pass out-of-the-box without raising J3's 4.0 A default or changing v11 mode.
 *      - Bit 7 = 0 is written only in PS_PDTRANS via pd_hv_gate() when target VBUS > 9000 mV (15 V / 20 V) and (tps_ilim_en_mask & (1 << p)) == 0.
 *      - Returning <= 9000 mV (PD transition down to 5 / 9 V before PS_ON / PS_RDY, or restart via tps_start) restores Current_Limit_EN = 1.
 *   2. do_detach() no longer zeroes g.ext2[p].consec_n immediately; it resets nc_run[p] = 0 so brief sink Rd drops between retries keep
 *      escalating ERR_HOLD_MS (100 -> 1000 -> 3000 ms) and latch in PS_PFAULT after MAX_RETRY. Sustained unplug (>= NOCC_RESET_MS = 1 s
 *      open CC in PS_UNATT) or stable PS_ON (>= OK_RESET_MS = 30 s) still resets consec_n = 0.
 *   RAM layout unchanged (1280 B, 0x000..0x4FF). pd.enable = 0 (v11 mode) unchanged. version = 17.
 * v16 (2026-12-17): v15 + J2 (U4) output-current-limit work-around and a software OCP on the TCPP02 IANA current.
 *   1. g.ilim clamp with pd.enable = 1 raised from 100 (50 mV) to 127 (0x7F = 63.5 mV, SLVSGA9A 7.6.2 bits 6:0 0000000b..1111111b =
 *      0..63.5 mV, 0.5 mV/LSB). Boot default 80 (40 mV) unchanged; with pd.enable = 0 the clamp stays 60 (v11 mode unchanged).
 *   2. g.tps_ilim_en_mask (0x4C0, default 3): bit p = 1 -> port p+1 gets IOUT_LIMIT = 0x80 | ilim (Current_Limit_EN = 1, bit 7 reset 1b);
 *      bit p = 0 -> IOUT_LIMIT = ilim (Current_Limit_EN = 0: the ISP-ISN output current limit loop of that TPS55289 is off, 7.3.14).
 *      The TPS55289 average inductor current limit (8 A typ., 7.3.10), hiccup SCP (7.3.16), OVP (7.3.15) and the TCPP02 hardware OCP_VBUS
 *      (RS7/RS8) are independent of this bit. STATUS OCP (bit 6) means "hits the current limit sensed at the ISP and the ISN pin" (7.6.7);
 *      SCP (bit 7) / OVP (bit 5) are still fatal at once in tps_monitor (unchanged).
 *   3. Software OCP per port on iout_ma (TCPP02 IANA, gain 42 V/V +-7 % = 39..45, 7.4/7.5): only in PS_ON with the gate closed (tc_wr = 0x1C)
 *      and PD active on the port. Threshold: g.sw_ocp_ma = 0 -> auto: explicit PD contract -> contract operating current + 500 mA, at most
 *      3500 mA; no explicit contract -> 3500 mA. g.sw_ocp_ma != 0 -> that value, clamped 500..5000 mA. Trip after g.sw_ocp_ms (default 50,
 *      0 -> 50, clamp 5..5000) ms of consecutive main-loop samples > threshold, timed by now_ms. Trip = F_SW_OCP 39, port-level
 *      (same enter_port_fault path as TPS_OCP / TC_OCP_VBUS: gate off, discharge, TPS off, ErrorRecovery). Not in PS_PDTRANS / PS_RISE / etc.
 *   RAM grows to 1280 B (0x4C0..0x4FF, v16 block). version = 16.
 * v15 (2026-12-17): v14 + two bench fixes found with the Anker 30 W power bank on J3.
 *   1. BQ76920 PROTECT1 (0x06) / PROTECT2 (0x07) are written and read back in every do_pass() (plan.md §16: RSNS = 0, RS4 1 mOhm):
 *      PROTECT1 = 0x0A (SCD_D 0x1 = 100 us, SCD_T 0x2 = 44 mV = 44 A), PROTECT2 = 0x54 (OCD_D 0x5 = 320 ms, OCD_T 0x4 = 19 mV = 19 A).
 *      v14 never wrote them: power-on PROTECT2 = 0x00 = OCD 8 mV / 8 ms (~8 A) tripped SYS_STAT OCD (0x01) at ~27 W on 15 V.
 *      A failed write / readback makes the pass fail (3 failed passes -> F_I2C, as any BQ I2C failure). BQ7692000 has no CRC.
 *   2. TCPP02 hardware protection (OCP_VBUS / OCP_VCONN / OVP_CC / OTP, reg 2 bits 1/0/4/3) opens its own gate: GDP acknowledge in reg 1 = 0.
 *      When reg 1 differs from the written byte, reg 2 is inspected first: with a protection flag the fault is that port-level flag
 *      (F_TC_OCP_VBUS 26 ... -> ErrorRecovery of this port); F_TC_ACK (global) only when reg 1 differs and reg 2 has no protection flag.
 *      v14 bench: 9 V on J3, reg2 = 0x82, reg1 = 0x18 (GDP = 0) vs written 0x1C -> global STAGE FAULT / TC_ACK.
 * v14 (2026-12-17): v13 + Fixed 15 V / 3 A (object position 3) and Fixed 20 V / 3 A (position 4) PDOs, offered only up to pd.max_mv (0x388):
 *   5000 = 5 V; 9000 (boot default) = 5 + 9 V; 15000 = 5 + 9 + 15 V; 20000 = 5 + 9 + 15 + 20 V; ANY other value = 9000. Read when a port reaches PS_ON
 *   after an attach (a change needs a re-plug / tc_cmd off-on). TPS REF codes (SLVSGA9A 7.6.1: VREF = 45 mV + REF x 0.5645 mV, INTFB 0.0564):
 *   5 V 0x1A4 (5.002 V), 9 V 0x334 (9.006 V), 15 V 0x58B (15.000 V), 20 V 0x780 (20.015 V, the DS Table 7-8 / VOUT_FULL 20 V code).
 *   The REF can go above 0x1A4 only through tps_write() -> ref_allowed() -> pd_hv_gate(): PS_PDTRANS, pd_tgt_ref == code of pd_hv_mv() (read with
 *   interrupts off: TRANS_PWR, Accept GoodCRC'd, offered position 2/3/4 with exactly 9/15/20 V), that voltage <= the pd.max_mv now, and REF <= that code;
 *   never above 0x780. VBUS windows per contract (transition done / ON low / ON high): 5 V 4.5-5.5 / 4.0 / 5.8, 9 V 8.4-9.8 / 7.5 / 10.2,
 *   15 V 14.0-16.3 / 12.5 / 17.0, 20 V 18.7-21.3 / 16.7 / 21.6 V; while a transition runs the high limit is the one of the higher of old / new voltage.
 *   g.ilim boot default 80 (40 mV / 10 mR): the v13 bench showed U4 (J2) hitting its IOUT limit at 1.62-1.64 A with 60 (30 mV) and not with 70 / 100.
 *   With pd.enable = 0 the clamp is still 60, so the v11 mode writes exactly the same IOUT_LIMIT byte (0xBC) as before.
 * v13 (2026-12-17): v12 with the ADC read one channel at a time (v12 bench: scan overrun shifted PACK_P into VBUS2 and stalled the main loop) and
 *   hr_req_seq raised at once when a Hard Reset starts; PS_PDTRANS aborted when the PE left the transition.
 * v12 (2026-12-17): USB PD SOURCE on top of v11 (pd.c protocol layer + source policy engine, pd_phy.c UCPD PHY + TIM7 tick).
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
#define F_SW_OCP 39u        /* v16: software OCP: iout_ma (TCPP02 IANA) above the threshold for sw_ocp_ms in a row while PS_ON */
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
#define RISE_RAMP_MAX_MS 1500u   /* v18: absolute guard for the whole ramp-through-switch (nominal ~70 ms; step_ms 20 x 21 steps = ~0.5 s) */
#define RISE_SETTLE_MS 5u   /* v18: ms after the GDP write before the first REF step of the ramp-through-switch (TCPP02 TON 1 ms typ / 3 ms max) */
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
#define ILIM_MAX_PD 127u    /* v16 (v12: 100), only with pd.enable = 1: TPS55289 IOUT_LIMIT bits 6:0 max 1111111b = 127 = 63.5 mV / 10 mR = 6.35 A (SLVSGA9A 7.6.2) */
#define REF_9V 0x334u       /* TPS Table 7-4: 011 00110100b = 508 mV; / 0.0564 = 9.007 V (bench tps-out v3, U5: 9.14 V) */
#define REF_15V 0x58Bu      /* v14: 1419 x 0.5645 + 45 = 846.03 mV; / 0.0564 = 15.000 V */
#define REF_20V 0x780u      /* v14: 1920 x 0.5645 + 45 = 1128.84 mV; / 0.0564 = 20.015 V; SLVSGA9A 6.5 VOUT_FULL (FS 03h, REF 0780h) 19.7..20.3 V. Absolute top: never above */
#define REF_MV(r) ((450000u + (uint32_t)(r) * 5645u) / 564u)   /* same formula as vout_for_ref(), for compile-time checks */
_Static_assert(REF_MV(REF_5V) == 5001u && REF_MV(REF_9V) == 9005u && REF_MV(REF_15V) == 15000u && REF_MV(REF_20V) == 20014u, "TPS REF codes");
_Static_assert(REF_5V < REF_9V && REF_9V < REF_15V && REF_15V < REF_20V && REF_20V <= 0x7FFu, "REF order / 11-bit field");
#define ILIM_DEF_PD 80u     /* v14 boot value of g.ilim: 40 mV / 10 mR = 4.0 A nominal. Bench v13 (J2, U4, 9 V, Tab S10+): ilim 60 -> OCP at 1.62..1.64 A,
                               70 and 100 clean at 1.59..1.75 A. U4 senses ISP at its VOUT pin ~10.5 mm before RS5 (fab netlist), so its real trip current is lower
                               than ilim x 50 mA; TCPP02 OCP (RS7/RS8, ~4.2 A) stays the independent hardware limit. Clamped to 60 when pd.enable != 1 */
_Static_assert(ILIM_DEF_PD > ILIM_MAX && ILIM_DEF_PD <= ILIM_MAX_PD, "ilim default");
#define VBUS_9_LO 8400      /* v12: PD 9 V transition done when VBUS is inside 8.4 .. 9.8 V on 3 reads in a row */
#define VBUS_9_HI 9800
#define VBUS_5_HI 5500      /* v12: PD 5 V transition done when VBUS is inside 4.5 .. 5.5 V on 3 reads in a row */
#define VBUS_9_LOW 7500     /* v12: ON window with a 9 V contract (3 low reads / one high read) */
#define VBUS_9_HIGH 10200
#define VBUS_15_LO 14000    /* v14: 15 V transition done inside 14.0 .. 16.3 V (3 reads); ON: 2 fast reads < 12.5 V or 3 slow reads -> F_TC_VBUS_LOW; one read > 17.0 V -> F_TC_VBUS_HIGH */
#define VBUS_15_HI 16300
#define VBUS_15_LOW 12500
#define VBUS_15_HIGH 17000
#define VBUS_20_LO 18700    /* v14: 20 V transition done inside 18.7 .. 21.3 V; ON low 16.7 V; ON high 21.6 V: below the SMCJ22A (D2/D3) 22 V stand-off and the TPS55289 OVP (22.5 V min) */
#define VBUS_20_HI 21300
#define VBUS_20_LOW 16700
#define VBUS_20_HIGH 21600
/* ADC headroom (R411/R412 100k over R421/R422 12k, VDDA 3.316 V): raw = mV x 49140 / 371392 -> 21.6 V = 2857, 22 V = 2910, 24.5 V (TPS OVP max) = 3241, full scale 4095 = 30.95 V */
_Static_assert((VBUS_20_HIGH * 49140) / 371392 < 4000, "VBUS ADC headroom at the 20 V high limit");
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
    uint32_t consec_n;     /* 0x04 consecutive port faults without a reset (v17: 1 s without Rd in PS_UNATT / 30 s PS_ON / latch clear) */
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
    uint32_t max_mv;      /* 0x388 WRITE: 9000 (default) = PDOs 5 + 9 V; 5000 = 5 V only; 15000 = 5 + 9 + 15 V; 20000 = 5 + 9 + 15 + 20 V; anything else = 9000 (v14) */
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
    uint32_t vbus_mv;     /* +0x0C voltage the main loop drives now (5000 / 9000 / 15000 / 20000) */
    uint32_t rdo_last;    /* +0x10 last Request data object */
    uint32_t counters;    /* +0x14 b7..0 CapsCounter, b15..8 HardResetCounter, b23..16 hard resets this attach, b26..24 tx MessageID, b31..28 last rx MessageID (0xF none) */
    uint32_t hdrs;        /* +0x18 b15..0 last rx header, b31..16 last tx header */
    uint32_t trans_ms;    /* +0x1C last transition: ms from the power request to VBUS in the window */
    uint32_t vbus_done_mv;/* +0x20 VBUS read when the last transition finished */
    uint32_t trans_n;     /* +0x24 transitions finished */
    uint32_t st[22];      /* +0x28 pd_stats_t: rx rx_bad dup tx tx_ok tx_fail retry tx_disc gcrc_stray caps req accept reject psrdy notsup sr_tx sr_rx hr_tx hr_rx erecov ignored err */
} pdport_t;               /* 0x80 */

/* v16 block, appended after pdp[2] (all earlier addresses unchanged) */
typedef struct {
    uint32_t tps_ilim_en_mask; /* 0x4C0 WRITE: v22 default 0: bit p = 1 -> port p+1 TPS55289 Current_Limit_EN = 1 at EVERY voltage (5/9/15/20 V), bit p = 0 -> Current_Limit_EN = 0 at every voltage (v17..v21: 2 = J3 on, J2 off only > 9 V) */
    uint32_t sw_ocp_ma;   /* 0x4C4 WRITE: software OCP threshold in mA, 0 (default) = auto (explicit contract: operating current + 500, max 3500; else 3500); else clamped 500..5000 */
    uint32_t sw_ocp_ms;   /* 0x4C8 WRITE: ms above the threshold in a row before F_SW_OCP, default 50, 0 = 50, clamp 5..5000 */
    uint32_t gate_ref;    /* 0x4CC WRITE (v18): TPS REF code at which the TCPP02 gate closes on a PD port; < 0x1A4: close there (0 = 0.8 V) and ramp to 5 V through the closed switch; >= 0x1A4 = v17 order (ramp to 5 V first, then close) */
    uint32_t thr_ma[2];   /* 0x4D0 threshold used by the last evaluation, port 1 / port 2 */
    uint32_t run_ms[2];   /* 0x4D8 ms the current has been above the threshold in a row (0 = not above / not evaluated) */
    uint32_t trip_n[2];   /* 0x4E0 F_SW_OCP trips since boot */
    uint32_t trip_ma[2];  /* 0x4E8 iout_ma at the last trip */
    uint32_t trip_thr_ma[2]; /* 0x4F0 threshold at the last trip */
    uint32_t cc_stat[2];  /* 0x4F8 (v18) per port since arm, PS_UNATT only: bits 31..16 = number of separate Rd-candidate runs, bits 15..0 = longest run in ms (saturates at 65535) */
} v16_t;                  /* 0x40 */

/* v20 block, appended after v16 (all earlier addresses unchanged; RAM 1296 B) */
#define ILIM_START_MS_MAX 400u
typedef struct {
    uint32_t ilim_start;     /* 0x500 WRITE: IOUT_LIMIT code (x 50 mA) applied on a PD port from tps_start through PS_RISE and the first ilim_start_ms of PS_ON, default 40 = 2.0 A, Current_Limit_EN = 1; 0 or >= the normal limit = off */
    uint32_t ilim_start_ms;  /* 0x504 WRITE: ms after PS_ON before the normal limit is restored, default 200, clamp 0..400 (a 5 V sink above the start limit makes the TPS flag OCP on every 100 ms read; ocp_fatal_n = 5 reads is fatal) */
    uint32_t ilim_start_run; /* 0x508 bit p = the start limit is on port p+1's TPS right now */
    uint32_t recap_n;        /* 0x50C live Source_Capabilities re-advertisements requested by a pd.max_mv change in PS_ON */
} v20_t;                   /* 0x10 */

/* v21 block, appended after v20 (all earlier addresses unchanged; RAM 1760 B). Per port: last PD transition metrics, first-fault forensic ring, last-fault snapshot. */
#define XF_RING 16u
typedef struct {
    uint32_t from_mv;        /* 0x00 voltage driven before the last PD transition request */
    uint32_t to_mv;          /* 0x04 requested voltage */
    uint32_t wait_ms;        /* 0x08 Accept GoodCRC'd (PE_TRANS_WAIT entered) -> first REF write: tSrcTransition (30 ms) + 1..2 loop passes */
    uint32_t steps;          /* 0x0C REF writes of that transition */
    uint32_t ramp_ms;        /* 0x10 first REF write -> VBUS in the window (transition done) */
    uint32_t peak_ma;        /* 0x14 largest 1 ms IANA sample (iout_ma) between request and done */
    uint32_t vmin_mv;        /* 0x18 lowest 1 ms VBUS sample, same interval */
    uint32_t vmax_mv;        /* 0x1C highest 1 ms VBUS sample, same interval */
    uint32_t result;         /* 0x20 0 none yet, 1 running, 2 done, 3 faulted before done */
    uint32_t n_ocp_vbus;     /* 0x24 TC_OCP_VBUS port faults since boot */
    uint32_t trip_code;      /* 0x28 code of the last port fault */
    uint32_t trip_state;     /* 0x2C at that fault: port state | PE state << 8 | TPS ts_state << 16 */
    uint32_t trip_ref;       /* 0x30 TPS REF last written */
    uint32_t trip_vbus_mv;   /* 0x34 last 1 ms VBUS sample */
    uint32_t trip_iout_ma;   /* 0x38 last 1 ms IANA sample */
    uint32_t trip_since_req; /* 0x3C ms since the PD transition request (0 = no transition running) */
    uint32_t trip_since_on;  /* 0x40 ms since PS_ON entry */
    uint32_t trip_since_step;/* 0x44 ms since the last REF write */
    uint32_t fast_n;         /* 0x48 faults caught by the 1 ms FLGn poll (the 100 ms port_slow would see them 0..100 ms later) */
    uint32_t ring_n;         /* 0x4C 1 ms samples stored since the ring was last (re)armed; entry (n - 1) % 16 is the newest */
    uint32_t ring_frozen;    /* 0x50 1 = ring holds the FIRST fault of the current series (until consec_n returns to 0 / re-arm) */
    uint32_t first_code;     /* 0x54 code of that first fault */
    uint32_t first_state;    /* 0x58 trip_state of that first fault */
    uint32_t first_since_req;/* 0x5C trip_since_req of that first fault */
    uint32_t ring[XF_RING * 2u]; /* 0x60: per sample 2 words: [ms & 0xFFFF] << 16 | iout_ma ; [REF] << 16 | vbus_mv */
} xf_t;                    /* 0xE0 */
typedef struct {
    uint32_t fast_flg;       /* 0x510 WRITE: 1 (default) = poll FLGn every ms in PS_RISE / PS_ON / PS_PDTRANS of a PD port (0 = only the 100 ms port_slow) */
    uint32_t rsv[3];         /* 0x514 */
    xf_t     xf[2];          /* 0x520 port 1, 0x600 port 2 */
} v21_t;                   /* 0x1D0 */

/* v22 block, appended after v21 (all earlier addresses 0x000..0x6DF unchanged; RAM 1792 B) */
typedef struct {
    uint32_t fpwm;           /* 0x6E0 WRITE: 1 (default) = a PD port's TPS55289 runs MODE = 0xA2 (OE, HICCUP, FPWM bit 1); 0 = 0xA0 (PFM). Read when the TPS is started (tps_start). Non-PD ports: always 0xA0 */
    uint32_t pack_max_mv;    /* 0x6E4 highest PACK_P (ADC, 100 ms) since a port was armed: FPWM lets the TPS return energy to PACK_P when VOUT is lowered into a light load (SLVSGA9A 7.4.1) */
    uint32_t long_retry_n[2];/* 0x6E8 ErrorRecovery attempts after the 4th consecutive RECOVERABLE fault (hold RECOV_LONG_MS), port 1 / port 2 */
    uint32_t rsv[4];         /* 0x6F0 */
} v22_t;                   /* 0x20 */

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
    uint32_t ilim;        /* 0xB8 WRITE: IOUT_LIMIT code (x 0.5 mV across 10 mR = x 50 mA), v14 default 80 = 4 A; v16 clamp 1..127 with pd.enable = 1, 1..60 otherwise */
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
    v16_t    v16;         /* 0x4C0 (v16) current-limit mask, software OCP parameters and per-port software OCP telemetry */
    v20_t    v20;         /* 0x500 (v20) start-up current limit, live max_mv re-advertisement counter */
    v21_t    v21;         /* 0x510 (v21) PD transition metrics, first-fault ring, 1 ms FLGn poll */
    v22_t    v22;         /* 0x6E0 (v22) FPWM, PACK_P maximum, bounded ErrorRecovery retries */
} pd_state_t;             /* 1792 bytes */

_Static_assert(sizeof(port_t) == 0xA0, "port_t");
_Static_assert(sizeof(diag_t) == 0x60, "diag_t");
_Static_assert(sizeof(arm_t) == 0x20, "arm_t");
_Static_assert(sizeof(ext_t) == 0x20, "ext_t");
_Static_assert(sizeof(ext2_t) == 0x20, "ext2_t");
_Static_assert(sizeof(ext3_t) == 0x20, "ext3_t");
_Static_assert(sizeof(pd_state_t) == 1792, "size");
_Static_assert(offsetof(pd_state_t, v22) == 0x6E0 && sizeof(v22_t) == 0x20, "v22");
_Static_assert(offsetof(pd_state_t, v21) == 0x510 && sizeof(xf_t) == 0xE0 && sizeof(v21_t) == 0x1D0, "v21");
_Static_assert(offsetof(pd_state_t, v20) == 0x500 && sizeof(v20_t) == 0x10, "v20");
_Static_assert(sizeof(v16_t) == 0x40, "v16_t");
_Static_assert(offsetof(pd_state_t, v16) == 0x4C0, "v16");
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
static uint32_t ts_tgt[2];            /* v18: REF code at which PS_TPS ends (REF_5V = v17 order, gate_ref = close the gate there and ramp in PS_RISE) */
static uint32_t pd_cur_mv[2] = {5000u, 5000u}, pd_tgt_mv[2], pd_tgt_ref[2], pd_pwr_seen[2], pd_hr_seen[2], pd_t0[2], pd_last_step[2], pd_settle_t0[2], pd_ok_run[2], pd_hr_t0[2];
static uint32_t ilim_max(void) { return (g.pd.enable == 1u) ? ILIM_MAX_PD : ILIM_MAX; }
static int pd_hv_gate(uint32_t p);
static int ref_allowed(uint32_t p, uint32_t ref);
static int ilim_off_allowed(uint32_t p);
static uint8_t tps_ilim_byte(uint32_t p, uint32_t mv)
{
    (void)mv;
    uint32_t il = g.ilim;
    if (il < 1u) il = 1u;
    if (il > ilim_max()) il = ilim_max();
    if (pd_act[p] && (((g.v16.tps_ilim_en_mask >> p) & 1u) == 0u)) return (uint8_t)il;   /* v22: Current_Limit_EN = 0 at every voltage (bench v21: EN = 1 clamped VBUS at 5.2 V / 2.65 A during 5 -> 9 V) */
    return (uint8_t)(0x80u | il);
}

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
/* v15: BQ76920 current protection (SLUSBK2I Tables 8-9/8-10), plan.md thresholds, RSNS = 0, sense resistor RS4 1 mOhm.
 *   PROTECT1 0x06: bit7 RSNS = 0, bits 4:3 SCD_DELAY = 0x1 (100 us), bits 2:0 SCD_THRESH = 0x2 (44 mV = 44 A)  -> 0x0A
 *   PROTECT2 0x07: bits 6:4 OCD_DELAY = 0x5 (320 ms), bits 3:0 OCD_THRESH = 0x4 (19 mV = 19 A)               -> 0x54 */
#define BQ_PROTECT1 0x0Au
#define BQ_PROTECT2 0x54u
/* Whitelisted writes ONLY:
 *   0x06 PROTECT1 only BQ_PROTECT1, 0x07 PROTECT2 only BQ_PROTECT2 (v15)
 *   0x00 SYS_STAT (write-1-to-clear, bits 5:0 only)
 *   0x04 SYS_CTRL1 (ADC_EN / TEMP_SEL only, SHUT bits 0)
 *   0x05 SYS_CTRL2 only 0x00 (all off) or 0x02 (DSG_ON). CHG_ON (bit 0) is NEVER written as 1. */
static int bq_write(uint8_t reg, uint8_t val)
{
    if (reg == 0x00) val &= 0x3Fu;
    else if (reg == 0x04) { if (val & ~0x18u) return 0; }
    else if (reg == 0x05) { if (val != 0x00u && val != 0x02u) return 0; }
    else if (reg == 0x06u) { if (val != BQ_PROTECT1) return 0; }   /* v15: only the plan.md value */
    else if (reg == 0x07u) { if (val != BQ_PROTECT2) return 0; }   /* v15 */
    else return 0;
    cur = I2C2;
    return i2c_writen(BQ_ADDR, reg, &val, 1);
}


/* TPS55289 / TCPP02 access on I2C1. Whitelists: TPS only 0x74/0x75 (REF <= 5 V, IOUT_LIMIT 1..60, VOUT_SR OCP_DELAY bits, MODE 0x20/0xA0/0x30, v22: 0xA2 on PD ports with fpwm = 1),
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
    else if (reg == 0x02u) { if ((!(d[0] & 0x80u) && !ilim_off_allowed(p)) || (d[0] & 0x7Fu) < 1u || (d[0] & 0x7Fu) > ilim_max()) return 0; }   /* v17: bit 7 = 0 only for masked port in PS_PDTRANS > 9 V via PD gate */
    else if (reg == 0x03u) { if (d[0] & ~0x30u) return 0; }
    else if (reg == 0x06u) { if (d[0] != 0x20u && d[0] != 0xA0u && d[0] != 0x30u && !(d[0] == 0xA2u && pd_act[p] && g.v22.fpwm == 1u)) return 0; }   /* v22: 0xA2 = OE + HICCUP + FPWM, PD ports only */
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
static uint32_t tc_flag_fault(uint32_t r2);   /* v15 */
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
    /* v15: a protection event (OCP_VBUS / OCP_VCONN / OVP_CC / OTP) makes the TCPP02 open its gate by itself (GDP ack = 0) and set its flag
     * in register 2. That is this port's protection, not a lost acknowledge: report the flag (port-level). */
    uint8_t r2 = 0;
    if (tcpp_read(p, 2, &r2)) {
        g.port[p].tc_r2 = r2;
        uint32_t f = tc_flag_fault(r2);
        if (f) return f;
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

/* ---- ADC (v13): one single-channel conversion per channel, channels 0 (PA0 IANA1), 1 (PA1 IANA2), 8 (PB0 VBUS1), 9 (PB1 VBUS2), 10 (PB2 PACK). ----
 * v12 bench bug: the 5-channel scan ran without DMA and with OVRMOD = 0. When the 10 kHz TIM7 interrupt (added in v12) delayed the DR read past the end
 * of the next conversion (~11 us), that conversion was lost (overrun, RM0444 15.5.2: old data kept, new data discarded): the following reads returned the
 * next channels (PACK_P raw 2337 = 17.66 V landed in the VBUS2 slot -> false F_TC_VBUS_HIGH), and the last slot waited for an EOC that never came
 * (raw -1, ~600 ms main-loop stall -> PD power stage timeout -> Hard Reset, no PS_RDY).
 * v13: with one channel selected the sequence ends after its conversion (EOS, ADSTART cleared by hardware), so no further conversion can start and an
 * overrun is impossible however long an interrupt delays the read. Each conversion follows RM0444 Rev 6:
 *   CHSELR only while ADSTART = 0 (15.3.8); clear CCRDY, write CHSELR, wait CCRDY before ADSTART, otherwise ADSTART is ignored (15.3.12, 15.8.3);
 *   on any timeout ADSTP and wait until ADSTART = 0 (15.3.14), so the ADC is never left running.
 * Interrupts are never masked here. A failed channel returns -1 (as a v12 timeout did); no value of another channel can land in its slot. */
static int adc_ok;
static const uint8_t adc_ch[5] = {0u, 1u, 8u, 9u, 10u};
#define ADC_TMO 4000u        /* poll bound: a conversion takes ~11 us, CCRDY and ADSTP a few us; a stuck ADC costs at most a few ms per channel */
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
    ADC1->CHSELR = 1u << adc_ch[0];
    ADC1->ISR = 0xFFFFFFFFu;
    ADC1->CR |= ADC_CR_ADEN;
    t = TMO;
    while (!(ADC1->ISR & ADC_ISR_ADRDY) && --t) { time_update(); }
    adc_ok = t ? 1 : 0;
}
static void adc_stop(void)           /* ADSTP procedure, bounded; also used when ADSTART is still set from an earlier aborted conversion */
{
    if (ADC1->CR & ADC_CR_ADSTART) {
        ADC1->CR |= ADC_CR_ADSTP;
        uint32_t t = ADC_TMO;
        while ((ADC1->CR & (ADC_CR_ADSTART | ADC_CR_ADSTP)) && --t) { time_update(); }
    }
}
static int32_t adc_one(uint32_t ch)
{
    uint32_t t;
    if (ADC1->CR & ADC_CR_ADSTART) adc_stop();
    if (ADC1->CR & ADC_CR_ADSTART) return -1;
    ADC1->ISR = ADC_ISR_CCRDY;                                   /* rc_w1 */
    ADC1->CHSELR = 1u << ch;
    t = ADC_TMO;
    while (!(ADC1->ISR & ADC_ISR_CCRDY) && --t) { time_update(); }
    if (!t) return -1;                                           /* nothing started */
    ADC1->ISR = ADC_ISR_EOC | ADC_ISR_EOS | ADC_ISR_OVR;
    ADC1->CR |= ADC_CR_ADSTART;
    t = ADC_TMO;
    while (!(ADC1->ISR & ADC_ISR_EOC) && --t) { time_update(); }
    if (!t) { adc_stop(); return -1; }
    if (!(ADC1->CR & ADC_CR_ADSTART) && (ADC1->ISR & ADC_ISR_EOS) && !(ADC1->ISR & ADC_ISR_OVR))
        return (int32_t)(ADC1->DR & 0xFFFu);                     /* DR read clears EOC */
    (void)ADC1->DR;                                              /* sequence not finished as a single conversion, or overrun: discard */
    adc_stop();
    return -1;
}
static void adc_scan(int32_t out[5])
{
    for (int i = 0; i < 5; i++) out[i] = -1;
    if (!adc_ok) return;
    for (int i = 0; i < 5; i++) out[i] = adc_one(adc_ch[i]);
}

/* ---- state ---- */
static uint32_t applied_cmd, cmd_start_ms, last_refresh, pchg_start_ms, pchg_end_ms, dsg_set_ms;
static int dsg_wanted, i2c_fail_run;
static uint32_t ts_state[2], ts_last_step[2], ts_en_ms[2], ts_fail_run[2], ts_sr[2], ts_int_run[2], ts_hold_ms[2], ts_last_mon[2];
static uint8_t ts_ilim[2], ilim_start_act[2], ts_mode[2];
static uint32_t pd_adv_mv[2], ilim_start_t0[2];
static uint32_t st_since[2], deb_since[2], det_since[2], gate_ms[2], tc_fail[2], vlow_run[2], last_slow[2];
static uint8_t deb_pend[2], det_pend[2], ucpd_on[2], dis_run[2], pf_gone[2];
static uint32_t rise_t0[2], cc_run_t0[2], cc_runs[2], cc_run_max[2];   /* v18: PS_RISE timeout base; UNATT Rd-candidate run statistics */
static uint8_t cc_run_on[2], cc_run_pol[2];
static uint32_t dis_t0[2], chk_settle[2], vb0_ms[2], nc_since[2], on_since[2], chk_t0[2], chk_wr0[2];   /* chk_settle = start of the 20 ms vSafe0V window (v9) */

/* ---- v21: PD transition metrics + forensic ring (1 ms samples of the IANA / VBUS reads the main loop does anyway) ---- */
static uint32_t xf_req_t0[2], xf_step_t0[2], xf_wait_t0[2];
static uint8_t xf_wait_on[2];
static uint8_t flg_prev[2];
static void xf_unfreeze(uint32_t p)
{
    volatile xf_t *x = &g.v21.xf[p];
    x->ring_frozen = 0u; x->ring_n = 0u; x->first_code = 0u; x->first_state = 0u; x->first_since_req = 0u;
}
static void xf_begin(uint32_t p, uint32_t to_mv)
{
    volatile xf_t *x = &g.v21.xf[p];
    int32_t vb = g.port[p].vbus_mv;
    x->from_mv = pd_cur_mv[p]; x->to_mv = to_mv; x->steps = 0u; x->wait_ms = 0u; x->ramp_ms = 0u; x->peak_ma = 0u;
    x->vmin_mv = (uint32_t)vb; x->vmax_mv = (uint32_t)vb; x->result = 1u;
    xf_req_t0[p] = xf_wait_on[p] ? xf_wait_t0[p] : now_ms; xf_wait_on[p] = 0u; xf_step_t0[p] = 0u;   /* the PE publishes the request after tSrcTransition: count from the Accept's GoodCRC */
}
static void xf_step(uint32_t p)
{
    volatile xf_t *x = &g.v21.xf[p];
    if (++x->steps == 1u) { x->wait_ms = now_ms - xf_req_t0[p]; xf_step_t0[p] = now_ms; }
}
static void xf_done(uint32_t p)
{
    volatile xf_t *x = &g.v21.xf[p];
    x->ramp_ms = x->steps ? (now_ms - xf_step_t0[p]) : 0u; x->result = 2u;
}
static void xf_sample(uint32_t p)
{
    volatile port_t *q = &g.port[p];
    volatile xf_t *x = &g.v21.xf[p];
    uint32_t st = q->state;
    if (!pd_act[p] || (st != PS_RISE && st != PS_ON && st != PS_PDTRANS)) return;
    if (st == PS_ON) {
        uint32_t ps = pd_pe[p].state;
        if (ps == PE_TRANS_WAIT) { if (!xf_wait_on[p]) { xf_wait_on[p] = 1u; xf_wait_t0[p] = now_ms; } }
        else if (ps != PE_TRANS_PWR) xf_wait_on[p] = 0u;
    }
    int32_t io = q->iout_ma, vb = q->vbus_mv;
    uint32_t iu = (io < 0) ? 0u : (io > 65535 ? 65535u : (uint32_t)io), vu = (vb < 0) ? 0u : (vb > 65535 ? 65535u : (uint32_t)vb);
    if (x->result == 1u) {
        if (iu > x->peak_ma) x->peak_ma = iu;
        if (vu < x->vmin_mv) x->vmin_mv = vu;
        if (vu > x->vmax_mv) x->vmax_mv = vu;
    }
    if (x->ring_frozen) return;
    uint32_t i = x->ring_n & (XF_RING - 1u);
    x->ring[2u * i] = ((now_ms & 0xFFFFu) << 16) | iu;
    x->ring[2u * i + 1u] = (ts_cur_ref[p] << 16) | vu;
    x->ring_n++;
}
static void xf_fault_snap(uint32_t p, uint32_t code)
{
    volatile port_t *q = &g.port[p];
    volatile xf_t *x = &g.v21.xf[p];
    if (!pd_act[p]) return;
    int32_t io = q->iout_ma, vb = q->vbus_mv;
    uint32_t req = (x->result == 1u) ? (now_ms - xf_req_t0[p]) : 0u;
    if (x->result == 1u) x->result = 3u;
    if (code == F_TC_OCP_VBUS) x->n_ocp_vbus++;
    x->trip_code = code;
    x->trip_state = q->state | ((uint32_t)pd_pe[p].state << 8) | (ts_state[p] << 16);
    x->trip_ref = ts_cur_ref[p];
    x->trip_vbus_mv = (vb < 0) ? 0u : (uint32_t)vb; x->trip_iout_ma = (io < 0) ? 0u : (uint32_t)io;
    x->trip_since_req = req; x->trip_since_on = now_ms - on_since[p]; x->trip_since_step = now_ms - pd_last_step[p];
    if (!x->ring_frozen) { x->ring_frozen = 1u; x->first_code = code; x->first_state = x->trip_state; x->first_since_req = req; }
}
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
    if (a[6] != BQ_PROTECT1 || a[7] != BQ_PROTECT2) {   /* v15: SCD/OCD thresholds (power-on defaults 0x00 / 0x00 = OCD 8 mV / 8 ms) */
        if (!bq_write(0x06, BQ_PROTECT1) || !bq_write(0x07, BQ_PROTECT2)) return 0;
        if (!bq_read(0x06, &a[6], 2)) return 0;
        if (a[6] != BQ_PROTECT1 || a[7] != BQ_PROTECT2) return 0;
    }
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
static void ilim_start_set(uint32_t p, uint32_t on)
{
    ilim_start_act[p] = (uint8_t)on;
    if (on) g.v20.ilim_start_run |= 1u << p; else g.v20.ilim_start_run &= ~(1u << p);
}
static uint8_t ilim_start_code(uint32_t p)                              /* v20: IOUT_LIMIT byte of the start-up limit, 0 = not used (non-PD port, disabled, or not below the normal limit) */
{
    uint32_t c = g.v20.ilim_start;
    if (!pd_act[p] || c == 0u) return 0u;
    if (c > ilim_max()) c = ilim_max();
    if (c >= (uint32_t)(tps_ilim_byte(p, 5000u) & 0x7Fu)) return 0u;
    return (uint8_t)(0x80u | c);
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
        ts_state[p] = 0; ilim_start_set(p, 0u);
        g.port[p].tps_stage = TS_OFF;
    }
}
static uint32_t gate_ref_for(uint32_t p)                                /* v18: REF at which this arm closes the gate (REF_5V = v17 / v11 order) */
{
    uint32_t r = g.v16.gate_ref;
    return (pd_act[p] && r < REF_5V) ? r : REF_5V;
}
static int tps_start(uint32_t p)
{
    volatile port_t *q = &g.port[p];
    q->tps_stage = TS_ACK;
    q->tps_status_or = 0;
    q->ocp_reads = q->ocp_run = q->ocp_max_run = q->int_low_reads = 0;
    ts_int_run[p] = 0; ts_cur_ref[p] = 0; ts_fail_run[p] = 0;
    ts_tgt[p] = gate_ref_for(p);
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
    ts_sr[p] = (g.ocp_delay > 3u) ? 0u : (g.ocp_delay << 4);
    uint8_t ref0[2] = {0x00u, 0x00u}, lim = tps_ilim_byte(p, 5000u);   /* v17: Current_Limit_EN = 1 at startup / 5 V */
    uint8_t sl = ilim_start_code(p);                                    /* v20: lower start-up limit (still Current_Limit_EN = 1) until ilim_start_ms after PS_ON */
    if (sl) lim = sl;
    ilim_start_set(p, sl != 0u);
    ts_mode[p] = (pd_act[p] && g.v22.fpwm == 1u) ? 0xA2u : 0xA0u;   /* v22: FPWM on PD ports */
    uint8_t sr = (uint8_t)ts_sr[p], mode = ts_mode[p];
    if (!tps_write(p, 0x00, ref0, 2) || !tps_write(p, 0x02, &lim, 1) || !tps_write(p, 0x03, &sr, 1)) { enter_port_fault(p, F_TPS_I2C); return 0; }
    if (!tps_read(p, 0x00, r, 8) || r[0] != 0x00u || r[1] != 0x00u || r[2] != lim || r[3] != sr) { enter_port_fault(p, F_TPS_READBACK); return 0; }
    ts_ilim[p] = lim;
    q->tps_ref = 0; q->tps_vout_mv = vout_for_ref(0);
    if (!tps_write(p, 0x06, &mode, 1)) { enter_port_fault(p, F_TPS_I2C); return 0; }   /* OE = 1, hiccup, v22 FPWM on PD ports (else PFM); output stays behind the open TCPP02 switch */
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
    if (nr > ts_tgt[p]) nr = ts_tgt[p];
    if (nr != ts_cur_ref[p]) {
        uint8_t d[2] = {(uint8_t)(nr & 0xFFu), (uint8_t)(nr >> 8)};
        if (!tps_write(p, 0x00, d, 2)) { if (++ts_fail_run[p] >= 3u) enter_port_fault(p, F_TPS_I2C); return; }
        ts_cur_ref[p] = nr; g.port[p].tps_ref = nr; g.port[p].tps_vout_mv = vout_for_ref(nr);
    }
    if (ts_cur_ref[p] >= ts_tgt[p]) { ts_state[p] = 2u; ts_hold_ms[p] = now_ms; g.port[p].tps_stage = TS_HOLD; }
}
/* v18: PS_RISE ramp of a PD port whose gate was closed at REF = gate_ref (< REF_5V). The TCPP02 closes with the TPS at ~0.8 V instead of 5 V, so the step across
 * the switch is ~0.8 V and the rest is charged at pd.ref_step LSB (10 mV) per pd.step_ms (default 20 LSB / 2 ms = 0.1 V/ms, the same slew as every PD transition).
 * First REF write RISE_SETTLE_MS after the GDP write: the TCPP02 VBUS turn-on time is 1 ms typ / 3 ms max (DS13787 Table 6). */
static void rise_ramp(uint32_t p)
{
    if (ts_cur_ref[p] >= REF_5V || (now_ms - gate_ms[p]) < RISE_SETTLE_MS) return;
    uint32_t st = g.pd.step_ms; if (st < 1u) st = 1u; if (st > 20u) st = 20u;
    if ((now_ms - ts_last_step[p]) < st) return;
    uint32_t k = g.pd.ref_step; if (k < 1u) k = 1u; if (k > 40u) k = 40u;
    uint32_t nr = (REF_5V - ts_cur_ref[p] > k) ? ts_cur_ref[p] + k : REF_5V;
    uint8_t d[2] = {(uint8_t)(nr & 0xFFu), (uint8_t)(nr >> 8)};
    if (!tps_write(p, 0x00, d, 2)) { if (++ts_fail_run[p] >= 3u) enter_port_fault(p, F_TPS_I2C); return; }
    ts_fail_run[p] = 0u; ts_last_step[p] = now_ms;
    ts_cur_ref[p] = nr; g.port[p].tps_ref = nr; g.port[p].tps_vout_mv = vout_for_ref(nr);
    if (nr >= REF_5V) { rise_t0[p] = now_ms; g.port[p].tps_stage = TS_HOLD; }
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
    if (ref != ts_cur_ref[p] || (r[6] & 0x82u) != (ts_mode[p] & 0x82u) || (r[4] & 0x83u) != 0x03u || r[3] != ts_sr[p]) { enter_port_fault(p, F_TPS_READBACK); return; }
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
        deb_pend[p] = 0; det_pend[p] = 0; tc_fail[p] = 0; vlow_run[p] = 0; dis_run[p] = 0; chk_settle[p] = 0; chk_win_run[p] = 0; pf_gone[p] = 0; nc_run[p] = 0; g.ext2[p].latched = 0; { g.ext2[p].consec_n = 0; xf_unfreeze(p); }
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
    case F_SW_OCP:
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
#define RECOV_LONG_MS 5000u  /* v22: ErrorRecovery hold from the 4th consecutive RECOVERABLE fault on (periodic retries while the sink stays) */
/* v22: port faults that are a transient or load condition of the attached sink: they never latch PS_PFAULT, the retries continue every RECOV_LONG_MS.
 * Everything else a port can raise (F_TPS_STATUS SCP/OVP, F_VBUS_LIVE, F_TC_VBUS_NOT0, F_TC_VBUS_HIGH, F_TC_OCP_VCONN, F_TC_OVP_CC, F_TC_OTP) keeps the v8 rule: latch after MAX_RETRY.
 * The shared-bus / unknown-state faults (F_TC_I2C, F_TC_ACK, F_TPS_I2C, F_TPS_NOACK/FS/READBACK, ...) are not port faults at all (global_port_fault, all off). */
static int recoverable_fault(uint32_t code)
{
    switch (code) {
    case F_TC_OCP_VBUS: case F_PD_VBUS: case F_TPS_OCP: case F_SW_OCP: case F_PD_ERECOV: case F_TC_VBUS_RISE: case F_TC_VBUS_LOW:
        return 1;
    default:
        return 0;
    }
}

static void enter_port_fault(uint32_t p, uint32_t code)
{
    volatile port_t *q = &g.port[p];
    volatile ext2_t *x = &g.ext2[p];
    uint32_t st = q->state;
    if (!port_level_fault(code) || !ucpd_on[p] || st == PS_OFF || st == PS_DETACH) { global_port_fault(p, code); return; }
    if (st == PS_PFAULT || st == PS_ERECOV) return;                    /* already shut down */
    xf_fault_snap(p, code);                                            /* v21: forensic snapshot before anything changes */
    pd_port_stop(p);                                                   /* v12: PE stopped, PHY off before VBUS goes away */
    q->fault = code;
    g.ext[p].pfault_n++; g.ext[p].pfault_last = code; x->last_code = code;
    uint32_t n = ++x->consec_n;
    port_set(p, PS_ERECOV);
    deb_pend[p] = 0; det_pend[p] = 0; pf_gone[p] = 0; vlow_run[p] = 0; dis_run[p] = 0; chk_settle[p] = 0; chk_win_run[p] = 0; nc_run[p] = 0;
    x->fault_disch_ms = vbus_off(p, 150u);                             /* ErrorRecovery requirement: VBUS removed and discharged first (Type-C 4.5.2.2.2.1: shall not drive VBUS) */
    if (g.off_fail & (1u << p)) { global_port_fault(p, F_TC_OFF_FAIL); return; }
    uint32_t e;
    if (n > MAX_RETRY && !recoverable_fault(code)) {                   /* too many in a row (hardware-safety class): latch. Low power keeps the CC visible so the sink removal can be seen */
        e = tcpp_set(p, unatt_byte());
        if (e) { global_port_fault(p, e); return; }
        x->latched = 1; x->latch_n++;
        port_set(p, PS_PFAULT);
        return;
    }
    e = tcpp_set(p, TC_HIB);                                           /* Hibernate (0x08): CC switches OFF = connector CC1c/CC2c open, so no Rp reaches the sink (DS Table 11); also the OCP recovery word (DS Table 13); gate off, no discharge */
    if (e) { global_port_fault(p, e); return; }
    if (n <= MAX_RETRY) x->hold_ms = ERR_HOLD_MS[n - 1u];
    else { x->hold_ms = RECOV_LONG_MS; g.v22.long_retry_n[p]++; }
    x->erecov_n++;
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
    q->detach_n++; q->cc_sel = 0; deb_pend[p] = 0; det_pend[p] = 0; nc_run[p] = 0;   /* v17: do not clear consec_n on brief detach; NOCC_RESET_MS in PS_UNATT or OK_RESET_MS in PS_ON clears it */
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
    if (g.tc_applied == 0u) { g.pack_min_mv = g.pack_mv; g.pack_low_run = 0; g.v22.pack_max_mv = (uint32_t)g.pack_mv; }
    q->fault = 0; q->vbus_max_mv = 0; q->iout_max_ma = 0; q->rise_ms = 0; q->flgn_odd = 0; q->cc_sel = 0; q->vconn_ra = 0;
    deb_pend[p] = 0; det_pend[p] = 0; tc_fail[p] = 0; vlow_run[p] = 0; dis_run[p] = 0; chk_settle[p] = 0; chk_win_run[p] = 0; pf_gone[p] = 0; nc_run[p] = 0; g.ext2[p].latched = 0; { g.ext2[p].consec_n = 0; xf_unfreeze(p); }
    q->vs_seen = 0; q->sr_and = 0xFFFFFFFFu; q->sr_or = 0; q->sr_n = 0;
    cc_run_on[p] = 0; cc_runs[p] = 0; cc_run_max[p] = 0; g.v16.cc_stat[p] = 0;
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
/* v14: contract voltage -> TPS REF code / VBUS limits. Only the four fixed voltages exist; anything else is treated as 5 V (REF_5V, 5 V windows). */
static uint32_t pd_mv_norm(uint32_t mv) { return (mv == 9000u || mv == 15000u || mv == 20000u) ? mv : 5000u; }
static uint32_t pd_ref_for_mv(uint32_t mv)
{
    return mv == 20000u ? REF_20V : (mv == 15000u ? REF_15V : (mv == 9000u ? REF_9V : REF_5V));
}
static int32_t pd_vb_on_high(uint32_t mv) { return mv == 20000u ? VBUS_20_HIGH : (mv == 15000u ? VBUS_15_HIGH : (mv == 9000u ? VBUS_9_HIGH : VBUS_HIGH_MV)); }
static int32_t pd_vb_on_low(uint32_t mv)  { return mv == 20000u ? VBUS_20_LOW : (mv == 15000u ? VBUS_15_LOW : (mv == 9000u ? VBUS_9_LOW : VBUS_LOW_MV)); }
static int32_t pd_vb_win_lo(uint32_t mv)  { return mv == 20000u ? VBUS_20_LO : (mv == 15000u ? VBUS_15_LO : (mv == 9000u ? VBUS_9_LO : VBUS_UP_MV)); }
static int32_t pd_vb_win_hi(uint32_t mv)  { return mv == 20000u ? VBUS_20_HI : (mv == 15000u ? VBUS_15_HI : (mv == 9000u ? VBUS_9_HI : VBUS_5_HI)); }
static uint32_t pd_max_mv_cfg(void)                                     /* v14: pd.max_mv, only the four exact values; anything else = 9000 (boot default) */
{
    uint32_t m = g.pd.max_mv;
    return (m == 5000u || m == 9000u || m == 15000u || m == 20000u) ? m : 9000u;
}
static int pd_hv_gate(uint32_t p)                                       /* the ONLY condition under which REF may go above 0x1A4 */
{
    uint32_t tgt = pd_tgt_ref[p];
    if (!pd_act[p] || g.port[p].state != PS_PDTRANS || tgt <= REF_5V || tgt > REF_20V) return 0;
    uint32_t m = __get_PRIMASK();
    __disable_irq();
    uint32_t mv = pd_hv_mv(&pd_pe[p]);                                  /* PE in TRANS_PWR, Accept GoodCRC'd, tSrcTransition elapsed, offered pos 2/3/4 = 9/15/20 V */
    __set_PRIMASK(m);
    if (mv == 0u || mv != pd_tgt_mv[p] || mv > pd_max_mv_cfg() || pd_ref_for_mv(mv) != tgt) return 0;
    return 1;
}
static int ref_allowed(uint32_t p, uint32_t ref)
{
    if (ref <= REF_5V) return 1;                                        /* v11 rule */
    if (ref > REF_20V || !pd_act[p]) return 0;                          /* v14: never above the 20 V code */
    if (ref < ts_cur_ref[p]) return 1;                                  /* lowering a REF that was raised through the gate */
    if (ref > pd_tgt_ref[p]) return 0;                                  /* v14: never above the code of the accepted voltage */
    return pd_hv_gate(p);
}
static int ilim_off_allowed(uint32_t p)
{
    return pd_act[p] && (((g.v16.tps_ilim_en_mask >> p) & 1u) == 0u);        /* v22: the mask decides, at every voltage and state of a PD port */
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
    pd_cur_mv[p] = 5000u; pd_low_run[p] = 0u; ilim_start_t0[p] = now_ms;
    if (pd_hr_wait[p]) { pd_hr_wait[p] = 0u; pd_cmd_hr_done(e, pd_hr_seen[p]); return; }   /* end of a Hard Reset cycle */
    pd_cfg_t c;
    uint32_t hr = g.pd.hr_max;
    c.rev = (uint8_t)((g.pd.rev == 2u) ? 2u : 3u);
    c.hr_max = (uint8_t)(hr < 1u ? 1u : (hr > 20u ? 20u : hr));
    c.max_mv = (uint16_t)pd_max_mv_cfg();                                /* v14: 5000 / 9000 / 15000 / 20000 */
    pd_adv_mv[p] = c.max_mv;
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
    if (ilim_start_act[p]) {                                            /* v20: start-up limit over: back to the normal limit / v17 boost policy for the voltage in force */
        uint32_t ms = g.v20.ilim_start_ms; if (ms > ILIM_START_MS_MAX) ms = ILIM_START_MS_MAX;
        if ((now_ms - ilim_start_t0[p]) >= ms) {
            uint8_t want = tps_ilim_byte(p, pd_cur_mv[p]);
            if (want != ts_ilim[p]) {
                if (!tps_write(p, 0x02, &want, 1)) { if (++ts_fail_run[p] >= 3u) { enter_port_fault(p, F_TPS_I2C); return 1; } return 0; }
                ts_ilim[p] = want; ts_fail_run[p] = 0u;
            }
            ilim_start_set(p, 0u);
        }
    }
    {   uint32_t mcfg = pd_max_mv_cfg();                                /* v20: pd.max_mv changed while the port is on: offer the new list (no tc_cmd 0 needed) */
        if (mcfg != pd_adv_mv[p]) { pd_adv_mv[p] = mcfg; pd_cmd_recap(e, mcfg); g.v20.recap_n++; }
    }
    uint32_t seq = e->pwr_req_seq;
    if (seq == pd_pwr_seen[p]) return 0;
    pd_pwr_seen[p] = seq;
    uint32_t mv = pd_mv_norm(e->pwr_req_mv);                            /* v14: 5000 / 9000 / 15000 / 20000 */
    pd_tgt_mv[p] = mv;
    pd_tgt_ref[p] = pd_ref_for_mv(mv);
    time_update();
    pd_t0[p] = now_ms; pd_last_step[p] = now_ms - 1000u; pd_ok_run[p] = 0u; pd_settle_t0[p] = now_ms;
    xf_begin(p, mv);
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
    {   /* v14: high limit of the higher of the voltage driven before and the target (20 -> 5 V: 21.6 V until PS_ON; 5 -> 9 V: 10.2 V) */
        uint32_t hv = pd_cur_mv[p] > pd_tgt_mv[p] ? pd_cur_mv[p] : pd_tgt_mv[p];
        if (q->vbus_mv > pd_vb_on_high(hv)) { enter_port_fault(p, F_TC_VBUS_HIGH); return; }
    }
    if (e->erecov_req) { enter_port_fault(p, F_PD_ERECOV); return; }
    if (e->hr_req_seq != pd_hr_seen[p]) { pd_hard_reset_cycle(p); return; }
    {   /* v13: the PE left the transition (Hard Reset, stop, Disabled ...): never finish it and never report power done (late PS_RDY) */
        uint32_t m = __get_PRIMASK(); uint32_t ps;
        __disable_irq();
        ps = e->state;
        __set_PRIMASK(m);
        if (ps != PE_TRANS_PWR && ps != PE_TRANS_WAIT) {
            pd_hard_reset_cycle(p);                                          /* VBUS to vSafe0V, then the attach path again */
            return;
        }
    }
    if ((now_ms - pd_t0[p]) > 400u) { enter_port_fault(p, F_PD_VBUS); return; }
    uint32_t tgt = pd_tgt_ref[p], cur = ts_cur_ref[p];
    if (cur != tgt) {
        uint32_t st = g.pd.step_ms; if (st < 1u) st = 1u; if (st > 20u) st = 20u;
        if ((now_ms - pd_last_step[p]) < st) return;
        uint32_t k = g.pd.ref_step; if (k < 1u) k = 1u; if (k > 40u) k = 40u;
        uint32_t nr = (tgt > cur) ? ((tgt - cur > k) ? cur + k : tgt) : ((cur - tgt > k) ? cur - k : tgt);
        if (nr > cur && (cand != q->cc_sel || !pd_hv_gate(p))) return;   /* never raise while the CC does not show the sink's Rd right now (detach pending) */                         /* gate closed: never raise; the PE hard-resets on its own timer */
        if (pd_tgt_mv[p] > 5000u && pd_hv_gate(p)) {                     /* v17/v22: apply the Current_Limit_EN mask (and drop the v20 start-up limit) before ramping above 5 V */
            uint8_t want_lim = tps_ilim_byte(p, pd_tgt_mv[p]);
            if (want_lim != ts_ilim[p]) {
                if (!tps_write(p, 0x02, &want_lim, 1)) { if (++ts_fail_run[p] >= 3u) enter_port_fault(p, F_TPS_I2C); return; }
                ts_ilim[p] = want_lim; ts_fail_run[p] = 0u; ilim_start_set(p, 0u);
            }
        }
        uint8_t d[2] = {(uint8_t)(nr & 0xFFu), (uint8_t)(nr >> 8)};
        if (!tps_write(p, 0x00, d, 2)) { if (++ts_fail_run[p] >= 3u) enter_port_fault(p, F_TPS_I2C); return; }
        pd_last_step[p] = now_ms; ts_fail_run[p] = 0u; xf_step(p);
        if (nr > REF_5V) g.pd.hv_writes[p]++;
        ts_cur_ref[p] = nr; q->tps_ref = nr; q->tps_vout_mv = vout_for_ref(nr);
        if (nr == tgt) pd_settle_t0[p] = now_ms;
        return;
    }
    int32_t lo = pd_vb_win_lo(pd_tgt_mv[p]), hi = pd_vb_win_hi(pd_tgt_mv[p]), v = q->vbus_mv;
    if (v >= lo && v <= hi) {
        if (++pd_ok_run[p] >= 3u) {
            if (pd_tgt_mv[p] <= 9000u && !(pd_tgt_mv[p] <= 5000u && ilim_start_act[p])) {   /* v17: restore Current_Limit_EN = 1 once VBUS settled <= 9 V, before PS_ON / PS_RDY (v20: a 5 V contract keeps the start-up limit until ilim_start_ms after PS_ON) */
                uint8_t want_lim = tps_ilim_byte(p, pd_tgt_mv[p]);
                if (want_lim != ts_ilim[p]) {
                    if (!tps_write(p, 0x02, &want_lim, 1)) { pd_ok_run[p] = 2u; if (++ts_fail_run[p] >= 3u) enter_port_fault(p, F_TPS_I2C); return; }
                    ts_ilim[p] = want_lim; ts_fail_run[p] = 0u; ilim_start_set(p, 0u);
                }
            }
            pd_cur_mv[p] = pd_tgt_mv[p];
            g.pdp[p].trans_ms = now_ms - pd_t0[p]; g.pdp[p].vbus_done_mv = (uint32_t)v; g.pdp[p].trans_n++;
            vlow_run[p] = 0u; pd_low_run[p] = 0u; xf_done(p);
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

/* ---- v16: software OCP on the TCPP02 IANA current (iout_ma), per port ---- */
#define SW_OCP_AUTO_MA 3500u   /* no explicit contract, and the cap of the auto threshold: below the TCPP02 OCP_VBUS minimum 35 mV / 10 mR = 3.5 A (DS13787 VTH_OCP_VBUS) */
#define SW_OCP_MARGIN_MA 500u
static uint32_t sw_since[2];
static uint8_t sw_run[2];
static uint32_t sw_ocp_threshold(uint32_t p)
{
    uint32_t c = g.v16.sw_ocp_ma;
    if (c != 0u) { if (c < 500u) c = 500u; if (c > 5000u) c = 5000u; return c; }
    if (pd_act[p] && pd_pe[p].explicit_contract) {
        uint32_t op = ((pd_pe[p].contract_rdo >> 10) & 0x3FFu) * 10u;   /* Fixed RDO b19..10 Operating Current, 10 mA units (USB PD Table 6.19) */
        uint32_t t = op + SW_OCP_MARGIN_MA;
        return (t > SW_OCP_AUTO_MA) ? SW_OCP_AUTO_MA : t;
    }
    return SW_OCP_AUTO_MA;
}
static void sw_ocp_reset(uint32_t p) { sw_run[p] = 0u; g.v16.run_ms[p] = 0u; }
static void sw_ocp_task(uint32_t p)
{
    volatile port_t *q = &g.port[p];
    /* only a PD-armed port in PS_ON with the gate closed (0x1C = Normal, GDP = 1) and a valid IANA sample; never in PS_PDTRANS (transition /
     * output capacitor charging), PS_RISE, PS_CHECK, OFF, detach, ErrorRecovery; never with pd.enable = 0 (v11 mode stays identical) */
    if (!pd_act[p] || g.fault || q->state != PS_ON || q->tc_wr != TC_GATE || q->iana_raw < 0) { sw_ocp_reset(p); return; }
    uint32_t thr = sw_ocp_threshold(p);
    g.v16.thr_ma[p] = thr;
    if (q->iout_ma <= (int32_t)thr) { sw_ocp_reset(p); return; }
    time_update();
    if (!sw_run[p]) { sw_run[p] = 1u; sw_since[p] = now_ms; }
    uint32_t run = now_ms - sw_since[p];
    g.v16.run_ms[p] = run;
    uint32_t ms = g.v16.sw_ocp_ms; if (ms == 0u) ms = 50u; if (ms < 5u) ms = 5u; if (ms > 5000u) ms = 5000u;
    if (run < ms) return;
    g.v16.trip_n[p]++; g.v16.trip_ma[p] = (uint32_t)q->iout_ma; g.v16.trip_thr_ma[p] = thr;
    sw_ocp_reset(p);
    enter_port_fault(p, F_SW_OCP);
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

    if (st != PS_UNATT) cc_run_on[p] = 0;                              /* v19: a cc_stat run is a continuous stretch of PS_UNATT samples; v18 kept it open across CHECK / ON / detach */
    if (st == PS_PDTRANS || st == PS_HRESET) { pd_task(p, cand); return; }   /* v12 */
    if ((st == PS_UNATT && !cand) || st == PS_TPS) {                  /* v7: not with a sink present in UNATT/CHECK: its charge is removed by the PS_CHECK discharge wait */
        if (q->vbus_mv > VBUS_LIVE_MV) { enter_port_fault(p, F_VBUS_LIVE); return; }
    }
    switch (st) {
    case PS_UNATT:
        if (cand) {                                                    /* v18 diagnostics: Rd-candidate runs (cc_stat) tell a Rd that comes and goes from a Rd that is never there */
            if (!cc_run_on[p] || cc_run_pol[p] != (uint8_t)cand) { cc_run_on[p] = 1; cc_run_pol[p] = (uint8_t)cand; cc_run_t0[p] = now_ms; cc_runs[p]++; }   /* v19: a flip CC1 <-> CC2 starts a new run (it restarts the attach debounce too) */
            uint32_t rl = now_ms - cc_run_t0[p]; if (rl > 0xFFFFu) rl = 0xFFFFu;
            if (rl > cc_run_max[p]) cc_run_max[p] = rl;
        } else cc_run_on[p] = 0;
        g.v16.cc_stat[p] = ((cc_runs[p] > 0xFFFFu ? 0xFFFFu : cc_runs[p]) << 16) | cc_run_max[p];
        if (!cand) {
            deb_pend[p] = 0; q->cc_sel = 0;
            if (!nc_run[p]) { nc_run[p] = 1; nc_since[p] = now_ms; }
            else if (g.ext2[p].consec_n && (now_ms - nc_since[p]) >= NOCC_RESET_MS) { g.ext2[p].consec_n = 0; xf_unfreeze(p); }   /* sink gone during ErrorRecovery */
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
        rise_t0[p] = now_ms;
        if (ts_cur_ref[p] < REF_5V) { ts_state[p] = 2u; q->tps_stage = TS_RAMP; }   /* v18: closed at REF = gate_ref, PS_RISE ramps to 5 V */
        port_set(p, PS_RISE);
        return; }
    case PS_RISE:
        if (detach_seen(p, cand)) { do_detach(p); return; }
        if (ts_cur_ref[p] < REF_5V) {                                  /* v18: ramp through the closed switch; VBUS is judged only when the ramp is done */
            rise_ramp(p);
            if (g.fault || q->state != PS_RISE) return;
            if ((now_ms - gate_ms[p]) > RISE_RAMP_MAX_MS) enter_port_fault(p, F_TC_VBUS_RISE);
            return;
        }
        if (q->vbus_mv >= VBUS_UP_MV) { q->rise_ms = now_ms - gate_ms[p]; q->attach_n++; vlow_run[p] = 0; on_since[p] = now_ms; port_set(p, PS_ON); if (pd_act[p]) pd_on_enter(p); return; }
        if ((now_ms - rise_t0[p]) > 300u) enter_port_fault(p, F_TC_VBUS_RISE);
        return;
    case PS_PFAULT:                                                    /* v7: gate off, TPS off, Low power; wait until the sink is gone (or was never there) */
        if (q->cc_sel != 0u && detach_seen(p, cand)) pf_gone[p] = 1;
        if ((now_ms - st_since[p]) < PFAULT_MIN_MS || q->vbus_mv >= VBUS_LIVE_MV) return;
        if (q->cc_sel != 0u && !pf_gone[p]) return;
        q->fault = 0; q->cc_sel = 0; deb_pend[p] = 0; det_pend[p] = 0; pf_gone[p] = 0; nc_run[p] = 0;
        g.ext2[p].latched = 0; { g.ext2[p].consec_n = 0; xf_unfreeze(p); }                 /* the sink was removed: forget the faults */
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
        if (q->vbus_mv > pd_vb_on_high(pd_cur_mv[p])) { enter_port_fault(p, F_TC_VBUS_HIGH); return; }   /* v14: 5.8 / 10.2 / 17.0 / 21.6 V */
        if (pd_act[p] && pd_cur_mv[p] > 5000u) {   /* v12: PD contract above 5 V: two main-loop reads (~1 ms each) below the ON low limit (7.5 / 12.5 / 16.7 V) = overload / brown-out */
            if (q->vbus_mv < pd_vb_on_low(pd_cur_mv[p])) { if (++pd_low_run[p] >= 2u) { enter_port_fault(p, F_TC_VBUS_LOW); return; } }
            else pd_low_run[p] = 0u;
        }
        if (pd_act[p] && pd_on_task(p)) return;                        /* v12: PD power request / hard reset / ErrorRecovery */
        if (g.ext2[p].consec_n && (now_ms - on_since[p]) >= OK_RESET_MS) { g.ext2[p].consec_n = 0; xf_unfreeze(p); }   /* stable attach: forget earlier faults */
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
        uint32_t f = (st == PS_PFAULT || st == PS_ERECOV) ? 0u : tc_flag_fault(r2);   /* the flag that caused the shutdown was already handled */
        if ((r1 & 0xB7u) != (q->tc_wr & 0xB7u)) {
            /* v15: reg 1 differs because the TCPP02 protection opened the gate (GDP ack = 0): the port-level flag, not global TC_ACK */
            enter_port_fault(p, f ? f : F_TC_ACK); return;
        }
        if (f) { enter_port_fault(p, f); return; }
        if (!q->flgn) q->flgn_odd++;                                   /* FLGn low without an error bit: counted only (VBUS_OK meaning is not documented) */
    }
    if (ts_state[p] != 0u) {
        tps_monitor(p);
        if (g.fault || q->state != st) return;                         /* v7: port-level fault moved the state */
    }
    if (st == PS_ON) {
        if (q->vbus_mv < pd_vb_on_low(pd_cur_mv[p])) { if (++vlow_run[p] >= 3u) { enter_port_fault(p, F_TC_VBUS_LOW); return; } }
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

static void flg_fast(uint32_t p)                                        /* v21: FLGn falling edge -> read TCPP02 reg 2 now instead of up to 100 ms later (port_slow) */
{
    volatile port_t *q = &g.port[p];
    uint32_t st = q->state;
    if (!pd_act[p] || !g.v21.fast_flg || (st != PS_RISE && st != PS_ON && st != PS_PDTRANS) || q->tc_wr != TC_GATE) { flg_prev[p] = 1u; return; }
    uint32_t lvl = (p == 0u) ? ((GPIOB->IDR >> 14) & 1u) : ((GPIOD->IDR >> 4) & 1u);
    uint32_t was = flg_prev[p];
    flg_prev[p] = (uint8_t)lvl;
    if (lvl || !was) return;
    uint8_t r2 = 0;
    if (!tcpp_read(p, 2, &r2)) return;
    uint32_t f = tc_flag_fault(r2);
    if (!f) return;
    g.v21.xf[p].fast_n++;
    enter_port_fault(p, f);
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
    g.version = 22;
    g.v21.fast_flg = 1u;
    g.v22.fpwm = 1u;
    g.v16.tps_ilim_en_mask = 0u; g.v16.sw_ocp_ma = 0u; g.v16.sw_ocp_ms = 50u; g.v16.gate_ref = 0u;
    g.v20.ilim_start = 0u; g.v20.ilim_start_ms = 0u;                     /* v22: no start-up limit (v20: 40 / 200 forced Current_Limit_EN = 1) */
    g.pd.enable = 1; g.pd.rev = 3; g.pd.max_mv = 9000; g.pd.step_ms = 2; g.pd.ref_step = 20; g.pd.hr_max = 5;
    pd_init(&pd_pe[0], 0u); pd_init(&pd_pe[1], 1u);
    g.step_ms = 5;
    g.ilim = ILIM_DEF_PD;                                   /* v14: 80; ilim_max() clamps it to 60 when pd.enable != 1 (v11 mode unchanged) */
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
        for (uint32_t p = 0; p < 2u; p++) { port_task(p); xf_sample(p); flg_fast(p); }
        if (pd_ever) for (uint32_t p = 0; p < 2u; p++) sw_ocp_task(p);   /* v16: after the port tasks, on the IANA sample read this pass */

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
                    if ((uint32_t)g.pack_mv > g.v22.pack_max_mv) g.v22.pack_max_mv = (uint32_t)g.pack_mv;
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
