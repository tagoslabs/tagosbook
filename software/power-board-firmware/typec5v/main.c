/* v74 (2026-12-26): Button while already DSG (charge, laptop off) raises SYS_EN — no all_off/precharge. Stop also wakes on PWR WKUP6 (PB5, active-low), not only EXTI. RAM 2336 B. version = 74.
 * v73 (2026-12-26): Stop must start from the button without a charger, and J5 must charge after reinsert (not 0 A with a live button). EXTI is not re-cleared every 16 ms; PB5 is sampled before WFI; any Stop exit holds 300 ms and re-reads jack / re-drives U11. Kick U11 whenever vsol is up and VAC is dead. RAM 2336 B. version = 73.
 * v72 (2026-12-26): J5 hunt only (no EN_MPPT full sweep — it collapses LBP, U11 stays off). Pulse U11 if vsol is up and VAC is dead. TCPP/TPS I2C still never all_off; port goes PS_OFF and re-arms, not buried. RAM 2336 B. version = 72.
 * v71 (2026-12-26): TCPP/TPS I2C (incl. unused J2) must not all_off SYS_EN or ignore the power button. AFE OCD/SCD/OV/XREADY/COLD/ALERT still block. Linux halt + short press restarts rails. RAM 2336 B. version = 71.
 * v70 (2026-12-26): SOC-NV must not write if the slot payload overlaps 0xD000 (v61+ CRC brick after reboot). Stop unchanged. RAM 2336 B. version = 70.
 * v69 (2026-12-26): JSON IAC/IBAT/pack scaled to LBP 20 V / 2 A (40 W). Hunt stays BQ units. RAM 2336 B. version = 69.
 * v68 (2026-12-26): TS warm/cool does not drop CE (JEITA derate only). Cold/hot still block. RAM 2336 B. version = 68.
 * v67 (2026-12-26): J5 hunt must not reset because J1 is empty. RAM 2336 B. version = 67.
 * v66 (2026-12-26): J5 IAC hunt like J1 — take what the source gives, ceiling 14 A (board). USB still ≤ 5 A. RAM 2336 B. version = 66.
 * v65 (2026-12-26): ICHG 14 A (board 200 W). USB input still IAC hunt ≤ 5 A. RAM 2336 B. version = 65.
 * v64 (2026-12-26): IAC_DPM live write (no full U1 cycle / CE drop). Hunt 1 s/step. CE falling edge with bus up caps and holds. RAM 2336 B. version = 64.
 * v63 (2026-12-26): IAC hunt: PD blip / IAC lag after replug is not a ceiling. Snap only after 3 no-follow ticks. Overload sag sets a cap, not hit. RAM 2336 B. version = 63.
 * v62 (2026-12-26): IAC hunt holds peak IAC minus a step after sag — does not walk back to PDO. 100 mA / 500 ms. RAM 2336 B. version = 62.
 * v61 (2026-12-26): IAC_DPM hunt — PDO is a floor, climb while IAC follows, hold on sag / no-follow. Any brick. ICHG 5 A. RAM 2336 B. version = 61.
 * v60 (2026-12-26): IAC_DPM = PDO current (not 90 %). J1 ICHG 5 A, U1 folds on IAC_DPM. No ICHG watt-guess / backoff. RAM 2336 B. version = 60.
 * v59 (2026-12-26): J1 IAC_DPM = 90 % of PDO before CE (J5 15 A). ICHG 85 % on boost. Recapture only on new PDO. JSON vusb/vac/ichg/pdo/iac_dpm/dpm/reg22/reg24. RAM 2336 B. version = 59.
 * v58 (2026-12-25): FAN 0 is manual 0 %, not auto (101 in fan_mode). RAM 2336 B. version = 58.
 * v57 (2026-12-25): split J7/J18 PWM. FAN1 SoC (M6T from Linux), FAN2 NTC curve. Manual holds; 80/60 C forces 100 % without clobbering mode. JSON fan2/m6_c/fw. RAM 2336 B. version = 57.
 * v56 (2026-12-23): Stop button is a short click, not a 200 ms lottery. Inner RTC WUT ~16 ms samples PB5 while gated (no INA/UART). Pin low or EXTI PB5 → SHORT this cycle (start on press). EXTI armed Cube-style, all RPR/FPR cleared. 2 s still returns for J5 ADC. RAM 2336 B. version = 56.
 * v55 (2026-12-23): Stop wake log + tap-in-sleep starts. After WFI restore I2C1_PU, 200 ms holdoff, TIM7/UCPD/USART off in Stop. EXTI PB5 while already released = SHORT. wake_src/wake_n in v43 rsv (RAM still 2336 B). version = 55.
 * v54 (2026-12-23): user-off Stop 1 (AFE stays NORMAL, not SHIP). EXTI PB5/PB3/PD9 + RTC WUT ~2 s. IWDG frozen in Stop (live OPTR IWDG_STOP=1). Gate I2C1_PU/NTC_BIAS/HOST_TX, INA226 PD. RAM 2336 B. version = 54.
 * v53 (2026-12-23): J1 PD contract latches VAC_DPM (never tracks sag / CE blink down). After the first match, sag does not drop U12 or re-pick SPR. Unplug 250 ms. DPM 80 % / idle-2 V (20 V → 16000). RAM 2336 B. version = 53.
 * v52 (2026-12-23): J1 does not load U12 until SRCCAP pick (best SPR 5/9/12/15/20 V) + PG at that voltage, or a 2 s non-PD timeout. PG alone is the 20 V default, not the best PDO. CH224 0x0A never 28 V/PPS/AVS. VAC_DPM after the contract. Unplug clears ICHG (no 1 A lock). RAM 2336 B. version = 52.
 * v51 (2026-12-22): leftover CHG_ON after charger unplug / CE block: drop CHG keep DSG, not F_CHG_ON/all_off. Live J1 unplug must not kill SYS_EN. RAM 2336 B. version = 51.
 * v50 (2026-12-22): TTE/TTF EWMA q-format, idle does not seed 0. Integer /DIV no longer freezes ~300 mA low after OTA. RAM 2336 B. version = 50.
 * v49 (2026-12-22): coulomb snapshot in flash (slot page before trailer), survives J4. Load TAMP then flash then OCV. Not 1 Hz. RAM 2336 B. version = 49.
 * v48 (2026-12-22): TTE/TTF = remaining mAh / slow pack_ma (same current as coulomb). No watts, no ±3 min hold. RAM 2336 B. version = 48.
 * v47 (2026-12-22): SOC display 1..99 nearest, 100 only full, rest OCV does not overwrite CC. RAM 2336 B. version = 47.
 * v46 (2026-12-22): warm OTA/REBOOT with leftover AFE CHG_ON: drop CHG keep DSG, not F_CHG_ON/all_off. RAM 2336 B. version = 46.
 * v45 (2026-12-22): BQ76920 CELLBAL1, one physical cell, map 1/2/3/5 never CB4. 3900/20 mV, rest 150/300 mA, duty 5 s/5 s. RAM 2336 B. version = 45.
 * v44 (2026-12-22): USART1 DUMP of `g` (2336 B). enter_fault black box: 8x32 B at end of meta page 7. JSON sys_stat/sc2/chg_reason/ce_block/gpio/last_fault. RAM layout unchanged. version = 44.
 * v43 (2026-12-21): BQ76920 coulomb counter (CC_EN). CC_READY drives AFE_ALERT and latches OVRD_ALERT 0x10 (Q34); on the live AFE 0x10 keeps ALERT asserted so PD9 may never rise. Handshake: W1C 0x90 (CC_READY|OVRD), 5 ms, W1C 0x10 again. Leftover 0x10 / PD9 while CC_EN is on is not F_SYS_STAT / F_ALERT / all_off. OCD/SCD/OV/XREADY still are. Kill-switch (CC_EN only) if W1C does not clear 0x80. SOC JSON. RAM 2336 B. version = 43.
 * v42 (2026-12-21): sample PD1 as input after reset (analog IDR is 0 even with C159 high), then ODR=1 before MODER=output. AUD_EN/FAN5V follow SYS_EN. version = 42.
 * v41 (2026-12-21): warm OTA reboot keeps SYS_EN/AUD_EN/FAN5V (outputs_init no longer drives PD1 low if C159/bootloader still high). During UPDATE, TIM7/UCPD IRQs off so 115200 fills the ring. version = 41.
 * v40 (2026-12-21): USART1 RX IRQ + 256 B ring and ORE/FE clear. v39 lost PING/UPDATE: 1-byte RDR overran during JSON/I2C and ORE stuck with RXNE=0. RAM stays 2272 B. version = 40.
 * v39 (2026-12-21): in-system firmware update over USART1 J16. Immortal 14 KB bootloader + two 56 KB slots, CRC-32, trailer last, 3-boot rollback. RAM stays 2272 B. version = 39. */
/* v38 (2026-12-21): autonomous J4 unplug / insert. Cold boot clears power-on DEVICE_XREADY, then recovers only a transient OVRD_ALERT / stuck PD9 while every power output is off, PF1 is OK and cells are in the safe window. Same W1C + bq_ship_reboot() path as cmd 8, bounded retries. OCD / SCD / OV / cold / UV-OV cells still block start. Idle OFF repeats the same recovery if 0x10 latches after boot. RAM stays 2272 B. version = 38. */
/* v37 (2026-12-21): BQ76920 SHIP wake. Live board: after SHIP, a 10 ms PC11 pulse left the AFE in SHIP with a permanent NACK; 50 ms woke it with SYS_STAT=0x00. bq_ship_reboot() waits 300 ms after SHIP, then up to 3 wakes: PC11 HIGH 50 ms, Hi-Z, 100 ms, bq_afe_init(). Cold boot retries a 50 ms PC11 pulse when do_pass() gets no answer. RAM stays 2272 B. version = 37. */
/* v36 (2026-12-21): one-shot BQ76920 SYS_STAT / PD9 recovery on a cold boot after XT60 J4 connect, only when cells and PF1 are safe and no hard AFE bit is set. all_off() resets pwr_state / sys_on / prod_sys_want so FAULT cannot stick the power automaton. cmd 0 / cmd 8 clear uv_hold when cells have recovered. RAM stays 2272 B. version = 36. */
/* v35 (2026-12-21): J1 ICHG from CH224Q CURRENT_DATA (I2C2 0x22/0x23 reg 0x50) with 95 % PDO power, or a 1000 mA soft start +500 mA / 500 ms when the PDO is unknown. J5 stays 5000 mA. CH224Q NACK does not set sticky ERR_NACK. RAM stays 2272 B. version = 35. */
/* v34 (2026-12-21): universal J1 charge from vusb_mv alone (no CH224 PD contract), auto VAC_DPM from idle J1 voltage, boot ICHG 5000 mA, live INA226 U14 telemetry in the former v33 rsv[4] at 0x8D0. pack_ma = chg_ibat_ma - sys_ma while DSG is on. BQ76920 CC_EN stays off: CC_READY asserted AFE_ALERT and latched OVRD_ALERT. RAM stays 2272 B. version = 34. */
/* v33 (2026-12-20): TagosBook autonomous production firmware on top of the bench-verified v32 nodes (BQ76920 PROTECT / SHIP, precharge -> DSG, TPS55289 + TCPP02 PD, BQ25756 J1/J5 break-before-make + MPPT, six temperatures).
 *   No timeout auto-off and no required SWD cmd to start. After 4S6P power the board stays OFF until J19 (PB5, active-low). Short press: SYS_EN=AUD_EN=FAN5V_EN=0, precharge -> DSG_ON with PACK_P >= 10.5 V, then FAN5V_EN, AUD_EN, SYS_EN.
 *   ON short press: btn_event for Linux, power stays. Hold >= 4 s: SYS_EN/AUD_EN/J2/J3/FAN5V_EN off, 50 ms, DSG off unless charging. AUD_EN never drops while SYS_EN is on; mute is AMP_SD (PA12) only.
 *   Charge from J1 / J5 runs with the laptop ON or OFF. Auto input from vusb_mv+ch224_pg and vsol_mv, J1 priority, 50 ms break-before-make, EN_MPPT on J5 only. LOOPBACK probe before J1 charge.
 *   J2/J3 auto-on with SYS_EN and DSG. F_VBUS_LIVE is local to that port. IWDG ~3 s, HardFault drops power rails and resets, I2C 9-clock recovery, UV does not latch. USART1 J16 115200 JSON 1 Hz.
 *   SWD mailbox cmd / tc_cmd / chg_in_sel stay for the bench. prod_en (0x890) = 0 restores the v32 mailbox-only path (host tests). RAM 2192 -> 2272 B. version = 33. */
/* v32 (2026-12-19): host-controlled VAC_DPM (BQ25756 REG0x08/09). Boot stays v31: J5, chg_mppt_en = 0, chg_ichg_ma = 1000, chg_vac_dpm_mv = 4200 (REG0x08/09 POR 0x0348, read and verified, not written on a clean start).
 *   chg_vac_dpm_mv (0x888, RW): 0 -> 4200 mV; otherwise clamp 4200..30000 and floor to 20 mV. code = (vac_dpm_mv / 20) << 2. 4200 -> 0x0348, 12000 -> 0x0960, 15000 -> 0x0BB8.
 *   REG0x15 = 0x0D is still the first write. While EN_MPPT = 1, VAC_DPM is the lower bound of the Full Panel Sweep and is still written and checked. RAM 2184 -> 2192 B. version = 32. */
/* v31 (2026-12-19): solar MPPT (BQ25756 REG0x1A) and charge current ICHG (REG0x02/03) are host-controlled. Boot behaviour stays v30:
 *   chg_in_sel = 0 (J5), chg_mppt_en = 0, chg_ichg_ma = 1000 (REG0x02/03 = 0x0050), REG0x1A stays 0x20 and is not written on a clean boot.
 *   chg_mppt_en (0x878, RW): 0 = off, 1 = on; > 1 ignored. EN_MPPT = 1 only while J5 is the active input (chg_in_sel == 0 and chg_in_active == 1). J1 or both off: MPPT stays off.
 *   chg_ichg_ma (0x87C, RW): 0 -> 14000 mA; otherwise clamp 400..14000 and floor to 50 mA. code = (ichg_ma / 50) << 2. REG0x15 = 0x0D is still the first write.
 *   While EN_MPPT = 1 the device owns the ADC: REG0x2B is neither checked nor rewritten, and REG0x1A readback ignores bit 7 FORCE_SWEEP.
 *   chg_ichg_reg (0x880) and chg_mpp_reg (0x884, REG0x1F/20) are read-only. RAM 2168 -> 2184 B, fields appended after vsol_mv. version = 31. */
/* v30 (2026-12-19): USB-C charge input J1 (U12 LM74800, U2 CH224Q) beside the v29 solar input J5. Default stays J5.
 *   PC1 (U3.14) -> R475 -> LM_EN_USB (R103 pull-down) -> U12.6. PC2 stays U11.6 for J5. PB3 (U3.57) = CH224_PG, open-drain, active LOW, R462 47k pull-up: input, no pull-down.
 *   PC4 = ADC_IN17 = ADC_VUSB, PC5 = ADC_IN18 = ADC_SOL, both 100k/10k (11:1), sampled every 100 ms.
 *   chg_in_sel (RAM 0x864, RW): 0 = J5 (PC2=1, PC1=0, boot default), 1 = J1 (PC1=1, PC2=0), 2 = both off, >2 ignored.
 *   A change stops charge first (PC0 LOW, CHG_ON off by the v27 path, DSG kept), drives PC1 and PC2 both LOW, waits >= 50 ms without blocking the main loop, and only then raises the selected pin. PC1 and PC2 are never HIGH together.
 *   RAM 2148 -> 2168 B: five fields appended to v26_t at 0x864. BQ25756 settings, thermal / current protection, cmd 3 and cmd 8 unchanged. version = 30. */
/* v29 (2026-12-18, bench-verified on a real 4S6P pack + 20 V / 1 A lab supply on J5; fab files 2026-11-30 FlyingProbeTesting.json + bom-final-1130.xlsx):
 *   (1) PC0 (CHG_CE_MCU) polarity inverted. U3.13 (PC0) -> R225 -> CHG_CE_DRV = Q26.1 (gate, R224 pull-down, D230 clamp); Q26 is a 2N7002 N-MOSFET (Q26.2 = GND, Q26.3 = CHG_CE = U1.7 /CE, pulled up to REGN by R122), so Q26 INVERTS:
 *   PC0 LOW -> Q26 off -> R122 pulls U1 /CE HIGH = charging DISABLED (boot, cmd 0, all_off(), enter_fault(), HardFault_Handler); PC0 HIGH -> Q26 on -> /CE LOW = charging ENABLED, only from chg_ctl_step() after SYS_CTRL2 reads back 0x03 (ce_allowed = 1).
 *   v25..v28 drove PC0 HIGH to "disable" and LOW to "enable": with ce_allowed = 1 U1 stayed at REG0x21 = 0x00 (not charging), and cmd 0 (PC0 HIGH) enabled it (REG0x21 = 0x03). Every PC0 write now goes through chg_ce_set(allow); outputs_init() drives ODR = 0 before MODER = output (no glitch).
 *   gpio_out bit 6 (RAM 0x30) still reads PC0 ODR: 0 at boot / charging disabled, 1 only while charging is enabled. (2) cmd 8: after the SYS_STAT write-1-to-clear a stuck OVRD_ALERT (SYS_STAT 0x10, e.g. after hot-plugging J6) is re-latched by the AFE: AFE_ALERT (U8.20) drives Q34 (Ciss ~ 630 pF) with
 *   R208 = 1 MOhm to BATT_N (tau ~ 0.63 ms), and the BQ76920 samples ALERT before the gate has discharged. When 0x10 is still set 5 ms after the clear, bq_ship_reboot() puts the BQ76920 into SHIP (SYS_CTRL1 0x00 -> 0x01 -> 0x02, allowed only inside this function, with the stage OFF, no DSG / CHG requested, PC0 LOW, PCHG_EN low),
 *   waits 150 ms (AFE_REGOUT and AFE_ALERT discharge), pulses PC11 (AFE_BOOT -> R209 -> U8.6 TS1) HIGH for 10 ms then Hi-Z as at boot, waits 50 ms and runs the standard init (PROTECT1 / PROTECT2, SYS_CTRL1 = 0x10, SYS_CTRL2 = 0x00, SYS_STAT cleared). The STM32 stays powered (V3V3). RAM layout unchanged (2148 B). version = 29. */
/* v28 (2026-12-18): make-before-break precharge -> DSG handover (cmd 3). Bench 2026-12-18 18:37..18:41 ET (BRINGUP-LOG.md): with the charger NTC fitted in J13 U1 (powered from PACK_P) pulls PACK_P down ~0.9..1.0 V per 200 ms once PCHG_EN is off,
 *   so the old 150 ms wait between PCHG_EN = 0 and pack_ok() ended in F_PACK_LOW. Now: (1) cmd 3, end of the 600 ms pulse (PCHG_PULSE_MS) with PCHG_EN still on: pack_ok() -> SYS_CTRL2 = 0x02 written and read back (DSG_ON set), dsg_wanted / dsg_set_ms / STG_DSG / FAN5V_EN exactly as
 *   before, and only THEN PCHG_EN = 0 (pchg_phase 2). pack_ok() false: PCHG_EN stays on and pack_ok() is checked every pass for at most PCHG_EXTRA_MS = 400 ms more (pulse <= 1000 ms), then PCHG_EN = 0 and F_PACK_LOW at once (no 2500 ms wait with a floating PACK_P).
 *   DSG write / readback failed: PCHG_EN = 0, then the v27 retry path (150 ms after the end, F_PACK_LOW after 2500 ms without pack_ok()). (2) cmd 2: unchanged, 600 ms then PCHG_EN = 0. cmd 4 never uses PCHG: unchanged. (3) PCHG_EN is high for PCHG_MAX_MS = 1000 ms at most, whatever the pass timing:
 *   pchg_guard() (every I2C wait, delay_ms, main loop, run_stage) drops the pin and pchg_task() raises F_PACK_LOW (cmd 3, no DSG yet). PCHG_EN is low first thing in all_off() (cmd change, cmd 0, timeout, every fault) and now also in HardFault_Handler. (4) RAM 2144 -> 2148 B: pchg_total_ms
 *   (ms PCHG_EN was high in the last precharge, 0 while one runs) appended to v26_t at 0x860; nothing moved. v26 / v27 charger gating, CHG_ON sequence unchanged. version = 28. */
/* v27 (2026-12-18): charge path through the BQ76920 CHG FET. The BMS FETs are high-side common-drain (BAT -> CHG bank -> BUS_MID -> DSG bank -> PACK_P): the CHG body diode conducts BAT -> BUS_MID only, so the charge current of
 *   U1 (CHG_OUT -> RS2 -> PACK_P) reaches the cells only with SYS_CTRL2 CHG_ON = 1 (bench 2026-12-18: DSG only PACK_P 11428 mV at BAT 12007 mV, 0x03 PACK_P 11986..11998 mV, SYS_STAT 0). The BQ76920 never sets CHG_ON / DSG_ON itself.
 *   (1) bq_write(0x05) accepts 0x00, 0x02 and 0x03; 0x01 (CHG without DSG) never. 0x03 only from the charge-enable sequence (chg_ctl_step, chg.h: seq_open). (2) F_CHG_ON = leftover CHG_ON while DSG is not wanted. Live leftover after CE block / unplug (requested already 0, DSG wanted): drop CHG keep DSG, not all_off. The two
 *   "force SYS_CTRL2 = 0x00" places (cmd 0 in run_stage, boot) write only when nothing is intended (no requested charge, no wanted DSG). (3) CE gating (chg.h): CHG_ON is no longer a block; the pack_mv rule is replaced by cells valid, every cell >= 2500 mV,
 *   stack (bat_mv_n5, independent of the FETs) 10000..16800 mV; every other v26 condition kept. (4) Charge enable: all CE conditions hold AND stage = DSG (SYS_CTRL2 0x02, pack_ok()): with CE HIGH write SYS_CTRL2 = 0x03, read it back = 0x03, only then CE LOW.
 *   DSG / precharge are never started for charging. (5) Charging: every poll (100 ms) SYS_CTRL2 != 0x03 (AFE cleared CHG_ON), SYS_STAT fault bit, or any CE block (checked every pass) -> CE HIGH first, then SYS_CTRL2 = 0x02 (0x00 when DSG is not wanted / SYS_STAT fault);
 *   restart earliest 1 s later and only while every condition holds again (OV / SYS_STAT stay latched as faults by run_stage). all_off() / enter_fault() / cmd change: CE HIGH first, then CHG_ON off; HardFault_Handler: CE HIGH, then a bounded best-effort
 *   CHG_ON off (keeps DSG exactly as v12..v26 left it). Boot: CE HIGH, SYS_CTRL2 = 0x00 as before. (6) plan.md 16.3: |IBAT| of U1 (REG0x2F, read every 100 ms while charging; no other charge current measurement exists in the firmware: INA226 U14 is on the system side,
 *   the BQ76920 coulomb counter is not enabled) > 16 A for more than 1 s -> CE HIGH, CHG_ON off, latched until cmd 0 / cmd 8 (CHG_R_OC). (7) RAM 2112 -> 2144 B: v26_t grows from 0x40 to 0x60 bytes (chg_on_requested 0x840, sys_ctrl2_rd 0x844, chg_state 0x848, chg_reason 0x84C,
 *   chg_starts 0x850, chg_stops 0x854, chg_ibat_ma 0x858, chg_oc_ms 0x85C); nothing moved. version = 27. */
/* v26 (2026-12-18): BQ25756 charger U1 (I2C2, 0x6B) configuration with readback and safe charge gating (chg.h; host test test/test_chg.c). Existing BMS FET, USB-C, PD and thermal logic untouched.
 *   (1) PC2 (U11 LM74700 EN, R104 pull-down) is driven push-pull HIGH at boot (ODR before MODER): U1 is powered from J5 only then. (2) When U1 ACKs: REG0x15 = 0x0D FIRST (WATCHDOG off: a 40 s expiry resets REG0x02 to 20 A and REG0x2B to 0x20),
 *   then REG0x00/01 = 0x001A (VFB 1556 mV, about 16.78 V), REG0x02/03 = 0x0050 (1.0 A), REG0x14 = 0x07 (EN_TERM = 0), REG0x2B = 0xA0 (ADC continuous); REG0x1A must read 0x20 (MPPT off, verified only); REG0x17 / 0x18 / 0x19 are never written.
 *   Every register is read back; a NACK or a mismatch = charger not OK. The configuration is re-read about every 1 s and rewritten when U1 lost power or reset. REG0x21..0x24 are polled every 100 ms, the raw ADC values (IAC, IBAT, VAC, VBAT, TS) every cycle.
 *   (3) PC0 (CE, active LOW) stays HIGH at boot exactly as in v25 and goes LOW only while ALL of these hold, re-evaluated every main-loop pass (HIGH at once otherwise, also in enter_fault() and the HardFault handler):
 *   configuration verified, PG_STAT = 1, TS_STAT = 000, no REG0x23 / 0x24 fault bits, BQ76920 answering with SYS_STAT clean / no ALERT / no cold trip / CHG_ON clear, pack_mv 12000..16800, every cell < 4.15 V, NTC1..3 valid and below ot_derate_dc (with the derate
 *   hysteresis), BQ76920 / STM32 die below their cut thresholds and no system thermal cutoff, g.fault == 0. RAM grows 2048 -> 2112 B: v26 block at 0x800 (struct v26_t), every earlier offset unchanged. version = 26. */
/* v25 (2026-12-18): (1) BQ25756 CE (U1.7, active LOW charge enable, EN_CHG resets to 1) was driven LOW at init = charging enabled on every MCU reset: PC0 (CHG_CE_MCU) is now driven HIGH (ODR before MODER) = charging disabled at boot; nothing in the firmware lowers CE.
 *   gpio_out bit6 (RAM 0x30) reads PC0 ODR and therefore reads 1 after boot. (2) Bench-agreed thermal defaults (decidegrees C): ot_derate 1100 / clr 1050, ot_port_cut 1200 / clr 1050, ot_board_cut 1200 / clr 1050; ot_bq 850 / 700 and ot_mcu 900 / 750 unchanged.
 *   The v24 text below states the v25 defaults for the three changed pairs. RAM layout unchanged (2048 B). version = 25. */
/* v24 (2026-12-18): hardware-safe thermal protection on top of v23's five temperature channels. NO fan, PWM, ADC-for-fan or power-default change (J18 FAN2 PWR stays 100 % from DSG_ON, J7 FAN1 off).
 *   RAM 2048 B: v24 block at 0x760 (0xA0 B, struct v24_t), 0x000..0x75F unchanged. Every threshold, ot_en, ot_debounce_n and ot_sensor_mode is read from RAM on EVERY evaluation (one per fresh NTC sample set, ~100 ms),
 *   so a bench at room temperature can lower a threshold with OpenOCD `mww` and watch the action, then raise it back and watch the recovery. Temperatures are decidegrees C (int16 range, 750 = 75.0 C).
 *   (1) Per port (NTC2 -> port 1 / J2, NTC3 -> port 2 / J3): soft derate at ot_derate_dc (v25 default 110 C): the port's advertised PD ceiling is capped to 5 V by the live Source_Capabilities re-advertisement of v20 (pd_cmd_recap, no VBUS
 *   shutdown, the other port is not touched; a port that attaches while derated is offered 5 V only); recovery at <= ot_derate_clr_dc (105 C). Hard cutoff at ot_port_cut_dc (120 C): only that port goes down through the v23 non-blocking
 *   JK_OFF job (tc_poll sees the port as not wanted); it stays off while its ot_cut_mask bit is set; at <= ot_port_clr_dc (105 C) the bit clears and, if tc_cmd still asks for the port, it arms again by itself.
 *   (2) System cutoff (both ports off, same path): NTC1 (charger / L1) >= ot_board_cut_dc 120 C, BQ76920 die >= ot_bq_cut_dc 85 C, STM32 die >= ot_mcu_cut_dc 90 C; clears only when every valid channel is <= its clear threshold (105 / 70 / 75 C).
 *   (3) Every trip / clear needs ot_debounce_n (default 5, clamp 1..50) consecutive samples; a shorter spike never acts. An invalid channel (open, short, read failed, TEMP_INVALID, BQ76920 in thermistor mode, stale BQ data) never trips anything.
 *   A port NTC invalid for ot_debounce_n samples sets its bit in ot_sensor_fault_mask; ot_sensor_mode 0 = flag only, 1 (default) = that port derated to 5 V, 2 = that port hard-cut. ot_en = 0 bypasses every action (peaks and flags still run) and clears an active derate / cut.
 *   The effective clear threshold is never above trip - 2.0 C (OT_MIN_HYST_DC), so a bench that lowers only a trip threshold below ambient cannot make the state flap. NTC_PERIOD_MS 250 -> 100: one fresh NTC sample set per evaluation. version = 24. */
/* v23 (2026-12-18): (1) NO MAIN-LOOP STALL ACROSS PORTS. Bench v22 (tc_cmd = 3, J2 = Anker 30 W, J3 = PD phone, 9 of 12 runs): the Anker's one brief CC detach ~30 ms after attach ran do_detach() -> vbus_off(300) -> tps_stop(),
 *   which blocked the one shared main loop for >= 300 ms (RAM dumps 210 ms apart: t_in_state frozen on BOTH ports); the phone on J3 sat in PE_TRANS_PWR with the 280 ms PD_T_PWR_LIMIT, missed it (err 0x4 -> Hard Reset, five times) and fell to
 *   PE_DISABLED (plain 5 V). Every other synchronous wait (ErrorRecovery vbus_off 150, Hard Reset vbus_off 150, ports_off, port_arm 20 ms, tps_start 5 + 10 ms, the tcpp_set acknowledge wait) had the same effect.
 *   v23: all of them are per-port timed states stepped from the main loop (job_step, tc_op, arm_step, tps_boot_step). The hardware sequence and deadlines of a port are exactly those of v22: TCPP02 0x58 (gate off + discharge, up to 3 writes 3 ms apart), TPS MODE 0x30,
 *   TPS EN low after 300 ms (detach / tc_cmd off) or 150 ms (ErrorRecovery, Hard Reset, fault all_off), VBUS < 0.8 V wait (650 ms from the start of the shutdown, 250 ms after the TPS stop for ports_off), then the TCPP02 mode write + acknowledge (3 ms, then 5 ms spacing, 4 reads).
 *   While one port's job runs the other port's port_task / pd_task / PE keep running every pass (~1 ms); no main-loop pass lasts longer than the I2C transactions it makes. Only all_off() (global fault, cmd change, timeout: every port goes down and DSG must stay on
 *   until the ports are discharged) drives the same jobs to completion synchronously (jobs_drain). Boot (TCPP02 Hibernate, AFE pulse, ADC calibration) is unchanged and still waits.
 *   (2) On-board temperature telemetry, RAM v23 block at 0x700 (96 B, RAM 1888 B), nothing below 0x700 moves: NTC1..NTC3 (MF52A103F3950, 10 k, B = 3950 K, PA4 / PA5 / PA6 = ADC_IN4 / 5 / 6, 10 k pull-up to NTC_BIAS = PD5) every 250 ms: PD5 high, sample 10 ms later (non-blocking),
 *   ratiometric R = 10 k x raw / (4095 - raw), Beta conversion by a 2.5 C LUT with linear interpolation (calc.h, <= 0.1 C against the exact formula over -40..+150 C); STM32G0B1 die temperature (ADC_IN12, TS_CAL1 / TS_CAL2 at 3.0 V) and VREFINT (ADC_IN13, VREFINT_CAL) -> VDDA;
 *   BQ76920 TS1 (0x2C / 0x2D) read in the existing 100 ms poll, SYS_CTRL1 stays 0x10 (TEMP_SEL = 0): TS1 is the BQ76920 DIE temperature (J12 / J13 pack NTCs are not connected yet). PACK / VBUS / IANA scaling untouched. Defaults of v22 unchanged (tps_ilim_en_mask 0, fpwm 1, bounded ErrorRecovery). version = 23. */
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
#include "chg.h"
#include "pd.h"
#include "pd_phy.h"
#include "prod.h"
#include "soc.h"
#include "soc_nv.h"
#include "bal.h"
#include "ota.h"
#include "ota_flash.h"
#include "blog.h"
#include "sys_hold.h"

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
#define F_CHG_ON 3u         /* v27: SYS_CTRL2 CHG_ON = 1 while the firmware has not requested charge */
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
_Static_assert(F_SYS_STAT == 2u && F_CELL_RANGE == 4u && F_COLD == 5u && F_ALERT == 6u, "prod_fault_blocks_start");
_Static_assert(F_TPS_NOACK == 12u && F_TPS_FS == 13u && F_TPS_READBACK == 14u && F_TPS_I2C == 19u, "keep_sys tps");
_Static_assert(F_TC_ID == 23u && F_TC_ACK == 24u && F_TC_I2C == 25u && F_TC_OFF_FAIL == 36u, "keep_sys tcpp");
/* off reasons (g.off_reason) */
#define OFF_BOOT 1u
#define OFF_CMD0 2u
#define OFF_TIMEOUT 3u
#define OFF_FAULT 4u

#define MIN_CELL_MV 2700
#define MAX_CELL_MV 4150
#define PACK_MARGIN_MV 2000 /* DSG only if PACK_P >= BAT - 2 V (unchanged) */
#define PCHG_PULSE_MS 600u
#define PCHG_EXTRA_MS 400u  /* v28: cmd 3 keeps PCHG_EN on this much longer while pack_ok() is false at the end of the pulse */
#define PCHG_MAX_MS (PCHG_PULSE_MS + PCHG_EXTRA_MS)   /* v28: hard limit for PCHG_EN = 1 in one precharge (all commands) */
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
#define PS_OFFING 12u       /* v23: tc_cmd took this port off: non-blocking shutdown job running (gate off + discharge, TPS off, Hibernate, UCPD off), then PS_OFF */
#define PS_ARM 13u          /* v23: port being armed: Hibernate + ID check, UCPD start, Low power, 20 ms snapshot (non-blocking), then PS_UNATT */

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

/* v23 block, appended after v22 (0x000..0x6FF unchanged; RAM 1888 B). Temperatures in 0.1 C. TEMP_INVALID (calc.h, -32768) = open / short / not measured. */
typedef struct {
    int32_t  ntc_raw[3];     /* 0x700 ADC_IN4 / 5 / 6 raw (PA4 NTC1 charger L1, PA5 NTC2 J2 L2, PA6 NTC3 J3 L3), -1 = read failed */
    int32_t  ntc_c10[3];     /* 0x70C 0.1 C, B = 3950 K; TEMP_INVALID when open / short / outside the LUT / read failed */
    uint32_t ntc_ohm[3];     /* 0x718 10 k x raw / (4095 - raw); 0 = short / failed, 0xFFFFFFFF = open */
    int32_t  mcu_ts_raw;     /* 0x724 ADC_IN12 raw (die temperature sensor), -1 failed */
    int32_t  vrefint_raw;    /* 0x728 ADC_IN13 raw (VREFINT), -1 failed */
    uint32_t vdda_mv;        /* 0x72C 3000 x VREFINT_CAL / vrefint_raw, 0 = invalid */
    int32_t  mcu_c10;        /* 0x730 30 C + 100 C x (ts_raw x VDDA / 3000 - TS_CAL1) / (TS_CAL2 - TS_CAL1), TEMP_INVALID = not valid */
    int32_t  bq_ts1_raw;     /* 0x734 BQ76920 TS1 ADC (0x2C / 0x2D, 14 bit), -1 = read failed */
    uint32_t bq_sys_ctrl1;   /* 0x738 BQ76920 SYS_CTRL1 as read (bit 4 ADC_EN, bit 3 TEMP_SEL; v23 keeps 0x10: TS1 = BQ76920 die temperature) */
    uint32_t bq_ts1_ohm;     /* 0x73C TEMP_SEL = 1 only: 10 k x V_TS / (3.3 V - V_TS); TEMP_SEL = 0: 0 */
    int32_t  bq_ts1_c10;     /* 0x740 TEMP_SEL = 0: die temperature 25 C - (V_TS - 1.2 V) / 4.2 mV; TEMP_SEL = 1: Beta 3950 thermistor; TEMP_INVALID = open / short / failed */
    uint32_t ntc_flags;      /* 0x744 NF_* bits (see below) */
    uint32_t rsv[6];         /* 0x748 */
} v23_t;                   /* 0x60 */
#define NF_BIAS      (1u << 0)           /* NTC_BIAS (PD5) was driven high during the last NTC sample set */
#define NF_OPEN(i)   (1u << (1u + (i)))  /* bits 1..3: NTCi raw >= NTC_OPEN_RAW (sensor open / not populated) */
#define NF_SHORT(i)  (1u << (4u + (i)))  /* bits 4..6: NTCi raw <= NTC_SHORT_RAW */
#define NF_TEMPSEL   (1u << 7)           /* BQ76920 SYS_CTRL1.TEMP_SEL as read: 0 = TS1 is the die temperature, 1 = external thermistor */
#define NF_RD(i)     (1u << (8u + (i)))  /* bits 8..10: ADC conversion of NTCi succeeded */
#define NF_MCU_OK    (1u << 11)          /* STM32 die temperature valid */
#define NF_VDDA_OK   (1u << 12)          /* VREFINT / VDDA valid */
#define NF_BQ_OK     (1u << 13)          /* BQ76920 TS1 read OK */
#define NF_BQ_OPEN   (1u << 14)          /* TEMP_SEL = 1 and TS1 at full scale (thermistor open) */
#define NF_BQ_SHORT  (1u << 15)          /* TEMP_SEL = 1 and TS1 near 0 V (thermistor short) */
#define NF_RANGE(i)  (1u << (16u + (i))) /* bits 16..18: NTCi neither open nor short but outside the LUT (< -40 C or > +150 C) */
#define NF_BQ_RANGE  (1u << 19)          /* thermistor mode: outside the LUT */

/* v24 block, appended after v23 (0x000..0x75F unchanged; RAM 2048 B = 512 words, mdw 0x20000000 512). WRITE = read live on every thermal evaluation. Temperatures in 0.1 C (int32 holding an int16 value, e.g. 750 = 75.0 C). */
typedef struct {
    uint32_t ot_en;               /* 0x760 WRITE: 1 (default) = thermal protection active; 0 = bypassed (peaks / flags still update, active derate / cut is cleared) */
    uint32_t ot_debounce_n;       /* 0x764 WRITE: consecutive evaluations (~100 ms each) for every trip and every recovery, default 5, clamp 1..50 */
    uint32_t ot_sensor_mode;      /* 0x768 WRITE: port NTC invalid / open / short for ot_debounce_n samples: 0 = flag only, 1 (default, any value > 2 too) = that port derated to 5 V, 2 = that port hard-cut */
    int32_t  ot_derate_dc;        /* 0x76C WRITE: port NTC >= this -> that port's PD ceiling 5 V, default 1100 */
    int32_t  ot_derate_clr_dc;    /* 0x770 WRITE: port NTC <= this -> derate cleared, default 1050 (effective value <= ot_derate_dc - 20) */
    int32_t  ot_port_cut_dc;      /* 0x774 WRITE: port NTC >= this -> that port off, default 1200 */
    int32_t  ot_port_clr_dc;      /* 0x778 WRITE: port NTC <= this -> port may come back, default 1050 (effective <= ot_port_cut_dc - 20) */
    int32_t  ot_board_cut_dc;     /* 0x77C WRITE: NTC1 (charger / L1) >= this -> both ports off, default 1200 */
    int32_t  ot_board_clr_dc;     /* 0x780 WRITE: default 1050 */
    int32_t  ot_bq_cut_dc;        /* 0x784 WRITE: BQ76920 die >= this -> both ports off, default 850 */
    int32_t  ot_bq_clr_dc;        /* 0x788 WRITE: default 700 */
    int32_t  ot_mcu_cut_dc;       /* 0x78C WRITE: STM32 die >= this -> both ports off, default 900 */
    int32_t  ot_mcu_clr_dc;       /* 0x790 WRITE: default 750 */
    uint32_t ot_active_mask;      /* 0x794 bit 0 / 1 = port 1 / 2 derated or cut, bit 2 = system cutoff */
    uint32_t ot_derate_mask;      /* 0x798 bit p = port p+1 PD ceiling capped to 5 V (temperature, or sensor fault with ot_sensor_mode 1) */
    uint32_t ot_cut_mask;         /* 0x79C bit p = port p+1 hard-cut (temperature, or sensor fault with ot_sensor_mode 2), bit 2 (OT_CUT_SYS) = system cutoff: both ports held off */
    uint32_t ot_sensor_fault_mask;/* 0x7A0 bit p = NTC of port p+1 (NTC2 / NTC3) invalid for ot_debounce_n samples, cleared after ot_debounce_n valid samples; kept in every mode */
    uint32_t ot_last_src;         /* 0x7A4 source of the last cutoff: 1 NTC1, 2 NTC2, 3 NTC3, 4 BQ76920 die, 5 STM32 die, 0x12 / 0x13 NTC2 / NTC3 sensor fault (mode 2); 0 = none yet */
    int32_t  ot_last_dc;          /* 0x7A8 temperature of that source at the trip (0 for a sensor fault) */
    uint32_t ot_trip_cnt[2];      /* 0x7AC per-port hard cutoffs since boot */
    uint32_t ot_sys_trip_cnt;     /* 0x7B4 system cutoffs since boot */
    uint32_t ot_derate_cnt[2];    /* 0x7B8 per-port derate events since boot (temperature or sensor fault) */
    int32_t  ot_max_ntc_dc[3];    /* 0x7C0 highest valid NTC1 / NTC2 / NTC3 since boot, -32768 = none yet */
    int32_t  ot_max_mcu_dc;       /* 0x7CC highest valid STM32 die temperature since boot */
    int32_t  ot_max_bq_dc;        /* 0x7D0 highest valid BQ76920 die temperature since boot */
    uint32_t ot_ticks;            /* 0x7D4 thermal evaluations since boot (one per fresh NTC sample set) */
    uint32_t rsv[10];             /* 0x7D8 */
} v24_t;                       /* 0xA0 */

/* v26 (0x800, 0x40 bytes): BQ25756 U1. Read-only telemetry, nothing here is written by the host. */
typedef struct {
    uint32_t cfg_ok;        /* 0x00 1 = U1 configuration verified by readback in the last completed check (cleared at once on a NACK, mismatch, rewrite or a check older than 2.5 s) */
    uint8_t  reg21, reg22, reg23, reg24;   /* 0x04..0x07 last REG0x21 charge status, REG0x22 (PG_STAT bit 7, TS_STAT bits 6:4), REG0x23, REG0x24 fault status */
    int32_t  vac_raw;       /* 0x08 REG0x31/32, 2 mV per LSB */
    int32_t  vbat_raw;      /* 0x0C REG0x33/34, 2 mV per LSB */
    int32_t  ibat_raw;      /* 0x10 REG0x2F/30, 2's complement, 2 mA per LSB */
    int32_t  ts_raw;        /* 0x14 REG0x37/38, 0.09765625 % of REGN per LSB */
    uint32_t ce_allowed;    /* 0x18 1 = PC0 driven HIGH (Q26 on, U1 /CE LOW: charging enabled), 0 = PC0 LOW (charging disabled) */
    uint32_t ce_block_mask; /* 0x1C why PC0 is LOW (charging disabled), CHG_B_* bits (0 when ce_allowed = 1) */
    int32_t  iac_raw;       /* 0x20 REG0x2D/2E, 2's complement, 0.8 mA per LSB */
    uint32_t cfg_writes;    /* 0x24 write sequences run since boot (U1 reset / power loss / first configuration) */
    uint32_t cfg_err;       /* 0x28 last failure: bits 7:0 step, bits 15:8 reason (1 NACK, 2 REG0x1A != 0x20, 3 readback mismatch after the writes); 0 = last cycle OK */
    uint32_t nack_cnt;      /* 0x2C U1 transactions that failed since boot */
    uint32_t cycles;        /* 0x30 configuration checks completed OK */
    uint8_t  rb15, rb14, rb1a, rb2b;       /* 0x34 last readbacks of REG0x15, REG0x14, REG0x1A, REG0x2B */
    uint16_t rb00, rb02;    /* 0x38 / 0x3A last readbacks of REG0x00/01 and REG0x02/03 */
    uint32_t rsv;           /* 0x3C */
    uint32_t chg_on_requested; /* 0x40 v27: 1 from just before the SYS_CTRL2 = 0x03 write until CHG_ON is written off again (F_CHG_ON is a fault only while this is 0) */
    uint32_t sys_ctrl2_rd;  /* 0x44 v27: SYS_CTRL2 as last read from the BQ76920 (100 ms poll or the readback after the 0x03 write) */
    uint32_t chg_state;     /* 0x48 v27: bit0 charging (CHG_ON + PC0 HIGH), bit1 every CE condition holds but stage DSG / SYS_CTRL2 0x02 / pack_ok() missing, bit2 over-current latch, bit3 restart hold-off */
    uint32_t chg_reason;    /* 0x4C v27: why the last charge stopped / did not start (sticky, cleared when charging starts): bit0 CE block, 1 AFE cleared CHG_ON / DSG_ON, 2 SYS_STAT fault, 3 stage / DSG / pack_ok lost, 4 over-current (latched until cmd 0 / 8), 5 0x03 write failed, 6 readback != 0x03, 7 all_off / enter_fault / cmd change */
    uint32_t chg_starts;    /* 0x50 v27: charge starts (0x03 read back, PC0 HIGH) since boot */
    uint32_t chg_stops;     /* 0x54 v27: charge stops (and failed starts) since boot */
    uint32_t chg_ibat_ma;   /* 0x58 v27: |IBAT| of U1 in mA at the last 100 ms read while charging (0 when not charging) */
    uint32_t chg_oc_ms;     /* 0x5C v27: how long the current has been above 16 A in a row (ms), 0 = not above */
    uint32_t pchg_total_ms; /* 0x60 v28: how long PCHG_EN (PC9) was high in the last precharge (0 while one is running); cmd 3 handover: ends right after DSG_ON read back */
    uint32_t chg_in_sel;    /* 0x64 v30 WRITE: 0 = J5 (default), 1 = J1, 2 = both inputs off; > 2 ignored */
    uint32_t chg_in_active; /* 0x68 v30: 0 = both off, 1 = J5, 2 = J1, 3 = break-before-make dead time */
    uint32_t ch224_pg;      /* 0x6C v30: 1 = PB3 LOW (CH224Q PD contract), 0 = PB3 HIGH */
    int32_t  vusb_mv;       /* 0x70 v30: J1 VBUS_IN_F in mV, PC4 / ADC_IN17, divider 11:1, every 100 ms */
    int32_t  vsol_mv;       /* 0x74 v30: J5 SOL_F in mV, PC5 / ADC_IN18, divider 11:1, every 100 ms */
    uint32_t chg_mppt_en;   /* 0x78 v31 WRITE: 0 = MPPT off (boot), 1 = MPPT on; > 1 ignored. Effective only on J5 */
    uint32_t chg_ichg_ma;   /* 0x7C v31 WRITE: charge current mA, boot 14000 (v65); 0 -> 14000; clamp 400..14000, floor 50 mA */
    uint32_t chg_ichg_reg;  /* 0x80 v31: last REG0x02/03 readback */
    uint32_t chg_mpp_reg;   /* 0x84 v31: last REG0x1F/20 VAC_Max_Power_Point_Detected */
    uint32_t chg_vac_dpm_mv;  /* 0x88 v32 WRITE: input voltage DPM mV, boot 4200; 0 -> 4200; clamp 4200..30000, floor 20 mV */
    uint32_t chg_vac_dpm_reg; /* 0x8C v32: last REG0x08/09 readback */
} v26_t;
#define OT_CUT_SYS 4u

/* v33 (0x890, 0x50 bytes): autonomous production state. Earlier offsets unchanged. */
typedef struct {
    uint32_t prod_en;       /* 0x00 RW boot 1: 0 = v32 mailbox-only (host tests / bench), 1 = autonomous */
    uint32_t sys_on;        /* 0x04 RO 1 = SYS_EN high */
    uint32_t btn_event;     /* 0x08 RO 0 none, 1 short press while ON (Linux soft poweroff), 2 long press */
    uint32_t loopback;      /* 0x0C RO bit0 J2, bit1 J3 self-loop to J1 */
    uint32_t vbus_live;     /* 0x10 RO bit0 J2, bit1 J3 foreign VBUS > 1.5 V */
    uint32_t fan_pwm;       /* 0x14 RO 0..100 */
    uint32_t fan_mode;      /* 0x18 RW 0 = auto, 1..100 = manual %, 101 = manual 0 % */
    uint32_t ports_mask;    /* 0x1C RW bit0 J2, bit1 J3, boot 3 */
    uint32_t reset_reason;  /* 0x20 RO RCC_CSR at boot */
    uint32_t uv_hold;       /* 0x24 RO 1 = pack discharged to UV, loads off, charge allowed */
    uint32_t chg_in_auto;   /* 0x28 RW boot 1: 1 = auto J1/J5, 0 = honour chg_in_sel */
    uint32_t pwr_state;     /* 0x2C RO 0 OFF, 1 STARTING, 2 ON, 3 STOPPING */
    uint32_t btn_raw;       /* 0x30 RO PB5 level (1 released, 0 pressed) */
    uint32_t iwdg_on;       /* 0x34 RO 1 = IWDG started */
    uint32_t uart_rx_n;     /* 0x38 RO USART1 commands accepted */
    uint32_t uart_tx_n;     /* 0x3C RO JSON lines sent */
    int32_t  sys_ma;        /* 0x40 v34: INA226 U14 (0x40, I2C2, RS3 = 2 mOhm) current of J10 M6 + J11 display, mA */
    int32_t  sys_mw;        /* 0x44 v34: INA226 U14 power of J10 + J11, mW */
    int32_t  pack_ma;       /* 0x48 v34: pack current chg_ibat_ma - sys_ma while DSG is on, +charge / -discharge, mA */
    int32_t  pack_mw;       /* 0x4C v34: pack power bat_mv_n4 * pack_ma / 1000, mW */
} v33_t;                    /* 0x50 */

/* v43 (0x8E0, 0x40 bytes): coulomb / OCV fuel gauge. Little-endian, no padding. */
typedef struct {
    uint32_t soc_pct;       /* 0x00 0..100 */
    int32_t  capacity_mah;  /* 0x04 remaining mAh */
    uint32_t full_mah;      /* 0x08 pack full mAh, boot 30000 */
    uint32_t cc_en;         /* 0x0C 1 = BQ76920 CC_EN set */
    uint32_t soc_src;       /* 0x10 0 none, 1 ocv, 2 cc */
    uint32_t tte_min;       /* 0x14 minutes remaining, 0 unknown */
    uint32_t ttf_min;       /* 0x18 minutes to full, 0 unknown */
    int32_t  cc_raw;        /* 0x1C last CC counts after sign */
    uint32_t cc_fault;      /* 0x20 1 = handshake fail, CC_EN latched off */
    uint32_t bal_mask;      /* 0x24 v45 CELLBAL1 0x00/01/02/04/10 */
    uint32_t bal_cell;      /* 0x28 0=off, 1..4 physical */
    int32_t  bal_dv_mv;     /* 0x2C max-min of the four cells */
    uint32_t wake_src;      /* 0x30 v55 sticky: 1=WUT 2=PB5 4=PB3 8=PD9 */
    uint32_t wake_n;        /* 0x34 Stop wakes since boot */
    uint32_t wake_ms;       /* 0x38 now_ms of last wake */
    uint32_t stop_n;        /* 0x3C Stop entries */
} v43_t;                    /* 0x40 */

typedef struct {
    uint32_t magic;       /* 0x00 */
    uint32_t version;     /* 0x04 = 37 */
    uint32_t cmd;         /* 0x08 WRITE: command word, boot value 0 */
    uint32_t refresh;     /* 0x0C WRITE: change it to restart the auto-off timer */
    uint32_t timeout_s;   /* 0x10 WRITE: v33 boot 0 = no auto-off; a value 5..600 still arms the bench timer */
    uint32_t override;    /* 0x14 WRITE: 0xA5A5A5A5 = skip the PACK_P-vs-BAT interlock for DSG only (the 10.5 V rule is never skipped) */
    uint32_t pass_count;  /* 0x18 */
    uint32_t stage;       /* 0x1C STG_* */
    uint32_t fault;       /* 0x20 F_* latched until cmd 0 */
    uint32_t pchg_phase;  /* 0x24 */
    uint32_t t_on_s;      /* 0x28 */
    uint32_t gpio_in;     /* 0x2C bit0 PF1=NET_32 (0 = cold trip), bit1 PD9=NET_26 (0 = ALERT asserted), bit2 PB7 TPS_INT */
    uint32_t gpio_out;    /* 0x30 bit0 PCHG_EN bit1 CP_EN bit2 FAN5V_EN bit3 TPS1_EN bit4 TPS2_EN bit5 SYS_EN bit6 CHG_CE_MCU (PC0 ODR, 1 = charging enabled) bit7 dsg_wanted */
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
    v23_t    v23;         /* 0x700 (v23) NTC1..3, STM32 die temperature + VDDA, BQ76920 TS1 */
    v24_t    v24;         /* 0x760 (v24) thermal protection: thresholds, masks, trip counters, peak temperatures */
    v26_t    v26;         /* 0x800 (v26) BQ25756 U1 charger: configuration state, status, ADC, CE gating */
    v33_t    v33;         /* 0x890 (v33) autonomous production: button, fans, UART, reset reason */
    v43_t    v43;         /* 0x8E0 (v43) SOC / coulomb counter */
} pd_state_t;             /* 2336 bytes */

_Static_assert(sizeof(port_t) == 0xA0, "port_t");
_Static_assert(sizeof(diag_t) == 0x60, "diag_t");
_Static_assert(sizeof(arm_t) == 0x20, "arm_t");
_Static_assert(sizeof(ext_t) == 0x20, "ext_t");
_Static_assert(sizeof(ext2_t) == 0x20, "ext2_t");
_Static_assert(sizeof(ext3_t) == 0x20, "ext3_t");
_Static_assert(sizeof(pd_state_t) == 2336, "size");
_Static_assert(offsetof(pd_state_t, v26) == 0x800 && sizeof(v26_t) == 0x90, "v26");
_Static_assert(offsetof(pd_state_t, v33) == 0x890 && sizeof(v33_t) == 0x50, "v33");
_Static_assert(offsetof(pd_state_t, v43) == 0x8E0 && sizeof(v43_t) == 0x40, "v43");
_Static_assert(offsetof(v43_t, soc_pct) == 0x00 && offsetof(v43_t, capacity_mah) == 0x04 && offsetof(v43_t, full_mah) == 0x08 &&
               offsetof(v43_t, cc_en) == 0x0C && offsetof(v43_t, soc_src) == 0x10 && offsetof(v43_t, tte_min) == 0x14 &&
               offsetof(v43_t, ttf_min) == 0x18 &&                offsetof(v43_t, cc_raw) == 0x1C && offsetof(v43_t, cc_fault) == 0x20 &&
               offsetof(v43_t, bal_mask) == 0x24 && offsetof(v43_t, bal_cell) == 0x28 &&
               offsetof(v43_t, bal_dv_mv) == 0x2C && offsetof(v43_t, wake_src) == 0x30 &&
               offsetof(v43_t, wake_n) == 0x34 && offsetof(v43_t, stop_n) == 0x3C, "v43 layout");
_Static_assert(offsetof(v33_t, fan_mode) == 0x18 && offsetof(v33_t, ports_mask) == 0x1C && offsetof(v33_t, reset_reason) == 0x20 &&
               offsetof(v33_t, chg_in_auto) == 0x28 && offsetof(v33_t, uart_tx_n) == 0x3C, "v33 layout");
_Static_assert(offsetof(v33_t, sys_ma) == 0x40 && offsetof(v33_t, sys_mw) == 0x44 && offsetof(v33_t, pack_ma) == 0x48 && offsetof(v33_t, pack_mw) == 0x4C, "v34 telemetry");
_Static_assert(F_SYS_STAT == 2u && F_CELL_RANGE == 4u && F_COLD == 5u && F_ALERT == 6u, "blocks_start codes");
_Static_assert(F_TC_I2C == 25u && F_TC_ACK == 24u && F_TPS_I2C == 19u && F_TC_ID == 23u, "keep_sys codes");
_Static_assert(offsetof(pd_state_t, v33) + offsetof(v33_t, sys_ma) == 0x8D0 && offsetof(pd_state_t, v33) + offsetof(v33_t, pack_mw) == 0x8DC, "v34 RAM");
_Static_assert(offsetof(v26_t, ce_allowed) == 0x18 && offsetof(v26_t, iac_raw) == 0x20 && offsetof(v26_t, rb15) == 0x34 && offsetof(v26_t, rb00) == 0x38 && offsetof(v26_t, rsv) == 0x3C &&
               offsetof(v26_t, chg_on_requested) == 0x40 && offsetof(v26_t, sys_ctrl2_rd) == 0x44 && offsetof(v26_t, chg_state) == 0x48 && offsetof(v26_t, chg_reason) == 0x4C &&
               offsetof(v26_t, chg_starts) == 0x50 && offsetof(v26_t, chg_stops) == 0x54 && offsetof(v26_t, chg_ibat_ma) == 0x58 && offsetof(v26_t, chg_oc_ms) == 0x5C && offsetof(v26_t, pchg_total_ms) == 0x60 &&
               offsetof(v26_t, chg_in_sel) == 0x64 && offsetof(v26_t, chg_in_active) == 0x68 && offsetof(v26_t, ch224_pg) == 0x6C && offsetof(v26_t, vusb_mv) == 0x70 && offsetof(v26_t, vsol_mv) == 0x74 &&
               offsetof(v26_t, chg_mppt_en) == 0x78 && offsetof(v26_t, chg_ichg_ma) == 0x7C && offsetof(v26_t, chg_ichg_reg) == 0x80 && offsetof(v26_t, chg_mpp_reg) == 0x84 &&
               offsetof(v26_t, chg_vac_dpm_mv) == 0x88 && offsetof(v26_t, chg_vac_dpm_reg) == 0x8C, "v26 / v27 / v28 / v30 / v31 / v32 layout");
_Static_assert(offsetof(pd_state_t, v24) == 0x760 && sizeof(v24_t) == 0xA0, "v24");
_Static_assert(offsetof(v24_t, ot_derate_dc) == 0x0C && offsetof(v24_t, ot_mcu_clr_dc) == 0x30 && offsetof(v24_t, ot_active_mask) == 0x34 && offsetof(v24_t, ot_last_src) == 0x44 &&
               offsetof(v24_t, ot_trip_cnt) == 0x4C && offsetof(v24_t, ot_max_ntc_dc) == 0x60 && offsetof(v24_t, ot_ticks) == 0x74 && offsetof(v24_t, rsv) == 0x78, "v24 layout");
_Static_assert(offsetof(pd_state_t, v23) == 0x700 && sizeof(v23_t) == 0x60, "v23");
_Static_assert(offsetof(v23_t, ntc_c10) == 0x0C && offsetof(v23_t, ntc_ohm) == 0x18 && offsetof(v23_t, mcu_ts_raw) == 0x24 && offsetof(v23_t, vdda_mv) == 0x2C && offsetof(v23_t, bq_ts1_raw) == 0x34 &&
               offsetof(v23_t, bq_ts1_ohm) == 0x3C && offsetof(v23_t, ntc_flags) == 0x44 && offsetof(v23_t, rsv) == 0x48, "v23 layout");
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
static bal_st_t bal_st;
/* v12 PD glue state */
static uint8_t pd_act[2], pd_ever, pd_hr_wait[2], pd_low_run[2];
static uint32_t ts_cur_ref[2];
static uint32_t ts_tgt[2];            /* v18: REF code at which PS_TPS ends (REF_5V = v17 order, gate_ref = close the gate there and ramp in PS_RISE) */
static uint32_t pd_cur_mv[2] = {5000u, 5000u}, pd_tgt_mv[2], pd_tgt_ref[2], pd_pwr_seen[2], pd_hr_seen[2], pd_t0[2], pd_last_step[2], pd_settle_t0[2], pd_ok_run[2], pd_hr_t0[2];
static uint32_t ilim_max(void) { return (g.pd.enable == 1u) ? ILIM_MAX_PD : ILIM_MAX; }
static int pd_hv_gate(uint32_t p);
static int ref_allowed(uint32_t p, uint32_t ref);
static int chg_input_present(void);
static uint32_t loop_probe_p;                                           /* v33: 1 or 2 while a LOOPBACK REF probe is in flight, else 0 */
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
static void pchg_guard(void);
static void delay_ms(uint32_t ms)
{
    time_update();
    uint32_t end = now_ms + ms;
    while ((int32_t)(now_ms - end) < 0) { time_update(); pchg_guard(); }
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
static void out_high(GPIO_TypeDef *p, uint32_t pin)
{
    p->BSRR = 1u << pin;
    gpio_mode(p, pin, 1u);
}
static void pin_set(GPIO_TypeDef *p, uint32_t pin, int v)
{
    p->BSRR = v ? (1u << pin) : (1u << (pin + 16u));
}
#define PCHG_EN(v)  pin_set(GPIOC, 9, (v))
/* v29: PC0 (CHG_CE_MCU) -> R225 -> Q26 gate (2N7002, inverting) -> U1.7 /CE (active LOW, R122 pull-up to REGN): allow = 1: PC0 HIGH, Q26 on, /CE LOW = charging enabled; allow = 0: PC0 LOW, Q26 off, /CE HIGH = charging disabled */
static void chg_ce_set(int allow) { GPIOC->BSRR = allow ? (1u << 0) : (1u << 16); }
#define CP_EN(v)    pin_set(GPIOC, 10, (v))

/* v28: every PCHG_EN (PC9) change goes through pchg_set(), which times it. pchg_guard() runs in every polling wait (I2C, delay_ms), in the main loop and in run_stage(): PCHG_EN = 1 for PCHG_MAX_MS (1000 ms) at most,
 * whatever the pass timing, a slow I2C transaction or a stalled pass does. It only drops the pin and sets pchg_hard; pchg_task() turns that into F_PACK_LOW (cmd 3, DSG not on yet). */
static uint32_t pchg_t0;
static uint8_t pchg_on, pchg_hard;
static void pchg_set(int v)
{
    if (v) {
        if (!pchg_on) { time_update(); pchg_t0 = now_ms; pchg_on = 1u; pchg_hard = 0u; g.v26.pchg_total_ms = 0u; }
        PCHG_EN(1);
    } else {
        PCHG_EN(0);
        if (pchg_on) { time_update(); pchg_on = 0u; g.v26.pchg_total_ms = now_ms - pchg_t0; }
    }
}
static void pchg_guard(void)
{
    if (pchg_on && (now_ms - pchg_t0) >= PCHG_MAX_MS) { pchg_set(0); pchg_hard = 1u; }
}

static void uart_pins(void);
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
    RCC->APBENR1 |= RCC_APBENR1_I2C1EN | RCC_APBENR1_I2C2EN | RCC_APBENR1_UCPD1EN | RCC_APBENR1_UCPD2EN | RCC_APBENR1_TIM3EN | RCC_APBENR1_PWREN | RCC_APBENR1_RTCAPBEN;
    RCC->APBENR2 |= RCC_APBENR2_SYSCFGEN | RCC_APBENR2_USART1EN;
    (void)RCC->APBENR1;
}

/* every control output = defined LOW (all have pull-downs on the board anyway).
 * v42: warm is from sys_en_sample_hold() (PD1 as input, not analog IDR). Never drive PD1/PD3/PC7 low on that path. */
static void outputs_init(uint32_t warm)
{
    out_low(GPIOC, 9);   /* PCHG_EN */
    out_low(GPIOC, 10);  /* CP_EN */
    /* v10: power-board cooler J18 ON at 100 % from boot. FAN5V_EN active high (U15 EN, R460 100k to V3V3); FAN2_G pulled up by R532,
     * so PC8 high = Q35 on; FAN1_G pulled up by R508, so PB4 must be driven low to keep FAN1 (J7) off. */
    /* v33: PB4 TIM3_CH1 AF1 (J7), PC8 TIM3_CH3 AF1 (J18). HIGH = fan on (R508 / R532 pull-ups, Q gates). Boot duty 0 until SYS_EN. */
    out_low(GPIOB, 4);
    out_low(GPIOC, 8);
    out_low(GPIOC, 3);   /* TPS1_EN */
    out_low(GPIOC, 6);   /* TPS2_EN */
    if (warm) {
        out_high(GPIOD, 1);   /* SYS_EN stay high */
        out_high(GPIOD, 3);   /* AUD_EN: never drop while SYS_EN is on */
        out_high(GPIOC, 7);   /* FAN5V_EN with SYS_EN */
    } else {
        out_low(GPIOC, 7);   /* v11: FAN5V_EN = PC7 low at boot (as v9); v33: high only while SYS_EN (prod) or DSG (mailbox / prod_en = 0) */
        out_low(GPIOD, 1);   /* SYS_EN_MCU */
        out_low(GPIOD, 3);   /* AUD_EN: J24 / kbd-tp-v2. Never drop while SYS_EN is high */
    }
    out_low(GPIOA, 12);  /* AMP_SD: mute only */
    gpio_mode(GPIOB, 5, 0u); /* J19 PWR_BTN, active-low, R pull-up on the board */
    GPIOB->PUPDR = (GPIOB->PUPDR & ~(3u << (5u * 2u))) | (1u << (5u * 2u));
    out_low(GPIOC, 0);   /* v29: CHG_CE_MCU = PC0 LOW (ODR = 0 BEFORE MODER = output, no glitch): Q26 (2N7002) is off and R122 pulls U1.7 /CE HIGH = charging disabled at boot. PC0 HIGH = Q26 on = /CE LOW = charging enabled */
    out_low(GPIOC, 1);       /* v30: PC1 = LM_EN_USB LOW at boot (ODR before MODER). J1 stays off until chg_in_sel = 1 */
    GPIOC->BSRR = 1u << 2;   /* v26: PC2 = U11 LM74800 EN (U3 pin 15, R104 pull-down) push-pull HIGH, ODR before MODER: default input is J5 */
    gpio_mode(GPIOC, 2, 1u);
    gpio_mode(GPIOB, 3, 0u); /* v30: PB3 = CH224_PG input; R462 47k pulls it up, no internal pull-down */
    GPIOB->PUPDR &= ~(3u << (3u * 2u));
    gpio_mode(GPIOC, 4, 3u); /* v30: PC4 = ADC_VUSB, analog */
    gpio_mode(GPIOC, 5, 3u); /* v30: PC5 = ADC_SOL, analog */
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
static void i2c_delay(void) { for (volatile uint32_t i = 0; i < 40u; i++) {} }
/* UM10204 bus clear: 9 SCL clocks while SDA is stuck low, then STOP. Called only when SDA reads low so a healthy bus is left alone. */
static void i2c_bus_clear(I2C_TypeDef *bus, GPIO_TypeDef *gpio, uint32_t scl, uint32_t sda)
{
    uint32_t scl_m = 3u << (scl * 2u), sda_m = 3u << (sda * 2u);
    bus->CR1 &= ~I2C_CR1_PE;
    gpio->OTYPER |= (1u << scl) | (1u << sda);
    gpio->BSRR = (1u << scl) | (1u << sda);
    gpio->MODER = (gpio->MODER & ~(scl_m | sda_m)) | (1u << (scl * 2u)) | (1u << (sda * 2u));
    if ((gpio->IDR >> sda) & 1u) {                                   /* SDA already high: healthy bus, restore AF only */
        gpio_af6_od(gpio, scl);
        gpio_af6_od(gpio, sda);
        return;
    }
    if (!((gpio->IDR >> sda) & 1u)) {
        for (uint32_t i = 0; i < 9u && !((gpio->IDR >> sda) & 1u); i++) {
            gpio->BSRR = 1u << (scl + 16u); i2c_delay();
            gpio->BSRR = 1u << scl; i2c_delay();
        }
        gpio->BSRR = 1u << (sda + 16u); i2c_delay();          /* STOP: SDA low, SCL high, SDA high */
        gpio->BSRR = 1u << scl; i2c_delay();
        gpio->BSRR = 1u << sda; i2c_delay();
    }
    gpio_af6_od(gpio, scl);
    gpio_af6_od(gpio, sda);
}
static void i2c_enable(void)
{
    cur->CR1 &= ~I2C_CR1_PE;
    while (cur->CR1 & I2C_CR1_PE) {}
    cur->TIMINGR = I2C_TIMINGR;
    cur->CR1 |= I2C_CR1_PE;
}
static void i2c_recover(void)
{
    if (cur == I2C1) i2c_bus_clear(I2C1, GPIOB, 8u, 9u);
    else i2c_bus_clear(I2C2, GPIOB, 10u, 11u);
    i2c_enable();
}
#define TMO 300000u
static int wait_flag(uint32_t mask)
{
    uint32_t t = TMO;
    for (;;) {
        time_update();
        pchg_guard();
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
            i2c_recover();
            return 0;
        }
        if (!--t) { g.errors |= ERR_TIMEOUT; i2c_recover(); return 0; }
    }
}
static int bus_ready(void)
{
    uint32_t t = TMO;
    while ((cur->ISR & I2C_ISR_BUSY) && --t) {}
    if (!t) { g.errors |= ERR_BUS_STUCK; i2c_recover(); return 0; }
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
static chg_ctl_t chg_ctl;   /* v27: charge sequence state (chg.h); chg_ctl.requested = g.v26.chg_on_requested, chg_ctl.seq_open opens the 0x03 whitelist entry */
static uint8_t cc_want;        /* v43: keep CC_EN on SYS_CTRL2 while DSG is on */
static uint8_t cc_alert_hold;  /* v43: 1 = wait after W1C 0x80 */
static int dsg_wanted;
static uint32_t cc_pd9_until;  /* v43: now_ms when PD9 must be released after W1C 0x80 */
static soc_t soc;
static uint32_t soc_save_ms, soc_shown, soc_nv_seq;
static uint8_t soc_shown_ok;
/* Whitelisted writes ONLY:
 *   0x06 PROTECT1 only BQ_PROTECT1, 0x07 PROTECT2 only BQ_PROTECT2 (v15)
 *   0x00 SYS_STAT (write-1-to-clear, bits 5:0, v43 explicit 0x80 = CC_READY; leftover 0x10 is W1C separately)
 *   0x04 SYS_CTRL1 (ADC_EN / TEMP_SEL only, SHUT bits 0; v29: 0x01 / 0x02 only while bq_ship_open is set by bq_ship_reboot())
 *   0x05 SYS_CTRL2 0x00 / 0x02 / 0x42, 0x03 / 0x43 while seq_open, and 0x43 when CHG_ON is already on (CC_EN only). 0x01 / 0x41 never. */
static uint8_t bq_ship_open;   /* v29: 1 only inside bq_ship_reboot(): SYS_CTRL1 0x01 / 0x02 (SHUT_B / SHUT_A, the SHIP sequence 0x00 -> 0x01 -> 0x02) are written by nothing else */
static int bq_write(uint8_t reg, uint8_t val)
{
    if (reg == 0x00) { if (val != 0x80u && val != 0x90u) val &= 0x3Fu; }
    else if (reg == 0x04) { if ((val & ~0x18u) && !(bq_ship_open && (val == 0x01u || val == 0x02u))) return 0; }
    else if (reg == 0x05) {
        uint32_t seq;
        if (cc_want && dsg_wanted && (val & 0x03u) == 0u) val = CHG_SC2_DSG;   /* live: leftover OVRD must not drop DSG */
        if (cc_want && (val & 0x02u)) val = (uint8_t)(val | CHG_SC2_CC);
        seq = chg_ctl.seq_open;
        if (!seq && val == (CHG_SC2_CHG | CHG_SC2_CC) && (g.raw_a[5] & 0x01u)) seq = 1u;   /* v43: CC_EN onto an already-open CHG, not a new CHG_ON */
        if (!chg_sc2_ok(val, seq)) return 0;
    }
    else if (reg == 0x01u) { if (!bal_mask_ok(val)) return 0; }    /* v45 CELLBAL1: one bit of CB1/2/3/5, never CB4 */
    else if (reg == 0x06u) { if (val != BQ_PROTECT1) return 0; }   /* v15: only the plan.md value */
    else if (reg == 0x07u) { if (val != BQ_PROTECT2) return 0; }   /* v15 */
    else return 0;
    cur = I2C2;
    return i2c_writen(BQ_ADDR, reg, &val, 1);
}
static void bal_ram_zero(void)
{
    g.v43.bal_mask = 0u;
    g.v43.bal_cell = 0u;
    g.v43.bal_dv_mv = 0;
    bal_st_clear(&bal_st);
}
static void bal_hw_clear(void)
{
    (void)bq_write(0x01u, 0u);
    bal_ram_zero();
}
static void bal_task(int pass_ok)
{
    bal_in_t in;
    int32_t dv = 0;
    uint8_t m;
    if (!pass_ok || g.fault) { bal_hw_clear(); return; }
    in.cell_mv[0] = g.vc_mv[0]; in.cell_mv[1] = g.vc_mv[1];
    in.cell_mv[2] = g.vc_mv[2]; in.cell_mv[3] = g.vc_mv[4];
    in.pack_ma = g.v33.pack_ma;
    in.chg_on = ((g.raw_a[5] & 0x01u) || chg_ctl.requested || g.v33.pack_ma >= BAL_REST_IN_MA) ? 1u : 0u;
    in.fault = g.fault ? 1u : 0u;
    in.hot = ((g.v24.ot_cut_mask & OT_CUT_SYS)
              || g.v23.ntc_c10[0] >= 600 || g.v23.ntc_c10[1] >= 600 || g.v23.ntc_c10[2] >= 600
              || g.v23.mcu_c10 >= 700 || g.v23.bq_ts1_c10 >= 700) ? 1u : 0u;
    in.cells_ok = (g.min_cell_mv >= MIN_CELL_MV && g.max_cell_mv <= MAX_CELL_MV) ? 1u : 0u;
    in.now_ms = now_ms;
    m = bal_step(&bal_st, &in, &dv);
    if (!bq_write(0x01u, m)) { bal_ram_zero(); return; }
    g.v43.bal_mask = m;
    g.v43.bal_cell = bal_phys_of_mask(m);
    g.v43.bal_dv_mv = dv;
}
/* v27: the three operations of the charge sequence (chg.h). The SYS_CTRL2 mirror g.raw_a[5] follows what was written off, so run_stage() never judges a stale 0x03 after a stop. */
static void chg_op_ce(void *ctx, int allow) { (void)ctx; chg_ce_set(allow); }
static int chg_op_wr(void *ctx, uint8_t v)
{
    (void)ctx;
    int ok = bq_write(0x05, v);
    if (ok && (v & 0x03u) != CHG_SC2_CHG) {
        uint8_t w = v;
        if (cc_want && dsg_wanted && (w & 0x03u) == 0u) w = CHG_SC2_DSG;
        if (cc_want && (w & 0x02u)) w = (uint8_t)(w | CHG_SC2_CC);
        g.raw_a[5] = w;
    }
    return ok;
}
static int chg_op_rd(void *ctx, uint8_t *v)
{
    (void)ctx;
    int ok = bq_read(0x05, v, 1);
    if (ok) { g.raw_a[5] = *v; g.v26.sys_ctrl2_rd = *v; }
    return ok;
}
static const chg_ops_t chg_ops = {chg_op_wr, chg_op_rd, chg_op_ce, 0};
/* v46: AFE keeps CHG_ON across MCU reset; RAM chg_ctl is zero. One-shot: write 0x02, never F_CHG_ON. */
static uint8_t chg_warm_sc2;
static void chg_drop_warm_leftover(void)
{
    if (!chg_warm_sc2) return;
    chg_warm_sc2 = 0u;
    if ((g.raw_a[5] & 0x01u) && !chg_ctl.requested)
        chg_ctl_stop(&chg_ctl, &chg_ops, CHG_R_LEAVE, 1u, now_ms);
}

#define INA226_ADDR 0x40u
static int ina_rd16(uint8_t reg, uint16_t *out)
{
    uint8_t b[2];
    uint32_t e = g.errors;
    int ok;
    cur = I2C2;
    ok = i2c_read(INA226_ADDR, reg, b, 2);
    g.errors = e | (g.errors & ~ERR_NACK);   /* absent U14 must not set the sticky BQ76920 NACK flag */
    if (!ok) return 0;
    *out = (uint16_t)(((uint16_t)b[0] << 8) | b[1]);
    return 1;
}
#ifndef HOST_STM32G0XX_H
static int ina_wr16(uint8_t reg, uint16_t v)
{
    uint8_t b[2] = { (uint8_t)(v >> 8), (uint8_t)v };
    uint32_t e = g.errors;
    int ok;
    cur = I2C2;
    ok = i2c_writen(INA226_ADDR, reg, b, 2);
    g.errors = e | (g.errors & ~ERR_NACK);   /* absent U14 must not set the sticky BQ76920 NACK flag */
    return ok;
}
#endif
#define CH224_ADDR  0x22u
#define CH224_ADDR2 0x23u
#define CH224_REG_CUR 0x50u
#define CH224_REG_V   0x0Au
#define CH224_REG_CAP 0x60u
/* CH224Q I2C. Unpowered (J1 empty) or a NACK must not set the sticky BQ76920 NACK flag. */
static int ch224_xfer_rd(uint8_t reg, uint8_t *dst, uint32_t n)
{
    uint32_t e = g.errors;
    int ok;
    cur = I2C2;
    ok = i2c_read(CH224_ADDR, reg, dst, n);
    if (!ok) ok = i2c_read(CH224_ADDR2, reg, dst, n);
    g.errors = e | (g.errors & ~ERR_NACK);
    return ok;
}
static int ch224_xfer_wr(uint8_t reg, uint8_t v)
{
    uint32_t e = g.errors;
    int ok;
    cur = I2C2;
    ok = i2c_writen(CH224_ADDR, reg, &v, 1);
    if (!ok) ok = i2c_writen(CH224_ADDR2, reg, &v, 1);
    g.errors = e | (g.errors & ~ERR_NACK);
    return ok;
}
static int ch224_rd_pdo_ma(uint32_t *out_ma)
{
    uint8_t b = 0;
    if (!ch224_xfer_rd(CH224_REG_CUR, &b, 1)) return 0;
    *out_ma = prod_pdo_reg_ma(b);
    return *out_ma != 0u;
}
/* v34: INA226 system current. Pack current is charge IBAT minus system current. I2C errors stay telemetry-only. */
static void meter_task(int pass_ok)
{
    uint16_t sh = 0, bus = 0;
    int32_t sys_ma = 0, sys_mw = 0, pack_ma = 0, pack_mw = 0;
    uint32_t dsg = (pass_ok && (g.raw_a[5] & 0x02u)) ? 1u : 0u;

    if (dsg && ina_rd16(0x01, &sh) && ina_rd16(0x02, &bus)) {
        sys_ma = prod_ina_sys_ma((int16_t)sh);
        sys_mw = prod_mw(prod_ina_bus_mv(bus), sys_ma);
    }
    g.v33.sys_ma = sys_ma;
    g.v33.sys_mw = sys_mw;

    if (dsg) {
        int32_t chg_ma = (g.v26.chg_state & CHG_S_ON) ? (int32_t)g.v26.chg_ibat_ma : 0;
        pack_ma = prod_pack_ma(chg_ma, sys_ma);
        pack_mw = prod_mw(g.bat_mv_n4, pack_ma);
    }
    g.v33.pack_ma = pack_ma;
    g.v33.pack_mw = pack_mw;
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
/* v23: write + verify WITHOUT waiting. Register 1 acknowledge bits 7,5,4,2,1,0 must equal the written bits (bit 3 = "0 at start-up else acknowledge", bit 6 VBUSD ack ignored).
 * tc_op(p, v) is called every pass by the owner of the step until it stops returning TC_PEND: the first call writes, the acknowledge is read 3 ms after the write, then 5 ms apart
 * (4 reads, as the v22 blocking tcpp_set did). Result: 0 = acknowledged, TC_PEND = not yet, else an F_* code. A call with another value restarts the operation (the older write is superseded). */
#define TC_PEND 0xFFFFFFFFu
static uint8_t tcop_on[2], tcop_v[2], tcop_n[2];
static uint32_t tcop_t0[2];
static int tc_pending(uint32_t p, uint8_t v) { return tcop_on[p] && tcop_v[p] == v; }
static uint32_t tc_op(uint32_t p, uint8_t v)
{
    if (!tc_pending(p, v)) {
        if (!tcpp_write(p, v)) { tcop_on[p] = 0u; return F_TC_I2C; }
        tcop_on[p] = 1u; tcop_v[p] = v; tcop_n[p] = 0u;
        time_update(); tcop_t0[p] = now_ms;
        return TC_PEND;
    }
    time_update();
    if ((now_ms - tcop_t0[p]) < (tcop_n[p] ? 5u : 3u)) return TC_PEND;
    uint8_t r1 = 0;
    if (!tcpp_read(p, 1, &r1)) { tcop_on[p] = 0u; return F_TC_I2C; }
    g.port[p].tc_r1 = r1;
    if ((r1 & 0xB7u) == (v & 0xB7u)) { tcop_on[p] = 0u; return 0u; }
    tcop_t0[p] = now_ms;
    if (++tcop_n[p] < 4u) return TC_PEND;
    tcop_on[p] = 0u;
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
/* boot only (nothing else runs yet): the same operation with a 1 ms wait loop */
static uint32_t tcpp_set_boot(uint32_t p, uint8_t v)
{
    uint32_t e;
    while ((e = tc_op(p, v)) == TC_PEND) delay_ms(1);
    return e;
}
/* off path, one step per call: up to 3 writes 3 ms apart; the failure is remembered in g.off_fail (gate state unknown). Returns 1 when finished (written, or given up), 0 = call again. */
static uint8_t ow_n[2];
static uint32_t ow_t[2];
static int ow_step(uint32_t p, uint8_t v)
{
    time_update();
    if (ow_n[p] && (now_ms - ow_t[p]) < 3u) return 0;
    ow_t[p] = now_ms;
    if (tcpp_write(p, v)) { g.off_fail &= ~(1u << p); ow_n[p] = 0u; return 1; }
    if (++ow_n[p] >= 3u) { g.off_fail |= 1u << p; ow_n[p] = 0u; return 1; }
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
    gpio_mode(GPIOA, 4, 3u); gpio_mode(GPIOA, 5, 3u); gpio_mode(GPIOA, 6, 3u);   /* v23: NTC1..NTC3 = ADC_IN4 / 5 / 6 */
    gpio_mode(GPIOC, 4, 3u); gpio_mode(GPIOC, 5, 3u);   /* v30: PC4 / PC5 = ADC_IN17 / IN18 */
    ADC1_COMMON->CCR |= ADC_CCR_VREFEN | ADC_CCR_TSEN;  /* v23: VREFINT (IN13) and the die temperature sensor (IN12); only written while ADEN = 0 (RM0444 ADC_CCR) */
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

/* ---- v23: on-board temperatures (NTC1..3, STM32 die, VREFINT), non-blocking ----
 * Every NTC_PERIOD_MS: NTC_BIAS (PD5, U3 pin 55) is driven high (push-pull); NTC_SETTLE_MS later (>= 1 ms is the board minimum: R511..R513 10 k / C425..C427 100 nF, tau <= ~1 ms at -20 C; 10 ms settles 12 bit)
 * the five conversions are made (160.5 cycles each, covers the >= 5 us of the die sensor and VREFINT) and the bias goes low again (no self-heating, no constant NTC current). The main loop is never held: the two steps are two passes.
 * Factory calibration (DS13560 Table "Temperature sensor calibration values / internal voltage reference calibration values"): TS_CAL1 0x1FFF75A8 (30 C, VDDA 3.0 V), VREFINT_CAL 0x1FFF75AA (3.0 V), TS_CAL2 0x1FFF75CA (130 C, 3.0 V). */
#ifndef OTP_TS_CAL1
#define OTP_TS_CAL1      (*(volatile const uint16_t *)0x1FFF75A8u)
#define OTP_VREFINT_CAL  (*(volatile const uint16_t *)0x1FFF75AAu)
#define OTP_TS_CAL2      (*(volatile const uint16_t *)0x1FFF75CAu)
#endif
#define NTC_PERIOD_MS 100u
#define NTC_SETTLE_MS 10u
static uint8_t ntc_ph;
static uint32_t ntc_t0;

/* ---- v24: thermal protection. Evaluated once per fresh NTC sample set (thermal_eval, called at the end of ntc_task). All thresholds / ot_en / ot_debounce_n / ot_sensor_mode are read from RAM each time. ----
 * The evaluation only produces flags (ot_derate_mask, ot_cut_mask in RAM); the power side acts on them: pd_port_max_mv() caps the advertised PD ceiling of a derated port (live Source_Capabilities, v20 path),
 * tc_poll() treats a held port as not wanted, so the v23 non-blocking JK_OFF job takes exactly that port down (and arms it again by itself when the hold ends and tc_cmd still wants it). */
#define OT_MIN_HYST_DC 20          /* the effective clear threshold is at most trip - 2.0 C: a trip threshold poked below the clear threshold can never flap */
#define OT_THR_MIN_DC (-2000)      /* thresholds read from RAM are clamped to -200.0 .. +300.0 C before use (a stray write cannot overflow the hysteresis arithmetic) */
#define OT_THR_MAX_DC 3000
#define OT_HOT_SAT_DC 1500         /* a port / charger NTC reading hotter than the LUT end (+150 C) but neither open nor short counts as 150.0 C */
#define OT_VALID_MIN_DC (-400)     /* BQ76920 die / STM32 die readings outside -40..+150 C are not plausible: treated as invalid, never as a trip */
#define OT_VALID_MAX_DC 1500
#define OT_BQ_MAX_AGE_MS 350u      /* BQ76920 TS1 is read by do_pass() every 100 ms; older than this = not valid */
#define OT_SRC_NTC1 1u
#define OT_SRC_NTC2 2u
#define OT_SRC_NTC3 3u
#define OT_SRC_BQ 4u
#define OT_SRC_MCU 5u
#define OT_SRC_SENSOR 0x10u        /* | 2 / 3 = NTC2 / NTC3 sensor fault with ot_sensor_mode 2 */
static uint32_t bq_ts_ms;
static uint8_t bq_ts_ok;
static uint8_t ot_dset[2], ot_dclr[2], ot_cset[2], ot_cclr[2], ot_sf_bad[2], ot_sf_ok[2], ot_sys_set, ot_sys_clr;
static uint8_t ot_t_derate[2], ot_t_cut[2], ot_sys_on, ot_sys_cause, ot_cut_sf_prev[2];
static int32_t ot_thr(int32_t v) { return v < OT_THR_MIN_DC ? OT_THR_MIN_DC : (v > OT_THR_MAX_DC ? OT_THR_MAX_DC : v); }
static int32_t ot_clr_eff(int32_t trip_raw, int32_t clr_raw)
{
    int32_t trip = ot_thr(trip_raw), clr = ot_thr(clr_raw);
    return clr > trip - OT_MIN_HYST_DC ? trip - OT_MIN_HYST_DC : clr;
}
/* consecutive-sample counter: returns 1 once cond has held n samples in a row; any sample without cond restarts it */
static int ot_run(uint8_t *r, int cond, uint32_t n)
{
    if (!cond) { *r = 0u; return 0; }
    if (*r < 255u) (*r)++;
    return *r >= n;
}
static int ot_ntc_temp(uint32_t i, int32_t *t)              /* NTC1..3 (i = 0..2): 1 = valid reading in *t */
{
    int32_t c = g.v23.ntc_c10[i];
    uint32_t fl = g.v23.ntc_flags;
    int32_t raw = g.v23.ntc_raw[i];
    if (!(fl & NF_RD(i)) || raw < 0) return 0;
    if (c != TEMP_INVALID) { *t = c; return 1; }
    if ((fl & NF_RANGE(i)) && raw < 2048) { *t = OT_HOT_SAT_DC; return 1; }   /* hotter than the LUT, not a short: still over-temperature */
    return 0;                                                 /* open, short, cold out of range */
}
static int ot_bq_temp(int32_t *t)
{
    uint32_t fl = g.v23.ntc_flags;
    int32_t c = g.v23.bq_ts1_c10;
    if (!bq_ts_ok || (now_ms - bq_ts_ms) > OT_BQ_MAX_AGE_MS || !(fl & NF_BQ_OK) || (fl & NF_TEMPSEL)) return 0;   /* TEMP_SEL = 1: TS1 is a pack thermistor, not the die */
    if (c < OT_VALID_MIN_DC || c > OT_VALID_MAX_DC) return 0;                                                       /* includes TEMP_INVALID (-32768) */
    *t = c; return 1;
}
static int ot_mcu_temp(int32_t *t)
{
    int32_t c = g.v23.mcu_c10;
    if (!(g.v23.ntc_flags & NF_MCU_OK) || c < OT_VALID_MIN_DC || c > OT_VALID_MAX_DC) return 0;
    *t = c; return 1;
}
static void ot_peak(volatile int32_t *m, int valid, int32_t t) { if (valid && (*m == TEMP_INVALID || t > *m)) *m = t; }
static void thermal_eval(void)
{
    volatile v24_t *o = &g.v24;
    uint32_t n = o->ot_debounce_n;
    if (n < 1u) n = 1u;
    if (n > 50u) n = 50u;
    uint32_t mode = o->ot_sensor_mode;
    if (mode > 2u) mode = 1u;
    int en = (o->ot_en != 0u);
    int32_t nt[3] = {0, 0, 0}, tq = 0, tm = 0;
    int nv[3], vq = ot_bq_temp(&tq), vm = ot_mcu_temp(&tm);
    for (uint32_t i = 0; i < 3u; i++) { nv[i] = ot_ntc_temp(i, &nt[i]); ot_peak(&o->ot_max_ntc_dc[i], nv[i], nt[i]); }
    ot_peak(&o->ot_max_bq_dc, vq, tq); ot_peak(&o->ot_max_mcu_dc, vm, tm);
    o->ot_ticks++;

    uint32_t sf = 0u;
    for (uint32_t p = 0; p < 2u; p++) {                          /* sensor fault tracking: always, also with ot_en = 0 (flag only) */
        if (!nv[1u + p]) { ot_sf_ok[p] = 0u; if (ot_sf_bad[p] < 255u) ot_sf_bad[p]++; }
        else { ot_sf_bad[p] = 0u; if (ot_sf_ok[p] < 255u) ot_sf_ok[p]++; }
        uint32_t was = (o->ot_sensor_fault_mask >> p) & 1u, now = was;
        if (ot_sf_bad[p] >= n) now = 1u;
        else if (ot_sf_ok[p] >= n) now = 0u;
        sf |= now << p;
    }
    o->ot_sensor_fault_mask = sf;

    uint32_t derate = 0u, cut = 0u;
    uint32_t old_cut = o->ot_cut_mask;
    if (!en) {                                                    /* bypass: nothing acts, state restarts clean when the protection is switched on again */
        for (uint32_t p = 0; p < 2u; p++) { ot_dset[p] = ot_dclr[p] = ot_cset[p] = ot_cclr[p] = 0u; ot_t_derate[p] = ot_t_cut[p] = 0u; ot_cut_sf_prev[p] = 0u; }
        ot_sys_set = ot_sys_clr = 0u; ot_sys_on = 0u; ot_sys_cause = 0u;
    } else {
        for (uint32_t p = 0; p < 2u; p++) {
            int valid = nv[1u + p]; int32_t t = nt[1u + p];
            if (!valid) { ot_dset[p] = ot_dclr[p] = ot_cset[p] = ot_cclr[p] = 0u; }
            else {
                int32_t dthr = ot_thr(o->ot_derate_dc), dclr = ot_clr_eff(o->ot_derate_dc, o->ot_derate_clr_dc);
                int32_t cthr = ot_thr(o->ot_port_cut_dc), cclr = ot_clr_eff(o->ot_port_cut_dc, o->ot_port_clr_dc);
                if (!ot_t_derate[p]) { ot_dclr[p] = 0u; if (ot_run(&ot_dset[p], t >= dthr, n)) { ot_t_derate[p] = 1u; ot_dset[p] = 0u; } }
                else { ot_dset[p] = 0u; if (ot_run(&ot_dclr[p], t <= dclr, n)) { ot_t_derate[p] = 0u; ot_dclr[p] = 0u; } }
                if (!ot_t_cut[p]) {
                    ot_cclr[p] = 0u;
                    if (ot_run(&ot_cset[p], t >= cthr, n)) {
                        ot_t_cut[p] = 1u; ot_cset[p] = 0u;
                        if (!((old_cut >> p) & 1u)) { o->ot_trip_cnt[p]++; o->ot_last_src = OT_SRC_NTC2 + p; o->ot_last_dc = t; }
                    }
                } else { ot_cset[p] = 0u; if (ot_run(&ot_cclr[p], t <= cclr, n)) { ot_t_cut[p] = 0u; ot_cclr[p] = 0u; } }
            }
            uint32_t sfp = (sf >> p) & 1u;
            uint32_t d = ot_t_derate[p] || (mode == 1u && sfp);
            uint32_t c = ot_t_cut[p] || (mode == 2u && sfp);
            if (mode == 2u && sfp && !ot_t_cut[p] && !ot_cut_sf_prev[p] && !((old_cut >> p) & 1u)) { o->ot_trip_cnt[p]++; o->ot_last_src = OT_SRC_SENSOR | (OT_SRC_NTC2 + p); o->ot_last_dc = 0; }
            ot_cut_sf_prev[p] = (uint8_t)(mode == 2u && sfp);
            if (d && !((o->ot_derate_mask >> p) & 1u)) o->ot_derate_cnt[p]++;
            derate |= d << p; cut |= c << p;
        }
        int32_t ct[3] = {ot_thr(o->ot_board_cut_dc), ot_thr(o->ot_bq_cut_dc), ot_thr(o->ot_mcu_cut_dc)};
        int32_t cr[3] = {ot_clr_eff(o->ot_board_cut_dc, o->ot_board_clr_dc), ot_clr_eff(o->ot_bq_cut_dc, o->ot_bq_clr_dc), ot_clr_eff(o->ot_mcu_cut_dc, o->ot_mcu_clr_dc)};
        int sv[3] = {nv[0], vq, vm}; int32_t st[3] = {nt[0], tq, tm};
        uint32_t over = 0u; int all_ok = 0, any_valid = 0, hold = 0;
        for (uint32_t i = 0; i < 3u; i++) {
            if (sv[i]) { any_valid = 1; if (st[i] >= ct[i]) over |= 1u << i; }
            if (sv[i] ? (st[i] > cr[i]) : ((ot_sys_cause >> i) & 1u)) hold = 1;
        }
        all_ok = any_valid && !hold;
        if (!ot_sys_on) {
            ot_sys_clr = 0u;
            if (ot_run(&ot_sys_set, over != 0u, n)) {
                uint32_t i = (over & 1u) ? 0u : ((over & 2u) ? 1u : 2u);
                ot_sys_on = 1u; ot_sys_set = 0u; ot_sys_cause = (uint8_t)over;
                o->ot_sys_trip_cnt++; o->ot_last_src = i == 0u ? OT_SRC_NTC1 : (i == 1u ? OT_SRC_BQ : OT_SRC_MCU); o->ot_last_dc = st[i];
            }
        } else {
            ot_sys_set = 0u; ot_sys_cause |= (uint8_t)over;
            if (ot_run(&ot_sys_clr, all_ok, n)) { ot_sys_on = 0u; ot_sys_clr = 0u; ot_sys_cause = 0u; }
        }
        if (ot_sys_on) cut |= OT_CUT_SYS;
    }
    o->ot_derate_mask = derate;
    o->ot_cut_mask = cut;
    o->ot_active_mask = ((derate | cut) & 3u) | (cut & OT_CUT_SYS);
}
static void ntc_task(void)
{
    if (!adc_ok) return;
    if (ntc_ph == 0u) {
        if ((now_ms - ntc_t0) < NTC_PERIOD_MS) return;
        ntc_t0 = now_ms;
        GPIOD->BSRR = 1u << 5;                                         /* NTC_BIAS high, then push-pull */
        gpio_mode(GPIOD, 5, 1u);
        ntc_ph = 1u;
        return;
    }
    if ((now_ms - ntc_t0) < NTC_SETTLE_MS) return;
    volatile v23_t *t = &g.v23;
    uint32_t fl = t->ntc_flags & (NF_TEMPSEL | NF_BQ_OK | NF_BQ_OPEN | NF_BQ_SHORT | NF_BQ_RANGE);   /* the BQ76920 bits belong to do_pass() */
    if ((GPIOD->ODR >> 5) & 1u) fl |= NF_BIAS;
    for (uint32_t i = 0; i < 3u; i++) {
        int32_t raw = adc_one(4u + i), c10;
        t->ntc_raw[i] = raw;
        t->ntc_ohm[i] = ntc_ohm_from_raw(raw);
        if (raw < 0) { t->ntc_c10[i] = TEMP_INVALID; t->ntc_ohm[i] = 0u; continue; }
        fl |= NF_RD(i);
        int cl = ntc_eval(raw, &c10);
        t->ntc_c10[i] = c10;
        if (cl == 1) fl |= NF_OPEN(i); else if (cl == 2) fl |= NF_SHORT(i); else if (cl == 3) fl |= NF_RANGE(i);
    }
    GPIOD->BSRR = 1u << (5u + 16u);                                    /* bias off (the pin stays a push-pull output, driven low) */
    int32_t ts = adc_one(12u), vr = adc_one(13u);
    uint32_t cal1 = OTP_TS_CAL1, cal2 = OTP_TS_CAL2, vcal = OTP_VREFINT_CAL;
    t->mcu_ts_raw = ts; t->vrefint_raw = vr;
    uint32_t vdda = mcu_vdda_mv(vr, vcal);
    t->vdda_mv = vdda;
    if (vdda) fl |= NF_VDDA_OK;
    t->mcu_c10 = mcu_c10_from_raw(ts, vdda, cal1, cal2);
    if (t->mcu_c10 != TEMP_INVALID) fl |= NF_MCU_OK;
    t->ntc_flags = fl;
    ntc_ph = 0u;
    thermal_eval();                                                    /* v24: one evaluation per fresh sample set */
}

/* ---- state ---- */
static uint32_t applied_cmd, cmd_start_ms, last_refresh, pchg_end_ms, dsg_set_ms;
static uint8_t prod_warm;
static uint8_t prod_afe_recover_n;
static uint32_t prod_afe_recover_ms;
static uint32_t prod_poff_ms;
static uint8_t prod_sys_want, prod_stop_dsg;
static int i2c_fail_run;
/* SYS_CTRL2 as the firmware intends it right now: 0x03 requested charge, 0x02 wanted DSG, else 0x00 */
static uint8_t sc2_intended(void) { return chg_ctl.requested ? CHG_SC2_CHG : (dsg_wanted ? CHG_SC2_DSG : CHG_SC2_OFF); }
/* the two "keep everything off" places (cmd 0, boot): never wipe an intended 0x03 or 0x02 */
static void sc2_force_off(void)
{
    if (sc2_intended() == CHG_SC2_OFF && (g.raw_a[5] & 0x03u) != 0u) (void)bq_write(0x05, CHG_SC2_OFF);
}
/* v43: drop CC_EN, keep DSG/CHG. Handshake fail sets cc_fault so F_ALERT is not taken. */
static void soc_cc_off(uint32_t fault)
{
    uint8_t fet = g.raw_a[5] & 0x03u;
    cc_want = 0u;
    cc_alert_hold = 0u;
    g.v43.cc_en = 0u;
    if (fault) g.v43.cc_fault = 1u;
    if (g.raw_a[5] & CHG_SC2_CC) {
        if (bq_write(0x05, fet)) g.raw_a[5] = fet;
    }
}
static void soc_cc_task(void)
{
    /* live: CC_EN → CC_READY → Q34 latches OVRD 0x10 and the DSG FET stops conducting while DSG_ON still reads 1. Never set CC_EN. */
    if (cc_want) soc_cc_off(0u);
}
static void soc_cc_poll_pd9(void)
{
    uint8_t a;
    if (!cc_alert_hold) return;
    if ((int32_t)(now_ms - cc_pd9_until) < 0) return;
    if (bq_read(0x00, &a, 1)) {
        g.raw_a[0] = a;
        if (a & 0x80u) { soc_cc_off(1u); return; }   /* W1C 0x80 did not take: kill CC_EN only */
    }
    cc_alert_hold = 0u;   /* leftover 0x10 stays; W1C 0x10 while CC_EN drops DSG on the live AFE */
}
static void soc_cc_stat(uint8_t *stat)
{
    uint8_t cc[2];
    if (!(*stat & 0x80u)) return;
    if (cc_want && bq_read(0x32, cc, 2)) {
        int16_t raw = (int16_t)(((uint16_t)cc[0] << 8) | cc[1]);
        soc_cc_accum(&soc, raw, g.v33.pack_ma);
        g.v43.cc_raw = soc.last_cc;
    }
    if (bq_write(0x00, 0x80u)) *stat = (uint8_t)(*stat & ~0x80u);   /* never 0x90: that value as SYS_CTRL2 would clear DSG */
    cc_alert_hold = 1u;
    cc_pd9_until = now_ms + 5u;
}
#ifndef OTA_SLOT
#define OTA_SLOT 0u
#endif
static const uint8_t *soc_nv_page(uint32_t slot)
{
    return ota_slot_mem(slot) + SOC_NV_OFF;
}
static int soc_nv_load(soc_t *s)
{
    soc_nv_rec_t r;
    if (!soc_nv_pick(soc_nv_page(0u), soc_nv_page(1u), &r)) return 0;
    if (!soc_bkp_unpack(s, r.w)) return 0;
    soc_nv_seq = r.seq;
    return 1;
}
static void soc_nv_save(void)
{
    soc_nv_rec_t r, last;
    uint32_t base = ota_slot_base(OTA_SLOT) + SOC_NV_OFF;
    const uint8_t *page = soc_nv_page(OTA_SLOT);
    int idx;
    if (soc.src == SOC_SRC_NONE) return;
    if (!soc_nv_fits_payload(ota_trl_at(ota_slot_mem(OTA_SLOT))->size)) return;
    soc_nv_fill(&r, &soc, soc_nv_seq + 1u);
    if (soc_nv_last(page, &last) && soc_nv_same(&last, &r)) return;
    idx = soc_nv_next(page);
    if (idx < 0) {
        if (ota_flash_erase_range(base, OTA_PAGE)) return;
        idx = 0;
    }
    if (ota_flash_write(base + (uint32_t)idx * SOC_NV_REC, (const uint8_t *)&r, SOC_NV_REC) == 0)
        soc_nv_seq = r.seq;
}
static void soc_publish(void)
{
    uint32_t tte = 0, ttf = 0;
    int32_t pack_mv = g.bat_mv_n4 ? g.bat_mv_n4 : g.pack_mv;
    if (soc.src == SOC_SRC_NONE && g.min_cell_mv > 0 && g.min_cell_mv < 10000)
        soc_apply_ocv(&soc, pack_mv);
    if (dsg_wanted && !g.fault) soc_ma_accum(&soc, g.v33.pack_ma, 100u);
    soc_rest_step(&soc, g.v33.pack_ma, pack_mv, 100u);
    soc_anchors(&soc, g.v33.pack_ma, g.max_cell_mv, g.v33.uv_hold);
    soc_i_ewma(&soc, g.v33.pack_ma);
    soc_tte_ttf(&soc, soc.i_ma, &tte, &ttf);
    g.v43.soc_pct = soc_pct_hold(&soc, &soc_shown, &soc_shown_ok);
    g.v43.capacity_mah = soc_capacity_mah(&soc);
    g.v43.full_mah = soc.full_mah;
    g.v43.soc_src = soc.src;
    g.v43.tte_min = tte;
    g.v43.ttf_min = ttf;
    g.v43.cc_en = 0u;
    g.v43.cc_raw = g.v33.pack_ma;
    if (soc.src != SOC_SRC_NONE && (!soc_save_ms || (now_ms - soc_save_ms) >= 30000u)) {
        soc_persist_save(&soc);
        soc_nv_save();
        soc_save_ms = now_ms;
    }
}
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
static void jobs_drain(void);
static void job_step(uint32_t p);
static void pd_port_stop(uint32_t p);
static void read_pack(void);

static void hw_off(void)
{
    pchg_set(0);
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
    bal_hw_clear();                    /* v45: CELLBAL and RAM zero before FET teardown */
    pchg_set(0);                       /* v28: first of all: PCHG_EN never stays on through the slow shutdown below */
    pchg_hard = 0u;
    soc_cc_off(0u);                                                    /* v43: CC_EN off before SHIP / SYS_CTRL2 0x00 */
    chg_ctl_leave(&chg_ctl, &chg_ops, (uint32_t)dsg_wanted, now_ms);   /* v27: charging disabled (PC0 LOW) first, then CHG_ON off (DSG stays for the port shutdown below, dsg_off() at the end) */
    g.tc_cmd = 0;
    g.tc_stage = 0;
    ports_off(3u, reason == OFF_FAULT ? 150u : 300u);
    jobs_drain();                      /* v23: every port goes down, DSG stays on until both are discharged: the one place that still runs the (non-blocking) jobs to completion */
    hw_off();
    GPIOD->BSRR = (1u << (1u + 16u)) | (1u << (3u + 16u));   /* v33: SYS_EN and AUD_EN off with the DSG path */
    GPIOC->BSRR = 1u << (7u + 16u);   /* v11: FAN5V_EN = PC7 low: fan buck off whenever the DSG path is switched off */
    dsg_off();
    g.stage = STG_OFF;
    g.pchg_phase = 0;
    g.off_reason = reason;
    g.v33.sys_on = 0u;
    g.v33.pwr_state = PROD_ST_OFF;
    prod_sys_want = 0u;
    prod_stop_dsg = 0u;
    prod_poff_ms = 0u;
}
static blog_rec_t blog_last_r;
static uint8_t blog_have;

static const uint8_t *blog_page(void)
{
    return ota_meta_mem() + (BLOG_BASE - OTA_META_BASE);
}

static void blog_load(void)
{
    blog_have = (uint8_t)blog_last(blog_page(), &blog_last_r);
}

static void blog_save(uint32_t code)
{
    blog_rec_t r;
    int idx;
    blog_fill(&r, now_ms / 1000u, (uint16_t)code, (uint16_t)g.stage,
              (uint8_t)g.raw_a[0], (uint8_t)g.raw_a[5],
              (uint8_t)(g.gpio_in & 0xFFu), (uint8_t)(g.gpio_out & 0xFFu),
              g.v33.pack_ma, g.v33.sys_ma, g.min_cell_mv,
              (int32_t)g.v26.ibat_raw * 2, g.v26.chg_reason,
              (uint16_t)g.v43.soc_pct, (uint8_t)g.v26.chg_in_active);
    blog_last_r = r;
    blog_have = 1u;
    idx = blog_next(blog_page());
    if (idx < 0) return;
    (void)ota_flash_write(BLOG_BASE + (uint32_t)idx * BLOG_REC, (const uint8_t *)&r, BLOG_REC);
}

static void enter_fault(uint32_t code)
{
    blog_save(code);
    chg_ce_set(0); g.v26.ce_allowed = 0u;   /* v29: charging disabled (PC0 LOW) before the slow shutdown below (v27: all_off() then switches CHG_ON off) */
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
    {   /* v23: TS1 (0x2C / 0x2D, 14 bit). SYS_CTRL1 is never written with TEMP_SEL = 1 (J12 / J13 pack NTCs are not connected): TS1 is the BQ76920 DIE temperature. A failed read is telemetry only, it does not fail the pass. */
        uint8_t ts[2];
        uint32_t fl = g.v23.ntc_flags & ~(NF_TEMPSEL | NF_BQ_OK | NF_BQ_OPEN | NF_BQ_SHORT | NF_BQ_RANGE);
        g.v23.bq_sys_ctrl1 = a[4];
        if (BQ_TS_TEMP_SEL(a[4])) fl |= NF_TEMPSEL;
        if (bq_read(0x2C, ts, 2)) {
            int32_t adc = (int32_t)(((uint32_t)(ts[0] & 0x3Fu) << 8) | ts[1]);
            g.v23.bq_ts1_raw = adc;
            fl |= NF_BQ_OK;
            time_update(); bq_ts_ms = now_ms; bq_ts_ok = 1u;
            if (BQ_TS_TEMP_SEL(a[4])) {
                uint32_t ohm; int32_t c10;
                int cl = bq_ntc_eval(adc, &ohm, &c10);
                g.v23.bq_ts1_ohm = ohm; g.v23.bq_ts1_c10 = c10;
                if (cl == 1) fl |= NF_BQ_OPEN; else if (cl == 2) fl |= NF_BQ_SHORT; else if (cl == 3) fl |= NF_BQ_RANGE;
            } else {
                g.v23.bq_ts1_ohm = 0u; g.v23.bq_ts1_c10 = bq_die_c10(adc);
            }
        } else {
            g.v23.bq_ts1_raw = -1; g.v23.bq_ts1_ohm = 0u; g.v23.bq_ts1_c10 = TEMP_INVALID;
        }
        g.v23.ntc_flags = fl;
    }
    soc_cc_stat(&a[0]);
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

static void iwdg_kick(void);

/* v37: PC11 (AFE_BOOT) HIGH 50 ms, Hi-Z, then 100 ms. Live board: 50 ms wakes BQ76920 from SHIP; 10 ms left it in SHIP with NACK. */
static void bq_afe_boot_pulse(void)
{
    GPIOC->BSRR = 1u << 11;
    gpio_mode(GPIOC, 11, 1u);
    delay_ms(50);
    gpio_mode(GPIOC, 11, 0u);
    delay_ms(100);
}

/* v29: BQ76920 init after a SHIP / AFE_BOOT reboot: PROTECT1 / PROTECT2, SYS_CTRL1 = ADC_EN, SYS_CTRL2 = 0x00, SYS_STAT cleared (up to 3 times: DEVICE_XREADY 0x20 may be set once after boot), then verified by a readback. 1 = clean. */
static int bq_afe_init(void)
{
    uint8_t a[8];
    if (!bq_write(0x06, BQ_PROTECT1) || !bq_write(0x07, BQ_PROTECT2) || !bq_write(0x04, 0x10u) || !bq_write(0x05, CHG_SC2_OFF)) return 0;
    for (int i = 0; i < 3; i++) {
        if (!bq_write(0x00, 0x3Fu)) return 0;
        delay_ms(5);
        if (!bq_read(0x00, a, 8)) return 0;
        if (!(a[0] & 0x3Fu)) break;
    }
    return !(a[0] & 0x3Fu) && (a[4] & 0x10u) && (a[5] & 0x03u) == CHG_SC2_OFF && a[6] == BQ_PROTECT1 && a[7] == BQ_PROTECT2;
}
/* v29/v37: cmd 8 recovery of a stuck SYS_STAT OVRD_ALERT (0x10): the SYS_STAT clear does not hold because the AFE samples ALERT again before R208 (1 MOhm) has discharged the gate of Q34 (U8.20 AFE_ALERT, Ciss ~ 630 pF, tau ~ 0.63 ms).
 * SHIP (SYS_CTRL1 0x00 -> 0x01 -> 0x02) removes AFE_REGOUT and AFE_ALERT. v37: wait 300 ms, then up to 3 wakes with a 50 ms PC11 pulse (live board: 10 ms left SHIP + NACK). The STM32 stays powered (V3V3).
 * Runs only with everything off: stage OFF, no DSG / CHG wanted, SYS_CTRL2 read back 0x00, PC0 LOW (charging disabled) and PCHG_EN low. 1 = the AFE came back clean. */
static int bq_ship_reboot(void)
{
    uint8_t sc2 = 0xFFu;
    if (g.stage != STG_OFF || dsg_wanted || chg_ctl.requested || chg_ctl.on || pchg_on) return 0;
    if ((GPIOC->ODR & ((1u << 0) | (1u << 9))) != 0u) return 0;
    if (!bq_read(0x05, &sc2, 1) || sc2 != CHG_SC2_OFF) return 0;
    bal_hw_clear();
    bq_ship_open = 1u;
    int ok = bq_write(0x04, 0x00u) && bq_write(0x04, 0x01u) && bq_write(0x04, 0x02u);
    bq_ship_open = 0u;
    if (!ok) { (void)bq_write(0x04, 0x10u); return 0; }   /* sequence not completed: leave SHIP-entry state, ADC_EN as normal */
    iwdg_kick();
    delay_ms(300);
    iwdg_kick();
    for (int i = 0; i < 3; i++) {
        iwdg_kick();
        bq_afe_boot_pulse();
        if (bq_afe_init()) { iwdg_kick(); return 1; }
        if (i < 2) delay_ms(150);
        iwdg_kick();
    }
    return 0;
}

/* v38: DEVICE_XREADY is a power-on / SHIP-wake status, not a recovered fault. Clear it before judging remaining SYS_STAT bits. */
static int bq_clear_xready(void)
{
    uint8_t a = 0;
    if (!bq_read(0x00, &a, 1)) return 0;
    if (a & 0x20u) {
        (void)bq_write(0x00, 0x20u);
        delay_ms(5);
        iwdg_kick();
        if (!bq_read(0x00, &a, 1)) return 0;
    }
    g.raw_a[0] = a;
    return 1;
}

static int prod_outputs_idle(void)
{
    if (g.stage != STG_OFF || dsg_wanted || chg_ctl.requested || chg_ctl.on || pchg_on) return 0;
    if ((GPIOC->ODR & ((1u << 0) | (1u << 9))) != 0u) return 0;
    if ((GPIOD->ODR & ((1u << 1) | (1u << 3))) != 0u) return 0;
    return 1;
}

/* v38: same safe clear as cmd 8, only with every power output off. 1 = SYS_STAT bits 5:0 clean and PD9 released. */
static int bq_recover_transient(void)
{
    uint8_t a = 0xFFu;
    uint32_t pd9_stuck;
    if (!prod_outputs_idle()) return 0;
    if (!bq_clear_xready()) return 0;
    if (!do_pass()) return 0;
    sc2_force_off();
    pd9_stuck = ((GPIOD->IDR >> 9) & 1u) == 0u;
    if ((g.raw_a[0] & 0x3Fu) == 0u && !pd9_stuck) return 1;
    if (!prod_boot_stat_recoverable(g.raw_a[0], g.min_cell_mv, g.max_cell_mv, g.uv_thr_mv, g.ov_thr_mv, (GPIOF->IDR >> 1) & 1u))
        return 0;
    (void)bq_write(0x00, g.raw_a[0] ? (uint8_t)(g.raw_a[0] & 0x3Fu) : 0x3Fu);
    delay_ms(5);
    iwdg_kick();
    if (!bq_read(0x00, &a, 1)) return 0;
    g.raw_a[0] = a;
    pd9_stuck = ((GPIOD->IDR >> 9) & 1u) == 0u;
    if ((a & 0x10u) || pd9_stuck) {
        iwdg_kick();
        if (!bq_ship_reboot()) return 0;
        iwdg_kick();
    }
    if (!do_pass()) return 0;
    sc2_force_off();
    pd9_stuck = ((GPIOD->IDR >> 9) & 1u) == 0u;
    return ((g.raw_a[0] & 0x37u) == 0u) && !pd9_stuck;
}

static void prod_uv_hold_clear_if_ok(void)
{
    if (g.v33.uv_hold == 1u && g.min_cell_mv >= (g.uv_thr_mv + 100) && !(g.raw_a[0] & 0x08u))
        g.v33.uv_hold = 0u;
}

static void apply_cmd_change(uint32_t cmd)
{
    uint8_t start_want = prod_sys_want;
    if (cmd == 0u) g.off_fail = 0;          /* re-evaluated by the off path below */
    if (prod_warm && cmd == 3u) {           /* v33 warm start: AFE kept DSG and C159 kept SYS_EN */
        prod_warm = 0;
        applied_cmd = 3u;
        cmd_start_ms = now_ms;
        dsg_wanted = 1;
        dsg_set_ms = now_ms;
        g.stage = STG_DSG;
        g.v33.sys_on = 1u;
        g.v33.pwr_state = PROD_ST_ON;
        return;
    }
    all_off(OFF_CMD0);
    /* v36: all_off() clears prod_sys_want; a button start that just requested cmd 3 must keep STARTING until DSG is up */
    if (cmd == 3u && start_want && g.v33.prod_en == 1u && !prod_fault_blocks_start(g.fault)) {
        prod_sys_want = 1u;
        g.v33.pwr_state = PROD_ST_STARTING;
    }
    if (cmd == 0u || cmd == 8u) {
        chg_ctl_clear_latch(&chg_ctl);   /* v27: over-current latch */
        prod_uv_hold_clear_if_ok();      /* v36: FAULT / idle must not leave uv_hold stuck after cells recover */
        g.v43.cc_fault = 0u;             /* v43: allow CC_EN retry after cmd 0 / 8 */
    }
    applied_cmd = cmd;
    cmd_start_ms = now_ms;
    pchg_end_ms = dsg_set_ms = 0;
    g.pack_max_mv = 0;
    if (cmd == 0u) { g.fault = 0; g.fault_port = 0; g.port[0].fault = 0; g.port[1].fault = 0; return; }
    if (cmd == 8u) {
        uint8_t a;
        if (bq_read(0x00, &a, 1)) (void)bq_write(0x00, a);
        delay_ms(5);
        if (bq_read(0x00, &a, 1) && (a & 0x10u)) (void)bq_ship_reboot();   /* v29: OVRD_ALERT re-latched: SHIP + AFE_BOOT recovery */
        g.fault = 0; g.fault_port = 0;
        g.cmd = 0; applied_cmd = 0;
        prod_uv_hold_clear_if_ok();
        return;
    }
    if (cmd > 4u) { enter_fault(F_BAD_CMD); return; }
    if (g.fault && prod_fault_blocks_start(g.fault)) { g.stage = STG_FAULT; return; }
    if (g.fault) { g.fault = 0; g.fault_port = 0; }
}

/* v28: the hard PCHG limit (pchg_guard) fired. cmd 3 without DSG: the pack never came up within PCHG_MAX_MS, F_PACK_LOW; PCHG_EN is already low. */
static void pchg_task(void)
{
    pchg_guard();
    if (!pchg_hard) return;
    pchg_hard = 0u;
    if (g.pchg_phase == 1u) { g.pchg_phase = 2u; pchg_end_ms = now_ms; }
    if (applied_cmd == 3u && !dsg_wanted && !g.fault) enter_fault(F_PACK_LOW);
}
/* v28: DSG_ON written and read back (SYS_CTRL2 as the 100 ms poll sees it) while PCHG_EN is still on. 1 = DSG_ON confirmed. */
static int dsg_confirm(void)
{
    uint8_t v = 0;
    if (!bq_write(0x05, 0x02)) return 0;
    if (!bq_read(0x05, &v, 1)) return 0;
    g.raw_a[5] = v; g.v26.sys_ctrl2_rd = v;
    return (v & 0x02u) != 0u;
}

static void run_stage(int pass_ok)
{
    uint32_t cmd = applied_cmd;
    pchg_task();
    if (cmd == 0u) {
        if (pass_ok) sc2_force_off();   /* keep DSG/CHG off (v27: never wipes an intended 0x03 / 0x02) */
        if (pass_ok) prod_uv_hold_clear_if_ok();   /* v36: cmd 0 used to return before the UV recovery path */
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

    if (stat & 0x08u) {                                                /* v33: UV = discharged pack, not a latched fault */
        g.v33.uv_hold = 1u;
        (void)bq_write(0x00, 0x08u);
        if (g.v33.sys_on || (GPIOD->ODR & ((1u << 1) | (1u << 3)))) {
            GPIOD->BSRR = (1u << (1u + 16u)) | (1u << (3u + 16u));
            g.v33.sys_on = 0u; g.v33.pwr_state = PROD_ST_OFF;
        }
        if (g.tc_cmd) { g.tc_cmd = 0; }
        if (!(g.v33.prod_en == 1u && chg_input_present()) && dsg_wanted) {
            chg_ce_set(0);
            chg_ctl_leave(&chg_ctl, &chg_ops, 0u, now_ms);
            dsg_off();
        }
    } else if (g.v33.uv_hold && g.min_cell_mv >= (g.uv_thr_mv + 100) && !(stat & 0x08u)) {
        g.v33.uv_hold = 0u;
        if (dsg_wanted && !(sc2 & 0x02u) && bq_write(0x05, chg_ctl.requested ? CHG_SC2_CHG : CHG_SC2_DSG)) dsg_set_ms = now_ms;
    }
    if (stat & 0x27u) { enter_fault(F_SYS_STAT); return; }             /* OCD/SCD/OV/XREADY: never skip. UV 0x08 excluded */
    if ((stat & 0x10u) && !cc_alert_hold && !(stat & 0x80u) && !cc_want && !g.v43.cc_fault) {
        enter_fault(F_SYS_STAT); return;                               /* leftover OVRD from CC_EN is not FAULT; J4 while CC off still is */
    }
    if ((sc2 & 0x01u) && !chg_ctl.requested && !g.v33.uv_hold) {
        /* v51: AFE still CHG_ON after CE block / unplug (requested already 0). Drop CHG, keep DSG. F_CHG_ON only if DSG is not wanted. */
        if (dsg_wanted && !g.fault) {
            chg_ctl_stop(&chg_ctl, &chg_ops, CHG_R_AFE, 1u, now_ms);
            return;
        }
        enter_fault(F_CHG_ON); return;
    }
    if (g.max_cell_mv > MAX_CELL_MV) { enter_fault(F_CELL_RANGE); return; }
    if (g.min_cell_mv < MIN_CELL_MV && !g.v33.uv_hold) { enter_fault(F_CELL_RANGE); return; }
    if (!(g.gpio_in & 0x2u) && !cc_alert_hold && !(stat & 0x80u) && !g.v43.cc_fault && !cc_want) { enter_fault(F_ALERT); return; }
    if (wants_dsg && !(g.gpio_in & 0x1u)) { enter_fault(F_COLD); return; }
    if (g.v33.uv_hold && !(g.v33.prod_en == 1u && chg_input_present())) return;   /* wait for cells / charger, do not restart DSG yet */
    if (dsg_wanted && !(sc2 & 0x02u)) {
        if (g.v33.uv_hold) return;
        /* live: leftover OVRD/ALERT from CC_EN can drop DSG_ON in SYS_CTRL2 without OCD/SCD. Restore, do not all_off. */
        if ((cc_want || cc_alert_hold) && !(stat & 0x27u)) {
            uint8_t v = chg_ctl.requested ? CHG_SC2_CHG : CHG_SC2_DSG;
            if (bq_write(0x05, v)) {
                g.raw_a[5] = (uint8_t)(v | (cc_want ? CHG_SC2_CC : 0u));
                dsg_set_ms = now_ms;
                return;
            }
        }
        if ((now_ms - dsg_set_ms) > 400u) { enter_fault(F_DSG_DROPPED); return; }
        return;
    }

    /* v33: timeout_s = 0 (boot) never auto-offs. A bench write of 5..600 still arms the old timer. */
    if (g.timeout_s >= 5u) {
        uint32_t to = g.timeout_s;
        if (to > 600u) to = 600u;
        if ((now_ms - cmd_start_ms) > to * 1000u) {
            all_off(OFF_TIMEOUT);
            g.cmd = 0; applied_cmd = 0;
            return;
        }
    }

    if (cmd == 1u) { CP_EN(1); g.stage = STG_CP; return; }

    if (cmd == 2u || cmd == 3u) {
        if (cmd == 3u) CP_EN(1);
        if (dsg_wanted && g.stage == STG_DSG && (g.raw_a[5] & 0x02u)) {
            if (g.pchg_phase == 0u) g.pchg_phase = 2u;   /* warm: AFE already has DSG, do not PCHG / rewrite 0x02 */
            return;
        }
        if (g.pchg_phase == 0u) {
            pchg_set(1); g.pchg_phase = 1u; g.pchg_count++;
            g.stage = STG_PCHG;
        } else if (g.pchg_phase == 1u && (now_ms - pchg_t0) >= PCHG_PULSE_MS) {
            if (cmd == 2u) {
                pchg_set(0); pchg_end_ms = now_ms; g.pchg_phase = 2u;
            } else {
                /* v28 make-before-break: PCHG_EN stays on until DSG_ON is read back, so PACK_P is never left floating (bench 2026-12-18: with the J13 NTC fitted U1 pulls PACK_P down ~0.9..1.0 V per 200 ms) */
                g.stage = STG_WAIT_DSG;
                if (pack_ok()) {
                    if (dsg_confirm()) {
                        dsg_wanted = 1; dsg_set_ms = now_ms; g.stage = STG_DSG; if (g.v33.prod_en != 1u) GPIOC->BSRR = 1u << 7;   /* mailbox: FAN5V_EN with DSG; prod raises it with SYS_EN */
                        pchg_set(0); pchg_end_ms = now_ms; g.pchg_phase = 2u;
                    } else {
                        pchg_set(0); pchg_end_ms = now_ms; g.pchg_phase = 2u;   /* DSG write / readback failed: PCHG off, then the v27 retry path below */
                    }
                } else if ((now_ms - pchg_t0) >= PCHG_MAX_MS) {
                    pchg_set(0); pchg_end_ms = now_ms; g.pchg_phase = 2u;
                    enter_fault(F_PACK_LOW);
                    return;
                }
            }
        }
        if (cmd == 3u && g.pchg_phase == 2u && !dsg_wanted) {
            g.stage = STG_WAIT_DSG;
            if ((now_ms - pchg_end_ms) >= 150u) {
                if (pack_ok()) {
                    if (bq_write(0x05, 0x02)) { dsg_wanted = 1; dsg_set_ms = now_ms; g.stage = STG_DSG; if (g.v33.prod_en != 1u) GPIOC->BSRR = 1u << 7; }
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
                    if (bq_write(0x05, 0x02)) { dsg_wanted = 1; dsg_set_ms = now_ms; g.stage = STG_DSG; if (g.v33.prod_en != 1u) GPIOC->BSRR = 1u << 7; }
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
/* v23: per-port job (non-blocking shutdown / start / ErrorRecovery / Hard Reset / arm / TCPP02 write): stepped once per main-loop pass by port_task (job_step), or to completion by jobs_drain (all_off only). */
#define JK_NONE 0u
#define JK_DETACH 1u    /* do_detach: vbus_off(300), then TCPP02 unattached mode */
#define JK_FAULT 2u     /* enter_port_fault: vbus_off(150), then TCPP02 Hibernate (or Low power when latching) */
#define JK_HR 3u        /* pd_hard_reset_cycle: vbus_off(150) */
#define JK_OFF 4u       /* ports_off: gate off + discharge, TPS off, VBUS wait, Hibernate, UCPD off */
#define JK_ARM 5u       /* port_arm */
#define JK_TPS 6u       /* tps_start */
#define JK_TC 7u        /* one TCPP02 write + acknowledge, then the state step named by aux (TCN_*) */
#define TCN_NORM 0u
#define TCN_DIS 1u
#define TCN_GATE 2u
#define TCN_ERECOV 3u
#define VO_DIS 0u
#define VO_TPS 1u
#define VO_WAIT 2u
#define VO_VB 3u
typedef struct {
    uint8_t kind, ph, vph, aux, n, v, dis;
    uint32_t code, wait, t0, t1, t2, res, err0, cnt0, lo1, lo2;
} job_t;
static job_t jb[2];
static void job_begin(uint32_t p, uint32_t kind)
{
    job_t *j = &jb[p];
    j->kind = (uint8_t)kind; j->ph = 0; j->vph = VO_DIS; j->dis = 0; j->aux = 0; j->n = 0; j->v = 0; j->code = 0; j->res = 0;
    tcop_on[p] = 0u; ow_n[p] = 0u;
}

/* EN low at the end resets the chip (OE = 0). MODE 0x30 = OE 0 + DISCHG 1: the internal sink empties the output caps (TPS MODE register).
 * v23: tps_stop_begin = MODE 0x30 (returns 0 when the TPS was never started: nothing to wait for), tps_stop_end = EN low, called by the job `wait` ms later. */
static int tps_stop_begin(uint32_t p)
{
    uint32_t en = (GPIOC->ODR >> (p ? 6u : 3u)) & 1u;
    if (!en && ts_state[p] == 0u) { g.port[p].tps_stage = TS_OFF; return 0; }
    g.port[p].tps_stage = TS_STOP;
    uint8_t m = 0x30u;
    (void)tps_write(p, 0x06, &m, 1);
    vb0_ms[p] = 0xFFFFFFFFu;           /* v7: vb0_ms = time until VBUS was first < 0.8 V (diagnostics only), polled every pass while the TPS discharges */
    return 1;
}
static void tps_stop_end(uint32_t p)
{
    tps_en(p, 0);
    ts_state[p] = 0; ilim_start_set(p, 0u);
    g.port[p].tps_stage = TS_OFF;
}
static uint32_t gate_ref_for(uint32_t p)                                /* v18: REF at which this arm closes the gate (REF_5V = v17 / v11 order) */
{
    uint32_t r = g.v16.gate_ref;
    return (pd_act[p] && r < REF_5V) ? r : REF_5V;
}
/* tps_start as steps (v23): tps_begin (EN high), then tps_boot_step every pass: 5 ms later poll the TPS (<= 25 reads, 2 ms apart), program REF / IOUT_LIMIT / SR, OE = 1, 10 ms soft start.
 * Returns 0 = running, 1 = started (caller moves to PS_TPS), -1 = failed (enter_port_fault already called). */
static void tps_begin(uint32_t p)
{
    volatile port_t *q = &g.port[p];
    job_t *j = &jb[p];
    q->tps_stage = TS_ACK;
    q->tps_status_or = 0;
    q->ocp_reads = q->ocp_run = q->ocp_max_run = q->int_low_reads = 0;
    ts_int_run[p] = 0; ts_cur_ref[p] = 0; ts_fail_run[p] = 0;
    ts_tgt[p] = gate_ref_for(p);
    tps_en(p, 1);
    time_update(); ts_en_ms[p] = now_ms;
    job_begin(p, JK_TPS);
    j->err0 = g.errors; j->cnt0 = q->tps_i2c_err; j->t1 = now_ms; j->n = 0;
}
static int tps_boot_step(uint32_t p)
{
    volatile port_t *q = &g.port[p];
    job_t *j = &jb[p];
    time_update();
    uint8_t r[8];
    if (j->ph == 0u) {
        if ((now_ms - j->t1) < (j->n ? 2u : 5u)) return 0;             /* v1 log: the first poll 2 ms after EN was NACKed -> 5 ms */
        if (!tps_read(p, 0x00, r, 8)) {
            j->t1 = now_ms;
            if (++j->n < 25u) return 0;
            enter_port_fault(p, F_TPS_NOACK); return -1;
        }
        g.errors = j->err0; q->tps_i2c_err = j->cnt0;
        for (int i = 0; i < 8; i++) { q->tps_def[i] = r[i]; q->tps_regs[i] = r[i]; }
        if (r[4] != 0x03u) { enter_port_fault(p, F_TPS_FS); return -1; }
        ts_sr[p] = (g.ocp_delay > 3u) ? 0u : (g.ocp_delay << 4);
        uint8_t ref0[2] = {0x00u, 0x00u}, lim = tps_ilim_byte(p, 5000u);   /* v17: Current_Limit_EN = 1 at startup / 5 V */
        uint8_t sl = ilim_start_code(p);                                    /* v20: lower start-up limit (still Current_Limit_EN = 1) until ilim_start_ms after PS_ON */
        if (sl) lim = sl;
        ilim_start_set(p, sl != 0u);
        ts_mode[p] = (pd_act[p] && g.v22.fpwm == 1u) ? 0xA2u : 0xA0u;   /* v22: FPWM on PD ports */
        uint8_t sr = (uint8_t)ts_sr[p], mode = ts_mode[p];
        if (!tps_write(p, 0x00, ref0, 2) || !tps_write(p, 0x02, &lim, 1) || !tps_write(p, 0x03, &sr, 1)) { enter_port_fault(p, F_TPS_I2C); return -1; }
        if (!tps_read(p, 0x00, r, 8) || r[0] != 0x00u || r[1] != 0x00u || r[2] != lim || r[3] != sr) { enter_port_fault(p, F_TPS_READBACK); return -1; }
        ts_ilim[p] = lim;
        q->tps_ref = 0; q->tps_vout_mv = vout_for_ref(0);
        if (!tps_write(p, 0x06, &mode, 1)) { enter_port_fault(p, F_TPS_I2C); return -1; }   /* OE = 1, hiccup, v22 FPWM on PD ports (else PFM); output stays behind the open TCPP02 switch */
        ts_state[p] = 1; ts_last_step[p] = ts_last_mon[p] = now_ms;
        q->tps_stage = TS_RAMP;
        j->ph = 1u; j->t1 = now_ms;
        return 0;
    }
    if ((now_ms - j->t1) < 10u) return 0;                               /* internal soft start from 0 to REF = 0 (0.8 V) */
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
    if (loop_probe_p != p + 1u && (ref != ts_cur_ref[p] || (r[6] & 0x82u) != (ts_mode[p] & 0x82u) || (r[4] & 0x83u) != 0x03u || r[3] != ts_sr[p])) { enter_port_fault(p, F_TPS_READBACK); return; }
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
static void ucpd_start(uint32_t p, uint32_t rp)
{
    if (p == 0u) { gpio_mode(GPIOA, 8, 3u); gpio_mode(GPIOB, 15, 3u); }   /* CC1 PA8, CC2 PB15: analog (reset state, set explicitly) */
    else         { gpio_mode(GPIOD, 0, 3u); gpio_mode(GPIOD, 2, 3u); }    /* CC1 PD0, CC2 PD2 */
    UCPD_TypeDef *u = ucpd_of(p);
    if (g.diag_opt & 2u) {                                          /* diagnostics: RM 38.4.6 DBCC. v33: PA9/PA10 are USART1 and PD1/PD3 are SYS_EN/AUD_EN, so this bit is ignored */
        (void)p;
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
    if (p == 0u) { uart_pins(); }   /* v33: PA9/PA10 stay USART1 (J16); they are not driven as UCPD DBCC */
    else         { gpio_mode(GPIOD, 3, 1u); }   /* v33: PD3 stays AUD_EN output, never analog DBCC */
    ucpd_on[p] = 0u;
}

/* ---- ports ---- */
/* TCPP02 byte used while no cable is attached: Low power (default) or, for diagnosis, Normal with the gate driver still OFF (GDP = 0) */
static uint8_t unatt_byte(void) { return (g.diag_opt & 1u) ? (uint8_t)TC_NORM : (uint8_t)TC_LOW; }
static void port_set(uint32_t p, uint32_t st) { g.port[p].state = st; time_update(); st_since[p] = now_ms; }

/* graceful or fault off for the ports in mask, same order always: gate off + VBUS discharge -> TPS off -> wait for VBUS -> TCPP02 Hibernate -> UCPD off.
 * v23: starts one JK_OFF job per port and returns; the main loop steps it (job_step), nothing waits. all_off() calls jobs_drain() right after to complete them synchronously. */
static void ports_off(uint32_t mask, uint32_t wait_ms)
{
    for (uint32_t p = 0; p < 2u; p++) {
        if (!((mask >> p) & 1u)) continue;
        pd_port_stop(p);                                                 /* v12: PE stopped, PHY off (no-op when PD is not active) */
        job_begin(p, JK_OFF);
        jb[p].wait = wait_ms;
        port_set(p, PS_OFFING);
    }
    for (uint32_t p = 0; p < 2u; p++) if ((mask >> p) & 1u) job_step(p);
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

/* v23: the job engine. One job per port; every function returns at once, the waits are timestamps. What a job does is, step for step, what the v22 function of the same name did: only the
 * main loop is no longer held while it waits. A job that finishes by calling enter_port_fault / global_port_fault clears its kind first (those may start a new job or run all_off). */
static void tc_fail_job(uint32_t p, uint32_t e, int global)
{
    jb[p].kind = JK_NONE;
    if (prod_fault_keep_sys(e) || !global) enter_port_fault(p, e);
    else global_port_fault(p, e);
}
/* vbus_off as steps: gate off (GDP = 0) + VBUS discharge (DS Table 11: only in Normal) -> TPS MODE 0x30, EN low `wait` ms later (VBUS polled every pass meanwhile) -> until VBUS < 0.8 V, at most DETACH_DISCH_MS
 * from the start. 650 ms: Type-C R2.4 Table 4-32 tVBUSOFF / tVsafe0V; DS13787 7.8: 10 uF in < 220 ms. j->res = ms until VBUS < 0.8 V was first read, 0xFFFFFFFF if not reached.
 * The caller switches the discharge off by writing the next TCPP02 mode. */
static void vo_begin(uint32_t p, uint32_t tps_wait)
{
    job_t *j = &jb[p];
    time_update();
    j->t0 = now_ms; j->wait = tps_wait; j->vph = VO_DIS; j->dis = (g.port[p].tc_wr & 0x10u) != 0u;
    vb0_ms[p] = 0xFFFFFFFFu;
}
static int vo_step(uint32_t p)
{
    job_t *j = &jb[p];
    volatile port_t *q = &g.port[p];
    time_update();
    switch (j->vph) {
    case VO_DIS:
        if (j->dis && !ow_step(p, TC_DIS)) return 0;
        j->vph = VO_TPS;
        /* fall through */
    case VO_TPS:
        time_update();
        if (!tps_stop_begin(p)) { j->vph = VO_VB; goto vb; }
        j->t1 = now_ms; j->vph = VO_WAIT;
        return 0;
    case VO_WAIT:
        if (vb0_ms[p] == 0xFFFFFFFFu && q->vbus_mv < VBUS_ZERO_MV) vb0_ms[p] = now_ms - j->t1;
        if ((now_ms - j->t1) < j->wait) return 0;
        tps_stop_end(p);
        j->vph = VO_VB;
        /* fall through */
    default:
    vb:
        if (q->vbus_mv < VBUS_ZERO_MV) { j->res = (vb0_ms[p] != 0xFFFFFFFFu) ? vb0_ms[p] : (now_ms - j->t0); return 1; }
        if ((now_ms - j->t0) > DETACH_DISCH_MS) { j->res = 0xFFFFFFFFu; return 1; }
        return 0;
    }
}
static void tc_begin(uint32_t p, uint8_t v, uint32_t cont)
{
    job_begin(p, JK_TC);
    jb[p].v = v; jb[p].aux = (uint8_t)cont;
    job_step(p);
}
/* CC probe (diag_opt bit2): UCPD disabled, dead-battery pull-downs removed by the strobe (RM SYSCFG_CFGR1: UCPDx disabled + strobe = pull-downs disconnected),
 * the two CC pins of the port as GPIO inputs with pull-up (RM GPIOx_PUPDR 01), TCPP02 already in Low power (caller). Same measurement as the cctest firmware, but in the same run
 * and the same cable state as the UCPD detection that follows. Pins are put back to analog with no pull before UCPD is enabled.
 * v23: steps of the arm job (cc_probe_begin, one sample per pass, cc_probe_end); 5 ms settle + 20 samples >= 1 ms apart, nothing waits. */
static void cc_probe_begin(uint32_t p)
{
    GPIO_TypeDef *g1 = p ? GPIOD : GPIOA, *g2 = p ? GPIOD : GPIOB;
    uint32_t n1 = p ? 0u : 8u, n2 = p ? 2u : 15u;
    ucpd_strobe(p);
    g1->PUPDR = (g1->PUPDR & ~(3u << (n1 * 2u))) | (1u << (n1 * 2u));
    g2->PUPDR = (g2->PUPDR & ~(3u << (n2 * 2u))) | (1u << (n2 * 2u));
    gpio_mode(g1, n1, 0u); gpio_mode(g2, n2, 0u);
    jb[p].lo1 = jb[p].lo2 = 0u; jb[p].n = 0u;
}
static void cc_probe_end(uint32_t p)
{
    GPIO_TypeDef *g1 = p ? GPIOD : GPIOA, *g2 = p ? GPIOD : GPIOB;
    uint32_t n1 = p ? 0u : 8u, n2 = p ? 2u : 15u;
    gpio_mode(g1, n1, 3u); gpio_mode(g2, n2, 3u);
    g1->PUPDR &= ~(3u << (n1 * 2u));
    g2->PUPDR &= ~(3u << (n2 * 2u));
    g.arm[p].probe_n = jb[p].n; g.arm[p].probe_lo[0] = jb[p].lo1; g.arm[p].probe_lo[1] = jb[p].lo2;
}
static void job_step(uint32_t p)
{
    job_t *j = &jb[p];
    volatile port_t *q = &g.port[p];
    volatile ext2_t *x = &g.ext2[p];
    uint32_t e;
    time_update();
    switch (j->kind) {
    case JK_DETACH:
        if (j->ph == 0u) {
            if (!vo_step(p)) return;
            if (j->res == 0xFFFFFFFFu) { g.ext[p].det_disch_to++; g.ext[p].det_disch_ms = DETACH_DISCH_MS; } else g.ext[p].det_disch_ms = j->res;
            if (g.off_fail & (1u << p)) { tc_fail_job(p, F_TC_OFF_FAIL, 0); return; }
            j->ph = 1u;
        }
        e = tc_op(p, unatt_byte());                                    /* discharge off (a timeout leaves the rest to the PS_CHECK discharge wait), gate off */
        if (e == TC_PEND) return;
        if (e) { tc_fail_job(p, e, 0); return; }
        j->kind = JK_NONE;
        q->detach_n++; q->cc_sel = 0; deb_pend[p] = 0; det_pend[p] = 0; nc_run[p] = 0;   /* v17: do not clear consec_n on brief detach; NOCC_RESET_MS in PS_UNATT or OK_RESET_MS in PS_ON clears it */
        port_set(p, PS_UNATT);
        return;
    case JK_FAULT:
        if (j->ph == 0u) {
            if (!vo_step(p)) return;
            x->fault_disch_ms = j->res;
            if (g.off_fail & (1u << p)) { tc_fail_job(p, F_TC_OFF_FAIL, 1); return; }
            j->ph = 1u;
        }
        /* aux = 1: too many in a row (hardware-safety class): latch. Low power keeps the CC visible so the sink removal can be seen.
         * else Hibernate (0x08): CC switches OFF = connector CC1c/CC2c open, so no Rp reaches the sink (DS Table 11); also the OCP recovery word (DS Table 13); gate off, no discharge */
        e = tc_op(p, j->aux ? unatt_byte() : (uint8_t)TC_HIB);
        if (e == TC_PEND) return;
        if (e) { tc_fail_job(p, e, 1); return; }
        j->kind = JK_NONE;
        if (j->aux) { x->latched = 1; x->latch_n++; port_set(p, PS_PFAULT); return; }
        if (j->n <= MAX_RETRY) x->hold_ms = ERR_HOLD_MS[j->n - 1u];
        else { x->hold_ms = RECOV_LONG_MS; g.v22.long_retry_n[p]++; }
        x->erecov_n++;
        st_since[p] = now_ms;                                          /* the hold counts from the moment the terminations are gone */
        return;
    case JK_HR:
        if (!vo_step(p)) return;
        j->kind = JK_NONE;
        pd_cur_mv[p] = 5000u;
        if (g.off_fail & (1u << p)) { enter_port_fault(p, F_TC_OFF_FAIL); return; }
        if (j->res == 0xFFFFFFFFu) { enter_port_fault(p, F_TC_VBUS_NOT0); return; }
        pd_hr_t0[p] = j->t2 + j->res;                                  /* tSrcRecover counts from the first VBUS < 0.8 V read */
        pd_hr_wait[p] = 1u;
        return;
    case JK_OFF:
        switch (j->ph) {
        case 0u:
            if (q->tc_wr & 0x10u) { if (!ow_step(p, TC_DIS)) return; j->aux = 1u; }   /* Normal mode possibly with GDP: gate off (GDP = 0) + VBUSD = 1 */
            j->ph = 1u;
            /* fall through */
        case 1u:
            if (!tps_stop_begin(p)) { j->t2 = now_ms; j->ph = 3u; goto ph3; }
            j->t1 = now_ms; j->ph = 2u;
            return;
        case 2u:
            if (vb0_ms[p] == 0xFFFFFFFFu && q->vbus_mv < VBUS_ZERO_MV) vb0_ms[p] = now_ms - j->t1;
            if ((now_ms - j->t1) < j->wait) return;
            tps_stop_end(p);
            j->t2 = now_ms; j->ph = 3u;
            /* fall through */
        case 3u: ph3:
            if (j->aux && q->vbus_mv >= VBUS_ZERO_MV && (now_ms - j->t2) <= 250u) return;   /* the discharge gets 250 ms to bring VBUS below 0.8 V */
            j->ph = 4u;
            /* fall through */
        default:
            if (q->tc_wr != TC_HIB && !ow_step(p, TC_HIB)) return;      /* Hibernate: gate driver off, CC switches off, no discharge (DS Table 11) */
            j->kind = JK_NONE;
            if (ucpd_on[p]) ucpd_stop(p);
            q->state = PS_OFF; q->cc_sel = 0; q->vconn_ra = 0;
            deb_pend[p] = 0; det_pend[p] = 0; tc_fail[p] = 0; vlow_run[p] = 0; dis_run[p] = 0; chk_settle[p] = 0; chk_win_run[p] = 0; pf_gone[p] = 0; nc_run[p] = 0; x->latched = 0; { x->consec_n = 0; xf_unfreeze(p); }
            g.tc_applied &= ~(1u << p);
            pd_act[p] = 0u; g.pd.active &= ~(1u << p);
            return;
        }
    case JK_TPS: {
        int r = tps_boot_step(p);
        if (r == 0) return;
        j->kind = JK_NONE;
        if (r > 0) port_set(p, PS_TPS);
        return; }
    case JK_TC:
        e = tc_op(p, j->v);
        if (e == TC_PEND) return;
        j->kind = JK_NONE;
        if (e) { enter_port_fault(p, e); return; }
        switch (j->aux) {
        case TCN_NORM: {                                               /* Normal: CC switches full, OCP + IANA active, gate still OFF */
            uint8_t r2 = 0;
            if (!tcpp_read(p, 2, &r2)) { enter_port_fault(p, F_TC_I2C); return; }
            q->tc_r2 = r2;
            uint32_t f = tc_flag_fault(r2);
            if (f) enter_port_fault(p, f);
            return; }
        case TCN_DIS:
            dis_run[p] = 1; dis_t0[p] = now_ms; g.ext[p].disch_n++; g.ext3[p].dis_on_n++;   /* tSafe0V 650 ms is counted from here, once per CHECK */
            return;
        case TCN_GATE:
            q->vbus_max_mv = 0; q->iout_max_ma = 0;
            rise_t0[p] = now_ms;
            if (ts_cur_ref[p] < REF_5V) { ts_state[p] = 2u; q->tps_stage = TS_RAMP; }   /* v18: closed at REF = gate_ref, PS_RISE ramps to 5 V */
            port_set(p, PS_RISE);
            return;
        default:                                                       /* TCN_ERECOV: Low power: CC switches close, the UCPD Rp (still enabled) reaches the connector again; gate stays off */
            x->retry_n++;
            q->fault = 0; q->cc_sel = 0; deb_pend[p] = 0; det_pend[p] = 0; nc_run[p] = 0;
            port_set(p, PS_UNATT);
            return;
        }
    case JK_ARM:
        switch (j->ph) {
        case 0u:                                                       /* known state first (= power-on value) */
            e = tc_op(p, TC_HIB);
            if (e == TC_PEND) return;
            if (e) { tc_fail_job(p, e, 1); return; }
            {
                uint8_t r2 = 0;
                if (!tcpp_read(p, 2, &r2)) { tc_fail_job(p, F_TC_I2C, 1); return; }
                q->tc_r2 = r2;
                if ((r2 & 0xC0u) != 0x80u) { tc_fail_job(p, F_TC_ID, 1); return; }   /* bit 7 = 1 TCPP02, bit 6 = 0 (DS Figure 7) */
            }
            if (g.tc_applied == 0u) { g.pack_min_mv = g.pack_mv; g.pack_low_run = 0; g.v22.pack_max_mv = (uint32_t)g.pack_mv; }
            q->fault = 0; q->vbus_max_mv = 0; q->iout_max_ma = 0; q->rise_ms = 0; q->flgn_odd = 0; q->cc_sel = 0; q->vconn_ra = 0;
            deb_pend[p] = 0; det_pend[p] = 0; tc_fail[p] = 0; vlow_run[p] = 0; dis_run[p] = 0; chk_settle[p] = 0; chk_win_run[p] = 0; pf_gone[p] = 0; nc_run[p] = 0; x->latched = 0; { x->consec_n = 0; xf_unfreeze(p); }
            q->vs_seen = 0; q->sr_and = 0xFFFFFFFFu; q->sr_or = 0; q->sr_n = 0;
            cc_run_on[p] = 0; cc_runs[p] = 0; cc_run_max[p] = 0; g.v16.cc_stat[p] = 0;
            last_slow[p] = now_ms;
            g.tc_applied |= 1u << p;
            g.arm[p].n++; g.arm[p].probe_n = 0; g.arm[p].probe_lo[0] = 0; g.arm[p].probe_lo[1] = 0;
            j->ph = (g.diag_opt & 4u) ? 1u : 3u;
            return;
        case 1u:                                                       /* diagnostics: GPIO probe of the CC pins with UCPD still OFF, TCPP02 in the unattached mode */
            e = tc_op(p, unatt_byte());
            if (e == TC_PEND) return;
            if (e) { tc_fail_job(p, e, 1); return; }
            cc_probe_begin(p);
            j->t1 = now_ms; j->ph = 2u;
            return;
        case 2u:                                                       /* 5 ms settle, then 20 samples one per pass (>= 1 ms apart) */
            if (j->n == 0u && (now_ms - j->t1) < 5u) return;
            if (j->n > 0u && (now_ms - j->t1) < 1u) return;
            if (j->n < 20u) {
                GPIO_TypeDef *g1 = p ? GPIOD : GPIOA, *g2 = p ? GPIOD : GPIOB;
                uint32_t n1 = p ? 0u : 8u, n2 = p ? 2u : 15u;
                if (!(g1->IDR & (1u << n1))) j->lo1++;
                if (!(g2->IDR & (1u << n2))) j->lo2++;
                j->n++; j->t1 = now_ms;
                return;
            }
            cc_probe_end(p);
            j->ph = 3u;
            /* fall through */
        case 3u:
            ucpd_start(p, j->aux);                                     /* Rp advertised; dead-battery pull-downs removed (CC switches of the TCPP02 are OFF unless the probe already closed them) */
            j->ph = 4u; j->n = 0u;
            /* fall through */
        case 4u:
            e = tc_op(p, unatt_byte());                                /* Low power: CC switches ~17 ohm, signalling only, gate driver OFF (diagnostic diag_opt bit0: Normal, gate still OFF) */
            if (e == TC_PEND) return;
            if (e) { tc_fail_job(p, e, 1); return; }
            j->t1 = now_ms; j->ph = 5u;
            return;
        default:
            if ((now_ms - j->t1) < 20u) return;                        /* snapshot: what the UCPD/SYSCFG registers really hold while armed (the live dump only shows the state after ports_off) */
            j->kind = JK_NONE;
            g.arm[p].syscfg_cfgr1 = SYSCFG->CFGR1; g.arm[p].ucpd_cfg1 = ucpd_of(p)->CFG1; g.arm[p].ucpd_cr = ucpd_of(p)->CR; g.arm[p].ucpd_sr = ucpd_of(p)->SR;
            port_set(p, PS_UNATT);
            return;
        }
    default:
        return;
    }
}
/* every port gets its job done before this returns: the ONLY synchronous wait left, used by all_off() (global fault, command change, timeout: DSG stays on until both ports are discharged) */
static void jobs_drain(void)
{
    for (;;) {
        int busy = 0;
        for (uint32_t p = 0; p < 2u; p++) if (jb[p].kind != JK_NONE) busy = 1;
        if (!busy) return;
        time_update();
        read_pack();
        for (uint32_t p = 0; p < 2u; p++) if (jb[p].kind != JK_NONE) job_step(p);
        delay_ms(1);
    }
}
static void enter_port_fault(uint32_t p, uint32_t code)
{
    volatile port_t *q = &g.port[p];
    volatile ext2_t *x = &g.ext2[p];
    uint32_t st = q->state;
    if (code == F_VBUS_LIVE) {                                         /* v33: foreign VBUS is local to this port, including PS_OFF */
        q->fault = F_VBUS_LIVE;
        g.v33.vbus_live |= 1u << p;
        if (st != PS_OFF && st != PS_OFFING && st != PS_PFAULT) {
            pd_port_stop(p);
            port_set(p, PS_OFFING);
            ports_off(1u << p, 150u);
        }
        return;
    }
    if (prod_fault_keep_sys(code)) {                                   /* v72: never all_off; re-arm from PS_OFF. Hibernate only if VBUS was up. */
        blog_save(code);
        q->fault = code;
        g.ext[p].pfault_n++; g.ext[p].pfault_last = code; x->last_code = code;
        pd_port_stop(p);
        jb[p].kind = JK_NONE;
        if (st == PS_CHECK || st == PS_TPS || st == PS_GATE || st == PS_RISE || st == PS_ON
            || st == PS_PDTRANS || st == PS_HRESET || st == PS_ERECOV)
            ports_off(1u << p, 150u);
        port_set(p, PS_OFF);
        g.tc_applied &= ~(1u << p);
        pd_act[p] = 0u; g.pd.active &= ~(1u << p);
        tc_fail[p] = 0;
        q->fault = 0;
        return;
    }
    if (!port_level_fault(code) || !ucpd_on[p] || st == PS_OFF || st == PS_DETACH || st == PS_OFFING || st == PS_ARM) { global_port_fault(p, code); return; }
    if (st == PS_PFAULT || st == PS_ERECOV) return;                    /* already shut down (v23: or being shut down by the running job) */
    xf_fault_snap(p, code);                                            /* v21: forensic snapshot before anything changes */
    pd_port_stop(p);                                                   /* v12: PE stopped, PHY off before VBUS goes away */
    q->fault = code;
    g.ext[p].pfault_n++; g.ext[p].pfault_last = code; x->last_code = code;
    uint32_t n = ++x->consec_n;
    port_set(p, PS_ERECOV);
    deb_pend[p] = 0; det_pend[p] = 0; pf_gone[p] = 0; vlow_run[p] = 0; dis_run[p] = 0; chk_settle[p] = 0; chk_win_run[p] = 0; nc_run[p] = 0;
    job_begin(p, JK_FAULT);                                            /* ErrorRecovery requirement: VBUS removed and discharged first (Type-C 4.5.2.2.2.1: shall not drive VBUS), 150 ms TPS discharge */
    jb[p].n = (uint8_t)(n > 255u ? 255u : n);
    jb[p].aux = (n > MAX_RETRY && !recoverable_fault(code)) ? 1u : 0u;   /* too many in a row (hardware-safety class): latch */
    vo_begin(p, 150u);
    job_step(p);
}

static void do_detach(uint32_t p)
{
    pd_port_stop(p);                                                   /* v12 */
    port_set(p, PS_DETACH);
    job_begin(p, JK_DETACH);
    vo_begin(p, 300u);                                                 /* TPS: MODE 0x30, 300 ms, EN low */
    job_step(p);
}

static int detach_seen(uint32_t p, uint32_t cand)
{
    if (cand == g.port[p].cc_sel) { det_pend[p] = 0; return 0; }
    if (!det_pend[p]) { det_pend[p] = 1; det_since[p] = now_ms; return 0; }
    return (now_ms - det_since[p]) >= DETACH_MS;
}

static void port_arm(uint32_t p)
{
    uint32_t rp = g.rp_sel;
    pd_act[p] = (uint8_t)(g.pd.enable == 1u);                          /* v12: PD latched per arm; 0 = v11 */
    if (pd_act[p]) { pd_ever = 1u; g.pd.active |= 1u << p; }
    if ((rp != 1u && rp != 2u) || g.diag_opt > 7u) { enter_port_fault(p, F_TC_BAD_PARAM); return; }
    if (g.pack_adc_raw < 0) return;   /* v42: first ADC sample is not a pack fault; warm OTA used to F_TC_PACK_START and drop SYS_EN */
    if (g.pack_mv < PACK_LOW_MV) { enter_port_fault(p, F_TC_PACK_START); return; }
    port_set(p, PS_ARM);
    job_begin(p, JK_ARM);
    jb[p].aux = (uint8_t)rp;
    job_step(p);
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
static uint32_t pd_port_max_mv(uint32_t p)                              /* v24: the PDO ceiling offered on port p: pd.max_mv, or 5 V while the port is thermally derated */
{
    return ((g.v24.ot_derate_mask >> p) & 1u) ? 5000u : pd_max_mv_cfg();
}
static int pd_hv_gate(uint32_t p)                                       /* the ONLY condition under which REF may go above 0x1A4. v24: bounded by the configured pd.max_mv, not by the thermal 5 V cap: a derate that starts mid-transition lets the Accepted transition finish and the live recap brings it back to 5 V (no F_PD_VBUS fault); a derated port never offers more than 5 V, so nothing above 5 V can be Accepted after the cap */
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
    if (loop_probe_p == p + 1u && ref <= REF_20V && pd_act[p]) return 1; /* v33: ±200 mV probe around the live contract */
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
    c.max_mv = (uint16_t)pd_port_max_mv(p);                              /* v14: 5000 / 9000 / 15000 / 20000; v24: 5000 while this port is derated */
    pd_adv_mv[p] = c.max_mv;
    pd_pwr_seen[p] = e->pwr_req_seq; pd_hr_seen[p] = e->hr_req_seq;
    pd_phy_on(p, g.port[p].cc_sel);
    pd_cmd_start(e, &c);
}
static void pd_hard_reset_cycle(uint32_t p)                             /* PD Hard Reset: vSafe0V, tSrcRecover, then PS_CHECK -> ... -> PS_ON */
{
    pd_hr_seen[p] = pd_pe[p].hr_req_seq;
    port_set(p, PS_HRESET);
    job_begin(p, JK_HR);                                                /* TCPP02 0x58 (gate off + discharge), TPS MODE 0x30 + EN low, wait VBUS < 0.8 V: pd_hr_t0 / pd_hr_wait are set when the job finishes */
    time_update();
    jb[p].t2 = now_ms;
    vo_begin(p, 150u);
    job_step(p);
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
    {   uint32_t mcfg = pd_port_max_mv(p);                              /* v20: pd.max_mv changed while the port is on: offer the new list (no tc_cmd 0 needed); v24: also a derate / derate recovery of this port */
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
    if (jb[p].kind != JK_NONE) { job_step(p); return; }               /* v23: this port's timed job (detach, ErrorRecovery, Hard Reset, off, arm, TPS start, TCPP02 write) owns it; the other port is not waiting for it */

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
        if (q->tc_wr != TC_NORM && q->tc_wr != TC_DIS) { tc_begin(p, TC_NORM, TCN_NORM); return; }   /* Normal: CC switches full, OCP + IANA active, gate still OFF (write + acknowledge + flags as one job) */
        /* v9: VBUS > 0.8 V (charge or a back-feeding sink): switch the TCPP02 VBUS discharge on (0x58: Normal, GDP = 0, VBUSD = 1) ONCE and keep it on. It is never switched off here:
         * v8 switched it off as soon as one sample was < 0.8 V, VBUS came back within ~4 ms and the loop wrote 0x18/0x58 about 155 times per attach (tc_wr_n in j2a/j2b). */
        if (q->vbus_mv > VBUS_ZERO_MV) {
            if (chk_win_run[p]) { chk_win_run[p] = 0; x3->win_rst_n++; } /* VBUS went back above 0.8 V: the vSafe0V window restarts */
            if (!dis_run[p]) { tc_begin(p, TC_DIS, TCN_DIS); return; }   /* tSafe0V 650 ms is counted from the acknowledged write, once per CHECK */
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
        tps_begin(p);                                                  /* v23: job; PS_TPS when the TPS is up. The discharge (if on) stays on during the TPS ramp; PS_GATE releases it with the gate write */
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
        tc_begin(p, TC_GATE, TCN_GATE);                                /* GDP = 1: TCPP02 closes Q14+Q27 / Q15+Q28 (DS 6.3, VGS 5 V); PS_RISE when acknowledged */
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
        tc_begin(p, unatt_byte(), TCN_ERECOV);                         /* Low power: CC switches close, the UCPD Rp (still enabled) reaches the connector again; gate stays off */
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
    if (st == PS_OFF || g.fault || jb[p].kind != JK_NONE) return;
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

static int ot_hold(uint32_t p)
{
    uint32_t m = g.v24.ot_cut_mask;
    return (int)(((m >> p) & 1u) || (m & OT_CUT_SYS));
}
static void tc_poll(void)
{
    uint32_t req = g.tc_cmd;
    if (req > 3u) { enter_fault(F_TC_BAD_CMD); return; }              /* unknown command: everything off (all_off clears tc_cmd) */
    int allowed = (applied_cmd == 3u || applied_cmd == 4u) && g.stage == STG_DSG && !prod_fault_blocks_start(g.fault) && dsg_wanted && i2c_fail_run == 0;
    if (g.v33.uv_hold) allowed = 0;
    uint32_t waiting = 0;
    for (uint32_t p = 0; p < 2u; p++) {
        uint32_t want = ((req >> p) & 1u) && !ot_hold(p) && !(g.v33.vbus_live & (1u << p)) && !(g.v33.loopback & (1u << p));   /* v24 thermal; v33 local VBUS_LIVE / LOOPBACK hold this port off */
        if (!want && g.port[p].state != PS_OFF) { if (g.port[p].state != PS_OFFING) ports_off(1u << p, 300u); continue; }
        if (want && g.port[p].state == PS_OFF) {
            if (!allowed) { waiting = 1; continue; }
            port_arm(p);
            if (prod_fault_blocks_start(g.fault)) return;
        }
    }
    g.tc_stage = g.tc_applied ? 2u : (waiting ? 1u : 0u);
}

/* ---- v26: BQ25756 U1 on I2C2 (chg.h holds the sequence and the gating rules) ---- */
static int u1_rd(void *ctx, uint8_t reg, uint8_t *dst, uint32_t n)
{
    (void)ctx;
    uint32_t e = g.errors;
    cur = I2C2;
    int ok = i2c_read(U1_ADDR, reg, dst, n);
    g.errors = e | (g.errors & ~ERR_NACK);   /* an absent / unpowered U1 (no J5) must not set the sticky NACK flag the BQ76920 diagnostics use */
    return ok;
}
static int u1_wr(void *ctx, uint8_t reg, const uint8_t *src, uint32_t n)
{
    (void)ctx;
    uint32_t e = g.errors;
    cur = I2C2;
    int ok = i2c_writen(U1_ADDR, reg, src, n);
    g.errors = e | (g.errors & ~ERR_NACK);
    return ok;
}
#define U1_CYCLE_MS 1000u        /* configuration re-check period */
#define U1_RETRY_MS 250u         /* after a failed cycle */
#define U1_STATUS_MS 100u
static chg_t u1;
static const chg_bus_t u1_bus = {u1_rd, u1_wr, 0};
static uint8_t u1_run, u1_cfg_ok, u1_st_ok, u1_hot[3], u1_bq_hot, u1_mcu_hot, bms_pass_ok, bms_fresh;
static uint32_t u1_next_cycle, u1_next_status, u1_cfg_ms, u1_st_ms, bms_pass_ms;
static uint32_t prod_iac_target_ma;   /* 0 = POR 20 A; set by prod_auto_iac */
static void u1_mirror(void)
{
    volatile v26_t *o = &g.v26;
    o->reg21 = u1.st[0]; o->reg22 = u1.st[1]; o->reg23 = u1.st[2]; o->reg24 = u1.st[3];
    o->vac_raw = u1.vac; o->vbat_raw = u1.vbat; o->ibat_raw = u1.ibat; o->ts_raw = u1.ts; o->iac_raw = u1.iac;
    o->cfg_writes = u1.writes; o->cfg_err = u1.cfg_err; o->nack_cnt = u1.nack_cnt;
    o->rb15 = u1.rb15; o->rb14 = u1.rb14; o->rb1a = u1.rb1a; o->rb2b = u1.rb2b; o->rb00 = u1.rb00; o->rb02 = u1.rb02;
    o->chg_ichg_reg = u1.rb02; o->chg_mpp_reg = u1.mpp; o->chg_vac_dpm_reg = u1.rb08;
}
/* v30: charge-input select. PC1 = LM_EN_USB (J1), PC2 = LM_EN_SOL (J5). The two enables are never HIGH together.
 * chg_in_sel 0 = J5 (boot), 1 = J1, 2 = both off; any other value is ignored and the pins stay as they are.
 * A change stops charge first, drops both enables, waits CHG_SRC_DEAD_MS in the main loop, then raises the selected pin. */
#define CHG_SRC_DEAD_MS 50u
#define CHG_SRC_TELEM_MS 100u
static uint32_t chg_src_applied;     /* 0 J5, 1 J1, 2 both off; matches the boot pins */
static uint32_t chg_src_want;
static uint8_t chg_src_dead;
static uint32_t chg_src_t0, chg_src_telem_t0;
static uint8_t chg_src_telem_run;
static void chg_src_both_low(void)
{
    GPIOC->BSRR = (1u << (1u + 16u)) | (1u << (2u + 16u));
}
static void chg_src_drive(uint32_t sel)
{
    chg_src_both_low();
    if (sel == 0u) GPIOC->BSRR = 1u << 2;          /* J5: PC2 HIGH, PC1 stays LOW */
    else if (sel == 1u) GPIOC->BSRR = 1u << 1;     /* J1: PC1 HIGH, PC2 stays LOW */
    chg_src_applied = sel;
    g.v26.chg_in_active = sel == 0u ? 1u : sel == 1u ? 2u : 0u;
}
static uint8_t chg_src_hold(void) { return (uint8_t)(chg_src_dead || chg_src_applied == 2u); }
static void chg_src_stop_charge(void)
{
    uint32_t dsg_on;
    time_update();
    chg_ce_set(0);
    dsg_on = (uint32_t)dsg_wanted && !g.fault && g.stage == STG_DSG;
    chg_ctl_leave(&chg_ctl, &chg_ops, dsg_on, now_ms);
    g.v26.ce_allowed = 0u;
    g.v26.chg_on_requested = chg_ctl.requested;
}
static void chg_src_task(void)
{
    uint32_t sel;
    time_update();
    sel = g.v26.chg_in_sel;
    if (sel > 2u) sel = chg_src_dead ? chg_src_want : chg_src_applied;   /* ignore: do not change the mode */
    if (chg_src_dead) {
        if (sel != chg_src_want) { chg_src_want = sel; chg_src_t0 = now_ms; }   /* both enables already LOW: take the new target and restart the dead time */
        if ((now_ms - chg_src_t0) >= CHG_SRC_DEAD_MS) { chg_src_dead = 0u; chg_src_drive(chg_src_want); }
        else g.v26.chg_in_active = 3u;
        return;
    }
    if (sel == chg_src_applied) {
        g.v26.chg_in_active = sel == 0u ? 1u : sel == 1u ? 2u : 0u;
        return;
    }
    chg_src_stop_charge();
    chg_src_both_low();
    chg_src_dead = 1u;
    chg_src_want = sel;
    chg_src_t0 = now_ms;
    g.v26.chg_in_active = 3u;
}
static int32_t chg_src_mv(uint32_t ch)
{
    int32_t raw;
    if (!adc_ok) return 0;
    raw = adc_one(ch);
    if (raw < 0) return 0;
    return (int32_t)(((uint32_t)raw * 3316u * 11u) / 4095u);   /* divider 100k / 10k, ADC reference assumed 3316 mV */
}
static void chg_src_telem(void)
{
    time_update();
    g.v26.ch224_pg = ((GPIOB->IDR >> 3) & 1u) ? 0u : 1u;   /* PB3 LOW = CH224Q PD contract */
    if (!chg_src_telem_run) { chg_src_telem_run = 1u; chg_src_telem_t0 = now_ms; }
    if ((now_ms - chg_src_telem_t0) < CHG_SRC_TELEM_MS) return;
    chg_src_telem_t0 = now_ms;
    g.v26.vusb_mv = chg_src_mv(17u);   /* PC4 ADC_IN17 */
    g.v26.vsol_mv = chg_src_mv(18u);   /* PC5 ADC_IN18 */
}
static void u1_ce(void)
{
    uint32_t t = now_ms;
    chg_in_t in;
    in.cfg_ok = u1_cfg_ok && (t - u1_cfg_ms) < CHG_CFG_MAX_AGE_MS;
    in.status_ok = u1_st_ok && (t - u1_st_ms) < CHG_STATUS_MAX_AGE_MS;
    in.reg22 = u1.st[1]; in.reg23 = u1.st[2]; in.reg24 = u1.st[3];
    in.bms_present = bms_pass_ok && (t - bms_pass_ms) < 500u;
    in.sys_stat = g.raw_a[0]; in.gpio_in = g.gpio_in;
    in.alert_cc = cc_alert_hold || (g.raw_a[0] & 0x80u) || ((g.raw_a[0] & 0x10u) && cc_want) || g.v43.cc_fault || cc_want;
    in.cells_valid = in.bms_present; in.min_cell_mv = g.min_cell_mv; in.max_cell_mv = g.max_cell_mv; in.stack_mv = g.bat_mv_n5;   /* v27: cell / stack readings do not depend on the BMS FETs */
    {   /* NTC1..3: invalid counts as hot; trip at ot_derate_dc, release at the existing derate clear threshold */
        int32_t thr = ot_thr(g.v24.ot_derate_dc), clr = ot_clr_eff(g.v24.ot_derate_dc, g.v24.ot_derate_clr_dc);
        uint32_t blk = 0u;
        for (uint32_t i = 0; i < 3u; i++) {
            int32_t v = 0;
            if (!ot_ntc_temp(i, &v) || v >= thr) u1_hot[i] = 1u;
            else if (v <= clr) u1_hot[i] = 0u;
            blk |= u1_hot[i];
        }
        in.ntc_block = blk;
    }
    {   /* BQ76920 / STM32 die: the existing cut thresholds; an invalid reading is "not tripped" exactly as in thermal_eval() */
        int32_t v = 0;
        if (ot_bq_temp(&v)) { if (v >= ot_thr(g.v24.ot_bq_cut_dc)) u1_bq_hot = 1u; else if (v <= ot_clr_eff(g.v24.ot_bq_cut_dc, g.v24.ot_bq_clr_dc)) u1_bq_hot = 0u; }
        if (ot_mcu_temp(&v)) { if (v >= ot_thr(g.v24.ot_mcu_cut_dc)) u1_mcu_hot = 1u; else if (v <= ot_clr_eff(g.v24.ot_mcu_cut_dc, g.v24.ot_mcu_clr_dc)) u1_mcu_hot = 0u; }
        in.therm_block = u1_bq_hot || u1_mcu_hot || (g.v24.ot_cut_mask & OT_CUT_SYS);
    }
    in.fault = g.fault || g.stage == STG_FAULT || g.off_fail;
    uint32_t m = chg_block_mask(&in);
    {   /* v27: PC0 goes HIGH (charging enabled) only inside chg_ctl_step() (after SYS_CTRL2 = 0x03 read back) and LOW again at once on any block */
        chg_step_in_t si;
        uint32_t dsg_on = (uint32_t)dsg_wanted && !g.fault && g.stage == STG_DSG;
        si.now = t; si.mask = m;
        si.ready = dsg_on && pack_ok();
        si.sc2_ok = in.bms_present && (g.raw_a[5] & 0x03u) == CHG_SC2_DSG;
        si.poll = bms_fresh; si.sc2 = g.raw_a[5]; si.sys_stat = g.raw_a[0];
        si.want_dsg = dsg_on;
        si.alert_cc = in.alert_cc;
        bms_fresh = 0u;
        if (chg_src_hold()) {                                           /* v30: input off or switching: do not start charge */
            chg_ctl_leave(&chg_ctl, &chg_ops, dsg_on, t);
        } else chg_ctl_step(&chg_ctl, &chg_ops, &si);
        if (!chg_ctl.on) chg_ce_set(0);
        volatile v26_t *o = &g.v26;
        o->chg_on_requested = chg_ctl.requested; o->sys_ctrl2_rd = chg_ctl.sc2_rd; o->chg_state = chg_ctl_state(&chg_ctl); o->chg_reason = chg_ctl.reason;
        o->chg_starts = chg_ctl.starts; o->chg_stops = chg_ctl.stops; o->chg_ibat_ma = chg_ctl.on ? (uint32_t)chg_ctl.ibat_ma : 0u; o->chg_oc_ms = chg_ctl.oc_ms;
    }
    g.v26.ce_block_mask = m;
    g.v26.ce_allowed = chg_ctl.on;
}
/* v31: clamp the host ICHG request and decide whether MPPT may be on. EN_MPPT is allowed only on the active J5 input. */
static uint32_t chg_mppt_applied;   /* last accepted chg_mppt_en, 0 or 1; boot 0 */
static void u1_v31_ram(void)
{
    uint32_t ma = chg_ichg_clamp_ma(g.v26.chg_ichg_ma);
    g.v26.chg_ichg_ma = ma;
    g.v26.chg_vac_dpm_mv = chg_vac_dpm_clamp_mv(g.v26.chg_vac_dpm_mv);
    if (g.v26.chg_mppt_en <= 1u) chg_mppt_applied = g.v26.chg_mppt_en;
}
static uint8_t u1_mppt_want(void)
{
    return (uint8_t)(chg_mppt_applied == 1u && chg_src_applied == 0u && g.v26.chg_in_active == 1u && !chg_src_dead);
}
static void u1_v31_apply(void)
{
    u1_v31_ram();
    u1.ichg_want = chg_ichg_code(g.v26.chg_ichg_ma);
    u1.mppt_want = u1_mppt_want();
    u1.vac_dpm_want = chg_vac_dpm_code(g.v26.chg_vac_dpm_mv);
    u1.iac_dpm_want = prod_iac_target_ma ? chg_iac_dpm_code(prod_iac_target_ma) : 0;
}
static void u1_task(void)
{
    time_update();
    uint32_t t = now_ms;
    if (!u1_run) { u1_run = 1u; u1_hot[0] = u1_hot[1] = u1_hot[2] = 1u; u1_bq_hot = u1_mcu_hot = 0u; u1_next_cycle = t; u1_next_status = t; u1.ph = CHG_IDLE; }
    u1_v31_ram();
    {
        uint16_t want_iac = prod_iac_target_ma ? chg_iac_dpm_code(prod_iac_target_ma) : 0;
        uint32_t other = (chg_ichg_code(g.v26.chg_ichg_ma) != u1.ichg_want || u1_mppt_want() != u1.mppt_want ||
                          chg_vac_dpm_code(g.v26.chg_vac_dpm_mv) != u1.vac_dpm_want);
        if (u1.ph == CHG_IDLE && u1_cfg_ok && !other && want_iac && want_iac != u1.iac_dpm_want) {
            if (chg_iac_dpm_live(&u1, &u1_bus, want_iac)) u1_mirror();
            else u1_next_cycle = t;
        } else if (u1.ph == CHG_IDLE && (other || want_iac != u1.iac_dpm_want))
            u1_next_cycle = t;                                /* ICHG / MPPT / VAC_DPM: full cycle, REG0x15 first */
    }
    if (u1.ph != CHG_IDLE) {                                   /* a configuration cycle is running: one U1 transaction per main-loop pass */
        int r = chg_cfg_step(&u1, &u1_bus);
        if (r == CHG_STEP_OK) {
            u1_cfg_ok = 1u; u1_cfg_ms = t; u1_st_ok = 1u; u1_st_ms = t; u1.ph = CHG_IDLE;
            u1_next_cycle = t + U1_CYCLE_MS; u1_next_status = t + U1_STATUS_MS; g.v26.cycles++;
        } else if (r == CHG_STEP_FAIL) {
            u1_cfg_ok = 0u; u1_st_ok = 0u; u1.ph = CHG_IDLE; u1_next_cycle = t + U1_RETRY_MS;
        } else if (u1.ph == 10u) {
            u1_cfg_ok = 0u;                                   /* mismatch found: the configuration is no longer trusted while it is rewritten */
        }
        u1_mirror();
    } else if ((int32_t)(t - u1_next_cycle) >= 0) {
        u1_v31_apply();
        chg_cfg_begin(&u1);
    } else if (u1_cfg_ok && (int32_t)(t - u1_next_status) >= 0) {
        u1_next_status = t + U1_STATUS_MS;
        int ok = chg_status_read(&u1, &u1_bus);
        if (ok && chg_ctl.on) ok = chg_ibat_read(&u1, &u1_bus);   /* v27: IBAT every 100 ms while charging (the 1 s configuration cycle is too slow for the 1 s over-current rule) */
        if (ok) { u1_st_ok = 1u; u1_st_ms = t; }
        else { u1_cfg_ok = 0u; u1_st_ok = 0u; u1_next_cycle = t; }   /* U1 gone (J5 lost): charging off at once, probe again from the next pass */
        u1_mirror();
        if (ok && chg_ctl.on) (void)chg_ctl_oc(&chg_ctl, &chg_ops, u1.ibat, t);   /* > 16 A for > 1 s: PC0 LOW (charging disabled), CHG_ON off, latched */
    }
    g.v26.cfg_ok = u1_cfg_ok && (t - u1_cfg_ms) < CHG_CFG_MAX_AGE_MS;
    u1_ce();
}

/* ---- v33 autonomous production ---- */
static prod_btn_t prod_btn;
static uint32_t prod_sel_seen, prod_mppt_seen, prod_tmr_hold;
static uint32_t prod_dpm_seen, prod_j1_dpm_ok, prod_j5_dpm_ok;
static int32_t prod_j1_idle_mv, prod_j5_idle_mv;
static uint32_t prod_ichg_seen, prod_ch224_ms, prod_j1_seen_ms, prod_j1_req_mv, prod_j1_gone_ms, prod_j5_gone_ms, prod_j5_kick_ms;
static uint8_t prod_j1_req = 0xFFu;   /* 0xFF = no pick this plug; 0..4 = last SPR request */
static uint8_t prod_j1_seen, prod_j1_got;
static uint8_t prod_j1_src[PROD_J1_SRCCAP_N];
static prod_ichg_st_t prod_ichg;
static prod_iac_st_t prod_iac;
#ifndef OTA_SLOT
#define OTA_SLOT 0u
#endif
static uint8_t ota_buf[OTA_PAYLOAD_MAX];
static uint32_t ota_our_seq, ota_confirmed, ota_ok, ota_t0;
static uint32_t prod_off_t0, prod_json_ms, prod_loop_t0;
static uint8_t prod_loop_ph, prod_uart_n;
static char prod_line[PROD_CMD_MAX], prod_json_buf[PROD_JSON_MAX];
#define URX_N 256u
static uint8_t urx[URX_N];
static volatile uint32_t urx_h, urx_t;
static int32_t prod_loop_v0, prod_loop_dv;
static uint32_t prod_loop_ref0, prod_fan_prev, prod_fan2_prev, fan2_pwm, fan2_mode;
static int32_t fan_m6_c10 = -32768;
static uint32_t fan_m6_ms, fan_m6_got, fan1_trip, fan2_trip;
static volatile uint32_t wake_pending;   /* written from EXTI/RTC ISRs; host never takes Stop */
static uint32_t stop_holdoff_ms, wake_short_latched;

static void uart_pins(void)
{
    GPIOA->AFR[1] = (GPIOA->AFR[1] & ~((0xFu << 4) | (0xFu << 8))) | (1u << 4) | (1u << 8);   /* PA9 / PA10 AF1 = USART1 */
    gpio_mode(GPIOA, 9, 2u);
    gpio_mode(GPIOA, 10, 2u);
}
static void uart_rx_push(uint8_t c)
{
    uint32_t n = (urx_h + 1u) & (URX_N - 1u);
    if (n == urx_t) return;
    urx[urx_h] = c;
    urx_h = n;
}
static void uart_rx_hw(void)
{
    uint32_t isr = USART1->ISR;
    if (isr & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE)) {
        USART1->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
    }
    while (USART1->ISR & USART_ISR_RXNE_RXFNE) {
#ifdef HOST_STM32G0XX_H
        uart_rx_push((uint8_t)(sim_usart1_rdr() & 0xFFu));
#else
        uart_rx_push((uint8_t)(USART1->RDR & 0xFFu));
#endif
    }
}
#ifndef HOST_STM32G0XX_H
void USART1_IRQHandler(void)
{
    uart_rx_hw();
}
void EXTI2_3_IRQHandler(void)
{
    uint32_t f = EXTI->FPR1, r = EXTI->RPR1;
    if ((f | r) & (1u << 3)) wake_pending |= PROD_WAKE_PB3;
    EXTI->RPR1 = 1u << 3;
    EXTI->FPR1 = 1u << 3;
}
void EXTI4_15_IRQHandler(void)
{
    uint32_t f = EXTI->FPR1, r = EXTI->RPR1;
    if ((f | r) & (1u << 5)) wake_pending |= PROD_WAKE_PB5;
    if ((f | r) & (1u << 9)) wake_pending |= PROD_WAKE_PD9;
    EXTI->RPR1 = (1u << 5) | (1u << 9);
    EXTI->FPR1 = (1u << 5) | (1u << 9);
}
void RTC_TAMP_IRQHandler(void)
{
    wake_pending |= PROD_WAKE_WUT;
    EXTI->RPR1 = 1u << 19;
    RTC->WPR = 0xCAu;
    RTC->WPR = 0x53u;
    RTC->SCR = RTC_SCR_CWUTF;
    RTC->WPR = 0xFFu;
}
#endif
static int uart_rx_pop(uint8_t *c)
{
#ifdef HOST_STM32G0XX_H
    uart_rx_hw();
#endif
    if (urx_t == urx_h) return 0;
    *c = urx[urx_t];
    urx_t = (urx_t + 1u) & (URX_N - 1u);
    return 1;
}
static void uart_init(void)
{
    uart_pins();
    USART1->CR1 = 0;
    USART1->BRR = 139u;                                              /* 16 MHz / 115200 */
    USART1->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
    USART1->CR3 = USART_CR3_EIE;
#ifndef HOST_STM32G0XX_H
    NVIC_SetPriority(USART1_IRQn, 0u);
    NVIC_EnableIRQ(USART1_IRQn);
#endif
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE_RXFNEIE | USART_CR1_FIFOEN;
#ifndef HOST_STM32G0XX_H
    __enable_irq();
#endif
}
static void uart_putc(char c)
{
    uint32_t t = 200000u;
    while (!(USART1->ISR & USART_ISR_TXE_TXFNF) && --t) {}
    USART1->TDR = (uint8_t)c;
}
static void uart_write(const char *s, uint32_t n)
{
    for (uint32_t i = 0; i < n; i++) uart_putc(s[i]);
}
static void uart_hex8(uint32_t v)
{
    static const char h[] = "0123456789abcdef";
    uint32_t i;
    for (i = 8u; i > 0u; i--) uart_putc(h[(v >> ((i - 1u) * 4u)) & 0xFu]);
}
/* Same 2336 B `g` as OpenOCD `mdw 0x20000000 584`, over J16. */
static void uart_dump_ram(void)
{
    const volatile uint32_t *w = (const volatile uint32_t *)&g;
    uint32_t i, n = (uint32_t)(sizeof(g) / 4u);
    iwdg_kick();
    for (i = 0u; i < n; i++) {
        if ((i & 7u) == 0u) {
            if (i) uart_putc('\n');
            uart_write("0x", 2);
            uart_hex8(0x20000000u + i * 4u);
            uart_write(": ", 2);
            iwdg_kick();
        } else uart_putc(' ');
        uart_hex8(w[i]);
    }
    uart_write("\n{\"dump\":2336}\n", 15);
}
static void iwdg_init(void)
{
    RCC->CSR |= RCC_CSR_LSION;
    {
        uint32_t t = 200000u;
        while (!(RCC->CSR & RCC_CSR_LSIRDY) && --t) {}
    }
    IWDG->KR = 0x5555u;
    IWDG->PR = 4u;                                                   /* /64: ~500 Hz from LSI 32 kHz */
    IWDG->RLR = 1499u;                                               /* ~3.0 s */
    {
        uint32_t t = 200000u;
        while (IWDG->SR && --t) {}
    }
    IWDG->KR = 0xCCCCu;
    IWDG->KR = 0xAAAAu;
    g.v33.iwdg_on = 1u;
}
static void iwdg_feed(void) { if (g.v33.iwdg_on) IWDG->KR = 0xAAAAu; }
static void iwdg_kick(void) { iwdg_feed(); } /* also forward-declared above bq_ship_reboot() */
static void fan_pwm_init(void)
{
    GPIOB->AFR[0] = (GPIOB->AFR[0] & ~(0xFu << 16)) | (1u << 16);    /* PB4 AF1 TIM3_CH1 */
    GPIOC->AFR[1] = (GPIOC->AFR[1] & ~(0xFu << 0)) | (1u << 0);      /* PC8 AF1 TIM3_CH3 */
    gpio_mode(GPIOB, 4, 2u);
    gpio_mode(GPIOC, 8, 2u);
    TIM3->PSC = 0;
    TIM3->ARR = 639u;                                                /* 16 MHz / 640 = 25 kHz */
    TIM3->CCR1 = 0; TIM3->CCR3 = 0;
    TIM3->CCMR1 = TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1PE;
    TIM3->CCMR2 = TIM_CCMR2_OC3M_1 | TIM_CCMR2_OC3M_2 | TIM_CCMR2_OC3PE;
    TIM3->CCER = TIM_CCER_CC1E | TIM_CCER_CC3E;
    TIM3->EGR = TIM_EGR_UG;
    TIM3->CR1 = TIM_CR1_CEN;
}
static void fan_pwm_set2(uint32_t pct1, uint32_t pct2)
{
    if (pct1 > 100u) pct1 = 100u;
    if (pct2 > 100u) pct2 = 100u;
    g.v33.fan_pwm = pct1;
    fan2_pwm = pct2;
    TIM3->CCR1 = pct1 * 640u / 100u;
    TIM3->CCR3 = pct2 * 640u / 100u;
}
static void fan_pwm_set(uint32_t pct)
{
    fan_pwm_set2(pct, pct);
}
static void fans_apply(int32_t tmax_board)
{
    int32_t t1 = prod_fan_m6_t(fan_m6_got, fan_m6_c10, now_ms, fan_m6_ms);
    uint32_t p1, p2;
    fan1_trip = prod_fan_trip(fan1_trip, t1, PROD_FAN_SOC_ON_DC, PROD_FAN_SOC_OFF_DC);
    fan2_trip = prod_fan_trip(fan2_trip, tmax_board, PROD_FAN_NTC_ON_DC, PROD_FAN_NTC_OFF_DC);
    p1 = prod_fan_out(g.v33.fan_mode, t1, prod_fan_prev, fan1_trip);
    p2 = prod_fan_out(fan2_mode, tmax_board, prod_fan2_prev, fan2_trip);
    fan_pwm_set2(p1, p2);
    prod_fan_prev = p1;
    prod_fan2_prev = p2;
}
static void sys_rails(int on)
{
    if (on) {
        if (g.stage != STG_DSG || !dsg_wanted || g.pack_mv < PACK_LOW_MV) return;
        GPIOD->BSRR = 1u << 8;                                       /* v54: I2C1_PU before TPS / TCPP */
        gpio_mode(GPIOD, 8, 1u);
        GPIOC->BSRR = 1u << 7;                                       /* FAN5V_EN after DSG */
        GPIOD->BSRR = (1u << 3) | (1u << 1);                         /* AUD_EN then SYS_EN */
        GPIOA->BSRR = 1u << 12;                                      /* AMP_SD high = amp not shutdown; mute later if needed */
        g.v33.sys_on = 1u; g.v33.pwr_state = PROD_ST_ON;
        g.pd.max_mv = 20000u;
    } else {
        GPIOD->BSRR = 1u << (1u + 16u);                              /* SYS_EN first */
        g.tc_cmd = 0;
        GPIOD->BSRR = 1u << (3u + 16u);                              /* AUD_EN only after SYS_EN is low */
        GPIOC->BSRR = 1u << (7u + 16u);
        fan_pwm_set(0);
        g.v33.sys_on = 0u;
    }
}
static int chg_input_present(void)
{
    return (g.v26.vusb_mv >= PROD_IN_PRESENT_MV) || (g.v26.vsol_mv >= PROD_IN_PRESENT_MV);
}
static void prod_auto_dpm(uint32_t sel)
{
    if (g.v26.chg_vac_dpm_mv != prod_dpm_seen) {                      /* host wrote chg_vac_dpm_mv */
        prod_dpm_seen = g.v26.chg_vac_dpm_mv;
        return;
    }
    if (sel == 0u) {
        g.v26.chg_vac_dpm_mv = 12000u;
        prod_dpm_seen = 12000u;
        prod_j1_dpm_ok = 0u;
        return;
    }
    if (sel != 1u) return;                                           /* keep latched J1 DPM through U12 hold */
    if (g.v26.vusb_mv < PROD_IN_PRESENT_MV) return;                  /* unplug debounce owns the clear */
    if (prod_dpm_should_recapture(prod_j1_dpm_ok, prod_j1_idle_mv, g.v26.vusb_mv, prod_j1_req_mv)) {
        prod_j1_idle_mv = g.v26.vusb_mv;
        g.v26.chg_vac_dpm_mv = prod_auto_vac_dpm_mv(prod_j1_idle_mv);
        prod_dpm_seen = g.v26.chg_vac_dpm_mv;
        prod_j1_dpm_ok = 1u;
    }
}
/* Scan SRCCAP until the bus has settled on the best SPR. PG does not skip this:
 * CFG1 already asks 20 V, which can be worse than 15 V / 3 A. Write 0x0A on a change;
 * skip the first 20 V write (CFG default). Keep scanning until PG matches req_mv. */
static void prod_j1_negotiate(uint32_t present_ms)
{
    uint32_t mv = 0, ma = 0;
    uint8_t code;
    int32_t d;
    if (present_ms < 80u) return;
    if (prod_j1_got) return;                                         /* v53: do not re-pick SPR under sag */
    if (prod_j1_req <= 4u && g.v26.ch224_pg && prod_j1_req_mv) {
        d = g.v26.vusb_mv - (int32_t)prod_j1_req_mv;
        if (d < 0) d = -d;
        if ((uint32_t)d <= 1500u) return;                            /* settled: do not flap under load */
    }
    if ((now_ms - prod_ch224_ms) < 100u) return;
    prod_ch224_ms = now_ms;
    if (!ch224_xfer_rd(CH224_REG_CAP, prod_j1_src, PROD_J1_SRCCAP_N)) return;
    if (!prod_pd_best_spr(prod_j1_src, PROD_J1_SRCCAP_N, &mv, &ma)) return;
    code = prod_ch224_volt_code(mv);
    if (code > 4u) return;
    if (code != prod_j1_req) {
        if (!(code == 4u && prod_j1_req == 0xFFu) && !ch224_xfer_wr(CH224_REG_V, code)) return;
        prod_j1_req = code;
        prod_j1_req_mv = mv;
    }
    if (ma) prod_ichg.pdo_ma = ma;
}
static void prod_auto_input(void)
{
    uint32_t sel, present_ms = 0, picked;
    if (g.v33.prod_en != 1u) return;
    if (g.v26.chg_in_sel != prod_sel_seen) {                         /* host wrote chg_in_sel */
        g.v33.chg_in_auto = 0u;
        prod_sel_seen = g.v26.chg_in_sel;
        return;
    }
    if (g.v33.chg_in_auto != 1u) return;
    if (g.v26.vusb_mv < PROD_IN_PRESENT_MV) {
        if (!prod_j1_gone_ms) prod_j1_gone_ms = now_ms ? now_ms : 1u;
        if (prod_j1_unplug_commit(now_ms - prod_j1_gone_ms)) {
            prod_j1_seen = 0u;
            prod_j1_req = 0xFFu;
            prod_j1_req_mv = 0u;
            prod_j1_got = 0u;
            prod_j1_dpm_ok = 0u;
            if (prod_iac_reset_on_unplug(prod_iac.huntsel, 1u))
                prod_iac_st_init(&prod_iac);
        }
    } else {
        prod_j1_gone_ms = 0u;
        if (!prod_j1_seen) { prod_j1_seen = 1u; prod_j1_seen_ms = now_ms; }
        present_ms = now_ms - prod_j1_seen_ms;
        prod_j1_negotiate(present_ms);
    }
    if (g.v26.vsol_mv < PROD_IN_PRESENT_MV) {
        if (!prod_j5_gone_ms) prod_j5_gone_ms = now_ms ? now_ms : 1u;
        if (prod_j1_unplug_commit(now_ms - prod_j5_gone_ms)) {
            prod_j5_dpm_ok = 0u;
            prod_j5_idle_mv = 0;
        }
    } else {
        prod_j5_gone_ms = 0u;
        if (!prod_j5_dpm_ok || g.v26.vsol_mv > prod_j5_idle_mv) {
            prod_j5_idle_mv = g.v26.vsol_mv;
            prod_j5_dpm_ok = 1u;
        }
    }
    sel = prod_in_sel(g.v26.vusb_mv, g.v26.ch224_pg, g.v26.vsol_mv, g.v26.chg_in_sel);
    picked = (prod_j1_req <= 4u) ? 1u : 0u;
    if (picked && !prod_j1_got &&
        prod_j1_ready(g.v26.vusb_mv, g.v26.ch224_pg, present_ms, 1u, prod_j1_req_mv, 0u))
        prod_j1_got = 1u;
    if (prod_j1_got && g.v26.vusb_mv < PROD_IN_PRESENT_MV &&
        !prod_j1_unplug_commit(now_ms - prod_j1_gone_ms))
        sel = 1u;                                                    /* PD reset blip: keep U12 */
    else if (sel == 1u &&
             !prod_j1_ready(g.v26.vusb_mv, g.v26.ch224_pg, present_ms, picked, prod_j1_req_mv, prod_j1_got))
        sel = (g.v26.vsol_mv >= PROD_IN_PRESENT_MV) ? 0u : 2u;       /* U12 off until pick+PG or timeout */
    if (g.v33.loopback && sel == 1u) sel = (g.v26.vsol_mv >= PROD_IN_PRESENT_MV) ? 0u : 2u;
    g.v26.chg_in_sel = sel;
    prod_sel_seen = sel;
    {
        int32_t iac = (int32_t)((g.v26.iac_raw * 8) / 10);
        int32_t vin = (sel == 0u) ? g.v26.vsol_mv : g.v26.vusb_mv;
        int32_t idle = (sel == 0u) ? (prod_j5_dpm_ok ? prod_j5_idle_mv : 0)
                                   : (prod_j1_dpm_ok ? prod_j1_idle_mv : 0);
        uint32_t drawing = 0u;
        if ((sel == 1u && g.v26.chg_in_active == 2u) || (sel == 0u && g.v26.chg_in_active == 1u))
            drawing = (iac > 200) ? 1u : 0u;
        if (sel == 0u && prod_j5_gone_ms && prod_j1_unplug_commit(now_ms - prod_j5_gone_ms) &&
            prod_iac_reset_on_unplug(prod_iac.huntsel, 0u))
            prod_iac_st_init(&prod_iac);
        prod_iac_target_ma = prod_iac_hunt(&prod_iac, sel, prod_ichg.pdo_ma, iac, vin, idle, now_ms, drawing,
                                          chg_ctl.on ? 1u : 0u);
    }
    prod_auto_dpm(sel);
    if (g.v26.chg_mppt_en != prod_mppt_seen) { prod_mppt_seen = g.v26.chg_mppt_en; return; }
    g.v26.chg_mppt_en = 0u;                                             /* v72: hunt only. EN_MPPT 3 min sweep collapses LBP */
    prod_mppt_seen = 0u;
    if (sel == 0u && !chg_src_dead
        && prod_j5_u11_stuck(g.v26.vsol_mv, g.v26.vac_raw * 2)) {   /* v73: 0 A after Stop — kick even if in_active != J5 */
        if (!prod_j5_kick_ms || (int32_t)(now_ms - prod_j5_kick_ms) >= 1500) {
            prod_j5_kick_ms = now_ms ? now_ms : 1u;
            chg_src_stop_charge();
            chg_src_both_low();
            chg_src_dead = 1u;
            chg_src_want = 0u;
            chg_src_t0 = now_ms;
            g.v26.chg_in_active = 3u;
        }
    } else if (!prod_j5_u11_stuck(g.v26.vsol_mv, g.v26.vac_raw * 2))
        prod_j5_kick_ms = 0u;
}
static void prod_auto_ichg(void)
{
    uint32_t ma;
    int32_t vusb_idle;
    if (g.v33.prod_en != 1u) return;
    if (g.v26.chg_ichg_ma != prod_ichg_seen) {                       /* host wrote chg_ichg_ma */
        prod_ichg_seen = g.v26.chg_ichg_ma;
        return;
    }
    if (g.v26.chg_in_active == 2u && g.v26.ch224_pg == 1u && prod_ichg.pdo_ma == 0u && (now_ms - prod_ch224_ms) >= 100u) {
        uint32_t pdo = 0;
        prod_ch224_ms = now_ms;
        if (ch224_rd_pdo_ma(&pdo)) prod_ichg.pdo_ma = pdo;
    }
    vusb_idle = prod_j1_dpm_ok ? prod_j1_idle_mv : g.v26.vusb_mv;
    ma = prod_ichg_auto(&prod_ichg, g.v26.chg_in_sel, g.v26.vusb_mv, vusb_idle, g.v26.ch224_pg, g.bat_mv_n4, now_ms, prod_j1_got);
    g.v26.chg_ichg_ma = ma;
    prod_ichg_seen = ma;
}
static void prod_loop_task(void)
{
    uint32_t p, active;
    int32_t vbus;
    if (g.v33.prod_en != 1u || g.v33.loopback) {
        if (g.v33.loopback) {
            for (p = 0; p < 2u; p++) {
                if (!(g.v33.loopback & (1u << p))) continue;
                /* Port is held off after a loop detect: VBUS/vusb collapse is expected and is not a cable removal.
                 * Clear when the port is no longer requested, or when J1 is gone while this port is still driving. */
                if (!(g.v33.ports_mask & (1u << p)) || !g.v33.sys_on)
                    g.v33.loopback &= ~(1u << p);
                else if ((g.port[p].state == PS_ON || g.port[p].state == PS_PDTRANS) && g.v26.vusb_mv < PROD_IN_PRESENT_MV)
                    g.v33.loopback &= ~(1u << p);
            }
        }
        return;
    }
    if (g.v26.vusb_mv < PROD_IN_PRESENT_MV) { prod_loop_ph = 0; loop_probe_p = 0; return; }
    if (prod_loop_ph == 0u) {
        for (p = 0; p < 2u; p++) {
            active = (g.port[p].state == PS_ON || g.port[p].state == PS_PDTRANS) ? 1u : 0u;
            vbus = g.port[p].vbus_mv;
            if (!prod_loop_suspect(g.v26.vusb_mv, vbus, active)) continue;
            prod_loop_ph = 1u; prod_loop_t0 = now_ms; loop_probe_p = p + 1u;
            prod_loop_v0 = g.v26.vusb_mv;
            prod_loop_ref0 = ts_cur_ref[p];
            prod_loop_dv = -200;
            {
                uint32_t ref = (prod_loop_ref0 >= 20u) ? (prod_loop_ref0 - 20u) : (prod_loop_ref0 + 20u);   /* ~ −200 mV: stays inside the 5 V contract */
                uint8_t d[2];
                if (prod_loop_ref0 < 20u) prod_loop_dv = 200;
                d[0] = (uint8_t)ref; d[1] = (uint8_t)(ref >> 8);
                if (tps_write(p, 0x00, d, 2)) { ts_cur_ref[p] = ref; g.port[p].tps_ref = ref; }
            }
            return;
        }
        return;
    }
    if ((now_ms - prod_loop_t0) < 50u) return;
    p = loop_probe_p - 1u;
    if (prod_loop_match(prod_loop_v0, g.v26.vusb_mv, prod_loop_dv)) {
        g.v33.loopback |= 1u << p;
        g.tc_cmd &= ~(1u << p);
    }
    {
        uint8_t d[2] = { (uint8_t)prod_loop_ref0, (uint8_t)(prod_loop_ref0 >> 8) };
        if (tps_write(p, 0x00, d, 2)) { ts_cur_ref[p] = prod_loop_ref0; g.port[p].tps_ref = prod_loop_ref0; }
    }
    loop_probe_p = 0; prod_loop_ph = 0;
}
static void prod_tmr_task(void)
{
    if (!(g.v26.reg24 & 0x04u)) { prod_tmr_hold = 0; return; }
    if (g.v26.ce_block_mask & ~(CHG_B_R24)) return;
    if (g.min_cell_mv < CHG_CELL_MIN_MV || g.max_cell_mv >= CHG_CELL_MAX_MV) return;
    if (!prod_tmr_hold) {
        chg_ce_set(0);
        chg_ctl_leave(&chg_ctl, &chg_ops, (uint32_t)dsg_wanted, now_ms);
        prod_tmr_hold = now_ms;
        return;
    }
    if ((now_ms - prod_tmr_hold) >= 1000u) prod_tmr_hold = 0;         /* CE path may restart */
}
static void prod_force_off(void)
{
    soc_persist_save(&soc);
    soc_nv_save();
    sys_rails(0);
    g.v33.pwr_state = PROD_ST_STOPPING;
    prod_off_t0 = now_ms;
    prod_stop_dsg = 1u;
}
static uint32_t ota_seen_max_seq(void)
{
    uint32_t att[2], m = 0, s;
    ota_meta_scan(ota_meta_mem(), att, &m);
    if (ota_trl_ok(ota_slot_mem(0), 0)) { s = ota_trl_at(ota_slot_mem(0))->seq; if (s > m) m = s; }
    if (ota_trl_ok(ota_slot_mem(1), 1)) { s = ota_trl_at(ota_slot_mem(1))->seq; if (s > m) m = s; }
    return m;
}
static void ota_err(uint32_t why)
{
    char m[40];
    uint32_t n = 0;
    n = prod_put(m, n, 40, "{\"update\":\"err\",\"why\":");
    n = prod_put_u(m, n, 40, why);
    n = prod_put(m, n, 40, "}\n");
    uart_write(m, n);
}
static int ota_rx_all(uint32_t size)
{
    uint32_t off = 0, idle = 0, first = 1u;
    uint8_t c;
    while (off < size) {
        iwdg_kick();
        if (uart_rx_pop(&c)) { ota_buf[off++] = c; idle = 0; first = 0; continue; }
        idle++;
        if (first && idle > 80000000u) return -1;
        if (!first && idle > 16000000u) return -1;
    }
    return 0;
}
static void ota_pd_pause(void)
{
#ifndef HOST_STM32G0XX_H
    NVIC_DisableIRQ(USB_UCPD1_2_IRQn);
    NVIC_DisableIRQ(TIM7_LPTIM2_IRQn);
#endif
}
static void ota_pd_resume(void)
{
#ifndef HOST_STM32G0XX_H
    NVIC_EnableIRQ(TIM7_LPTIM2_IRQn);
    NVIC_EnableIRQ(USB_UCPD1_2_IRQn);
#endif
}
static void ota_start(uint32_t size, uint32_t crc, uint32_t seq)
{
    uint32_t dest = ota_inactive(OTA_SLOT);
    uint32_t err = ota_accept_req(size, seq, ota_seen_max_seq());
    if (err) { ota_err(err); return; }
    uart_write("{\"update\":\"ready\"}\n", 20);
    soc_cc_off(0u);
    ota_pd_pause();
    if (ota_rx_all(size)) { ota_pd_resume(); ota_err(OTA_ERR_TIMEOUT); return; }
    if (ota_crc32(ota_buf, size) != crc) { ota_pd_resume(); ota_err(OTA_ERR_CRC); return; }
    if (ota_commit_slot(dest, ota_buf, size, crc, g.version, seq)) { ota_pd_resume(); ota_err(OTA_ERR_FLASH); return; }
    ota_pd_resume();
    ota_ok = 1u;
    uart_write("{\"update\":\"ok\"}\n", 17);
    g.v33.uart_rx_n++;
}
static void prod_cmd_line(void)
{
    prod_cmd_t c;
    prod_line[prod_uart_n] = 0;
    prod_parse_cmd(prod_line, &c);
    if (c.kind == PROD_CMD_PING) { uart_write("{\"pong\":1}\n", 11); g.v33.uart_rx_n++; }
    else if (c.kind == PROD_CMD_DUMP) { uart_dump_ram(); g.v33.uart_rx_n++; }
    else if (c.kind == PROD_CMD_POWEROFF) { prod_poff_ms = now_ms + c.arg * 1000u; g.v33.uart_rx_n++; }
    else if (c.kind == PROD_CMD_FAN) {
        uint32_t mode = prod_fan_mode_from_arg(c.arg);
        if (c.arg2 == 0u || c.arg2 == 1u) g.v33.fan_mode = mode;
        if (c.arg2 == 0u || c.arg2 == 2u) fan2_mode = mode;
        g.v33.uart_rx_n++;
    } else if (c.kind == PROD_CMD_M6T) {
        fan_m6_c10 = (int32_t)c.arg;
        fan_m6_ms = now_ms;
        fan_m6_got = 1u;
        g.v33.uart_rx_n++;
    }
    else if (c.kind == PROD_CMD_PORTS) { g.v33.ports_mask = c.arg; g.v33.uart_rx_n++; }
    else if (c.kind == PROD_CMD_UPDATE) { ota_start(c.arg, c.arg2, c.arg3); }
    else if (c.kind == PROD_CMD_ABORT) { ota_ok = 0; g.v33.uart_rx_n++; }
    else if (c.kind == PROD_CMD_REBOOT && ota_ok) {
        chg_ce_set(0);
        if ((g.raw_a[5] & 0x01u) || chg_ctl.requested || chg_ctl.on)
            (void)bq_write(0x05, (dsg_wanted || (g.raw_a[5] & 0x02u)) ? CHG_SC2_DSG : CHG_SC2_OFF);
        { uint32_t t = 200000u; while (t--) { if (USART1->ISR & USART_ISR_TC) break; } }
        NVIC_SystemReset();
    }
    prod_uart_n = 0;
}
static void prod_uart_poll(void)
{
    uint8_t ch;
#ifdef HOST_STM32G0XX_H
    uart_rx_hw();
#endif
    while (uart_rx_pop(&ch)) {
        if (ch == '\r') continue;
        if (ch == '\n') { prod_cmd_line(); continue; }
        if (prod_uart_n + 1u < PROD_CMD_MAX) prod_line[prod_uart_n++] = (char)ch;
        else prod_uart_n = 0;
    }
}
static void prod_json_tick(void)
{
    prod_telem_t t;
    uint32_t n;
    if ((now_ms - prod_json_ms) < 1000u) return;
    prod_json_ms = now_ms;
    t.stage = g.stage; t.sys_on = g.v33.sys_on;
    t.bat_mv = g.bat_mv_n4; t.pack_mv = g.pack_mv;
    t.cells_mv[0] = g.vc_mv[0]; t.cells_mv[1] = g.vc_mv[1]; t.cells_mv[2] = g.vc_mv[2]; t.cells_mv[3] = g.vc_mv[4];
    t.ibat_ma = prod_ibat_disp_ma((int32_t)g.v26.ibat_raw * 2);
    t.iac_ma = prod_iac_disp_ma((int32_t)((g.v26.iac_raw * 8) / 10));
    t.chg_in = g.v26.chg_in_active == 2u ? "j1" : g.v26.chg_in_active == 1u ? "j5" : "none";
    t.chg_stat = g.v26.reg21;
    t.j2_vbus = g.port[0].vbus_mv; t.j2_iout = g.port[0].iout_ma; t.j2_fault = g.port[0].fault ? g.port[0].fault : ((g.v33.vbus_live & 1u) ? F_VBUS_LIVE : 0u);
    t.j3_vbus = g.port[1].vbus_mv; t.j3_iout = g.port[1].iout_ma; t.j3_fault = g.port[1].fault ? g.port[1].fault : ((g.v33.vbus_live & 2u) ? F_VBUS_LIVE : 0u);
    t.t_ntc1 = g.v23.ntc_c10[0]; t.t_ntc2 = g.v23.ntc_c10[1]; t.t_ntc3 = g.v23.ntc_c10[2];
    t.t_stm32 = g.v23.mcu_c10; t.t_bq = g.v23.bq_ts1_c10;
    t.j13_ts_pct = (uint32_t)((g.v26.ts_raw * 100) / 1024);
    t.fan_pwm = g.v33.fan_pwm; t.fan2_pwm = fan2_pwm;
    t.fan1_mode = g.v33.fan_mode; t.fan2_mode = fan2_mode;
    t.m6_c10 = fan_m6_got ? fan_m6_c10 : -32768;
    t.fan_safe = (fan1_trip ? 1u : 0u) | (fan2_trip ? 2u : 0u);
    t.fw = g.version;
    t.btn_event = g.v33.btn_event; t.fault = g.fault; t.reset_reason = g.v33.reset_reason;
    t.sys_ma = g.v33.sys_ma; t.sys_mw = g.v33.sys_mw;
    {
        int32_t chg_d = (g.v26.chg_state & CHG_S_ON) ? t.ibat_ma : 0;
        t.pack_ma = prod_pack_ma(chg_d, t.sys_ma);
        t.pack_mw = prod_mw(t.bat_mv ? t.bat_mv : t.pack_mv, t.pack_ma);
    }
    t.ota_slot = OTA_SLOT; t.ota_seq = ota_our_seq;
    t.soc_pct = g.v43.soc_pct; t.capacity_mah = g.v43.capacity_mah; t.full_mah = g.v43.full_mah;
    t.cc_en = g.v43.cc_en; t.soc_src = g.v43.soc_src; t.tte_min = g.v43.tte_min; t.ttf_min = g.v43.ttf_min;
    t.cc_raw = g.v43.cc_raw; t.cc_fault = g.v43.cc_fault;
    t.sys_stat = g.raw_a[0]; t.sc2 = g.raw_a[5];
    t.chg_reason = g.v26.chg_reason; t.ce_block = g.v26.ce_block_mask;
    t.gpio_in = g.gpio_in; t.gpio_out = g.gpio_out;
    t.last_fault = blog_have ? blog_last_r.fault : 0u;
    t.last_sys_stat = blog_have ? blog_last_r.sys_stat : 0u;
    t.last_t_s = blog_have ? blog_last_r.t_s : 0u;
    t.bal_mask = g.v43.bal_mask; t.bal_cell = g.v43.bal_cell; t.bal_dv_mv = g.v43.bal_dv_mv;
    t.wake_src = g.v43.wake_src; t.wake_n = g.v43.wake_n;
    t.vusb_mv = g.v26.vusb_mv; t.vac_mv = g.v26.vac_raw * 2;
    t.ichg_ma = g.v26.chg_ichg_ma; t.pdo_ma = prod_ichg.pdo_ma;
    t.iac_dpm_ma = (uint32_t)prod_iac_disp_ma((int32_t)prod_iac_target_ma); t.dpm_mv = g.v26.chg_vac_dpm_mv;
    t.reg22 = g.v26.reg22; t.reg24 = g.v26.reg24;
    n = prod_json(prod_json_buf, PROD_JSON_MAX, &t);
    uart_write(prod_json_buf, n);
    g.v33.uart_tx_n++;
    g.v33.btn_event = 0;
}
static void prod_vbus_live_idle(void)
{
    for (uint32_t p = 0; p < 2u; p++) {
        if (g.port[p].vbus_mv > VBUS_LIVE_MV && g.port[p].state == PS_OFF) {
            g.port[p].fault = F_VBUS_LIVE;
            g.v33.vbus_live |= 1u << p;
        } else if (g.port[p].vbus_mv < VBUS_LIVE_MV && (g.v33.vbus_live & (1u << p)) && g.port[p].state == PS_OFF) {
            g.v33.vbus_live &= ~(1u << p);
            if (g.port[p].fault == F_VBUS_LIVE) g.port[p].fault = 0;
        }
    }
}
/* v54: everyday Power Off → Stop 1. AFE stays NORMAL (OCD/SCD/OV/UV). Not SHIP, not Standby (GPIO Hi-Z → fans 100 %).
 * Live FLASH_OPTR IWDG_STOP=1 so IWDG does not bite during WFI. Button PB5, J1 PG PB3, ALERT PD9, RTC WUT ~16 ms poll + ~2 s for J5. */
static int prod_idle_ready(void)
{
    if (g.v33.prod_en != 1u) return 0;
    if ((int32_t)(now_ms - stop_holdoff_ms) < 0) return 0;
    if (g.v33.sys_on || prod_sys_want || prod_poff_ms || prod_stop_dsg) return 0;
    if (g.v33.pwr_state != PROD_ST_OFF) return 0;
    if (g.cmd || g.stage != STG_OFF || dsg_wanted) return 0;
    if (prod_fault_blocks_start(g.fault) || g.v33.uv_hold || chg_ctl.on || chg_ctl.requested || pchg_on) return 0;
    if (chg_input_present()) return 0;
    if (!((GPIOB->IDR >> 3) & 1u)) return 0;                            /* CH224_PG asserted (active low) */
    if (!((GPIOB->IDR >> 5) & 1u)) return 0;                            /* PWR_BTN held: keep clocks for debounce */
    if (g.port[0].state != PS_OFF || g.port[1].state != PS_OFF) return 0;
    return 1;
}
#ifndef HOST_STM32G0XX_H
static void rtc_wut_arm(uint32_t wutr)
{
    uint32_t t;
    RCC->APBENR1 |= RCC_APBENR1_PWREN | RCC_APBENR1_RTCAPBEN;
    PWR->CR1 |= PWR_CR1_DBP;
    RCC->CSR |= RCC_CSR_LSION;
    t = 200000u;
    while (!(RCC->CSR & RCC_CSR_LSIRDY) && --t) {}
    if ((RCC->BDCR & RCC_BDCR_RTCSEL) == 0u)
        RCC->BDCR |= RCC_BDCR_RTCSEL_1;                                /* LSI, write-once; never BDRST (TAMP SOC) */
    RCC->BDCR |= RCC_BDCR_RTCEN;
    RTC->WPR = 0xCAu;
    RTC->WPR = 0x53u;
    RTC->CR &= ~(RTC_CR_WUTE | RTC_CR_WUTIE);
    t = 200000u;
    while (!(RTC->ICSR & RTC_ICSR_WUTWF) && --t) {}
    RTC->WUTR = wutr;
    RTC->CR = (RTC->CR & ~RTC_CR_WUCKSEL);                             /* 000 = RTCCLK/16 */
    RTC->SCR = RTC_SCR_CWUTF;
    RTC->CR |= RTC_CR_WUTE | RTC_CR_WUTIE;
    RTC->WPR = 0xFFu;
}
static void rtc_wut_disarm(void)
{
    RTC->WPR = 0xCAu;
    RTC->WPR = 0x53u;
    RTC->CR &= ~(RTC_CR_WUTE | RTC_CR_WUTIE);
    RTC->SCR = RTC_SCR_CWUTF;
    RTC->WPR = 0xFFu;
}
static void prod_exti_arm(void)
{
    RCC->IOPENR |= RCC_IOPENR_GPIOAEN | RCC_IOPENR_GPIOBEN | RCC_IOPENR_GPIOCEN | RCC_IOPENR_GPIODEN;
    RCC->IOPSMENR |= RCC_IOPSMENR_GPIOASMEN | RCC_IOPSMENR_GPIOBSMEN | RCC_IOPSMENR_GPIOCSMEN | RCC_IOPSMENR_GPIODSMEN;
    gpio_mode(GPIOB, 5, 0u);
    GPIOB->PUPDR = (GPIOB->PUPDR & ~(3u << (5u * 2u))) | (1u << (5u * 2u));
    gpio_mode(GPIOB, 3, 0u);
    gpio_mode(GPIOD, 9, 0u);
    EXTI->EXTICR[0] = (EXTI->EXTICR[0] & ~(0xFFu << 24)) | (1u << 24); /* EXTI3 = PB */
    EXTI->EXTICR[1] = (EXTI->EXTICR[1] & ~(0xFFu << 8)) | (1u << 8);   /* EXTI5 = PB */
    EXTI->EXTICR[2] = (EXTI->EXTICR[2] & ~(0xFFu << 8)) | (3u << 8);   /* EXTI9 = PD */
    EXTI->RTSR1 &= ~((1u << 3) | (1u << 5) | (1u << 9));
    EXTI->FTSR1 |= (1u << 3) | (1u << 5) | (1u << 9);
    EXTI->RTSR1 |= (1u << 19);                                         /* RTC WUT */
    EXTI->IMR1 |= (1u << 3) | (1u << 5) | (1u << 9) | EXTI_IMR1_IM19;
    EXTI->EMR1 |= (1u << 3) | (1u << 5) | (1u << 9) | (1u << 19);
    EXTI->RPR1 = 0x001FFFFFu;
    EXTI->FPR1 = 0x001FFFFFu;
    RCC->APBENR1 |= RCC_APBENR1_PWREN;
    PWR->CR4 |= PWR_CR4_WP6;                                           /* v74: WKUP6 PB5 active-low */
    PWR->SCR = PWR_SCR_CWUF6;
    PWR->CR3 |= PWR_CR3_EWUP6;
    NVIC_SetPriority(EXTI2_3_IRQn, 2u);
    NVIC_SetPriority(EXTI4_15_IRQn, 2u);
    NVIC_SetPriority(RTC_TAMP_IRQn, 2u);
    NVIC_ClearPendingIRQ(EXTI2_3_IRQn);
    NVIC_ClearPendingIRQ(EXTI4_15_IRQn);
    NVIC_ClearPendingIRQ(RTC_TAMP_IRQn);
    NVIC_EnableIRQ(EXTI2_3_IRQn);
    NVIC_EnableIRQ(EXTI4_15_IRQn);
    NVIC_EnableIRQ(RTC_TAMP_IRQn);
}
static uint32_t prod_wake_collect(void)
{
    uint32_t w = wake_pending;
    wake_pending = 0u;
    if ((EXTI->FPR1 | EXTI->RPR1) & (1u << 5)) w |= PROD_WAKE_PB5;
    if ((EXTI->FPR1 | EXTI->RPR1) & (1u << 3)) w |= PROD_WAKE_PB3;
    if ((EXTI->FPR1 | EXTI->RPR1) & (1u << 9)) w |= PROD_WAKE_PD9;
    if ((EXTI->RPR1 & (1u << 19)) || (RTC->SR & RTC_SR_WUTF)) w |= PROD_WAKE_WUT;
    if (PWR->SR1 & PWR_SR1_WUF6) w |= PROD_WAKE_PB5;                   /* v74: WKUP6 async */
    if (!((GPIOB->IDR >> 5) & 1u)) w |= PROD_WAKE_PB5;                 /* poll: click in progress */
    if (!((GPIOB->IDR >> 3) & 1u)) w |= PROD_WAKE_PB3;
    PWR->SCR = PWR_SCR_CWUF6;
    EXTI->RPR1 = 0x001FFFFFu;
    EXTI->FPR1 = 0x001FFFFFu;
    RTC->WPR = 0xCAu;
    RTC->WPR = 0x53u;
    RTC->SCR = RTC_SCR_CWUTF;
    RTC->WPR = 0xFFu;
    return w;
}
#endif
static void prod_idle_stop(void)
{
    if (!prod_idle_ready()) return;
    if ((GPIOD->ODR >> 8) & 1u) {
        (void)tcpp_write(0, TC_HIB);
        (void)tcpp_write(1, TC_HIB);
    }
    GPIOD->BSRR = 1u << (8u + 16u);                                    /* I2C1_PU off */
#ifdef HOST_STM32G0XX_H
    (void)wake_pending;
#endif
#ifndef HOST_STM32G0XX_H
    GPIOD->BSRR = 1u << (5u + 16u);                                    /* NTC_BIAS off */
    ntc_ph = 0;
    (void)ina_wr16(0x00u, 0x4120u);                                    /* INA226 MODE=000 power-down */
    gpio_mode(GPIOA, 9, 3u);                                           /* HOST_TX analog: R430 must not backfeed M6 */
    prod_exti_arm();
    NVIC_DisableIRQ(TIM7_LPTIM2_IRQn);
    NVIC_DisableIRQ(USB_UCPD1_2_IRQn);
    NVIC_DisableIRQ(USART1_IRQn);
    {
        uint32_t tim7cr1 = TIM7->CR1, usart_cr1 = USART1->CR1, w = 0u, poll = 0u;
        TIM7->CR1 = 0u;
        TIM7->SR = 0u;
        USART1->CR1 = 0u;
        NVIC_ClearPendingIRQ(TIM7_LPTIM2_IRQn);
        NVIC_ClearPendingIRQ(USB_UCPD1_2_IRQn);
        NVIC_ClearPendingIRQ(USART1_IRQn);
        g.v43.stop_n++;
        PWR->CR1 = (PWR->CR1 & ~PWR_CR1_LPMS) | PWR_CR1_LPMS_0;        /* Stop 1 */
        prod_exti_arm();                                               /* v73: once; re-clearing FPR every 16 ms drops a tap */
        for (;;) {
            if (!((GPIOB->IDR >> 5) & 1u) || (PWR->SR1 & PWR_SR1_WUF6)) {
                w = PROD_WAKE_PB5;
                PWR->SCR = PWR_SCR_CWUF6;
                break;
            }
            wake_pending = 0u;
            rtc_wut_arm(PROD_STOP_WUT_FAST);
            SCB->SCR |= SCB_SCR_SLEEPDEEP_Msk;
            __DSB();
            __ISB();
            __WFI();
            SCB->SCR &= ~SCB_SCR_SLEEPDEEP_Msk;
            rtc_wut_disarm();
            w = prod_wake_collect();
            iwdg_feed();
            if (w & (PROD_WAKE_PB5 | PROD_WAKE_PB3 | PROD_WAKE_PD9)) break;
            if (++poll >= PROD_STOP_POLL_N) { w |= PROD_WAKE_WUT; break; } /* ~2 s: ADC / J5 */
        }
        GPIOD->BSRR = 1u << 8;                                         /* I2C1_PU before INA / TPS */
        gpio_mode(GPIOD, 8, 1u);
        uart_pins();
        USART1->CR1 = usart_cr1;
        (void)ina_wr16(0x00u, 0x4127u);                                /* INA226 default continuous */
        TIM7->CR1 = tim7cr1;
        NVIC_EnableIRQ(USART1_IRQn);
        NVIC_EnableIRQ(TIM7_LPTIM2_IRQn);
        NVIC_EnableIRQ(USB_UCPD1_2_IRQn);
        iwdg_feed();
        time_update();
        stop_holdoff_ms = now_ms + PROD_STOP_HOLDOFF_MS;               /* v73: WUT too — telem 100 ms, button, U11 */
        chg_src_telem_t0 = now_ms - CHG_SRC_TELEM_MS;                   /* next telem() samples immediately */
        chg_src_applied = 0xFFu;                                       /* re-drive PC2 even if sel still J5 */
        g.v26.vusb_mv = chg_src_mv(17u);
        g.v26.vsol_mv = chg_src_mv(18u);
        g.v43.wake_src |= w;
        g.v43.wake_n++;
        g.v43.wake_ms = now_ms;
        if (w & PROD_WAKE_PB5) wake_short_latched = 1u;                 /* click: start this cycle, even if already released */
    }
#endif
}
static void prod_task(void)
{
    uint32_t ev, pin;
    int32_t tmax;
    time_update();
    prod_uart_poll();
    prod_json_tick();
    if (!ota_confirmed && ota_our_seq && (now_ms - ota_t0) >= OTA_CONFIRM_MS) {
        if (ota_meta_append(OTA_SLOT, 0u, ota_our_seq) == 0) ota_confirmed = 1u;
    }
    prod_vbus_live_idle();
    prod_auto_input();
    prod_auto_ichg();
    prod_loop_task();
    prod_tmr_task();
    pin = (GPIOB->IDR >> 5) & 1u;
    g.v33.btn_raw = pin;
    ev = prod_btn_step(&prod_btn, pin, now_ms, g.v33.sys_on);
    if (wake_short_latched) {
        wake_short_latched = 0u;
        if (ev == PROD_BTN_NONE) ev = PROD_BTN_SHORT;
    }
    if (g.v33.prod_en != 1u) {
        if (g.v33.sys_on) {
            tmax = prod_tmax4(g.v23.ntc_c10[0], g.v23.ntc_c10[1], g.v23.ntc_c10[2], g.v23.mcu_c10);
            fans_apply(tmax);
        }
        return;
    }
    if (prod_poff_ms && (int32_t)(now_ms - prod_poff_ms) >= 0) { prod_poff_ms = 0; prod_force_off(); }
    if (ev == PROD_BTN_SHORT && !g.v33.sys_on && !g.v33.uv_hold && !prod_fault_blocks_start(g.fault)) {
        if (g.fault) {
            g.fault = 0; g.fault_port = 0;
            g.port[0].fault = 0; g.port[1].fault = 0;
            if (g.stage == STG_FAULT) g.stage = STG_OFF;
        }
        if (prod_start_from_dsg(g.stage, dsg_wanted ? 1u : 0u, g.pack_mv, PACK_LOW_MV)) {
            sys_rails(1);                                              /* v74: already charging — do not all_off */
            prod_sys_want = 0u;
            g.v33.pwr_state = PROD_ST_ON;
        } else {
            sys_rails(0);
            prod_sys_want = 1u;
            g.v33.pwr_state = PROD_ST_STARTING;
            g.cmd = 3u;
            if (applied_cmd == 3u) applied_cmd = 0xFFFFFFFFu;
        }
    } else if (ev == PROD_BTN_SHORT && g.v33.sys_on) {
        if (prod_linux_dead(g.v33.sys_ma)) {
            sys_rails(0);
            prod_sys_want = 1u;
            g.v33.pwr_state = PROD_ST_STARTING;
        } else {
            g.v33.btn_event = PROD_BTN_SHORT;
        }
    } else if (ev == PROD_BTN_LONG && g.v33.sys_on) {
        g.v33.btn_event = PROD_BTN_LONG;
        prod_force_off();
    }
    if (g.v33.uv_hold) {
        if (g.v33.sys_on) sys_rails(0);
        prod_sys_want = 0u;
    }
    if (!g.v33.sys_on && !prod_sys_want && chg_input_present() && !prod_fault_blocks_start(g.fault) && !g.v33.loopback) {
        if (g.cmd == 0u) g.cmd = 3u;                                 /* charge with laptop OFF: DSG without SYS_EN */
    }
    if (prod_sys_want && g.stage == STG_DSG && dsg_wanted && g.pack_mv >= PACK_LOW_MV && !prod_fault_blocks_start(g.fault)) {
        sys_rails(1);
        prod_sys_want = 0u;
    }
    if (g.v33.sys_on) {
        if (!(GPIOD->ODR & (1u << 3))) GPIOD->BSRR = 1u << 3;         /* AUD_EN stays on while SYS_EN */
        if (!(GPIOC->ODR & (1u << 7))) GPIOC->BSRR = 1u << 7;
        g.tc_cmd = (g.v33.ports_mask & 3u) & ~(g.v33.loopback | g.v33.vbus_live);
        tmax = prod_tmax4(g.v23.ntc_c10[0], g.v23.ntc_c10[1], g.v23.ntc_c10[2], g.v23.mcu_c10);
        fans_apply(tmax);
    } else if (prod_stop_dsg && (now_ms - prod_off_t0) >= 50u) {
        prod_stop_dsg = 0u;
        g.v33.pwr_state = PROD_ST_OFF;
        if (!chg_input_present() && !chg_ctl.on) g.cmd = 0u;
    } else if (!g.v33.sys_on && !chg_input_present() && !prod_sys_want && g.cmd == 3u && applied_cmd == 3u && g.stage == STG_DSG) {
        /* laptop off and charger unplugged: drop DSG */
        if (!prod_stop_dsg) g.cmd = 0u;
    }
    prod_idle_stop();
}

int main(void)
{
    volatile uint8_t *pp = (volatile uint8_t *)&g;
    for (uint32_t i = 0; i < sizeof(g); i++) pp[i] = 0;
    g.version = 74;
    soc.full_mah = SOC_FULL_MAH;
    if (!soc_persist_load(&soc)) {
        if (!soc_nv_load(&soc)) soc.src = SOC_SRC_NONE;
        else soc_persist_save(&soc);
    } else {
        soc_nv_rec_t prev;
        if (soc_nv_pick(soc_nv_page(0u), soc_nv_page(1u), &prev)) soc_nv_seq = prev.seq;
    }
    g.v43.full_mah = soc.full_mah;
    g.v43.capacity_mah = soc_capacity_mah(&soc);
    g.v43.soc_pct = soc_pct_of(&soc);
    soc_shown = g.v43.soc_pct;
    soc_shown_ok = 1u;
    g.v43.soc_src = soc.src;
    g.v26.chg_ichg_ma = 14000u;  /* v65: board 14 A / 200 W, REG0x02/03 = 0x0460 */
    g.v26.chg_vac_dpm_mv = 4200u; /* v32: boot VAC_DPM stays the chip POR 4200 mV, REG0x08/09 = 0x0348 */
    prod_dpm_seen = 4200u;
    prod_ichg_seen = 14000u;
    prod_ichg_st_init(&prod_ichg);
    g.v24.ot_en = 1u; g.v24.ot_debounce_n = 5u; g.v24.ot_sensor_mode = 1u;
    g.v24.ot_derate_dc = 1100; g.v24.ot_derate_clr_dc = 1050; g.v24.ot_port_cut_dc = 1200; g.v24.ot_port_clr_dc = 1050;
    g.v24.ot_board_cut_dc = 1200; g.v24.ot_board_clr_dc = 1050; g.v24.ot_bq_cut_dc = 850; g.v24.ot_bq_clr_dc = 700; g.v24.ot_mcu_cut_dc = 900; g.v24.ot_mcu_clr_dc = 750;
    for (uint32_t i = 0; i < 3u; i++) g.v24.ot_max_ntc_dc[i] = TEMP_INVALID;
    g.v24.ot_max_mcu_dc = TEMP_INVALID; g.v24.ot_max_bq_dc = TEMP_INVALID;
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
    g.timeout_s = 0;                 /* v33: no bench auto-off */
    g.v33.prod_en = 1u;
    g.v33.ports_mask = 3u;
    g.v33.chg_in_auto = 1u;
    g.v33.reset_reason = RCC->CSR;
    g.pack_adc_raw = -1;

    clock_init();
    time_init();
    {
        uint32_t warm = sys_en_sample_hold();                        /* v42: PD1 as input sees C159; analog IDR is always 0 */
        outputs_init(warm);
        if (warm) { g.v33.sys_on = 1u; g.v33.pwr_state = PROD_ST_ON; prod_warm = 1u; chg_warm_sc2 = 1u; }
    }
    uart_init();
    fan_pwm_init();
    iwdg_init();
    ota_t0 = now_ms;
    if (ota_trl_ok(ota_slot_mem(OTA_SLOT), OTA_SLOT)) ota_our_seq = ota_trl_at(ota_slot_mem(OTA_SLOT))->seq;
    blog_load();
    prod_btn_init(&prod_btn);
    RCC->CSR |= RCC_CSR_RMVF;
    g.v26.chg_in_active = 1u;   /* v30: boot pins are J5 (PC2 HIGH, PC1 LOW); chg_in_sel stays 0 */
    delay_ms(1);

    /* I2C1 first: the TCPP02 keeps its state across an MCU reset (it is powered from V3V3), so force Hibernate (gate driver OFF, CC switches OFF = its
       power-on value, DS Table 10/11) before anything else. A failure is only logged (tc_i2c_err); arming a port repeats the write and refuses on error. */
    gpio_mode(GPIOB, 8, 0u); gpio_mode(GPIOB, 9, 0u);
    delay_ms(2);
    if (!((GPIOB->IDR >> 9) & 1u)) i2c_bus_clear(I2C1, GPIOB, 8u, 9u);
    else { gpio_af6_od(GPIOB, 8); gpio_af6_od(GPIOB, 9); }
    cur = I2C1; i2c_enable();
    for (uint32_t p = 0; p < 2u; p++) {
        (void)tcpp_set_boot(p, TC_HIB);
        uint8_t r2 = 0;
        if (tcpp_read(p, 2, &r2)) g.port[p].tc_r2 = r2;
    }

    /* AFE_BOOT pulse (PC11), as in bq-cells. Warm start keeps the AFE and DSG as they are. */
    if (!prod_warm) {
        GPIOC->BSRR = 1u << 11;
        gpio_mode(GPIOC, 11, 1u);
        delay_ms(30);
        gpio_mode(GPIOC, 11, 0u);
        delay_ms(300);
    }

    gpio_mode(GPIOB, 10, 0u); gpio_mode(GPIOB, 11, 0u);
    delay_ms(2);
    if (!((GPIOB->IDR >> 11) & 1u)) i2c_bus_clear(I2C2, GPIOB, 10u, 11u);
    else { gpio_af6_od(GPIOB, 10); gpio_af6_od(GPIOB, 11); }
    cur = I2C2; i2c_enable();
    adc_init();

    /* the AFE keeps DSG_ON across an MCU reset: force it off first thing */
    {
        int boot_ok = 0;
        for (int i = 0; i < 5; i++) {
            if (do_pass()) { boot_ok = 1; if (!prod_warm) sc2_force_off(); else chg_drop_warm_leftover(); break; }
            if (!prod_warm && i < 4) bq_afe_boot_pulse();   /* v37: BQ silent: 50 ms PC11 wake, then the next do_pass() */
            else delay_ms(50);
        }
        /* v38: cold boot after J4 insert. Clear power-on DEVICE_XREADY, then recover a transient OVRD_ALERT / stuck PD9.
         * Mailbox prod_en = 0 keeps the v32 path. Hard bits, cold and the cell window still refuse. Outputs stay off. */
        if (!prod_warm && boot_ok && g.v33.prod_en == 1u) {
            (void)bq_clear_xready();
            if (do_pass()) sc2_force_off();
            for (int n = 0; n < 2; n++) {
                uint32_t dirty = ((g.raw_a[0] & 0x3Fu) != 0u) || (((GPIOD->IDR >> 9) & 1u) == 0u);
                if (!dirty) break;
                iwdg_kick();
                if (!bq_recover_transient()) break;
                iwdg_kick();
            }
            if (do_pass()) sc2_force_off();
        }
    }
    if (prod_warm) g.cmd = 3u;
    g.off_reason = OFF_BOOT;
    g.magic = MAGIC;
    last_refresh = g.refresh;

    uint32_t last_pass = now_ms;
    for (;;) {
        time_update();
        soc_cc_poll_pd9();
        pchg_task();                                                    /* v28: hard PCHG limit (1000 ms), also while a pass or a port job is slow */
        uint32_t cmd = g.cmd;
        if (cmd != applied_cmd) apply_cmd_change(cmd);
        if (g.refresh != last_refresh) { last_refresh = g.refresh; cmd_start_ms = now_ms; }

        if (g.tc_applied) read_pack();                                  /* fresh VBUS / IANA / PACK_P every ms while a port is armed */
        ntc_task();                                                     /* v23: NTC / die temperature, two short steps 10 ms apart */
        chg_src_task();                                                 /* v30: J1 / J5 select, break-before-make, before CE gating */
        chg_src_telem();
        tc_poll();
        u1_task();                                                      /* v26: BQ25756 U1 configuration / status / CE gating */
        for (uint32_t p = 0; p < 2u; p++) { port_task(p); xf_sample(p); flg_fast(p); }
        if (pd_ever) for (uint32_t p = 0; p < 2u; p++) sw_ocp_task(p);   /* v16: after the port tasks, on the IANA sample read this pass */

        if ((now_ms - last_pass) >= 100u) {
            last_pass = now_ms;
            diag_update();
            int ok = do_pass();
            bms_pass_ok = (uint8_t)ok; time_update(); bms_pass_ms = now_ms;
            if (!ok) g.fail_passes++;
            meter_task(ok);
            read_pack();
            gpio_status();
            bms_fresh = (uint8_t)ok;
            /* v38: while the board is still OFF, clear a late OVRD_ALERT / stuck PD9 so a button start is not blocked after J4 insert. */
            if (ok && g.v33.prod_en == 1u && !g.fault && applied_cmd == 0u && !g.v33.sys_on && prod_outputs_idle() &&
                prod_afe_recover_n < 3u && (now_ms - prod_afe_recover_ms) >= 200u &&
                (((g.raw_a[0] & 0x37u) != 0u) || ((g.gpio_in & 0x2u) == 0u))) {
                prod_afe_recover_ms = now_ms;
                prod_afe_recover_n++;
                iwdg_kick();
                (void)bq_recover_transient();
                iwdg_kick();
                ok = do_pass();
                bms_pass_ok = (uint8_t)ok;
                gpio_status();
            }
            if (ok) { chg_drop_warm_leftover(); u1_ce(); }               /* v27: AFE-cleared CHG_ON / SYS_STAT fault while charging: PC0 LOW (charging disabled) and CHG_ON off BEFORE run_stage() judges SYS_CTRL2 */
            run_stage(ok);
            bal_task(ok && !g.fault);
            if (ok) { soc_cc_task(); soc_publish(); }
            if (g.tc_applied && !g.fault) {
                /* PACK_P rule: 10.5 V, two consecutive 100 ms reads (ADC reference assumed 3316 mV); ADC failure = fault */
                if (g.pack_adc_raw < 0) enter_fault(F_ADC);
                else {
                    if (g.pack_mv < g.pack_min_mv) g.pack_min_mv = g.pack_mv;
                    if ((uint32_t)g.pack_mv > g.v22.pack_max_mv) g.v22.pack_max_mv = (uint32_t)g.pack_mv;
                    if (g.pack_mv < PACK_LOW_MV) {
                        if ((cc_want || cc_alert_hold) && (now_ms - dsg_set_ms) < 500u) g.pack_low_run = 0u;
                        else if (++g.pack_low_run >= 2u) enter_fault(F_TC_PACK_SAG);
                    }
                    else g.pack_low_run = 0;
                }
                /* the port that is not on must not see a foreign voltage either */
                for (uint32_t p = 0; p < 2u; p++) {
                    uint32_t s = g.port[p].state;
                    if (g.port[p].vbus_mv > VBUS_LIVE_MV && (s == PS_OFF || s == PS_OFFING)) {
                        g.port[p].fault = F_VBUS_LIVE;
                        g.v33.vbus_live |= 1u << p;
                    } else if (g.port[p].vbus_mv < VBUS_LIVE_MV && (g.v33.vbus_live & (1u << p)) && s == PS_OFF) {
                        g.v33.vbus_live &= ~(1u << p);
                        if (g.port[p].fault == F_VBUS_LIVE) g.port[p].fault = 0;
                    }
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
        prod_task();
        iwdg_feed();
        delay_ms(1);
    }
}

/* v12: HardFault, NMI and every interrupt that is not used (startup.S Default_Handler branches here): both TPS55289 EN low
 * (PC3 TPS1_EN, PC6 TPS2_EN; TPS: EN low = converter off, registers reset), counter in RAM, then stop. v11 only looped. */
void HardFault_Handler(void)
{
    GPIOC->BSRR = (1u << (3u + 16u)) | (1u << (6u + 16u)) | (1u << (9u + 16u)) | (1u << 16) | (1u << (7u + 16u));   /* TPS, PCHG, CE, FAN5V_EN */
    GPIOD->BSRR = (1u << (1u + 16u)) | (1u << (3u + 16u));   /* v33: SYS_EN and AUD_EN off */
    cc_want = 0u;
    if (chg_ctl.requested || (g.raw_a[5] & 1u)) (void)bq_write(0x05, dsg_wanted ? CHG_SC2_DSG : CHG_SC2_OFF);   /* v27: after charging is disabled (PC0 LOW), bounded best effort: CHG_ON off, DSG exactly as it was */
    g.pd.hfault++;
#ifdef HOST_STM32G0XX_H
    for (;;) {}
#else
    *(volatile uint32_t *)0xE000ED0Cu = 0x05FA0004u;          /* NVIC_SystemReset */
    for (;;) {}
#endif
}
