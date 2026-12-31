#!/usr/bin/env python3
"""Decode the typec5v v12..v45 RAM struct (v45 CELLBAL at 0x904, same 2336 bytes; v44 DUMP over J16; v43: 2336 bytes, SOC / coulomb at 0x8E0; v42: 2272 bytes, PD1 sampled as input so C159 is visible after reset; v41: same 2272 bytes, warm SYS_EN hold + OTA RX without PD IRQs; v40: same 2272 bytes, USART1 RX IRQ + ring; v39: same 2272 bytes, USART1 OTA A/B slots; v38: same 2272 bytes, autonomous J4 insert recovery of transient OVRD_ALERT; v37: same 2272 bytes, BQ76920 SHIP wake with a 50 ms PC11 pulse; v36: same 2272 bytes, cold-boot BQ76920 recovery and FAULT power-state reset; v35: same 2272 bytes, J1 ICHG from CH224Q PDO or non-PD soft start; v34: 2272 bytes = 568 words, INA226 system current and pack_ma = chg_ibat - sys_ma at 0x8D0; v33: 2272 bytes = 568 words, autonomous fields appended at 0x890; v32: 2192 bytes = 548 words, VAC_DPM fields appended at 0x888; v31: 2184 bytes = 546 words, MPPT / ICHG fields appended at 0x878; v30: 2168 bytes = 542 words, charge-input fields appended at 0x864; v28: 2148 bytes = 537 words, pchg_total_ms appended at 0x860; v27: 2144 bytes = 536 words, v26 block at 0x800 grown to 0x60 bytes: CHG_ON charge-path fields at 0x840; v26: 2112 bytes = 528 words, v26 block at 0x800 (BQ25756 U1 charger); v24: 2048 bytes = 512 words, v24 block at 0x760; v23: 1888 bytes = 472 words, v23 block at 0x700; v22: 1792 bytes = 448 words, v22 block at 0x6E0; v21: 1760 bytes = 440 words, v21 block at 0x510; v12..v15: 1216 bytes = 304 words; v16..v19: 1280 bytes = 320 words, v16 block at 0x4C0; v20: 1296 bytes = 324 words, v20 block at 0x500) at 0x20000000; v14..v18: same layout, PDOs up to 20 V.
  python3 decode_typec12.py ram.bin | openocd.txt      (openocd output of:  mdw 0x20000000 584   (v43: 584, v33..v42: 568, v32: 548, v31: 546, v30: 542, v28: 537, v27: 536, v26: 528, v24: 512, v23: 472, v22: 448, v21: 440, v20: 324, v16..v19: 320, v12..v15: 304))
Bytes 0x000..0x37F have the v11 layout and are decoded by decode_typec9.py; this script adds the v12 PD section (0x380..0x4BF).
A 896-byte (v9..v11) dump is passed to decode_typec9.py unchanged."""
import os, re, struct, subprocess, sys, tempfile

MAGIC = 0x12C5CA16
SIZE = 2336
SIZE33 = 2272
SIZE32 = 2192
SIZE31 = 2184
SIZE30 = 2168
SIZE28 = 2148
SIZE27 = 2144
SIZE26 = 2112
SIZE24 = 2048
SIZE23 = 1888
SIZE22 = 1792
SIZE21 = 1760
SIZE20 = 1296
SIZE16 = 1280
SIZE15 = 1216
WORDS = SIZE // 4
PE = ["OFF", "SEND_CAPS", "DISCOVERY", "WAIT_REQUEST", "TX_ACCEPT", "TRANS_WAIT (tSrcTransition)", "TRANS_PWR (REF ramp)", "TX_PS_RDY", "READY",
      "TX_REJECT", "WAIT_NEW_CAPS", "SEND_SOFT_RESET", "SR_WAIT_ACCEPT", "SOFT_RESET_RX", "HARD_RESET_TX", "HARD_RESET_WAIT", "TRANSITION_TO_DEFAULT",
      "DISABLED (5 V Type-C only)", "TX_NOT_SUPPORTED", "ERROR_RECOVERY requested", "NOT_SUPPORTED_WAIT (tChunkingNotSupported)"]
ERR = [(0x1, "DataRole=DFP from sink -> ErrorRecovery"), (0x2, "no Request in tSenderResponse -> HR"), (0x4, "power stage timeout -> HR"),
       (0x8, "PS_RDY not GoodCRC'd -> HR"), (0x10, "message during transition -> HR"), (0x20, "soft reset failed -> HR"),
       (0x40, "hr_max reached -> DISABLED"), (0x80, "nCapsCount exhausted -> DISABLED"), (0x100, "NoResponse"), (0x200, "protocol error -> Soft_Reset"),
       (0x400, "PHY TX guard 5 ms"), (0x800, "Hard Reset discarded by UCPD")]
ST = ["rx", "rx_bad", "dup", "tx", "tx_ok", "tx_fail", "retry", "tx_disc", "gcrc_stray", "caps", "req", "accept", "reject",
      "psrdy", "notsup", "sr_tx", "sr_rx", "hr_tx", "hr_rx", "erecov", "ignored", "err"]
V16_FAULT = {39: "SW_OCP (v16: TCPP02 IANA current above the software OCP threshold for sw_ocp_ms in PS_ON)"}
V12_FAULT = {37: "PD_VBUS (VBUS not in the window 120 ms after the REF reached the PD target, or transition > 400 ms)",
             38: "PD_ERECOV (PE asked for ErrorRecovery: NoResponse after hard resets / DataRole error)"}
PDOS = {5000: "5 V", 9000: "5 / 9 V", 15000: "5 / 9 / 15 V", 20000: "5 / 9 / 15 / 20 V"}
V12_PS = {10: "PDTRANS (REF ramp to the accepted voltage)", 11: "HRESET (PD Hard Reset: VBUS off, tSrcRecover)",
          12: "OFFING (v23: non-blocking shutdown job: gate off + discharge, TPS MODE 0x30, EN low, waiting VBUS < 0.8 V)", 13: "ARM (v23: non-blocking arm job: TCPP02 hibernate -> Rp)"}

def load(path):
    raw = open(path, "rb").read()
    if len(raw) >= 896 and struct.unpack_from("<I", raw, 0)[0] == MAGIC:
        return raw[:SIZE]
    words = []
    for line in raw.decode("ascii", "ignore").splitlines():
        m = re.match(r"\s*0x[0-9a-fA-F]{8}:\s+((?:[0-9a-fA-F]{8}\s*)+)", line)
        if m:
            words += [int(w, 16) for w in m.group(1).split()]
    return struct.pack("<%dI" % len(words[:WORDS]), *words[:WORDS])

def main():
    d = load(sys.argv[1])
    with tempfile.NamedTemporaryFile(suffix=".bin", delete=False) as f:
        f.write(d[:896]); tmp = f.name
    try:
        subprocess.run([sys.executable, os.path.join(os.path.dirname(os.path.abspath(__file__)), "decode_typec9.py"), tmp], check=False)
    finally:
        os.unlink(tmp)
    ver = struct.unpack_from("<I", d, 4)[0]
    for p in (0, 1):
        st = struct.unpack_from("<I", d, 0xE0 + p * 0xA0)[0]; fl = struct.unpack_from("<I", d, 0xE0 + p * 0xA0 + 0x3C)[0]
        if st in V12_PS or fl in V12_FAULT:
            print("v12 note port %d: state %s  fault %s" % (p + 1, V12_PS.get(st, st), V12_FAULT.get(fl, fl)))
    for p in (0, 1):
        fl = struct.unpack_from("<I", d, 0xE0 + p * 0xA0 + 0x3C)[0]; lc = struct.unpack_from("<I", d, 0x300 + p * 0x20 + 0x0C)[0]
        if fl in V16_FAULT or lc in V16_FAULT:
            print("v16 note port %d: port fault %s  last port fault %s" % (p + 1, V16_FAULT.get(fl, fl if fl else "-"), V16_FAULT.get(lc, lc if lc else "-")))
    gf = struct.unpack_from("<I", d, 0x20)[0]
    if gf in V12_FAULT: print("v12 note: global fault %s" % V12_FAULT[gf])
    if len(d) < SIZE15:
        print("(dump has %d bytes: no v12 PD section)" % len(d)); return
    print("== USB PD (firmware version %d) ==" % ver)
    en, rev, mx, stp, rst, hrm, act, iu, it, rxe, ou, gc, hv0, hv1, hf, drop = struct.unpack_from("<16I", d, 0x380)
    print("cfg : enable=%d (%s)  rev=%d  max_mv=%d  step_ms=%d  ref_step=%d  hr_max=%d  active mask=%d" % (en, "PD source" if en == 1 else "v11 behaviour, no PD", rev, mx, stp, rst, hrm, act))
    if ver >= 14:
        eff = mx if mx in (5000, 9000, 15000, 20000) else 9000
        print("      v14: PDOs offered at the next attach: %s%s   ilim(0xB8)=%d (%.2f A nominal)" % (
            PDOS[eff], "" if eff == mx else "  (max_mv %d invalid -> 9000)" % mx, struct.unpack_from("<I", d, 0xB8)[0], struct.unpack_from("<I", d, 0xB8)[0] * 0.05))
    print("phy : ISR UCPD %d  ISR TIM7 %d  rx_err %d  rx_ovr %d  tx_und %d  GoodCRC sent %d  event drops %d  HardFault %d" % (iu, it, rxe, ou & 0xFFFF, ou >> 16, gc, drop, hf))
    print("      REF writes above 0x1A4: port1 %d  port2 %d" % (hv0, hv1))
    for p in (0, 1):
        o = 0x3C0 + p * 0x80
        pe, info, cmv, vmv, rdo, cnt, hdrs, tms, vdone, tn = struct.unpack_from("<10I", d, o)
        s = struct.unpack_from("<22I", d, o + 40)
        print("-- PD port %d (%s) --" % (p + 1, "J2" if p == 0 else "J3"))
        print("PE %s   rev %d  contract pos %d  explicit %d  PDOs %d   contract %d mV   VBUS target now %d mV" % (
            PE[pe] if pe < len(PE) else pe, info & 0xFF, info >> 8 & 0xFF, info >> 16 & 0xFF, info >> 24, cmv, vmv))
        pos = rdo >> 28
        print("last RDO 0x%08X (pos %d, op %d mA, max %d mA)   caps_cnt %d  hr_cnt %d  hr_total %d  tx_id %d  rx_id %s" % (
            rdo, pos, (rdo >> 10 & 0x3FF) * 10, (rdo & 0x3FF) * 10, cnt & 0xFF, cnt >> 8 & 0xFF, cnt >> 16 & 0xFF, cnt >> 24 & 7, "-" if (cnt >> 28) == 0xF else cnt >> 28))
        print("last rx hdr 0x%04X  last tx hdr 0x%04X   last transition %d ms, VBUS at done %d mV, transitions %d" % (hdrs & 0xFFFF, hdrs >> 16, tms, vdone, tn))
        print("stats: " + "  ".join("%s=%d" % (n, v) for n, v in zip(ST[:-1], s[:-1])))
        print("err  : 0x%X %s" % (s[21], [t for b, t in ERR if s[21] & b]))
    if len(d) < (SIZE20 if ver >= 20 else SIZE16):
        if ver >= 16: print("(dump has %d bytes: no v16/v20 section, read mdw 0x20000000 512)" % len(d))
        return
    m, ma, ms = struct.unpack_from("<3I", d, 0x4C0)
    print("== v16 current limit / software OCP ==")
    if ver >= 22:
        print("tps_ilim_en_mask(0x4C0)=%d  port1/U4/J2 Current_Limit_EN=%d  port2/U5/J3 Current_Limit_EN=%d  (v22: bit = 1 -> EN = 1 at every voltage, 0 -> EN = 0 at every voltage; default 0)" % (m, m & 1, (m >> 1) & 1))
    else:
        print("tps_ilim_en_mask(0x4C0)=%d  port1/U4/J2 boost_ilim_en=%d  port2/U5/J3 boost_ilim_en=%d  (v17: <=9 V always EN=1)" % (m, m & 1, (m >> 1) & 1))
    for p in (0, 1):
        b = struct.unpack_from("<B", d, 0xE0 + p * 0xA0 + 0x4C + 2)[0]
        print("   port %d TPS IOUT_LIMIT last read 0x%02X (Current_Limit_EN %d, setting %d = %.1f mV)" % (p + 1, b, b >> 7, b & 0x7F, (b & 0x7F) * 0.5))
    print("sw_ocp_ma(0x4C4)=%d (%s)  sw_ocp_ms(0x4C8)=%d" % (ma, "auto: explicit contract op + 500 mA, max 3500; no explicit contract 3500" if ma == 0 else "fixed, clamped 500..5000", ms))
    if ver >= 18:
        gr = struct.unpack_from("<I", d, 0x4CC)[0]
        print("gate_ref(0x4CC)=%d (%s)" % (gr, "v18: the TCPP02 gate closes with the TPS at REF 0x%03X = %.2f V, then PS_RISE ramps to 5 V through the closed switch" % (gr, (45 + 0.5645 * gr) / 0.0564 / 1000.0) if gr < 0x1A4 else "v17 order: ramp to 5 V first, close the gate at 5 V"))
        for p in (0, 1):
            cs = struct.unpack_from("<I", d, 0x4F8 + p * 4)[0]
            print("   port %d cc_stat(0x%X)=0x%08X: %d separate Rd-candidate runs in PS_UNATT since arm, longest %d ms (ATTACH_MS = 150)" % (p + 1, 0x4F8 + p * 4, cs, cs >> 16, cs & 0xFFFF))
    for p in (0, 1):
        thr, run, tn, tma, tthr = (struct.unpack_from("<I", d, o + p * 4)[0] for o in (0x4D0, 0x4D8, 0x4E0, 0x4E8, 0x4F0))
        print("   port %d: threshold now %d mA  above-threshold run %d ms  SW_OCP trips %d  last trip %d mA / threshold %d mA" % (p + 1, thr, run, tn, tma, tthr))
    if ver >= 20:
        il, ms, run, rn = struct.unpack_from("<4I", d, 0x500)
        print("== v20 start-up limit / live re-advertisement ==")
        print("ilim_start(0x500)=%d (%s)  ilim_start_ms(0x504)=%d (clamp 0..400)  start limit active now (0x508): port1=%d port2=%d" % (il, "off" if il == 0 else "%.2f A with Current_Limit_EN = 1, PS_GATE / PS_RISE + first ilim_start_ms of PS_ON" % (il * 0.05), ms, run & 1, run >> 1 & 1))
        print("recap_n(0x50C)=%d  live Source_Capabilities re-advertisements after a pd.max_mv change in PS_ON" % rn)

    if ver >= 21:
        if len(d) < SIZE21:
            print("(dump has %d bytes: no v21 section, read mdw 0x20000000 512)" % len(d)); return
        ff = struct.unpack_from("<I", d, 0x510)[0]
        print("== v21 PD transition metrics / forensic ring ==")
        print("fast_flg(0x510)=%d (%s)" % (ff, "FLGn polled every ms in PS_RISE / PS_ON / PS_PDTRANS of a PD port" if ff else "FLGn only in the 100 ms port_slow"))
        for p in (0, 1):
            b = 0x520 + p * 0xE0
            w = struct.unpack_from("<24I", d, b)
            res = {0: "no transition yet", 1: "running", 2: "done", 3: "faulted before done"}.get(w[8], w[8])
            print("   port %d last PD transition (0x%X): %d -> %d mV  %s" % (p + 1, b, w[0], w[1], res))
            print("      Accept->first REF write %d ms (tSrcTransition + loop)  REF writes %d  ramp %d ms  peak IANA %d mA  VBUS %d..%d mV" % (w[2], w[3], w[4], w[5], w[6], w[7]))
            print("      faults: TC_OCP_VBUS %d  caught by the 1 ms FLGn poll %d" % (w[9], w[18]))
            if w[10]:
                print("      last fault code %d  state port %d / PE %d / TPS %d  REF 0x%03X  VBUS %d mV  IANA %d mA  since request %d ms, since PS_ON %d ms, since last REF write %d ms" % (
                    w[10], w[11] & 0xFF, w[11] >> 8 & 0xFF, w[11] >> 16 & 0xFF, w[12], w[13], w[14], w[15], w[16], w[17]))
                print("      first fault of the series: code %d  state 0x%06X  since request %d ms  ring %s" % (w[21], w[22], w[23] if len(w) > 23 else 0, "frozen" if w[20] else "running"))
            n = w[19]
            if w[20] and n:
                print("      ring (oldest -> newest, 1 ms samples before the first fault): ms  REF  VBUS mV  IANA mA")
                for k in range(16):
                    i = (n + k) & 15
                    w0, w1 = struct.unpack_from("<2I", d, b + 0x60 + i * 8)
                    print("         %5d  0x%03X  %5d  %5d" % (w0 >> 16, w1 >> 16, w1 & 0xFFFF, w0 & 0xFFFF))

    if ver >= 22:
        if len(d) < SIZE22:
            print("(dump has %d bytes: no v22 section, read mdw 0x20000000 512)" % len(d)); return
        fp, pmax, lr1, lr2 = struct.unpack_from("<4I", d, 0x6E0)
        print("== v22 FPWM / bounded ErrorRecovery ==")
        print("fpwm(0x6E0)=%d (%s)" % (fp, "PD ports: TPS MODE 0xA2 = OE + HICCUP + FPWM (read at tps_start)" if fp == 1 else "PD ports: TPS MODE 0xA0 (PFM)"))
        print("pack_max_mv(0x6E4)=%d  highest PACK_P (ADC, 100 ms) since a port was armed (FPWM returns energy to PACK_P when VOUT is lowered into a light load)" % pmax)
        print("long_retry_n(0x6E8): port1=%d port2=%d  ErrorRecovery attempts at the 5000 ms hold (4th and later consecutive recoverable fault; TC_OCP_VBUS, PD_VBUS, TPS_OCP, SW_OCP, PD_ERECOV, VBUS_RISE, VBUS_LOW never latch PS_PFAULT)" % (lr1, lr2))

    if ver >= 23:
        if len(d) < SIZE23:
            print("(dump has %d bytes: no v23 section, read mdw 0x20000000 512)" % len(d)); return
        nraw = struct.unpack_from("<3i", d, 0x700); nc10 = struct.unpack_from("<3i", d, 0x70C); nohm = struct.unpack_from("<3I", d, 0x718)
        mts, vref, vdda, mc10, bqraw, bqsys, bqohm, bqc10, nfl = struct.unpack_from("<iiIiiIIiI", d, 0x724)
        INV = -32768
        def tc(c10, fl_open=False, fl_short=False, fl_range=False):
            if c10 != INV: return "%7.1f C" % (c10 / 10.0)
            return "   open  " if fl_open else "  short  " if fl_short else "out of range" if fl_range else "  n/a    "
        def ohm(o): return "open" if o == 0xFFFFFFFF else "%d ohm" % o
        print("== v23 temperatures ==")
        names = ["NTC1 (charger/L1)", "NTC2 (J2/L2)", "NTC3 (J3/L3)"]
        for i in range(3):
            print("%-18s: %s  %s  raw %d%s" % (names[i], tc(nc10[i], nfl >> (1 + i) & 1, nfl >> (4 + i) & 1, nfl >> (16 + i) & 1), ohm(nohm[i]), nraw[i],
                  "" if nfl >> (8 + i) & 1 else "  (ADC read failed)"))
        print("%-18s: %s  (VDDA %d mV)  ts_raw %d  vrefint_raw %d%s" % ("STM32 die", tc(mc10), vdda, mts, vref, "" if nfl >> 11 & 1 else "  (not valid)"))
        sel = nfl >> 7 & 1
        print("%-18s: %s  %s  raw %d (%.3f V)  SYS_CTRL1 0x%02X%s" % ("BQ76920 TS1", ("thermistor (TEMP_SEL=1)" if sel else "die (TEMP_SEL=0)"), tc(bqc10, nfl >> 14 & 1, nfl >> 15 & 1, nfl >> 19 & 1),
              bqraw, bqraw * 382e-6 if bqraw >= 0 else 0.0, bqsys, "" if nfl >> 13 & 1 else "  (TS1 read failed)") + ("  R_TS " + ohm(bqohm) if sel else ""))
        fl = ["NTC_BIAS high at sampling" if nfl & 1 else "NTC_BIAS low"] + ["NTC%d %s" % (i + 1, t) for i in range(3) for b, t in ((1 + i, "open"), (4 + i, "short"), (16 + i, "out of range")) if nfl >> b & 1]
        print("ntc_flags(0x744)=0x%05X  %s" % (nfl, ", ".join(fl)))

    if ver >= 24:
        if len(d) < SIZE24:
            print("(dump has %d bytes: no v24 section, read mdw 0x20000000 528)" % len(d)); return
        en, deb, smode = struct.unpack_from("<3I", d, 0x760)
        th = struct.unpack_from("<10i", d, 0x76C)
        act, dmask, cmask, sfm, lsrc = struct.unpack_from("<5I", d, 0x794)
        ldc = struct.unpack_from("<i", d, 0x7A8)[0]
        trip = struct.unpack_from("<2I", d, 0x7AC); strip = struct.unpack_from("<I", d, 0x7B4)[0]; dcnt = struct.unpack_from("<2I", d, 0x7B8)
        mxn = struct.unpack_from("<3i", d, 0x7C0); mxm, mxb, ticks = struct.unpack_from("<iiI", d, 0x7CC)
        INV24 = -32768
        def dc(v): return "n/a" if v == INV24 else "%.1f C" % (v / 10.0)
        print("== v24 thermal protection ==")
        print("ot_en(0x760)=%d (%s)   ot_debounce_n(0x764)=%d (clamp 1..50, one sample per ~100 ms)   ot_sensor_mode(0x768)=%d (%s)   ot_ticks(0x7D4)=%d"
              % (en, "ACTIVE" if en else "BYPASSED: no derate / cut acts, peaks still update", deb, smode, {0: "monitor only", 2: "hard-cut the port"}.get(smode, "derate the port to 5 V"), ticks))
        rows = [("port NTC derate  trip / clear", 0x76C, th[0], th[1]), ("port NTC cut     trip / clear", 0x774, th[2], th[3]),
                ("NTC1 (board) system cut  / clear", 0x77C, th[4], th[5]), ("BQ76920 die system cut / clear", 0x784, th[6], th[7]), ("STM32 die system cut  / clear", 0x78C, th[8], th[9])]
        for name, a, t, c in rows:
            print("%-34s: %s / %s   (0x%03X / 0x%03X, int32 decidegrees C: mww 0x%08X %d)" % (name, dc(t), dc(c), a, a + 4, 0x20000000 + a, t))
        print("ot_active_mask(0x794)=0x%X  ot_derate_mask(0x798)=0x%X  ot_cut_mask(0x79C)=0x%X  ot_sensor_fault_mask(0x7A0)=0x%X   (bit0 = port 1 / J2, bit1 = port 2 / J3, cut_mask bit2 = system cutoff)" % (act, dmask, cmask, sfm))
        for p in (0, 1):
            print("port %d (J%d): %s%s%s" % (p + 1, 2 + p, "DERATED to 5 V  " if dmask >> p & 1 else "", "CUT (held off)  " if cmask >> p & 1 else "", "sensor fault" if sfm >> p & 1 else "" if (dmask | cmask) >> p & 1 else "normal"))
        if cmask & 4: print("SYSTEM CUTOFF active: both ports held off")
        SRC = {0: "none yet", 1: "NTC1 (board)", 2: "NTC2 (port 1 / J2)", 3: "NTC3 (port 2 / J3)", 4: "BQ76920 die", 5: "STM32 die", 0x12: "NTC2 sensor fault (mode 2)", 0x13: "NTC3 sensor fault (mode 2)"}
        print("ot_last_src(0x7A4)=0x%X %s  at %s (0x7A8)   port cuts(0x7AC) J2=%d J3=%d   system cuts(0x7B4)=%d   derate events(0x7B8) J2=%d J3=%d" % (lsrc, SRC.get(lsrc, "?"), dc(ldc) if ldc else "-", trip[0], trip[1], strip, dcnt[0], dcnt[1]))
        print("peak temperatures since boot: NTC1(0x7C0) %s  NTC2(0x7C4) %s  NTC3(0x7C8) %s  STM32 die(0x7CC) %s  BQ76920 die(0x7D0) %s" % (dc(mxn[0]), dc(mxn[1]), dc(mxn[2]), dc(mxm), dc(mxb)))

    if ver >= 26:
        if len(d) < SIZE26:
            print("(dump has %d bytes: no v26 section, read mdw 0x20000000 568)" % len(d)); return
        cfg_ok, st, vac, vbat, ibat, ts, ce, blk, iac, wr, err, nack, cyc, rb, rb00, rb02 = struct.unpack_from("<I4s4iIIiIIII4sHH", d, 0x800)
        r21, r22, r23, r24 = st
        print("== v26 BQ25756 U1 charger (I2C2 0x6B, PC2 = U11 EN, PC0 = CHG_CE_MCU: HIGH = charging enabled via Q26, LOW = disabled) ==")
        print("cfg_ok(0x800)=%d (%s)  cfg_writes(0x824)=%d  checks OK(0x830)=%d  nack_cnt(0x82C)=%d  cfg_err(0x828)=0x%X%s" % (cfg_ok, "configuration verified by readback" if cfg_ok else "NOT verified", wr, cyc, nack,
              err, "" if not err else " (step %d, %s)" % (err & 0xFF, {1: "NACK", 2: "REG0x1A mismatch (v26..v30)", 3: "readback mismatch after the writes"}.get(err >> 8, "?"))))
        print("readbacks (0x834): REG15=0x%02X (want 0x0D) REG14=0x%02X (want 0x07) REG1A=0x%02X (boot 0x20, MPPT on bits 6:0 = 0x21) REG2B=0x%02X (want 0xA0 while MPPT off)  REG00/01(0x838)=0x%04X (want 0x001A)  REG02/03(0x83A)=0x%04X" % (rb[0], rb[1], rb[2], rb[3], rb00, rb02))
        print("REG21=0x%02X REG22=0x%02X (PG_STAT %d, TS_STAT %d, MPPT_STAT %d) REG23=0x%02X REG24=0x%02X   (0x804..0x807)" % (r21, r22, r22 >> 7, r22 >> 4 & 7, r22 & 3, r23, r24))
        print("ADC raw: VAC(0x808) %d = %d mV  VBAT(0x80C) %d = %d mV  IBAT(0x810) %d = %d mA  IAC(0x820) %d = %.1f mA  TS(0x814) %d = %.1f %% of REGN" % (vac, vac * 2, vbat, vbat * 2, ibat, ibat * 2, iac, iac * 0.8, ts, ts * 0.09765625))
        R = [(1, "U1 config not verified"), (2, "U1 status stale"), (4, "PG_STAT = 0"), (8, "TS_STAT != 0"), (16, "REG0x23 fault"), (32, "REG0x24 fault"), (64, "BQ76920 not ok / SYS_STAT fault / ALERT / cold trip (v26 also CHG_ON, not a block since v27)"),
             (128, "no cell readings / a cell < 2500 mV / stack (bat_mv_n5) outside 10000..16800 mV (v26: pack_mv outside 12000..16800)"), (256, "cell >= 4.15 V or no readings"), (512, "NTC1..3 invalid or hot"), (1024, "BQ76920 / STM32 thermal"), (2048, "g.fault latched")]
        print("ce_allowed(0x818)=%d  %s   ce_block_mask(0x81C)=0x%03X%s" % (ce, "PC0 HIGH (charging enabled: CHG_ON set and read back)" if ce else "PC0 LOW (charging disabled)", blk, "" if not blk else "  " + ", ".join(t for b, t in R if blk & b)))
        if ver >= 27:
            if len(d) < SIZE27:
                print("(dump has %d bytes: no v27 fields, read mdw 0x20000000 568)" % len(d)); return
            req, sc2, cst, crs, cns, cnp, cib, coc = struct.unpack_from("<8I", d, 0x840)
            print("== v27 charge path through the BQ76920 CHG FET (SYS_CTRL2 0x03 = DSG_ON | CHG_ON) ==")
            print("chg_on_requested(0x840)=%d (%s)  sys_ctrl2_rd(0x844)=0x%02X (%s)" % (req, "charge requested: CHG_ON is intended, F_CHG_ON is not a fault" if req else "no charge requested: a set CHG_ON would be F_CHG_ON (fault 3)",
                  sc2, {0x00: "all off", 0x01: "CHG without DSG (never written by the firmware)", 0x02: "DSG_ON", 0x03: "DSG_ON | CHG_ON", 0x40: "CC_EN", 0x42: "DSG_ON | CC_EN", 0x43: "DSG_ON | CHG_ON | CC_EN"}.get(sc2, "other bits set")))
            S = [(1, "CHARGING (CHG_ON + PC0 HIGH)"), (2, "WAIT: every CE condition holds but stage DSG / SYS_CTRL2 0x02 / pack_ok() is missing (PC0 stays LOW, nothing started)"), (4, "OVER-CURRENT LATCH (cleared by cmd 0 / cmd 8)"), (8, "restart hold-off (1 s after a stop)")]
            print("chg_state(0x848)=0x%X%s" % (cst, "  idle" if not cst else "  " + ", ".join(t for b, t in S if cst & b)))
            RS = [(1, "a CE block appeared"), (2, "SYS_CTRL2 != 0x03 at a poll (AFE cleared CHG_ON / DSG_ON)"), (4, "SYS_STAT fault bit"), (8, "stage left DSG / DSG not wanted / g.fault / pack_ok() false"),
                  (16, "charge over-current (> 16 A for > 1 s, latched)"), (32, "the 0x03 write failed (not charging)"), (64, "SYS_CTRL2 did not read back 0x03 (not charging)"), (128, "all_off() / enter_fault() / cmd change")]
            print("chg_reason(0x84C)=0x%02X%s   chg_starts(0x850)=%d  chg_stops(0x854)=%d" % (crs, "" if not crs else "  last stop / refusal: " + ", ".join(t for b, t in RS if crs & b), cns, cnp))
            print("chg_ibat_ma(0x858)=%d mA (|IBAT| of U1, read every 100 ms while charging)  chg_oc_ms(0x85C)=%d ms above 16 A in a row (trip at > 1000)" % (cib, coc))
        if ver >= 28 and len(d) >= SIZE28:
            pt = struct.unpack_from("<I", d, 0x860)[0]
            print("== v28 precharge -> DSG handover ==")
            print("pchg_total_ms(0x860)=%d ms  PCHG_EN (PC9) was high this long in the last precharge (0 = none yet / running; cmd 3: pulse 600 ms, DSG_ON read back, then PCHG off; <= 1000 ms always; cmd 2: 600 ms)" % pt)
        if ver >= 30:
            if len(d) < SIZE30:
                print("(dump has %d bytes: no v30 fields, read mdw 0x20000000 542)" % len(d)); return
            sel, act, pg, vusb, vsol = struct.unpack_from("<IIIii", d, 0x864)
            ACT = {0: "both inputs off", 1: "J5 (PC2 HIGH, PC1 LOW)", 2: "J1 (PC1 HIGH, PC2 LOW)", 3: "break-before-make dead time (PC1 and PC2 LOW)"}
            SEL = {0: "J5", 1: "J1", 2: "both off"}
            print("== v30 charge inputs J1 (USB-C, U12) / J5 (solar, U11) ==")
            print("chg_in_sel(0x864)=%d (%s; write 0 = J5, 1 = J1, 2 = both off, >2 ignored)  chg_in_active(0x868)=%d (%s)" % (sel, SEL.get(sel, "ignored, mode unchanged"), act, ACT.get(act, "?")))
            print("ch224_pg(0x86C)=%d (%s)  vusb_mv(0x870)=%d mV (J1 VBUS_IN_F, PC4 / ADC_IN17, 11:1)  vsol_mv(0x874)=%d mV (J5 SOL_F, PC5 / ADC_IN18, 11:1)" % (pg, "PB3 LOW: CH224Q PD contract" if pg else "PB3 HIGH: no PD contract", vusb, vsol))
        if ver >= 31:
            if len(d) < SIZE31:
                print("(dump has %d bytes: no v31 fields, read mdw 0x20000000 546)" % len(d)); return
            mppt, ichg, ichg_reg, mpp = struct.unpack_from("<IIII", d, 0x878)
            MPPT_STAT = {0: "MPPT disabled", 1: "MPPT enabled, not running", 2: "full panel sweep", 3: "max power voltage detected"}
            print("== v31 solar MPPT and charge current ==")
            print("chg_mppt_en(0x878)=%d (%s; write 0 = off, 1 = on, >1 ignored; EN_MPPT only on J5)  chg_ichg_ma(0x87C)=%d mA (boot 14000; 0 -> 14000; clamp 400..14000, floor 50)" % (
                mppt, "on" if mppt == 1 else "off" if mppt == 0 else "ignored, mode unchanged", ichg))
            print("chg_ichg_reg(0x880)=0x%04X (%d mA)  chg_mpp_reg(0x884)=0x%04X = %d mV (REG0x1F/20 VAC_Max_Power_Point_Detected)  MPPT_STAT(REG0x22 bits 1:0)=%d (%s)" % (
                ichg_reg, ((ichg_reg >> 2) & 0x1FF) * 50, mpp, ((mpp >> 2) & 0x0FFF) * 20, r22 & 3, MPPT_STAT.get(r22 & 3, "?")))
        if ver >= 32:
            if len(d) < SIZE32:
                print("(dump has %d bytes: no v32 fields, read mdw 0x20000000 548)" % len(d)); return
            dpm_mv, dpm_reg = struct.unpack_from("<II", d, 0x888)
            print("== v32 input voltage DPM ==")
            print("chg_vac_dpm_mv(0x888)=%d mV (boot 4200; 0 -> 4200; clamp 4200..30000, floor 20)  chg_vac_dpm_reg(0x88C)=0x%04X = %d mV (REG0x08/09 VAC_DPM, bits 13:2, 20 mV/LSB)" % (
                dpm_mv, dpm_reg, ((dpm_reg >> 2) & 0x0FFF) * 20))
        if ver >= 33:
            if len(d) < SIZE33:
                print("(dump has %d bytes: no v33 fields, read mdw 0x20000000 568)" % len(d)); return
            prod_en, sys_on, btn, loop, live, fan, fmode, pmask = struct.unpack_from("<8I", d, 0x890)
            rst, uv, auto, pwr, btnr, iwdg, rxn, txn = struct.unpack_from("<8I", d, 0x8B0)
            print("== v33 autonomous production ==")
            print("prod_en(0x890)=%d (%s)  sys_on(0x894)=%d  btn_event(0x898)=%d  loopback(0x89C)=0x%X  vbus_live(0x8A0)=0x%X" % (
                prod_en, "autonomous" if prod_en == 1 else "mailbox-only", sys_on, btn, loop, live))
            print("fan_pwm(0x8A4)=%d  fan_mode(0x8A8)=%d (%s)  ports_mask(0x8AC)=%d  reset_reason(0x8B0)=0x%08X" % (
                fan, fmode, "auto" if fmode == 0 else ("manual 0%" if fmode == 101 else "manual"), pmask, rst))
            print("uv_hold(0x8B4)=%d  chg_in_auto(0x8B8)=%d  pwr_state(0x8BC)=%d  btn_raw(0x8C0)=%d  iwdg_on(0x8C4)=%d  uart_rx_n(0x8C8)=%d  uart_tx_n(0x8CC)=%d" % (
                uv, auto, pwr, btnr, iwdg, rxn, txn))
        if ver >= 34:
            if len(d) < SIZE33:
                print("(dump has %d bytes: no v34 fields, read mdw 0x20000000 568)" % len(d)); return
            sys_ma, sys_mw, pack_ma, pack_mw = struct.unpack_from("<4i", d, 0x8D0)
            print("== v34 live current / power ==")
            print("sys_ma(0x8D0)=%d mA  sys_mw(0x8D4)=%d mW (%.3f W)  INA226 U14 J10 M6 + J11 display, RS3 2 mOhm" % (sys_ma, sys_mw, sys_mw / 1000.0))
            print("pack_ma(0x8D8)=%d mA  pack_mw(0x8DC)=%d mW (%.3f W)  chg_ibat_ma - sys_ma while DSG on, +charge / -discharge" % (pack_ma, pack_mw, pack_mw / 1000.0))
        if ver >= 43:
            if len(d) < SIZE:
                print("(dump has %d bytes: no v43 fields, read mdw 0x20000000 584)" % len(d)); return
            soc, cap, full, ccen, src, tte, ttf, raw, ccf = struct.unpack_from("<IiIIIIIiI", d, 0x8E0)
            SRC = {0: "none", 1: "ocv", 2: "cc"}
            print("== v43 coulomb / SOC ==")
            print("soc_pct(0x8E0)=%d  capacity_mah(0x8E4)=%d  full_mah(0x8E8)=%d (boot 30000)" % (soc, cap, full))
            print("cc_en(0x8EC)=%d  soc_src(0x8F0)=%d (%s)  tte_min(0x8F4)=%d  ttf_min(0x8F8)=%d" % (ccen, src, SRC.get(src, "?"), tte, ttf))
            print("cc_raw(0x8FC)=%d  cc_fault(0x900)=%d (1 = handshake fail, CC_EN latched off)" % (raw, ccf))
            if ver >= 45:
                bmask, bcell, bdv = struct.unpack_from("<IIi", d, 0x904)
                print("== v45 cell balance ==")
                print("bal_mask(0x904)=0x%02X  bal_cell(0x908)=%d  bal_dv_mv(0x90C)=%d  (CB1/2/3/5, never CB4)" % (bmask, bcell, bdv))
            if ver >= 55:
                wsrc, wn, wms, sn = struct.unpack_from("<IIII", d, 0x910)
                bits = []
                if wsrc & 1: bits.append("WUT")
                if wsrc & 2: bits.append("PB5")
                if wsrc & 4: bits.append("PB3")
                if wsrc & 8: bits.append("PD9")
                print("== v55/v56 Stop wake ==")
                print("wake_src(0x910)=0x%X (%s)  wake_n(0x914)=%d  wake_ms(0x918)=%d  stop_n(0x91C)=%d" % (
                    wsrc, ",".join(bits) if bits else "none", wn, wms, sn))


main()
