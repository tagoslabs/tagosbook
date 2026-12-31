#!/usr/bin/env python3
"""Decode the typec5v RAM struct (896 bytes = 224 words at 0x20000000, firmware version 9; 832-byte (v8), 768-byte (v7), 704-byte (v6) and 640-byte (v5) dumps are still decoded, without the newer sections).
  python3 decode_typec.py ram.bin | openocd.txt     (openocd output of:  mdw 0x20000000 224)
"""
import re, struct, sys

MAGIC = 0x12C5CA16
SIZE = 896
SIZE8 = 832
SIZE7 = 768
SIZE6 = 704
WORDS = SIZE // 4
SIZE5 = 640
STAGE = {0: "OFF", 1: "CP_ONLY", 2: "PCHG (pulse running/done)", 3: "WAIT_DSG (waiting for PACK_P)", 4: "DSG_ON written", 0x80: "FAULT"}
FAULT = {0: "none", 1: "BAD_CMD (g.cmd > 4)", 2: "SYS_STAT fault bit", 3: "CHG_ON seen", 4: "CELL_RANGE", 5: "COLD trip (PF1 low)",
         6: "ALERT asserted (PD9 low)", 7: "I2C2/BQ failure x3", 8: "PACK_P too low for DSG", 9: "DSG_ON dropped by AFE", 10: "ADC failed",
         12: "TPS_NOACK (U4/U5 silent on I2C1 after EN)", 13: "TPS_FS (VOUT_FS != 0x03)", 14: "TPS_READBACK (REF/IOUT/MODE/FS/SR differ)",
         15: "TPS_STATUS (SCP or OVP)", 16: "TPS_INT (PB7 low, persistent)", 18: "VBUS_LIVE (VBUS > 1.5 V while the TCPP02 switch is off)",
         19: "TPS_I2C (repeated I2C1 errors)", 20: "TPS_OCP (OCP flag persistent)",
         21: "TC_BAD_CMD (tc_cmd not 0..3)", 22: "TC_BAD_PARAM (rp_sel not 1 or 2, or diag_opt > 7)", 23: "TC_ID (TCPP02 reg 2 bits 7:6 != 10)",
         24: "TC_ACK (TCPP02 reg 1 differs from what was written)", 25: "TC_I2C (TCPP02 does not answer)", 26: "TC_OCP_VBUS (reg 2 bit 1)",
         27: "TC_OCP_VCONN (reg 2 bit 0)", 28: "TC_OVP_CC (reg 2 bit 4)", 29: "TC_OTP (reg 2 bit 3)", 30: "TC_VBUS_NOT0 (VBUS > 0.8 V before the switch closed)",
         31: "TC_VBUS_RISE (VBUS < 4.5 V 300 ms after GDP=1)", 32: "TC_VBUS_LOW (VBUS < 4.0 V on 3 reads)", 33: "TC_VBUS_HIGH (VBUS > 5.8 V)",
         34: "TC_PACK_SAG (PACK_P < 10.5 V twice)", 35: "TC_PACK_START (PACK_P < 10.5 V / ADC failed at arm)", 36: "TC_OFF_FAIL (final TCPP02 off write failed)"}
OFF = {0: "-", 1: "boot", 2: "cmd change/0", 3: "TIMEOUT", 4: "fault"}
OUTS = ["PCHG_EN(PC9)", "CP_EN(PC10)", "FAN5V_EN(PC7)", "TPS1_EN(PC3)", "TPS2_EN(PC6)", "SYS_EN(PD1)", "CHG_CE_MCU(PC0)", "dsg_wanted"]
PS = {0: "OFF", 1: "UNATT (Rp on, waiting for Rd)", 2: "CHECK (attach debounced, Normal mode, VBUS~0?)", 3: "TPS (ramp to 5 V)", 4: "GATE", 5: "RISE (waiting VBUS >= 4.5 V)", 6: "ON", 7: "DETACH", 8: "PFAULT = LATCHED (more than 3 consecutive port faults: gate off, TPS off, Low power, waiting for the sink to go away)", 9: "ERECOV (ErrorRecovery: TCPP02 Hibernate, CC open, no Rp, for hold_ms; then back to UNATT)"}
TS = {0: "OFF", 2: "ACK", 3: "RAMP", 4: "HOLD", 5: "STOP/DISCHARGE"}
VS_SRC = {0: "Ra", 1: "Rd (sink)", 2: "open", 3: "N/A"}
TCW = {0x08: "Hibernate, gate off", 0x28: "Low power, gate off", 0x18: "Normal, gate off", 0x1C: "Normal, GATE ON (GDP=1)", 0x58: "Normal, gate off, VBUS discharge"}

def load(path):
    raw = open(path, "rb").read()
    if len(raw) >= SIZE5 and struct.unpack_from("<I", raw, 0)[0] == MAGIC:
        return raw[:SIZE]
    words = []
    for line in raw.decode("ascii", "ignore").splitlines():
        m = re.match(r"\s*0x[0-9a-fA-F]{8}:\s+((?:[0-9a-fA-F]{8}\s*)+)", line)
        if m:
            words += [int(w, 16) for w in m.group(1).split()]
    if len(words) >= WORDS: return struct.pack("<%dI" % WORDS, *words[:WORDS])
    if len(words) >= SIZE8 // 4: return struct.pack("<%dI" % (SIZE8 // 4), *words[:SIZE8 // 4])
    if len(words) >= SIZE7 // 4: return struct.pack("<%dI" % (SIZE7 // 4), *words[:SIZE7 // 4])
    if len(words) >= SIZE6 // 4: return struct.pack("<%dI" % (SIZE6 // 4), *words[:SIZE6 // 4])
    if len(words) >= SIZE5 // 4: return struct.pack("<%dI" % (SIZE5 // 4), *words[:SIZE5 // 4])
    return raw[:SIZE]

def port(d, off, n):
    (state, vstate, ccsel, ucr, usr, vraw, vmv, iraw, imv, ima, tcwr) = struct.unpack_from('<5I5iI', d, off)
    r1, r2, flgn, ra = d[off + 0x2C:off + 0x30]
    (tms, att, det, flt, tstg, tref, tvout) = struct.unpack_from('<6Ii', d, off + 0x30)
    regs = d[off + 0x4C:off + 0x54]; dfl = d[off + 0x54:off + 0x5C]
    (tor, ton, ocpr, ocpn, ocpmax, intlow, terr, cerr, vmax, imax, fodd, rise, wrn) = struct.unpack_from('<8I2i3I', d, off + 0x5C)
    vs_seen, sr_and, sr_or, sr_n = struct.unpack_from('<4I', d, off + 0x90)
    a, b = vstate & 3, vstate >> 2 & 3
    print("== PORT %d (%s) ==" % (n, "UCPD1/TCPP02 U6 0x34/TPS U4 0x74/J2" if n == 1 else "UCPD2/TCPP02 U7 0x35/TPS U5 0x75/J3"))
    print("state: %s   t_in_state=%d ms   attaches %d  detaches %d  port fault: %s" % (PS.get(state, state), tms, att, det, FAULT.get(flt, flt)))
    print("CC   : VSTATE CC1=%d (%s)  CC2=%d (%s)   Rd on CC%s%s   UCPD_CR=0x%08X UCPD_SR=0x%08X" % (a, VS_SRC[a], b, VS_SRC[b], ccsel if ccsel else "-", "  Ra on the other CC (cable wants VCONN, none supplied)" if ra else "", ucr, usr))
    if sr_n:
        print("       UCPD_SR since arm: %d reads, VSTATE nibbles seen %s, AND=0x%08X OR=0x%08X%s" % (sr_n, [i for i in range(16) if vs_seen >> i & 1], sr_and, sr_or,
              "  !!! bits 31:21 (reserved in RM0444 UCPD_SR) read as 1 - constant bits: 0x%08X" % (sr_and & 0xFFE00000) if sr_and & 0xFFE00000 else ""))
    print("VBUS : %d mV (raw %d)  max since gate %d mV  rise time %d ms" % (vmv, vraw, vmax, rise))
    print("IOUT : IANA %d mV (raw %d) -> %d mA (0.42 V/A, valid only in Normal mode, gain +-7%%)  max %d mA" % (imv, iraw, ima, imax))
    print("TCPP02: last write 0x%02X = %s (%d writes, %d I2C errors) | reg1 (ack) 0x%02X | reg2 0x%02X: %s%s flags: %s%s%s%s%s | FLGn pin %s (low w/o error bit %d times)" % (
        tcwr, TCW.get(tcwr, "?"), wrn, cerr, r1, r2, "TCPP02" if r2 & 0x80 and not r2 & 0x40 else "ID? (expect bit7=1 bit6=0)", "", "VBUS_OK " if r2 & 0x20 else "",
        "OVP_CC " if r2 & 0x10 else "", "OTP " if r2 & 8 else "", "OCP_VBUS " if r2 & 2 else "", "OCP_VCONN " if r2 & 1 else "", "high(ok)" if flgn else "LOW", fodd))
    print("   ack bits: VCONND=%d VBUSD=%d PM2=%d PM1=%d GDP=%d VCONN2=%d VCONN1=%d" % (r1 >> 7 & 1, r1 >> 6 & 1, r1 >> 5 & 1, r1 >> 4 & 1, r1 >> 2 & 1, r1 >> 1 & 1, r1 & 1))
    names = ["REF_L", "REF_H", "IOUT_LIMIT", "VOUT_SR", "VOUT_FS", "CDC", "MODE", "STATUS"]
    print("TPS  : stage %s on %d ms  REF written 0x%03X -> VOUT computed %d mV (NOT measured)  status OR 0x%02X  i2c errors %d" % (TS.get(tstg, tstg), ton, tref, tvout, tor, terr))
    print("       regs now : " + " ".join("%s=0x%02X" % (x, y) for x, y in zip(names, regs)))
    print("       regs @EN : " + " ".join("%s=0x%02X" % (x, y) for x, y in zip(names, dfl)))
    if regs[7] or regs[6]:
        print("       decoded  : IOUT_LIMIT %.2f A  OE=%d DISCHG=%d  SCP=%d OCP=%d OVP=%d mode=%s ; OCP flag reads %d (max run %d), INT low after read %d" % (
            (regs[2] & 0x7F) * 0.05, regs[6] >> 7, regs[6] >> 4 & 1, regs[7] >> 7, regs[7] >> 6 & 1, regs[7] >> 5 & 1, ["boost", "buck", "buck-boost", "?"][regs[7] & 3], ocpr, ocpmax, intlow))

def pins(mod, pup, names):
    md = {0: "in", 1: "out", 2: "AF", 3: "ANALOG"}; pu = {0: "", 1: "+PU", 2: "+PD", 3: "+?"}
    return " ".join("%s=%s%s" % (n, md[mod >> (2 * b) & 3], pu[pup >> (2 * b) & 3]) for n, b in names)

def diag(d):
    (cr, a1, a2, io, sysc) = struct.unpack_from("<5I", d, 0x220)
    cfg1 = struct.unpack_from("<2I", d, 0x234); cfg2 = struct.unpack_from("<2I", d, 0x23C); ucr = struct.unpack_from("<2I", d, 0x244)
    imr = struct.unpack_from("<2I", d, 0x24C); usr = struct.unpack_from("<2I", d, 0x254)
    mo = struct.unpack_from("<3I", d, 0x25C); pu = struct.unpack_from("<3I", d, 0x268); idr = struct.unpack_from("<3I", d, 0x274)
    print("RAW  : RCC_CR=0x%08X (HSION=%d HSIRDY=%d)  APBENR1=0x%08X (UCPD1EN=%d UCPD2EN=%d)  APBENR2=0x%08X (SYSCFGEN=%d)  IOPENR=0x%08X (A=%d B=%d D=%d)" % (
        cr, cr >> 8 & 1, cr >> 10 & 1, a1, a1 >> 25 & 1, a1 >> 26 & 1, a2, a2 & 1, io, io & 1, io >> 1 & 1, io >> 3 & 1))
    print("       SYSCFG_CFGR1=0x%08X (UCPD1_STROBE=%d UCPD2_STROBE=%d)" % (sysc, sysc >> 9 & 1, sysc >> 10 & 1))
    for i in range(2):
        s = usr[i]
        print("       UCPD%d: CFGR1=0x%08X (UCPDEN=%d) CFGR2=0x%08X CR=0x%08X (CCENABLE=%d ANAMODE=%d ANASUBMODE=%d CC1TCDIS=%d CC2TCDIS=%d DBATTEN=%d) IMR=0x%08X SR(now)=0x%08X (VSTATE CC1=%d CC2=%d TYPECEVT1=%d TYPECEVT2=%d)%s" % (
            i + 1, cfg1[i], cfg1[i] >> 31, cfg2[i], ucr[i], ucr[i] >> 10 & 3, ucr[i] >> 9 & 1, ucr[i] >> 7 & 3, ucr[i] >> 20 & 1, ucr[i] >> 21 & 1, ucr[i] >> 15 & 1, imr[i], s,
            s >> 16 & 3, s >> 18 & 3, s >> 14 & 1, s >> 15 & 1, "  [SR bits 31:21 set: 0x%08X]" % (s & 0xFFE00000) if s & 0xFFE00000 else ""))
    print("       GPIOA: " + pins(mo[0], pu[0], [("PA8(CC1 p1)", 8), ("PA9(DBCC1 p1)", 9), ("PA10(DBCC2 p1)", 10)]) + "  IDR=0x%08X" % idr[0])
    print("       GPIOB: " + pins(mo[1], pu[1], [("PB15(CC2 p1)", 15)]) + "  IDR=0x%08X" % idr[1])
    print("       GPIOD: " + pins(mo[2], pu[2], [("PD0(CC1 p2)", 0), ("PD1(DBCC1 p2,SYS_EN)", 1), ("PD2(CC2 p2)", 2), ("PD3(DBCC2 p2)", 3)]) + "  IDR=0x%08X" % idr[2])

def arm(d):
    for i in range(2):
        (n, pn, lo1, lo2, sy, c1, cr, sr) = struct.unpack_from("<8I", d, 0x280 + 32 * i)
        print("ARM p%d: arms since boot %d" % (i + 1, n))
        if n == 0:
            continue
        if pn:
            print("       CC probe (UCPD OFF, GPIO input + pull-up ~40k, TCPP02 unattached mode), %d samples: CC1 read 0 in %d, CC2 read 0 in %d  (0 = nothing pulls the pin down, all = Rd/short to GND)" % (pn, lo1, lo2))
        else:
            print("       CC probe not run (diag_opt bit2 = 0 at arm)")
        print("       20 ms after Rp applied: SYSCFG_CFGR1=0x%08X  UCPD_CFGR1=0x%08X (UCPDEN=%d)  UCPD_CR=0x%08X (CCENABLE=%d ANAMODE=%d ANASUBMODE=%d)  UCPD_SR=0x%08X (VSTATE CC1=%s CC2=%s)" % (
            sy, c1, c1 >> 31, cr, cr >> 10 & 3, cr >> 9 & 1, cr >> 7 & 3, sr, VS_SRC[sr >> 16 & 3], VS_SRC[sr >> 18 & 3]))

def ext(d):
    for i in range(2):
        (pn, pl, dn, dms, dmax, vchk, ddms, dto) = struct.unpack_from("<8I", d, 0x2C0 + 32 * i)
        print("EXT p%d: port faults %d (last %s)  CHECK discharges %d: last wait %d ms, longest %d ms, VBUS at last CHECK entry %d mV  |  last detach: VBUS < 0.8 V after %d ms (VBUS polled every 5 ms during the TPS stop wait / the discharge loop), detach timeouts (>= 700 ms) %d" % (
            i + 1, pn, FAULT.get(pl, pl) if pl else "-", dn, dms, dmax, vchk, ddms, dto))

def ext2(d):
    for i in range(2):
        (rn, cn, lt, lc, en, hold, ln, fd) = struct.unpack_from("<8I", d, 0x300 + 32 * i)
        print("ERR  p%d: ErrorRecovery entries %d, automatic retries done %d | consecutive faults %d (retry limit 3, reset by real detach / 1 s without Rd / 30 s ON) | latched %s (latched %d times) | last port fault %s | last hold %d ms | VBUS<0.8V after the last fault: %s" % (
            i + 1, en, rn, cn, "YES - waiting for the sink to be removed" if lt else "no", ln, FAULT.get(lc, lc) if lc else "-", hold, "not reached in 650 ms" if fd == 0xFFFFFFFF else "%d ms" % fd))

def ext3(d):
    for i in range(2):
        (wl, wm, dn, wr, pm, dp, gr, gv) = struct.unpack_from("<8I", d, 0x340 + 32 * i)
        print("CHK  p%d: TCPP02 writes in the last CHECK %d (max %d; clean attach 1, with discharge 2, v8 toggled ~155) | discharge switched on %d times | 20 ms window restarted %d times | last pass after %d ms (discharge on->pass %s) | gate steps that released the discharge %d | VBUS before the last gate write %d mV" % (
            i + 1, wl, wm, dn, wr, pm, ("%d ms" % dp) if dp else "no discharge needed", gr, gv))

def main():
    d = load(sys.argv[1])
    if len(d) < SIZE5:
        sys.exit("dump too short: %d (need mdw 0x20000000 192, firmware version 9)" % len(d))
    u = struct.unpack_from("<20I", d, 0)
    (magic, ver, cmd, refresh, tmo, ovr, passes, stage, fault, phase, t_on, gin, gout, errs, fails, pcnt, offr, up, offfail, fport) = u
    print("magic 0x%08X %s  version %d  uptime %d s  passes %d (failed BQ passes %d)" % (magic, "OK" if magic == MAGIC else "NOT SET / other firmware", ver, up, passes, fails))
    print("cmd=%d refresh=%d timeout=%d s override=%s   t_on=%d s" % (cmd, refresh, tmo, "ON (0xA5A5A5A5)" if ovr == 0xA5A5A5A5 else "off", t_on))
    print("STAGE: %s   FAULT: %s%s   last off reason: %s   precharge pulses: %d" % (STAGE.get(stage, stage), FAULT.get(fault, fault), (" (port %d)" % fport) if fport else "", OFF.get(offr, offr), pcnt))
    if offfail:
        print("!!! off_fail mask 0x%X: the last TCPP02 OFF write of port(s) %s FAILED - the gate state is unknown, remove PSU power" % (offfail, [i + 1 for i in range(2) if offfail >> i & 1]))
    print("inputs : PF1 cold-trip=%s  PD9 alert=%s  PB7 TPS_INT=%s" % ("OK(1)" if gin & 1 else "COLD TRIP(0)", "none(1)" if gin & 2 else "ASSERTED(0)", "ok(1)" if gin & 4 else "FAULT(0)"))
    print("outputs: " + " ".join("%s=%d" % (n, gout >> i & 1) for i, n in enumerate(OUTS)))
    print("i2c errors 0x%X %s" % (errs, [n for b, n in ((1, "BUS_STUCK"), (2, "TIMEOUT"), (4, "BERR/ARLO"), (8, "NACK"), (0x10, "on I2C1")) if errs & b]))
    ra = d[0x50:0x5C]
    ss, sc1, sc2 = ra[0], ra[4], ra[5]
    print("BQ: SYS_STAT=0x%02X  SYS_CTRL1=0x%02X (ADC_EN=%d)  SYS_CTRL2=0x%02X (DSG_ON=%d CHG_ON=%d)" % (ss, sc1, sc1 >> 4 & 1, sc2, sc2 >> 1 & 1, sc2 & 1))
    gain, off = struct.unpack_from("<2i", d, 0x6C)
    vc = struct.unpack_from("<5i", d, 0x74)
    n5, n4, sm, mn, mx, praw, pmv, uv, ov, pmax = struct.unpack_from("<10i", d, 0x88)
    print("    cells VC1,VC2,VC3,VC5 = %d %d %d %d mV  BAT(n5) %d mV  UV/OV thr %d/%d mV" % (vc[0], vc[1], vc[2], vc[4], n5, uv, ov))
    tc_cmd, step, ilim, ocpd, ocpn, rp, tcapp, tcst, pmin, tint, plow = struct.unpack_from("<6I2IiII", d, 0xB0)
    print("PACK_P (ADC PB2 raw %d): %d mV now, min since arm %d mV (limit 10500 mV, low-run %d), BAT - PACK = %d mV" % (praw, pmv, pmin, plow, n5 - pmv))
    print("PARAMS: tc_cmd=%d (0 off, 1 port1, 2 port2, 3 both)  step_ms=%d  ilim=%d (%.2f A)  ocp_delay=%d  ocp_fatal_n=%d  rp_sel=%d (%s)" % (
        tc_cmd, step, ilim, ilim * 0.05, ocpd, ocpn, rp, {1: "Rp default USB 80 uA", 2: "Rp 1.5 A 180 uA"}.get(rp, "INVALID")))
    print("TC   : armed mask %d  tc_stage %d (0 idle, 1 waiting for DSG, 2 armed)  TPS_INT now %s" % (tcapp, tcst, "ok(1)" if tint else "LOW (fault)"))
    do = struct.unpack_from("<I", d, 0xDC)[0]
    print("DIAG : diag_opt=%d (bit0 = TCPP02 Normal/gate OFF while unattached: %d; bit1 = DBCC pins driven low: %d; bit2 = CC GPIO probe before UCPD at arm: %d)" % (do, do & 1, do >> 1 & 1, do >> 2 & 1))
    diag(d)
    if len(d) >= SIZE6:
        arm(d)
    if len(d) >= SIZE7:
        ext(d)
    if len(d) >= SIZE8:
        ext2(d)
    if len(d) >= SIZE:
        ext3(d)
    port(d, 0xE0, 1)
    port(d, 0x180, 2)

main()
