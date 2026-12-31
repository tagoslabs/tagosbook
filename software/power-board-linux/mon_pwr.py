#!/usr/bin/env python3
"""TagosBook live console: SOC, charge, temps from J16 JSON.

Does NOT open /dev/ttyS6 (tagos_bat owns it) and does NOT use ST-Link
(st-flash / mon_chg.py halt the MCU). Reads /var/log/tagos-pwr.jsonl.

On the laptop:  python3 /usr/local/sbin/mon_pwr.py
From tagosdeb:  ssh -t nanopi python3 /usr/local/sbin/mon_pwr.py
"""
import json, os, sys, time

LOG = sys.argv[1] if len(sys.argv) > 1 and not sys.argv[1].startswith("-") else "/var/log/tagos-pwr.jsonl"

CHG_STAT = {0: "Not charging", 1: "Trickle", 2: "Pre-charge", 3: "Fast Charge", 4: "Taper", 7: "Done"}
STAGE = {0: "OFF", 2: "PCHG", 3: "WAIT_DSG", 4: "DSG", 0x80: "FAULT"}
FAULT = {
    0: "-",
    1: "BAD_CMD",
    2: "SYS_STAT",
    3: "CHG_ON",
    4: "CELL_RANGE",
    5: "COLD",
    6: "ALERT",
    7: "I2C",
    8: "PACK_LOW",
    9: "DSG_DROPPED",
    10: "ADC",
    34: "PACK_SAG",
    35: "PACK_START",
}
STAT_BIT = ((1, "OCD"), (2, "SCD"), (4, "OV"), (8, "UV"), (16, "OVRD"), (32, "XREADY"), (128, "CC_RDY"))
CE_BIT = (
    (1, "CFG"),
    (2, "STATUS"),
    (4, "PG"),
    (8, "TS"),
    (16, "R23"),
    (32, "R24"),
    (64, "BMS"),
    (128, "PACK"),
    (256, "CELL"),
    (512, "NTC"),
    (1024, "THERM"),
    (2048, "FAULT"),
)
RSN_BIT = (
    (1, "CE"),
    (2, "AFE"),
    (4, "STAT"),
    (8, "STAGE"),
    (16, "OC"),
    (32, "WR"),
    (64, "RB"),
    (128, "LEAVE"),
)


def bits(v, table):
    v = int(v or 0)
    if not v:
        return "-"
    return ",".join(n for m, n in table if v & m) or ("0x%X" % v)


def soc_pct_shown(j):
    mah = int(j.get("capacity_mah") or 0)
    full = int(j.get("full_mah") or 0)
    if full <= 0:
        return max(0, min(100, int(j.get("soc_pct") or 0)))
    if mah <= 0:
        return 0
    if mah >= full:
        return 100
    p = (mah * 100 + full // 2) // full
    if p < 1:
        p = 1
    if p > 99:
        p = 99
    return p


SIGN_MA = 200
TTE_MAX = 2880


def tte_ttf_min(mah, full, pack_ma):
    """Minutes from remaining mAh and the pack current on this same line. Not JSON ttf."""
    if full <= 0:
        return 0, 0
    rem = mah if mah > 0 else 0
    miss = full - rem
    if miss < 0:
        miss = 0
    if pack_ma > SIGN_MA:
        ttf = miss * 60 // pack_ma
        if ttf < 1:
            ttf = 1
        if ttf > TTE_MAX:
            ttf = TTE_MAX
        return 0, ttf
    if pack_ma < -SIGN_MA:
        tte = rem * 60 // (-pack_ma)
        if tte < 1:
            tte = 1
        if tte > TTE_MAX:
            tte = TTE_MAX
        return tte, 0
    return 0, 0


def hm(mins):
    mins = int(mins or 0)
    if mins <= 0:
        return "-"
    return "%dh%02dm" % (mins // 60, mins % 60)


def tc(v):
    if v is None:
        return " n/a "
    try:
        return "%5.1f C" % float(v)
    except (TypeError, ValueError):
        return " n/a "


def watts(mw, signed=False):
    if mw is None:
        return " n/a "
    try:
        w = float(mw) / 1000.0
    except (TypeError, ValueError):
        return " n/a "
    return "%+.1f W" % w if signed else "%.1f W" % w


def ma_s(ma, signed=False):
    try:
        v = int(ma or 0)
    except (TypeError, ValueError):
        return "n/a"
    return "%+d mA" % v if signed else "%d mA" % v


def plug_mv(j):
    """J1/J5 voltage if the MCU put it in JSON (vusb_mv / vac_mv / vsol_mv). Else 0."""
    for k in ("vac_mv", "vusb_mv", "vsol_mv"):
        try:
            v = int(j.get(k) or 0)
        except (TypeError, ValueError):
            continue
        if v >= 4000:
            return v, k
    return 0, ""


def mw_or_vi(mw, ma, mv):
    if mw is not None:
        try:
            return int(mw)
        except (TypeError, ValueError):
            pass
    try:
        return int(ma or 0) * int(mv or 0) // 1000
    except (TypeError, ValueError):
        return 0


def rk_temps():
    """RK3588S zones, millidegC in sysfs. soc-thermal is the package."""
    out = {}
    try:
        names = os.listdir("/sys/class/thermal")
    except OSError:
        return out
    for name in names:
        if not name.startswith("thermal_zone"):
            continue
        z = os.path.join("/sys/class/thermal", name)
        try:
            typ = open(os.path.join(z, "type"), encoding="ascii").read().strip()
            raw = open(os.path.join(z, "temp"), encoding="ascii").read().strip()
            out[typ] = int(raw) / 1000.0
        except (OSError, ValueError):
            continue
    return out


def last_json(path):
    try:
        st = os.stat(path)
        n = min(st.st_size, 16384)
        with open(path, "rb") as f:
            if st.st_size > n:
                f.seek(st.st_size - n)
            data = f.read()
    except OSError:
        return None, None
    text = data.decode("ascii", "replace")
    line = ""
    for raw in text.splitlines():
        s = raw.strip()
        if s.startswith("{"):
            line = s
    if not line:
        return None, st.st_mtime
    try:
        return json.loads(line), st.st_mtime
    except json.JSONDecodeError:
        return None, st.st_mtime


def render(j, mtime):
    now = time.strftime("%H:%M:%S")
    age = time.time() - (j.get("t") or mtime or 0)
    stale = age > 3.0
    cells = j.get("cells_mv") or [0, 0, 0, 0]
    while len(cells) < 4:
        cells.append(0)
    dv = max(cells) - min(cells) if cells else 0
    temps = j.get("temps_c") or {}
    ntc1 = temps.get("ntc1")
    fault = int(j.get("fault") or 0)
    last_f = int(j.get("last_fault") or 0)
    mah = int(j.get("capacity_mah") or 0)
    full = int(j.get("full_mah") or 0)
    pack_ma = int(j.get("pack_ma") or 0)
    tte, ttf = tte_ttf_min(mah, full, pack_ma)
    pack_mw = mw_or_vi(j.get("pack_mw"), j.get("pack_ma"), j.get("pack_mv"))
    sys_mw = mw_or_vi(j.get("sys_mw"), j.get("sys_ma"), j.get("pack_mv"))
    pack_mv = int(j.get("pack_mv") or 0)
    ibat_ma = int(j.get("ibat_ma") or 0)
    iac_ma = int(j.get("iac_ma") or 0)
    sys_ma = int(j.get("sys_ma") or 0)
    bus_mw = ibat_ma * pack_mv // 1000 if pack_mv else 0  # BQ IBAT × PACK: charger onto the bus
    vin_mv, vin_k = plug_mv(j)
    plug_mw = iac_ma * vin_mv // 1000 if vin_mv else None
    rk = rk_temps()
    alarm = ""
    if fault or (ntc1 is not None and float(ntc1) >= 60):
        alarm = "\n  !!! FAULT / HOT — смотри last_fault и jsonl !!!\n"
    if stale:
        alarm += "\n  (stale %.0fs — tagos_bat / JSON не идут)\n" % age
    lines = [
        "=== TagosBook  [%s]  jsonl  (не ST-Link, UART занят tagos_bat) ===" % now,
        alarm,
        "  SOC     : %d %%   %d / %d mAh   src=%s   cc_en=%s"
        % (
            soc_pct_shown(j),
            int(j.get("capacity_mah") or 0),
            int(j.get("full_mah") or 0),
            j.get("soc_src"),
            j.get("cc_en"),
        ),
        "  Время   : до полной %s   до пустой %s" % (hm(ttf), hm(tte)),
        "  Зарядка : %s  вход=%s  CHG_STAT=%s  sc2=%s  PG/CE %s"
        % (
            CHG_STAT.get(int(j.get("chg_stat") or 0) & 7, j.get("chg_stat")),
            j.get("chg_in"),
            j.get("chg_stat"),
            "0x%02X" % int(j.get("sc2") or 0) if j.get("sc2") is not None else "?",
            "blk=%s" % bits(j.get("ce_block"), CE_BIT),
        ),
        "  Штекер  : %s  %s   (IAC зарядника; ватты только если в JSON есть VAC/vusb)"
        % (
            ma_s(iac_ma),
            watts(plug_mw) if plug_mw is not None else "Вт нет (%s нет в JSON)" % (vin_k or "VAC"),
        ),
        "  Зарядник: %s  %s   (IBAT × PACK — на шину после BQ, батарея+система)"
        % (ma_s(ibat_ma), watts(bus_mw)),
        "  Система : %s  %s   (INA226: M6 + экран + остальное с PACK)"
        % (ma_s(sys_ma), watts(sys_mw)),
        "  Батарея : %s  %s   (в ячейки; pack = ibat − sys, не сумма)"
        % (ma_s(j.get("pack_ma"), signed=True), watts(pack_mw, signed=True)),
        "  Напряж. : BAT %.3f V  PACK %.3f V   ячейки %.3f / %.3f / %.3f / %.3f V  (dV=%d mV)"
        % (
            int(j.get("bat_mv") or 0) / 1000.0,
            int(j.get("pack_mv") or 0) / 1000.0,
            cells[0] / 1000.0,
            cells[1] / 1000.0,
            cells[2] / 1000.0,
            cells[3] / 1000.0,
            dv,
        ),
        "  ------------------------------------------------------------------",
        "  NTC1 (U1/L1) : %s    NTC2 (J2) : %s    NTC3 (J3) : %s"
        % (tc(temps.get("ntc1")), tc(temps.get("ntc2")), tc(temps.get("ntc3"))),
        "  STM32 die    : %s    BQ die    : %s    J13 TS    : %s %%"
        % (tc(temps.get("stm32")), tc(temps.get("bq")), j.get("j13_ts_pct")),
        "  RK3588 SoC   : %s    GPU : %s    NPU : %s"
        % (tc(rk.get("soc-thermal")), tc(rk.get("gpu-thermal")), tc(rk.get("npu-thermal"))),
        "  ------------------------------------------------------------------",
        "  Сост.   : stage=%s sys_on=%s  SYS_STAT=%s  reason=%s"
        % (
            STAGE.get(int(j.get("stage") or 0), j.get("stage")),
            j.get("sys_on"),
            bits(j.get("sys_stat"), STAT_BIT) if j.get("sys_stat") is not None else "?",
            bits(j.get("chg_reason"), RSN_BIT),
        ),
        "  Баланс  : cell=%s  mask=0x%02X  dV=%s mV"
        % (
            j.get("bal_cell") if j.get("bal_cell") is not None else "-",
            int(j.get("bal_mask") or 0),
            j.get("bal_dv") if j.get("bal_dv") is not None else "-",
        ),
        "  Авария  : fault=%s (%s)  last_fault=%s (%s)  last_stat=%s  ota=%s/%s"
        % (
            fault,
            FAULT.get(fault, "?"),
            last_f,
            FAULT.get(last_f, "?"),
            j.get("last_sys_stat"),
            j.get("ota_slot"),
            j.get("ota_seq"),
        ),
        "  Ctrl+C выход  (1 Гц из %s)" % LOG,
    ]
    return "\n".join(x for x in lines if x != "")


def main():
    once = "--once" in sys.argv
    while True:
        j, mtime = last_json(LOG)
        if not once:
            sys.stdout.write("\033[H\033[J")
        if j:
            sys.stdout.write(render(j, mtime) + "\n")
        else:
            sys.stdout.write("нет JSON в %s (tagos_bat пишет туда с J16)\n" % LOG)
        sys.stdout.flush()
        if once:
            return 0 if j else 1
        time.sleep(1)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(0)
