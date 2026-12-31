#!/usr/bin/env python3
"""TagosBook desktop dashboard. Same JSON as mon_pwr.py, no UART, no ST-Link.

Dark GTK window. Commands go to /run/tagos-mcu.cmd (tagos_bat owns J16).

On the laptop:  /usr/local/sbin/tagos_dash.py
"""
import os
import sys
import time

os.environ.setdefault("GTK_THEME", "Adwaita:dark")

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
import mon_pwr as mon  # noqa: E402

import gi  # noqa: E402

gi.require_version("Gtk", "3.0")
gi.require_version("Gdk", "3.0")
from gi.repository import Gio, GLib, Gdk, Gtk  # noqa: E402

SOC_SRC = {0: "—", 1: "OCV", 2: "CC"}
CSS = b"""
window, window.background, decoration, decoration:backdrop {
  background-color: #1c1c20;
  background-image: none;
  color: #f0f0f2;
  font-family: Cantarell, sans-serif;
}
headerbar, headerbar:backdrop, .titlebar {
  background-color: #25252b;
  background-image: none;
  color: #f0f0f2;
  border: none;
  border-bottom: 1px solid #333338;
  box-shadow: none;
  min-height: 46px;
}
headerbar label, headerbar .title, headerbar .subtitle { color: #f0f0f2; }
headerbar button {
  color: #eee;
  background: #333338;
  background-image: none;
  border: none;
  box-shadow: none;
}
headerbar button:hover {
  background: #3f3f46;
  background-image: none;
}
.dash { background-color: #1c1c20; }
.card {
  background-color: #2a2a32;
  border-radius: 12px;
  padding: 14px 16px;
  border: 1px solid #3a3a44;
}
.card-title {
  color: #9a9aa3;
  font-size: 11px;
  letter-spacing: 0.6px;
}
.card-value {
  color: #f4f4f6;
  font-size: 20px;
  font-weight: 600;
}
.card-sub { color: #9a9aa3; font-size: 12px; }
.soc { font-size: 42px; font-weight: 700; color: #ffffff; }
.banner {
  background-color: #5c2222;
  color: #ffd6d6;
  font-weight: 600;
  border-radius: 8px;
  padding: 8px 12px;
}
.live { color: #6ee7a8; font-weight: 600; }
.stale { color: #ff8a80; font-weight: 600; }
progress, trough { min-height: 10px; border-radius: 6px; }
progressbar trough {
  background-color: #3a3a44;
  background-image: none;
  border: none;
}
progressbar progress {
  background-color: #7ab8ff;
  background-image: none;
  border: none;
}
notebook { background-color: #1c1c20; }
notebook header { background-color: #25252b; border: none; }
notebook tabs { background-color: #25252b; }
notebook tab {
  background-color: #25252b;
  background-image: none;
  color: #9a9aa3;
  padding: 8px 18px;
  border: none;
  box-shadow: none;
}
notebook tab:checked {
  background-color: #2a2a32;
  color: #f4f4f6;
}
scale trough {
  min-height: 10px;
  border-radius: 6px;
  background-color: #3a3a44;
  background-image: none;
  border: none;
}
scale highlight { background-color: #7ab8ff; background-image: none; border: none; }
scale slider {
  min-width: 14px;
  min-height: 14px;
  background-color: #d0d4e0;
  background-image: none;
  border: none;
}
.fan-warn { color: #ffb74d; font-weight: 600; }
"""

MCU_CMD = "/run/tagos-mcu.cmd"


def mcu_cmd(line):
    try:
        fd = os.open(MCU_CMD, os.O_WRONLY | os.O_NONBLOCK)
        try:
            os.write(fd, (line.strip() + "\n").encode("ascii"))
        finally:
            os.close(fd)
    except OSError:
        pass


def fan_en(j):
    return bool(int(j.get("gpio_out") or 0) & 4)


def snapshot(j, mtime):
    now = time.strftime("%H:%M:%S")
    age = time.time() - (j.get("t") or mtime or 0)
    stale = age > 3.0
    cells = list(j.get("cells_mv") or [0, 0, 0, 0])
    while len(cells) < 4:
        cells.append(0)
    cells = [int(x or 0) for x in cells[:4]]
    dv = max(cells) - min(cells) if cells else 0
    temps = j.get("temps_c") or {}
    ntc1 = temps.get("ntc1")
    fault = int(j.get("fault") or 0)
    last_f = int(j.get("last_fault") or 0)
    mah = int(j.get("capacity_mah") or 0)
    full = int(j.get("full_mah") or 0)
    pack_ma = int(j.get("pack_ma") or 0)
    tte, ttf = mon.tte_ttf_min(mah, full, pack_ma)
    pack_mw = mon.mw_or_vi(j.get("pack_mw"), j.get("pack_ma"), j.get("pack_mv"))
    sys_mw = mon.mw_or_vi(j.get("sys_mw"), j.get("sys_ma"), j.get("pack_mv"))
    pack_mv = int(j.get("pack_mv") or 0)
    ibat_ma = int(j.get("ibat_ma") or 0)
    iac_ma = int(j.get("iac_ma") or 0)
    sys_ma = int(j.get("sys_ma") or 0)
    bus_mw = ibat_ma * pack_mv // 1000 if pack_mv else 0
    vin_mv, vin_k = mon.plug_mv(j)
    plug_mw = iac_ma * vin_mv // 1000 if vin_mv else None
    rk = mon.rk_temps()
    chg = mon.CHG_STAT.get(int(j.get("chg_stat") or 0) & 7, j.get("chg_stat"))
    banner = ""
    if fault or (ntc1 is not None and float(ntc1) >= 60):
        banner = "FAULT / жарко — last_fault %s" % mon.FAULT.get(last_f, last_f)
    if stale:
        banner = (("stale %.0f с — tagos_bat / JSON не идут" % age) if not banner else banner + " · stale")
    pwm = int(j.get("fan_pwm") or 0)
    return {
        "now": now,
        "stale": stale,
        "banner": banner,
        "soc": mon.soc_pct_shown(j),
        "mah": mah,
        "full": full,
        "src": SOC_SRC.get(int(j.get("soc_src") or 0), str(j.get("soc_src"))),
        "ttf": mon.hm(ttf),
        "tte": mon.hm(tte),
        "chg": "%s" % chg,
        "chg_in": str(j.get("chg_in") or "—").upper(),
        "plug_i": mon.ma_s(iac_ma),
        "plug_w": mon.watts(plug_mw).strip() if plug_mw is not None else "Вт нет",
        "bus_i": mon.ma_s(ibat_ma),
        "bus_w": mon.watts(bus_mw).strip(),
        "sys_i": mon.ma_s(sys_ma),
        "sys_w": mon.watts(sys_mw).strip(),
        "bat_i": mon.ma_s(j.get("pack_ma"), signed=True),
        "bat_w": mon.watts(pack_mw, signed=True).strip(),
        "bat_v": "%.3f V" % (int(j.get("bat_mv") or 0) / 1000.0),
        "pack_v": "%.3f V" % (pack_mv / 1000.0),
        "cells": cells,
        "dv": dv,
        "ntc1": mon.tc(temps.get("ntc1")).strip(),
        "ntc2": mon.tc(temps.get("ntc2")).strip(),
        "ntc3": mon.tc(temps.get("ntc3")).strip(),
        "stm32": mon.tc(temps.get("stm32")).strip(),
        "bq": mon.tc(temps.get("bq")).strip(),
        "rk_soc": mon.tc(rk.get("soc-thermal")).strip(),
        "rk_gpu": mon.tc(rk.get("gpu-thermal")).strip(),
        "rk_npu": mon.tc(rk.get("npu-thermal")).strip(),
        "fan": "вкл" if fan_en(j) else "выкл",
        "pwm": pwm,
        "pwm2": int(j.get("fan2_pwm") if j.get("fan2_pwm") is not None else pwm),
        "fan1_mode": int(j.get("fan1_mode") or 0),
        "fan2_mode": int(j.get("fan2_mode") or 0),
        "m6_c": j.get("m6_c"),
        "fan_safe": int(j.get("fan_safe") or 0),
        "fw": j.get("fw"),
        "stage": mon.STAGE.get(int(j.get("stage") or 0), j.get("stage")),
        "sys_on": j.get("sys_on"),
        "sys_stat": mon.bits(j.get("sys_stat"), mon.STAT_BIT) if j.get("sys_stat") is not None else "?",
        "bal": "cell %s  dV %s мВ" % (j.get("bal_cell") if j.get("bal_cell") is not None else "-", j.get("bal_dv") if j.get("bal_dv") is not None else "-"),
        "fault": "%s (%s)" % (fault, mon.FAULT.get(fault, "?")),
        "last_fault": "%s (%s)" % (last_f, mon.FAULT.get(last_f, "?")),
        "ota": "%s / %s" % (j.get("ota_slot"), j.get("ota_seq")),
        "vin_k": vin_k,
    }


def lbl(css, text=""):
    w = Gtk.Label(label=text, xalign=0)
    w.get_style_context().add_class(css)
    return w


def card(title):
    box = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=4)
    box.get_style_context().add_class("card")
    t = lbl("card-title", title.upper())
    v = lbl("card-value", "—")
    s = lbl("card-sub", "")
    v.set_line_wrap(True)
    box.pack_start(t, False, False, 0)
    box.pack_start(v, False, False, 0)
    box.pack_start(s, False, False, 0)
    return box, v, s


def row_of(widgets):
    r = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=10)
    for w in widgets:
        r.pack_start(w, True, True, 0)
    return r


class Dash(Gtk.ApplicationWindow):
    def __init__(self, app):
        Gtk.ApplicationWindow.__init__(self, application=app, title="TagosBook")
        self._syncing = True
        self._fan_inited = False
        self.set_default_size(960, -1)
        self.set_icon_name("battery-level-80-charging-symbolic")
        hb = Gtk.HeaderBar()
        hb.set_show_close_button(True)
        hb.set_title("TagosBook")
        hb.set_subtitle("питание · кулеры")
        self.set_titlebar(hb)
        self.live = Gtk.Label(label="…")
        self.live.set_margin_end(10)
        hb.pack_end(self.live)

        root = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=10)
        root.set_margin_top(14)
        root.set_margin_bottom(14)
        root.set_margin_start(16)
        root.set_margin_end(16)
        root.get_style_context().add_class("dash")

        self.banner = Gtk.Label(label="", xalign=0)
        self.banner.get_style_context().add_class("banner")
        self.banner.set_no_show_all(True)
        root.pack_start(self.banner, False, False, 0)

        soc = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=6)
        soc.get_style_context().add_class("card")
        top = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=16)
        self.soc_pct = Gtk.Label(label="— %")
        self.soc_pct.get_style_context().add_class("soc")
        self.soc_pct.set_xalign(0)
        right = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=2)
        self.soc_mah = lbl("card-value", "")
        self.soc_time = lbl("card-sub", "")
        right.pack_start(self.soc_mah, False, False, 0)
        right.pack_start(self.soc_time, False, False, 0)
        top.pack_start(self.soc_pct, False, False, 0)
        top.pack_start(right, True, True, 0)
        self.soc_bar = Gtk.ProgressBar()
        self.soc_bar.set_show_text(False)
        soc.pack_start(top, False, False, 0)
        soc.pack_start(self.soc_bar, False, False, 0)
        root.pack_start(soc, False, False, 0)

        self.chg, self.chg_v, self.chg_s = card("Зарядка")
        self.plug, self.plug_v, self.plug_s = card("Штекер")
        self.bus, self.bus_v, self.bus_s = card("Зарядник")
        self.sys, self.sys_v, self.sys_s = card("Система")
        self.bat, self.bat_v, self.bat_s = card("Батарея")
        root.pack_start(row_of([self.chg, self.plug, self.bus, self.sys, self.bat]), False, False, 0)

        self.volt, self.volt_v, self.volt_s = card("Напряжение")
        cells_box = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=4)
        cells_box.get_style_context().add_class("card")
        cells_box.pack_start(lbl("card-title", "ЯЧЕЙКИ"), False, False, 0)
        self.cell_v = []
        self.cell_b = []
        grid = Gtk.Grid()
        grid.set_column_homogeneous(True)
        grid.set_column_spacing(12)
        grid.set_row_spacing(4)
        for i in range(4):
            t = lbl("card-sub", "C%d" % (i + 1))
            v = lbl("card-value", "—")
            b = Gtk.ProgressBar()
            self.cell_v.append(v)
            self.cell_b.append(b)
            grid.attach(t, i, 0, 1, 1)
            grid.attach(v, i, 1, 1, 1)
            grid.attach(b, i, 2, 1, 1)
        cells_box.pack_start(grid, False, False, 0)
        root.pack_start(row_of([self.volt, cells_box]), False, False, 0)

        self.ntc, self.ntc_v, self.ntc_s = card("NTC / MCU")
        self.rk, self.rk_v, self.rk_s = card("RK3588")
        self.fan, self.fan_v, self.fan_s = card("Вентилятор")
        root.pack_start(row_of([self.ntc, self.rk, self.fan]), False, False, 0)

        self.mcu, self.mcu_v, self.mcu_s = card("MCU")
        root.pack_start(self.mcu, False, False, 0)

        nb = Gtk.Notebook()
        nb.set_show_border(False)
        nb.append_page(root, Gtk.Label(label="Питание"))
        nb.append_page(self._make_fans(), Gtk.Label(label="Кулеры"))
        self.add(nb)
        self._syncing = False
        self.tick()
        GLib.timeout_add(1000, self.tick)

    def _make_fans(self):
        box = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=10)
        box.set_margin_top(14)
        box.set_margin_bottom(14)
        box.set_margin_start(16)
        box.set_margin_end(16)
        box.get_style_context().add_class("dash")
        self.fan_note = lbl("card-sub", "Auto — кривая. Ручной держится. Жёстко 80/60 °C временно 100 %.")
        box.pack_start(self.fan_note, False, False, 0)
        self.fc = {}
        row = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=10)
        row.pack_start(self._fan_card(1, "J7 · M6", "от SoC Linux"), True, True, 0)
        row.pack_start(self._fan_card(2, "J18 · силовая", "от NTC платы"), True, True, 0)
        box.pack_start(row, False, False, 0)
        return box

    def _fan_card(self, which, title, sub):
        card = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=8)
        card.get_style_context().add_class("card")
        card.pack_start(lbl("card-title", title.upper()), False, False, 0)
        pwm = lbl("card-value", "—")
        temp = lbl("card-sub", sub)
        warn = lbl("fan-warn", "")
        warn.set_no_show_all(True)
        auto_row = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=8)
        auto_row.pack_start(lbl("card-sub", "Auto"), False, False, 0)
        sw = Gtk.Switch()
        sw.set_active(True)
        auto_row.pack_end(sw, False, False, 0)
        bar = Gtk.ProgressBar()
        bar.set_show_text(False)
        bar.set_fraction(0.0)
        sc = Gtk.Scale.new_with_range(Gtk.Orientation.HORIZONTAL, 0, 100, 1)
        sc.set_digits(0)
        sc.set_value_pos(Gtk.PositionType.RIGHT)
        sc.set_draw_value(True)
        card.pack_start(pwm, False, False, 0)
        card.pack_start(bar, False, False, 0)
        card.pack_start(temp, False, False, 0)
        card.pack_start(warn, False, False, 0)
        card.pack_start(auto_row, False, False, 0)
        card.pack_start(sc, False, False, 0)
        sw.connect("notify::active", lambda *_: self._on_auto(which))
        sc.connect("change-value", lambda _w, _scroll, value: self._on_user_scale(which, value))
        sc.connect("button-release-event", lambda _w, _e: self._commit_fan(which) or False)
        self.fc[which] = {"sw": sw, "sc": sc, "bar": bar, "pwm": pwm, "temp": temp, "warn": warn, "deb": 0}
        return card

    def _on_auto(self, which):
        if self._syncing:
            return
        sw = self.fc[which]["sw"]
        sc = self.fc[which]["sc"]
        if sw.get_active():
            mcu_cmd("FAN%d auto" % which)
        else:
            mcu_cmd("FAN%d %d" % (which, int(sc.get_value())))

    def _on_user_scale(self, which, value):
        if self._syncing:
            return False
        sw = self.fc[which]["sw"]
        if sw.get_active():
            self._syncing = True
            try:
                sw.set_active(False)
            finally:
                self._syncing = False
        sid = self.fc[which].get("deb") or 0
        if sid:
            GLib.source_remove(sid)
        self.fc[which]["deb"] = GLib.timeout_add(60, lambda: self._commit_fan(which) or False)
        return False

    def _commit_fan(self, which):
        self.fc[which]["deb"] = 0
        if self._syncing:
            return False
        sw = self.fc[which]["sw"]
        val = int(self.fc[which]["sc"].get_value())
        if sw.get_active():
            self._syncing = True
            try:
                sw.set_active(False)
            finally:
                self._syncing = False
        mcu_cmd("FAN%d %d" % (which, val))
        return False

    def tick(self):
        j, mtime = mon.last_json(mon.LOG)
        if not j:
            self.live.set_text("нет JSON")
            self.live.get_style_context().remove_class("live")
            self.live.get_style_context().add_class("stale")
            self.banner.set_text("нет JSON в %s" % mon.LOG)
            self.banner.show()
            return True
        s = snapshot(j, mtime)
        self.live.set_text(("live  " if not s["stale"] else "stale  ") + s["now"])
        self.live.get_style_context().remove_class("live")
        self.live.get_style_context().remove_class("stale")
        self.live.get_style_context().add_class("stale" if s["stale"] else "live")
        if s["banner"]:
            self.banner.set_text(s["banner"])
            self.banner.show()
        else:
            self.banner.hide()
        self.soc_pct.set_text("%d %%" % s["soc"])
        self.soc_mah.set_text("%d / %d мА·ч   src %s" % (s["mah"], s["full"], s["src"]))
        self.soc_time.set_text("до полной %s    до пустой %s" % (s["ttf"], s["tte"]))
        self.soc_bar.set_fraction(max(0.0, min(1.0, s["soc"] / 100.0)))
        self.chg_v.set_text(s["chg"])
        self.chg_s.set_text("вход %s" % s["chg_in"])
        self.plug_v.set_text(s["plug_i"])
        self.plug_s.set_text(s["plug_w"])
        self.bus_v.set_text(s["bus_i"])
        self.bus_s.set_text(s["bus_w"] + "  IBAT×PACK")
        self.sys_v.set_text(s["sys_i"])
        self.sys_s.set_text(s["sys_w"] + "  INA226")
        self.bat_v.set_text(s["bat_i"])
        self.bat_s.set_text(s["bat_w"] + "  ячейки")
        self.volt_v.set_text("BAT  %s" % s["bat_v"])
        self.volt_s.set_text("PACK %s   dV %d мВ" % (s["pack_v"], s["dv"]))
        for i, mv in enumerate(s["cells"]):
            self.cell_v[i].set_text("%.3f V" % (mv / 1000.0))
            self.cell_b[i].set_fraction(max(0.0, min(1.0, (mv - 3000) / 1200.0)))
        self.ntc_v.set_text("U1 %s" % s["ntc1"])
        self.ntc_s.set_text("J2 %s   J3 %s   STM32 %s   BQ %s" % (s["ntc2"], s["ntc3"], s["stm32"], s["bq"]))
        self.rk_v.set_text("SoC %s" % s["rk_soc"])
        self.rk_s.set_text("GPU %s   NPU %s" % (s["rk_gpu"], s["rk_npu"]))
        self.fan_v.set_text("FAN5V %s" % s["fan"])
        self.fan_s.set_text("J7 %s %%   J18 %s %%" % (s["pwm"], s["pwm2"]))
        self._fans_tick(s)
        self.mcu_v.set_text("stage %s   sys_on %s   SYS_STAT %s" % (s["stage"], s["sys_on"], s["sys_stat"]))
        self.mcu_s.set_text("OTA %s   баланс %s   fault %s   last %s" % (s["ota"], s["bal"], s["fault"], s["last_fault"]))
        return True

    def _fans_tick(self, s):
        if not getattr(self, "fc", None):
            return
        m6 = s.get("m6_c")
        m6s = "—" if m6 is None else ("%s °C" % m6)
        ntc = s.get("ntc1", "—")
        temps = {1: "SoC %s" % m6s, 2: "NTC %s" % ntc}
        pwms = {1: s["pwm"], 2: s["pwm2"]}
        modes = {1: s["fan1_mode"], 2: s["fan2_mode"]}
        self._syncing = True
        try:
            for which, w in self.fc.items():
                pct = int(pwms[which] or 0)
                mode = int(modes[which] or 0)
                auto = mode == 0
                w["pwm"].set_text("%s %%" % pct)
                w["bar"].set_fraction(max(0.0, min(1.0, pct / 100.0)))
                hint = temps[which]
                if auto and pct == 0 and which == 2:
                    hint += "  ·  тяни полоску — ручной"
                w["temp"].set_text(hint)
                if not self._fan_inited:
                    if w["sw"].get_active() != auto:
                        w["sw"].set_active(auto)
                    want = pct if auto else (0 if mode >= 101 else mode)
                    if int(w["sc"].get_value()) != int(want):
                        w["sc"].set_value(want)
                bit = 1 if which == 1 else 2
                if s["fan_safe"] & bit:
                    w["warn"].set_text("жёстко — временно 100 %")
                    w["warn"].show()
                else:
                    w["warn"].hide()
            note = "fw %s" % (s["fw"] if s["fw"] is not None else "—")
            if s["stale"]:
                note += " · нет JSON"
            self.fan_note.set_text(note + "  ·  Auto кривая, ручной держится, 80/60 °C = 100 %")
            self._fan_inited = True
        finally:
            self._syncing = False


class App(Gtk.Application):
    def __init__(self):
        Gtk.Application.__init__(self, application_id="labs.tagos.dash")
        self.win = None

    def do_startup(self):
        Gtk.Application.do_startup(self)
        provider = Gtk.CssProvider()
        provider.load_from_data(CSS)
        Gtk.StyleContext.add_provider_for_screen(
            Gdk.Screen.get_default(),
            provider,
            Gtk.STYLE_PROVIDER_PRIORITY_APPLICATION,
        )
        settings = Gtk.Settings.get_default()
        if settings is not None:
            settings.set_property("gtk-application-prefer-dark-theme", True)
        act = Gio.SimpleAction.new("front", None)
        act.connect("activate", lambda *_: self._front())
        self.add_action(act)

    def _on_focus_out(self, *_):
        if self.win is not None:
            self.win.set_keep_above(False)
        return False

    def _arm_focus_out(self):
        if self.win is not None:
            self.win.connect("focus-out-event", self._on_focus_out)
        return False

    def _front(self):
        # New xdg-toplevel map is what Mutter will actually focus over a
        # fullscreen app. present() on a buried window only makes a banner.
        if self.win is not None:
            old = self.win
            self.win = None
            old.destroy()
        self.win = Dash(self)
        self.win.set_focus_on_map(True)
        self.win.set_keep_above(True)
        self.win.show_all()
        self.win.present()
        GLib.timeout_add(600, self._arm_focus_out)

    def do_activate(self):
        self._front()


def main():
    GLib.set_prgname("tagosbook")
    return App().run(sys.argv)


if __name__ == "__main__":
    sys.exit(main())
