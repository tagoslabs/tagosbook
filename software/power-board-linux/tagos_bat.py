#!/usr/bin/env python3
"""Read J16 JSON (MCU v43+) and feed kernel BAT0/AC for UPower/GNOME.

Also appends every MCU JSON line to /var/log/tagos-pwr.jsonl (black box:
TTF/charge chain while Linux is up). Survives a SYS_EN drop if the last
fsync landed; rotate at 2 MiB.

Opens /dev/ttyS6. host_update.py runs `systemctl stop tagos_bat` before OTA
and starts it again after. Unbinds simple-vin (VIN ADC is always "mains online"
from PACK_P).

GNOME Power Off / halt: SIGTERM here is still while ttyS6 lives. Send POWEROFF
so MCU drops SYS_EN / AUD_EN (J24 kbd+touch) / FAN5V. OTA stop and reboot do
not: no /run/systemd/shutdown/scheduled MODE=poweroff|halt. Late
systemd-shutdown hook is a fallback; Rockchip often gates UART before it runs.
"""
import json, os, pwd, select, signal, stat, subprocess, sys, termios, time

PORT = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyS6"
OUT = "/run/tagos-bat"
FEED = "/sys/devices/platform/tagos-psy/feed"
UNBIND = "/sys/bus/platform/drivers/simple-adc-power/unbind"
VIN = "/sys/bus/platform/drivers/simple-adc-power/simple-vin"
KO = "/lib/modules/%s/extra/tagos_psy.ko" % os.uname().release
LOG = "/var/log/tagos-pwr.jsonl"
LOG_MAX = 16 * 1024 * 1024
DASH = "/usr/local/sbin/tagos_dash.py"
DASH_USER = "pi"
SER_FD = None
POFF_SEC = 8
CMD_FIFO = "/run/tagos-mcu.cmd"
FAN_SAVE = "/var/lib/tagos/fans"
SOC_TEMP = "/sys/class/thermal/thermal_zone0/temp"


def jobs_halt():
    """GNOME Power Off is immediate: no scheduled file, but poweroff.target is a job."""
    try:
        out = subprocess.check_output(
            ["systemctl", "list-jobs", "--plain", "--no-legend", "--no-pager"],
            stderr=subprocess.DEVNULL,
            timeout=1.5,
        ).decode("ascii", "replace")
    except (subprocess.SubprocessError, OSError):
        return False
    if "reboot.target" in out or "kexec.target" in out:
        return False
    return "poweroff.target" in out or "halt.target" in out


def scheduled_halt():
    """True only for GNOME/systemd poweroff|halt, not reboot and not OTA stop."""
    if jobs_halt():
        return True
    try:
        with open("/run/systemd/shutdown/scheduled") as f:
            body = f.read()
    except OSError:
        return False
    for line in body.splitlines():
        if line.startswith("MODE="):
            return line.split("=", 1)[1].strip() in ("poweroff", "halt")
    return False


def tell_mcu_poweroff(fd, sec=POFF_SEC):
    if fd is None or not scheduled_halt():
        return
    try:
        os.write(fd, ("POWEROFF %d\n" % sec).encode("ascii"))
        termios.tcdrain(fd)
    except OSError:
        pass


def on_stop(signum, frame):
    tell_mcu_poweroff(SER_FD)
    sys.exit(0)


def open_serial(path):
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    t = termios.tcgetattr(fd)
    t[0] = t[1] = t[3] = 0
    t[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    t[4] = t[5] = termios.B115200
    t[6][termios.VMIN] = 0
    t[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, t)
    return fd


def unbind_simple_vin():
    if os.path.exists(VIN):
        try:
            with open(UNBIND, "w") as f:
                f.write("simple-vin")
        except OSError:
            pass


def ensure_psy():
    unbind_simple_vin()
    if os.path.exists(FEED):
        return FEED
    subprocess.call(["modprobe", "tagos_psy"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    t0 = time.time()
    while time.time() - t0 < 2.0:
        if os.path.exists(FEED):
            return FEED
        time.sleep(0.05)
    if os.path.isfile(KO):
        subprocess.call(["insmod", KO], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    t0 = time.time()
    while time.time() - t0 < 2.0:
        if os.path.exists(FEED):
            return FEED
        time.sleep(0.05)
    return FEED if os.path.exists(FEED) else None


def soc_pct_shown(mah, full, json_pct):
    """Same as MCU v47+: nearest 1..99, 0 empty, 100 only rem>=full."""
    if full <= 0:
        return max(0, min(100, int(json_pct or 0)))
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
I_DIV = 30  # ~30 s at 1 Hz JSON; same current as coulomb / firmware SOC_I_DIV
TTE_MAX = 2880
TIME_BUCKET = 6  # GNOME shows 0.1 h; notify when the bucket moves


def i_ewma(prev, q, ma):
    """Return (i_ma, i_q). Seed on real current; q-format so integer EWMA does not freeze."""
    ma = int(ma)
    if prev is None:
        if abs(ma) <= SIGN_MA:
            return None, None
        return ma, ma * I_DIV
    q = q + ma - q // I_DIV
    return q // I_DIV, q


def tte_ttf_min(mah, full, i_ma):
    """Minutes from remaining mAh and filtered pack current. Not watts, not JSON ttf."""
    if full <= 0:
        return 0, 0
    rem = mah if mah > 0 else 0
    miss = full - rem
    if miss < 0:
        miss = 0
    if i_ma > SIGN_MA:
        ttf = miss * 60 // i_ma
        if ttf < 1:
            ttf = 1
        if ttf > TTE_MAX:
            ttf = TTE_MAX
        return 0, ttf
    if i_ma < -SIGN_MA:
        tte = rem * 60 // (-i_ma)
        if tte < 1:
            tte = 1
        if tte > TTE_MAX:
            tte = TTE_MAX
        return tte, 0
    return 0, 0


def adapter_on(chg_in, iac_ma):
    """J1/J5 selected, or measured input current. Not pack_ma: a weak brick can
    net-discharge the pack while still charging (sys > IBAT)."""
    if chg_in in ("j1", "j5"):
        return True
    return iac_ma > SIGN_MA


def status_word(pack_ma, cap, plugged):
    if cap >= 99 and pack_ma > -SIGN_MA:
        return "full"
    if plugged:
        return "charging"
    if pack_ma < -SIGN_MA:
        return "discharging"
    return "not-charging"


def write_feed(path, line):
    with open(path, "w") as f:
        f.write(line)


def _pi_gdbus(pw, runtime, args):
    """gdbus as pi on the GNOME session bus. Root cannot talk to that socket."""
    env = {
        "HOME": pw.pw_dir,
        "USER": pw.pw_name,
        "LOGNAME": pw.pw_name,
        "PATH": "/usr/bin:/bin",
        "XDG_RUNTIME_DIR": runtime,
        "DBUS_SESSION_BUS_ADDRESS": "unix:path=" + os.path.join(runtime, "bus"),
        "LANG": "C",
    }
    uid, gid = pw.pw_uid, pw.pw_gid

    def demote():
        os.initgroups(pw.pw_name, gid)
        os.setgid(gid)
        os.setuid(uid)

    p = subprocess.Popen(
        ["gdbus", "call", "--session"] + args,
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.DEVNULL,
        preexec_fn=demote,
    )
    out, _ = p.communicate()
    return p.returncode, (out or b"").decode("ascii", "replace")


def open_dash():
    """Short press while ON: raise TagosBook as the GNOME user. 4 s hold is MCU off."""
    try:
        pw = pwd.getpwnam(DASH_USER)
    except KeyError:
        return
    runtime = "/run/user/%d" % pw.pw_uid
    bus = os.path.join(runtime, "bus")
    wayland = None
    try:
        names = os.listdir(runtime)
    except OSError:
        return
    for name in names:
        if name.startswith("wayland-") and not name.endswith(".lock"):
            wayland = name
            break
    if not os.path.exists(bus) or not wayland or not os.path.isfile(DASH):
        return
    rc, out = _pi_gdbus(
        pw,
        runtime,
        [
            "--dest",
            "org.freedesktop.DBus",
            "--object-path",
            "/org/freedesktop/DBus",
            "--method",
            "org.freedesktop.DBus.NameHasOwner",
            "labs.tagos.dash",
        ],
    )
    if rc == 0 and "true" in out.lower():
        _pi_gdbus(
            pw,
            runtime,
            [
                "--dest",
                "labs.tagos.dash",
                "--object-path",
                "/labs/tagos/dash",
                "--method",
                "org.gtk.Application.Activate",
                "@a{sv} {}",
            ],
        )
        return
    env = {
        "HOME": pw.pw_dir,
        "USER": pw.pw_name,
        "LOGNAME": pw.pw_name,
        "PATH": "/usr/local/sbin:/usr/local/bin:/usr/bin:/bin",
        "XDG_RUNTIME_DIR": runtime,
        "XDG_SESSION_TYPE": "wayland",
        "DBUS_SESSION_BUS_ADDRESS": "unix:path=" + bus,
        "WAYLAND_DISPLAY": wayland,
        "GDK_BACKEND": "wayland",
        "GTK_THEME": "Adwaita:dark",
        "LANG": os.environ.get("LANG", "C.UTF-8"),
    }
    uid, gid = pw.pw_uid, pw.pw_gid

    def demote():
        os.initgroups(pw.pw_name, gid)
        os.setgid(gid)
        os.setuid(uid)

    subprocess.Popen(
        [sys.executable, DASH],
        env=env,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        start_new_session=True,
        preexec_fn=demote,
    )


def ensure_cmd_fifo():
    try:
        os.makedirs("/run", exist_ok=True)
        if os.path.exists(CMD_FIFO) and not stat.S_ISFIFO(os.stat(CMD_FIFO).st_mode):
            os.remove(CMD_FIFO)
        if not os.path.exists(CMD_FIFO):
            os.mkfifo(CMD_FIFO, 0o666)
        os.chmod(CMD_FIFO, 0o666)
    except OSError:
        pass


def mcu_line_ok(s):
    parts = s.strip().split()
    if not parts:
        return False
    if parts[0] == "PING" and len(parts) == 1:
        return True
    if parts[0] not in ("FAN", "FAN1", "FAN2", "M6T") or len(parts) != 2:
        return False
    arg = parts[1]
    if parts[0] != "M6T" and arg == "auto":
        return True
    if not arg.isdigit():
        return False
    v = int(arg)
    if parts[0] == "M6T":
        return 0 <= v <= 1500
    return 0 <= v <= 100


def save_fan_cmd(s):
    parts = s.strip().split()
    if not parts or parts[0] not in ("FAN", "FAN1", "FAN2") or len(parts) != 2:
        return
    cur = {"FAN1": "auto", "FAN2": "auto"}
    try:
        with open(FAN_SAVE) as f:
            for line in f:
                p = line.split()
                if len(p) == 2 and p[0] in cur:
                    cur[p[0]] = p[1]
    except OSError:
        pass
    if parts[0] == "FAN":
        cur["FAN1"] = cur["FAN2"] = parts[1]
    else:
        cur[parts[0]] = parts[1]
    try:
        os.makedirs("/var/lib/tagos", exist_ok=True)
        tmp = FAN_SAVE + ".tmp"
        with open(tmp, "w") as f:
            f.write("FAN1 %s\nFAN2 %s\n" % (cur["FAN1"], cur["FAN2"]))
        os.replace(tmp, FAN_SAVE)
    except OSError:
        pass


def restore_fans(fd):
    try:
        with open(FAN_SAVE) as f:
            lines = f.readlines()
    except OSError:
        return
    for line in lines:
        s = line.strip()
        if mcu_line_ok(s):
            try:
                os.write(fd, (s + "\n").encode("ascii"))
            except OSError:
                return


def send_m6t(fd):
    try:
        raw = int(open(SOC_TEMP).read())
    except (OSError, ValueError):
        return
    c10 = raw // 100
    if c10 < 0:
        c10 = 0
    if c10 > 1500:
        c10 = 1500
    try:
        os.write(fd, ("M6T %d\n" % c10).encode("ascii"))
    except OSError:
        pass


def log_mcu(j):
    if "pong" in j or "update" in j or "dump" in j:
        return
    try:
        if os.path.exists(LOG) and os.path.getsize(LOG) > LOG_MAX:
            os.replace(LOG, LOG + ".1")
        rec = dict(j)
        rec["t"] = time.time()
        line = json.dumps(rec, separators=(",", ":")) + "\n"
        fd = os.open(LOG, os.O_WRONLY | os.O_CREAT | os.O_APPEND, 0o644)
        try:
            os.write(fd, line.encode("ascii", "replace"))
            os.fsync(fd)
        finally:
            os.close(fd)
    except OSError:
        pass


def main():
    global SER_FD
    os.makedirs(OUT, exist_ok=True)
    ensure_cmd_fifo()
    feed = ensure_psy()
    fd = open_serial(PORT)
    SER_FD = fd
    try:
        cmd_fd = os.open(CMD_FIFO, os.O_RDWR | os.O_NONBLOCK)
    except OSError:
        cmd_fd = None
    restore_fans(fd)
    signal.signal(signal.SIGTERM, on_stop)
    signal.signal(signal.SIGINT, on_stop)
    buf = b""
    cmdbuf = b""
    last = None
    last_m6t = 0.0
    i_ma = None
    i_q = None
    while True:
        now = time.time()
        if now - last_m6t >= 1.0:
            send_m6t(fd)
            last_m6t = now
        fds = [fd]
        if cmd_fd is not None:
            fds.append(cmd_fd)
        r, _, _ = select.select(fds, [], [], 1.0)
        if cmd_fd is not None and cmd_fd in r:
            try:
                chunk = os.read(cmd_fd, 256)
            except OSError:
                chunk = b""
            if chunk:
                cmdbuf += chunk
                while b"\n" in cmdbuf:
                    raw, cmdbuf = cmdbuf.split(b"\n", 1)
                    s = raw.replace(b"\r", b"").decode("ascii", "replace").strip()
                    if mcu_line_ok(s):
                        save_fan_cmd(s)
                        try:
                            os.write(fd, (s + "\n").encode("ascii"))
                        except OSError:
                            pass
        if fd not in r:
            continue
        try:
            chunk = os.read(fd, 512)
        except OSError:
            time.sleep(0.2)
            continue
        if not chunk:
            continue
        buf += chunk
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            line = line.replace(b"\r", b"").decode("ascii", "replace").strip()
            if not line.startswith("{"):
                continue
            try:
                j = json.loads(line)
            except json.JSONDecodeError:
                continue
            if "soc_pct" not in j:
                continue
            log_mcu(j)
            # Short while ON: dashboard. 4 s hold is MCU SYS_EN off. GNOME menu = clean poweroff.
            if int(j.get("btn_event") or 0) == 1:
                open_dash()
            pack_ma = int(j.get("pack_ma") or 0)
            mah = int(j.get("capacity_mah") or 0)
            full = int(j.get("full_mah") or 30000)
            cap = soc_pct_shown(mah, full, j.get("soc_pct"))
            bat_mv = int(j.get("bat_mv") or 0)
            i_ma, i_q = i_ewma(i_ma, i_q, pack_ma)
            tte, ttf = tte_ttf_min(mah, full, i_ma or 0)
            iac_ma = int(j.get("iac_ma") or 0)
            plugged = adapter_on(str(j.get("chg_in") or ""), iac_ma)
            ac = 1 if plugged else 0
            st = status_word(pack_ma, cap, plugged)
            # UPower time = (charge_full-now)/current. Feed the same I used in tte_ttf_min.
            key = (cap, tte // TIME_BUCKET, ttf // TIME_BUCKET, st, ac, full)
            if key == last:
                continue
            last = key
            body = (
                "POWER_SUPPLY_NAME=BAT0\n"
                "POWER_SUPPLY_STATUS=%s\n"
                "POWER_SUPPLY_CAPACITY=%d\n"
                "POWER_SUPPLY_VOLTAGE_NOW=%d\n"
                "POWER_SUPPLY_CURRENT_NOW=%d\n"
                "POWER_SUPPLY_CHARGE_FULL=%d\n"
                "POWER_SUPPLY_CHARGE_NOW=%d\n"
                "POWER_SUPPLY_TIME_TO_EMPTY_NOW=%d\n"
                "POWER_SUPPLY_TIME_TO_FULL_NOW=%d\n"
                "POWER_SUPPLY_PRESENT=1\n"
                % (
                    st.capitalize() if st != "not-charging" else "Not charging",
                    cap,
                    bat_mv * 1000,
                    (i_ma or 0) * 1000,
                    full * 1000,
                    mah * 1000,
                    tte * 60,
                    ttf * 60,
                )
            )
            path = os.path.join(OUT, "uevent")
            tmp = path + ".tmp"
            with open(tmp, "w") as f:
                f.write(body)
            os.replace(tmp, path)
            if feed:
                try:
                    write_feed(
                        feed,
                        "%d %d %d %d %d %d %d %s %d\n"
                        % (cap, mah, full, bat_mv, i_ma or 0, tte, ttf, st, ac),
                    )
                except OSError:
                    feed = ensure_psy()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(0)
