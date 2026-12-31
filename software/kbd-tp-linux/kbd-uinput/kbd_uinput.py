#!/usr/bin/env python3
# TagosBook: kbd-tp-v2 keyboard (STM32G0B1, I2C slave 0x3C on M6 i2c-8) -> /dev/uinput virtual keyboard.
# Runtime only: no DT/boot changes. Pure Python 3 stdlib (no evdev). Run as root:
#   python3 /opt/kbd-uinput/kbd_uinput.py          (or: systemctl start kbd-uinput)
# Protocol: firmware kbd-i2c/main.c (REG_SIZE=0x18 snapshot, XOR checksum). Polling only (EC_IRQ not used).
import os, sys, json, time, struct, ctypes, fcntl, signal, argparse

BUS, ADDR = 8, 0x3C
REG_SIZE = 0x18
KEY_COUNT = 105
BITMAP_BYTES = 14
FLAG_FN, FLAG_GHOST, FLAG_PAD = 0x01, 0x02, 0x04
FN_INDEX = 66
POLL_HZ = 200
LOSS_AFTER = 25          # consecutive bad reads (~125 ms at 200 Hz) before "release all"
RETRY_SLEEP = 0.5        # poll period while the device is lost
HERE = os.path.dirname(os.path.abspath(__file__))

# firmware key name (keymap.json) -> Linux KEY_* name
FW_TO_LINUX = {
    "KEYPAD_0": "KEY_KP0",
    "KEYPAD_1": "KEY_KP1",
    "KEYPAD_2": "KEY_KP2",
    "KEYPAD_3": "KEY_KP3",
    "KEYPAD_4": "KEY_KP4",
    "KEYPAD_5": "KEY_KP5",
    "KEYPAD_6": "KEY_KP6",
    "KEYPAD_7": "KEY_KP7",
    "KEYPAD_8": "KEY_KP8",
    "KEYPAD_9": "KEY_KP9",
    "KEYPAD_ASTERIX": "KEY_KPASTERISK",
    "KEYPAD_ENTER": "KEY_KPENTER",
    "KEYPAD_MINUS": "KEY_KPMINUS",
    "KEYPAD_PERIOD": "KEY_KPDOT",
    "KEYPAD_PLUS": "KEY_KPPLUS",
    "KEYPAD_SLASH": "KEY_KPSLASH",
    "KEY_0": "KEY_0",
    "KEY_1": "KEY_1",
    "KEY_2": "KEY_2",
    "KEY_3": "KEY_3",
    "KEY_4": "KEY_4",
    "KEY_5": "KEY_5",
    "KEY_6": "KEY_6",
    "KEY_7": "KEY_7",
    "KEY_8": "KEY_8",
    "KEY_9": "KEY_9",
    "KEY_A": "KEY_A",
    "KEY_B": "KEY_B",
    "KEY_BACKSLASH": "KEY_BACKSLASH",
    "KEY_BACKSPACE": "KEY_BACKSPACE",
    "KEY_C": "KEY_C",
    "KEY_CAPS_LOCK": "KEY_CAPSLOCK",
    "KEY_COMMA": "KEY_COMMA",
    "KEY_D": "KEY_D",
    "KEY_DELETE": "KEY_DELETE",
    "KEY_DOWN": "KEY_DOWN",
    "KEY_E": "KEY_E",
    "KEY_END": "KEY_END",
    "KEY_ENTER": "KEY_ENTER",
    "KEY_EQUAL": "KEY_EQUAL",
    "KEY_ESC": "KEY_ESC",
    "KEY_F": "KEY_F",
    "KEY_F1": "KEY_F1",
    "KEY_F10": "KEY_F10",
    "KEY_F11": "KEY_F11",
    "KEY_F12": "KEY_F12",
    "KEY_F2": "KEY_F2",
    "KEY_F3": "KEY_F3",
    "KEY_F4": "KEY_F4",
    "KEY_F5": "KEY_F5",
    "KEY_F6": "KEY_F6",
    "KEY_F7": "KEY_F7",
    "KEY_F8": "KEY_F8",
    "KEY_F9": "KEY_F9",
    "KEY_G": "KEY_G",
    "KEY_H": "KEY_H",
    "KEY_HOME": "KEY_HOME",
    "KEY_I": "KEY_I",
    "KEY_INSERT": "KEY_INSERT",
    "KEY_J": "KEY_J",
    "KEY_K": "KEY_K",
    "KEY_L": "KEY_L",
    "KEY_LEFT": "KEY_LEFT",
    "KEY_LEFT_BRACE": "KEY_LEFTBRACE",
    "KEY_M": "KEY_M",
    "KEY_MENU": "KEY_MENU",
    "KEY_MINUS": "KEY_MINUS",
    "KEY_N": "KEY_N",
    "KEY_NP_CALC_EQ": "KEY_KPEQUAL",
    "KEY_NP_MOON_BS": "KEY_BACKSPACE",
    "KEY_NUM_LOCK": "KEY_NUMLOCK",
    "KEY_O": "KEY_O",
    "KEY_P": "KEY_P",
    "KEY_PAGE_DOWN": "KEY_PAGEDOWN",
    "KEY_PAGE_UP": "KEY_PAGEUP",
    "KEY_PERIOD": "KEY_DOT",
    "KEY_Q": "KEY_Q",
    "KEY_QUOTE": "KEY_APOSTROPHE",
    "KEY_R": "KEY_R",
    "KEY_RIGHT": "KEY_RIGHT",
    "KEY_RIGHT_BRACE": "KEY_RIGHTBRACE",
    "KEY_S": "KEY_S",
    "KEY_SEMICOLON": "KEY_SEMICOLON",
    "KEY_SLASH": "KEY_SLASH",
    "KEY_SPACE": "KEY_SPACE",
    "KEY_T": "KEY_T",
    "KEY_TAB": "KEY_TAB",
    "KEY_TILDE": "KEY_GRAVE",
    "KEY_U": "KEY_U",
    "KEY_UP": "KEY_UP",
    "KEY_V": "KEY_V",
    "KEY_W": "KEY_W",
    "KEY_X": "KEY_X",
    "KEY_Y": "KEY_Y",
    "KEY_Z": "KEY_Z",
    "MODIFIERKEY_FN": "KEY_FN",
    "MODIFIERKEY_GUI": "KEY_LEFTMETA",
    "MODIFIERKEY_LEFT_ALT": "KEY_LEFTALT",
    "MODIFIERKEY_LEFT_CTRL": "KEY_LEFTCTRL",
    "MODIFIERKEY_LEFT_SHIFT": "KEY_LEFTSHIFT",
    "MODIFIERKEY_RIGHT_ALT": "KEY_RIGHTALT",
    "MODIFIERKEY_RIGHT_CTRL": "KEY_RIGHTCTRL",
    "MODIFIERKEY_RIGHT_SHIFT": "KEY_RIGHTSHIFT",
}
# Linux KEY_* name -> code (linux/input-event-codes.h, only those used here)
CODES = {
    "KEY_0": 11,
    "KEY_1": 2,
    "KEY_2": 3,
    "KEY_3": 4,
    "KEY_4": 5,
    "KEY_5": 6,
    "KEY_6": 7,
    "KEY_7": 8,
    "KEY_8": 9,
    "KEY_9": 10,
    "KEY_A": 30,
    "KEY_APOSTROPHE": 40,
    "KEY_B": 48,
    "KEY_BACKSLASH": 43,
    "KEY_BOOKMARKS": 156,
    "KEY_BRIGHTNESSDOWN": 224,
    "KEY_BRIGHTNESSUP": 225,
    "KEY_BACKSPACE": 14,
    "KEY_C": 46,
    "KEY_CALC": 140,
    "KEY_CAPSLOCK": 58,
    "KEY_COMMA": 51,
    "KEY_D": 32,
    "KEY_DELETE": 111,
    "KEY_DOT": 52,
    "KEY_DOWN": 108,
    "KEY_E": 18,
    "KEY_END": 107,
    "KEY_ENTER": 28,
    "KEY_EQUAL": 13,
    "KEY_ESC": 1,
    "KEY_F": 33,
    "KEY_F1": 59,
    "KEY_F10": 68,
    "KEY_F11": 87,
    "KEY_F12": 88,
    "KEY_F2": 60,
    "KEY_F3": 61,
    "KEY_F4": 62,
    "KEY_F5": 63,
    "KEY_F6": 64,
    "KEY_F7": 65,
    "KEY_F8": 66,
    "KEY_F9": 67,
    "KEY_F20": 190,
    "KEY_F24": 194,
    "KEY_FN": 464,
    "KEY_G": 34,
    "KEY_GRAVE": 41,
    "KEY_H": 35,
    "KEY_HOME": 102,
    "KEY_I": 23,
    "KEY_INSERT": 110,
    "KEY_J": 36,
    "KEY_K": 37,
    "KEY_KP0": 82,
    "KEY_KP1": 79,
    "KEY_KP2": 80,
    "KEY_KP3": 81,
    "KEY_KP4": 75,
    "KEY_KP5": 76,
    "KEY_KP6": 77,
    "KEY_KP7": 71,
    "KEY_KP8": 72,
    "KEY_KP9": 73,
    "KEY_KPASTERISK": 55,
    "KEY_KPDOT": 83,
    "KEY_KPENTER": 96,
    "KEY_KPEQUAL": 117,
    "KEY_KPMINUS": 74,
    "KEY_KPPLUS": 78,
    "KEY_KPSLASH": 98,
    "KEY_L": 38,
    "KEY_LEFT": 105,
    "KEY_LEFTALT": 56,
    "KEY_LEFTBRACE": 26,
    "KEY_LEFTCTRL": 29,
    "KEY_LEFTMETA": 125,
    "KEY_LEFTSHIFT": 42,
    "KEY_M": 50,
    "KEY_MENU": 139,
    "KEY_MINUS": 12,
    "KEY_MUTE": 113,
    "KEY_N": 49,
    "KEY_NUMLOCK": 69,
    "KEY_O": 24,
    "KEY_P": 25,
    "KEY_PAGEDOWN": 109,
    "KEY_PAGEUP": 104,
    "KEY_Q": 16,
    "KEY_R": 19,
    "KEY_RIGHT": 106,
    "KEY_RIGHTALT": 100,
    "KEY_RIGHTBRACE": 27,
    "KEY_RIGHTCTRL": 97,
    "KEY_RIGHTSHIFT": 54,
    "KEY_S": 31,
    "KEY_SEMICOLON": 39,
    "KEY_SLASH": 53,
    "KEY_SLEEP": 142,
    "KEY_SPACE": 57,
    "KEY_SYSRQ": 99,
    "KEY_T": 20,
    "KEY_TAB": 15,
    "KEY_U": 22,
    "KEY_UP": 103,
    "KEY_V": 47,
    "KEY_VOLUMEDOWN": 114,
    "KEY_VOLUMEUP": 115,
    "KEY_W": 17,
    "KEY_X": 45,
    "KEY_Y": 21,
    "KEY_Z": 44,
}


# ThinkPad Fn layer (Teensy E16_Full_HID, user-checked 2026-09-29). MCU only reports
# the matrix; this daemon remaps. Fn+Space backlight stays on kbd-tp GPIO — swallowed here.
ESC_INDEX, SPACE_INDEX = 0, 70
F1_INDEX, F12_INDEX = 1, 12
FN_LAYER = {101: "KEY_CALC", 104: "KEY_SLEEP"}
FN_ARROWS = {73: "KEY_HOME", 76: "KEY_END", 75: "KEY_PAGEUP", 74: "KEY_PAGEDOWN"}
# idx F1..F12 -> (linux key, extra mods). Used when (Fn held) != fnlock.
FN_FKEYS = {
    1: ("KEY_MUTE", ()),
    2: ("KEY_VOLUMEDOWN", ()),
    3: ("KEY_VOLUMEUP", ()),
    4: ("KEY_F20", ()),
    5: ("KEY_BRIGHTNESSDOWN", ()),
    6: ("KEY_BRIGHTNESSUP", ()),
    7: ("KEY_P", ("KEY_LEFTMETA",)),
    8: ("KEY_F24", ()),
    9: ("KEY_SYSRQ", ()),
    10: ("KEY_S", ("KEY_LEFTMETA", "KEY_LEFTSHIFT")),
    11: ("KEY_TAB", ("KEY_LEFTMETA",)),
    12: ("KEY_BOOKMARKS", ()),
}
FNLOCK_PATH = "/var/lib/kbd-uinput/fnlock"
# Keys that the original Teensy firmware sent as Shift+digit (numpad "(" and ")").
SHIFTED = {102: "KEY_9", 103: "KEY_0"}
SHIFT_CODES = (CODES["KEY_LEFTSHIFT"], CODES["KEY_RIGHTSHIFT"])
MOD_CODES = SHIFT_CODES + (CODES["KEY_LEFTMETA"],)


def layer_codes():
    s = {CODES["KEY_FN"], CODES["KEY_LEFTSHIFT"], CODES["KEY_LEFTMETA"]}
    for name, mods in FN_FKEYS.values():
        s.add(CODES[name])
        s.update(CODES[m] for m in mods)
    s.update(CODES[n] for n in list(FN_ARROWS.values()) + list(FN_LAYER.values()))
    return s


def load_fnlock(path=FNLOCK_PATH):
    try:
        return open(path).read().strip() == "1"
    except OSError:
        return False


def load_keymap(path=None):
    """index -> Linux KEY code (base layer)."""
    keys = json.load(open(path or os.path.join(HERE, "keymap.json")))["keys"]
    if len(keys) != KEY_COUNT:
        raise ValueError("keymap must have %d entries" % KEY_COUNT)
    out = {}
    for k in keys:
        out[k["index"]] = CODES[FW_TO_LINUX[k["key"]]]
    for i, name in SHIFTED.items():
        out[i] = CODES[name]
    return out


def decode_block(b):
    """Validate a 0x18 register block. Returns (flags, seq, bitmap_int). Raises ValueError."""
    if len(b) != REG_SIZE:
        raise ValueError("short block %d" % len(b))
    if b[0] != 0x4B or b[1] != 0x42:
        raise ValueError("bad magic %02x%02x" % (b[0], b[1]))
    x = 0
    for v in b[:0x17]:
        x ^= v
    if x != b[0x17]:
        raise ValueError("checksum %02x != %02x" % (x, b[0x17]))
    if b[2] != 1:
        raise ValueError("unsupported protocol version %d" % b[2])
    if b[0x15] != KEY_COUNT:
        raise ValueError("keycount %d" % b[0x15])
    bm = int.from_bytes(bytes(b[5:5 + BITMAP_BYTES]), "little")  # key i = byte i//8 bit i%8 = bit i
    bm &= (1 << KEY_COUNT) - 1
    return b[4], b[3], bm


class KeyState:
    """Turns successive bitmaps into (code, value) event batches."""
    def __init__(self, keymap, fnlock=False, fnlock_path=None):
        self.km = keymap
        self.down = 0                 # debounced bitmap already applied
        self.emitted = {}             # idx -> [(code, injected_mod), ...]
        self.shift_down = set()       # physical/emitted shift/meta codes currently pressed
        self.fnlock = bool(fnlock)
        self.fnlock_path = fnlock_path

    def _save_fnlock(self):
        if not self.fnlock_path:
            return
        try:
            d = os.path.dirname(self.fnlock_path)
            if d:
                os.makedirs(d, exist_ok=True)
            tmp = self.fnlock_path + ".tmp"
            with open(tmp, "w") as f:
                f.write("1\n" if self.fnlock else "0\n")
            os.replace(tmp, self.fnlock_path)
        except OSError:
            pass

    def _press(self, key_name, mods, ev):
        """Press extra mods (if not already down) then key. Returns emit list."""
        got = []
        for m in mods:
            c = CODES[m]
            if c not in self.shift_down:
                ev.append((c, 1))
                self.shift_down.add(c)
                got.append((c, True))
        c = CODES[key_name]
        got.append((c, False))
        ev.append((c, 1))
        if c in MOD_CODES:
            self.shift_down.add(c)
        return got

    def update(self, bm, flags=0):
        ev = []
        changed = bm ^ self.down
        if flags & FLAG_GHOST:        # ambiguous matrix: allow releases only
            changed &= self.down
        # releases first, then presses
        for i in range(KEY_COUNT):
            if not (changed >> i & 1) or (bm >> i & 1):
                continue
            self.down &= ~(1 << i)
            for code, inj in reversed(self.emitted.pop(i, [])):
                ev.append((code, 0))
                if inj or code in MOD_CODES:
                    self.shift_down.discard(code)
        # Fn must be applied before the keys pressed in the same batch
        order = ([FN_INDEX] if changed >> FN_INDEX & 1 else []) + [i for i in range(KEY_COUNT) if i != FN_INDEX]
        for i in order:
            if not (changed >> i & 1) or not (bm >> i & 1):
                continue
            self.down |= 1 << i
            fn_now = bool(self.down >> FN_INDEX & 1)
            pairs = None
            if i == ESC_INDEX and fn_now:
                self.fnlock = not self.fnlock
                self._save_fnlock()
                pairs = []
            elif i == SPACE_INDEX and fn_now:
                pairs = []                                 # backlight is kbd-tp PWM, not Linux
            elif F1_INDEX <= i <= F12_INDEX and (fn_now != self.fnlock):
                name, mods = FN_FKEYS[i]
                pairs = self._press(name, mods, ev)
            elif i in FN_ARROWS and fn_now:
                pairs = self._press(FN_ARROWS[i], (), ev)
            elif i in FN_LAYER and fn_now:
                pairs = self._press(FN_LAYER[i], (), ev)
            else:
                code, inj = self.km[i], False
                if i in SHIFTED and not self.shift_down:
                    inj = True
                    ev.append((CODES["KEY_LEFTSHIFT"], 1))
                    self.shift_down.add(CODES["KEY_LEFTSHIFT"])
                pairs = ([(CODES["KEY_LEFTSHIFT"], True)] if inj else []) + [(code, False)]
                ev.append((code, 1))
                if code in MOD_CODES:
                    self.shift_down.add(code)
            self.emitted[i] = pairs
        return ev

    def release_all(self):
        ev = [(c, 0) for pairs in self.emitted.values() for c, _ in pairs]
        self.emitted.clear(); self.down = 0; self.shift_down.clear()
        return ev


# ---------------- I2C (raw I2C_RDWR ioctl, like tp_uhid.py) ----------------
I2C_RDWR, I2C_M_RD = 0x0707, 1
class Msg(ctypes.Structure):
    _fields_ = [("addr", ctypes.c_uint16), ("flags", ctypes.c_uint16), ("len", ctypes.c_uint16), ("buf", ctypes.c_void_p)]
class RdWr(ctypes.Structure):
    _fields_ = [("msgs", ctypes.POINTER(Msg)), ("nmsgs", ctypes.c_uint32)]

class I2CDev:
    def __init__(self, bus, addr):
        self.fd = os.open("/dev/i2c-%d" % bus, os.O_RDWR); self.addr = addr
    def read_block(self):
        w = ctypes.create_string_buffer(b"\x00", 1); r = ctypes.create_string_buffer(REG_SIZE)
        msgs = (Msg * 2)(Msg(self.addr, 0, 1, ctypes.cast(w, ctypes.c_void_p)),
                         Msg(self.addr, I2C_M_RD, REG_SIZE, ctypes.cast(r, ctypes.c_void_p)))
        fcntl.ioctl(self.fd, I2C_RDWR, RdWr(msgs, 2))   # write reg 0, repeated start, read 24
        return r.raw


# ---------------- uinput ----------------
def _IOC(d, t, nr, sz): return (d << 30) | (sz << 16) | (ord(t) << 8) | nr
UI_DEV_CREATE, UI_DEV_DESTROY = _IOC(0, "U", 1, 0), _IOC(0, "U", 2, 0)
UI_DEV_SETUP = _IOC(1, "U", 3, 92)
UI_SET_EVBIT, UI_SET_KEYBIT = _IOC(1, "U", 100, 4), _IOC(1, "U", 101, 4)
EV_SYN, EV_KEY, EV_REP = 0, 1, 0x14
EV_FMT = "llHHi"

class UInput:
    def __init__(self, codes, name="TagosBook Keyboard (kbd-tp-v2)"):
        self.fd = os.open("/dev/uinput", os.O_WRONLY | os.O_NONBLOCK)
        for e in (EV_KEY, EV_SYN, EV_REP): fcntl.ioctl(self.fd, UI_SET_EVBIT, e)
        for c in sorted(set(codes)): fcntl.ioctl(self.fd, UI_SET_KEYBIT, c)
        # BUS_I2C=0x18, vendor/product: arbitrary local ids
        setup = struct.pack("<HHHH80sI", 0x18, 0x1209, 0x7a01, 1, name.encode(), 0)
        fcntl.ioctl(self.fd, UI_DEV_SETUP, setup); fcntl.ioctl(self.fd, UI_DEV_CREATE)
    def send(self, events):
        if not events: return
        t = time.time(); s, us = int(t), int((t % 1) * 1e6)
        buf = b"".join(struct.pack(EV_FMT, s, us, EV_KEY, c, v) for c, v in events)
        buf += struct.pack(EV_FMT, s, us, EV_SYN, 0, 0)
        os.write(self.fd, buf)
    def close(self):
        try: fcntl.ioctl(self.fd, UI_DEV_DESTROY)
        finally: os.close(self.fd)

class PrintOut:   # --dry-run: no uinput, print events
    def __init__(self):
        self.names = {v: k for k, v in CODES.items()}
    def send(self, events):
        if events: print(" ".join("%s%s" % ("+" if v else "-", self.names.get(c, c)) for c, v in events), flush=True)
    def close(self): pass


def run(dev, out, km, hz=POLL_HZ, stop=lambda: False, log=print, state=None):
    st = state if state is not None else KeyState(km); bad = 0; lost = False; period = 1.0 / hz
    while not stop():
        try:
            flags, seq, bm = decode_block(dev.read_block())
            if lost: log("kbd-uinput: device back"); lost = False
            bad = 0
            out.send(st.update(bm, flags))
            time.sleep(period)
        except (OSError, ValueError) as e:
            bad += 1
            if bad == 1 or bad % 200 == 0: log("kbd-uinput: read error (%d): %s" % (bad, e))
            if bad == LOSS_AFTER and not lost:
                lost = True; out.send(st.release_all()); log("kbd-uinput: device lost, keys released")
            time.sleep(RETRY_SLEEP if lost else period)
    out.send(st.release_all())


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--bus", type=int, default=BUS); ap.add_argument("--addr", type=lambda x: int(x, 0), default=ADDR)
    ap.add_argument("--hz", type=int, default=POLL_HZ)
    ap.add_argument("--keymap", default=None)
    ap.add_argument("--dry-run", action="store_true", help="print events instead of creating a uinput device")
    a = ap.parse_args()
    km = load_keymap(a.keymap)
    st = KeyState(km, fnlock=load_fnlock(), fnlock_path=None if a.dry_run else FNLOCK_PATH)
    dev = I2CDev(a.bus, a.addr)
    out = PrintOut() if a.dry_run else UInput(set(km.values()) | layer_codes())
    run_flag = [True]
    def stop(*_): run_flag[0] = False
    signal.signal(signal.SIGTERM, stop); signal.signal(signal.SIGINT, stop)
    print("kbd-uinput: i2c-%d@0x%02x -> %s fnlock=%d" % (a.bus, a.addr, "stdout" if a.dry_run else "uinput", int(st.fnlock)), flush=True)
    try: run(dev, out, km, a.hz, stop=lambda: not run_flag[0], log=lambda m: print(m, flush=True), state=st)
    finally: out.close()

if __name__ == "__main__":
    main()
