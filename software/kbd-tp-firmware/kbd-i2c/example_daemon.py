#!/usr/bin/env python3
"""Reference reader for kbd-i2c (protocol v1). NOT the production daemon.

  python3 example_daemon.py            # print pressed keys (needs smbus2)
  python3 example_daemon.py --uinput   # also inject via python-evdev/uinput
Fn layers are not implemented here: Fn (flags bit0) is just printed.
"""
import json
import sys
import time
from pathlib import Path

BUS, ADDR, SIZE = 8, 0x3C, 24
REG_SEQ, REG_FLAGS, REG_BITMAP, REG_SCAN, REG_CHECKSUM = 3, 4, 5, 19, 23
KEYS = json.loads((Path(__file__).with_name("keymap.json")).read_text())["keys"]

# Teensy-style names from keymap.json -> Linux input-event-codes names.
LINUX = {"KEY_CAPS_LOCK": "KEY_CAPSLOCK", "KEY_LEFT_BRACE": "KEY_LEFTBRACE",
         "KEY_RIGHT_BRACE": "KEY_RIGHTBRACE", "KEY_TILDE": "KEY_GRAVE",
         "KEY_QUOTE": "KEY_APOSTROPHE", "KEY_NUM_LOCK": "KEY_NUMLOCK",
         "KEY_PAGE_UP": "KEY_PAGEUP", "KEY_PAGE_DOWN": "KEY_PAGEDOWN",
         "KEY_MENU": "KEY_COMPOSE", "KEY_NP_CALC_EQ": "KEY_EQUAL",  # Fn: Calculator
         "KEY_NP_MOON_BS": "KEY_BACKSPACE",  # Fn: Sleep
         "KEYPAD_ASTERIX": "KEY_KPASTERISK", "KEYPAD_ENTER": "KEY_KPENTER",
         "KEYPAD_MINUS": "KEY_KPMINUS", "KEYPAD_PLUS": "KEY_KPPLUS",
         "KEYPAD_PERIOD": "KEY_KPDOT", "KEYPAD_SLASH": "KEY_KPSLASH",
         "MODIFIERKEY_GUI": "KEY_LEFTMETA", "MODIFIERKEY_LEFT_ALT": "KEY_LEFTALT",
         "MODIFIERKEY_LEFT_CTRL": "KEY_LEFTCTRL", "MODIFIERKEY_LEFT_SHIFT": "KEY_LEFTSHIFT",
         "MODIFIERKEY_RIGHT_ALT": "KEY_RIGHTALT", "MODIFIERKEY_RIGHT_CTRL": "KEY_RIGHTCTRL",
         "MODIFIERKEY_RIGHT_SHIFT": "KEY_RIGHTSHIFT", "MODIFIERKEY_FN": None}


def linux_name(teensy):
    if teensy in LINUX:
        return LINUX[teensy]
    if teensy.startswith("KEYPAD_"):
        return "KEY_KP" + teensy[7:]
    return teensy


def parse(raw):
    """24 bytes from reg 0x00 -> dict, or ValueError on a bad frame."""
    b = bytes(raw)
    if len(b) != SIZE or b[0:2] != b"KB" or b[2] != 1:
        raise ValueError("bad magic/version: " + b.hex())
    x = 0
    for v in b[:REG_CHECKSUM]:
        x ^= v
    if x != b[REG_CHECKSUM]:
        raise ValueError("checksum: " + b.hex())
    pressed = [i for i in range(len(KEYS))
               if b[REG_BITMAP + i // 8] >> (i % 8) & 1]
    return dict(seq=b[REG_SEQ], fn=bool(b[REG_FLAGS] & 1),
                ghost=bool(b[REG_FLAGS] & 2), pad=bool(b[REG_FLAGS] & 4),
                scan=b[REG_SCAN] | b[REG_SCAN + 1] << 8, pressed=pressed,
                names=[KEYS[i]["name"] for i in pressed])


def main():
    from smbus2 import SMBus, i2c_msg
    ui = None
    if "--uinput" in sys.argv:
        from evdev import UInput, ecodes
        codes = {i: getattr(ecodes, linux_name(k["key"]) or "", None) for i, k in enumerate(KEYS)}
        ui = UInput({ecodes.EV_KEY: [c for c in codes.values() if c]}, name="kbd-tp-v2-i2c")
    last, down = None, set()
    with SMBus(BUS) as bus:
        while True:
            w, r = i2c_msg.write(ADDR, [0]), i2c_msg.read(ADDR, SIZE)
            try:
                bus.i2c_rdwr(w, r)
                s = parse(list(r))
            except (OSError, ValueError) as e:
                print("read error:", e, file=sys.stderr)
                time.sleep(0.05)
                continue
            if s["seq"] != last:
                last = s["seq"]
                print(f"seq={s['seq']:3d} fn={int(s['fn'])} ghost={int(s['ghost'])} "
                      f"scan={s['scan']:5d} keys={s['names']}", flush=True)
                if ui:
                    now = {i for i in s["pressed"] if codes.get(i)}
                    for i in sorted(down - now):
                        ui.write(ecodes.EV_KEY, codes[i], 0)
                    for i in sorted(now - down):
                        ui.write(ecodes.EV_KEY, codes[i], 1)
                    ui.syn()
                    down = now
            time.sleep(0.005)  # ~200 Hz; or wait for EC_IRQ low


if __name__ == "__main__":
    main()
