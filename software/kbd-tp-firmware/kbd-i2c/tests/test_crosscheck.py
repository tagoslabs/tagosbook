#!/usr/bin/env python3
"""End-to-end mapping check, independent of generate.py/keymap.h.

Runs the mocked firmware in --dump mode (every single raw matrix position and
the PD3 pad, debounced, read back through the simulated I2C slave), decodes
each 24-byte snapshot with example_daemon.parse(), and compares the result
with a mapping re-derived here directly from the two board CSVs.
"""
import csv
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent.parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))
import example_daemon  # noqa: E402

pins = {int(p["J1_FPC"]): p for p in csv.DictReader((ROOT / "J1-stm32-all-36.csv").open())}
keys = list(csv.DictReader((ROOT / "keymap-stm32-105.csv").open()))
cols = sorted(f for f, p in pins.items() if p["net"].startswith("COL"))
rows = sorted(f for f, p in pins.items() if p["net"].startswith("ROW"))
expect = {}
for i, k in enumerate(keys):
    pair = {int(k["FPC_A"]), int(k["FPC_B"])}
    if pair == {7, 8}:
        expect["PAD"] = i
    else:
        c = cols.index(next(f for f in pair if f in cols))
        r = rows.index(next(f for f in pair if f in rows))
        expect[f"M {c} {r}"] = i
assert len(expect) == 105 and len(keys) == 105

out = subprocess.run([sys.argv[1], "--dump"], check=True, capture_output=True, text=True).stdout
seen, mapped, empty = set(), 0, 0
for line in out.splitlines():
    pos, hexdata = line.rsplit(" ", 1)
    s = example_daemon.parse(bytes.fromhex(hexdata))
    want = expect.get(pos)
    if want is None:
        assert s["pressed"] == [], (pos, s["pressed"])
        empty += 1
        continue
    assert s["pressed"] == [want], (pos, s["pressed"], want, keys[want]["comment"])
    assert s["names"][0] == keys[want]["comment"].split(" FPC ")[0], (pos, s["names"])
    assert s["fn"] == (keys[want]["Teensy_key"] == "MODIFIERKEY_FN"), pos
    assert s["pad"] == (pos == "PAD"), pos
    assert s["seq"] == 1 and not s["ghost"]
    seen.add(want)
    mapped += 1
assert seen == set(range(105)), sorted(set(range(105)) - seen)
assert mapped + empty == 18 * 8 + 1
# daemon key-name table covers every key with a Linux name (Fn deliberately None)
for k in keys:
    n = example_daemon.linux_name(k["Teensy_key"])
    assert (n is None) == (k["Teensy_key"] == "MODIFIERKEY_FN"), k
# parse() rejects corrupt frames
good = bytes.fromhex(out.splitlines()[0].rsplit(" ", 1)[1])
for bad in (good[:-1] + bytes([good[-1] ^ 1]), b"XB" + good[2:], good[:23]):
    try:
        example_daemon.parse(bad)
        raise AssertionError("parse accepted corrupt frame")
    except ValueError:
        pass
print(f"PASS: crosscheck CSV->firmware->I2C->parse: 105/105 keys, {empty} unmapped positions empty, Fn=index 66")
