#!/usr/bin/env python3
"""Validate board CSVs and generate the 105-entry raw-scan lookup."""
import csv
import hashlib
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
pins = list(csv.DictReader((ROOT / "J1-stm32-all-36.csv").open()))
keys = list(csv.DictReader((ROOT / "keymap-stm32-105.csv").open()))
assert len(pins) == 36 and len(keys) == 105
by_fpc = {int(p["J1_FPC"]): p for p in pins}
cols = [int(p["J1_FPC"]) for p in pins if p["net"].startswith("COL")]
rows = [int(p["J1_FPC"]) for p in pins if p["net"].startswith("ROW")]
assert len(cols) == 18 and len(rows) == 8
assert cols == [3,4,13,14,15,16,17,18,19,20,21,22,23,24,26,27,30,33]
assert rows == [25,28,29,31,32,34,35,36]
assert by_fpc[8]["GPIO"] == "PD3" and by_fpc[7]["net"] == "GND"
seen = set()
metadata = []
entries = []
for i, key in enumerate(keys):
    a, b = int(key["FPC_A"]), int(key["FPC_B"])
    assert key["GPIO_A"] == (by_fpc[a]["GPIO"] or by_fpc[a]["net"])
    assert key["GPIO_B"] == (by_fpc[b]["GPIO"] or by_fpc[b]["net"])
    pair = tuple(sorted((a,b)))
    assert pair not in seen
    seen.add(pair)
    if pair == (7,8):
        col, row = 255, 0  # physical FN pad, logical LeftCtrl in imported map
    else:
        cs, rs = [x for x in (a,b) if x in cols], [x for x in (a,b) if x in rows]
        assert len(cs) == len(rs) == 1, (i,key)
        col, row = cols.index(cs[0]), rows.index(rs[0])
    name = key["comment"].split(" FPC ")[0]
    metadata.append(dict(index=i, csv_line=i+2, name=name, key=key["Teensy_key"],
                         fpc=[a,b], column_index=col, row_bit=row))
    entries.append("    {%dU, %dU}, /* %d: %s */" % (col,row,i,name))
assert sum(m["column_index"] == 255 for m in metadata) == 1
for fpc in cols + rows + [8]:
    assert by_fpc[fpc]["GPIO"] not in {"PA13", "PA14", "PB6", "PB7"}

def cpin(fpc):
    gpio = by_fpc[fpc]["GPIO"]
    return "    {GPIO%s, %sU}, /* J1.%d %s */" % (gpio[1],gpio[2:],fpc,gpio)

header = """/* Generated from board CSVs by generate.py; do not edit. */
#ifndef KEYMAP_H
#define KEYMAP_H
#define COLUMN_COUNT 18U
#define ROW_COUNT 8U
#define KEY_COUNT 105U
#define PRESSED_CAPACITY 16U
typedef struct { GPIO_TypeDef *port; uint8_t pin; } Pin;
typedef struct { uint8_t column; uint8_t row; } KeyPair;
static const Pin columns[COLUMN_COUNT] = {
""" + "\n".join(map(cpin,cols)) + "\n};\nstatic const Pin rows[ROW_COUNT] = {\n" + "\n".join(map(cpin,rows)) + "\n};\nstatic const KeyPair keypairs[KEY_COUNT] = {\n" + "\n".join(entries) + "\n};\n#endif\n"
(HERE / "keymap.h").write_text(header)
(HERE / "keymap.json").write_text(json.dumps(dict(
    columns_fpc=cols, rows_fpc=rows, index_convention="zero-based data row; header excluded; physical CSV line=index+2",
    source_sha256={f:hashlib.sha256((ROOT/f).read_bytes()).hexdigest()
                   for f in ["J1-stm32-all-36.csv", "keymap-stm32-105.csv"]}, keys=metadata), indent=2)+"\n")
print("Validated 18 columns, 8 rows, 104 unique matrix keys + PD3/GND key; generated keymap.h/keymap.json")
