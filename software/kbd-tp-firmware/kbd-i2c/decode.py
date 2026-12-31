#!/usr/bin/env python3
"""Decode TEST 3 RAM from OpenOCD mdw text, 55 raw hex words, or --binary.

Usage: python3 decode.py [dump.txt]  (stdin if omitted)
       python3 decode.py --binary dump.bin
Live SWD reads can cross updates: a mismatched/odd sequence is a warning and
results are best-effort. --strict rejects such snapshots instead.
"""
import argparse
import json
from pathlib import Path
import re
import struct
import sys

BASE = 0x20000000
SIZE = 220
WORDS = SIZE // 4
MAGIC = 0x4B425444
HERE = Path(__file__).resolve().parent


def parse_words(text):
    addressed = {}
    found_address_line = False
    for line in text.splitlines():
        match = re.match(r"^\s*(?:0x)?([0-9a-fA-F]{8})\s*:\s*(.*)$", line)
        if not match:
            continue
        found_address_line = True
        address = int(match[1], 16)
        for token in match[2].split():
            if not re.fullmatch(r"(?:0x)?[0-9a-fA-F]{1,8}", token):
                break
            if BASE <= address < BASE + SIZE:
                if address in addressed:
                    raise ValueError("duplicate address; supply only one RAM dump")
                addressed[address] = int(token, 16)
            address += 4
    if found_address_line:
        missing = [BASE + 4*i for i in range(WORDS) if BASE + 4*i not in addressed]
        if missing:
            raise ValueError(f"incomplete mdw dump: missing {len(missing)} words (first {missing[0]:#010x})")
        values = [addressed[BASE + 4*i] for i in range(WORDS)]
    else:
        tokens = text.split()
        if any(not re.fullmatch(r"(?:0x)?[0-9a-fA-F]{1,8}", t) for t in tokens):
            raise ValueError("expected OpenOCD mdw lines or whitespace-separated hexadecimal words")
        values = [int(t, 16) for t in tokens]
        if len(values) != WORDS:
            raise ValueError(f"expected {WORDS} words, got {len(values)}")
    return struct.pack("<" + "I" * WORDS, *values)


def decode(blob, mapping=None):
    if len(blob) != SIZE:
        raise ValueError(f"expected {SIZE} bytes, got {len(blob)}")
    magic, begin, scans = struct.unpack_from("<3I", blob)
    if magic != MAGIC:
        raise ValueError(f"wrong magic {magic:#010x}; expected {MAGIC:#010x}. Is TEST 3 running?")
    raw = struct.unpack_from("<18I", blob, 12)
    fn, count = struct.unpack_from("<2I", blob, 84)
    indices = list(blob[92:108])
    ever = list(blob[108:213])
    end, = struct.unpack_from("<I", blob, 216)
    stable = begin == end and not begin & 1
    if mapping is None:
        mapping = json.loads((HERE / "keymap.json").read_text())
    keys = mapping["keys"]
    if len(keys) != 105:
        raise ValueError("keymap must have 105 entries")
    selected = indices[:min(count, 16)]
    # Do not trust torn index bytes enough to subscript outside the map.
    shown = [{"index":i, "name":keys[i]["name"], "key":keys[i]["key"]}
             for i in selected if i < len(keys)]
    known = [{"index":i, "name":keys[i]["name"], "key":keys[i]["key"]}
             for i, flag in enumerate(ever) if flag]
    raw_down = []
    mapped_coordinates = {(k["column_index"],k["row_bit"]) for k in keys if k["column_index"] != 255}
    for col, word in enumerate(raw):
        for row in range(8):
            if word & (1 << row):
                raw_down.append(dict(column=col, row=row, fpc=[mapping["columns_fpc"][col],
                                                             mapping["rows_fpc"][row]],
                                     mapped=(col,row) in mapped_coordinates))
    return dict(scan_counter=scans, sequence_begin=begin, sequence_end=end,
                stable=stable, physical_fn_pd3=fn, pressed_count=count,
                pressed=shown, ever_pressed=known, raw_matrix=list(raw), raw_down=raw_down,
                invalid_indices=[i for i in selected if i >= len(keys)],
                invalid_ever_flags=[i for i,x in enumerate(ever) if x not in (0,1)])


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("file", nargs="?", help="dump file; default stdin")
    parser.add_argument("--binary", action="store_true", help="input is 220 little-endian bytes")
    parser.add_argument("--strict", action="store_true", help="reject noncoherent live snapshots")
    parser.add_argument("--json", action="store_true", help="machine-readable output")
    args = parser.parse_args(argv)
    try:
        if args.binary:
            blob = Path(args.file).read_bytes() if args.file else sys.stdin.buffer.read()
        else:
            text = Path(args.file).read_text() if args.file else sys.stdin.read()
            blob = parse_words(text)
        result = decode(blob)
        if not result["stable"]:
            print("WARNING: live dump crossed a scan update; values are best-effort, repeat the read.", file=sys.stderr)
            if args.strict:
                return 2
        if args.json:
            print(json.dumps(result, indent=2))
        else:
            print(f"Scans: {result['scan_counter']} | coherent: {result['stable']} | physical PD3/FN pad: {result['physical_fn_pd3']}")
            names = lambda entries: ", ".join(f"{k['index']}:{k['name']}" for k in entries) or "(none)"
            print(f"Pressed ({result['pressed_count']}, first 16 shown): {names(result['pressed'])}")
            print(f"Ever pressed ({len(result['ever_pressed'])}/105): {names(result['ever_pressed'])}")
            pairs = ["%d/%d%s" % (*x["fpc"], "" if x["mapped"] else " UNMAPPED") for x in result["raw_down"]]
            print("Raw J1 COL/ROW pairs: " + (", ".join(pairs) or "(none)"))
            if result["invalid_indices"] or result["invalid_ever_flags"]:
                print("WARNING: malformed indices/flags; confirm binary and ABI match.", file=sys.stderr)
        return 0
    except (ValueError, OSError, KeyError, struct.error) as exc:
        print(f"decode: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
