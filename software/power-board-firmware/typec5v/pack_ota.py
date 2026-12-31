#!/usr/bin/env python3
"""Build the 128 KB factory image: bootloader + slot 0 + trailer. Slot 1 stays 0xFF."""
import argparse, struct, sys, zlib

FLASH = 128 * 1024
BOOT_MAX = 0x3800
SLOT0 = 0x4000
SLOT_SIZE = 0xE000
TRL = 32
MAGIC = 0x3141544F
MAGIC2 = 0x3241544F


def crc32(data: bytes) -> int:
    return zlib.crc32(data) & 0xFFFFFFFF


def hdr_crc(size, crc, ver, seq, slot) -> int:
    raw = struct.pack("<6I", MAGIC, size, crc, ver, seq, slot)
    return crc32(raw)


def trailer(size, crc, ver, seq, slot) -> bytes:
    h = hdr_crc(size, crc, ver, seq, slot)
    return struct.pack("<8I", MAGIC, size, crc, ver, seq, slot, h, MAGIC2)


def main() -> int:
    p = argparse.ArgumentParser()
    p.add_argument("boot")
    p.add_argument("slot0")
    p.add_argument("out")
    p.add_argument("--version", type=int, default=39)
    p.add_argument("--seq", type=int, default=1)
    args = p.parse_args()
    boot = open(args.boot, "rb").read()
    app = open(args.slot0, "rb").read()
    if len(boot) > BOOT_MAX:
        print("boot.bin %d > %d" % (len(boot), BOOT_MAX), file=sys.stderr)
        return 1
    if len(app) < 8 or len(app) > SLOT_SIZE - TRL:
        print("slot0.bin size %d" % len(app), file=sys.stderr)
        return 1
    img = bytearray(b"\xff" * FLASH)
    img[0:len(boot)] = boot
    img[SLOT0:SLOT0 + len(app)] = app
    trl = trailer(len(app), crc32(app), args.version, args.seq, 0)
    img[SLOT0 + SLOT_SIZE - TRL:SLOT0 + SLOT_SIZE] = trl
    open(args.out, "wb").write(img)
    print("factory %d boot=%d app=%d crc=%08x seq=%d" % (
        len(img), len(boot), len(app), crc32(app), args.seq))
    return 0


if __name__ == "__main__":
    sys.exit(main())
