#!/usr/bin/env python3
"""Send a slot image to the power board over USART1 (J16 / M6 UART6 /dev/ttyS6).
Usage: python3 host_update.py /dev/ttyS6 typec5v_slot0.bin typec5v_slot1.bin
Picks the inactive slot from JSON ota_slot, or slot 0 if the bootloader answers.
Default TX is 8 bytes / 20 ms (v40). v41+: OTA_FAST=1 for full 115200."""
import json, os, select, subprocess, sys, termios, time, zlib

BAUD = 115200


def crc32(data: bytes) -> int:
    return zlib.crc32(data) & 0xFFFFFFFF


def open_serial(path):
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    t = termios.tcgetattr(fd)
    t[0] = 0  # iflag
    t[1] = 0  # oflag
    t[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    t[3] = 0  # lflag
    t[4] = t[5] = termios.B115200
    t[6][termios.VMIN] = 0
    t[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, t)
    termios.tcflush(fd, termios.TCIOFLUSH)
    return fd


def read_line(fd, timeout):
    buf = b""
    t0 = time.time()
    while time.time() - t0 < timeout:
        r, _, _ = select.select([fd], [], [], 0.2)
        if not r:
            continue
        chunk = os.read(fd, 256)
        if not chunk:
            continue
        buf += chunk
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            line = line.replace(b"\r", b"").decode("ascii", "replace")
            yield line
    return


def write_all(fd, data, chunk=256, gap=0.0):
    off = 0
    t_rep = time.time()
    while off < len(data):
        _, w, _ = select.select([], [fd], [], 0.2)
        if not w:
            continue
        try:
            n = os.write(fd, data[off:off + chunk])
        except BlockingIOError:
            continue
        if n is None or n <= 0:
            continue
        off += n
        if gap:
            time.sleep(gap)
        if time.time() - t_rep >= 1.0:
            print("tx %d/%d" % (off, len(data)), flush=True)
            t_rep = time.time()


def parse_json(line):
    line = line.strip()
    if not line.startswith("{"):
        return None
    try:
        return json.loads(line)
    except json.JSONDecodeError:
        return None


def main() -> int:
    if len(sys.argv) != 4:
        print("usage: host_update.py PORT slot0.bin slot1.bin", file=sys.stderr)
        return 2
    port, f0, f1 = sys.argv[1], sys.argv[2], sys.argv[3]
    bins = [open(f0, "rb").read(), open(f1, "rb").read()]
    subprocess.call(["systemctl", "stop", "tagos_bat"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        return _ota(port, bins)
    finally:
        subprocess.call(["systemctl", "start", "tagos_bat"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def _ota(port, bins) -> int:
    fd = open_serial(port)
    write_all(fd, b"PING\n")
    slot = None
    seq = 0
    boot = False
    t_end = time.time() + 8
    for line in read_line(fd, 8):
        print("rx", line)
        j = parse_json(line)
        if not j:
            continue
        if j.get("boot") == 1:
            boot = True
            slot = 0
            seq = 0
            break
        if "ota_slot" in j:
            slot = 1 - int(j.get("ota_slot", 0))
            seq = int(j.get("ota_seq", 0))
            break
        if time.time() > t_end:
            break
    if slot is None:
        print("no ota_slot / boot JSON from the board", file=sys.stderr)
        return 1
    img = bins[slot]
    crc = crc32(img)
    new_seq = seq + 1 if seq else 1
    if os.environ.get("OTA_SEQ"):
        new_seq = int(os.environ["OTA_SEQ"], 0)
    cmd = "UPDATE %d %08x %d\n" % (len(img), crc, new_seq)
    live = 0 if boot else (1 - slot)
    print("LIVE slot", live, "DEST inactive slot", slot, "seq", new_seq, "bytes", len(img), "boot" if boot else "app", flush=True)
    print("tx", cmd.strip(), "slot", slot, "boot" if boot else "app")
    write_all(fd, cmd.encode("ascii"))
    ready = False
    for line in read_line(fd, 15):
        print("rx", line)
        j = parse_json(line)
        if not j:
            continue
        if j.get("update") == "ready":
            ready = True
            break
        if j.get("update") == "err":
            print("board refused", j, file=sys.stderr)
            return 1
    if not ready:
        print("no ready", file=sys.stderr)
        return 1
    fast = os.environ.get("OTA_FAST") == "1"
    write_all(fd, img, chunk=256 if fast else 8, gap=0.0 if fast else 0.02)
    for line in read_line(fd, 180):
        print("rx", line)
        j = parse_json(line)
        if not j:
            continue
        if j.get("update") == "ok":
            write_all(fd, b"REBOOT\n")
            print("ok slot", slot, "seq", new_seq)
            return 0
        if j.get("update") == "err":
            print("board err", j, file=sys.stderr)
            return 1
    print("no ok", file=sys.stderr)
    return 1


if __name__ == "__main__":
    sys.exit(main())
