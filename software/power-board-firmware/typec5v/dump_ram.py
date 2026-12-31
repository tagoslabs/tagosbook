#!/usr/bin/env python3
"""Dump power-board RAM (`g`, 2336 B) over J16. Same text as OpenOCD `mdw 0x20000000 584`.
Usage on M6: python3 dump_ram.py /dev/ttyS6 [out.txt]
Stops tagos_bat while the UART is busy. Needs live Linux and v44+ (`DUMP`).
Decode: python3 decode_typec12.py out.txt
"""
import os, re, select, subprocess, sys, termios, time

WORDS = 584
PORT = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyS6"
OUT = sys.argv[2] if len(sys.argv) > 2 else "ram.txt"


def open_serial(path):
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    t = termios.tcgetattr(fd)
    t[0] = t[1] = t[3] = 0
    t[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    t[4] = t[5] = termios.B115200
    t[6][termios.VMIN] = 0
    t[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, t)
    termios.tcflush(fd, termios.TCIOFLUSH)
    return fd


def write_all(fd, data):
    off = 0
    while off < len(data):
        _, w, _ = select.select([], [fd], [], 0.2)
        if not w:
            continue
        try:
            n = os.write(fd, data[off:])
        except BlockingIOError:
            continue
        if n:
            off += n


def lines(fd, timeout):
    buf = b""
    t0 = time.time()
    while time.time() - t0 < timeout:
        r, _, _ = select.select([fd], [], [], 0.2)
        if not r:
            continue
        chunk = os.read(fd, 512)
        if not chunk:
            continue
        buf += chunk
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            yield line.replace(b"\r", b"").decode("ascii", "replace")


def main():
    subprocess.call(["systemctl", "stop", "tagos_bat"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    fd = None
    try:
        fd = open_serial(PORT)
        write_all(fd, b"DUMP\n")
        mdw = []
        nwords = 0
        ok = False
        for line in lines(fd, 8):
            if re.match(r"\s*0x[0-9a-fA-F]{8}:", line):
                mdw.append(line)
                nwords += len(line.split()[1:])
            if '"dump"' in line:
                ok = True
                break
        if nwords < WORDS or not ok:
            print("dump incomplete words=%d ok=%s" % (nwords, ok), file=sys.stderr)
            return 1
        text = "\n".join(mdw) + "\n"
        with open(OUT, "w") as f:
            f.write(text)
        print(text, end="")
        print("wrote %s (%d words)" % (OUT, nwords), file=sys.stderr)
        return 0
    finally:
        if fd is not None:
            os.close(fd)
        subprocess.call(["systemctl", "start", "tagos_bat"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


if __name__ == "__main__":
    sys.exit(main())
