#!/usr/bin/env python3
"""Static checks of the built image. Usage: verify.py [bin] [elf] [main.c]
With no arguments checks kbd-i2c.bin/.elf and writes verification.json."""
import base64
import hashlib
import json
from pathlib import Path
import re
import struct
import subprocess
import sys

HERE = Path(__file__).resolve().parent
args = sys.argv[1:]
binp = Path(args[0]) if len(args) > 0 else HERE / "kbd-i2c.bin"
elf = str(args[1]) if len(args) > 1 else str(HERE / "kbd-i2c.elf")
srcp = Path(args[2]) if len(args) > 2 else HERE / "main.c"
blob = binp.read_bytes()
vectors = struct.unpack_from("<48I", blob)
assert 192 < len(blob) <= 126 * 1024, "size (last 2 pages reserved for future EEPROM)"
assert vectors[0] == 0x20020000, hex(vectors[0])
reserved = {4, 5, 6, 7, 8, 9, 10, 12, 13}
names = subprocess.check_output(["arm-none-eabi-nm", "-S", elf], text=True)
sym = {}
for line in names.splitlines():
    f = line.split()
    sym[f[-1]] = int(f[0], 16)
default = sym["Default_Handler"] | 1
for i, address in enumerate(vectors[1:], 1):
    if i in reserved:
        assert address == 0, (i, hex(address))
    else:
        assert address & 1 and 0x08000000 <= (address & ~1) < 0x08000000 + len(blob), (i, hex(address))
assert vectors[1] == sym["Reset_Handler"] | 1
assert vectors[39] == sym["I2C1_IRQHandler"] | 1, "I2C1 (IRQ23) vector"
for i in range(16, 48):
    if i != 39:
        assert vectors[i] == default, ("unexpected IRQ handler", i)
assert vectors[15] == default, "SysTick must stay unused (polling)"
assert not subprocess.check_output(["arm-none-eabi-nm", "-u", elf], text=True).strip()
assert re.search(r"^20000000 000000dc B kbd_debug$", names, re.M), "TEST5 RAM ABI"
assert re.search(r"^200000dc 00000034 B i2c_debug$", names, re.M)
sections = subprocess.check_output(["arm-none-eabi-readelf", "-SW", elf], text=True)
assert re.search(r"\.kbd_debug\s+NOBITS\s+20000000\s+\w+\s+0000dc\b", sections)
# The bin must equal the ELF's flash image (catches a stale/corrupted bin).
img = subprocess.run(["arm-none-eabi-objcopy", "-O", "binary", elf, "/dev/stdout"],
                     check=True, capture_output=True).stdout
assert img == blob, "bin does not match elf"
words = set(struct.unpack_from("<%dI" % (len(blob) // 4), blob))
for forbidden in (0x40022000, 0x1FFF7800, 0x1FFF0000):  # FLASH regs, option bytes, ROM
    assert forbidden not in words, hex(forbidden)
src = srcp.read_text()
code = re.sub(r"/\*.*?\*/", "", src, flags=re.S)
assert not re.search(r"FLASH->|NVIC_SystemReset|OPTR|GPIOA->IDR|0x1FFF", code)
assert "SYSCFG_CFGR1_UCPD1_STROBE | SYSCFG_CFGR1_UCPD2_STROBE" in code
assert re.search(r"#define I2C_ADDR7 0x3CU", code)
addr = 0x3C
assert addr not in (0x2C, 0x5D, 0x33) and not 0x40 <= addr <= 0x4F
assert "output_high(GPIOA, 8U)" in code, "backlight PA8=1"
assert "GPIOB->OTYPER |= 1U << IRQ_PIN;" in code and "OTYPER &= ~(1U << IRQ_PIN)" not in code
assert not re.search(r"MODER[^;]*(13U|14U)", code), "SWD pins must not be touched"
report = dict(file=str(binp), bytes=len(blob), sha256=hashlib.sha256(blob).hexdigest(),
              flash_start="0x08000000", pages_2KiB=(len(blob) + 2047) // 2048,
              initial_sp=hex(vectors[0]), reset_vector=hex(vectors[1]),
              i2c1_vector39=hex(vectors[39]), vectors=48,
              i2c="I2C1 slave PB6=SCL PB7=SDA AF6 OD, no internal pulls, addr 0x3C, TIMINGR 0x10320309, SCL-low timeout 25 ms",
              irq="PB5 open-drain, active low, R13 10k pull-up on board",
              register_map_bytes=24, protocol_version=1,
              debug_base="0x20000000", debug_bytes=220, dump_words=55,
              i2c_debug="0x200000DC, 52 bytes", backlight="PA8 GPIO high, 100% on",
              swd="PA13/PA14 untouched; PA14 never read", option_bytes="no access",
              watchdog="IWDG ~0.5 s, frozen while core halted",
              hardware_tested=False,
              status="PASS: vectors incl. I2C1, bin==elf, RAM ABI, no undefined symbols, no FLASH/OB/ROM literals; static checks only")
if not args:
    (HERE / "verification.json").write_text(json.dumps(report, indent=2) + "\n")
    (HERE / "kbd-i2c.bin.b64").write_text(base64.b64encode(blob).decode() + "\n")
print(json.dumps(report, indent=2))
