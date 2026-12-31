#!/usr/bin/env python3
"""Owner rule: prove the checks catch broken input. Each mutation is applied
to a temporary copy; the native mock tests + CSV crosscheck (or verify.py)
MUST fail. Exit 0 only if every mutation was caught and the clean copy passes."""
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent.parent
FW = HERE.parent

C_MUTANTS = [
    ("keymap.h: Esc<->F1 swapped", "keymap.h", "{16U, 0U}, /* 0: Esc */", "{13U, 1U}, /* 0: Esc */", "{13U, 1U}, /* 1: F1 */", "{16U, 0U}, /* 1: F1 */"),
    ("keymap.h: Space moved to another row", "keymap.h", "{3U, 6U}, /* 70: Space */", "{3U, 5U}, /* 70: Space */"),
    ("debounce: commit after 1 scan", "main.c", "++deb_count[i] >= DEBOUNCE_SCANS", "++deb_count[i] >= 1U"),
    ("debounce: counter not reset by agreeing scan", "main.c", "        if (r == d) {\n            deb_count[i] = 0U;", "        if (r == d) {\n"),
    ("snapshot: ISR reads live buffer instead of latched copy", "main.c", "xfer_dir == 2U ? tx_buf[reg_ptr]", "xfer_dir == 2U ? snap_buf[snap_pub][reg_ptr]"),
    ("snapshot: main writes the published buffer", "main.c", "const uint8_t w = (uint8_t)(snap_pub ^ 1U);", "const uint8_t w = snap_pub;"),
    ("register wrap: clamps at last register", "main.c", "reg_ptr + 1U >= REG_SIZE ? 0U : reg_ptr + 1U", "reg_ptr + 1U >= REG_SIZE ? reg_ptr : reg_ptr + 1U"),
    ("plain read: pointer not reset after read", "main.c", "        reg_ptr = 0U; /* next plain read starts at 0x00 */\n", ""),
    ("pointer: out-of-range pointer not clamped", "main.c", "reg_ptr = b < REG_SIZE ? b : 0U;", "reg_ptr = b;"),
    ("ghost: needs 4 corners instead of 3", "main.c", "bit_count8(raw[a] | raw[b]) >= 2U", "bit_count8(raw[a] & raw[b]) >= 2U"),
    ("Fn flag from wrong key (PD3 pad)", "main.c", "#define FN_KEY_INDEX 66U", "#define FN_KEY_INDEX 67U"),
    ("bitmap MSB-first", "main.c", "if (down != 0U) out[i >> 3] |= (uint8_t)(1U << (i & 7U));", "if (down != 0U) out[i >> 3] |= (uint8_t)(0x80U >> (i & 7U));"),
    ("IRQ: unsent preloaded byte counted as read", "main.c", "        if ((I2C1->ISR & I2C_ISR_TXE) == 0U && sent != 0U) --sent;\n", ""),
    ("IRQ: released on any read", "main.c", "        if (range_covers(tx_start, sent, REG_SEQ)) {", "        if (1) {"),
    ("errors: flags not cleared", "main.c", "        I2C1->ICR = I2C_ICR_BERRCF | I2C_ICR_ARLOCF | I2C_ICR_OVRCF |\n                    I2C_ICR_TIMOUTCF | I2C_ICR_PECCF | I2C_ICR_ALERTCF;\n", ""),
    ("TXIS ignored when not in a read (SCL stretch)", "main.c", "        I2C1->TXDR = xfer_dir == 2U ? tx_buf[reg_ptr] : 0xFFU;", "        if (xfer_dir == 2U) I2C1->TXDR = tx_buf[reg_ptr];"),
    ("I2C: internal pull-ups enabled on PB6/PB7", "main.c", "        GPIOB->PUPDR &= ~(3U << (pin * 2U));\n        GPIOB->OSPEEDR &= ~(3U << (pin * 2U));\n        GPIOB->AFR", "        GPIOB->PUPDR |= 1U << (pin * 2U);\n        GPIOB->OSPEEDR &= ~(3U << (pin * 2U));\n        GPIOB->AFR"),
    ("I2C: wrong address 0x2C", "main.c", "#define I2C_ADDR7 0x3CU", "#define I2C_ADDR7 0x2CU"),
    ("watchdog never recovers", "main.c", "        i2c_recover();\n}", "        (void)0;\n}"),
]


def copy_tree(dst):
    for f in ["main.c", "keymap.h", "keymap.json", "example_daemon.py"]:
        shutil.copy(HERE / f, dst / f)
    shutil.copytree(HERE / "tests", dst / "tests", ignore=shutil.ignore_patterns("test_firmware", "__pycache__"))


def run_tests(d):
    # tests/test_crosscheck.py locates CSVs via parent of the copy -> link them
    for f in ["J1-stm32-all-36.csv", "keymap-stm32-105.csv"]:
        (d.parent / f).exists() or shutil.copy(FW / f, d.parent / f)
    cc = subprocess.run(["cc", "-std=c11", "-O1", "-Wall", "-Wextra", "-Itests/mock", "-isystem", str(FW / "vendor"),
                         "tests/test_firmware.c", "-o", "tests/test_firmware"], cwd=d, capture_output=True, text=True)
    if cc.returncode:
        return False, "compile error: " + cc.stderr.strip().splitlines()[-1]
    t = subprocess.run(["timeout", "60", "./tests/test_firmware"], cwd=d, capture_output=True, text=True)
    if t.returncode:
        return False, "test_firmware: " + (t.stderr.strip() or "rc=%d" % t.returncode).splitlines()[-1]
    x = subprocess.run([sys.executable, "tests/test_crosscheck.py", "./tests/test_firmware"], cwd=d, capture_output=True, text=True)
    if x.returncode:
        return False, "crosscheck: " + x.stderr.strip().splitlines()[-1][:160]
    return True, "passed"


ok = True
with tempfile.TemporaryDirectory() as tmp:
    base = Path(tmp) / "clean" / "kbd-i2c"
    base.mkdir(parents=True)
    copy_tree(base)
    passed, msg = run_tests(base)
    print(("OK    " if passed else "BAD   ") + "clean copy: " + msg)
    ok &= passed
    for n, (name, f, *pairs) in enumerate(C_MUTANTS):
        d = Path(tmp) / ("m%02d" % n) / "kbd-i2c"
        d.mkdir(parents=True)
        copy_tree(d)
        text = (d / f).read_text()
        for a, b in zip(pairs[0::2], pairs[1::2]):
            assert text.count(a) == 1, (name, a)
            text = text.replace(a, "\0MARK\0" + str(pairs.index(a)) + "\0", 1)
        for i in range(0, len(pairs), 2):
            text = text.replace("\0MARK\0" + str(i) + "\0", pairs[i + 1])
        (d / f).write_text(text)
        passed, msg = run_tests(d)
        print(("CAUGHT" if not passed else "MISSED") + " %-55s -> %s" % (name, msg))
        ok &= not passed

    # verify.py on broken artifacts
    import struct
    v = Path(tmp) / "verify"
    v.mkdir()
    blob = bytearray((HERE / "kbd-i2c.bin").read_bytes())
    default = struct.unpack_from("<I", blob, 2 * 4)[0]
    bad_vec = bytearray(blob); struct.pack_into("<I", bad_vec, 39 * 4, default)
    bad_byte = bytearray(blob); bad_byte[0x400] ^= 0x01
    (v / "vec.bin").write_bytes(bad_vec)
    (v / "byte.bin").write_bytes(bad_byte)
    src = (HERE / "main.c").read_text()
    (v / "pp.c").write_text(src.replace("GPIOB->OTYPER |= 1U << IRQ_PIN;", "GPIOB->OTYPER &= ~(1U << IRQ_PIN);"))
    (v / "flash.c").write_text(src.replace("static void iwdg_init(void)\n{", "static void iwdg_init(void)\n{\n    FLASH->KEYR = 0x45670123U;"))
    (v / "bl.c").write_text(src.replace("output_high(GPIOA, 8U);", "output_low(GPIOA, 8U);"))
    elf, good_src = str(HERE / "kbd-i2c.elf"), str(HERE / "main.c")
    for name, b, s in [("bin: I2C1 vector -> Default_Handler", v / "vec.bin", good_src),
                       ("bin: one code byte flipped (bin != elf)", v / "byte.bin", good_src),
                       ("src: PB5 push-pull", HERE / "kbd-i2c.bin", v / "pp.c"),
                       ("src: Flash unlock added", HERE / "kbd-i2c.bin", v / "flash.c"),
                       ("src: backlight PA8 low", HERE / "kbd-i2c.bin", v / "bl.c")]:
        r = subprocess.run([sys.executable, str(HERE / "verify.py"), str(b), elf, str(s)], capture_output=True, text=True)
        caught = r.returncode != 0
        print(("CAUGHT" if caught else "MISSED") + " verify.py %-45s -> %s" % (name, (r.stderr.strip().splitlines() or ["rc=0"])[-1][:120]))
        ok &= caught
    r = subprocess.run([sys.executable, str(HERE / "verify.py"), str(HERE / "kbd-i2c.bin"), elf, good_src], capture_output=True)
    print(("OK    " if r.returncode == 0 else "BAD   ") + "verify.py on the real artifacts")
    ok &= r.returncode == 0
print("PROVE_FAIL:", "ALL MUTATIONS CAUGHT" if ok else "PROBLEM")
sys.exit(0 if ok else 1)
