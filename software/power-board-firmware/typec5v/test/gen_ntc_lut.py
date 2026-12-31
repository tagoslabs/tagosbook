#!/usr/bin/env python3
"""Generates the NTC_LUT table of calc.h: 12-bit ratiometric ADC reading x 16 of a 10 k pull-up / MF52A103F3950 NTC divider
(raw / 4095 = R / (R + 10 k), R = 10 k x exp(3950 x (1 / T - 1 / 298.15))) every 2.5 C from -40 C to +150 C, and checks the
interpolation error against the exact Beta formula over every ADC code.   python3 test/gen_ntc_lut.py [--check]"""
import math, sys
B, T0, R0, FS = 3950.0, 298.15, 10000.0, 4095
T_MIN, T_STEP, N = -40.0, 2.5, 77

def raw16(t_c):
    x = math.exp(B * (1.0 / (t_c + 273.15) - 1.0 / T0))
    return round(16.0 * FS * x / (1.0 + x))

def exact_c10(raw):
    r = R0 * raw / (FS - raw)
    return (1.0 / (1.0 / T0 + math.log(r / R0) / B) - 273.15) * 10.0

tbl = [raw16(T_MIN + T_STEP * i) for i in range(N)]
assert all(a > b for a, b in zip(tbl, tbl[1:])) and tbl[0] <= 0xFFFF

def lut_c10(raw):
    v = raw * 16
    if v > tbl[0] or v < tbl[-1]: return None
    i = 0
    while i < N - 2 and tbl[i + 1] >= v: i += 1
    a, b = tbl[i], tbl[i + 1]
    num = (a - v) * 25
    return -400 + 25 * i + (num + (a - b) // 2) // (a - b)

if "--check" in sys.argv:
    worst = 0.0; wr = 0
    for raw in range(1, FS):
        l = lut_c10(raw)
        if l is None: continue
        e = abs(l - exact_c10(raw))
        if e > worst: worst, wr = e, raw
    print("max |LUT - exact Beta| = %.3f x 0.1 C at raw %d (every ADC code inside the table)" % (worst, wr))
else:
    print("static const uint16_t ntc_lut16[NTC_LUT_N] = {")
    for i in range(0, N, 8):
        print("    " + ", ".join("%5d" % v for v in tbl[i:i + 8]) + ",")
    print("};")
