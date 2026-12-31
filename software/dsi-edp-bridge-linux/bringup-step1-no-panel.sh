#!/bin/sh
# TagosBook SN65DSI86 bridge, first power-up WITHOUT the panel.
# Run on NanoPi M6 as root. Panel cable must be unplugged.
# Proves: rails up, EN works, I2C through LSF0204 works, 27 MHz oscillator seen, DP PLL locks.
# Needs: i2c-tools, gpiod, and I2C4 enabled in the device tree (stock M6 image has it OFF).
# Before this script: measure TP 5V / 3V3 / 1V8 / 1V2 with a multimeter.
set -e
BUS=4; ADDR=0x2c; CHIP=gpiochip3
EN=26      # GPIO3_D2  -> BRIDGE_EN
LCDVCC=16  # GPIO3_C0  -> LCD_VCC_EN (kept 0: no panel)
BLEN=17    # GPIO3_C1  -> BL_EN      (kept 0)

[ -e /dev/i2c-$BUS ] || { echo "No /dev/i2c-$BUS: enable &i2c4 (i2c4m3_xfer) in DT first"; exit 1; }

# Hold lines: libgpiod v2 keeps the line while gpioset runs; v1 needs --mode=signal.
if gpioset --help 2>&1 | grep -q -- '--mode'; then
  gpioset --mode=signal $CHIP $LCDVCC=0 $BLEN=0 $EN=0 & G=$!; sleep 0.1; kill $G
  gpioset --mode=signal $CHIP $LCDVCC=0 $BLEN=0 $EN=1 & G=$!
else
  gpioset -c $CHIP $LCDVCC=0 $BLEN=0 $EN=0 & G=$!; sleep 0.1; kill $G
  gpioset -c $CHIP $LCDVCC=0 $BLEN=0 $EN=1 & G=$!
fi
trap 'kill $G 2>/dev/null' EXIT
sleep 0.05

echo "== 1. Bus scan (expect 2c)"; i2cdetect -y $BUS

echo "== 2. Device ID 0x00..0x08 (expect 36 38 49 53 44 20 20 20 02)"
for r in 0 1 2 3 4 5 6 7 8; do printf '%s ' "$(i2cget -y $BUS $ADDR $r)"; done; echo

V=$(i2cget -y $BUS $ADDR 0x0a)
echo "== 3. REFCLK reg 0x0A = $V (expect 0x06: 27 MHz strap, clock present on REFCLK)"

echo "== 4. DP PLL: data rate HBR 2.7G, enable PLL"
i2cset -y $BUS $ADDR 0x94 0x80
i2cset -y $BUS $ADDR 0x0d 0x01
sleep 0.02
V=$(i2cget -y $BUS $ADDR 0x0a)
echo "   0x0A = $V (expect 0x86: bit7 = DP_PLL_LOCK)"
i2cset -y $BUS $ADDR 0x0d 0x00
echo "Done. EN goes back to 0 on exit."
