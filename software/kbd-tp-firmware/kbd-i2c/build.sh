#!/bin/sh
set -eu
cd "$(dirname "$0")"
TC=../toolchain-local/usr/bin
[ -x "$TC/arm-none-eabi-gcc" ] && PATH="$(cd "$TC" && pwd):$PATH" && export PATH
python3 generate.py
arm-none-eabi-gcc -mcpu=cortex-m0plus -mthumb -Os -std=c11 -Wall -Wextra -Werror \
  -ffreestanding -fno-builtin -ffunction-sections -fdata-sections \
  -fno-unwind-tables -fno-asynchronous-unwind-tables -DSTM32G0B1xx -I../vendor \
  -nostdlib -Wl,--gc-sections,--build-id=none,-Map=kbd-i2c.map -Tstm32g0b1rb.ld \
  startup.S main.c -o kbd-i2c.elf
arm-none-eabi-objcopy -O binary kbd-i2c.elf kbd-i2c.bin
arm-none-eabi-size kbd-i2c.elf
arm-none-eabi-objdump -d -h kbd-i2c.elf > kbd-i2c.disasm.txt
sha256sum kbd-i2c.bin > kbd-i2c.bin.sha256
python3 verify.py
python3 -m unittest -v test_decode.py
# Native mocked-register tests: real main.c logic + simulated I2C1 slave.
cc -std=c11 -O1 -Wall -Wextra -Werror -Itests/mock -isystem ../vendor tests/test_firmware.c -o tests/test_firmware
./tests/test_firmware
python3 tests/test_crosscheck.py ./tests/test_firmware
python3 tests/prove_fail.py | tee tests/prove_fail.log
