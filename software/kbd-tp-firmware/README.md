# Keyboard & touchpad board firmware (kbd-tp-v2)

`kbd-i2c/kbd-i2c.bin` is the STM32G0 firmware running on the kbd-tp-v2 board in TagosBook.
It scans the ThinkPad E16 key matrix and acts as an I2C slave at `0x3C` on the NanoPi M6 `i2c-8` bus.
The Linux side is in [../kbd-tp-linux](../kbd-tp-linux) (`kbd-uinput` and `tp-uhid`).

Flash over SWD (J5: 3.3V, SWDIO, GND, SWCLK, NRST), for example:

    st-flash write kbd-i2c/kbd-i2c.bin 0x08000000

Source: [kbd-i2c/main.c](kbd-i2c/main.c), I2C register protocol: [kbd-i2c/PROTOCOL.md](kbd-i2c/PROTOCOL.md).
Build with `arm-none-eabi-gcc`: run `kbd-i2c/build.sh` (CMSIS headers are in [vendor/](vendor/)).
