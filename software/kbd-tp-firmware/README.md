# Keyboard & touchpad board firmware (kbd-tp-v2)

`kbd-i2c.bin` is the STM32G0 firmware running on the kbd-tp-v2 board in TagosBook.
It scans the ThinkPad E16 key matrix and acts as an I2C slave at `0x3C` on the NanoPi M6 `i2c-8` bus.
The Linux side is in [../kbd-tp-linux](../kbd-tp-linux) (`kbd-uinput` and `tp-uhid`).

Flash over SWD (J5: 3.3V, SWDIO, GND, SWCLK, NRST), for example:

    st-flash write kbd-i2c.bin 0x08000000

Firmware source will be added here.
