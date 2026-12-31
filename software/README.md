# TagosBook — Firmware, Linux Drivers & Device Tree

> **Latest version and updates:** https://github.com/tagoslabs/tagosbook
> Firmware updates, fixes and any extra files will be published there first.

This archive contains the embedded firmware, Linux kernel/userspace drivers, and Device Tree overlays for the **TagosBook** open-hardware ARM64 laptop (NanoPi M6 / RK3588S + 3 custom PCBs).

> **Note on Power Board Firmware Status:**
> The STM32G0B1 Power & BMS firmware (`power-board-firmware/typec5v`) is currently an **early work-in-progress / active development release**. Core features (4S Li-Ion BMS protection, buck-boost USB-C PD & solar charging, A/B dual-slot live OTA updates, UART telemetry, and Linux `power_supply` integration) are running daily on the prototype, while additional refinements and edge-case tuning are still ongoing.

## Contents

1. **`power-board-firmware/`** — STM32G0B1RBT6 Power & BMS Board firmware (`typec5v`)
   - `typec5v/boot/` — Dual-slot A/B bootloader (`boot.bin` + linker script)
   - `typec5v/` — Main bare-metal C firmware (`main.c`, `pd.c`, `chg.h`, `bal.h`, `ota.h`, `blog.h`, `Makefile`), flashing/OTA docs (`FLASH.md`), and Linux OTA host updater (`host_update.py`, `pack_ota.py`)
   - `i2c-scan/vendor/` — ST/ARM CMSIS device headers required by `Makefile`

2. **`power-board-linux/`** — Linux integration for the Power & BMS Board
   - `tagos_psy.c` & `Makefile` — Out-of-tree Linux kernel `power_supply` driver exposing the custom 4S pack natively to `UPower` and desktop battery indicators
   - `tagos_bat.py` & `tagos_bat.service` — UART telemetry daemon feeding `tagos_psy`
   - `tagos_dash.py` — Live desktop diagnostics dashboard (per-cell voltages, currents, onboard NTCs, power rails)
   - `systemd/` — Graceful Linux shutdown hook (`tagos-mcu-off.service`)

3. **`dsi-edp-bridge-linux/`** — DSI-to-eDP Display Bridge (SN65DSI86) Linux configuration
   - `rk3588-nanopi6-m6-sn65dsi86.dtsi` — RK3588 Device Tree source for 4-lane MIPI-DSI to 16" 1920×1200 eDP panel
   - `udev/` & `systemd/` — Backlight permission rules and PWM backlight cleanup service

4. **`kbd-tp-firmware/`** — STM32G0 firmware for the Keyboard & Touchpad Board (`kbd-i2c`): `main.c`, build script, I2C protocol, tests and prebuilt `kbd-i2c.bin`

5. **`kbd-tp-linux/`** — Unified Keyboard & Touchpad Board Linux userspace drivers
   - `kbd-uinput/` — Keyboard daemon for the STM32G0 board at I2C 0x3C (`kbd_uinput.py`, `keymap.json`, `kbd-uinput.service`, unit tests)
   - `tp-uhid/` — I2C-HID touchpad userspace bridge (`tp_uhid.py`, `tp-uhid.service`)

## Building Power Board Firmware

Requires `arm-none-eabi-gcc` and `make`:

```bash
cd power-board-firmware/typec5v
make
```

See `power-board-firmware/typec5v/FLASH.md` for initial SWD flashing and live A/B UART OTA update instructions.
