# TagosBook

A 16" off-grid Linux laptop with a 432 Wh battery, solar charging and three custom PCBs, designed and built by Stanislav (Tagos Labs).

This repo is the documentation hub for the project. Everything is collected here and kept up to date.

## Specs
- NanoPi M6 (RK3588S, 32 GB RAM) running Debian Linux
- 16" BOE NE160WUM-N62 eDP panel, 1920x1200 @ 60 Hz
- ThinkPad E16 backlit keyboard and Framework touchpad
- 4S6P 21700 battery pack, 30 Ah / 432 Wh
- Solar input up to 200 W (XT60, hardware MPPT), USB-C PD input up to 100 W, two USB-C PD outputs up to 60 W each
- 3D-printed enclosure designed in FreeCAD
- Weight: ~3.3 kg (7.3 lbs)
- Runtime: about 35 to 60+ hours, depending on load

## Custom boards
| Board | What it does | Files |
|---|---|---|
| DSI to eDP bridge | SN65DSI86 bridge for the 16" panel and backlight | [dsi-edp-bridge](https://github.com/tagoslabs/dsi-edp-bridge) |
| Keyboard and touchpad controller | STM32G0, ThinkPad E16 keyboard and Framework touchpad over I2C | [software/kbd-tp-linux](software/kbd-tp-linux) |
| Power and BMS board | STM32G0B1 + BQ25756 + BQ76920, solar MPPT, USB-C PD in and out | [tagos-power-board](https://github.com/tagoslabs/tagos-power-board) |

FreeCAD case file: [case/TagosBook.FCStd](case/TagosBook.FCStd)

Schematics, PCB layouts and BOMs (auto-synced from EasyEDA Pro, always the latest version): [OSHWLab project page](https://oshwlab.com/tagoslabs/project_jfepxtgx)

Firmware, Linux drivers and device tree for all three boards: [software/](software/)

## Assembly & Bring-up
1. Print the case parts from the FreeCAD file in [case/](case/) (I print in ABS and ASA on a QIDI Max4, filament shrinkage 99.3%).
2. Order the three boards from JLCPCB using the EasyEDA Pro files and BOMs from the OSHWLab project.
3. Display bridge: connect it to the NanoPi M6 DSI0 connector with the 30-pin FFC, and the panel with the eDP cable. LED1 lights only when the panel cable is inserted the right way. Check the 3.3 V, 1.8 V and 1.2 V rails on the test points with a multimeter before connecting the panel. Then enable the bridge in the Linux device tree (files: [dsi-edp-bridge](https://github.com/tagoslabs/dsi-edp-bridge)).
4. Keyboard and touchpad board: connect the ThinkPad E16 keyboard FFC and the Framework touchpad, then wire the board to the NanoPi 30-pin GPIO header (I2C, interrupt, power from the power board 5 V rail). Install the kbd-uinput and tp-uhid services.
5. Power board: connect the battery pack, then the NanoPi and display bridge outputs, fans and the power button. Connect the UART to the NanoPi, install the tagos_bat service so GNOME shows the battery, and update firmware over UART with the OTA tool ([tagos-power-board](https://github.com/tagoslabs/tagos-power-board)).
6. Test charging with a USB-C PD charger first, then a solar panel on the XT60 input, and watch the values on the dashboard.

## Videos
- Working demo, solar test, bench test and teardown: https://youtu.be/zfzZ9QTfXzE
- How the 3 boards work, block by block: https://youtu.be/JYrIBIDANk0

## Sponsored by EasyEDA

<a href="https://easyeda.com"><img src="docs/easyeda-logo.png" alt="EasyEDA" width="400"></a>

All three custom boards were designed in EasyEDA Pro and manufactured by JLCPCB, with support from EasyEDA for the [EasyEDA Spark 2026](https://oshwlab.com/activities/easyeda-spark-2026) contest.

## License
Hardware design: CC BY-NC-SA 4.0. You can study it and build one for yourself; commercial use or resale needs my permission.
