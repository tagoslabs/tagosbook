# Bridge software for NanoPi M6 (draft, 2026-10-06, not tested on hardware)

- `rk3588-nanopi6-m6-sn65dsi86.dtsi`: device tree for the FriendlyElec kernel 6.1 (`nanopi6-v6.1.y`),
  M6 file `rk3588-nanopi6-rev0a.dts`. DSI0 + I2C4 + PWM10 are OFF in the stock M6 image; this turns them on,
  adds `ti,sn65dsi86` at 0x2C with `edp-panel` on its AUX bus, panel 3.3 V on GPIO3_C0, backlight on PWM10 (1 kHz) + GPIO3_C1.
  DSI1 (YX35) is switched off because both want display port vp2.
- `bringup-step1-no-panel.sh`: first power-up without the panel. Reads the chip ID, checks the 27 MHz clock and DP PLL lock.
  For this step keep the driver from grabbing EN: `echo blacklist ti_sn65dsi86 > /etc/modprobe.d/tagos-bridge.conf`.

Important: the chip's color-bar test pattern goes out over eDP and needs link training with a real panel
(datasheet 8.4.5.11: VSTREAM_ENABLE + COLOR_BAR_EN + ML_TX_MODE = Normal). Without the panel the test is step 1 only.
Step 2 (color bars on the N62 over I2C, no DSI needed) is the next script.

Panel notes: N62 PWM must be 200..2000 Hz (FriendlyElec default 25000 ns = 40 kHz is out of spec).
panel-edp has no entry for BOE 0x0a30 (N62); generic edp-panel works with a warning; optional entry
`EDP_PANEL_ENTRY('B','O','E',0x0a30,&delay_200_500_e80,"NE160WUM-N62")`.
