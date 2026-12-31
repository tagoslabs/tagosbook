# Как лить `typec5v` (канон, плата #2)

Живой журнал: [../../BRINGUP-LOG.md](../../BRINGUP-LOG.md). Не угадывать процедуру по старым разделам v7–v38.

## Обычные правки приложения — OTA с M6, Linux не гасить

На чипе: **boot v39** (страницы 0–6), слот **B v74 seq 7** (`0x08012000`), слот **A v73 seq 6** (откат, `0x08004000`). v74: кнопка при живом DSG только SYS_EN; Stop ещё WKUP6 PB5. ST-Link для Stop не нужен: live OPTR `IWDG_STOP=1`. Следующий OTA **seq 8**, неактивный слот (сейчас A). Не лить factory `typec5v.bin` поверх слотов. META держит max seq даже если слот битый — `OTA_SEQ` если JSON `ota_seq` меньше.

С NanoPi (SSH `nanopi`, `root@`, `/dev/ttyS6` = J16 / USART1):

```bash
cd /path/to/typec5v   # оба слота рядом
OTA_FAST=1 python3 host_update.py /dev/ttyS6 typec5v_slot0.bin typec5v_slot1.bin
```

`host_update.py` сам стопит `tagos_bat` (UART занят JSON), после OTA поднимает снова. Иконка батареи в GNOME на секунды пропадает — штатно.

Ожидание: `{"update":"ok"}`, `REBOOT`, **GNOME/`gnome-shell` жив**, `sys_on=1`, JSON `ota_seq` +1. Не `systemctl start gdm`. Не `CC_EN` (Q34 → `OVRD_ALERT` → Linux гаснет).

## Живая RAM без ST-Link (Linux жив, v44+)

Тот же снимок `g` (2336 Б), что OpenOCD `mdw 0x20000000 584`:

```bash
python3 dump_ram.py /dev/ttyS6 ram.txt
python3 decode_typec12.py ram.txt
```

`dump_ram.py` стопит `tagos_bat` на секунды. Пока M6 мёртв — J16 с Linux не прочитать.

## Чёрный ящик (цепочка на диване)

Два слоя, не 1 Гц во flash:

1. **Linux, уже на v43:** `tagos_bat` пишет каждый JSON в `/var/log/tagos-pwr.jsonl` (fsync на строку, ротация 16 МиБ + `.1`). Это TTF / `pack_ma` / `chg_in` за сессию. После падения, пока SD жива: `tail -20 /var/log/tagos-pwr.jsonl`. Живой экран (не ST-Link, UART не трогает): `python3 /usr/local/sbin/mon_pwr.py`.
2. **MCU v44+:** `enter_fault` пишет 32 Б в конец страницы 7 (`0x08003F00`, 8 записей, magic `BLG1`). Живёт после J4. JSON: `sys_stat`, `sc2`, `chg_reason`, `ce_block`, `gpio_in`/`gpio_out`, `last_fault` / `last_sys_stat` / `last_t`. Без Linux: OpenOCD `mdw 0x08003F00 64` без halt.

Следующий OTA **seq 8** (слот A). На чипе v74 seq 7. jsonl пишет `wake_src`/`wake_n`; `last_fault` во flash с v44. Счётчик % во flash с v49 — не 1 Гц. v70+ не пишет его, если тело слота заходит на страницу `0xD000`.

## ST-Link — только эти случаи

- пустой чип / первая заливка: `typec5v.bin` factory 128 КБ
- смена **boot** (OTA страницы 0–6 не трогает)
- `SYS_EN` сел, Linux мёртв, отката слота мало

Живое чтение: OpenOCD `init` + `mdw 0x20000000 584` **без halt**. Не `st-info --probe`, не `st-flash` на живой плате — сажают MCU. RAM/`mww`/flash — только если Стас явно сказал писать.

## Не делать

- лить app ST-Link «потому что так раньше»
- OTA без `OTA_FAST=1` на v41+ (полный 115200)
- включать BQ76920 `CC_EN`
- стирать boot / лить не в свободный слот
- halt MCU кроме явной прошивки flash
