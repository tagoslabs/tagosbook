# kbd-uinput

Userspace-демон: клавиатура TagosBook (плата kbd-tp-v2, STM32G0B1, прошивка `kbd-i2c`) → обычная Linux-клавиатура на NanoPi M6 через `/dev/uinput`. Только userspace: без правок DT, загрузки и SD.

## Протокол (по `kbd-i2c/main.c`)
- I2C slave 7-bit `0x3C`, шина M6 `/dev/i2c-8`. Один обмен: write `0x00`, repeated start, read 24 байта (`REG_SIZE=0x18`).
- `0x00 'K'`, `0x01 'B'`, `0x02` version=1, `0x03` seq, `0x04` flags (FN=1, GHOST=2, PAD=4), `0x05..0x12` bitmap 105 клавиш (индекс i = байт i/8, бит i%8), `0x13/0x14` счётчик сканов, `0x15` keycount=105, `0x16` debounce, `0x17` checksum = XOR байтов `0x00..0x16`.
- Опрос 200 Гц, IRQ не используется. Чтение блока, содержащего seq, «подтверждает» его в прошивке.

## Поведение
- Раскладка: `keymap.json` (копия из `kbd-i2c`), имена Teensy → Linux `KEY_*` зашиты в таблице в `kbd_uinput.py`.
- Fn (idx 66) отдаётся как `KEY_FN`. Слой как на Teensy (`E16_Full_HID`): без FnLock F1–F12 обычные, `Fn+Fx` = mute / vol−/+ / mic (`F20`) / яркость−/+ / Super+P / `F24` / PrtSc / Super+Shift+S / Super+Tab / bookmarks. `Fn+стрелки` = Home/End/PgUp/PgDn. `Fn+Esc` = FnLock (файл `/var/lib/kbd-uinput/fnlock`). idx 101 → `KEY_CALC`, idx 104 → `KEY_SLEEP`. `Fn+Space` глотается (подсветка — GPIO kbd-tp, не Linux).
- Numpad `(` `)` (idx 102/103) → Shift+9 / Shift+0 (как в старой Teensy-прошивке; Shift добавляется, только если не зажат).
- Copilot → `KEY_MENU`. Ghost-флаг: пока выставлен, новые нажатия игнорируются, отпускания проходят.
- Ошибка чтения/magic/checksum/version: повтор; после 25 подряд плохих чтений (~125 мс) все клавиши отпускаются, дальше опрос раз в 0.5 с до восстановления.
- Автоповтор делает ядро (EV_REP).

## Запуск
```
# проверка без uinput (печатает события):
python3 /opt/kbd-uinput/kbd_uinput.py --dry-run
# как сервис:
systemctl start kbd-uinput
```
Деплой на M6 (root@192.168.1.231, только rootfs): `/opt/kbd-uinput/{kbd_uinput.py,keymap.json}`, юнит `/etc/systemd/system/kbd-uinput.service`. Юнит НЕ включён (`enable` не делался) и не запущен до прошивки `kbd-i2c` в STM32. Включить автозапуск: `systemctl enable --now kbd-uinput`. Остановить: `systemctl stop kbd-uinput`.

## Тесты
`python3 -m unittest discover -s tests -v` (синтетические блоки регистров, evdev не нужен).
