#!/bin/sh
# GNOME Power Off: send POWEROFF while ttyS6 still exists.
# TAGOS_PWR_FORCE=1 — unit WantedBy=poweroff.target (not reboot, not OTA).
# Else: only if poweroff/halt is the job (immediate GNOME has no scheduled file).
# OTA `systemctl stop tagos_bat` has neither — SYS_EN stays.
if [ "$TAGOS_PWR_FORCE" != 1 ]; then
  jobs=$(systemctl list-jobs --plain --no-legend --no-pager 2>/dev/null || true)
  echo "$jobs" | grep -q 'reboot.target\|kexec.target' && exit 0
  if ! echo "$jobs" | grep -q 'poweroff.target\|halt.target'; then
    f=/run/systemd/shutdown/scheduled
    [ -r "$f" ] || exit 0
    mode=$(sed -n 's/^MODE=//p' "$f" | tr -d '\r')
    case "$mode" in
      poweroff|halt) ;;
      *) exit 0 ;;
    esac
  fi
fi
[ -c /dev/ttyS6 ] || exit 0
stty -F /dev/ttyS6 115200 raw -echo clocal cread cs8 -parenb -cstopb ignbrk -ixon -ixoff 2>/dev/null || true
printf 'POWEROFF 8\n' > /dev/ttyS6 2>/dev/null || true
exit 0
