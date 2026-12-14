#!/usr/bin/env bash
# swope-bot: keep looking for the paired "Game-pad" remote (2026-11-25, Momo), like
# the wheels bot does. BlueZ already reconnects a bonded BLE remote by itself; this
# is the safety net: whenever the remote's input device is missing it makes sure the
# ONBOARD Bluetooth adapter is powered (hci numbers swap between boots, so it is
# picked by address) and asks it to connect. It never pairs anything new.
M=E4:17:D8:6D:79:AB      # 8BitDo Micro (shows as Pro Controller), paired 2026-12-11
C=2C:CF:67:98:24:01      # onboard adapter (the USB Wi-Fi dongle's adapter stays off)
log() { echo "$(date +%T) $*"; }
up() { grep -q 'Name="Pro Controller"' /proc/bus/input/devices; }
was_up=0
while true; do
  if up; then
    [ $was_up = 0 ] && log "remote connected"; was_up=1
    sleep 4; continue
  fi
  [ $was_up = 1 ] && log "remote gone - looking for it"; was_up=0
  { echo "select $C"; echo "power on"; sleep 1; echo "connect $M"; sleep 9; echo "quit"; } \
    | timeout 20 bluetoothctl >/dev/null 2>&1
  sleep 3
done
