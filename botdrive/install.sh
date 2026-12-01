#!/bin/bash
# Run on the Pi with sudo: installs the drive service and turns on the onboard Bluetooth.
set -e
D=/home/demobot/botdrive
sed -i 's/\r$//' $D/*.py $D/*.html $D/*.service
dpkg -s python3-evdev >/dev/null 2>&1 || DEBIAN_FRONTEND=noninteractive apt-get install -y python3-evdev rfkill 2>&1 | tail -2
command -v rfkill >/dev/null || DEBIAN_FRONTEND=noninteractive apt-get install -y rfkill 2>&1 | tail -1
cp $D/botdrive.service /etc/systemd/system/botdrive.service
systemctl daemon-reload
systemctl enable botdrive.service >/dev/null 2>&1
systemctl restart botdrive.service
# Onboard Bluetooth (hci0) on for remotes; leave the USB Wi-Fi dongle's Bluetooth (hci1) off
# because it shares a radio with the Wi-Fi.
for f in /sys/class/rfkill/rfkill*; do
  [ "$(cat $f/name)" = hci0 ] && rfkill unblock "${f##*rfkill}"
done
sleep 1
bluetoothctl power on >/dev/null 2>&1 || true
sleep 2
systemctl is-active botdrive.service
