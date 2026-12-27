# Botbox Pi

Pi-side drive controls, gamepad pairing, live wheel-speed monitor, Wi-Fi failover, and systemd units for Swope Bot.

| Path | Purpose |
| --- | --- |
| `botdrive/` | Python drive service, browser controls, gamepad reconnect, and LEDs |
| `bin/bot-speed` | Read-only terminal monitor for encoder RPM and drive modes |
| `network/` | Internet checks and NetworkManager Wi-Fi failover |
| `provisioning/` | One-time Tailscale enrollment helper |
| `services/` | Systemd unit files from the Pi |

The drive service reads optional machine settings from `botdrive/config.json` on startup. `botdrive/config.example.json` shows the speed levels in RPM per wheel. Keep local configuration, Wi-Fi credentials, and Tailscale keys on the Pi.

The monitor reads the drive service at `http://127.0.0.1/status`. Run `bin/bot-speed` in a terminal on the Pi or pass `--once` for one reading.

## Control timing

The motor scheduler runs at 40 Hz with a time-based acceleration limit. Wheel feedback runs at 20 Hz while armed. Full health checks and disarmed polling run at 2 Hz. Each complete sample reports whole `rpm` for the existing controls and `odom_rpm` at the driver's 0.1 RPM resolution for odometry. Both share one sample ID and acquisition time. Measure completed iterations using changes in `drive_ticks` and `drive_skipped_slots` within the same `drive_generation`.

Run `python3 -m unittest discover -s botdrive/offline` for the isolated motor timing tests. The harness uses a fake CAN driver. The [40 Hz UWB settings](provisioning/uwb-40hz.md) apply to all three boards. The [Arducam rule](provisioning/85-botbox-arducam.rules) sets the exposure for 60 Hz lighting.
