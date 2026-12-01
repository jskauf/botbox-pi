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
