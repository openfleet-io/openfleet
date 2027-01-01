# OpenFleet Phase 3 Hardware Bring-Up Guide

This guide walks through deploying OpenFleet onto a physical reference drone kit (Pixhawk 6C + NVIDIA Jetson Orin Nano or Raspberry Pi 5 + LTE/RF mesh radio) with zero cloud dependencies.

## 1. Reference Hardware Bill of Materials
- **Airframe & Autopilot:** Holybro X500 v2 (or equivalent quad/VTOL) with Pixhawk 6C running **PX4 v1.15+** or **ArduCopter 4.5+**.
- **Companion Computer:** NVIDIA Jetson Orin Nano (8 GB, JetPack 6 / Ubuntu 22.04 ARM64) or Raspberry Pi 5 (Ubuntu 24.04 ARM64).
- **Autopilot Link:** Pixhawk `TELEM2` wired to Jetson UART (`/dev/ttyTHS1`, 921600 baud) or USB-C MAVLink (`/dev/ttyACM0`, 115200 baud).
- **Datalinks:** LTE USB modem (WireGuard VPN to Base C2) and/or local RF mesh radio (Doodle Labs Mesh Rider / Wi-Fi HaLow on `bat0` / `wlan0`).

## 2. Flight Controller Pre-Flight Parameters

### PX4 v1.15+
- `MAV_1_CONFIG = TELEM 2`, `MAV_1_MODE = Onboard`, `SER_TEL2_BAUD = 921600`
- `COM_RCL_EXCEPT = 4` (allow Offboard mode without RC stick during supervised bench tests; keep RC safety kill switch active outdoors)
- `COM_OF_LOSS_T = 2.0` (automatic Hold/RTL if companion link drops)

### ArduCopter 4.5+
- `SERIAL2_PROTOCOL = 2` (MAVLink 2), `SERIAL2_BAUD = 921` (921600 baud)
- `SYSID_THISMAV = 1` (unique integer per aircraft: 1, 2, 3, ...)
- `FS_GCS_ENABLE = 1` (Return-to-Launch on GCS/companion heartbeat loss)

## 3. Offline Key Provisioning ("Mission Fill")
Run on the Field Base laptop prior to flight:
```bash
cargo run --release --bin fleet-keygen -- \
  --mission-id field-op-01 \
  --cipher aes256gcm \
  --out mission_keys.json
```
Copy `mission_keys.json` over USB or local SSH to `/opt/openfleet/keys/mission_keys.json` on each companion computer and the Base C2 station (`chmod 600`).

## 4. Build, Sign & Stage ARM64 Edge Binary (Air-Gapped A/B OTA)
Cross-compile `fleet-edge-agent` and `fleet-ota-cli` for `aarch64-unknown-linux-gnu` (automated in `.github/workflows/ci.yml`):
```bash
cargo build --release --target aarch64-unknown-linux-gnu --bin fleet-edge-agent --bin fleet-ota-cli
```
Sign the ARM64 binary on the Base Station with your release Ed25519 key:
```bash
fleet-ota-cli sign \
  --binary target/aarch64-unknown-linux-gnu/release/fleet-edge-agent \
  --version 0.6.0 \
  --arch aarch64-unknown-linux-gnu \
  --signing-key-hex <64-hex-char-ed25519-privkey> \
  --out-manifest fleet-edge-agent.manifest.json
```
Stage into the drone's inactive A/B slot:
```bash
fleet-ota-cli stage \
  --ota-root /opt/openfleet/ota \
  --manifest fleet-edge-agent.manifest.json \
  --binary fleet-edge-agent \
  --verifying-key-hex <64-hex-char-ed25519-pubkey>
```

## 5. Install Systemd Watchdog & Launch Field Base
1. Copy [deploy/ota-watchdog.sh](../deploy/ota-watchdog.sh) to `/opt/openfleet/ota-watchdog.sh` (`chmod +x`).
2. Copy [deploy/systemd/fleet-edge-agent.service](../deploy/systemd/fleet-edge-agent.service) to `/etc/systemd/system/`, set your site's `--origin-lat`, `--origin-lon`, `--origin-alt`, `--drone-id`, and `--zenoh-connect` IP, then enable:
   ```bash
   sudo systemctl daemon-reload
   sudo systemctl enable --now fleet-edge-agent
   ```
3. On the Field Base laptop, launch `fleet-c2-gateway` in Zenoh router mode with the exact same `--origin-lat/lon/alt` and `--keys`:
   ```bash
   fleet-c2-gateway \
     --bind 0.0.0.0:8080 \
     --base-id base-alpha \
     --with-sim false \
     --keys mission_keys.json \
     --zenoh-router \
     --zenoh-listen tcp/0.0.0.0:7447 \
     --origin-lat 37.4275 --origin-lon -122.1697 --origin-alt 30.0 \
     --web-dir apps/c2-web/dist
   ```

## 6. Mandatory Props-Off Bench Checklist
1. **Props removed.** Confirm live telemetry appears in the C2 UI (`GPS`, battery voltage, mode).
2. Verify **SafetyEnergyGuard** rejects a waypoint placed outside `--geofence-radius-m` or inside a drawn Keep-Out No-Fly Zone.
3. Verify **Hold / RTB** responds cleanly via `COMMAND_ACK`, and unplugging telemetry triggers autopilot failsafe RTL.
4. Only after props-off checks pass, conduct a tethered/clear-field single-drone hover test with an active RC safety pilot kill switch.
