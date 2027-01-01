# OpenFleet Command Center Desktop (Windows & Linux)

Native single-installer desktop application built with **Tauri v2** (Rust backend + OS WebView) wrapping the full OpenFleet Tactical C2 Console (`apps/c2-web`) and bundling `fleet-c2-gateway` as a managed sidecar process.

## Capabilities
- **Zero-CLI Launch:** Double-click to launch a managed local `fleet-c2-gateway` on a free loopback port and open the 3D Tactical C2 Console immediately.
- **Session & Connection Launcher (`DESKTOP` button in header):**
  - **Simulated Fleet:** Switch between `default` (4 Quads), `mixed` (6 Multi-Domain vehicles), `maritime` (4 Coastal assets), or a custom `FleetSpec` JSON manifest via native OS file dialog.
  - **Live Hardware LAN:** Run with `--with-sim false`, Zenoh router mode, peer endpoints, pluggable AEAD cipher (`chacha20`, `aes256gcm`, `noop`), and offline `MissionKeyBundle` JSON.
  - **Remote C2 URL:** Connect directly to any remote OpenFleet C2 gateway.
- **100% Air-Gapped Maps:** Cycle between Satellite, zero-network Tactical Grid (`GRID`), or a local `.pmtiles` archive served directly over HTTP byte-range requests from the embedded gateway.
- **Clean Process Lifecycle:** Persists operator profile in OS app config (`profile.json`) and cleanly terminates the sidecar gateway on window exit.

## Prerequisites

### Windows (x86_64)
- Rust toolchain (`x86_64-pc-windows-msvc`) + Node.js 22+
- Microsoft Edge WebView2 Runtime (pre-installed on Windows 10/11)

### Linux (Ubuntu / Debian x86_64)
```bash
sudo apt-get update && sudo apt-get install -y \
  libwebkit2gtk-4.1-dev build-essential curl wget file \
  libxdo-dev libssl-dev libayatana-appindicator3-dev librsvg2-dev
```

## Build Locally

1. Build the C2 Web UI and `fleet-c2-gateway` release binary:
   ```bash
   cd apps/c2-web && npm ci && npm run build && cd ../..
   cargo build --release --bin fleet-c2-gateway
   ```
2. Stage the target-triple sidecar binary into `apps/c2-desktop/binaries/`:
   - **Windows:**
     ```powershell
     Copy-Item target\release\fleet-c2-gateway.exe apps\c2-desktop\binaries\fleet-c2-gateway-x86_64-pc-windows-msvc.exe
     ```
   - **Linux:**
     ```bash
     cp target/release/fleet-c2-gateway apps/c2-desktop/binaries/fleet-c2-gateway-x86_64-unknown-linux-gnu
     ```
3. Build the native desktop executable & installers (`.msi`/`.exe` on Windows, `.AppImage`/`.deb` on Linux):
   ```bash
   cd apps/c2-desktop
   npx --yes @tauri-apps/cli@2 build
   ```
