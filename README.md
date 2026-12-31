# OpenFleet

**Hardware-Agnostic Autonomous ISR Drone Fleet, DDIL Mesh & Offline-First C2 Platform**

[![License: Apache-2.0](https://img.shields.io/badge/License-Apache_2.0-blue.svg)](LICENSE)
[![Rust](https://img.shields.io/badge/Core-Pure_Rust-orange.svg)](Cargo.toml)
[![Tests](https://img.shields.io/badge/Tests-32_Rust_%2B_5_Python_Passing-brightgreen.svg)](.github/workflows/ci.yml)
[![Protocol](https://img.shields.io/badge/Transport-Eclipse_Zenoh_%2B_Protobuf_v3-purple.svg)](proto/fleet-proto/proto/fleet/v1/entity.proto)

OpenFleet is an open-core, software-only autonomy and Command-and-Control (C2) platform that turns off-the-shelf PX4/ArduPilot drones into coordinated multi-aircraft fleets capable of operating **with cellular, without cellular (DDIL RF mesh + airborne relay), and under simulated GPS jamming**.

![OpenFleet Live Tactical C2 Console](docs/assets/c2_live_console.png)

*Live OpenFleet C2 Console coordinating 4 autonomous drones with deconflicted altitude lanes, multi-drone fused ISR tracks with provenance lineage, a dynamic crimson Keep-Out No-Fly Zone synced straight into every aircraft's SafetyGuard, external ADS-B air-traffic awareness, and an offline AI Mission Copilot.*

---

## Why OpenFleet?

- **Pure Rust Single-Binary Edge Core:** Low-level stabilization remains on commodity PX4/ArduPilot flight controllers behind an async `FlightController` trait (`MockSimController` for 30-second simulation, `MavlinkController` for MAVLink v2 UDP/TCP/UART hardware).
- **Brokerless DDIL Mesh (Eclipse Zenoh):** Zero cloud broker dependency. Supports LTE/Starlink, 200m local RF mesh, 88m autonomous Airborne Comms Relays, Pop-Up Climb-to-Transmit (`POP_UP_SYNC`), P0 store-and-forward outbox, and Last-Write-Wins CRDT state sync.
- **Pluggable Zero-Trust Offline Security:** Algorithm-agile `PayloadCipher` trait (**ChaCha20-Poly1305 AEAD** default, **AES-256-GCM AEAD** FIPS-ready, or **No-Op** for hardware Type-1/MANET radios) with a 2-byte authenticated `[suite_id || key_epoch]` wire header bound to Zenoh topics as AAD, pluggable `CommandSigner` / `CommandVerifier` traits (**Ed25519** default, extensible to ECDSA P-256 / HSM / Post-Quantum ML-DSA), sliding-window `ReplayGuard`, monotonic geo-distributed `AuthorityLease` handoffs, offline `fleet-keygen` bundles, and one-click mid-mission node revocation.
- **Composable Entity-Component World Model & Defense/Commercial Interop:** Inspired by modern mesh C2 platforms (`fleet.v1.Entity` with 16 optional components), including first-class `GeoShape` Keep-Out No-Fly Zones, declarative `TaskCatalog` + `TaskStatus` lifecycle (`POST /api/tasks`), multi-sensor `Provenance` lineage, an Open Integration API (`POST /api/entities/publish`) for 3rd-party sensors/ADS-B feeds, ATAK Cursor-on-Target (CoT) XML (`extensions/cot-bridge`), and a pure-Rust **MISB ST 0601.19 (STANAG 4609) KLV** binary metadata encoder (`extensions/misb-klv`).
- **Power-Aware Safety, Airspace Routing & BVLOS Readiness:** Physics-based wind- and temperature-aware `SafetyEnergyGuard` with **2D visibility-graph NFZ detour routing**, automated **ADS-B Detect-and-Avoid (DAA)** 3D CPA right-of-way yielding (FAA Part 108 BVLOS), **Zero-Gap Predictive Relief-on-Station** (auto-dispatching standby relief drones before an active tracker hits RTB), 0W propulsion `PerchAndStare` sentinel mode, decentralized CBBA lane reallocation on aircraft loss, `NavSupervisor` GPS-jamming failover (`GPS_STD -> VIO_OPTICAL -> TERRAIN_MATCHED`), and Foxglove-compatible **MCAP** flight logs.
- **Edge AI Vision Sidecar (`perception/`):** Hardware-agnostic ONNX Runtime YOLOv8/v11 object detector with camera-pose WGS84 ray-cast geo-projection, IoU multi-object tracking, and compact (`<=64 KB`) JPEG target thumbnails rendered live inside the C2 console.

---

## 60-Second Quickstart

### Option A: Docker Compose (Zero Local Toolchain Needed)
```bash
docker compose up --build
```
Open **`http://127.0.0.1:8088/`** (or `:5173` in local dev) to launch the tactical C2 console.

### Option B: Native Local Development (Rust + Node.js)

**Terminal 1: C2 Gateway + 4 Simulated DDIL Autonomous Drones**
```bash
cargo run --bin fleet-c2-gateway -- --bind 127.0.0.1:8080 --base-id base-alpha --with-sim
```

**Terminal 2: Tactical C2 Web UI**
```bash
cd apps/c2-web
npm install
npm run dev
```

Open **`http://127.0.0.1:5173/`** and try the live workflows:
1. Click **QUICK LAUNCH: DEMO ISR SECTOR** (or type a plain-English mission into the bottom **Offline AI Mission Copilot** bar).
2. Click **CELLULAR ON** to trigger a **Cellular Blackout**, then click **Deploy 88m Airborne Comms Relay** to watch a magenta 2-hop relay bridge form automatically.
3. Click **Draw No-Fly Zone** on the map (or run the 3rd-party Python SDK script below) to sync a live Keep-Out zone straight into every drone's onboard `SafetyEnergyGuard` and watch aircraft compute automatic 2D visibility-graph detours around it.
4. Click **Manned Heli (DAA)** to inject a live converging manned helicopter (`MEDEVAC-1`) and watch affected drones execute automated 3D CPA lateral + descent right-of-way yielding, click **MISB 0601 KLV** to inspect live STANAG 4609 binary metadata packets, click **GNSS NOMINAL** for simulated GPS jamming (`VIO -> TRN` failover), or click fault/revoke icons on any drone card to trigger **CBBA self-healing**.

### Inject 3rd-Party Sensors & No-Fly Zones (Python SDK)
With `fleet-c2-gateway` running, inject an external UTM No-Fly Zone and a crewed ADS-B helicopter (`MEDEVAC-1`) in ~20 lines of zero-dependency Python:
```bash
python sdk/python/example_third_party_sensor.py
```

### Run Tests & Offline Key Provisioning
```bash
# Run full workspace test suite (32 Rust + 5 Python tests, zero Clippy/Ruff/ESLint warnings)
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
python -m unittest discover -s sdk/python -v
python -m unittest discover -s perception -p "test_*.py" -v

# Provision a 24h offline Mission Key Bundle (supports --cipher chacha20 | aes256gcm | noop)
cargo run --bin fleet-keygen -- --mission-id op-alpha --cipher aes256gcm --out logs/mission_keys.json

# Launch single-origin gateway (serves built React UI + 4 simulated DDIL drones with auto-recharge)
cargo run --bin fleet-c2-gateway -- --bind 127.0.0.1:8080 --cipher aes256gcm --with-sim true --web-dir apps/c2-web/dist

# Fly real multi-drone ArduCopter SITL (2 containers on TCP 5760/5770) with explicit Zenoh router peering
docker compose -f sim/docker-compose.sitl.yml up -d
cargo run --bin fleet-c2-gateway -- --with-sim false --keys logs/mission_keys.json --zenoh-router --zenoh-listen tcp/0.0.0.0:7447
cargo run --bin fleet-edge-agent -- --drone-id drone-1 --fc mavlink --autopilot ardupilot --mavlink tcpout:127.0.0.1:5760 --keys logs/mission_keys.json --zenoh-connect tcp/127.0.0.1:7447
```

---

## Architecture & Documentation

- **Full Technical Specification (PDF):** [docs/TECHNICAL_ARCHITECTURE.pdf](docs/TECHNICAL_ARCHITECTURE.pdf)
- **Markdown Architecture Reference:** [docs/TECHNICAL_ARCHITECTURE.md](docs/TECHNICAL_ARCHITECTURE.md)
- **Wire Protocol Definitions:** [entity.proto](proto/fleet-proto/proto/fleet/v1/entity.proto) and [command.proto](proto/fleet-proto/proto/fleet/v1/command.proto)

### Monorepo Layout (Open-Core Boundary)
```text
.
├── proto/fleet-proto/      # [Apache-2.0] Entity-Component Protobuf v3 schema (16 components)
├── crates/                 # [Apache-2.0] Core Rust workspace
│   ├── common/             # WGS84<->ENU math, HLC, CRDT EntityStore, Planner + NFZ Detour, CBBA, Fusion, AEAD/Ed25519
│   ├── mock-sim/           # 30-second kinematic 3D drone physics (wind, LiPo curve, 0W Perch-and-Stare, dock recharge)
│   ├── net-chaos/          # DDIL multi-bearer RF topology & GPS-jamming/fault simulator
│   ├── edge-agent/         # FlightController trait (MockSim + MAVLink v2), SafetyEnergyGuard, ADS-B DAA, NavSupervisor, MCAP
│   └── c2-gateway/         # Axum REST/WS C2 server, Open Integration API, Zero-Gap Relief, Geo-Lease, Thumbnails, Copilot
├── extensions/             # Modular extensions: cot-bridge (ATAK CoT XML) & misb-klv (MISB ST 0601.19 / STANAG 4609)
├── apps/c2-web/            # [Apache-2.0] React 19 + TypeScript + MapLibre GL + Deck.gl tactical HUD
├── perception/             # [Apache-2.0] ONNX Runtime YOLOv8/v11 edge perception sidecar, WGS84 ray-cast, IoU tracker
├── sdk/python/             # [Apache-2.0] Zero-dependency Python SDK & 3rd-party sensor examples
├── sim/linux-setup/        # PX4 SITL + Gazebo Harmonic setup guide
└── docs/                   # Technical Architecture Specification (LaTeX, PDF, Markdown)
```

---

## Roadmap

- **Phase 0-2 + Autonomy/BVLOS Safety Bundle + Multi-Drone SITL (Completed & Live):** Pure-Rust core, 4-drone DDIL simulator with home-dock auto-recharge, pluggable AEAD (`ChaCha20-Poly1305` / `AES-256-GCM` / `No-Op`) + pluggable command signing (`Ed25519`), CBBA self-healing, multi-drone Track Fusion with provenance & live **ONNX YOLO Edge Vision** thumbnails (`perception/`), dynamic `GeoShape` No-Fly Zones with **2D visibility-graph detour routing**, automated **ADS-B DAA** manned-aircraft yielding, **Zero-Gap Predictive Relief-on-Station**, generic `POST /api/tasks`, Open Integration API, Offline AI Mission Copilot, `Hold All` / `Stop & Reset`, verified 4-drone cross-machine **ArduCopter SITL** flight + `BASE-BRAVO` `LEASE #2` failover, `NavSupervisor` simulated jamming failover, ATAK CoT XML + **MISB ST 0601.19 KLV** export, and Foxglove MCAP logging.
- **Phase 3 (Next):** Outdoor flight validation on COTS reference hardware (Pixhawk 6C + Jetson Orin Nano + LTE/RF mesh), WebRTC/H.265 ISR video streaming paired with MISB ST 0601 KLV, and signed air-gapped A/B OTA updates.
- **Phase 4 (Planned):** Live stereo VIO (`cuVSLAM`/`ORB-SLAM3`) and GISNav-style Terrain-Relative Navigation under real RF/GNSS jamming.

---

## Contributing & Security

- Contributions are welcome! See [CONTRIBUTING.md](CONTRIBUTING.md) for dev setup, coding standards, and `Signed-off-by` (DCO) commit instructions.
- To report a security or flight-safety vulnerability, please read [SECURITY.md](SECURITY.md) instead of opening a public issue.
- Licensed under the **Apache License 2.0** (see [LICENSE](LICENSE)).
