# OpenFleet: Technical Architecture & Engineering Specification

**Version:** 0.7 (Configurable Multi-Type Fleet Sim, 50/100-UAS Benchmarks, RF Jammer TDOA, 2-Way ATAK CoT, ROS 2 Adapter, Replay/AAR, A/B OTA, EO/IR HUD, Real SITL)  
**License:** Apache-2.0 (Open Core) with Modular Enterprise Extensions (`extensions/`)  
**Stack:** Pure Rust (`tokio`, `zenoh`, `prost`, `axum`, `ed25519-dalek`, `chacha20poly1305`, `aes-gcm`, `mavlink`, `mcap`) + React 19 / TypeScript / MapLibre GL / Deck.gl + Python SDK & ONNX Edge Vision

---

## 1. System Overview & Architectural Principles

OpenFleet is a hardware-agnostic **Edge Autonomy + DDIL Mesh + Offline-First Geo-Distributed C2** software platform for coordinated multi-drone ISR (*Search, Patrol, Track*) operations.

### Core Engineering Principles
1. **Hardware Agnosticism via Trait Abstraction:** Low-level flight stabilization stays on commodity flight controllers (**PX4** / **ArduPilot**). The edge runtime interacts exclusively through an async `FlightController` trait, allowing identical autonomy code to execute against the 30-second pure-Rust kinematic simulator (`MockSimController`), PX4 SITL/Gazebo, or physical Pixhawk hardware (`MavlinkController`).
2. **Brokerless DDIL-First Networking:** No central cloud message broker. Nodes communicate over **Eclipse Zenoh** using three patterns: best-effort pub/sub (`CongestionControl::Drop`), authenticated command RPC, and partition-tolerant CRDT state synchronization.
3. **Composable Entity-Component World Model:** Every asset, target, zone, and airspace actor is modeled as an extensible `fleet.v1.Entity` carrying optional typed components rather than rigid class hierarchies.
4. **Strict Safety Separation:** High-level mission planning never sends unchecked commands to actuators. All setpoints and flight states pass through a decoupled, auditable `SafetyEnergyGuard` enforcing 3D geofences and physics-based wind-aware energy reserves.
5. **Pluggable Zero-Trust Offline Cryptography:** All mesh traffic is encrypted through an algorithm-agile `PayloadCipher` trait (**ChaCha20-Poly1305 AEAD** default, FIPS-ready **AES-256-GCM AEAD**, or **No-Op** for hardware Type-1/MANET radios) with a 2-byte authenticated `[suite_id || key_epoch]` wire header bound to Zenoh topics as AAD. Every command is authenticated through pluggable `CommandSigner`/`CommandVerifier` traits (**Ed25519** default, extensible to ECDSA/HSM/ML-DSA) with monotonic `lease_epoch`, replay protection, and offline key provisioning.

### High-Level System Architecture

```mermaid
flowchart TD
    subgraph GeoC2["Geo-Distributed C2 Layer (Offline-First Peers)"]
        UI["C2 Tactical Web UI (React + MapLibre GL + Deck.gl)"]
        GW["C2 Gateway (Axum REST/WS + EntityStore + Track Fusion + MCAP)"]
        Keygen["Offline Key Provisioner (fleet-keygen CLI)"]
        CoT["ATAK CoT Bridge (extensions/cot-bridge)"]
        PySDK["Python Plugin SDK (sdk/python)"]
        UI <-->|"HTTP REST + 5Hz WebSocket"| GW
        GW --> CoT
        PySDK <-->|"HTTP REST"| GW
        Keygen -.->|"Offline MissionKeyBundle"| GW
    end

    subgraph Fabric["Zero-Trust DDIL Mesh (Eclipse Zenoh + ChaCha20-Poly1305 AEAD + Ed25519)"]
        NetChaos["DDIL Topology & Chaos Engine (Cellular / 200m RF Mesh / 88m Airborne Relay)"]
    end

    GW <-->|"AEAD-Encrypted Protobuf"| Fabric

    subgraph Edge["Onboard Drone Node (fleet-edge-agent Single Binary)"]
        Live["LiveEdgeAgent (Mission Exec, CBBA Healing, Pop-Up Sync, P0 Outbox)"]
        Replay["Ed25519 Verifier + ReplayGuard (30s window, 256 nonces)"]
        Guard["SafetyEnergyGuard (3D Geofence + Wind-Aware E_RTB)"]
        FC["FlightController Trait (MockSim now / MAVLink v2 Phase 3)"]
        Vision["Perception / Phase 4 VIO & GISNav Sidecar (Zenoh SHM)"]

        Fabric <--> Replay
        Replay --> Live
        Live --> Guard
        Guard <--> FC
        Vision --> Live
    end
```

---

## 2. Monorepo & Crate Dependency Architecture

```mermaid
flowchart LR
    Proto["fleet-proto (Protobuf v3)"]
    Common["fleet-common (Geo, HLC, CRDT, Planner, CBBA, Fusion, Ed25519, AEAD)"]
    MockSim["fleet-mock-sim (3D Kinematics, Wind, LiPo Power)"]
    NetChaos["fleet-net-chaos (Multi-Hop RF/Relay BFS Topology)"]
    Edge["fleet-edge-agent (LiveEdgeAgent, SafetyEnergyGuard, MCAP)"]
    CoT["fleet-cot-bridge (ATAK CoT XML)"]
    C2["fleet-c2-gateway (Axum Server, WebSocket, Geo-Lease)"]

    Common --> Proto
    MockSim --> Common
    NetChaos --> Common
    CoT --> Proto
    Edge --> Common
    Edge --> MockSim
    Edge --> NetChaos
    C2 --> Edge
    C2 --> CoT
    C2 --> NetChaos
```

### Workspace Directory Map

| Path | Crate / Package | License Boundary | Primary Responsibility |
| :--- | :--- | :--- | :--- |
| `proto/fleet-proto/` | `fleet-proto` | Open Core (Apache-2.0) | Standalone Protobuf v3 schema (`entity.proto`, `command.proto`), compiled via vendored `protoc` (`protoc-bin-vendored`) |
| `crates/common/` | `fleet-common` + `fleet-keygen` + `fleet-bench` | Open Core (Apache-2.0) | WGS84<->ENU geo math, HLC, LWW CRDT `EntityStore`, polygon ISR planner + 2D visibility-graph NFZ detour router, CBBA allocator, track fusion, 3-drone RF Jammer TDOA multilateration (`emitter.rs`), pluggable AEAD & Ed25519 auth, `ReplayGuard`, offline keygen & 50/100-drone benchmark CLIs |
| `crates/mock-sim/` | `fleet-mock-sim` | Open Core (Apache-2.0) | Configurable multi-type pure-Rust physics simulator (**Multirotor**, **VTOL**, **Fixed-Wing**, **Ground UGV**, **Maritime USV**) with JSON `FleetSpec` presets (`sim/fleets/`), wind/current drag, finite turn rates, VTOL wing transition, LiPo curves, 0W `PerchAndStare`, home-dock auto-recharge |
| `crates/net-chaos/` | `fleet-net-chaos` | Open Core (Apache-2.0) | DDIL multi-bearer network simulator (cellular toggle, dead zones, altitude-boosted RF range, BFS hop calculation, fault injection) |
| `crates/edge-agent/` | `fleet-edge-agent` + `fleet-demo` | Open Core (Apache-2.0) | `FlightController` trait (MockSim + MAVLink v2), surface/airborne-aware `LiveEdgeAgent`, `SafetyEnergyGuard` (NFZ detour), ADS-B `daa` yielding, `NavSupervisor`, `McapRecorder`, headless CLI demo |
| `crates/c2-gateway/` | `fleet-c2-gateway` | Open Core (Apache-2.0) | Axum REST/WS C2 server, `--fleet-preset`/`--fleet-config`, live `/api/fleet/spawn`, Zenoh AEAD subscriber, Track Fusion + thumbnails, Zero-Gap Relief, Geo-Lease, 2-Way CoT, MISB KLV, GeoJSON, Replay/AAR, Local LLM Copilot, 50-UAS Stress Mode |
| `extensions/cot-bridge/` | `fleet-cot-bridge` | Modular Extension | Bidirectional ATAK Cursor-on-Target (CoT) XML serializer & parser (`entity_to_cot_xml` + `parse_cot_xml`) for Multirotor/VTOL/Fixed-Wing/UGV/USV, ADS-B, and ISR tracks |
| `extensions/misb-klv/` | `fleet-misb-klv` | Modular Extension | Zero-dependency pure-Rust MISB ST 0601.19 (STANAG 4609) KLV binary metadata packet encoder with BCC-16 checksum verification |
| `extensions/fleet-ota/` | `fleet-ota` + `fleet-ota-cli` | Modular Extension | Ed25519 + SHA-256 signed air-gapped A/B OTA manifest verifier, atomic slot manager, rollback watchdog, and CLI bundler |
| `adapters/ros2/` | `openfleet_ros2_bridge.py` | Open Core (Apache-2.0) | ROS 2 Humble/Jazzy bridge connecting UGVs, USVs, and custom perception stacks (`NavSatFix` <-> OpenFleet `Entity`/`MissionTask`) |
| `sim/fleets/` | JSON Fleet Presets | Open Core (Apache-2.0) | Declarative multi-type fleet manifests (`default_quads.json`, `mixed_domain.json`, `maritime_coastal.json`) |
| `deploy/` | `systemd` + `ota-watchdog.sh` | Hardware Kit | Production ARM64 companion systemd service + automatic boot rollback watchdog (see `docs/HARDWARE_BRINGUP.md`) |
| `apps/c2-web/` | `openfleet-c2-web` | Open Core (Apache-2.0) | React 19 + TypeScript + Vite + MapLibre GL + Deck.gl dark tactical 3D map HUD with Edge Vision Snapshot & MISB KLV modals |
| `perception/` | `perception/` | Open Core (Apache-2.0) | ONNX Runtime YOLOv8/v11 object detector, WGS84 ray-cast geo-projection, IoU multi-object tracker, and compact JPEG thumbnail sidecar |
| `sdk/python/` | `openfleet_sdk.py` | Open Core (Apache-2.0) | Zero-dependency Python SDK for custom AI detectors, trackers, and mission scripting |

---

## 3. Data Model, Wire Protocol & CRDT State Synchronization

### 3.1 Composable Entity-Component Schema (`fleet.v1.Entity`)
Defined in `proto/fleet-proto/proto/fleet/v1/entity.proto`. Each entity carries replication metadata plus any combination of optional typed components:

| Component | Key Fields | Purpose |
| :--- | :--- | :--- |
| **Envelope Metadata** | `id`, `updated_hlc_ms`, `updated_hlc_counter`, `origin_node_id`, `expires_at_ms` | Total HLC ordering, tie-breaking, and TTL garbage collection |
| `Pose` | `global` (WGS84 lat/lon/AMSL/rel), `local_enu` (E/N/U), `heading_deg`, `position_std_m`, `nav_source` | Dual-frame localization ready for Phase 4 GPS-denied (`VIO_OPTICAL`, `TERRAIN_MATCHED`, `DEAD_RECKONING`) |
| `Kinematics` | `vx_east_mps`, `vy_north_mps`, `vz_up_mps`, `groundspeed_mps`, `wind_east_mps`, `wind_north_mps` | Real-time motion and live wind vector estimation |
| `VehicleCapability` | `kind` (Multirotor/VTOL/FixedWing/Ground/Maritime), `cruise_speed_mps`, `optimal_range_speed_mps`, `max_altitude_m`, `battery_capacity_wh`, `sensor_hfov_deg`, `sensor_vfov_deg` | Enables heterogeneous multi-domain fleet planning (air, ground UGV, maritime USV) and camera footprint projection |
| `PowerState` | `remaining_wh`, `battery_pct`, `voltage_v`, `current_a`, `temperature_c`, `required_rtb_wh`, `time_to_rtb_s`, `power_mode` | Physics-based energy telemetry and predictive relief-on-station |
| `FlightStatus` | `mode` (13 states incl. `TRACK_LOITER`, `COMMS_RELAY`, `POP_UP_SYNC`, `PERCH_AND_STARE`), `armed`, `geofence_ok`, `remote_id_ok` | Flight executive state and compliance gating |
| `CommsLink` | `bearer` (`CELLULAR`, `STARLINK`, `RF_MESH`, `AIRBORNE_RELAY`, `DISCONNECTED`), `rtt_ms`, `packet_loss_pct`, `tx_power_dbm`, `connected_peers` | Multi-bearer link observability |
| `SensorFootprint` | `ground_corners[]` (`Wgs84Position`) | 4-corner camera ground projection polygon |
| `Track` | `classification`, `confidence`, `assigned_drone_id`, `reid_embedding`, `thumbnail_jpeg` | Onboard AI target detection, visual Re-ID handoff, and compact RF thumbnail |
| `MissionTask` | `mission_id`, `kind`, `waypoints[]`, `assigned_altitude_m`, `progress_pct` | Active search lanes, patrol loop, relay, or tracking order |
| `AuthorityLease` | `holder_base_id`, `lease_epoch`, `expires_at_ms` | Geo-distributed command ownership token |
| `AirTraffic` / `ChargingDock` | `icao_hex`, `callsign`, `source` / `occupied`, `available`, `charge_rate_w` | Live ADS-B In yielding and autonomous battery-swap dock hooks |
| `GeoShape` | `kind` (`KEEP_IN`, `KEEP_OUT`, `SEARCH_ZONE`, `JAMMING_ZONE`), `label`, `polygon[]`, `min_alt_m`, `max_alt_m` | First-class replicated airspace volumes synced straight into every drone's `SafetyEnergyGuard` |
| `TaskCatalog` | `supported_kinds[]` (`MissionKind`) | Declarative catalog of mission plays advertised by each aircraft |
| `TaskStatus` | `task_id`, `kind`, `state`, `progress_pct`, `detail` | Standardized task lifecycle (`CREATED -> ACCEPTED -> EXECUTING -> SUCCEEDED / FAILED / CANCELLED`) |
| `Provenance` | `source_sensor`, `observed_at_ms`, `contributing_ids[]` | Multi-sensor correlation lineage across contributing drones and 3rd-party sensors |

### 3.2 Zenoh Key Expression Namespace

| Zenoh Key Expression | QoS / Pattern | Wire Payload | AAD Binding |
| :--- | :--- | :--- | :--- |
| `fleet/v1/entities/{entity_id}` | Pub/Sub (`CongestionControl::Drop`) | `AEAD(Protobuf(Entity))` | `fleet/v1/entities/{entity_id}` |
| `fleet/v1/cmd/{drone_id}` | Reliable Pub / RPC | `AEAD(Protobuf(SignedCommand))` | `fleet/v1/cmd/{drone_id}` |
| `fleet/v1/entities/**` | Wildcard C2 Subscriber | All Entity streams | Per-sample `key_expr` |

### 3.3 Hybrid Logical Clock (HLC) & LWW CRDT Merge (`crates/common/src/store.rs`)
- Every node maintains an `Hlc` (`wall_ms`, `counter`, `node_id`) guaranteeing monotonic causality even with minor clock skew across disconnected drones.
- `EntityStore::merge(incoming)` compares `(incoming.updated_hlc_ms, incoming.updated_hlc_counter, incoming.origin_node_id)` lexicographically against the stored record.
- Newer updates perform **component-level partial merging**: `Some(comp)` overwrites that component while `None` preserves the existing component, allowing lightweight delta updates over narrowband RF links without erasing static components like `VehicleCapability`.

---

## 4. Pluggable Zero-Trust Offline Security Architecture

Implemented across `crates/common/src/auth.rs`, `crates/common/src/security.rs`, `crates/common/src/bin/fleet_keygen.rs`, `crates/edge-agent/src/live_agent.rs`, and `crates/c2-gateway/src/main.rs`.

### 4.1 Layered Cryptographic Protections
1. **Pluggable AEAD Payload Confidentiality & Integrity (`PayloadCipher` Trait):**
   - Selectable via `--cipher <chacha20|aes256gcm|noop>` or `MissionKeyBundle`: **ChaCha20-Poly1305** (`0x01`, default), FIPS-ready **AES-256-GCM** (`0x02`), or **No-Op** (`0x00`, pass-through when paired with hardware Type-1/MANET link encryption).
   - Wire Format: `[1-byte suite_id || 1-byte key_epoch || 12-byte CSPRNG nonce || ciphertext || 16-byte AEAD tag]`.
   - **Associated Data (AAD):** Bound to `UTF-8(Zenoh topic) || suite_id || key_epoch`. Moving an encrypted frame across topics, tampering with a single bit, or attempting cross-suite downgrade causes immediate authentication failure before Protobuf decoding.
2. **Pluggable Command Authentication (`CommandSigner` / `CommandVerifier`):**
   - Every command is wrapped in `SignedCommand` (including `signature_suite`) and signed by the active Base Station (`Ed25519Signer` default, verified by `Ed25519KeyringVerifier`, extensible to ECDSA P-256, HSMs, or post-quantum ML-DSA) over the canonical transcript:
     ```text
     command_id || 0x00 || target_drone_id || 0x00 || issuer_base_id || 0x00
     || lease_epoch (u64 LE) || issued_at_ms (u64 LE) || nonce (u64 LE) || payload_bytes
     ```
   - Protects commands even when forwarded across intermediate airborne relay drones.
3. **Replay & Freshness Protection (`ReplayGuard`):**
   - Enforces `|now_ms - issued_at_ms|` within `[-5,000 ms, +30,000 ms]` (rejects stale captured commands and clock-skew exploits).
   - Maintains a per-issuer sliding window of the last **256 seen nonces** (`VecDeque` + `HashSet`) to reject duplicate replays in `O(1)` time.
4. **Split-Brain Prevention via Monotonic Authority Leases:**
   - Each drone tracks `min_lease_epoch`. When command authority transfers from `base-alpha` (Field Truck) to `base-bravo` (Remote HQ) via `/api/bases/handoff`, `lease_epoch` increments (`1 → 2`). Any subsequent command signed by `base-alpha` with epoch `1` is rejected.
5. **Mid-Mission Node Revocation:**
   - `POST /api/security/revoke/{drone_id}` adds a compromised/captured aircraft to the mesh revocation list: the C2 Gateway drops all telemetry/tracks originating from that node, `net-chaos` severs its RF/cellular edges, and `cbba_epoch` increments so trusted survivors absorb its unfinished search lanes.
6. **Offline "Mission Fill" Key Provisioning (`fleet-keygen`):**
   - Zero cloud CA requirement. `cargo run --bin fleet-keygen` generates a time-bounded `MissionKeyBundle` JSON (mission ID, 24h TTL, 256-bit AEAD key, Ed25519 keypairs for bases and drones) ready for physical pre-flight loading.

### Command Verification Sequence

```mermaid
sequenceDiagram
    participant Op as C2 Operator
    participant Base as C2 Gateway (Base Alpha/Bravo)
    participant Mesh as Zenoh DDIL Mesh (RF / Relay / LTE)
    participant Edge as Drone LiveEdgeAgent
    participant Guard as SafetyEnergyGuard

    Op->>Base: POST /api/missions/search (Polygon)
    Base->>Base: Sign transcript with Ed25519 (lease_epoch, nonce, timestamp)
    Base->>Base: Encrypt with ChaCha20-Poly1305 (AAD = "fleet/v1/cmd/drone-1")
    Base->>Mesh: Publish AEAD ciphertext
    Mesh->>Edge: Deliver over LTE / RF / Airborne Relay
    Edge->>Edge: AEAD Decrypt & Verify Poly1305 tag + AAD
    Edge->>Edge: Verify Ed25519 signature against issuer public key
    Edge->>Edge: ReplayGuard check (freshness <= 30s, unseen nonce, lease_epoch >= min)
    Edge->>Guard: Validate every waypoint against 3D Geofence & E_RTB
    Guard-->>Edge: Approved -> Execute via FlightController
```

---

## 5. Onboard Edge Autonomy & Power-Aware Safety

### 5.1 Decoupled Safety & Energy Guard (`crates/edge-agent/src/safety_guard.rs`)
All mission waypoints and periodic flight ticks are supervised by `SafetyEnergyGuard`:
- **3D Keep-In Geofence, Dynamic Keep-Out NFZs & 2D Visibility-Graph Detour Routing (`Geofence3d` + `KeepOutZone` + `route_around_keep_out_zones`):** Rejects out-of-bounds coordinates, altitude ceiling violations (`[0m, 120m]` default), and waypoints inside replicated `GeoShape` Keep-Out volumes (`SafetyViolation::InsideKeepOutZone`). When a direct transit segment crosses a Keep-Out polygon, `SafetyEnergyGuard::plan_safe_path` inflates the polygon outward by a safety clearance margin (`expand_polygon_2d`) and runs a visibility-graph + Dijkstra shortest detour (`crates/common/src/planner.rs`) queued into `LiveEdgeAgent::detour_queue` so aircraft curve smoothly around the restricted airspace without clipping corners.
- **Automated ADS-B Detect-and-Avoid (DAA) Yielding (`crates/edge-agent/src/daa.rs`):** Continuously evaluates 3D Closest Point of Approach (CPA) against all replicated `AirTraffic` contacts (manned helicopters / GA aircraft). When predicted horizontal separation falls below the well-clear threshold (`180m` horizontal, `60m` vertical, `35s` lookahead), `LiveEdgeAgent` automatically enters `ActiveBehavior::DaaYield`, executing a right-of-way lateral break perpendicular to the intruder track plus a controlled descent, and seamlessly resumes its prior search/track task once the intruder clears.
- **Physics-Based Wind- & Temperature-Aware Return Energy (`evaluate_energy`):**
  Let $\vec{u} = \frac{\vec{p}_{\text{home}} - \vec{p}_{\text{drone}}}{\|\vec{p}_{\text{home}} - \vec{p}_{\text{drone}}\|}$ be the unit return vector and $\vec{w} = (w_E, w_N)$ the live wind vector.
  1. Tailwind component along return path: $v_{\text{tail}} = \vec{w} \cdot \vec{u}$ (negative for headwind).
  2. Effective return groundspeed: $v_{\text{gnd}} = \max(2.0,\; v_{\text{opt}} + v_{\text{tail}})$.
  3. Return flight energy: $E_{\text{flight}} = P_{\text{cruise}} \cdot \frac{d_{\text{home}}}{v_{\text{gnd}} \cdot 3600}$.
  4. Cold-weather derating penalty (below $10^\circ\text{C}$): $k_T = 1 + \min(0.35,\; 0.015 \cdot \max(0,\; 10 - T_C))$.
  5. Required return energy reserve:
     $$E_{\text{RTB}} = (E_{\text{flight}} \cdot 1.25 + E_{\text{land}}) \cdot k_T$$
  6. Usable mission energy and remaining endurance broadcast to C2 & CBBA peers:
     $$E_{\text{usable}} = \max(0,\; E_{\text{rem}} - E_{\text{RTB}}), \qquad t_{\text{RTB}} = \frac{E_{\text{usable}}}{P_{\text{draw}}} \cdot 3600$$
  Whenever $E_{\text{rem}} \le E_{\text{RTB}}$, `LiveEdgeAgent` overrides the current mission and forces an automatic `RTB`.

### 5.2 4-Layer Power Policy & Perch-and-Stare
Simulated in `crates/mock-sim/src/lib.rs` and controlled by `PowerMode`:
- `TransitLowPower` (~10W compute/radio): ferrying, takeoff, RTB, airborne relay.
- `SearchAdaptive` (~14W): altitude- and groundspeed-scaled optical search.
- `ActiveTrack` (~20W): high-rate gimbal servoing and target tracking (`TRACK_LOITER`).
- `PerchAndStare` (**0W propulsion** + ~6.5W sentinel wake-detector/radio): aircraft lands on a safe vantage point, disarms motors, and stays active in the mesh as a 6-12 hour persistent ISR sensor or communications relay.

---

## 6. Multi-Drone Coordination, Track Fusion & DDIL Recovery

### 6.1 Energy-Weighted Mission Planning (`crates/common/src/planner.rs`)
- **Area Search (`plan_area_search`):** Projects the WGS84 mission polygon to local ENU, generates scanline-clipped parallel sweep lanes at `lane_spacing_m`, partitions lanes across available aircraft proportionally to `usable_wh`, alternates lane direction for smooth turns, and assigns exclusive deconflicted altitude layers (`35m, 45m, 55m, 65m`).
- **Perimeter Patrol (`plan_perimeter_patrol`):** Spaces aircraft equidistantly around a closed polygon loop on deconflicted altitudes with continuous wrap-around.

### 6.2 Decentralized CBBA Self-Healing & Zero-Gap Predictive Relief-on-Station
When a search mission launches, lanes are stored as atomic `SearchBundle` records. If any aircraft fails (fault injection) or is cryptographically revoked (even during a cellular blackout), surviving peers run `reallocate_unclaimed_lanes` (`crates/common/src/cbba.rs`):
- Releases all incomplete lanes owned by dead/revoked aircraft.
- Greedily assigns each unclaimed lane to the surviving bidder maximizing:
  $$\text{score}(d) = \frac{E_{\text{usable}}(d)}{1 + \text{active\_lanes}(d)}$$
- Surviving aircraft seamlessly splice the absorbed lanes into their active mission executive with zero base intervention.

For continuous target tracking, the 5 Hz supervisor in `crates/c2-gateway/src/main.rs` runs **Zero-Gap Predictive Relief-on-Station** (`find_relief_handoff_candidate`): whenever an aircraft in `TRACK_LOITER` drops within its predictive relief margin (`time_to_rtb_s <= 180s` or usable energy nearing `E_RTB`), the supervisor automatically dispatches the highest-energy standby aircraft to intercept the target before the outgoing drone initiates RTB, maintaining unbroken sensor custody.

### 6.3 Multi-Drone Track-to-Track Fusion (`crates/common/src/fusion.rs`)
When multiple drones observe the same target within `association_gate_m` (25m), `fuse_track_observation` merges observations via inverse-variance weighting:
$$\sigma_{\text{fused}}^2 = \left(\frac{1}{\sigma_a^2} + \frac{1}{\sigma_b^2}\right)^{-1}, \qquad \vec{p}_{\text{fused}} = \sigma_{\text{fused}}^2 \left(\frac{\vec{p}_a}{\sigma_a^2} + \frac{\vec{p}_b}{\sigma_b^2}\right)$$
Corroboration from distinct aircraft shrinks position uncertainty (`±1.8m -> ±0.5m`), preserves active tracker assignments, increments track confidence up to `0.99`, and merges `Provenance::contributing_ids` so operators see exact multi-sensor lineage (e.g., `drone-2+drone-3+drone-4`).

### 6.4 DDIL Mesh Topology & Spatial Recovery (`crates/net-chaos` + `live_agent.rs`)
- **Multi-Bearer Topology (`compute_mesh_topology`):** Evaluates direct Cellular (unless disabled or inside a dead-zone polygon) alongside a local RF mesh graph where effective line-of-sight range scales with altitude:
  $$R_{\text{eff}}(a, b) = R_{\text{RF}} + \max(0,\; \max(z_a, z_b) - 40.0) \cdot 3.5\text{ m/m}$$
  Runs BFS from the active Base Station to compute exact 1-hop (`RF_MESH`) vs. multi-hop (`AIRBORNE_RELAY`) paths and RTTs.
- **Store-and-Forward + Anti-Entropy Flush:** While disconnected (`can_reach_base == false`), `LiveEdgeAgent` continues flying autonomously and queues detected `Track` entities in its P0 outbox buffer. Upon regaining *any* path to base, all buffered P0 alerts flush immediately over AEAD-encrypted Zenoh.
- **Pop-Up / Climb-to-Transmit (`POP_UP_SYNC`):** Detecting a target while disconnected triggers an automatic +42m climb (capped at 112m) to extend RF line-of-sight, burst P0 alerts to base/peers, and resume the search lane.
- **Airborne Comms Relay (`COMMS_RELAY`):** An assigned relay aircraft dynamically climbs to `88m` at the horizontal midpoint between the Base Station and the farthest active aircraft, establishing a 2-hop magenta RF relay bridge.

---

## 7. C2 Gateway API, Black-Box Recording & Interop

### 7.1 HTTP REST & WebSocket Interface (`crates/c2-gateway/src/main.rs`)
Default bind: `127.0.0.1:8080` (proxied by Vite on `127.0.0.1:5173`).

| Method & Path | Payload / Response | Description |
| :--- | :--- | :--- |
| `GET /api/health` | `{ ok, service, base_id, entities }` | Reverse-proxy and LaunchAgent liveness endpoint |
| `GET /api/state` | `StateSnapshot` JSON | Full Entities, active mission polygon, DDIL `ChaosConfig`, `MeshTopology`, event log, and `SecurityStatusDto` |
| `POST /api/demo/reset` | `{ ok, recalled }` | Clears chaos flags, revocations, Keep-Out NFZs, and active polygon; recalls all aircraft to home docks to recharge |
| `GET /api/entities?component=...` | Filtered `Entity[]` JSON | Component-filtered queries (`drone`, `track`, `geoshape`, `air_traffic`, `all`) |
| `POST /api/entities/publish` | `GeoShape` / `AirTraffic` / `Track` (+ optional `thumbnail_jpeg_b64`) | Open Integration API: injects external Keep-Out NFZs, ADS-B contacts, or 3rd-party/YOLO tracks (with <=64 KB JPEG crops) into AEAD Zenoh + CRDT store |
| `GET /api/entities/{entity_id}/thumbnail` | `image/jpeg` | Serves compact edge-vision target crop captured by `perception/` or onboard AI |
| `DELETE /api/entities/{entity_id}` | `{ deleted }` | Clears dynamic No-Fly Zone from CRDT store and all drones' `SafetyEnergyGuard`s |
| `WS /ws` | 5 Hz `StateSnapshot` stream | Real-time push feed powering the Tactical Map UI |
| `POST /api/tasks` | `{ kind, polygon?, track_id?, drone_id? }` | Unified declarative tasking (`AREA_SEARCH`, `PERIMETER_PATROL`, `COMMS_RELAY`, `TRACK_TARGET`, `PERCH_SENTINEL`) |
| `POST /api/missions/search` | `{ polygon: [[lon,lat],...], lane_spacing_m }` | Runs energy-weighted polygon decomposition, arms CBBA bundles, dispatches AEAD+Ed25519 commands |
| `POST /api/missions/patrol` | `{ polygon: [[lon,lat],...] }` | Dispatches equidistant closed-loop perimeter patrol |
| `POST /api/copilot/plan` | `{ prompt }` | Offline Mission Copilot (optional local OpenAI-compatible LLM via `--copilot-llm-url` + deterministic offline fallback & grounded fleet Q&A) |
| `GET /api/replay/frames` | `ReplayResponse` JSON | Rolling 1 Hz MCAP mission history + tagged operational milestones (`DAA`, `NFZ`, `RELIEF`, `COMMS`, `SECURITY`) |
| `GET /api/reports/aar` | HTML (print-to-PDF) or `?format=json` | One-click After-Action & FAA Part 108 Compliance Audit Report |
| `GET /api/ota/status` | JSON A/B slot state | Reports active signed air-gapped A/B OTA slot, version, and signing suite (`ed25519+sha256`) |
| `GET /api/export/geojson` | `application/geo+json` | Exports active mission polygon, Keep-Out NFZs, aircraft, and tracks as RFC 7946 GeoJSON |
| `POST /api/import/geojson` | RFC 7946 `FeatureCollection` | Imports site GeoJSON Keep-Out NFZs and/or search polygons straight into the fleet |
| `POST /api/tracks/{track_id}/assign` | `{ track_id, assigned_drone_id }` | Selects unassigned highest-energy aircraft for `TRACK_LOITER` and pushes instant UI sync |
| `POST /api/drones/{drone_id}/command` | `{ action: "rtb" \| "hold" \| "land" \| "perch" }` | Sends signed single-aircraft tactical override |
| `POST /api/chaos/cellular` | `{ enabled: bool }` | Toggles global cellular blackout (DDIL mode) |
| `POST /api/chaos/adsb-intruder` | `{ ok, callsign, alt_rel_m, speed_mps }` | Spawns a live moving manned helicopter (`MEDEVAC-1`) across the operational sector to exercise automated ADS-B DAA yielding |
| `POST /api/chaos/swarm-stress` | `{ count: 0..100 }` | Toggles 50-UAS live swarm scale stress mode alongside the baseline full-physics fleet |
| `GET /api/fleet/presets` | JSON fleet presets | Lists built-in configurable multi-type fleet presets (`default`, `mixed`, `maritime`) and supported vehicle kinds |
| `POST /api/fleet/spawn` & `DELETE /api/fleet/spawn/{id}` | `SimVehicleSpec` JSON | Dynamically spawns or despawns a real autonomous `LiveEdgeAgent` (`multirotor`, `vtol`, `fixed_wing`, `ground`, `maritime`) |
| `POST /api/plays/multi-domain` | `{ ok, active, assets }` | Spawns/stands down live autonomous Fixed-Wing (`FW-SCOUT-1`), VTOL (`VTOL-1`), Ground UGV (`UGV-1`), and Maritime USV (`USV-1`) |
| `POST /api/plays/triangulate-jammer` | JSON emitter fix + CEP | Runs 3-drone Gauss-Newton RF TDOA multilateration (`emitter.rs`) to pinpoint a hidden GPS jammer on the 3D map |
| `POST /api/chaos/gps-jamming` | `{ enabled: bool }` | Injects/clears simulated GPS jamming to exercise `NavSupervisor` VIO/TRN failover |
| `POST /api/chaos/kill/{drone_id}` | `{ drone_id, killed }` | Injects/clears simulated airframe failure and triggers CBBA self-healing |
| `POST /api/security/revoke/{drone_id}` | `{ drone_id, revoked }` | Cryptographically blacklists/re-admits node across mesh + triggers CBBA healing |
| `POST /api/fleet/deploy-relay` | `{ relay_drone_id }` | Deploys highest-energy reachable aircraft into 88m `COMMS_RELAY` |
| `POST /api/bases/handoff` | `{ target_base_id: "base-alpha" \| "base-bravo" }` | Transfers Ed25519 command authority and increments monotonic `lease_epoch` |
| `GET /api/interop/cot` & `POST /api/interop/cot/ingest` | `application/xml` | Bidirectional ATAK CoT XML: exports live UAS/UGV/USV + tracks AND ingests external TAK markers into the live CRDT mesh |
| `GET /api/interop/klv/{drone_id}` | JSON (`packet_hex`, `checksum_valid`, fields) | Encodes live drone telemetry into a spec-compliant **MISB ST 0601.19 (STANAG 4609)** KLV binary packet with verified BCC-16 checksum |

### 7.2 MCAP Black-Box Flight Recorder, Replay & AAR (`crates/edge-agent/src/recorder.rs` + `crates/c2-gateway/src/aar.rs`)
All decrypted `fleet.v1.Entity` messages are recorded with nanosecond timestamps into standard **MCAP** containers (`logs/c2_live_session.mcap`) readable via `McapRecorder::read_entities` and **Foxglove Studio**, paired with an in-browser 1 Hz **Mission Replay** scrubber (`1x / 4x / 10x`) and one-click **After-Action & FAA Part 108 Audit Report** (`GET /api/reports/aar`).

### 7.3 Tactical C2 Frontend (`apps/c2-web`)
Built with React 19, TypeScript, **MapLibre GL**, and **Deck.gl (`MapboxOverlay`)** rendering 14 synchronized GPU layers over darkened Esri World Imagery (with offline `#090e17` fallback + 100m tactical grid), including crimson Keep-Out No-Fly Zone polygons + interactive **Draw No-Fly Zone** & **GeoJSON Import/Export**, amber ADS-B `AirTraffic` contacts + **Manned Heli (DAA)** trigger, clickable **Edge Vision Snapshot** thumbnails, **Live EO/IR Sensor Feed** modal synced at 2 Hz with **MISB ST 0601.19 KLV** HUD + Phase 3 external MJPEG stream attach, in-browser **MCAP Mission Replay** timeline scrubber with milestone chips, one-click **AAR Report**, live `TaskStatus` progress bars, multi-sensor `Provenance` lineage, and the offline/local-LLM **AI Mission Copilot** command bar.

---

## 8. AI & Edge Intelligence Architecture

OpenFleet applies AI selectively across four decoupled tiers while keeping flight stabilization, safety envelopes, and cryptography strictly deterministic in Rust:
1. **Edge Perception (`perception/`, Drone Companion / ONNX Runtime):** Implemented and verified with real **YOLOv8n ONNX** (`detector.py`), camera-pose WGS84 ray-cast geo-projection (`geo_project.py`), IoU multi-object tracking (`tracker.py`), and compact (`<=64 KB`) JPEG target crops published as structured `Track` entities (never commanding actuators directly). Ready for TensorRT YOLOv11/RT-DETR and OSNet Re-ID deployment on Jetson Orin Nano in Phase 3.
2. **Offline C2 Mission Copilot (Field Base):** Translates natural-language commander intent (`POST /api/copilot/plan`) into structured visual draft plans requiring explicit human approval and Ed25519 signing.
3. **GPS-Denied Visual Navigation (Phase 4 Sidecar):** Learned terrain matching against cached offline satellite tiles, gated by `NavSupervisor` and PX4 `EKF2`.
4. **Swarm Simulation & Priors:** Fast-time `mock-sim` stress testing for relay placement and jamming resilience, validated at runtime by `SafetyEnergyGuard`.

---

## 9. Phase 3 & Phase 4 Engineering Blueprint

### Phase 3: Real Autopilot SITL Verified -> COTS Hardware & ISR Media Pipeline
- **Real Autopilot MAVLink v2 Driver (`MavlinkController`):** Verified live across **3 physical networked hosts** running **4 real ArduCopter SITL instances** (2 on Apple M4, 2 on Apple M1) with Windows `BASE-ALPHA` and native ARM64 M1 `BASE-BRAVO` peered via `--zenoh-router`, including live `LEASE #2` cross-host authority failover and cryptographic rejection of stale `LEASE #1` commands. Supports PX4 `OFFBOARD` setpoint pre-streaming, ArduPilot `MAV_CMD_SET_MESSAGE_INTERVAL` 10 Hz negotiation, dynamic `observed_sysid`, `GUIDED -> ARM -> NAV_TAKEOFF`, `HOME_POSITION` shared `GeoOrigin` ENU offset, `COMMAND_ACK`, `STATUSTEXT`, and `EXTENDED_SYS_STATE`.
- **Single-Origin Hosting & 24/7 Self-Sustaining Sim:** `fleet-c2-gateway` supports `--web-dir` for single-origin production UI serving, and `MockDroneSim` automatically recharges disarmed aircraft on home docks (`charging-on-dock` -> `ready-on-dock`).
- **Cross-Compilation & Air-Gapped OTA (`extensions/fleet-ota`):** Build static `aarch64-unknown-linux-musl` edge binaries; sign releases with Ed25519 and deploy via local A/B atomic swap from the C2 Base without internet.
- **Reference COTS Hardware Kit:** Holybro X500 v2 + Pixhawk 6C (PX4 v1.15+) + NVIDIA Jetson Orin Nano (8GB) + LTE USB modem (WireGuard) + Doodle Labs Mesh Rider / Wi-Fi HaLow (B.A.T.M.A.N.-adv) + EO/IR gimbal camera.
- **Video & Compliance:** MediaMTX WebRTC/H.265 over LTE (degrading to 15-30 KB AVIF/JPEG target crops over RF mesh), Remote ID pre-flight health gate, and ADS-B In (`AirTraffic` right-of-way yielding for FAA Part 108 BVLOS readiness).

### Phase 4: GPS-Denied & Anti-Jamming Navigation (`extensions/gps-denied-trn`)
- **Jamming & Spoofing Detector (`NavSupervisor`):** Implemented and unit-tested under simulated jamming (`GPS_STD -> VIO_OPTICAL -> TERRAIN_MATCHED -> GPS_STD`). Phase 4 binds this supervisor to live PX4 `EKF2` innovation ratios, satellite SNR, and IMU + optical-flow velocity divergence to fail over to External Vision (`ODOMETRY`) within `< 3 seconds`.
- **Short-Term Local Odometry (0-10 min):** Stereo/RGB-D VIO (`NVIDIA Isaac ROS cuVSLAM` / `ORB-SLAM3`) + downward optical flow + laser rangefinder publishing local ENU pose over Zenoh SHM.
- **Long-Term Drift Correction:** **GISNav**-style Terrain-Relative Navigation (TRN) matching downward camera frames against cached offline satellite orthophotos stored onboard the Jetson.

---

## 10. Verification Suite & Developer Runbook

### Automated Unit Test Matrix (44 Rust + 9 Python Passing, 0 Clippy/Rustdoc/Ruff/ESLint Warnings)
| Crate / Package | Test Suite | Verified Guarantee |
| :--- | :--- | :--- |
| `fleet-common` (17) | `geo`, `hlc`, `store` (4) | Sub-mm ENU <-> WGS84 projection, HLC monotonicity, LWW partial CRDT merges, TTL expiration pruning |
| `fleet-common` | `security` & `auth` (6) | Pluggable ChaCha20 / AES-256-GCM / No-Op suite isolation, AAD binding, `ReplayGuard`, `MissionKeyBundle`, pluggable Ed25519 signer/verifier |
| `fleet-common` | `planner`, `cbba`, `fusion`, `emitter` (7) | Energy-weighted search, patrol, polygon containment, 2D visibility-graph NFZ detours, CBBA healing, track fusion, 3-drone RF Jammer TDOA multilateration |
| `fleet-edge-agent` (9) | `safety_guard` (4) | 3D keep-in geofence, dynamic Keep-Out `GeoShape` polygons, headwind/tailwind RTB math, cold-weather derating |
| `fleet-edge-agent` | `daa`, `mavlink_fc`, `nav_supervisor`, `recorder` (5) | 3D CPA DAA yield/ignore, PX4/ArduPilot MAVLink v2, GPS-jamming VIO->TRN failover, MCAP write+read roundtrip |
| `fleet-mock-sim` (4) | `multirotor`, `fixed_wing`, `vtol`, `ugv/usv` | Multirotor perch/recharge, Fixed-Wing non-stall orbit + wing efficiency, VTOL hover-to-wing transition, surface-clamped UGV/USV + JSON `FleetSpec` |
| `fleet-net-chaos` (2) | `airborne_relay_...`, `cellular_dead_zone_...` | 2-hop 85m airborne relay BFS bridging, dead-zone & killed-node exclusion |
| `fleet-cot-bridge` (2) | `entity_to_cot_xml` & `parse_cot_xml` | Two-way ATAK CoT `<event>` XML export (UAS/VTOL/FW/UGV/USV/ADS-B/tracks) & inbound marker ingestion |
| `fleet-misb-klv` (1) | `encodes_and_verifies_spec_compliant_misb_0601_klv_packet` | MISB ST 0601.19 Universal Key framing, BER length, WGS84/FOV scaling, BCC-16 checksum verification |
| `fleet-ota` (2) | `signs_verifies...`, `ab_slot_manager...` | Ed25519+SHA-256 OTA verification, tamper rejection, atomic A/B swap, health confirm & automatic rollback |
| `fleet-c2-gateway` (7) | `iso8601`, `decode_base64`, `relief`, `copilot_llm` (2), `aar`, `geojson` | UTC timestamps, JPEG thumbnail validation, Zero-Gap Relief, LLM endpoint allowlist + JSON parse, AAR HTML/metrics, RFC 7946 GeoJSON |
| `sdk/python` + `perception/` + `adapters/ros2/` (9) | `test_sdk` (2), `test_perception` (5), `test_ros2_bridge` (2) | Python SDK, WGS84 ray-cast geo-projection, IoU tracking, NMS, ROS 2 `NavSatFix` <-> OpenFleet bridge |

### Measured Swarm Scale Benchmarks (`cargo run --release --bin fleet-bench`, see `docs/BENCHMARKS.md`)
- **AES-256-GCM AEAD + Protobuf v3 Roundtrip:** `671,745 frames/sec` (`1.49 us/frame`)
- **ChaCha20-Poly1305 AEAD + Protobuf v3 Roundtrip:** `323,759 frames/sec` (`3.09 us/frame`)
- **Ed25519 Sign + Verify + ReplayGuard:** `12,519 cmds/sec` (`79.88 us/cmd`)
- **50-Drone / 100-Drone CRDT Full-Fleet Merge:** `20.73 us/tick` / `71.12 us/tick`
- **50-Drone / 100-Drone CBBA Self-Healing (20% Attrition):** `75.10 us` (20 lanes) / `231.70 us` (40 lanes)
- **2D Visibility-Graph NFZ Detour / 3-Drone RF Jammer TDOA:** `0.71 us/route` / `0.32 us/solve`

### Quick Developer Commands

```bash
# Strict lints, full workspace unit tests (44 Rust + 9 Python), and swarm benchmark
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
python -m unittest discover -s sdk/python -v
python -m unittest discover -s perception -p "test_*.py" -v
python -m unittest discover -s adapters/ros2 -p "test_*.py" -v
cargo run --release --bin fleet-bench

# Generate an offline 24h Mission Key Bundle (chacha20 | aes256gcm | noop)
cargo run --bin fleet-keygen -- --mission-id op-alpha --cipher aes256gcm --out logs/mission_keys.json

# Run single-origin C2 Gateway (serves built React UI + 4 simulated DDIL drones)
cargo run --bin fleet-c2-gateway -- --bind 127.0.0.1:8080 --with-sim true --web-dir apps/c2-web/dist

# Fly real multi-drone ArduCopter SITL (2 containers on TCP 5760/5770)
docker compose -f sim/docker-compose.sitl.yml up -d
cargo run --bin fleet-c2-gateway -- --with-sim false --keys logs/mission_keys.json --zenoh-router --zenoh-listen tcp/0.0.0.0:7447
cargo run --bin fleet-edge-agent -- --drone-id drone-1 --fc mavlink --autopilot ardupilot --mavlink tcpout:127.0.0.1:5760 --keys logs/mission_keys.json --zenoh-connect tcp/127.0.0.1:7447
```
