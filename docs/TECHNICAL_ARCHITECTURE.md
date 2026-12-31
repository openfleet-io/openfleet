# OpenFleet: Technical Architecture & Engineering Specification

**Version:** 0.3 (Phases 0-2 + Zero-Trust Security + Lattice Patterns Implemented)  
**License:** Apache-2.0 (Open Core) with Modular Enterprise Extensions (`extensions/`)  
**Stack:** Pure Rust (`tokio`, `zenoh`, `prost`, `axum`, `ed25519-dalek`, `chacha20poly1305`, `mcap`) + React / TypeScript / MapLibre GL / Deck.gl + Python SDK

---

## 1. System Overview & Architectural Principles

OpenFleet is a hardware-agnostic **Edge Autonomy + DDIL Mesh + Offline-First Geo-Distributed C2** software platform for coordinated multi-drone ISR (*Search, Patrol, Track*) operations.

### Core Engineering Principles
1. **Hardware Agnosticism via Trait Abstraction:** Low-level flight stabilization stays on commodity flight controllers (**PX4** / **ArduPilot**). The edge runtime interacts exclusively through an async `FlightController` trait, allowing identical autonomy code to execute against the 30-second pure-Rust kinematic simulator (`MockSimController`), PX4 SITL/Gazebo, or physical Pixhawk hardware (`MavlinkController`).
2. **Brokerless DDIL-First Networking:** No central cloud message broker. Nodes communicate over **Eclipse Zenoh** using three patterns: best-effort pub/sub (`CongestionControl::Drop`), authenticated command RPC, and partition-tolerant CRDT state synchronization.
3. **Composable Entity-Component World Model:** Every asset, target, zone, and airspace actor is modeled as an extensible `fleet.v1.Entity` carrying optional typed components rather than rigid class hierarchies.
4. **Strict Safety Separation:** High-level mission planning never sends unchecked commands to actuators. All setpoints and flight states pass through a decoupled, auditable `SafetyEnergyGuard` enforcing 3D geofences and physics-based wind-aware energy reserves.
5. **Zero-Trust Offline Cryptography:** All mesh traffic is encrypted end-to-end with **ChaCha20-Poly1305 AEAD** (bound to Zenoh key expressions as AAD), every command is **Ed25519-signed** with monotonic `lease_epoch` and replay protection, and mission credentials are provisioned offline with zero cloud CA dependency.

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
| `crates/common/` | `fleet-common` + `fleet-keygen` | Open Core (Apache-2.0) | WGS84↔ENU geo math, HLC, LWW CRDT `EntityStore`, polygon ISR planner, CBBA allocator, track fusion, Ed25519 auth, ChaCha20 AEAD, `ReplayGuard`, offline keygen CLI |
| `crates/mock-sim/` | `fleet-mock-sim` | Open Core (Apache-2.0) | Pure-Rust 30-second kinematic drone physics (wind drag, climb power, LiPo voltage curve, adaptive compute/radio watts, `PerchAndStare` 0W propulsion) |
| `crates/net-chaos/` | `fleet-net-chaos` | Open Core (Apache-2.0) | DDIL multi-bearer network simulator (cellular toggle, dead zones, altitude-boosted RF range, BFS hop calculation, fault injection) |
| `crates/edge-agent/` | `fleet-edge-agent` + `fleet-demo` | Open Core (Apache-2.0) | `FlightController` trait, `SafetyEnergyGuard`, `McapRecorder`, `LiveEdgeAgent` (DDIL P0 buffering, Pop-Up Sync, Airborne Relay, CBBA), headless 3-drone CLI demo |
| `crates/c2-gateway/` | `fleet-c2-gateway` | Open Core (Apache-2.0) | Axum REST/WS C2 server, Zenoh AEAD subscriber, multi-drone Track Fusion, Geo-C2 Lease Handoff (`base-alpha` ↔ `base-bravo`), MCAP live session recorder |
| `extensions/cot-bridge/` | `fleet-cot-bridge` | Modular Extension | ATAK Cursor-on-Target (CoT) XML serializer for friendly UAS and detected ISR tracks |
| `apps/c2-web/` | `openfleet-c2-web` | Open Core (Apache-2.0) | React 19 + TypeScript + Vite + MapLibre GL + Deck.gl dark tactical 3D map HUD |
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
| `VehicleCapability` | `kind` (Multirotor/VTOL/FixedWing/Ground), `cruise_speed_mps`, `optimal_range_speed_mps`, `max_altitude_m`, `battery_capacity_wh`, `sensor_hfov_deg`, `sensor_vfov_deg` | Enables heterogeneous fleet planning and camera footprint projection |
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

## 4. Zero-Trust Offline Security Architecture

Implemented across `crates/common/src/auth.rs`, `crates/common/src/security.rs`, `crates/common/src/bin/fleet_keygen.rs`, `crates/edge-agent/src/live_agent.rs`, and `crates/c2-gateway/src/main.rs`.

### 4.1 Layered Cryptographic Protections
1. **End-to-End AEAD Payload Confidentiality & Integrity (`MissionCipher`):**
   - Algorithm: **ChaCha20-Poly1305** (256-bit offline Mission Group Key).
   - Wire Format: `[12-byte random CSPRNG nonce || ciphertext || 16-byte Poly1305 authentication tag]`.
   - **Associated Data (AAD):** Bound to the exact Zenoh topic UTF-8 bytes (e.g., `fleet/v1/cmd/drone-1`). Moving an encrypted frame from `drone-1`'s topic to `drone-2`'s topic or flipping a single bit causes immediate authentication failure before Protobuf decoding.
2. **End-to-End Command Authentication (`Ed25519`):**
   - Every command is wrapped in `SignedCommand` and signed by the active Base Station's Ed25519 private key over the canonical transcript:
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
- **3D Keep-In Geofence & Dynamic Keep-Out No-Fly Zones (`Geofence3d` + `KeepOutZone`):** Rejects out-of-bounds horizontal coordinates, altitude ceiling violations (`[0m, 120m]` default), and any waypoint intersecting replicated `GeoShape` Keep-Out airspace volumes (`SafetyViolation::InsideKeepOutZone`) prior to flight controller execution.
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

### 6.2 Decentralized CBBA Self-Healing (`crates/common/src/cbba.rs`)
When a search mission launches, lanes are stored as atomic `SearchBundle` records. If any aircraft fails (fault injection) or is cryptographically revoked (even during a cellular blackout), surviving peers run `reallocate_unclaimed_lanes`:
- Releases all incomplete lanes owned by dead/revoked aircraft.
- Greedily assigns each unclaimed lane to the surviving bidder maximizing:
  $$\text{score}(d) = \frac{E_{\text{usable}}(d)}{1 + \text{active\_lanes}(d)}$$
- Surviving aircraft seamlessly splice the absorbed lanes into their active mission executive with zero base intervention.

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
| `GET /api/state` | `StateSnapshot` JSON | Full Entities, active mission polygon, DDIL `ChaosConfig`, `MeshTopology`, event log, and `SecurityStatusDto` |
| `GET /api/entities?component=...` | Filtered `Entity[]` JSON | Component-filtered queries (`drone`, `track`, `geoshape`, `air_traffic`, `all`) |
| `POST /api/entities/publish` | `GeoShape` / `AirTraffic` / `Track` | Open Integration API: injects external Keep-Out NFZs, ADS-B contacts, or 3rd-party tracks into AEAD Zenoh + CRDT store |
| `DELETE /api/entities/{entity_id}` | `{ deleted }` | Clears dynamic No-Fly Zone from CRDT store and all drones' `SafetyEnergyGuard`s |
| `WS /ws` | 5 Hz `StateSnapshot` stream | Real-time push feed powering the Tactical Map UI |
| `POST /api/tasks` | `{ kind, polygon?, track_id?, drone_id? }` | Unified declarative tasking (`AREA_SEARCH`, `PERIMETER_PATROL`, `COMMS_RELAY`, `TRACK_TARGET`, `PERCH_SENTINEL`) |
| `POST /api/missions/search` | `{ polygon: [[lon,lat],...], lane_spacing_m }` | Runs energy-weighted polygon decomposition, arms CBBA bundles, dispatches AEAD+Ed25519 commands |
| `POST /api/missions/patrol` | `{ polygon: [[lon,lat],...] }` | Dispatches equidistant closed-loop perimeter patrol |
| `POST /api/copilot/plan` | `{ prompt }` | Offline AI Mission Copilot drafting structured multi-step proposals for commander Ed25519 approval |
| `POST /api/tracks/{track_id}/assign` | `{ track_id, assigned_drone_id }` | Selects unassigned highest-energy aircraft for `TRACK_LOITER` and pushes instant UI sync |
| `POST /api/drones/{drone_id}/command` | `{ action: "rtb" \| "hold" \| "land" \| "perch" }` | Sends signed single-aircraft tactical override |
| `POST /api/chaos/cellular` | `{ enabled: bool }` | Toggles global cellular blackout (DDIL mode) |
| `POST /api/chaos/gps-jamming` | `{ enabled: bool }` | Injects/clears simulated GPS jamming to exercise `NavSupervisor` VIO/TRN failover |
| `POST /api/chaos/kill/{drone_id}` | `{ drone_id, killed }` | Injects/clears simulated airframe failure and triggers CBBA self-healing |
| `POST /api/security/revoke/{drone_id}` | `{ drone_id, revoked }` | Cryptographically blacklists/re-admits node across mesh + triggers CBBA healing |
| `POST /api/fleet/deploy-relay` | `{ relay_drone_id }` | Deploys highest-energy reachable aircraft into 88m `COMMS_RELAY` |
| `POST /api/bases/handoff` | `{ target_base_id: "base-alpha" \| "base-bravo" }` | Transfers Ed25519 command authority and increments monotonic `lease_epoch` |
| `GET /api/interop/cot` | `application/xml` | Exports live fleet (`a-f-A-M-H-Q`) and tracks (`a-u-G`) as ATAK Cursor-on-Target XML |

### 7.2 MCAP Black-Box Flight Recorder (`crates/edge-agent/src/recorder.rs`)
All decrypted `fleet.v1.Entity` messages are recorded with nanosecond timestamps into standard **MCAP** containers (`logs/phase0_demo.mcap`, `logs/c2_live_session.mcap`) compatible with **Foxglove Studio** for deterministic swarm replay and FAA Part 108 audit trails.

### 7.3 Tactical C2 Frontend (`apps/c2-web`)
Built with React 19, TypeScript, **MapLibre GL**, and **Deck.gl (`MapboxOverlay`)** rendering 14 synchronized GPU layers over darkened Esri World Imagery (with offline `#090e17` fallback + 100m tactical grid), including crimson Keep-Out No-Fly Zone polygons + interactive **Draw No-Fly Zone** tool, amber ADS-B `AirTraffic` contacts, live `TaskStatus` progress bars on fleet cards, multi-sensor `Provenance` lineage with stale decay on tracks, and an offline **AI Mission Copilot** command bar.

---

## 8. AI & Edge Intelligence Architecture

OpenFleet applies AI selectively across four decoupled tiers while keeping flight stabilization, safety envelopes, and cryptography strictly deterministic in Rust:
1. **Edge Perception (Drone Companion, Zenoh SHM):** Aerial YOLOv11/RT-DETR (EO+IR), click-to-track NanoTrack, and OSNet Re-ID embeddings publish structured `Track` entities only.
2. **Offline C2 Mission Copilot (Field Base):** Translates natural-language commander intent (`POST /api/copilot/plan`) into structured visual draft plans requiring explicit human approval and Ed25519 signing.
3. **GPS-Denied Visual Navigation (Phase 4 Sidecar):** Learned terrain matching against cached offline satellite tiles, gated by `NavSupervisor` and PX4 `EKF2`.
4. **Swarm Simulation & Priors:** Fast-time `mock-sim` stress testing for relay placement and jamming resilience, validated at runtime by `SafetyEnergyGuard`.

---

## 9. Phase 3 & Phase 4 Engineering Blueprint

### Phase 3: Real COTS Hardware & ISR Media Pipeline
- **Flight Controller Driver (`MavlinkController`):** Implemented and loopback-tested behind `FlightController` over MAVLink v2 (`mavlink` v0.21) via UDP/TCP (`14540+` for PX4 SITL/Gazebo Harmonic and ArduPilot), packaged with the standalone `fleet-edge-agent` CLI.
- **Cross-Compilation & Air-Gapped OTA (`extensions/fleet-ota`):** Build static `aarch64-unknown-linux-musl` edge binaries; sign releases with Ed25519 and deploy via local A/B atomic swap from the C2 Base without internet.
- **Reference COTS Hardware Kit:** Holybro X500 v2 + Pixhawk 6C (PX4 v1.15+) + NVIDIA Jetson Orin Nano (8GB) + LTE USB modem (WireGuard) + Doodle Labs Mesh Rider / Wi-Fi HaLow (B.A.T.M.A.N.-adv) + EO/IR gimbal camera.
- **Video & Compliance:** MediaMTX WebRTC/H.265 over LTE (degrading to 15-30 KB AVIF/JPEG target crops over RF mesh), Remote ID pre-flight health gate, and ADS-B In (`AirTraffic` right-of-way yielding for FAA Part 108 BVLOS readiness).

### Phase 4: GPS-Denied & Anti-Jamming Navigation (`extensions/gps-denied-trn`)
- **Jamming & Spoofing Detector (`NavSupervisor`):** Implemented and unit-tested under simulated jamming (`GPS_STD -> VIO_OPTICAL -> TERRAIN_MATCHED -> GPS_STD`). Phase 4 binds this supervisor to live PX4 `EKF2` innovation ratios, satellite SNR, and IMU + optical-flow velocity divergence to fail over to External Vision (`ODOMETRY`) within `< 3 seconds`.
- **Short-Term Local Odometry (0-10 min):** Stereo/RGB-D VIO (`NVIDIA Isaac ROS cuVSLAM` / `ORB-SLAM3`) + downward optical flow + laser rangefinder publishing local ENU pose over Zenoh SHM.
- **Long-Term Drift Correction:** **GISNav**-style Terrain-Relative Navigation (TRN) matching downward camera frames against cached offline satellite orthophotos stored onboard the Jetson.

---

## 10. Verification Suite & Developer Runbook

### Automated Unit Test Matrix (15/15 Passing)
| Crate | Test | Verified Guarantee |
| :--- | :--- | :--- |
| `fleet-common` | `geo::tests::roundtrip_enu_wgs84` | Sub-millimeter ENU <-> WGS84 projection accuracy |
| `fleet-common` | `store::tests::crdt_merge_ignores_stale_and_merges_partial_components` | LWW HLC ordering & non-destructive partial component merges |
| `fleet-common` | `auth::tests::sign_and_verify_command_rejects_tampering` | Ed25519 signature integrity & lease-epoch tamper rejection |
| `fleet-common` | `security::tests::aead_encrypt_decrypt_rejects_tampering_and_topic_swap` | ChaCha20-Poly1305 ciphertext bit-flip & cross-topic AAD rejection |
| `fleet-common` | `security::tests::replay_guard_blocks_duplicate_nonce_and_expired_timestamp` | Duplicate nonce blocking & >30s stale timestamp rejection |
| `fleet-common` | `planner::tests::area_search_splits_polygon_weighted_by_energy_with_deconflicted_altitudes` | Energy-proportional lane allocation & altitude stratification |
| `fleet-common` | `cbba::tests::cbba_heals_failed_drone_lanes_weighted_by_energy` | Orphaned lane absorption by surviving peers |
| `fleet-common` | `fusion::tests::multi_view_track_fusion_shrinks_uncertainty_and_boosts_confidence` | Inverse-variance triangulation, confidence boost & `Provenance` lineage |
| `fleet-edge-agent` | `safety_guard::tests::geofence_rejects_out_of_bounds_waypoints` | 3D keep-in geofence & altitude ceiling enforcement |
| `fleet-edge-agent` | `safety_guard::tests::dynamic_keep_out_no_fly_zone_blocks_waypoints_inside_volume` | Dynamic Keep-Out `GeoShape` polygon + altitude enforcement |
| `fleet-edge-agent` | `safety_guard::tests::headwind_requires_more_rtb_energy_than_tailwind` | Physics-based wind-aware RTB energy & `Time-to-RTB` math |
| `fleet-edge-agent` | `mavlink_fc::tests::mavlink_udp_loopback_parses_telemetry_and_sends_arm_and_ned_setpoint` | Live MAVLink v2 UDP telemetry parsing, arming & local-NED setpoints |
| `fleet-edge-agent` | `nav_supervisor::tests::nav_supervisor_detects_jamming_fails_over_to_vio_then_trn_and_recovers` | GPS jamming failover (`VIO_OPTICAL -> TERRAIN_MATCHED`) & GNSS recovery |
| `fleet-net-chaos` | `tests::airborne_relay_bridges_disconnected_drone_during_cellular_blackout` | 2-hop multi-hop BFS bridging via 85m airborne relay |
| `fleet-cot-bridge` | `tests::generates_valid_atak_cot_xml_for_uas_and_tracks` | Standards-compliant ATAK CoT `<event>` XML generation |

### Quick Developer Commands

```bash
# Run full workspace unit test suite (15/15 passing, zero warnings)
cargo test --workspace

# Generate an offline 24h Mission Key Bundle (Ed25519 + ChaCha20-Poly1305)
cargo run --bin fleet-keygen -- --mission-id op-alpha --out logs/mission_keys.json

# Run live Phase 2 C2 Gateway (4 DDIL drones + 2 moving targets + AEAD + CoT)
cargo run --bin fleet-c2-gateway -- --bind 127.0.0.1:8080 --base-id base-alpha --with-sim

# Run Tactical C2 Web UI (http://127.0.0.1:5173/)
cd apps/c2-web && npm install && npm run dev

# Inject 3rd-party Keep-Out NFZ & ADS-B helicopter via Open Integration Python SDK
python sdk/python/example_third_party_sensor.py
```
