# OpenFleet Swarm Scale & Latency Benchmarks

OpenFleet ships with a reproducible, deterministic Pure-Rust benchmark binary (`fleet-bench`) so engineers, OEMs, and evaluators can verify throughput and tail latency on their own hardware in seconds.

## Run Locally
```bash
cargo run --release --bin fleet-bench
```

## Measured Results (Single-Core Release Build, Commodity x86_64 Laptop)

| Subsystem / Benchmark | Measured Throughput | Latency per Operation | Operational Implication |
| :--- | :--- | :--- | :--- |
| **AES-256-GCM AEAD + Protobuf v3 Roundtrip** | **671,745 frames/sec** | **1.49 us/frame** | Zero-trust FIPS-ready payload encryption adds negligible overhead even at 100+ aircraft @ 10 Hz |
| **ChaCha20-Poly1305 AEAD + Protobuf v3 Roundtrip** | **323,759 frames/sec** | **3.09 us/frame** | Fast constant-time software encryption on ARM64 SBCs without AES-NI |
| **Ed25519 Command Sign + Verify + ReplayGuard** | **12,519 cmds/sec** | **79.88 us/cmd** | Cryptographic command authentication & replay protection scales effortlessly to 100+ drones |
| **50-Drone CRDT Full-Fleet Merge** | **48,239 ticks/sec** | **20.73 us/tick** | Full 50-aircraft LWW CRDT state reconciliation completes in 0.02 ms |
| **50-Drone CBBA Self-Healing (20% Attrition)** | **13,315 heals/sec** | **75.10 us/heal** | 10 simultaneous aircraft losses (20 orphaned lanes) reallocated across survivors in <0.1 ms |
| **100-Drone CRDT Full-Fleet Merge** | **14,061 ticks/sec** | **71.12 us/tick** | Sub-0.1 ms state merge for 100 concurrent agents |
| **100-Drone CBBA Self-Healing (20% Attrition)** | **4,316 heals/sec** | **231.70 us/heal** | 20 simultaneous aircraft losses (40 orphaned lanes) healed in 0.23 ms |
| **2D Visibility-Graph NFZ Detour Pathfinder** | **1,408,450 routes/sec** | **0.71 us/route** | Real-time dynamic No-Fly Zone detour planning fits inside any 10-50 Hz control loop |
| **3-Drone RF Jammer TDOA Multilateration** | **3,125,000 solves/sec** | **0.32 us/solve** | Gauss-Newton nonlinear emitter geolocation runs instantaneously onboard or at Field C2 |

## Browser & Live C2 Verification
- Trigger **50-UAS** live stress mode directly inside the tactical C2 console (`POST /api/chaos/swarm-stress` with `{"count": 50}`) to verify smooth Deck.gl WebGL rendering, live CRDT entity updates, and multi-domain tracking across 50 concurrent vehicles.
