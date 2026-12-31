# Real Autopilot SITL Setup (PX4 & ArduPilot MAVLink v2)

Before flying physical Pixhawk/ArduPilot hardware outdoors, validate `fleet-edge-agent --fc mavlink` against real autopilot firmware in Software-in-the-Loop (SITL) on Ubuntu Linux, WSL2, or macOS (OrbStack / Docker Desktop).

## Quick Start: 2-Drone Real ArduCopter SITL (Docker)

### 1. Start 2 Real ArduPilot SITL Drones
```bash
docker compose -f sim/docker-compose.sitl.yml up -d
```

### 2. Provision an Offline Mission Key Bundle
```bash
cargo run --bin fleet-keygen -- --mission-id sitl-01 --cipher aes256gcm --out logs/mission_keys.json
```

### 3. Launch OpenFleet C2 Gateway (Hardware/SITL Mode, No Mock Drones)
```bash
cargo run --bin fleet-c2-gateway -- --bind 127.0.0.1:8080 --with-sim false --keys logs/mission_keys.json
```

### 4. Attach Real MAVLink Edge Agents to Each SITL Autopilot
**Terminal A (Drone 1):**
```bash
cargo run --bin fleet-edge-agent -- \
  --drone-id drone-1 \
  --fc mavlink \
  --autopilot ardupilot \
  --target-sysid 1 \
  --mavlink tcpout:127.0.0.1:5760 \
  --keys logs/mission_keys.json
```

**Terminal B (Drone 2):**
```bash
cargo run --bin fleet-edge-agent -- \
  --drone-id drone-2 \
  --fc mavlink \
  --autopilot ardupilot \
  --target-sysid 2 \
  --mavlink tcpout:127.0.0.1:5770 \
  --keys logs/mission_keys.json
```

### 5. Fly from OpenFleet C2 Map
Open `http://127.0.0.1:5173/` (`cd apps/c2-web && npm run dev`) and launch a Search/Patrol sector or draw a Keep-Out No-Fly Zone. `MavlinkController` automatically switches ArduCopter into `GUIDED` mode (or pre-streams setpoints and engages `OFFBOARD` mode on PX4), arms, takes off, and streams NED setpoints while enforcing your onboard `SafetyEnergyGuard`.

## PX4 SITL + Gazebo Harmonic (Ubuntu 24.04)
For PX4 SITL instances exposing offboard MAVLink UDP on ports `14540`, `14541`, ...:
```bash
cargo run --bin fleet-edge-agent -- \
  --drone-id drone-1 \
  --fc mavlink \
  --autopilot px4 \
  --mavlink udpin:0.0.0.0:14540 \
  --keys logs/mission_keys.json
```
