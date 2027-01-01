# OpenFleet 48-Hour Hardware OEM Integration Guide

**Zero Hardware Lock-In. Zero Prime-Contractor Competition. Apache-2.0 Open Core.**

OpenFleet is a 100% software-only fleet autonomy, DDIL mesh, and offline C2 platform. We do not manufacture drones, boats, or ground robots. Any airframe, UGV, or USV manufacturer running PX4, ArduPilot, or ROS 2 can integrate OpenFleet in under 48 hours and immediately offer multi-vendor teaming, cellular-free RF mesh, FAA Part 108 BVLOS ADS-B DAA yielding, dynamic No-Fly Zone detour routing, two-way ATAK CoT, MISB ST 0601.19 KLV, and signed air-gapped A/B OTA updates.

---

## Integration Path A: PX4 / ArduPilot Airframes (Multirotor, VTOL, Fixed-Wing, Rover)
No autopilot firmware forks required. OpenFleet runs as a single static ARM64 Rust binary (`fleet-edge-agent`) on your existing companion computer (Jetson Orin Nano, Raspberry Pi 5, Skynode/CubeNode Linux):

1. **Connect MAVLink v2:** Wire Pixhawk `TELEM2` (921600 baud) or USB/Ethernet UDP/TCP to the companion computer.
2. **Deploy ARM64 Binary & Watchdog:** Drop our CI-built `aarch64-unknown-linux-gnu` `fleet-edge-agent` + `fleet-ota-cli` binaries and [deploy/systemd/fleet-edge-agent.service](../deploy/systemd/fleet-edge-agent.service) onto the companion.
3. **Provision Offline Mission Keys:** Generate a mission key bundle (`fleet-keygen --cipher aes256gcm`) for zero-trust AEAD mesh comms with zero cloud server dependency.
4. **Configure Your Vehicle Profile:** Pass `--drone-id`, `--autopilot auto`, `--origin-lat/lon/alt`, and `--max-alt-m`. See [HARDWARE_BRINGUP.md](HARDWARE_BRINGUP.md) for the complete props-off bench checklist.

## Integration Path B: ROS 2 Robots (UGVs, USVs, Custom Autonomy Stacks)
Already running ROS 2 Humble or Jazzy (Nav2, Autoware, custom perception)?
- Run [adapters/ros2/openfleet_ros2_bridge.py](../adapters/ros2/openfleet_ros2_bridge.py) to bridge `/openfleet/detection_navsat` (`sensor_msgs/NavSatFix`) and `/openfleet/goal_navsat` straight into an OpenFleet multi-domain mission alongside PX4/ArduPilot aircraft.

## Integration Path C: Third-Party Sensors, Radars & Cameras
- **Onboard Vision (`perception/`):** Drop any custom YOLOv8/v11 `.onnx` model into [perception/sidecar.py](../perception/sidecar.py) for automatic WGS84 ground ray-casting, IoU tracking, and `<=64 KB` RF JPEG snapshots into C2.
- **External Sensors / ADS-B / UTM Feeds:** Publish JSON over HTTP (`POST /api/entities/publish`) using the zero-dependency Python SDK ([sdk/python/openfleet_sdk.py](../sdk/python/openfleet_sdk.py)) or stream bidirectional **ATAK CoT XML** (`GET /api/interop/cot`, `POST /api/interop/cot/ingest`) and **RFC 7946 GeoJSON** (`GET /api/export/geojson`, `POST /api/import/geojson`).

## MOSA & Regulatory Readiness Out of the Box
- **Pluggable Cryptography:** Runtime-selectable `ChaCha20-Poly1305`, FIPS-ready `AES-256-GCM`, or `No-Op` pass-through for hardware Type-1/MANET radios.
- **Defense & Public-Safety Standards:** Native ATAK CoT (2-way), MISB ST 0601.19 (STANAG 4609) KLV binary metadata, Foxglove MCAP black-box flight logs, in-browser Mission Replay, and one-click FAA Part 108 After-Action Audit Reports.
- **Permissive License Hygiene:** Core crates audited on every CI push via `cargo-deny` (`Apache-2.0` / `MIT` / `BSD`, zero GPL/AGPL contagion).
