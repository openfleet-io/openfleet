# OpenFleet Documentation Hub

All engineering specifications, configuration references, hardware bring-up guides, and benchmarks for OpenFleet in one place.

| Document | Audience | Contents |
| :--- | :--- | :--- |
| [CONFIGURATION.md](CONFIGURATION.md) | Operators & Developers | Complete CLI flags, env vars, `FleetSpec` JSON schema (5 vehicle types), perception/ROS 2 options, and runtime APIs |
| [TECHNICAL_ARCHITECTURE.md](TECHNICAL_ARCHITECTURE.md) | Systems Architects | Full v0.7 system architecture, Protobuf wire schemas, pluggable crypto, CRDT/CBBA/DAA math, and 53-test verification matrix |
| [TECHNICAL_ARCHITECTURE.pdf](TECHNICAL_ARCHITECTURE.pdf) | Print / Executive Tech Review | 15-page typeset LaTeX PDF edition of the v0.7 Technical Architecture Specification |
| [BENCHMARKS.md](BENCHMARKS.md) | Performance & Scale Evaluators | Reproducible 50/100-drone Pure-Rust throughput and latency benchmarks (`fleet-bench`) |
| [OEM_INTEGRATION.md](OEM_INTEGRATION.md) | Drone / UGV / USV Manufacturers | 48-hour integration guide for PX4, ArduPilot, ROS 2, and third-party sensor OEMs |
| [HARDWARE_BRINGUP.md](HARDWARE_BRINGUP.md) | Field Engineers | Phase 3 Pixhawk 6C + Jetson Orin Nano / RPi5 bench checklist, systemd watchdog, and signed air-gapped A/B OTA |
| [protocol/README.md](protocol/README.md) | Protocol Integrators | Zenoh key-expression namespace and MAVLink isolation rules |

## Subsystem Guides
- **Tactical C2 Web Console:** [apps/c2-web/README.md](../apps/c2-web/README.md)
- **Modular Extensions (CoT, MISB KLV, A/B OTA):** [extensions/README.md](../extensions/README.md)
- **ONNX YOLO Edge Perception Sidecar:** [perception/README.md](../perception/README.md)
- **Python Plugin SDK:** [sdk/python/README.md](../sdk/python/README.md)
- **ROS 2 Multi-Domain Bridge:** [adapters/ros2/README.md](../adapters/ros2/README.md)
- **Linux PX4 SITL & Gazebo Setup:** [sim/linux-setup/README.md](../sim/linux-setup/README.md)
