# Modular Extensions (Open-Core Boundary)

This directory holds optional enterprise and advanced operational modules kept cleanly decoupled from the Apache-2.0 Open Core (`crates/`):

- `geo-c2-sync/` — Multi-base WAN Zenoh router peering, scoped downsampling, and cross-site Authority Lease handoffs (Phase 2).
- `cot-bridge/` — ATAK / Cursor-on-Target (CoT) interoperability bridge (Phase 2).
- `fleet-ota/` — Air-gapped signed A/B binary and offline map OTA deployer (Phase 3).
- `gps-denied-trn/` — EKF2 jamming/spoofing supervisor + VIO / GISNav terrain-relative navigation integration (Phase 4).
