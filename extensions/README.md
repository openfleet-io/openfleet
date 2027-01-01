# Modular Extensions (Open-Core Boundary)

This directory holds optional enterprise and advanced operational modules kept cleanly decoupled from the Apache-2.0 Open Core (`crates/`):

- `cot-bridge/`: ATAK Cursor-on-Target (CoT) XML serializer for friendly UAS, ADS-B contacts, and fused ISR tracks.
- `misb-klv/`: Pure-Rust MISB ST 0601.19 (STANAG 4609) KLV binary metadata encoder with BCC-16 checksum verification.
- `fleet-ota/`: Ed25519 + SHA-256 signed air-gapped A/B OTA manifest verifier, atomic rollback slot manager, and `fleet-ota-cli` utility.
- `gps-denied-trn/` (Phase 4 planned): Live PX4 `EKF2` jamming/spoofing bindings + stereo VIO / GISNav terrain-relative navigation.
