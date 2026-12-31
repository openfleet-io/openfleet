# Contributing to OpenFleet

Thank you for your interest in contributing to OpenFleet! We welcome bug reports, documentation improvements, simulation scenarios, hardware flight-controller adapters, and third-party sensor plugins.

## Quick Development Setup

### Prerequisites
- **Rust** (stable, edition 2021+)
- **Node.js** 20+ (for `apps/c2-web`)
- **Python** 3.10+ (for `sdk/python` examples)
- *Note:* `protoc` is vendored automatically via `protoc-bin-vendored`; no manual Protobuf compiler install is needed.

### Verify Your Environment
```bash
# Run all Rust workspace unit tests (must pass with zero warnings)
cargo test --workspace

# Check TypeScript and production frontend build
cd apps/c2-web && npm install && npm run build

# Optional: verify dependency license hygiene (Apache-2.0 / MIT / BSD-3)
cargo deny check
```

## Open-Core Architecture Guidelines

1. **Permissive Core Dependencies Only:** All dependencies added to `proto/` and `crates/` must use permissive licenses (`Apache-2.0`, `MIT`, `BSD-2-Clause`, `BSD-3-Clause`, `ISC`, or `Zlib`). Do not introduce GPL/AGPL dependencies into the core workspace.
2. **Keep Safety Deterministic:** Any AI or perception contribution must publish structured `fleet.v1.Entity` updates (e.g., `Track`, `GeoShape`) or draft proposals. Never bypass `SafetyEnergyGuard`, `ReplayGuard`, or Ed25519 command verification.
3. **Hardware Agnosticism:** Airframe-specific logic belongs behind the `FlightController` trait (`crates/edge-agent/src/flight_controller.rs`), keeping mission logic testable in both `MockSimController` and real MAVLink hardware.

## Developer Certificate of Origin (DCO)

All commits must include a `Signed-off-by` line certifying that you have the right to submit the code under the Apache-2.0 license:

```bash
git commit -s -m "feat(safety): add KML import for Keep-Out No-Fly Zones"
```

## Pull Request Checklist

- [ ] `cargo test --workspace` passes with zero warnings.
- [ ] `npm run build` passes cleanly if `apps/c2-web/` was modified.
- [ ] New safety, crypto, or coordination behavior includes a focused unit test.
- [ ] No local logs, private keys, or LaTeX build artifacts are staged.
