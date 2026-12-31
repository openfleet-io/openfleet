# Security & Flight-Safety Policy

OpenFleet manages cryptographic command authority, zero-trust mesh encryption, and autonomous aircraft safety boundaries (`SafetyEnergyGuard`). We take security and flight-safety bugs seriously.

## Scope

Please report vulnerabilities affecting:
- **Cryptography & Authentication:** `MissionCipher` (ChaCha20-Poly1305 AEAD), `SignedCommand` (Ed25519), `ReplayGuard`, `AuthorityLease` epoch enforcement, or `fleet-keygen`.
- **Flight Safety Guards:** Bypasses of 3D keep-in geofences, dynamic `GeoShape` Keep-Out No-Fly Zones, wind-aware `E_RTB` return reserves, or MAVLink setpoint validation.
- **C2 Gateway & Mesh Exposure:** Unauthenticated command injection, WebSocket/API privilege escalation, or denial-of-service in packet parsing.

## Reporting a Vulnerability

**Do not open a public GitHub issue for security or flight-safety vulnerabilities.**

Instead, please report them privately via **GitHub Security Advisories** ("Report a vulnerability" in the repository's Security tab) with:
1. A clear description of the issue and affected crate/file.
2. Steps to reproduce or a minimal failing Rust unit test.
3. Any suggested fix or mitigation.

We aim to acknowledge reports within **72 hours** and coordinate disclosure once a fix is verified.

## Flight Testing Disclaimer

OpenFleet is provided under the Apache-2.0 license without warranty. Always validate changes in simulation (`MockSimController` and PX4 SITL) before outdoor flight, maintain a manual RC safety pilot override during all field tests, and comply with local aviation regulations.
