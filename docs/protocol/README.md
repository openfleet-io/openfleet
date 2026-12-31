# OpenFleet Wire Protocol (`fleet-proto`)

## Zenoh Key Expression Space

| Topic Pattern | Pattern | Payload |
| :--- | :--- | :--- |
| `fleet/v1/entities/{entity_id}` | Best-effort Pub/Sub (`CongestionControl::Drop`) | `fleet.v1.Entity` (Protobuf) |
| `fleet/v1/cmd/{drone_id}` | Reliable RPC / Queryable | `fleet.v1.SignedCommand` (Ed25519 signed Protobuf) |
| `fleet/v1/sync/digest/{node_id}` | Anti-Entropy Queryable (Phase 2) | CRDT version vector / delta batch |
| `fleet/v1/local/{drone_id}/observations` | Local Zenoh SHM (Vision Sidecar ↔ Edge Agent) | `fleet.v1.Entity` (`Track` component) |

## Design Rules
- **MAVLink v2** stays strictly internal between `edge-agent` and the flight controller (UART/USB/local UDP). Never expose raw MAVLink on the fleet mesh.
- Every pose carries both **Global WGS84** and **Local ENU** coordinates plus `NavSource` and position uncertainty to support Phase 4 GPS-denied failover with zero protocol breakage.
