//! OpenFleet core shared library (`fleet-common`).
//!
//! Provides hardware-agnostic primitives shared across onboard edge agents and
//! geo-distributed C2 gateways:
//! - [`geo`]: WGS84 <-> local ENU coordinate transforms and 2D/3D distances.
//! - [`hlc`] & [`store`]: Hybrid Logical Clocks and partition-tolerant LWW CRDT [`store::EntityStore`].
//! - [`planner`] & [`cbba`]: Energy-weighted polygon ISR planning and decentralized CBBA self-healing.
//! - [`fusion`]: Inverse-variance multi-drone track fusion with [`fleet_proto::Provenance`] lineage.
//! - [`auth`] & [`security`]: Ed25519 command signatures, ChaCha20-Poly1305 AEAD, replay guard, and offline key bundles.
//! - [`topics`]: Canonical Eclipse Zenoh topic key expressions.

pub mod auth;
pub mod cbba;
pub mod emitter;
pub mod fusion;
pub mod geo;
pub mod hlc;
pub mod planner;
pub mod security;
pub mod station;
pub mod store;
pub mod topics;
