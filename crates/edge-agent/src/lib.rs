//! OpenFleet onboard edge autonomy runtime (`fleet-edge-agent`).
//!
//! Runs identically against the pure-Rust kinematic simulator ([`flight_controller::MockSimController`])
//! and real PX4/ArduPilot hardware ([`mavlink_fc::MavlinkController`]) behind the
//! [`flight_controller::FlightController`] trait:
//! - [`safety_guard`]: Deterministic 3D keep-in geofence, dynamic Keep-Out No-Fly Zones, and wind-aware RTB energy reserves.
//! - [`daa`]: Cooperative ADS-B Detect-and-Avoid (DAA) 3D CPA supervisor for FAA Part 108 right-of-way yielding.
//! - [`nav_supervisor`]: GNSS jamming/spoofing detection and automatic `GPS_STD -> VIO_OPTICAL -> TERRAIN_MATCHED` failover.
//! - [`live_agent`]: DDIL-resilient mission executive with AEAD+Ed25519 verification, CBBA self-healing, Pop-Up Sync, and Airborne Relay.
//! - [`recorder`]: Foxglove-compatible MCAP black-box flight logger.

pub mod agent;
pub mod daa;
pub mod flight_controller;
pub mod live_agent;
pub mod mavlink_fc;
pub mod nav_supervisor;
pub mod recorder;
pub mod safety_guard;
