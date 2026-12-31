use anyhow::Result;
use async_trait::async_trait;
use fleet_mock_sim::{DroneTelemetry, MockDroneConfig, MockDroneSim};
use fleet_proto::{FlightMode, LocalEnuPosition, PowerMode};

/// Hardware-agnostic flight controller interface.
/// Implemented by `MockSimController` (instant 30-sec dev sim) and `MavlinkController` (PX4 / ArduPilot).
#[async_trait]
pub trait FlightController: Send + Sync {
    async fn arm(&mut self, arm: bool) -> Result<()>;
    async fn takeoff(&mut self, alt_m: f64) -> Result<()>;
    async fn goto_enu(
        &mut self,
        target: LocalEnuPosition,
        speed_mps: f64,
        mode: FlightMode,
        power_mode: PowerMode,
    ) -> Result<()>;
    async fn land(&mut self) -> Result<()>;
    async fn perch_and_stare(&mut self) -> Result<()>;
    async fn step(&mut self, dt_s: f64) -> Result<()>;
    fn has_reached_target(&self, tolerance_m: f64) -> bool;
    fn home_enu(&self) -> LocalEnuPosition;
    fn pos_enu(&self) -> LocalEnuPosition;
    fn snapshot(
        &self,
        geofence_ok: bool,
        required_rtb_wh: f64,
        time_to_rtb_s: f64,
    ) -> DroneTelemetry;
}

/// Pure-Rust kinematic simulator implementation for zero-dependency onboarding.
pub struct MockSimController {
    sim: MockDroneSim,
}

impl MockSimController {
    pub fn new(cfg: MockDroneConfig) -> Self {
        Self {
            sim: MockDroneSim::new(cfg),
        }
    }
}

#[async_trait]
impl FlightController for MockSimController {
    async fn arm(&mut self, arm: bool) -> Result<()> {
        self.sim.arm(arm);
        Ok(())
    }

    async fn takeoff(&mut self, alt_m: f64) -> Result<()> {
        self.sim.takeoff(alt_m);
        Ok(())
    }

    async fn goto_enu(
        &mut self,
        target: LocalEnuPosition,
        speed_mps: f64,
        mode: FlightMode,
        power_mode: PowerMode,
    ) -> Result<()> {
        self.sim.goto_enu(target, speed_mps, mode, power_mode);
        Ok(())
    }

    async fn land(&mut self) -> Result<()> {
        self.sim.land();
        Ok(())
    }

    async fn perch_and_stare(&mut self) -> Result<()> {
        self.sim.perch_and_stare();
        Ok(())
    }

    async fn step(&mut self, dt_s: f64) -> Result<()> {
        self.sim.step(dt_s);
        Ok(())
    }

    fn has_reached_target(&self, tolerance_m: f64) -> bool {
        self.sim.has_reached_target(tolerance_m)
    }

    fn home_enu(&self) -> LocalEnuPosition {
        self.sim.home_enu()
    }

    fn pos_enu(&self) -> LocalEnuPosition {
        self.sim.pos_enu()
    }

    fn snapshot(
        &self,
        geofence_ok: bool,
        required_rtb_wh: f64,
        time_to_rtb_s: f64,
    ) -> DroneTelemetry {
        self.sim
            .snapshot(geofence_ok, required_rtb_wh, time_to_rtb_s)
    }
}
