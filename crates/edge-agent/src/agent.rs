use std::time::Duration;

use anyhow::Result;
use fleet_common::hlc::Hlc;
use fleet_common::topics::entity_topic;
use fleet_proto::{Entity, FlightMode, LocalEnuPosition, PowerMode};
use prost::Message;
use tracing::{info, warn};
use zenoh::qos::CongestionControl;

use crate::flight_controller::FlightController;
use crate::safety_guard::SafetyEnergyGuard;

/// Autonomous onboard edge runtime for a single drone.
pub struct EdgeAgent<F: FlightController> {
    drone_id: String,
    fc: F,
    guard: SafetyEnergyGuard,
    hlc: Hlc,
    session: zenoh::Session,
    sim_dt_s: f64,
    tick_sleep: Duration,
}

impl<F: FlightController> EdgeAgent<F> {
    pub fn new(
        drone_id: impl Into<String>,
        fc: F,
        guard: SafetyEnergyGuard,
        session: zenoh::Session,
        sim_dt_s: f64,
        tick_sleep: Duration,
    ) -> Self {
        let drone_id = drone_id.into();
        let hlc = Hlc::new(&drone_id);
        Self {
            drone_id,
            fc,
            guard,
            hlc,
            session,
            sim_dt_s,
            tick_sleep,
        }
    }

    /// Executes a takeoff -> validated waypoint sequence -> RTB -> land cycle,
    /// continuously enforcing geofence & wind-aware energy limits and publishing Entity updates over Zenoh.
    pub async fn run_demo_mission(
        &mut self,
        takeoff_alt_m: f64,
        waypoints: Vec<LocalEnuPosition>,
    ) -> Result<()> {
        let topic = entity_topic(&self.drone_id);
        let publisher = self
            .session
            .declare_publisher(topic)
            .congestion_control(CongestionControl::Drop)
            .await
            .map_err(|e| anyhow::anyhow!("zenoh publisher error: {e}"))?;

        // Validate all waypoints through Safety Guard before launch.
        let mut safe_waypoints = Vec::new();
        for wp in waypoints {
            match self.guard.validate_target(&wp) {
                Ok(()) => safe_waypoints.push(wp),
                Err(err) => {
                    warn!(drone = %self.drone_id, %err, "SafetyGuard rejected unsafe waypoint");
                }
            }
        }

        info!(
            drone = %self.drone_id,
            alt_m = takeoff_alt_m,
            waypoints = safe_waypoints.len(),
            "Arming and launching mission"
        );
        self.fc.arm(true).await?;
        self.fc.takeoff(takeoff_alt_m).await?;

        let mut wp_idx = 0usize;
        let mut phase = "takeoff";
        let mut ticks = 0u32;

        loop {
            self.fc.step(self.sim_dt_s).await?;
            ticks += 1;

            let pos = self.fc.pos_enu();
            let home = self.fc.home_enu();
            let geofence_ok = self.guard.is_inside_geofence(&pos);

            // Sample preliminary snapshot to evaluate wind-aware energy budget.
            let pre = self.fc.snapshot(geofence_ok, 0.0, 0.0);
            let current_power_w = pre.power.voltage_v * pre.power.current_a;
            let eval = self.guard.evaluate_energy(
                &pos,
                &home,
                pre.kinematics.wind_east_mps,
                pre.kinematics.wind_north_mps,
                pre.power.remaining_wh,
                pre.power.temperature_c,
                current_power_w,
            );

            // Force wind-aware RTB if usable mission energy is exhausted.
            if eval.must_rtb && phase != "rtb" && phase != "land" {
                warn!(
                    drone = %self.drone_id,
                    remaining_wh = format!("{:.1}", pre.power.remaining_wh),
                    required_rtb_wh = format!("{:.1}", eval.required_rtb_wh),
                    "EnergyGuard triggered automatic wind-aware RTB"
                );
                let rtb_wp = LocalEnuPosition {
                    east_m: home.east_m,
                    north_m: home.north_m,
                    up_m: takeoff_alt_m,
                };
                self.fc
                    .goto_enu(rtb_wp, 10.0, FlightMode::Rtb, PowerMode::TransitLowPower)
                    .await?;
                phase = "rtb";
            }

            // State transitions when reaching current target.
            if self.fc.has_reached_target(1.5) {
                match phase {
                    "takeoff" | "search" => {
                        if wp_idx < safe_waypoints.len() {
                            let next_wp = safe_waypoints[wp_idx];
                            wp_idx += 1;
                            self.fc
                                .goto_enu(
                                    next_wp,
                                    10.0,
                                    FlightMode::Search,
                                    PowerMode::SearchAdaptive,
                                )
                                .await?;
                            phase = "search";
                        } else {
                            let rtb_wp = LocalEnuPosition {
                                east_m: home.east_m,
                                north_m: home.north_m,
                                up_m: takeoff_alt_m,
                            };
                            self.fc
                                .goto_enu(rtb_wp, 10.0, FlightMode::Rtb, PowerMode::TransitLowPower)
                                .await?;
                            phase = "rtb";
                        }
                    }
                    "rtb" => {
                        self.fc.land().await?;
                        phase = "land";
                    }
                    "land" => {
                        let snap = self.fc.snapshot(
                            geofence_ok,
                            eval.required_rtb_wh,
                            eval.time_to_rtb_s,
                        );
                        let entity = self.build_entity(snap);
                        let _ = publisher.put(entity.encode_to_vec()).await;
                        info!(drone = %self.drone_id, "Mission complete, safely landed");
                        break;
                    }
                    _ => break,
                }
            }

            // Publish Entity-Component state over Zenoh.
            let snap = self
                .fc
                .snapshot(geofence_ok, eval.required_rtb_wh, eval.time_to_rtb_s);
            let entity = self.build_entity(snap);
            publisher
                .put(entity.encode_to_vec())
                .await
                .map_err(|e| anyhow::anyhow!("zenoh publish error: {e}"))?;

            if ticks > 2000 {
                warn!(drone = %self.drone_id, "Demo tick limit reached, exiting");
                break;
            }
            tokio::time::sleep(self.tick_sleep).await;
        }

        Ok(())
    }

    fn build_entity(&mut self, snap: fleet_mock_sim::DroneTelemetry) -> Entity {
        let ts = self.hlc.tick();
        Entity {
            id: self.drone_id.clone(),
            updated_hlc_ms: ts.wall_ms,
            updated_hlc_counter: ts.counter,
            origin_node_id: self.drone_id.clone(),
            expires_at_ms: ts.wall_ms + 30_000,
            pose: Some(snap.pose),
            kinematics: Some(snap.kinematics),
            capability: Some(snap.capability),
            power: Some(snap.power),
            flight_status: Some(snap.flight_status),
            comms: Some(snap.comms),
            ..Default::default()
        }
    }
}
