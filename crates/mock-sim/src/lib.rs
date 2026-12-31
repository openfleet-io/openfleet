use fleet_common::geo::{enu_bearing_deg, enu_distance_3d_m, GeoOrigin};
use fleet_proto::{
    CommsLink, FlightMode, FlightStatus, Kinematics, LinkBearer, LocalEnuPosition, NavSource, Pose,
    PowerMode, PowerState, VehicleCapability, VehicleKind,
};

/// Physics parameters for a simulated multirotor drone.
#[derive(Debug, Clone)]
pub struct MockDroneConfig {
    pub drone_id: String,
    pub origin: GeoOrigin,
    pub home_enu: LocalEnuPosition,
    pub wind_east_mps: f64,
    pub wind_north_mps: f64,
    pub battery_capacity_wh: f64,
    pub initial_battery_pct: f64,
    pub hover_power_w: f64,
    pub cruise_speed_mps: f64,
    pub optimal_range_speed_mps: f64,
    pub ambient_temp_c: f64,
}

impl MockDroneConfig {
    pub fn default_for(drone_id: impl Into<String>, home_enu: LocalEnuPosition) -> Self {
        Self {
            drone_id: drone_id.into(),
            origin: GeoOrigin::new(37.4275, -122.1697, 30.0),
            home_enu,
            wind_east_mps: -4.5,
            wind_north_mps: -2.0,
            battery_capacity_wh: 110.0,
            initial_battery_pct: 95.0,
            hover_power_w: 185.0,
            cruise_speed_mps: 12.0,
            optimal_range_speed_mps: 10.0,
            ambient_temp_c: 18.0,
        }
    }
}

/// Snapshot of simulated vehicle state emitted to EdgeAgent.
#[derive(Debug, Clone)]
pub struct DroneTelemetry {
    pub pose: Pose,
    pub kinematics: Kinematics,
    pub power: PowerState,
    pub flight_status: FlightStatus,
    pub capability: VehicleCapability,
    pub comms: CommsLink,
}

/// Pure-Rust kinematic 3D drone simulator with wind drag and LiPo energy draw.
#[derive(Debug, Clone)]
pub struct MockDroneSim {
    cfg: MockDroneConfig,
    pos_enu: LocalEnuPosition,
    vel_enu: (f64, f64, f64),
    heading_deg: f64,
    armed: bool,
    mode: FlightMode,
    power_mode: PowerMode,
    target_enu: Option<LocalEnuPosition>,
    target_speed_mps: f64,
    remaining_wh: f64,
    last_total_w: f64,
    status_note: String,
}

impl MockDroneSim {
    pub fn new(cfg: MockDroneConfig) -> Self {
        let remaining_wh = cfg.battery_capacity_wh * (cfg.initial_battery_pct / 100.0);
        let start = cfg.home_enu;
        Self {
            cfg,
            pos_enu: start,
            vel_enu: (0.0, 0.0, 0.0),
            heading_deg: 0.0,
            armed: false,
            mode: FlightMode::Disarmed,
            power_mode: PowerMode::Normal,
            target_enu: None,
            target_speed_mps: 10.0,
            remaining_wh,
            last_total_w: 12.0,
            status_note: "ready".into(),
        }
    }

    pub fn home_enu(&self) -> LocalEnuPosition {
        self.cfg.home_enu
    }

    pub fn pos_enu(&self) -> LocalEnuPosition {
        self.pos_enu
    }

    pub fn origin(&self) -> GeoOrigin {
        self.cfg.origin
    }

    pub fn arm(&mut self, arm: bool) {
        self.armed = arm;
        self.mode = if arm {
            FlightMode::Idle
        } else {
            self.vel_enu = (0.0, 0.0, 0.0);
            FlightMode::Disarmed
        };
        self.status_note = if arm { "armed" } else { "disarmed" }.into();
    }

    pub fn takeoff(&mut self, alt_m: f64) {
        if !self.armed {
            self.arm(true);
        }
        self.mode = FlightMode::Takeoff;
        self.power_mode = PowerMode::TransitLowPower;
        self.target_enu = Some(LocalEnuPosition {
            east_m: self.pos_enu.east_m,
            north_m: self.pos_enu.north_m,
            up_m: alt_m.max(5.0),
        });
        self.target_speed_mps = 4.0;
        self.status_note = format!("taking off to {:.0}m", alt_m);
    }

    pub fn goto_enu(
        &mut self,
        target: LocalEnuPosition,
        speed_mps: f64,
        mode: FlightMode,
        power_mode: PowerMode,
    ) {
        if !self.armed {
            self.arm(true);
        }
        self.mode = mode;
        self.power_mode = power_mode;
        self.target_enu = Some(target);
        self.target_speed_mps = speed_mps.clamp(1.0, self.cfg.cruise_speed_mps);
    }

    pub fn land(&mut self) {
        self.mode = FlightMode::Land;
        self.power_mode = PowerMode::TransitLowPower;
        self.target_enu = Some(LocalEnuPosition {
            east_m: self.pos_enu.east_m,
            north_m: self.pos_enu.north_m,
            up_m: 0.0,
        });
        self.target_speed_mps = 2.5;
        self.status_note = "landing".into();
    }

    pub fn perch_and_stare(&mut self) {
        self.armed = false;
        self.vel_enu = (0.0, 0.0, 0.0);
        self.pos_enu.up_m = 0.0;
        self.target_enu = None;
        self.mode = FlightMode::PerchAndStare;
        self.power_mode = PowerMode::PerchAndStare;
        self.status_note = "perch-and-stare sentinel (0W propulsion)".into();
    }

    pub fn has_reached_target(&self, tolerance_m: f64) -> bool {
        match &self.target_enu {
            Some(t) => enu_distance_3d_m(&self.pos_enu, t) <= tolerance_m,
            None => true,
        }
    }

    /// Advances kinematic motion and energy consumption by `dt_s` seconds.
    pub fn step(&mut self, dt_s: f64) {
        if dt_s <= 0.0 || !dt_s.is_finite() {
            return;
        }
        let mut climb_rate = 0.0;

        if self.armed {
            if let Some(target) = self.target_enu {
                let dist = enu_distance_3d_m(&self.pos_enu, &target);
                if dist > 0.25 {
                    let step_dist = (self.target_speed_mps * dt_s).min(dist);
                    let ratio = step_dist / dist;
                    let de = (target.east_m - self.pos_enu.east_m) * ratio;
                    let dn = (target.north_m - self.pos_enu.north_m) * ratio;
                    let du = (target.up_m - self.pos_enu.up_m) * ratio;

                    self.pos_enu.east_m += de;
                    self.pos_enu.north_m += dn;
                    self.pos_enu.up_m = (self.pos_enu.up_m + du).max(0.0);

                    self.vel_enu = (de / dt_s, dn / dt_s, du / dt_s);
                    climb_rate = self.vel_enu.2;
                    if (de * de + dn * dn).sqrt() > 0.05 {
                        self.heading_deg = enu_bearing_deg(
                            &LocalEnuPosition {
                                east_m: 0.0,
                                north_m: 0.0,
                                up_m: 0.0,
                            },
                            &LocalEnuPosition {
                                east_m: de,
                                north_m: dn,
                                up_m: 0.0,
                            },
                        );
                    }
                } else {
                    self.pos_enu = target;
                    self.vel_enu = (0.0, 0.0, 0.0);
                    if self.mode == FlightMode::Land
                        || (self.mode == FlightMode::Rtb && self.pos_enu.up_m <= 0.3)
                    {
                        self.armed = false;
                        self.mode = FlightMode::Disarmed;
                        self.target_enu = None;
                        self.status_note = "landed".into();
                    }
                }
            } else {
                self.vel_enu = (0.0, 0.0, 0.0);
            }
        } else {
            self.vel_enu = (0.0, 0.0, 0.0);
        }

        // Compute realistic propulsion + compute + radio power draw (Watts).
        let propulsion_w = if self.armed {
            let air_vx = self.vel_enu.0 - self.cfg.wind_east_mps;
            let air_vy = self.vel_enu.1 - self.cfg.wind_north_mps;
            let airspeed_sq = air_vx * air_vx + air_vy * air_vy;
            let drag_w = 0.38 * airspeed_sq;
            let climb_w = if climb_rate > 0.0 {
                climb_rate * 28.0
            } else {
                climb_rate * 8.0
            };
            (self.cfg.hover_power_w + drag_w + climb_w).max(60.0)
        } else {
            0.0
        };

        let compute_and_radio_w = match self.power_mode {
            PowerMode::PerchAndStare => 6.5,
            PowerMode::TransitLowPower => 10.0,
            PowerMode::SearchAdaptive => 14.0,
            PowerMode::ActiveTrack => 20.0,
            _ => 12.0,
        };

        let on_home_dock = !self.armed
            && self.mode == FlightMode::Disarmed
            && enu_distance_3d_m(&self.pos_enu, &self.home_enu()) < 5.0;

        if on_home_dock {
            // Rapid dock recharge while landed at home so 24/7 autonomous fleets stay mission-ready.
            self.last_total_w = 0.0;
            if self.remaining_wh < self.cfg.battery_capacity_wh {
                let charge_wh = 240.0 * (dt_s / 3600.0);
                self.remaining_wh =
                    (self.remaining_wh + charge_wh).min(self.cfg.battery_capacity_wh);
                if self.remaining_wh / self.cfg.battery_capacity_wh < 0.99 {
                    self.status_note = "charging-on-dock".into();
                } else {
                    self.status_note = "ready-on-dock".into();
                }
            }
        } else {
            let total_w = propulsion_w + compute_and_radio_w;
            self.last_total_w = total_w;
            let energy_used_wh = total_w * (dt_s / 3600.0);
            self.remaining_wh = (self.remaining_wh - energy_used_wh).max(0.0);
        }
    }

    pub fn snapshot(
        &self,
        geofence_ok: bool,
        required_rtb_wh: f64,
        time_to_rtb_s: f64,
    ) -> DroneTelemetry {
        let battery_pct =
            (self.remaining_wh / self.cfg.battery_capacity_wh * 100.0).clamp(0.0, 100.0);
        // 6S LiPo approximate voltage curve (25.2V full -> 21.0V empty).
        let voltage_v = 21.0 + 4.2 * (battery_pct / 100.0);
        let groundspeed_mps = (self.vel_enu.0.powi(2) + self.vel_enu.1.powi(2)).sqrt();
        let est_power_w = self.last_total_w;

        DroneTelemetry {
            pose: Pose {
                global: Some(self.cfg.origin.enu_to_wgs84(&self.pos_enu)),
                local_enu: Some(self.pos_enu),
                heading_deg: self.heading_deg,
                position_std_m: 0.4,
                nav_source: NavSource::Simulated as i32,
            },
            kinematics: Kinematics {
                vx_east_mps: self.vel_enu.0,
                vy_north_mps: self.vel_enu.1,
                vz_up_mps: self.vel_enu.2,
                groundspeed_mps,
                wind_east_mps: self.cfg.wind_east_mps,
                wind_north_mps: self.cfg.wind_north_mps,
            },
            power: PowerState {
                remaining_wh: self.remaining_wh,
                battery_pct,
                voltage_v,
                current_a: est_power_w / voltage_v.max(1.0),
                temperature_c: self.cfg.ambient_temp_c,
                required_rtb_wh,
                time_to_rtb_s,
                power_mode: self.power_mode as i32,
            },
            flight_status: FlightStatus {
                mode: self.mode as i32,
                armed: self.armed,
                geofence_ok,
                remote_id_ok: true,
                status_note: self.status_note.clone(),
            },
            capability: VehicleCapability {
                kind: VehicleKind::Multirotor as i32,
                cruise_speed_mps: self.cfg.cruise_speed_mps,
                optimal_range_speed_mps: self.cfg.optimal_range_speed_mps,
                max_altitude_m: 120.0,
                battery_capacity_wh: self.cfg.battery_capacity_wh,
                sensor_hfov_deg: 72.0,
                sensor_vfov_deg: 45.0,
            },
            comms: CommsLink {
                bearer: LinkBearer::LocalSim as i32,
                rtt_ms: 2,
                packet_loss_pct: 0.0,
                tx_power_dbm: 14.0,
                connected_peers: 3,
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn takeoff_transit_land_and_perch_power_savings() {
        let home = LocalEnuPosition {
            east_m: 0.0,
            north_m: 0.0,
            up_m: 0.0,
        };
        let mut sim = MockDroneSim::new(MockDroneConfig::default_for("drone-1", home));
        // Zero/negative dt must not produce NaN.
        sim.step(0.0);
        sim.step(-1.0);
        assert!(sim.pos_enu().east_m.is_finite());

        sim.takeoff(30.0);
        for _ in 0..20 {
            sim.step(0.5);
        }
        assert!((sim.pos_enu().up_m - 30.0).abs() < 0.5);
        let flying_snap = sim.snapshot(true, 10.0, 600.0);
        let flying_w = flying_snap.power.voltage_v * flying_snap.power.current_a;
        assert!(
            flying_w > 150.0,
            "expected realistic hover/climb wattage, got {flying_w}"
        );

        // Switch to 0W Perch-and-Stare sentinel mode -> power drops to ~6.5W compute/radio.
        sim.perch_and_stare();
        sim.step(1.0);
        let perch_snap = sim.snapshot(true, 0.0, 3600.0);
        let perch_w = perch_snap.power.voltage_v * perch_snap.power.current_a;
        assert!(!perch_snap.flight_status.armed);
        assert!(
            perch_w < 10.0,
            "expected 0W propulsion perch draw < 10W, got {perch_w}"
        );
    }
}
