use std::fs;
use std::path::Path;

use anyhow::Result;
use fleet_common::geo::{enu_bearing_deg, enu_distance_3d_m, GeoOrigin};
use fleet_proto::{
    CommsLink, FlightMode, FlightStatus, Kinematics, LinkBearer, LocalEnuPosition, NavSource, Pose,
    PowerMode, PowerState, VehicleCapability, VehicleKind,
};
use serde::{Deserialize, Serialize};

/// Configurable vehicle class for JSON fleet specs, CLI presets, and runtime spawning.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum SimVehicleKind {
    Multirotor,
    Vtol,
    FixedWing,
    Ground,
    Maritime,
}

impl SimVehicleKind {
    pub fn to_proto(self) -> VehicleKind {
        match self {
            SimVehicleKind::Multirotor => VehicleKind::Multirotor,
            SimVehicleKind::Vtol => VehicleKind::Vtol,
            SimVehicleKind::FixedWing => VehicleKind::FixedWing,
            SimVehicleKind::Ground => VehicleKind::Ground,
            SimVehicleKind::Maritime => VehicleKind::Maritime,
        }
    }

    pub fn from_proto(kind: VehicleKind) -> Self {
        match kind {
            VehicleKind::Vtol => SimVehicleKind::Vtol,
            VehicleKind::FixedWing => SimVehicleKind::FixedWing,
            VehicleKind::Ground => SimVehicleKind::Ground,
            VehicleKind::Maritime => SimVehicleKind::Maritime,
            _ => SimVehicleKind::Multirotor,
        }
    }

    pub fn is_surface(self) -> bool {
        matches!(self, SimVehicleKind::Ground | SimVehicleKind::Maritime)
    }

    pub fn default_altitude_m(self) -> f64 {
        match self {
            SimVehicleKind::Multirotor => 45.0,
            SimVehicleKind::Vtol => 75.0,
            SimVehicleKind::FixedWing => 95.0,
            SimVehicleKind::Ground | SimVehicleKind::Maritime => 0.0,
        }
    }
}

/// Declarative JSON specification for a single simulated autonomous vehicle.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SimVehicleSpec {
    pub id: String,
    pub kind: SimVehicleKind,
    #[serde(default)]
    pub home_east_m: f64,
    #[serde(default)]
    pub home_north_m: f64,
    pub default_alt_m: Option<f64>,
    pub initial_battery_pct: Option<f64>,
    pub battery_capacity_wh: Option<f64>,
    pub cruise_speed_mps: Option<f64>,
    pub min_airspeed_mps: Option<f64>,
    pub max_turn_rate_deg_s: Option<f64>,
    pub hover_power_w: Option<f64>,
    pub cruise_power_w: Option<f64>,
    pub max_altitude_m: Option<f64>,
    pub sensor_hfov_deg: Option<f64>,
    pub sensor_vfov_deg: Option<f64>,
}

/// Configurable fleet manifest loadable from JSON (`--fleet-config`) or built-in presets (`--fleet-preset`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FleetSpec {
    pub name: String,
    #[serde(default)]
    pub description: String,
    pub vehicles: Vec<SimVehicleSpec>,
}

impl FleetSpec {
    pub fn load_from_file(path: impl AsRef<Path>) -> Result<Self> {
        let raw = fs::read_to_string(path)?;
        Ok(serde_json::from_str(&raw)?)
    }

    /// Built-in configurable fleet presets: `default`, `mixed`, `maritime`.
    pub fn preset(name: &str) -> Result<Self> {
        match name.to_lowercase().as_str() {
            "default" | "quads" => Ok(Self {
                name: "default".into(),
                description: "4 homogeneous ISR multirotors on staggered altitude lanes".into(),
                vehicles: vec![
                    SimVehicleSpec::simple("drone-1", SimVehicleKind::Multirotor, -20.0, 0.0, 35.0, 96.0),
                    SimVehicleSpec::simple("drone-2", SimVehicleKind::Multirotor, 0.0, 0.0, 45.0, 88.0),
                    SimVehicleSpec::simple("drone-3", SimVehicleKind::Multirotor, 20.0, 0.0, 55.0, 82.0),
                    SimVehicleSpec::simple("drone-4", SimVehicleKind::Multirotor, 40.0, 0.0, 65.0, 94.0),
                ],
            }),
            "mixed" | "multi-domain" => Ok(Self {
                name: "mixed".into(),
                description: "Heterogeneous Multi-Domain Fleet: Fixed-Wing scout, VTOL, 2 Quadrotors, Ground UGV, Maritime USV".into(),
                vehicles: vec![
                    SimVehicleSpec::simple("fw-scout-1", SimVehicleKind::FixedWing, -45.0, 0.0, 95.0, 94.0),
                    SimVehicleSpec::simple("vtol-1", SimVehicleKind::Vtol, -20.0, 0.0, 75.0, 92.0),
                    SimVehicleSpec::simple("drone-1", SimVehicleKind::Multirotor, 0.0, 0.0, 40.0, 95.0),
                    SimVehicleSpec::simple("drone-2", SimVehicleKind::Multirotor, 20.0, 0.0, 55.0, 89.0),
                    SimVehicleSpec::simple("ugv-1", SimVehicleKind::Ground, 45.0, 10.0, 0.0, 96.0),
                    SimVehicleSpec::simple("usv-1", SimVehicleKind::Maritime, 70.0, -25.0, 0.0, 93.0),
                ],
            }),
            "maritime" | "coastal" => Ok(Self {
                name: "maritime".into(),
                description: "Coastal ISR & Surface Interdiction: VTOL + Fixed-Wing + 2 Maritime USVs".into(),
                vehicles: vec![
                    SimVehicleSpec::simple("fw-coastal-1", SimVehicleKind::FixedWing, -30.0, 0.0, 100.0, 95.0),
                    SimVehicleSpec::simple("vtol-1", SimVehicleKind::Vtol, 0.0, 0.0, 70.0, 92.0),
                    SimVehicleSpec::simple("usv-alpha", SimVehicleKind::Maritime, 30.0, -20.0, 0.0, 96.0),
                    SimVehicleSpec::simple("usv-bravo", SimVehicleKind::Maritime, 55.0, -20.0, 0.0, 91.0),
                ],
            }),
            other => anyhow::bail!(
                "unknown fleet preset '{other}' (supported: default, mixed, maritime)"
            ),
        }
    }
}

impl SimVehicleSpec {
    pub fn simple(
        id: impl Into<String>,
        kind: SimVehicleKind,
        home_east_m: f64,
        home_north_m: f64,
        default_alt_m: f64,
        initial_battery_pct: f64,
    ) -> Self {
        Self {
            id: id.into(),
            kind,
            home_east_m,
            home_north_m,
            default_alt_m: Some(default_alt_m),
            initial_battery_pct: Some(initial_battery_pct),
            battery_capacity_wh: None,
            cruise_speed_mps: None,
            min_airspeed_mps: None,
            max_turn_rate_deg_s: None,
            hover_power_w: None,
            cruise_power_w: None,
            max_altitude_m: None,
            sensor_hfov_deg: None,
            sensor_vfov_deg: None,
        }
    }

    pub fn resolved_default_alt_m(&self) -> f64 {
        if self.kind.is_surface() {
            0.0
        } else {
            self.default_alt_m
                .unwrap_or_else(|| self.kind.default_altitude_m())
        }
    }
}

/// Physics parameters for a configurable autonomous vehicle (Multirotor, VTOL, Fixed-Wing, Ground UGV, Maritime USV).
#[derive(Debug, Clone)]
pub struct MockDroneConfig {
    pub drone_id: String,
    pub vehicle_kind: VehicleKind,
    pub origin: GeoOrigin,
    pub home_enu: LocalEnuPosition,
    pub wind_east_mps: f64,
    pub wind_north_mps: f64,
    pub battery_capacity_wh: f64,
    pub initial_battery_pct: f64,
    pub hover_power_w: f64,
    pub cruise_power_w: f64,
    pub cruise_speed_mps: f64,
    pub optimal_range_speed_mps: f64,
    pub min_airspeed_mps: f64,
    pub max_turn_rate_deg_s: f64,
    pub vtol_transition_alt_m: f64,
    pub max_altitude_m: f64,
    pub sensor_hfov_deg: f64,
    pub sensor_vfov_deg: f64,
    pub ambient_temp_c: f64,
}

impl MockDroneConfig {
    pub fn default_for(drone_id: impl Into<String>, home_enu: LocalEnuPosition) -> Self {
        Self::multirotor(drone_id, home_enu)
    }

    pub fn multirotor(drone_id: impl Into<String>, home_enu: LocalEnuPosition) -> Self {
        Self {
            drone_id: drone_id.into(),
            vehicle_kind: VehicleKind::Multirotor,
            origin: GeoOrigin::new(37.4275, -122.1697, 30.0),
            home_enu,
            wind_east_mps: -4.5,
            wind_north_mps: -2.0,
            battery_capacity_wh: 110.0,
            initial_battery_pct: 95.0,
            hover_power_w: 185.0,
            cruise_power_w: 185.0,
            cruise_speed_mps: 12.0,
            optimal_range_speed_mps: 10.0,
            min_airspeed_mps: 0.0,
            max_turn_rate_deg_s: 180.0,
            vtol_transition_alt_m: 0.0,
            max_altitude_m: 120.0,
            sensor_hfov_deg: 72.0,
            sensor_vfov_deg: 45.0,
            ambient_temp_c: 18.0,
        }
    }

    pub fn fixed_wing(drone_id: impl Into<String>, home_enu: LocalEnuPosition) -> Self {
        Self {
            drone_id: drone_id.into(),
            vehicle_kind: VehicleKind::FixedWing,
            origin: GeoOrigin::new(37.4275, -122.1697, 30.0),
            home_enu,
            wind_east_mps: -4.5,
            wind_north_mps: -2.0,
            battery_capacity_wh: 380.0,
            initial_battery_pct: 95.0,
            hover_power_w: 75.0,
            cruise_power_w: 65.0,
            cruise_speed_mps: 24.0,
            optimal_range_speed_mps: 19.0,
            min_airspeed_mps: 14.0,
            max_turn_rate_deg_s: 38.0,
            vtol_transition_alt_m: 0.0,
            max_altitude_m: 150.0,
            sensor_hfov_deg: 86.0,
            sensor_vfov_deg: 55.0,
            ambient_temp_c: 18.0,
        }
    }

    pub fn vtol(drone_id: impl Into<String>, home_enu: LocalEnuPosition) -> Self {
        Self {
            drone_id: drone_id.into(),
            vehicle_kind: VehicleKind::Vtol,
            origin: GeoOrigin::new(37.4275, -122.1697, 30.0),
            home_enu,
            wind_east_mps: -4.5,
            wind_north_mps: -2.0,
            battery_capacity_wh: 320.0,
            initial_battery_pct: 95.0,
            hover_power_w: 215.0,
            cruise_power_w: 95.0,
            cruise_speed_mps: 22.0,
            optimal_range_speed_mps: 18.0,
            min_airspeed_mps: 0.0,
            max_turn_rate_deg_s: 48.0,
            vtol_transition_alt_m: 25.0,
            max_altitude_m: 140.0,
            sensor_hfov_deg: 80.0,
            sensor_vfov_deg: 50.0,
            ambient_temp_c: 18.0,
        }
    }

    pub fn ground_ugv(drone_id: impl Into<String>, mut home_enu: LocalEnuPosition) -> Self {
        home_enu.up_m = 0.0;
        Self {
            drone_id: drone_id.into(),
            vehicle_kind: VehicleKind::Ground,
            origin: GeoOrigin::new(37.4275, -122.1697, 30.0),
            home_enu,
            wind_east_mps: 0.0,
            wind_north_mps: 0.0,
            battery_capacity_wh: 600.0,
            initial_battery_pct: 96.0,
            hover_power_w: 18.0,
            cruise_power_w: 38.0,
            cruise_speed_mps: 8.0,
            optimal_range_speed_mps: 6.5,
            min_airspeed_mps: 0.0,
            max_turn_rate_deg_s: 65.0,
            vtol_transition_alt_m: 0.0,
            max_altitude_m: 0.0,
            sensor_hfov_deg: 90.0,
            sensor_vfov_deg: 60.0,
            ambient_temp_c: 18.0,
        }
    }

    pub fn maritime_usv(drone_id: impl Into<String>, mut home_enu: LocalEnuPosition) -> Self {
        home_enu.up_m = 0.0;
        Self {
            drone_id: drone_id.into(),
            vehicle_kind: VehicleKind::Maritime,
            origin: GeoOrigin::new(37.4275, -122.1697, 30.0),
            home_enu,
            // Water current vector (m/s) acting on surface hull.
            wind_east_mps: -0.8,
            wind_north_mps: 0.4,
            battery_capacity_wh: 850.0,
            initial_battery_pct: 94.0,
            hover_power_w: 24.0,
            cruise_power_w: 58.0,
            cruise_speed_mps: 10.0,
            optimal_range_speed_mps: 8.0,
            min_airspeed_mps: 0.0,
            max_turn_rate_deg_s: 22.0,
            vtol_transition_alt_m: 0.0,
            max_altitude_m: 0.0,
            sensor_hfov_deg: 95.0,
            sensor_vfov_deg: 55.0,
            ambient_temp_c: 16.0,
        }
    }

    /// Builds a `MockDroneConfig` from a declarative JSON `SimVehicleSpec` and shared `GeoOrigin`.
    pub fn from_spec(spec: &SimVehicleSpec, origin: GeoOrigin) -> Self {
        let home = LocalEnuPosition {
            east_m: spec.home_east_m,
            north_m: spec.home_north_m,
            up_m: 0.0,
        };
        let mut cfg = match spec.kind {
            SimVehicleKind::Multirotor => Self::multirotor(&spec.id, home),
            SimVehicleKind::Vtol => Self::vtol(&spec.id, home),
            SimVehicleKind::FixedWing => Self::fixed_wing(&spec.id, home),
            SimVehicleKind::Ground => Self::ground_ugv(&spec.id, home),
            SimVehicleKind::Maritime => Self::maritime_usv(&spec.id, home),
        };
        cfg.origin = origin;
        if let Some(v) = spec.initial_battery_pct {
            cfg.initial_battery_pct = v.clamp(10.0, 100.0);
        }
        if let Some(v) = spec.battery_capacity_wh {
            cfg.battery_capacity_wh = v.max(20.0);
        }
        if let Some(v) = spec.cruise_speed_mps {
            cfg.cruise_speed_mps = v.max(1.0);
            cfg.optimal_range_speed_mps = (v * 0.85).max(1.0);
        }
        if let Some(v) = spec.min_airspeed_mps {
            cfg.min_airspeed_mps = v.max(0.0);
        }
        if let Some(v) = spec.max_turn_rate_deg_s {
            cfg.max_turn_rate_deg_s = v.max(5.0);
        }
        if let Some(v) = spec.hover_power_w {
            cfg.hover_power_w = v.max(5.0);
        }
        if let Some(v) = spec.cruise_power_w {
            cfg.cruise_power_w = v.max(5.0);
        }
        if let Some(v) = spec.max_altitude_m {
            cfg.max_altitude_m = if spec.kind.is_surface() {
                0.0
            } else {
                v.max(15.0)
            };
        }
        if let Some(v) = spec.sensor_hfov_deg {
            cfg.sensor_hfov_deg = v.clamp(15.0, 140.0);
        }
        if let Some(v) = spec.sensor_vfov_deg {
            cfg.sensor_vfov_deg = v.clamp(10.0, 110.0);
        }
        cfg
    }

    pub fn is_surface(&self) -> bool {
        matches!(
            self.vehicle_kind,
            VehicleKind::Ground | VehicleKind::Maritime
        )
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

/// Shortest signed angular difference in degrees `[-180, 180]`.
fn shortest_angle_diff_deg(from_deg: f64, to_deg: f64) -> f64 {
    let mut diff = (to_deg - from_deg) % 360.0;
    if diff > 180.0 {
        diff -= 360.0;
    } else if diff < -180.0 {
        diff += 360.0;
    }
    diff
}

/// Pure-Rust multi-type kinematic vehicle simulator (Multirotor, VTOL, Fixed-Wing, UGV, USV).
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
    orbit_angle_rad: f64,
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
            orbit_angle_rad: 0.0,
        }
    }

    pub fn vehicle_kind(&self) -> VehicleKind {
        self.cfg.vehicle_kind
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
        if self.cfg.is_surface() {
            // Ground UGVs and Maritime USVs stay surface-clamped at 0 m AGL.
            self.mode = FlightMode::Idle;
            self.power_mode = PowerMode::Normal;
            self.pos_enu.up_m = 0.0;
            self.target_enu = Some(LocalEnuPosition {
                east_m: self.pos_enu.east_m,
                north_m: self.pos_enu.north_m,
                up_m: 0.0,
            });
            self.target_speed_mps = self.cfg.cruise_speed_mps;
            self.status_note = match self.cfg.vehicle_kind {
                VehicleKind::Maritime => "usv-underway".into(),
                _ => "ugv-drive-ready".into(),
            };
            return;
        }
        self.mode = FlightMode::Takeoff;
        self.power_mode = PowerMode::TransitLowPower;
        let climb_alt = alt_m.clamp(5.0, self.cfg.max_altitude_m.max(20.0));
        self.target_enu = Some(LocalEnuPosition {
            east_m: self.pos_enu.east_m,
            north_m: self.pos_enu.north_m,
            up_m: climb_alt,
        });
        self.target_speed_mps = if self.cfg.vehicle_kind == VehicleKind::FixedWing {
            self.cfg.min_airspeed_mps.max(14.0)
        } else {
            4.5
        };
        self.status_note = format!("taking off to {:.0}m", climb_alt);
    }

    pub fn goto_enu(
        &mut self,
        mut target: LocalEnuPosition,
        speed_mps: f64,
        mode: FlightMode,
        power_mode: PowerMode,
    ) {
        if !self.armed {
            self.arm(true);
        }
        if self.cfg.is_surface() {
            target.up_m = 0.0;
        } else if self.cfg.max_altitude_m > 0.0 {
            target.up_m = target.up_m.clamp(0.0, self.cfg.max_altitude_m);
        }
        self.mode = mode;
        self.power_mode = power_mode;
        self.target_enu = Some(target);
        let floor_speed = if self.cfg.min_airspeed_mps > 0.0 && self.pos_enu.up_m > 2.0 {
            self.cfg.min_airspeed_mps
        } else {
            1.0
        };
        self.target_speed_mps =
            speed_mps.clamp(floor_speed, self.cfg.cruise_speed_mps.max(floor_speed));
    }

    pub fn land(&mut self) {
        self.mode = FlightMode::Land;
        self.power_mode = PowerMode::TransitLowPower;
        self.target_enu = Some(LocalEnuPosition {
            east_m: self.pos_enu.east_m,
            north_m: self.pos_enu.north_m,
            up_m: 0.0,
        });
        self.target_speed_mps = if self.cfg.is_surface() { 1.0 } else { 2.5 };
        self.status_note = if self.cfg.is_surface() {
            "docking".into()
        } else {
            "landing".into()
        };
    }

    pub fn perch_and_stare(&mut self) {
        if self.cfg.vehicle_kind == VehicleKind::FixedWing && self.pos_enu.up_m > 5.0 {
            // Fixed-wing cannot disarm mid-air; enter low-power loiter instead.
            self.mode = FlightMode::Idle;
            self.power_mode = PowerMode::TransitLowPower;
            self.status_note = "fixed-wing endurance loiter".into();
            return;
        }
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
            Some(t) => {
                if self.cfg.vehicle_kind == VehicleKind::FixedWing && self.pos_enu.up_m > 5.0 {
                    // Fixed-wing passes waypoint within turning radius (~18m).
                    enu_distance_3d_m(&self.pos_enu, t) <= tolerance_m.max(18.0)
                } else {
                    enu_distance_3d_m(&self.pos_enu, t) <= tolerance_m
                }
            }
            None => true,
        }
    }

    /// Advances multi-type kinematic motion and energy consumption by `dt_s` seconds.
    pub fn step(&mut self, dt_s: f64) {
        if dt_s <= 0.0 || !dt_s.is_finite() {
            return;
        }
        let mut climb_rate = 0.0;
        let mut in_wing_cruise = self.cfg.vehicle_kind == VehicleKind::FixedWing;

        if self.armed {
            match self.cfg.vehicle_kind {
                VehicleKind::FixedWing => {
                    self.step_fixed_wing(dt_s, &mut climb_rate);
                }
                VehicleKind::Ground | VehicleKind::Maritime => {
                    self.step_surface(dt_s);
                }
                VehicleKind::Vtol => {
                    in_wing_cruise = self.step_vtol(dt_s, &mut climb_rate);
                }
                _ => {
                    self.step_multirotor(dt_s, &mut climb_rate);
                }
            }
        } else {
            self.vel_enu = (0.0, 0.0, 0.0);
        }

        // Compute realistic type-specific propulsion + compute + radio power draw (Watts).
        let propulsion_w = if self.armed {
            let air_vx = self.vel_enu.0 - self.cfg.wind_east_mps;
            let air_vy = self.vel_enu.1 - self.cfg.wind_north_mps;
            let speed_sq = air_vx * air_vx + air_vy * air_vy;
            if self.cfg.is_surface() {
                let speed = speed_sq.sqrt();
                if speed < 0.2 {
                    8.0
                } else {
                    (self.cfg.cruise_power_w * (speed / self.cfg.cruise_speed_mps.max(1.0)).powi(2))
                        .max(12.0)
                }
            } else if in_wing_cruise {
                let drag_w = 0.08 * speed_sq;
                let climb_w = if climb_rate > 0.0 {
                    climb_rate * 22.0
                } else {
                    climb_rate * 5.0
                };
                (self.cfg.cruise_power_w + drag_w + climb_w).max(40.0)
            } else {
                let drag_w = 0.38 * speed_sq;
                let climb_w = if climb_rate > 0.0 {
                    climb_rate * 28.0
                } else {
                    climb_rate * 8.0
                };
                (self.cfg.hover_power_w + drag_w + climb_w).max(60.0)
            }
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

    fn step_multirotor(&mut self, dt_s: f64, climb_rate: &mut f64) {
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
                *climb_rate = self.vel_enu.2;
                if (de * de + dn * dn).sqrt() > 0.05 {
                    self.heading_deg = enu_bearing_deg(
                        &LocalEnuPosition::default(),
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
    }

    fn step_vtol(&mut self, dt_s: f64, climb_rate: &mut f64) -> bool {
        let Some(target) = self.target_enu else {
            self.vel_enu = (0.0, 0.0, 0.0);
            return false;
        };
        let horiz_dist =
            (target.east_m - self.pos_enu.east_m).hypot(target.north_m - self.pos_enu.north_m);
        let can_wing_cruise = self.pos_enu.up_m >= self.cfg.vtol_transition_alt_m
            && horiz_dist > 20.0
            && self.mode != FlightMode::Land
            && self.mode != FlightMode::Takeoff;

        if can_wing_cruise {
            let desired_hdg = enu_bearing_deg(&self.pos_enu, &target);
            let max_turn = self.cfg.max_turn_rate_deg_s * dt_s;
            let turn =
                shortest_angle_diff_deg(self.heading_deg, desired_hdg).clamp(-max_turn, max_turn);
            self.heading_deg = (self.heading_deg + turn).rem_euclid(360.0);
            let speed = self
                .target_speed_mps
                .max(15.0)
                .min(self.cfg.cruise_speed_mps);
            let hdg_rad = self.heading_deg.to_radians();
            let vx = speed * hdg_rad.sin();
            let vy = speed * hdg_rad.cos();
            let vz = (target.up_m - self.pos_enu.up_m).clamp(-4.0, 4.0);
            self.pos_enu.east_m += vx * dt_s;
            self.pos_enu.north_m += vy * dt_s;
            self.pos_enu.up_m = (self.pos_enu.up_m + vz * dt_s).max(0.0);
            self.vel_enu = (vx, vy, vz);
            *climb_rate = vz;
            self.status_note = "VTOL wing-cruise".into();
            true
        } else {
            self.step_multirotor(dt_s, climb_rate);
            if self.armed && self.mode != FlightMode::Land {
                self.status_note = "VTOL hover/transition".into();
            }
            false
        }
    }

    fn step_fixed_wing(&mut self, dt_s: f64, climb_rate: &mut f64) {
        let Some(target) = self.target_enu else {
            self.vel_enu = (0.0, 0.0, 0.0);
            return;
        };

        // Landing flare when close to runway / home pad.
        if self.mode == FlightMode::Land
            || (self.mode == FlightMode::Rtb && enu_distance_3d_m(&self.pos_enu, &target) < 20.0)
        {
            self.pos_enu.up_m = (self.pos_enu.up_m - 4.0 * dt_s).max(0.0);
            if self.pos_enu.up_m <= 0.5 {
                self.pos_enu = self.cfg.home_enu;
                self.armed = false;
                self.mode = FlightMode::Disarmed;
                self.target_enu = None;
                self.vel_enu = (0.0, 0.0, 0.0);
                self.status_note = "landed".into();
                return;
            }
        }

        let speed = self
            .target_speed_mps
            .max(self.cfg.min_airspeed_mps.max(14.0))
            .min(self.cfg.cruise_speed_mps);

        let horiz_dist =
            (target.east_m - self.pos_enu.east_m).hypot(target.north_m - self.pos_enu.north_m);

        // If at/near target (or in Hold/Takeoff), fly a smooth 55m loiter orbit instead of stalling!
        let steer_target = if horiz_dist < 18.0 || self.mode == FlightMode::Idle {
            let orbit_r = 55.0;
            self.orbit_angle_rad =
                (self.orbit_angle_rad + (speed / orbit_r) * dt_s) % std::f64::consts::TAU;
            self.status_note = "fixed-wing loiter orbit".into();
            LocalEnuPosition {
                east_m: target.east_m + orbit_r * self.orbit_angle_rad.cos(),
                north_m: target.north_m + orbit_r * self.orbit_angle_rad.sin(),
                up_m: target.up_m.max(25.0),
            }
        } else {
            self.status_note = "fixed-wing cruise".into();
            target
        };

        let desired_hdg = enu_bearing_deg(&self.pos_enu, &steer_target);
        let max_turn = self.cfg.max_turn_rate_deg_s * dt_s;
        let turn =
            shortest_angle_diff_deg(self.heading_deg, desired_hdg).clamp(-max_turn, max_turn);
        self.heading_deg = (self.heading_deg + turn).rem_euclid(360.0);

        let hdg_rad = self.heading_deg.to_radians();
        let vx = speed * hdg_rad.sin();
        let vy = speed * hdg_rad.cos();
        let vz = (steer_target.up_m - self.pos_enu.up_m).clamp(-5.0, 5.0);

        self.pos_enu.east_m += vx * dt_s;
        self.pos_enu.north_m += vy * dt_s;
        self.pos_enu.up_m = (self.pos_enu.up_m + vz * dt_s).max(0.0);
        self.vel_enu = (vx, vy, vz);
        *climb_rate = vz;
    }

    fn step_surface(&mut self, dt_s: f64) {
        self.pos_enu.up_m = 0.0;
        let Some(target) = self.target_enu else {
            self.vel_enu = (0.0, 0.0, 0.0);
            return;
        };
        let horiz_dist =
            (target.east_m - self.pos_enu.east_m).hypot(target.north_m - self.pos_enu.north_m);

        if horiz_dist > 1.2 {
            let desired_hdg = enu_bearing_deg(&self.pos_enu, &target);
            let max_turn = self.cfg.max_turn_rate_deg_s * dt_s;
            let turn =
                shortest_angle_diff_deg(self.heading_deg, desired_hdg).clamp(-max_turn, max_turn);
            self.heading_deg = (self.heading_deg + turn).rem_euclid(360.0);

            let speed = self
                .target_speed_mps
                .clamp(1.0, self.cfg.cruise_speed_mps)
                .min(horiz_dist / dt_s);
            let hdg_rad = self.heading_deg.to_radians();
            // Maritime USV experiences slight hull current drift; Ground UGV tracks road cleanly.
            let (drift_e, drift_n) = if self.cfg.vehicle_kind == VehicleKind::Maritime {
                (
                    self.cfg.wind_east_mps * 0.15,
                    self.cfg.wind_north_mps * 0.15,
                )
            } else {
                (0.0, 0.0)
            };
            let vx = speed * hdg_rad.sin() + drift_e;
            let vy = speed * hdg_rad.cos() + drift_n;
            self.pos_enu.east_m += vx * dt_s;
            self.pos_enu.north_m += vy * dt_s;
            self.pos_enu.up_m = 0.0;
            self.vel_enu = (vx, vy, 0.0);
            self.status_note = if self.cfg.vehicle_kind == VehicleKind::Maritime {
                "USV surface transit".into()
            } else {
                "UGV ground transit".into()
            };
        } else {
            self.pos_enu.east_m = target.east_m;
            self.pos_enu.north_m = target.north_m;
            self.pos_enu.up_m = 0.0;
            self.vel_enu = (0.0, 0.0, 0.0);
            if self.mode == FlightMode::Land || self.mode == FlightMode::Rtb {
                self.armed = false;
                self.mode = FlightMode::Disarmed;
                self.target_enu = None;
                self.status_note = "docked".into();
            }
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
                kind: self.cfg.vehicle_kind as i32,
                cruise_speed_mps: self.cfg.cruise_speed_mps,
                optimal_range_speed_mps: self.cfg.optimal_range_speed_mps,
                max_altitude_m: self.cfg.max_altitude_m,
                battery_capacity_wh: self.cfg.battery_capacity_wh,
                sensor_hfov_deg: self.cfg.sensor_hfov_deg,
                sensor_vfov_deg: self.cfg.sensor_vfov_deg,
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
        let home = LocalEnuPosition::default();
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

    #[test]
    fn fixed_wing_never_stalls_and_orbits_with_wing_efficiency() {
        let mut sim = MockDroneSim::new(MockDroneConfig::fixed_wing(
            "fw-1",
            LocalEnuPosition::default(),
        ));
        sim.takeoff(90.0);
        for _ in 0..40 {
            sim.step(0.5);
        }
        // Command Hold (Idle) at current position -> Fixed-Wing MUST stay above min_airspeed_mps (orbiting).
        let pos = sim.pos_enu();
        sim.goto_enu(pos, 1.0, FlightMode::Idle, PowerMode::TransitLowPower);
        sim.step(0.5);
        let snap = sim.snapshot(true, 15.0, 1800.0);
        assert_eq!(snap.capability.kind, VehicleKind::FixedWing as i32);
        assert!(
            snap.kinematics.groundspeed_mps >= 13.5,
            "fixed-wing stalled at {:.1} m/s",
            snap.kinematics.groundspeed_mps
        );
        let watts = snap.power.voltage_v * snap.power.current_a;
        assert!(
            watts < 140.0,
            "fixed-wing cruise should be far more efficient than multirotor hover, got {watts:.1}W"
        );
    }

    #[test]
    fn vtol_transitions_from_vertical_hover_to_efficient_wing_cruise() {
        let mut sim =
            MockDroneSim::new(MockDroneConfig::vtol("vtol-1", LocalEnuPosition::default()));
        sim.takeoff(60.0);
        for _ in 0..35 {
            sim.step(0.5);
        }
        assert!(sim.pos_enu().up_m > 30.0);
        sim.goto_enu(
            LocalEnuPosition {
                east_m: 400.0,
                north_m: 0.0,
                up_m: 60.0,
            },
            22.0,
            FlightMode::EnRoute,
            PowerMode::TransitLowPower,
        );
        for _ in 0..10 {
            sim.step(0.5);
        }
        let snap = sim.snapshot(true, 20.0, 1500.0);
        assert_eq!(snap.capability.kind, VehicleKind::Vtol as i32);
        assert!(snap.flight_status.status_note.contains("wing-cruise"));
        assert!(snap.kinematics.groundspeed_mps >= 18.0);
    }

    #[test]
    fn ground_ugv_and_maritime_usv_stay_surface_clamped_and_load_from_json_spec() {
        let mixed = FleetSpec::preset("mixed").expect("mixed preset");
        assert_eq!(mixed.vehicles.len(), 6);
        let origin = GeoOrigin::new(37.4275, -122.1697, 30.0);

        let ugv_spec = mixed
            .vehicles
            .iter()
            .find(|v| v.kind == SimVehicleKind::Ground)
            .expect("ugv");
        let mut ugv = MockDroneSim::new(MockDroneConfig::from_spec(ugv_spec, origin));
        ugv.takeoff(50.0); // Surface vehicle must ignore altitude climb!
        ugv.goto_enu(
            LocalEnuPosition {
                east_m: 100.0,
                north_m: 40.0,
                up_m: 45.0,
            },
            8.0,
            FlightMode::Patrol,
            PowerMode::Normal,
        );
        for _ in 0..12 {
            ugv.step(0.5);
        }
        assert_eq!(ugv.pos_enu().up_m, 0.0);
        assert_eq!(
            ugv.snapshot(true, 5.0, 7200.0).capability.kind,
            VehicleKind::Ground as i32
        );

        let usv_spec = mixed
            .vehicles
            .iter()
            .find(|v| v.kind == SimVehicleKind::Maritime)
            .expect("usv");
        let mut usv = MockDroneSim::new(MockDroneConfig::from_spec(usv_spec, origin));
        usv.takeoff(30.0);
        usv.goto_enu(
            LocalEnuPosition {
                east_m: 120.0,
                north_m: -40.0,
                up_m: 20.0,
            },
            10.0,
            FlightMode::Search,
            PowerMode::Normal,
        );
        for _ in 0..10 {
            usv.step(0.5);
        }
        assert_eq!(usv.pos_enu().up_m, 0.0);
        assert_eq!(
            usv.snapshot(true, 5.0, 9000.0).capability.kind,
            VehicleKind::Maritime as i32
        );
    }
}
