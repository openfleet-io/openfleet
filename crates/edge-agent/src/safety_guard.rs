use fleet_common::geo::enu_horizontal_distance_m;
use fleet_common::planner::{point_in_polygon_2d, route_around_keep_out_zones};
use fleet_proto::LocalEnuPosition;
use thiserror::Error;

/// Dynamic 3D No-Fly / Keep-Out airspace volume replicated via Lattice-style `GeoShape` entities.
#[derive(Debug, Clone)]
pub struct KeepOutZone {
    pub id: String,
    pub label: String,
    pub polygon_enu: Vec<(f64, f64)>,
    pub min_alt_m: f64,
    pub max_alt_m: f64,
}

#[derive(Debug, Clone)]
pub struct Geofence3d {
    pub min_east_m: f64,
    pub max_east_m: f64,
    pub min_north_m: f64,
    pub max_north_m: f64,
    pub min_alt_m: f64,
    pub max_alt_m: f64,
}

impl Default for Geofence3d {
    fn default() -> Self {
        Self {
            min_east_m: -1000.0,
            max_east_m: 1000.0,
            min_north_m: -1000.0,
            max_north_m: 1000.0,
            min_alt_m: 0.0,
            max_alt_m: 120.0,
        }
    }
}

#[derive(Debug, Clone)]
pub struct EnergyGuardConfig {
    pub optimal_return_airspeed_mps: f64,
    pub base_cruise_power_w: f64,
    pub rtb_safety_factor: f64,
    pub landing_reserve_wh: f64,
}

impl Default for EnergyGuardConfig {
    fn default() -> Self {
        Self {
            optimal_return_airspeed_mps: 10.0,
            base_cruise_power_w: 215.0,
            rtb_safety_factor: 1.25,
            landing_reserve_wh: 8.0,
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct EnergyEvaluation {
    pub required_rtb_wh: f64,
    pub usable_mission_wh: f64,
    pub time_to_rtb_s: f64,
    pub must_rtb: bool,
}

#[derive(Debug, Error, PartialEq)]
pub enum SafetyViolation {
    #[error("target altitude {0:.1}m outside geofence [{1:.1}m, {2:.1}m]")]
    AltitudeOutOfBounds(f64, f64, f64),
    #[error("target horizontal position ({0:.1}, {1:.1}) outside keep-in geofence")]
    HorizontalOutOfBounds(f64, f64),
    #[error("target inside active Keep-Out No-Fly Zone '{0}'")]
    InsideKeepOutZone(String),
}

/// Decoupled Safety & Energy Envelope Guard sitting between Mission Executive and FlightController.
#[derive(Debug, Clone)]
pub struct SafetyEnergyGuard {
    geofence: Geofence3d,
    energy_cfg: EnergyGuardConfig,
    keep_out_zones: Vec<KeepOutZone>,
}

impl SafetyEnergyGuard {
    pub fn new(geofence: Geofence3d, energy_cfg: EnergyGuardConfig) -> Self {
        Self {
            geofence,
            energy_cfg,
            keep_out_zones: Vec::new(),
        }
    }

    pub fn set_keep_out_zones(&mut self, zones: Vec<KeepOutZone>) {
        self.keep_out_zones = zones;
    }

    pub fn is_inside_geofence(&self, pos: &LocalEnuPosition) -> bool {
        let in_outer = pos.east_m >= self.geofence.min_east_m
            && pos.east_m <= self.geofence.max_east_m
            && pos.north_m >= self.geofence.min_north_m
            && pos.north_m <= self.geofence.max_north_m
            && pos.up_m >= self.geofence.min_alt_m
            && pos.up_m <= self.geofence.max_alt_m;
        if !in_outer {
            return false;
        }
        self.violates_keep_out(pos).is_none()
    }

    fn violates_keep_out(&self, pos: &LocalEnuPosition) -> Option<&str> {
        for z in &self.keep_out_zones {
            let low = z.min_alt_m.min(z.max_alt_m);
            let high = z.min_alt_m.max(z.max_alt_m);
            if pos.up_m >= low
                && pos.up_m <= high
                && point_in_polygon_2d(pos.east_m, pos.north_m, &z.polygon_enu)
            {
                return Some(z.label.as_str());
            }
        }
        None
    }

    pub fn validate_target(&self, target: &LocalEnuPosition) -> Result<(), SafetyViolation> {
        if target.up_m < self.geofence.min_alt_m || target.up_m > self.geofence.max_alt_m {
            return Err(SafetyViolation::AltitudeOutOfBounds(
                target.up_m,
                self.geofence.min_alt_m,
                self.geofence.max_alt_m,
            ));
        }
        if target.east_m < self.geofence.min_east_m
            || target.east_m > self.geofence.max_east_m
            || target.north_m < self.geofence.min_north_m
            || target.north_m > self.geofence.max_north_m
        {
            return Err(SafetyViolation::HorizontalOutOfBounds(
                target.east_m,
                target.north_m,
            ));
        }
        if let Some(label) = self.violates_keep_out(target) {
            return Err(SafetyViolation::InsideKeepOutZone(label.to_string()));
        }
        Ok(())
    }

    /// Validates `goal` and computes a safe visibility-graph detour around any altitude-overlapping
    /// Keep-Out No-Fly Zones intersecting the straight-line path `start -> goal`.
    pub fn plan_safe_path(
        &self,
        start: &LocalEnuPosition,
        goal: &LocalEnuPosition,
    ) -> Result<Vec<LocalEnuPosition>, SafetyViolation> {
        self.validate_target(goal)?;
        let min_leg_alt = start.up_m.min(goal.up_m);
        let max_leg_alt = start.up_m.max(goal.up_m);
        let blocking_zones: Vec<Vec<(f64, f64)>> = self
            .keep_out_zones
            .iter()
            .filter(|z| {
                let lo = z.min_alt_m.min(z.max_alt_m);
                let hi = z.min_alt_m.max(z.max_alt_m);
                max_leg_alt >= lo && min_leg_alt <= hi
            })
            .map(|z| z.polygon_enu.clone())
            .collect();

        let route = route_around_keep_out_zones(*start, *goal, &blocking_zones, 12.0);
        for wp in &route {
            self.validate_target(wp)?;
        }
        Ok(route)
    }

    /// Computes physics-based wind- and temperature-aware return-to-base energy budget.
    #[allow(clippy::too_many_arguments)]
    pub fn evaluate_energy(
        &self,
        pos: &LocalEnuPosition,
        home: &LocalEnuPosition,
        wind_east_mps: f64,
        wind_north_mps: f64,
        remaining_wh: f64,
        temp_c: f64,
        current_power_w: f64,
    ) -> EnergyEvaluation {
        let dist_m = enu_horizontal_distance_m(pos, home);
        let return_wh = if dist_m > 1.0 {
            let ux = (home.east_m - pos.east_m) / dist_m;
            let uy = (home.north_m - pos.north_m) / dist_m;
            // Positive = tailwind helping return; negative = headwind opposing return.
            let tailwind_mps = wind_east_mps * ux + wind_north_mps * uy;
            let eff_groundspeed_mps =
                (self.energy_cfg.optimal_return_airspeed_mps + tailwind_mps).max(2.0);
            let return_time_s = dist_m / eff_groundspeed_mps;
            self.energy_cfg.base_cruise_power_w * (return_time_s / 3600.0)
        } else {
            0.0
        };

        // Cold weather battery capacity derating below 10C.
        let temp_penalty = if temp_c < 10.0 {
            1.0 + ((10.0 - temp_c) * 0.015).min(0.35)
        } else {
            1.0
        };

        let required_rtb_wh = (return_wh * self.energy_cfg.rtb_safety_factor
            + self.energy_cfg.landing_reserve_wh)
            * temp_penalty;

        let usable_mission_wh = (remaining_wh - required_rtb_wh).max(0.0);
        let draw_w = current_power_w.max(20.0);
        let time_to_rtb_s = (usable_mission_wh / draw_w) * 3600.0;

        EnergyEvaluation {
            required_rtb_wh,
            usable_mission_wh,
            time_to_rtb_s,
            must_rtb: remaining_wh <= required_rtb_wh,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn geofence_rejects_out_of_bounds_waypoints() {
        let guard = SafetyEnergyGuard::new(Geofence3d::default(), EnergyGuardConfig::default());
        let bad_alt = LocalEnuPosition {
            east_m: 10.0,
            north_m: 10.0,
            up_m: 150.0,
        };
        assert!(matches!(
            guard.validate_target(&bad_alt),
            Err(SafetyViolation::AltitudeOutOfBounds(..))
        ));

        let bad_xy = LocalEnuPosition {
            east_m: 1500.0,
            north_m: 0.0,
            up_m: 40.0,
        };
        assert!(matches!(
            guard.validate_target(&bad_xy),
            Err(SafetyViolation::HorizontalOutOfBounds(..))
        ));
    }

    #[test]
    fn dynamic_keep_out_no_fly_zone_blocks_waypoints_inside_volume() {
        let mut guard = SafetyEnergyGuard::new(Geofence3d::default(), EnergyGuardConfig::default());
        guard.set_keep_out_zones(vec![KeepOutZone {
            id: "nfz-1".into(),
            label: "Helipad NFZ".into(),
            polygon_enu: vec![(50.0, 50.0), (150.0, 50.0), (150.0, 150.0), (50.0, 150.0)],
            min_alt_m: 0.0,
            max_alt_m: 100.0,
        }]);

        let inside = LocalEnuPosition {
            east_m: 100.0,
            north_m: 100.0,
            up_m: 45.0,
        };
        assert_eq!(
            guard.validate_target(&inside),
            Err(SafetyViolation::InsideKeepOutZone("Helipad NFZ".into()))
        );

        let above = LocalEnuPosition {
            east_m: 100.0,
            north_m: 100.0,
            up_m: 110.0,
        };
        assert!(guard.validate_target(&above).is_ok());

        // Inverted min/max altitude bounds are normalized safely so the NFZ still blocks!
        guard.set_keep_out_zones(vec![KeepOutZone {
            id: "nfz-inv".into(),
            label: "Inverted Bounds NFZ".into(),
            polygon_enu: vec![(50.0, 50.0), (150.0, 50.0), (150.0, 150.0), (50.0, 150.0)],
            min_alt_m: 100.0,
            max_alt_m: 0.0,
        }]);
        assert!(matches!(
            guard.validate_target(&inside),
            Err(SafetyViolation::InsideKeepOutZone(_))
        ));
    }

    #[test]
    fn cold_weather_derating_increases_required_rtb_reserve() {
        let guard = SafetyEnergyGuard::new(Geofence3d::default(), EnergyGuardConfig::default());
        let home = LocalEnuPosition {
            east_m: 0.0,
            north_m: 0.0,
            up_m: 0.0,
        };
        let drone = LocalEnuPosition {
            east_m: 300.0,
            north_m: 0.0,
            up_m: 40.0,
        };
        let warm = guard.evaluate_energy(&drone, &home, 0.0, 0.0, 40.0, 20.0, 200.0);
        let cold = guard.evaluate_energy(&drone, &home, 0.0, 0.0, 40.0, -10.0, 200.0);
        assert!(cold.required_rtb_wh > warm.required_rtb_wh * 1.25);
    }

    #[test]
    fn headwind_requires_more_rtb_energy_than_tailwind() {
        let guard = SafetyEnergyGuard::new(Geofence3d::default(), EnergyGuardConfig::default());
        let home = LocalEnuPosition {
            east_m: 0.0,
            north_m: 0.0,
            up_m: 0.0,
        };
        let drone = LocalEnuPosition {
            east_m: 500.0,
            north_m: 0.0,
            up_m: 40.0,
        };
        // Returning west (-east): wind blowing east (+6 m/s) is a headwind!
        let headwind = guard.evaluate_energy(&drone, &home, 6.0, 0.0, 50.0, 20.0, 210.0);
        // Wind blowing west (-6 m/s) is a tailwind.
        let tailwind = guard.evaluate_energy(&drone, &home, -6.0, 0.0, 50.0, 20.0, 210.0);

        assert!(headwind.required_rtb_wh > tailwind.required_rtb_wh);
        assert!(headwind.time_to_rtb_s < tailwind.time_to_rtb_s);
    }
}
