//! Cooperative ADS-B Detect-and-Avoid (DAA) supervisor for FAA Part 108 BVLOS right-of-way compliance.
//!
//! Continuously evaluates 3D Closest Point of Approach (CPA) against live crewed `AirTraffic`
//! contacts and computes deterministic lateral-break + descent yield maneuvers whenever a manned
//! aircraft approaches the well-clear cylinder.

use fleet_proto::LocalEnuPosition;

/// Live cooperative crewed aircraft contact (e.g. ADS-B In helicopter or fixed-wing).
#[derive(Debug, Clone)]
pub struct AirTrafficContact {
    pub id: String,
    pub icao_hex: String,
    pub callsign: String,
    pub pos_enu: LocalEnuPosition,
    pub vel_enu: (f64, f64, f64),
}

/// DAA well-clear thresholds (ASTM F3442 / FAA Part 108 style cooperative right-of-way cylinder).
#[derive(Debug, Clone, Copy)]
pub struct DaaConfig {
    pub well_clear_horizontal_m: f64,
    pub well_clear_vertical_m: f64,
    pub lookahead_s: f64,
    pub yield_lateral_offset_m: f64,
    pub yield_descent_m: f64,
    pub min_safe_alt_m: f64,
}

impl Default for DaaConfig {
    fn default() -> Self {
        Self {
            well_clear_horizontal_m: 180.0,
            well_clear_vertical_m: 50.0,
            lookahead_s: 20.0,
            yield_lateral_offset_m: 75.0,
            yield_descent_m: 20.0,
            min_safe_alt_m: 15.0,
        }
    }
}

/// Recommended evasive right-of-way maneuver when a crewed aircraft intrudes.
#[derive(Debug, Clone)]
pub struct DaaYieldAdvisory {
    pub intruder_callsign: String,
    pub cpa_horizontal_m: f64,
    pub cpa_vertical_m: f64,
    pub time_to_cpa_s: f64,
    pub yield_target_enu: LocalEnuPosition,
}

/// Evaluates all live crewed aircraft contacts and returns the highest-priority right-of-way yield,
/// or `None` when airspace is well-clear.
pub fn evaluate_daa_conflict(
    own_pos: &LocalEnuPosition,
    own_vel: (f64, f64, f64),
    contacts: &[AirTrafficContact],
    cfg: &DaaConfig,
) -> Option<DaaYieldAdvisory> {
    let mut worst: Option<DaaYieldAdvisory> = None;

    for c in contacts {
        let rx0 = c.pos_enu.east_m - own_pos.east_m;
        let ry0 = c.pos_enu.north_m - own_pos.north_m;
        let rz0 = c.pos_enu.up_m - own_pos.up_m;

        let dvx = c.vel_enu.0 - own_vel.0;
        let dvy = c.vel_enu.1 - own_vel.1;
        let dvz = c.vel_enu.2 - own_vel.2;

        // Compute horizontal CPA time within [0, lookahead_s].
        let v_h_sq = dvx * dvx + dvy * dvy;
        let t_cpa = if v_h_sq > 1e-4 {
            (-(rx0 * dvx + ry0 * dvy) / v_h_sq).clamp(0.0, cfg.lookahead_s)
        } else {
            0.0
        };

        let cur_h = (rx0 * rx0 + ry0 * ry0).sqrt();
        let cur_v = rz0.abs();

        let cpa_rx = rx0 + dvx * t_cpa;
        let cpa_ry = ry0 + dvy * t_cpa;
        let cpa_rz = rz0 + dvz * t_cpa;
        let cpa_h = (cpa_rx * cpa_rx + cpa_ry * cpa_ry).sqrt();
        let cpa_v = cpa_rz.abs();

        let immediate_intrusion =
            cur_h < cfg.well_clear_horizontal_m && cur_v < cfg.well_clear_vertical_m;
        let predicted_intrusion =
            cpa_h < cfg.well_clear_horizontal_m && cpa_v < cfg.well_clear_vertical_m;

        if !immediate_intrusion && !predicted_intrusion {
            continue;
        }

        // Compute lateral break direction: perpendicular to intruder track, away from intruder.
        let (break_e, break_n) = {
            let intr_speed = (c.vel_enu.0.powi(2) + c.vel_enu.1.powi(2)).sqrt();
            if intr_speed > 1.0 {
                // Unit right-hand perpendicular to intruder velocity.
                let perp_e = c.vel_enu.1 / intr_speed;
                let perp_n = -c.vel_enu.0 / intr_speed;
                // Choose whichever perpendicular points away from intruder's current position.
                let away_dot = (-rx0) * perp_e + (-ry0) * perp_n;
                if away_dot >= 0.0 {
                    (perp_e, perp_n)
                } else {
                    (-perp_e, -perp_n)
                }
            } else if cur_h > 1.0 {
                (-rx0 / cur_h, -ry0 / cur_h)
            } else {
                (1.0, 0.0)
            }
        };

        let yield_alt = (own_pos.up_m - cfg.yield_descent_m).max(cfg.min_safe_alt_m);
        let yield_target_enu = LocalEnuPosition {
            east_m: own_pos.east_m + break_e * cfg.yield_lateral_offset_m,
            north_m: own_pos.north_m + break_n * cfg.yield_lateral_offset_m,
            up_m: yield_alt,
        };

        let min_h = cur_h.min(cpa_h);
        let min_v = cur_v.min(cpa_v);
        let replace = match &worst {
            None => true,
            Some(prev) => min_h < prev.cpa_horizontal_m,
        };
        if replace {
            worst = Some(DaaYieldAdvisory {
                intruder_callsign: c.callsign.clone(),
                cpa_horizontal_m: min_h,
                cpa_vertical_m: min_v,
                time_to_cpa_s: t_cpa,
                yield_target_enu,
            });
        }
    }

    worst
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn daa_triggers_yield_on_converging_manned_aircraft_and_clears_when_safe() {
        let cfg = DaaConfig::default();
        let own = LocalEnuPosition {
            east_m: 100.0,
            north_m: 100.0,
            up_m: 55.0,
        };
        let heli = AirTrafficContact {
            id: "adsb-a1b2c3".into(),
            icao_hex: "A1B2C3".into(),
            callsign: "MEDEVAC-1".into(),
            pos_enu: LocalEnuPosition {
                east_m: -80.0,
                north_m: 110.0,
                up_m: 65.0,
            },
            vel_enu: (22.0, 0.0, 0.0), // flying East directly across drone's corridor!
        };

        let adv = evaluate_daa_conflict(&own, (0.0, 0.0, 0.0), std::slice::from_ref(&heli), &cfg)
            .expect("expected DAA yield advisory");
        assert_eq!(adv.intruder_callsign, "MEDEVAC-1");
        assert!(adv.cpa_horizontal_m < 20.0);
        // Yield target must descend and break South (away from helicopter at north=110).
        assert!(adv.yield_target_enu.up_m < own.up_m);
        assert!(adv.yield_target_enu.north_m < own.north_m);

        // Once helicopter passes far East and moves away -> well-clear!
        let mut passed = heli;
        passed.pos_enu.east_m = 450.0;
        assert!(evaluate_daa_conflict(&own, (0.0, 0.0, 0.0), &[passed], &cfg).is_none());
    }

    #[test]
    fn daa_ignores_high_altitude_overflight_outside_vertical_well_clear() {
        let cfg = DaaConfig::default();
        let own = LocalEnuPosition {
            east_m: 0.0,
            north_m: 0.0,
            up_m: 40.0,
        };
        let high_airliner = AirTrafficContact {
            id: "adsb-high".into(),
            icao_hex: "FFFFFF".into(),
            callsign: "UAL123".into(),
            pos_enu: LocalEnuPosition {
                east_m: 10.0,
                north_m: 10.0,
                up_m: 350.0,
            },
            vel_enu: (50.0, 0.0, 0.0),
        };
        assert!(evaluate_daa_conflict(&own, (0.0, 0.0, 0.0), &[high_airliner], &cfg).is_none());
    }
}
