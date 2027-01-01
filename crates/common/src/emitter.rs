//! Multi-drone RF emitter / GPS-jammer geolocation via iterative Gauss-Newton multilateration.
//!
//! When 3 or more airborne drones detect elevated RF noise floor / GNSS jamming SNR drops,
//! each aircraft estimates slant range to the emitter; this solver fuses those observations
//! into a 2D ground coordinate fix + estimated Circular Error Probable (CEP).

use fleet_proto::LocalEnuPosition;

/// Single aircraft RF signal observation toward an unknown ground emitter.
#[derive(Debug, Clone)]
pub struct EmitterObservation {
    pub observer_id: String,
    pub observer_enu: LocalEnuPosition,
    /// Estimated slant range from aircraft to emitter (meters), e.g., from RSSI / TDOA.
    pub slant_range_m: f64,
    /// Measurement weight (higher = more confident, e.g., stronger SNR).
    pub weight: f64,
}

/// Estimated ground location of an RF emitter / GPS jammer in local ENU coordinates.
#[derive(Debug, Clone)]
pub struct EmitterFix {
    pub east_m: f64,
    pub north_m: f64,
    pub residual_rms_m: f64,
    pub position_std_m: f64,
    pub contributing_ids: Vec<String>,
}

/// Solves for the ground emitter `(east_m, north_m)` at `up_m = 0` from `>= 3` airborne observations
/// using damped Gauss-Newton least squares.
pub fn triangulate_rf_emitter(observations: &[EmitterObservation]) -> Option<EmitterFix> {
    if observations.len() < 3 {
        return None;
    }

    // Initial guess: weighted centroid of observer ground projections.
    let mut sum_w = 0.0;
    let mut x = 0.0;
    let mut y = 0.0;
    for obs in observations {
        let w = obs.weight.max(0.1);
        x += obs.observer_enu.east_m * w;
        y += obs.observer_enu.north_m * w;
        sum_w += w;
    }
    x /= sum_w;
    y /= sum_w;

    // 20 iterations of damped Gauss-Newton on 3D slant-range residuals.
    for _ in 0..20 {
        let mut h00 = 1e-4;
        let mut h01 = 0.0;
        let mut h11 = 1e-4;
        let mut g0 = 0.0;
        let mut g1 = 0.0;

        for obs in observations {
            let w = obs.weight.max(0.1);
            let dx = x - obs.observer_enu.east_m;
            let dy = y - obs.observer_enu.north_m;
            let dz = -obs.observer_enu.up_m;
            let pred = (dx * dx + dy * dy + dz * dz).sqrt().max(1.0);
            let res = pred - obs.slant_range_m.max(1.0);

            let jx = dx / pred;
            let jy = dy / pred;
            h00 += w * jx * jx;
            h01 += w * jx * jy;
            h11 += w * jy * jy;
            g0 += w * jx * res;
            g1 += w * jy * res;
        }

        let det = h00 * h11 - h01 * h01;
        if det.abs() < 1e-9 {
            break;
        }
        let step_x = -(h11 * g0 - h01 * g1) / det;
        let step_y = -(-h01 * g0 + h00 * g1) / det;
        x += step_x.clamp(-250.0, 250.0);
        y += step_y.clamp(-250.0, 250.0);
        if step_x.hypot(step_y) < 1e-3 {
            break;
        }
    }

    let mut sq_err = 0.0;
    for obs in observations {
        let dx = x - obs.observer_enu.east_m;
        let dy = y - obs.observer_enu.north_m;
        let dz = -obs.observer_enu.up_m;
        let pred = (dx * dx + dy * dy + dz * dz).sqrt();
        let e = pred - obs.slant_range_m;
        sq_err += e * e;
    }
    let rms = (sq_err / observations.len() as f64).sqrt();
    let std_m = (rms * 1.45).clamp(1.2, 35.0);

    Some(EmitterFix {
        east_m: x,
        north_m: y,
        residual_rms_m: rms,
        position_std_m: std_m,
        contributing_ids: observations.iter().map(|o| o.observer_id.clone()).collect(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn triangulates_hidden_rf_jammer_within_5m_from_three_drones() {
        let true_east: f64 = 215.0;
        let true_north: f64 = 185.0;
        let drones: [(&str, f64, f64, f64, f64); 3] = [
            ("drone-1", 40.0, 60.0, 45.0, 1.8),
            ("drone-2", 340.0, 80.0, 55.0, -2.1),
            ("drone-3", 190.0, 330.0, 65.0, 1.4),
        ];

        let obs: Vec<EmitterObservation> = drones
            .iter()
            .map(|&(id, e, n, u, noise)| {
                let true_r = ((true_east - e).powi(2) + (true_north - n).powi(2) + u * u).sqrt();
                EmitterObservation {
                    observer_id: id.into(),
                    observer_enu: LocalEnuPosition {
                        east_m: e,
                        north_m: n,
                        up_m: u,
                    },
                    slant_range_m: true_r + noise,
                    weight: 1.0,
                }
            })
            .collect();

        let fix = triangulate_rf_emitter(&obs).expect("should solve emitter fix");
        let err_m = (fix.east_m - true_east).hypot(fix.north_m - true_north);
        assert!(
            err_m < 5.0,
            "expected <5m geolocation error, got {err_m:.2}m"
        );
        assert_eq!(fix.contributing_ids.len(), 3);
    }
}
