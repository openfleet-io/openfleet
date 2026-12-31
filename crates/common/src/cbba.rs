use std::collections::HashMap;

use fleet_proto::Wgs84Position;

/// An atomic search lane unit that drones can bid on via decentralized CBBA.
#[derive(Debug, Clone)]
pub struct SearchBundle {
    pub lane_id: usize,
    pub waypoints: Vec<Wgs84Position>,
    pub completed: bool,
    pub owner_drone_id: Option<String>,
}

/// Bidder state broadcast by each live drone over the local P2P RF mesh.
#[derive(Debug, Clone)]
pub struct CbbaBidder {
    pub drone_id: String,
    pub usable_wh: f64,
    pub current_load: usize,
}

/// Decentralized energy-weighted CBBA (Consensus-Based Bundle Algorithm) reallocation.
/// Unclaimed or failed-drone lanes are re-assigned to the surviving bidders maximizing
/// `usable_wh / (1 + current_load)` so coverage heals with zero C2 base involvement.
pub fn reallocate_unclaimed_lanes(
    bundles: &mut [SearchBundle],
    alive_bidders: &[CbbaBidder],
) -> HashMap<String, Vec<Wgs84Position>> {
    let mut result: HashMap<String, Vec<Wgs84Position>> = HashMap::new();
    if alive_bidders.is_empty() {
        return result;
    }

    let alive_ids: std::collections::HashSet<&str> =
        alive_bidders.iter().map(|b| b.drone_id.as_str()).collect();

    // Release lanes owned by dead/timed-out drones.
    for b in bundles.iter_mut() {
        if !b.completed {
            if let Some(owner) = &b.owner_drone_id {
                if !alive_ids.contains(owner.as_str()) {
                    b.owner_drone_id = None;
                }
            }
        }
    }

    // Track current active lane count per surviving bidder.
    let mut loads: HashMap<String, usize> = alive_bidders
        .iter()
        .map(|b| (b.drone_id.clone(), 0))
        .collect();
    for b in bundles.iter() {
        if !b.completed {
            if let Some(owner) = &b.owner_drone_id {
                if let Some(cnt) = loads.get_mut(owner) {
                    *cnt += 1;
                }
            }
        }
    }

    // Greedy energy-weighted consensus bidding over all unowned incomplete lanes.
    for b in bundles.iter_mut() {
        if b.completed || b.owner_drone_id.is_some() {
            continue;
        }
        let winner = alive_bidders.iter().max_by(|a, c| {
            let load_a = *loads.get(&a.drone_id).unwrap_or(&0) as f64;
            let load_c = *loads.get(&c.drone_id).unwrap_or(&0) as f64;
            let score_a = a.usable_wh.max(1.0) / (1.0 + load_a);
            let score_c = c.usable_wh.max(1.0) / (1.0 + load_c);
            score_a
                .total_cmp(&score_c)
                .then_with(|| c.drone_id.cmp(&a.drone_id))
        });
        if let Some(w) = winner {
            b.owner_drone_id = Some(w.drone_id.clone());
            *loads.entry(w.drone_id.clone()).or_insert(0) += 1;
        }
    }

    // Build consolidated waypoint routes per surviving drone.
    for b in bundles.iter() {
        if !b.completed {
            if let Some(owner) = &b.owner_drone_id {
                result
                    .entry(owner.clone())
                    .or_default()
                    .extend(b.waypoints.iter().cloned());
            }
        }
    }

    result
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cbba_heals_failed_drone_lanes_weighted_by_energy() {
        let wp = Wgs84Position {
            lat_deg: 37.428,
            lon_deg: -122.170,
            alt_amsl_m: 70.0,
            alt_rel_m: 40.0,
        };
        let mut bundles = vec![
            SearchBundle {
                lane_id: 0,
                waypoints: vec![wp],
                completed: true,
                owner_drone_id: Some("drone-2".into()),
            },
            SearchBundle {
                lane_id: 1,
                waypoints: vec![wp],
                completed: false,
                owner_drone_id: Some("drone-2".into()),
            },
            SearchBundle {
                lane_id: 2,
                waypoints: vec![wp],
                completed: false,
                owner_drone_id: Some("drone-2".into()),
            },
            SearchBundle {
                lane_id: 3,
                waypoints: vec![wp],
                completed: false,
                owner_drone_id: Some("drone-1".into()),
            },
        ];

        // drone-2 died; drone-1 (80 Wh) and drone-3 (40 Wh) survive.
        let survivors = vec![
            CbbaBidder {
                drone_id: "drone-1".into(),
                usable_wh: 80.0,
                current_load: 1,
            },
            CbbaBidder {
                drone_id: "drone-3".into(),
                usable_wh: 40.0,
                current_load: 0,
            },
        ];

        let plan = reallocate_unclaimed_lanes(&mut bundles, &survivors);
        // Completed lane 0 stays untouched; incomplete lanes 1 & 2 are absorbed by survivors.
        assert!(bundles[0].completed);
        assert!(bundles[1].owner_drone_id.as_deref() != Some("drone-2"));
        assert!(bundles[2].owner_drone_id.as_deref() != Some("drone-2"));
        assert_eq!(plan.values().map(|v| v.len()).sum::<usize>(), 3);

        // Empty survivors list returns empty plan without panicking.
        assert!(reallocate_unclaimed_lanes(&mut bundles, &[]).is_empty());
    }
}
