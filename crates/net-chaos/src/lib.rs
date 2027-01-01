use std::collections::{HashMap, HashSet, VecDeque};

use fleet_common::geo::{enu_horizontal_distance_m, GeoOrigin};
use fleet_common::planner::point_in_polygon_2d;
use fleet_proto::{LinkBearer, LocalEnuPosition};
use serde::{Deserialize, Serialize};

/// Live DDIL network chaos parameters toggled from C2 UI or test scenarios.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ChaosConfig {
    /// Global cellular uplink availability (false = full cellular blackout).
    pub cellular_enabled: bool,
    /// Simulated GNSS jamming / spoofing state (triggers automatic VIO -> TRN failover).
    pub gps_jamming_enabled: bool,
    /// Local P2P RF mesh range at standard low altitude (meters).
    pub rf_range_m: f64,
    /// Extra RF line-of-sight range bonus per meter of altitude above 40m (models airborne relay & pop-up gain!).
    pub altitude_range_gain_per_m: f64,
    /// Optional polygonal cellular dead zones as [lon, lat].
    pub cellular_dead_zones: Vec<Vec<[f64; 2]>>,
    /// Drones simulating hard power/airframe failure (no RF, no cellular, stops moving).
    pub killed_drones: HashSet<String>,
}

impl Default for ChaosConfig {
    fn default() -> Self {
        Self {
            cellular_enabled: true,
            gps_jamming_enabled: false,
            rf_range_m: 200.0,
            altitude_range_gain_per_m: 3.5,
            cellular_dead_zones: Vec::new(),
            killed_drones: HashSet::new(),
        }
    }
}

/// An active RF or Cellular link edge rendered on the C2 tactical map.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MeshEdge {
    pub from_id: String,
    pub to_id: String,
    pub from_pos: [f64; 3], // [lon, lat, alt]
    pub to_pos: [f64; 3],
    pub kind: String, // "RF_MESH" | "AIRBORNE_RELAY" | "CELLULAR"
}

/// Per-drone computed DDIL connectivity state.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct NodeConnectivity {
    pub drone_id: String,
    pub bearer: i32,
    pub can_reach_base: bool,
    pub hop_count: u32,
    pub rtt_ms: u32,
    pub connected_peers: Vec<String>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct MeshTopology {
    pub edges: Vec<MeshEdge>,
    pub nodes: HashMap<String, NodeConnectivity>,
}

/// Evaluates multi-bearer DDIL connectivity across a single Base Station + Drone Fleet.
pub fn compute_mesh_topology(
    origin: GeoOrigin,
    base_id: &str,
    base_enu: &LocalEnuPosition,
    drone_positions: &HashMap<String, LocalEnuPosition>,
    cfg: &ChaosConfig,
) -> MeshTopology {
    compute_multi_station_mesh_topology(
        origin,
        &[(base_id.to_string(), *base_enu)],
        drone_positions,
        cfg,
    )
}

/// Evaluates multi-bearer DDIL connectivity across N distributed Ground Control Stations + Drone Fleet:
/// 1. Direct Cellular if `cellular_enabled` AND outside all `cellular_dead_zones`.
/// 2. Local RF Mesh graph (including altitude-extended range for Airborne Relays & Pop-Up bursts).
/// 3. Multi-source BFS from ALL online Ground Stations so aircraft seamlessly roam across RF bubbles.
pub fn compute_multi_station_mesh_topology(
    origin: GeoOrigin,
    stations: &[(String, LocalEnuPosition)],
    drone_positions: &HashMap<String, LocalEnuPosition>,
    cfg: &ChaosConfig,
) -> MeshTopology {
    let mut adj: HashMap<String, Vec<String>> = HashMap::new();
    let mut edges: Vec<MeshEdge> = Vec::new();
    let station_ids: HashSet<&str> = stations.iter().map(|(id, _)| id.as_str()).collect();

    let dead_zones_enu: Vec<Vec<(f64, f64)>> = cfg
        .cellular_dead_zones
        .iter()
        .map(|poly| {
            poly.iter()
                .map(|&[lon, lat]| {
                    let e = origin.wgs84_to_enu(&fleet_proto::Wgs84Position {
                        lat_deg: lat,
                        lon_deg: lon,
                        alt_amsl_m: origin.alt_amsl_m,
                        alt_rel_m: 0.0,
                    });
                    (e.east_m, e.north_m)
                })
                .collect()
        })
        .collect();

    let to_lonlatalt = |p: &LocalEnuPosition| {
        let w = origin.enu_to_wgs84(p);
        [w.lon_deg, w.lat_deg, w.alt_rel_m]
    };

    let mut alive_ids: Vec<String> = drone_positions
        .keys()
        .filter(|id| !cfg.killed_drones.contains(*id))
        .cloned()
        .collect();
    alive_ids.sort();

    let effective_rf_range = |a: &LocalEnuPosition, b: &LocalEnuPosition| -> f64 {
        let max_alt = a.up_m.max(b.up_m);
        let alt_bonus = (max_alt - 40.0).max(0.0) * cfg.altitude_range_gain_per_m;
        cfg.rf_range_m + alt_bonus
    };

    // Build RF links between every active Ground Station and reachable Drones.
    for (station_id, base_enu) in stations {
        for id in &alive_ids {
            let pos = &drone_positions[id];
            let dist = enu_horizontal_distance_m(base_enu, pos);
            if dist <= effective_rf_range(base_enu, pos) {
                adj.entry(station_id.clone()).or_default().push(id.clone());
                adj.entry(id.clone()).or_default().push(station_id.clone());
                let kind = if pos.up_m >= 75.0 {
                    "AIRBORNE_RELAY"
                } else {
                    "RF_MESH"
                };
                edges.push(MeshEdge {
                    from_id: station_id.clone(),
                    to_id: id.clone(),
                    from_pos: to_lonlatalt(base_enu),
                    to_pos: to_lonlatalt(pos),
                    kind: kind.into(),
                });
            }
        }
    }

    // Build P2P RF links between Drone pairs.
    for i in 0..alive_ids.len() {
        for j in (i + 1)..alive_ids.len() {
            let id_a = &alive_ids[i];
            let id_b = &alive_ids[j];
            let pos_a = &drone_positions[id_a];
            let pos_b = &drone_positions[id_b];
            let dist = enu_horizontal_distance_m(pos_a, pos_b);
            if dist <= effective_rf_range(pos_a, pos_b) {
                adj.entry(id_a.clone()).or_default().push(id_b.clone());
                adj.entry(id_b.clone()).or_default().push(id_a.clone());
                let kind = if pos_a.up_m >= 75.0 || pos_b.up_m >= 75.0 {
                    "AIRBORNE_RELAY"
                } else {
                    "RF_MESH"
                };
                edges.push(MeshEdge {
                    from_id: id_a.clone(),
                    to_id: id_b.clone(),
                    from_pos: to_lonlatalt(pos_a),
                    to_pos: to_lonlatalt(pos_b),
                    kind: kind.into(),
                });
            }
        }
    }

    // Multi-source BFS from ALL online Ground Stations to compute minimum RF hop counts.
    let mut rf_hops: HashMap<String, u32> = HashMap::new();
    let mut queue = VecDeque::new();
    for (station_id, _) in stations {
        rf_hops.insert(station_id.clone(), 0);
        queue.push_back(station_id.clone());
    }
    while let Some(curr) = queue.pop_front() {
        let hops = rf_hops[&curr];
        if let Some(neighbors) = adj.get(&curr) {
            for nb in neighbors {
                if !rf_hops.contains_key(nb) {
                    rf_hops.insert(nb.clone(), hops + 1);
                    queue.push_back(nb.clone());
                }
            }
        }
    }

    let mut nodes = HashMap::new();
    for (id, pos) in drone_positions {
        if cfg.killed_drones.contains(id) {
            nodes.insert(
                id.clone(),
                NodeConnectivity {
                    drone_id: id.clone(),
                    bearer: LinkBearer::Disconnected as i32,
                    can_reach_base: false,
                    hop_count: 99,
                    rtt_ms: 9999,
                    connected_peers: Vec::new(),
                },
            );
            continue;
        }

        let in_dead_zone = dead_zones_enu
            .iter()
            .any(|poly| point_in_polygon_2d(pos.east_m, pos.north_m, poly));
        let has_cell = cfg.cellular_enabled && !in_dead_zone;
        let peers: Vec<String> = adj
            .get(id)
            .cloned()
            .unwrap_or_default()
            .into_iter()
            .filter(|p| !station_ids.contains(p.as_str()))
            .collect();

        let (bearer, can_reach_base, hop_count, rtt_ms) = if has_cell {
            (LinkBearer::Cellular as i32, true, 1, 28)
        } else if let Some(&hops) = rf_hops.get(id) {
            let b = if hops > 1 {
                LinkBearer::AirborneRelay as i32
            } else {
                LinkBearer::RfMesh as i32
            };
            (b, true, hops, 12 * hops)
        } else {
            (LinkBearer::Disconnected as i32, false, 99, 0)
        };

        nodes.insert(
            id.clone(),
            NodeConnectivity {
                drone_id: id.clone(),
                bearer,
                can_reach_base,
                hop_count,
                rtt_ms,
                connected_peers: peers,
            },
        );
    }

    MeshTopology { edges, nodes }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn drone_roams_seamlessly_into_second_station_rf_bubble_during_blackout() {
        let origin = GeoOrigin::new(37.4275, -122.1697, 30.0);
        let stations = vec![
            (
                "base-alpha".to_string(),
                LocalEnuPosition {
                    east_m: 0.0,
                    north_m: 0.0,
                    up_m: 0.0,
                },
            ),
            (
                "base-bravo".to_string(),
                LocalEnuPosition {
                    east_m: 320.0,
                    north_m: 200.0,
                    up_m: 0.0,
                },
            ),
        ];
        let mut drones = HashMap::new();
        // Far from base-alpha (~390m > 200m RF range), but only ~36m from base-bravo!
        drones.insert(
            "drone-roamer".into(),
            LocalEnuPosition {
                east_m: 340.0,
                north_m: 230.0,
                up_m: 35.0,
            },
        );
        let cfg = ChaosConfig {
            cellular_enabled: false,
            ..Default::default()
        };
        let topo = compute_multi_station_mesh_topology(origin, &stations, &drones, &cfg);
        let node = &topo.nodes["drone-roamer"];
        assert!(node.can_reach_base, "drone must reach mesh via base-bravo");
        assert_eq!(node.hop_count, 1);
        assert_eq!(node.bearer, LinkBearer::RfMesh as i32);
        assert!(topo
            .edges
            .iter()
            .any(|e| e.from_id == "base-bravo" && e.to_id == "drone-roamer"));
    }

    #[test]
    fn airborne_relay_bridges_disconnected_drone_during_cellular_blackout() {
        let origin = GeoOrigin::new(37.4275, -122.1697, 30.0);
        let base = LocalEnuPosition {
            east_m: 0.0,
            north_m: 0.0,
            up_m: 0.0,
        };
        let mut drones = HashMap::new();
        // Far drone at 350m (> 200m RF range)
        drones.insert(
            "drone-far".into(),
            LocalEnuPosition {
                east_m: 350.0,
                north_m: 0.0,
                up_m: 40.0,
            },
        );

        let cfg = ChaosConfig {
            cellular_enabled: false,
            rf_range_m: 200.0,
            ..Default::default()
        };

        // Without relay, far drone is disconnected.
        let topo1 = compute_mesh_topology(origin, "base-alpha", &base, &drones, &cfg);
        assert!(!topo1.nodes["drone-far"].can_reach_base);

        // Deploy airborne relay at midpoint (175m) at 85m altitude -> 2-hop connection restored!
        drones.insert(
            "drone-relay".into(),
            LocalEnuPosition {
                east_m: 175.0,
                north_m: 0.0,
                up_m: 85.0,
            },
        );
        let topo2 = compute_mesh_topology(origin, "base-alpha", &base, &drones, &cfg);
        assert!(topo2.nodes["drone-far"].can_reach_base);
        assert_eq!(topo2.nodes["drone-far"].hop_count, 2);
        assert_eq!(
            topo2.nodes["drone-far"].bearer,
            LinkBearer::AirborneRelay as i32
        );
    }

    #[test]
    fn cellular_dead_zone_and_killed_drone_exclusion() {
        let origin = GeoOrigin::new(37.4275, -122.1697, 30.0);
        let base = LocalEnuPosition {
            east_m: 0.0,
            north_m: 0.0,
            up_m: 0.0,
        };
        let dz_corners = [(-50.0, 250.0), (50.0, 250.0), (50.0, 350.0), (-50.0, 350.0)]
            .iter()
            .map(|&(e, n)| {
                let w = origin.enu_to_wgs84(&LocalEnuPosition {
                    east_m: e,
                    north_m: n,
                    up_m: 0.0,
                });
                [w.lon_deg, w.lat_deg]
            })
            .collect();

        let mut drones = HashMap::new();
        drones.insert(
            "drone-in-dz".into(),
            LocalEnuPosition {
                east_m: 0.0,
                north_m: 300.0,
                up_m: 40.0,
            },
        );
        drones.insert(
            "drone-dead".into(),
            LocalEnuPosition {
                east_m: 0.0,
                north_m: 150.0,
                up_m: 85.0,
            },
        );

        let mut cfg = ChaosConfig {
            cellular_enabled: true,
            cellular_dead_zones: vec![dz_corners],
            ..Default::default()
        };
        cfg.killed_drones.insert("drone-dead".into());

        let topo = compute_mesh_topology(origin, "base-alpha", &base, &drones, &cfg);
        // drone-dead cannot relay, and drone-in-dz is inside cellular dead zone beyond 200m RF.
        assert!(!topo.nodes["drone-in-dz"].can_reach_base);
        assert_eq!(
            topo.nodes["drone-dead"].bearer,
            LinkBearer::Disconnected as i32
        );
    }
}
