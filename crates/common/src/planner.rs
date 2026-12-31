use fleet_proto::{LocalEnuPosition, MissionKind, MissionTask, Wgs84Position};

use crate::geo::GeoOrigin;

/// Drone candidate metadata used for energy-weighted task partitioning.
#[derive(Debug, Clone)]
pub struct FleetCandidate {
    pub drone_id: String,
    pub usable_wh: f64,
}

/// Assignment generated for a single drone.
#[derive(Debug, Clone)]
pub struct DroneAssignment {
    pub drone_id: String,
    pub task: MissionTask,
}

/// Decomposes a WGS84 polygon into parallel lawnmower search lanes, partitions
/// them across `fleet` weighted by usable Watt-hours, and assigns deconflicted
/// altitude layers (base_alt_m + idx * alt_step_m).
pub fn plan_area_search(
    mission_id: &str,
    origin: GeoOrigin,
    polygon_wgs: &[Wgs84Position],
    fleet: &[FleetCandidate],
    lane_spacing_m: f64,
    base_alt_m: f64,
    alt_step_m: f64,
) -> Vec<DroneAssignment> {
    if polygon_wgs.len() < 3 || fleet.is_empty() {
        return Vec::new();
    }

    let poly_enu: Vec<(f64, f64)> = polygon_wgs
        .iter()
        .map(|p| {
            let e = origin.wgs84_to_enu(p);
            (e.east_m, e.north_m)
        })
        .collect();

    let (mut min_e, mut max_e) = (f64::INFINITY, f64::NEG_INFINITY);
    let (mut min_n, mut max_n) = (f64::INFINITY, f64::NEG_INFINITY);
    for &(e, n) in &poly_enu {
        min_e = min_e.min(e);
        max_e = max_e.max(e);
        min_n = min_n.min(n);
        max_n = max_n.max(n);
    }

    let spacing = lane_spacing_m.max(15.0);
    // Generate clipped horizontal sweep segments along North axis.
    let mut lanes: Vec<((f64, f64), (f64, f64))> = Vec::new();
    let mut y = min_n + spacing * 0.5;
    while y <= max_n - spacing * 0.1 {
        let mut xs = polygon_scanline_intersections(&poly_enu, y);
        xs.sort_by(|a, b| a.total_cmp(b));
        for pair in xs.as_chunks::<2>().0 {
            if (pair[1] - pair[0]).abs() > 5.0 {
                lanes.push(((pair[0], y), (pair[1], y)));
            }
        }
        y += spacing;
    }

    // Fallback if polygon is narrower than spacing: use horizontal midline.
    if lanes.is_empty() {
        let mid_n = 0.5 * (min_n + max_n);
        lanes.push(((min_e, mid_n), (max_e, mid_n)));
    }

    // Partition lanes proportionally to each drone's usable energy.
    let total_wh: f64 = fleet.iter().map(|d| d.usable_wh.max(1.0)).sum();
    let total_lanes = lanes.len();

    let mut assignments = Vec::new();
    let mut cursor = 0usize;

    for (idx, drone) in fleet.iter().enumerate() {
        let alt = base_alt_m + (idx as f64) * alt_step_m;
        let count = if idx + 1 == fleet.len() {
            total_lanes.saturating_sub(cursor)
        } else {
            let share = (drone.usable_wh.max(1.0) / total_wh) * (total_lanes as f64);
            let desired = share.round().max(1.0) as usize;
            let remaining_drones = fleet.len() - idx - 1;
            desired.min(total_lanes.saturating_sub(cursor + remaining_drones))
        };

        let slice = if count > 0 && cursor < total_lanes {
            let end = (cursor + count).min(total_lanes);
            let s = &lanes[cursor..end];
            cursor = end;
            s
        } else {
            // Spread drones round-robin across existing lanes when fewer lanes than drones.
            let lane_idx = idx % total_lanes;
            &lanes[lane_idx..=lane_idx]
        };

        let mut waypoints = Vec::with_capacity(slice.len() * 2);
        for (lane_i, &(p0, p1)) in slice.iter().enumerate() {
            let (start, end) = if lane_i % 2 == 0 { (p0, p1) } else { (p1, p0) };
            waypoints.push(origin.enu_to_wgs84(&LocalEnuPosition {
                east_m: start.0,
                north_m: start.1,
                up_m: alt,
            }));
            waypoints.push(origin.enu_to_wgs84(&LocalEnuPosition {
                east_m: end.0,
                north_m: end.1,
                up_m: alt,
            }));
        }

        assignments.push(DroneAssignment {
            drone_id: drone.drone_id.clone(),
            task: MissionTask {
                mission_id: mission_id.to_string(),
                kind: MissionKind::AreaSearch as i32,
                waypoints,
                assigned_altitude_m: alt,
                progress_pct: 0.0,
            },
        });
    }

    assignments
}

/// Assigns drones equidistantly along a closed perimeter patrol polygon on deconflicted altitudes.
pub fn plan_perimeter_patrol(
    mission_id: &str,
    origin: GeoOrigin,
    polygon_wgs: &[Wgs84Position],
    fleet: &[FleetCandidate],
    base_alt_m: f64,
    alt_step_m: f64,
) -> Vec<DroneAssignment> {
    if polygon_wgs.len() < 3 || fleet.is_empty() {
        return Vec::new();
    }

    let n = polygon_wgs.len();
    let mut assignments = Vec::new();

    for (idx, drone) in fleet.iter().enumerate() {
        let alt = base_alt_m + (idx as f64) * alt_step_m;
        let offset = (idx * n) / fleet.len();
        let mut waypoints = Vec::with_capacity(n + 1);
        for k in 0..=n {
            let p = &polygon_wgs[(offset + k) % n];
            let mut enu = origin.wgs84_to_enu(p);
            enu.up_m = alt;
            waypoints.push(origin.enu_to_wgs84(&enu));
        }

        assignments.push(DroneAssignment {
            drone_id: drone.drone_id.clone(),
            task: MissionTask {
                mission_id: mission_id.to_string(),
                kind: MissionKind::PerimeterPatrol as i32,
                waypoints,
                assigned_altitude_m: alt,
                progress_pct: 0.0,
            },
        });
    }

    assignments
}

fn polygon_scanline_intersections(poly: &[(f64, f64)], y: f64) -> Vec<f64> {
    let mut xs = Vec::new();
    let n = poly.len();
    for i in 0..n {
        let (x1, y1) = poly[i];
        let (x2, y2) = poly[(i + 1) % n];
        if (y1 <= y && y2 > y) || (y2 <= y && y1 > y) {
            let t = (y - y1) / (y2 - y1);
            xs.push(x1 + t * (x2 - x1));
        }
    }
    xs
}

/// Returns true if point `(px, py)` lies inside the 2D polygon using ray casting.
pub fn point_in_polygon_2d(px: f64, py: f64, poly: &[(f64, f64)]) -> bool {
    let mut inside = false;
    let n = poly.len();
    if n < 3 {
        return false;
    }
    for i in 0..n {
        let (x1, y1) = poly[i];
        let (x2, y2) = poly[(i + 1) % n];
        if (y1 > py) != (y2 > py) {
            let x_int = x1 + (py - y1) * (x2 - x1) / (y2 - y1);
            if px < x_int {
                inside = !inside;
            }
        }
    }
    inside
}

fn orient2d(a: (f64, f64), b: (f64, f64), c: (f64, f64)) -> f64 {
    (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
}

fn on_segment_2d(a: (f64, f64), b: (f64, f64), p: (f64, f64)) -> bool {
    const EPS: f64 = 1e-9;
    p.0 >= a.0.min(b.0) - EPS
        && p.0 <= a.0.max(b.0) + EPS
        && p.1 >= a.1.min(b.1) - EPS
        && p.1 <= a.1.max(b.1) + EPS
}

/// Returns `true` if closed 2D segments `ab` and `cd` intersect (including endpoints/collinear overlap).
pub fn segments_intersect_2d(a: (f64, f64), b: (f64, f64), c: (f64, f64), d: (f64, f64)) -> bool {
    const EPS: f64 = 1e-9;
    let o1 = orient2d(a, b, c);
    let o2 = orient2d(a, b, d);
    let o3 = orient2d(c, d, a);
    let o4 = orient2d(c, d, b);

    if (o1 > EPS && o2 < -EPS || o1 < -EPS && o2 > EPS)
        && (o3 > EPS && o4 < -EPS || o3 < -EPS && o4 > EPS)
    {
        return true;
    }
    if o1.abs() <= EPS && on_segment_2d(a, b, c) {
        return true;
    }
    if o2.abs() <= EPS && on_segment_2d(a, b, d) {
        return true;
    }
    if o3.abs() <= EPS && on_segment_2d(c, d, a) {
        return true;
    }
    if o4.abs() <= EPS && on_segment_2d(c, d, b) {
        return true;
    }
    false
}

/// Returns `true` if the horizontal segment `a -> b` enters or crosses a 2D polygon.
pub fn segment_intersects_polygon_2d(a: (f64, f64), b: (f64, f64), poly: &[(f64, f64)]) -> bool {
    if poly.len() < 3 {
        return false;
    }
    if point_in_polygon_2d(a.0, a.1, poly)
        || point_in_polygon_2d(b.0, b.1, poly)
        || point_in_polygon_2d((a.0 + b.0) * 0.5, (a.1 + b.1) * 0.5, poly)
    {
        return true;
    }
    let n = poly.len();
    for i in 0..n {
        let p1 = poly[i];
        let p2 = poly[(i + 1) % n];
        if segments_intersect_2d(a, b, p1, p2) {
            return true;
        }
    }
    false
}

/// Inflates a 2D polygon radially outward from its centroid by `margin_m` meters to form a safe detour halo.
pub fn expand_polygon_2d(poly: &[(f64, f64)], margin_m: f64) -> Vec<(f64, f64)> {
    if poly.is_empty() || margin_m <= 0.0 {
        return poly.to_vec();
    }
    let n = poly.len() as f64;
    let cx = poly.iter().map(|p| p.0).sum::<f64>() / n;
    let cy = poly.iter().map(|p| p.1).sum::<f64>() / n;
    poly.iter()
        .map(|&(x, y)| {
            let dx = x - cx;
            let dy = y - cy;
            let len = (dx * dx + dy * dy).sqrt().max(1e-6);
            (x + (dx / len) * margin_m, y + (dy / len) * margin_m)
        })
        .collect()
}

/// Computes a safe 2D visibility-graph shortest path around any intersecting Keep-Out polygons.
///
/// Returns `[goal]` directly when the straight line `start -> goal` is unobstructed, or a sequence
/// of buffered detour ENU waypoints ending at `goal` when one or more No-Fly Zones block the leg.
pub fn route_around_keep_out_zones(
    start: LocalEnuPosition,
    goal: LocalEnuPosition,
    zones: &[Vec<(f64, f64)>],
    margin_m: f64,
) -> Vec<LocalEnuPosition> {
    let a = (start.east_m, start.north_m);
    let b = (goal.east_m, goal.north_m);

    let segment_clear = |p: (f64, f64), q: (f64, f64)| -> bool {
        !zones.iter().any(|z| segment_intersects_polygon_2d(p, q, z))
    };

    if zones.is_empty() || segment_clear(a, b) {
        return vec![goal];
    }

    // Build visibility graph: node 0 = start, node 1 = goal, nodes 2.. = inflated NFZ corners.
    let mut nodes: Vec<(f64, f64)> = Vec::with_capacity(2 + zones.len() * 6);
    nodes.push(a);
    nodes.push(b);
    for z in zones {
        for pt in expand_polygon_2d(z, margin_m.max(4.0)) {
            if !zones
                .iter()
                .any(|other| point_in_polygon_2d(pt.0, pt.1, other))
            {
                nodes.push(pt);
            }
        }
    }

    let n = nodes.len();
    let mut dist = vec![f64::INFINITY; n];
    let mut prev: Vec<Option<usize>> = vec![None; n];
    let mut visited = vec![false; n];
    dist[0] = 0.0;

    // Dense Dijkstra over compact visibility graph (typically < 32 vertices).
    for _ in 0..n {
        let mut best_u = None;
        let mut best_d = f64::INFINITY;
        for i in 0..n {
            if !visited[i] && dist[i] < best_d {
                best_d = dist[i];
                best_u = Some(i);
            }
        }
        let Some(u) = best_u else {
            break;
        };
        if u == 1 {
            break;
        }
        visited[u] = true;
        for v in 0..n {
            if visited[v] {
                continue;
            }
            if !segment_clear(nodes[u], nodes[v]) {
                continue;
            }
            let edge_cost =
                ((nodes[u].0 - nodes[v].0).powi(2) + (nodes[u].1 - nodes[v].1).powi(2)).sqrt();
            let cand = dist[u] + edge_cost;
            if cand < dist[v] {
                dist[v] = cand;
                prev[v] = Some(u);
            }
        }
    }

    if !dist[1].is_finite() {
        return vec![goal];
    }

    let mut path_idx = Vec::new();
    let mut cur = Some(1usize);
    while let Some(idx) = cur {
        if idx == 0 {
            break;
        }
        path_idx.push(idx);
        cur = prev[idx];
    }
    path_idx.reverse();

    let total_steps = path_idx.len().max(1) as f64;
    path_idx
        .into_iter()
        .enumerate()
        .map(|(step, idx)| {
            let (e, n_coord) = nodes[idx];
            let frac = (step + 1) as f64 / total_steps;
            let alt = start.up_m + (goal.up_m - start.up_m) * frac;
            LocalEnuPosition {
                east_m: e,
                north_m: n_coord,
                up_m: if idx == 1 {
                    goal.up_m
                } else {
                    alt.max(goal.up_m)
                },
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn area_search_splits_polygon_weighted_by_energy_with_deconflicted_altitudes() {
        let origin = GeoOrigin::new(37.4275, -122.1697, 30.0);
        let corners_enu = [(0.0, 0.0), (200.0, 0.0), (200.0, 200.0), (0.0, 200.0)];
        let poly: Vec<Wgs84Position> = corners_enu
            .iter()
            .map(|&(e, n)| {
                origin.enu_to_wgs84(&LocalEnuPosition {
                    east_m: e,
                    north_m: n,
                    up_m: 0.0,
                })
            })
            .collect();

        let fleet = vec![
            FleetCandidate {
                drone_id: "drone-1".into(),
                usable_wh: 90.0,
            },
            FleetCandidate {
                drone_id: "drone-2".into(),
                usable_wh: 30.0,
            },
        ];

        let plan = plan_area_search("m-1", origin, &poly, &fleet, 25.0, 35.0, 10.0);
        assert_eq!(plan.len(), 2);
        // Drone 1 has 3x usable energy -> gets more search waypoints than Drone 2.
        assert!(plan[0].task.waypoints.len() > plan[1].task.waypoints.len());
        // Deconflicted altitudes (35m vs 45m).
        assert_eq!(plan[0].task.assigned_altitude_m, 35.0);
        assert_eq!(plan[1].task.assigned_altitude_m, 45.0);
    }

    #[test]
    fn perimeter_patrol_spaces_drones_equidistantly_with_closed_loops() {
        let origin = GeoOrigin::new(37.4275, -122.1697, 30.0);
        let poly: Vec<Wgs84Position> = [(0.0, 0.0), (100.0, 0.0), (100.0, 100.0), (0.0, 100.0)]
            .iter()
            .map(|&(e, n)| {
                origin.enu_to_wgs84(&LocalEnuPosition {
                    east_m: e,
                    north_m: n,
                    up_m: 0.0,
                })
            })
            .collect();
        let fleet = vec![
            FleetCandidate {
                drone_id: "d1".into(),
                usable_wh: 50.0,
            },
            FleetCandidate {
                drone_id: "d2".into(),
                usable_wh: 50.0,
            },
        ];
        let plan = plan_perimeter_patrol("patrol-1", origin, &poly, &fleet, 40.0, 10.0);
        assert_eq!(plan.len(), 2);
        // Closed loop has N + 1 waypoints (start == end).
        assert_eq!(plan[0].task.waypoints.len(), 5);
        assert!(
            (plan[0].task.waypoints[0].lat_deg - plan[0].task.waypoints[4].lat_deg).abs() < 1e-6
        );
        // Second drone starts offset around the perimeter.
        assert!(
            (plan[0].task.waypoints[0].lon_deg - plan[1].task.waypoints[0].lon_deg).abs() > 1e-5
        );
    }

    #[test]
    fn route_around_keep_out_zone_curves_cleanly_around_no_fly_polygon() {
        let nfz = vec![(40.0, -30.0), (100.0, -30.0), (100.0, 30.0), (40.0, 30.0)];
        let start = LocalEnuPosition {
            east_m: 0.0,
            north_m: 0.0,
            up_m: 40.0,
        };
        let goal = LocalEnuPosition {
            east_m: 150.0,
            north_m: 0.0,
            up_m: 40.0,
        };

        assert!(segment_intersects_polygon_2d(
            (0.0, 0.0),
            (150.0, 0.0),
            &nfz
        ));

        let path = route_around_keep_out_zones(start, goal, std::slice::from_ref(&nfz), 12.0);
        assert!(
            path.len() >= 2,
            "expected detour waypoints around NFZ, got {path:?}"
        );
        let last = path.last().unwrap();
        assert!((last.east_m - goal.east_m).abs() < 1e-6);
        assert!((last.north_m - goal.north_m).abs() < 1e-6);

        // Verify EVERY leg of the computed detour path stays completely outside the NFZ!
        let mut prev = (start.east_m, start.north_m);
        for wp in &path {
            let cur = (wp.east_m, wp.north_m);
            assert!(
                !segment_intersects_polygon_2d(prev, cur, &nfz),
                "detour segment {prev:?} -> {cur:?} clipped NFZ!"
            );
            prev = cur;
        }
    }

    #[test]
    fn point_in_polygon_handles_inside_outside_and_degenerate() {
        let sq = [(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)];
        assert!(point_in_polygon_2d(5.0, 5.0, &sq));
        assert!(!point_in_polygon_2d(-1.0, 5.0, &sq));
        assert!(!point_in_polygon_2d(15.0, 5.0, &sq));
        assert!(!point_in_polygon_2d(5.0, 5.0, &[(0.0, 0.0), (10.0, 10.0)]));
    }
}
