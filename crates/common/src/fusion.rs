use fleet_proto::{Entity, LocalEnuPosition, Pose};

use crate::geo::{enu_horizontal_distance_m, GeoOrigin};

/// Multi-drone Track-to-Track fusion using inverse-variance weighted triangulation.
/// Eliminates duplicate ghost targets and shrinks position uncertainty (`position_std_m`)
/// when multiple aircraft observe the same target from different viewpoints.
pub fn fuse_track_observation(
    origin: GeoOrigin,
    existing: &Entity,
    incoming: &Entity,
    association_gate_m: f64,
) -> Option<Entity> {
    let (Some(p_a), Some(p_b)) = (&existing.pose, &incoming.pose) else {
        return None;
    };
    let (Some(enu_a), Some(enu_b)) = (&p_a.local_enu, &p_b.local_enu) else {
        return None;
    };

    if enu_horizontal_distance_m(enu_a, enu_b) > association_gate_m {
        return None;
    }

    // Add mild process-noise variance to the prior track so moving targets do not suffer
    // covariance collapse when fused repeatedly across ticks.
    const PROCESS_NOISE_VAR: f64 = 0.25;
    let var_a = p_a.position_std_m.max(0.5).powi(2) + PROCESS_NOISE_VAR;
    let var_b = p_b.position_std_m.max(0.5).powi(2);
    let inv_a = 1.0 / var_a;
    let inv_b = 1.0 / var_b;
    let fused_var = 1.0 / (inv_a + inv_b);

    let fused_enu = LocalEnuPosition {
        east_m: (enu_a.east_m * inv_a + enu_b.east_m * inv_b) * fused_var,
        north_m: (enu_a.north_m * inv_a + enu_b.north_m * inv_b) * fused_var,
        up_m: (enu_a.up_m * inv_a + enu_b.up_m * inv_b) * fused_var,
    };

    let mut merged = incoming.clone();
    merged.id = existing.id.clone();
    merged.updated_hlc_ms = existing.updated_hlc_ms.max(incoming.updated_hlc_ms);
    merged.pose = Some(Pose {
        global: Some(origin.enu_to_wgs84(&fused_enu)),
        local_enu: Some(fused_enu),
        heading_deg: p_b.heading_deg,
        position_std_m: fused_var.sqrt(),
        nav_source: p_b.nav_source,
    });

    // Preserve active tracker assignment, compact thumbnail, and boost confidence on corroboration.
    if let (Some(tr_old), Some(tr_new)) = (&existing.track, merged.track.as_mut()) {
        if tr_new.assigned_drone_id.is_empty() && !tr_old.assigned_drone_id.is_empty() {
            tr_new.assigned_drone_id = tr_old.assigned_drone_id.clone();
        }
        if tr_new.thumbnail_jpeg.is_empty() && !tr_old.thumbnail_jpeg.is_empty() {
            tr_new.thumbnail_jpeg = tr_old.thumbnail_jpeg.clone();
        }
        if tr_new.reid_embedding.is_empty() && !tr_old.reid_embedding.is_empty() {
            tr_new.reid_embedding = tr_old.reid_embedding.clone();
        }
        if existing.origin_node_id != incoming.origin_node_id {
            tr_new.confidence = (tr_old.confidence.max(tr_new.confidence) + 0.04).min(0.99);
        }
    }

    // Track correlation lineage (Provenance): accumulate contributing sensor IDs
    // without polluting lineage with C2 base station metadata updates.
    let mut contributors: Vec<String> = existing
        .provenance
        .as_ref()
        .map(|p| p.contributing_ids.clone())
        .unwrap_or_default();
    if let Some(inc_prov) = &incoming.provenance {
        for cid in &inc_prov.contributing_ids {
            if !cid.is_empty() && !contributors.contains(cid) {
                contributors.push(cid.clone());
            }
        }
    }
    if contributors.is_empty() {
        for src in [&existing.origin_node_id, &incoming.origin_node_id] {
            if !src.is_empty() && !contributors.contains(src) {
                contributors.push(src.clone());
            }
        }
    } else if !incoming.origin_node_id.is_empty()
        && !incoming.origin_node_id.starts_with("base-")
        && !contributors.contains(&incoming.origin_node_id)
    {
        contributors.push(incoming.origin_node_id.clone());
    }
    merged.provenance = Some(fleet_proto::Provenance {
        source_sensor: incoming
            .provenance
            .as_ref()
            .map(|p| p.source_sensor.clone())
            .filter(|s| !s.is_empty())
            .unwrap_or_else(|| incoming.origin_node_id.clone()),
        observed_at_ms: merged.updated_hlc_ms,
        contributing_ids: contributors,
    });

    Some(merged)
}

#[cfg(test)]
mod tests {
    use super::*;
    use fleet_proto::Track;

    #[test]
    fn multi_view_track_fusion_shrinks_uncertainty_and_boosts_confidence() {
        let origin = GeoOrigin::new(37.4275, -122.1697, 30.0);
        let mk = |node: &str, e: f64, n: f64, std_m: f64| Entity {
            id: "track-1".into(),
            origin_node_id: node.into(),
            pose: Some(Pose {
                local_enu: Some(LocalEnuPosition {
                    east_m: e,
                    north_m: n,
                    up_m: 0.0,
                }),
                position_std_m: std_m,
                ..Default::default()
            }),
            track: Some(Track {
                classification: "Pickup Truck".into(),
                confidence: 0.90,
                ..Default::default()
            }),
            ..Default::default()
        };

        let obs1 = mk("drone-1", 100.0, 100.0, 2.0);
        let obs2 = mk("drone-2", 102.0, 100.0, 2.0);
        let fused = fuse_track_observation(origin, &obs1, &obs2, 15.0).expect("fused");

        let p = fused.pose.unwrap();
        // Fresh observation has slightly lower variance than process-noised prior -> fused east in (101.0, 101.2).
        let east = p.local_enu.unwrap().east_m;
        assert!(east > 100.9 && east < 101.3, "unexpected east={east}");
        assert!(p.position_std_m < 1.5);
        assert!(fused.track.unwrap().confidence > 0.90);
        assert_eq!(
            fused.provenance.unwrap().contributing_ids,
            vec!["drone-1".to_string(), "drone-2".to_string()]
        );

        // Observations outside the association gate must NOT fuse.
        let far = mk("drone-3", 200.0, 200.0, 2.0);
        assert!(fuse_track_observation(origin, &obs1, &far, 15.0).is_none());
    }
}
