use fleet_proto::Entity;

/// Converts an OpenFleet `Entity` (friendly UAS or detected ISR Track) into
/// standard ATAK Cursor-on-Target (CoT) XML (`<event ...>`).
pub fn entity_to_cot_xml(entity: &Entity, now_iso: &str, stale_iso: &str) -> Option<String> {
    let pose = entity.pose.as_ref()?;
    let global = pose.global.as_ref()?;

    let (cot_type, callsign, remarks) = if let Some(track) = &entity.track {
        let remarks = format!(
            "Detected by {} | conf={:.0}% | tracker={}",
            entity.origin_node_id,
            track.confidence * 100.0,
            if track.assigned_drone_id.is_empty() {
                "UNASSIGNED"
            } else {
                &track.assigned_drone_id
            }
        );
        ("a-u-G", track.classification.as_str(), remarks)
    } else if let Some(at) = &entity.air_traffic {
        let remarks = format!(
            "AirTraffic ({}) | ICAO={} | alt={:.0}m",
            at.source, at.icao_hex, global.alt_rel_m
        );
        ("a-n-A-C-H", at.callsign.as_str(), remarks)
    } else {
        let batt = entity
            .power
            .as_ref()
            .map(|p| format!("{:.0}%", p.battery_pct))
            .unwrap_or_else(|| "?".into());
        let remarks = format!("OpenFleet UAS | batt={batt} | alt={:.0}m", global.alt_rel_m);
        ("a-f-A-M-H-Q", entity.id.as_str(), remarks)
    };

    let ce = pose.position_std_m.max(1.0);
    Some(format!(
        r#"<event version="2.0" uid="{uid}" type="{cot_type}" time="{now_iso}" start="{now_iso}" stale="{stale_iso}" how="m-g"><point lat="{lat:.6}" lon="{lon:.6}" hae="{hae:.1}" ce="{ce:.1}" le="5.0"/><detail><contact callsign="{callsign}"/><remarks>{remarks}</remarks></detail></event>"#,
        uid = escape_xml(&entity.id),
        cot_type = cot_type,
        now_iso = now_iso,
        stale_iso = stale_iso,
        lat = global.lat_deg,
        lon = global.lon_deg,
        hae = global.alt_amsl_m,
        ce = ce,
        callsign = escape_xml(callsign),
        remarks = escape_xml(&remarks),
    ))
}

fn escape_xml(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
        .replace('\'', "&apos;")
}

#[cfg(test)]
mod tests {
    use super::*;
    use fleet_proto::{Pose, Track, Wgs84Position};

    #[test]
    fn generates_valid_atak_cot_xml_for_uas_and_tracks() {
        let track_ent = Entity {
            id: "track-vehicle-1".into(),
            origin_node_id: "drone-1".into(),
            pose: Some(Pose {
                global: Some(Wgs84Position {
                    lat_deg: 37.429,
                    lon_deg: -122.168,
                    alt_amsl_m: 32.0,
                    alt_rel_m: 0.0,
                }),
                position_std_m: 1.4,
                ..Default::default()
            }),
            track: Some(Track {
                classification: "Pickup Truck".into(),
                confidence: 0.94,
                assigned_drone_id: "drone-1".into(),
                ..Default::default()
            }),
            ..Default::default()
        };

        let xml = entity_to_cot_xml(&track_ent, "2026-12-20T23:00:00Z", "2026-12-20T23:05:00Z")
            .expect("xml");
        assert!(xml.contains(r#"type="a-u-G""#));
        assert!(xml.contains(r#"callsign="Pickup Truck""#));
        assert!(xml.contains("tracker=drone-1"));

        // ADS-B AirTraffic should serialize as civil/neutral aircraft, not friendly UAS.
        let adsb = Entity {
            id: "adsb-a4c91f".into(),
            pose: track_ent.pose,
            air_traffic: Some(fleet_proto::AirTraffic {
                icao_hex: "A4C91F".into(),
                callsign: "MEDEVAC & <1>".into(),
                source: "ADS-B In".into(),
            }),
            ..Default::default()
        };
        let adsb_xml = entity_to_cot_xml(&adsb, "2026-12-20T23:00:00Z", "2026-12-20T23:05:00Z")
            .expect("adsb xml");
        assert!(adsb_xml.contains(r#"type="a-n-A-C-H""#));
        assert!(adsb_xml.contains(r#"callsign="MEDEVAC &amp; &lt;1&gt;""#));
        assert!(adsb_xml.contains("ICAO=A4C91F"));
    }
}
