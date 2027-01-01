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
        let kind = entity.capability.as_ref().map(|c| c.kind).unwrap_or(1);
        let (cot_code, label) = match kind {
            2 => ("a-f-A-M-H-Q", "OpenFleet VTOL"),
            3 => ("a-f-A-M-F-Q", "OpenFleet Fixed-Wing"),
            4 => ("a-f-G-E-V-U", "OpenFleet UGV Rover"),
            5 => ("a-f-S-X-M", "OpenFleet Maritime USV"),
            _ => ("a-f-A-M-H-Q", "OpenFleet UAS"),
        };
        let remarks = format!("{label} | batt={batt} | alt={:.0}m", global.alt_rel_m);
        (cot_code, entity.id.as_str(), remarks)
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

fn unescape_xml(s: &str) -> String {
    s.replace("&apos;", "'")
        .replace("&quot;", "\"")
        .replace("&gt;", ">")
        .replace("&lt;", "<")
        .replace("&amp;", "&")
}

fn extract_attr(tag: &str, name: &str) -> Option<String> {
    let needle = format!("{name}=\"");
    let start = tag.find(&needle)? + needle.len();
    let end = tag[start..].find('"')? + start;
    Some(unescape_xml(&tag[start..end]))
}

/// Parsed inbound ATAK / WinTAK Cursor-on-Target `<event>` record for two-way TAK sync.
#[derive(Debug, Clone, PartialEq)]
pub struct ParsedCotEvent {
    pub uid: String,
    pub cot_type: String,
    pub callsign: String,
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub hae_m: f64,
    pub ce_m: f64,
    pub remarks: String,
}

/// Parses one or more inbound ATAK CoT `<event ...>...</event>` blocks into structured records
/// without external XML crate dependencies.
pub fn parse_cot_xml(xml: &str) -> Vec<ParsedCotEvent> {
    let mut results = Vec::new();
    let mut cursor = xml;

    while let Some(ev_start) = cursor.find("<event ") {
        let after = &cursor[ev_start..];
        let Some(ev_end_rel) = after.find("</event>") else {
            break;
        };
        let block = &after[..ev_end_rel + "</event>".len()];
        cursor = &after[ev_end_rel + "</event>".len()..];

        let Some(ev_tag_end) = block.find('>') else {
            continue;
        };
        let ev_tag = &block[..ev_tag_end];
        let Some(uid) = extract_attr(ev_tag, "uid") else {
            continue;
        };
        let cot_type = extract_attr(ev_tag, "type").unwrap_or_else(|| "a-u-G".into());

        let Some(pt_start) = block.find("<point") else {
            continue;
        };
        let pt_rest = &block[pt_start..];
        let Some(pt_end) = pt_rest.find('>') else {
            continue;
        };
        let pt_tag = &pt_rest[..pt_end];

        let Ok(lat_deg) = extract_attr(pt_tag, "lat")
            .unwrap_or_default()
            .parse::<f64>()
        else {
            continue;
        };
        let Ok(lon_deg) = extract_attr(pt_tag, "lon")
            .unwrap_or_default()
            .parse::<f64>()
        else {
            continue;
        };
        let hae_m = extract_attr(pt_tag, "hae")
            .and_then(|s| s.parse::<f64>().ok())
            .unwrap_or(0.0);
        let ce_m = extract_attr(pt_tag, "ce")
            .and_then(|s| s.parse::<f64>().ok())
            .unwrap_or(5.0);

        let callsign = block
            .find("<contact")
            .and_then(|i| {
                let s = &block[i..];
                let end = s.find('>')?;
                extract_attr(&s[..end], "callsign")
            })
            .unwrap_or_else(|| uid.clone());

        let remarks = block
            .find("<remarks>")
            .and_then(|i| {
                let body = &block[i + "<remarks>".len()..];
                let end = body.find("</remarks>")?;
                Some(unescape_xml(&body[..end]))
            })
            .unwrap_or_default();

        results.push(ParsedCotEvent {
            uid,
            cot_type,
            callsign,
            lat_deg,
            lon_deg,
            hae_m,
            ce_m,
            remarks,
        });
    }

    results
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

    #[test]
    fn parses_incoming_atak_cot_markers_into_entities() {
        let inbound = r#"<?xml version="1.0" encoding="UTF-8"?>
        <events>
          <event version="2.0" uid="atak-spot-42" type="a-h-G-E-V" time="2026-12-31T23:00:00Z" start="2026-12-31T23:00:00Z" stale="2026-12-31T23:10:00Z" how="h-g-i-g-o">
            <point lat="37.429500" lon="-122.167200" hae="35.0" ce="3.2" le="5.0"/>
            <detail><contact callsign="HOSTILE-TECH-1"/><remarks>Spotted by Forward JTAC</remarks></detail>
          </event>
        </events>"#;

        let parsed = parse_cot_xml(inbound);
        assert_eq!(parsed.len(), 1);
        assert_eq!(parsed[0].uid, "atak-spot-42");
        assert_eq!(parsed[0].cot_type, "a-h-G-E-V");
        assert_eq!(parsed[0].callsign, "HOSTILE-TECH-1");
        assert!((parsed[0].lat_deg - 37.4295).abs() < 1e-6);
        assert!((parsed[0].lon_deg + 122.1672).abs() < 1e-6);
        assert_eq!(parsed[0].remarks, "Spotted by Forward JTAC");
    }
}
