//! Mission Replay timeline frames and FAA Part 108 / After-Action Report (AAR) generator.

use std::collections::VecDeque;

use fleet_proto::{Entity, FlightMode};
use serde::Serialize;

/// Lightweight 1 Hz historical world snapshot stored for in-browser Mission Replay.
#[derive(Debug, Clone, Serialize)]
pub struct ReplayFrame {
    pub ts_ms: u64,
    pub entities: Vec<Entity>,
    pub events_count: usize,
}

/// Significant operational milestone displayed on the Mission Replay scrubber.
#[derive(Debug, Clone, Serialize)]
pub struct ReplayMilestone {
    pub ts_ms: u64,
    pub frame_idx: usize,
    pub kind: String,
    pub label: String,
}

/// Payload returned by `GET /api/replay/frames`.
#[derive(Debug, Clone, Serialize)]
pub struct ReplayResponse {
    pub total_frames: usize,
    pub started_at_ms: u64,
    pub latest_at_ms: u64,
    pub frames: Vec<ReplayFrame>,
    pub milestones: Vec<ReplayMilestone>,
}

#[derive(Debug, Clone, Serialize)]
pub struct AarDroneSummary {
    pub id: String,
    pub mode: String,
    pub battery_pct: f64,
    pub alt_rel_m: f64,
    pub time_to_rtb_s: f64,
    pub nav_source: String,
    pub status_note: String,
}

#[derive(Debug, Clone, Serialize)]
pub struct AarTrackSummary {
    pub id: String,
    pub classification: String,
    pub confidence_pct: u32,
    pub position_std_m: f64,
    pub assigned_drone_id: String,
    pub provenance: Vec<String>,
}

/// Structured After-Action & FAA Part 108 Compliance Audit Report (`GET /api/reports/aar`).
#[derive(Debug, Clone, Serialize)]
pub struct AarReport {
    pub generated_at_utc: String,
    pub active_base_id: String,
    pub lease_epoch: u64,
    pub security_cipher: String,
    pub security_signature: String,
    pub session_duration_s: u64,
    pub recorded_replay_frames: usize,
    pub daa_events: usize,
    pub nfz_events: usize,
    pub relief_handoffs: usize,
    pub security_events: usize,
    pub drones: Vec<AarDroneSummary>,
    pub tracks: Vec<AarTrackSummary>,
    pub events: Vec<String>,
}

/// Classifies an autonomy/mesh event log line into a milestone badge category for Replay/AAR.
pub fn classify_event_kind(ev: &str) -> Option<&'static str> {
    let up = ev.to_uppercase();
    if up.contains("DAA") || up.contains("ADS-B") || up.contains("MEDEVAC") {
        Some("DAA")
    } else if up.contains("NFZ") || up.contains("DETOUR") || up.contains("KEEP-OUT") {
        Some("NFZ")
    } else if up.contains("RELIEF") {
        Some("RELIEF")
    } else if up.contains("BLACKOUT") || up.contains("RELAY") {
        Some("COMMS")
    } else if up.contains("LEASE") || up.contains("REVOCATION") {
        Some("SECURITY")
    } else if up.contains("JAMMING") {
        Some("GNSS")
    } else if up.contains("TRACK") || up.contains("DISPATCH") {
        Some("MISSION")
    } else {
        None
    }
}

pub fn build_replay_response(
    history: &VecDeque<ReplayFrame>,
    events: &[String],
    session_started_ms: u64,
) -> ReplayResponse {
    let frames: Vec<ReplayFrame> = history.iter().cloned().collect();
    let started_at_ms = frames
        .first()
        .map(|f| f.ts_ms)
        .unwrap_or(session_started_ms);
    let latest_at_ms = frames.last().map(|f| f.ts_ms).unwrap_or(session_started_ms);

    let mut milestones = Vec::new();
    let mut prev_count = 0usize;
    for (idx, frame) in frames.iter().enumerate() {
        if frame.events_count > prev_count {
            let start = prev_count.min(events.len());
            let end = frame.events_count.min(events.len());
            for ev in &events[start..end] {
                if let Some(kind) = classify_event_kind(ev) {
                    milestones.push(ReplayMilestone {
                        ts_ms: frame.ts_ms,
                        frame_idx: idx,
                        kind: kind.to_string(),
                        label: ev.clone(),
                    });
                }
            }
            prev_count = frame.events_count;
        }
    }

    ReplayResponse {
        total_frames: frames.len(),
        started_at_ms,
        latest_at_ms,
        frames,
        milestones,
    }
}

fn flight_mode_name(mode: i32) -> &'static str {
    match FlightMode::try_from(mode).unwrap_or(FlightMode::Unspecified) {
        FlightMode::Disarmed => "DISARMED",
        FlightMode::Idle => "IDLE",
        FlightMode::Takeoff => "TAKEOFF",
        FlightMode::EnRoute => "EN_ROUTE",
        FlightMode::Search => "SEARCH",
        FlightMode::Patrol => "PATROL",
        FlightMode::TrackLoiter => "TRACK_LOITER",
        FlightMode::CommsRelay => "COMMS_RELAY",
        FlightMode::PopUpSync => "POP_UP_SYNC",
        FlightMode::PerchAndStare => "PERCH_STARE",
        FlightMode::Rtb => "RTB",
        FlightMode::Land => "LAND",
        FlightMode::Emergency => "EMERGENCY",
        FlightMode::Unspecified => "UNKNOWN",
    }
}

#[allow(clippy::too_many_arguments)]
pub fn build_aar_report(
    generated_at_utc: String,
    active_base_id: String,
    lease_epoch: u64,
    security_cipher: String,
    security_signature: String,
    session_duration_s: u64,
    recorded_replay_frames: usize,
    entities: &[Entity],
    events: &[String],
) -> AarReport {
    let mut drones = Vec::new();
    let mut tracks = Vec::new();

    for e in entities {
        if e.capability.is_some() && e.track.is_none() {
            let fs = e.flight_status.as_ref();
            let pwr = e.power.as_ref();
            let pose = e.pose.as_ref();
            drones.push(AarDroneSummary {
                id: e.id.clone(),
                mode: flight_mode_name(fs.map(|f| f.mode).unwrap_or(0)).into(),
                battery_pct: (pwr.map(|p| p.battery_pct).unwrap_or(0.0) * 10.0).round() / 10.0,
                alt_rel_m: (pose
                    .and_then(|p| p.global.as_ref())
                    .map(|g| g.alt_rel_m)
                    .unwrap_or(0.0)
                    * 10.0)
                    .round()
                    / 10.0,
                time_to_rtb_s: pwr.map(|p| p.time_to_rtb_s).unwrap_or(0.0).round(),
                nav_source: format!("{}", pose.map(|p| p.nav_source).unwrap_or(2)),
                status_note: fs.map(|f| f.status_note.clone()).unwrap_or_default(),
            });
        } else if let Some(t) = e.track.as_ref() {
            tracks.push(AarTrackSummary {
                id: e.id.clone(),
                classification: t.classification.clone(),
                confidence_pct: (t.confidence * 100.0).round() as u32,
                position_std_m: (e.pose.as_ref().map(|p| p.position_std_m).unwrap_or(1.8) * 10.0)
                    .round()
                    / 10.0,
                assigned_drone_id: if t.assigned_drone_id.is_empty() {
                    "UNASSIGNED".into()
                } else {
                    t.assigned_drone_id.clone()
                },
                provenance: e
                    .provenance
                    .as_ref()
                    .map(|p| p.contributing_ids.clone())
                    .unwrap_or_default(),
            });
        }
    }

    drones.sort_by(|a, b| a.id.cmp(&b.id));
    tracks.sort_by(|a, b| a.id.cmp(&b.id));

    let daa_events = events
        .iter()
        .filter(|e| classify_event_kind(e) == Some("DAA"))
        .count();
    let nfz_events = events
        .iter()
        .filter(|e| classify_event_kind(e) == Some("NFZ"))
        .count();
    let relief_handoffs = events
        .iter()
        .filter(|e| classify_event_kind(e) == Some("RELIEF"))
        .count();
    let security_events = events
        .iter()
        .filter(|e| classify_event_kind(e) == Some("SECURITY"))
        .count();

    AarReport {
        generated_at_utc,
        active_base_id,
        lease_epoch,
        security_cipher,
        security_signature,
        session_duration_s,
        recorded_replay_frames,
        daa_events,
        nfz_events,
        relief_handoffs,
        security_events,
        drones,
        tracks,
        events: events.to_vec(),
    }
}

fn escape_html(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
}

/// Renders a clean, self-contained HTML After-Action & FAA Part 108 Compliance Audit Report
/// ready for direct browser review or Print-to-PDF export.
pub fn render_aar_html(report: &AarReport) -> String {
    let mut drone_rows = String::new();
    for d in &report.drones {
        drone_rows.push_str(&format!(
            "<tr><td><strong>{}</strong></td><td>{}</td><td>{:.1}%</td><td>{:.1} m</td><td>{:.0} s</td><td>{}</td></tr>",
            escape_html(&d.id.to_uppercase()),
            escape_html(&d.mode),
            d.battery_pct,
            d.alt_rel_m,
            d.time_to_rtb_s,
            escape_html(&d.status_note),
        ));
    }

    let mut track_rows = String::new();
    if report.tracks.is_empty() {
        track_rows
            .push_str("<tr><td colspan=\"6\">No ISR tracks recorded in current session.</td></tr>");
    } else {
        for t in &report.tracks {
            let prov = if t.provenance.is_empty() {
                "single-sensor".to_string()
            } else {
                t.provenance.join(" + ")
            };
            track_rows.push_str(&format!(
                "<tr><td><strong>{}</strong></td><td>{}</td><td>{}%</td><td>&plusmn;{:.1} m</td><td>{}</td><td>{}</td></tr>",
                escape_html(&t.id),
                escape_html(&t.classification),
                t.confidence_pct,
                t.position_std_m,
                escape_html(&t.assigned_drone_id),
                escape_html(&prov),
            ));
        }
    }

    let mut event_items = String::new();
    for (idx, ev) in report.events.iter().enumerate() {
        let badge = classify_event_kind(ev).unwrap_or("INFO");
        event_items.push_str(&format!(
            "<li><span class=\"tag tag-{}\">{}</span> <span class=\"idx\">#{:03}</span> {}</li>",
            badge.to_lowercase(),
            badge,
            idx + 1,
            escape_html(ev)
        ));
    }

    format!(
        r#"<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8" />
<title>OpenFleet After-Action &amp; Compliance Audit Report</title>
<style>
  body {{ font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif; color: #0f172a; background: #f8fafc; margin: 0; padding: 32px; line-height: 1.5; }}
  .sheet {{ max-width: 980px; margin: 0 auto; background: #ffffff; border: 1px solid #cbd5e1; border-radius: 10px; padding: 32px 36px; box-shadow: 0 4px 20px rgba(15,23,42,0.06); }}
  .top {{ display: flex; justify-content: space-between; align-items: flex-start; border-bottom: 2px solid #1a56db; padding-bottom: 14px; margin-bottom: 20px; }}
  .eyebrow {{ font-size: 11px; font-weight: 700; letter-spacing: 0.1em; color: #0891b2; text-transform: uppercase; }}
  h1 {{ margin: 4px 0 4px; font-size: 24px; color: #0f172a; }}
  .meta {{ font-size: 12px; color: #475569; }}
  .print-btn {{ background: #1a56db; color: #fff; border: none; border-radius: 6px; padding: 8px 14px; font-size: 12px; font-weight: 600; cursor: pointer; }}
  .kpis {{ display: grid; grid-template-columns: repeat(4, 1fr); gap: 12px; margin-bottom: 24px; }}
  .kpi {{ background: #f1f5f9; border-left: 4px solid #1a56db; border-radius: 6px; padding: 12px 14px; }}
  .kpi-val {{ font-size: 22px; font-weight: 700; color: #0f172a; }}
  .kpi-lbl {{ font-size: 11px; color: #475569; text-transform: uppercase; letter-spacing: 0.04em; }}
  h2 {{ font-size: 15px; color: #1a56db; border-bottom: 1px solid #bfdbfe; padding-bottom: 4px; margin: 22px 0 10px; }}
  table {{ width: 100%; border-collapse: collapse; font-size: 12.5px; margin-bottom: 14px; }}
  th {{ background: #1a56db; color: #fff; text-align: left; padding: 8px 10px; font-weight: 600; }}
  td {{ border-bottom: 1px solid #e2e8f0; padding: 7px 10px; }}
  tr:nth-child(even) td {{ background: #f8fafc; }}
  ul.events {{ list-style: none; padding: 0; margin: 0; font-family: ui-monospace, SFMono-Regular, Menlo, monospace; font-size: 11.5px; }}
  ul.events li {{ padding: 5px 8px; border-bottom: 1px solid #f1f5f9; }}
  .tag {{ display: inline-block; min-width: 64px; text-align: center; font-size: 10px; font-weight: 700; padding: 2px 6px; border-radius: 4px; margin-right: 6px; background: #e2e8f0; color: #334155; }}
  .tag-daa {{ background: #fef3c7; color: #92400e; }}
  .tag-nfz {{ background: #fee2e2; color: #991b1b; }}
  .tag-relief {{ background: #dcfce7; color: #166534; }}
  .tag-security {{ background: #ede9fe; color: #5b21b6; }}
  .tag-comms {{ background: #e0f2fe; color: #075985; }}
  .idx {{ color: #64748b; margin-right: 6px; }}
  @media print {{ body {{ background: #fff; padding: 0; }} .sheet {{ border: none; box-shadow: none; padding: 0; }} .print-btn {{ display: none; }} }}
</style>
</head>
<body>
<div class="sheet">
  <div class="top">
    <div>
      <div class="eyebrow">OpenFleet Autonomous C2 · Compliance &amp; Mission Audit</div>
      <h1>After-Action &amp; FAA Part 108 Audit Report</h1>
      <div class="meta">Generated: {gen} &nbsp;|&nbsp; Active Base: {base} (LEASE #{lease}) &nbsp;|&nbsp; Security: {cipher} + {sig}</div>
    </div>
    <button class="print-btn" onclick="window.print()">Print / Save PDF</button>
  </div>

  <div class="kpis">
    <div class="kpi"><div class="kpi-val">{dur}s</div><div class="kpi-lbl">Session Duration ({frames} frames)</div></div>
    <div class="kpi"><div class="kpi-val">{daa}</div><div class="kpi-lbl">ADS-B DAA Events</div></div>
    <div class="kpi"><div class="kpi-val">{nfz}</div><div class="kpi-lbl">No-Fly Zone Events</div></div>
    <div class="kpi"><div class="kpi-val">{relief} / {sec}</div><div class="kpi-lbl">Relief / Security Events</div></div>
  </div>

  <h2>1. Fleet Telemetry &amp; Energy Posture ({drone_count} Aircraft)</h2>
  <table>
    <thead><tr><th>Aircraft</th><th>Flight Mode</th><th>Battery</th><th>Altitude AGL</th><th>Est. Time to RTB</th><th>Status Note</th></tr></thead>
    <tbody>{drone_rows}</tbody>
  </table>

  <h2>2. Fused ISR Target Tracks ({track_count} Tracks)</h2>
  <table>
    <thead><tr><th>Track ID</th><th>Classification</th><th>Confidence</th><th>Uncertainty</th><th>Assigned Asset</th><th>Multi-Sensor Provenance</th></tr></thead>
    <tbody>{track_rows}</tbody>
  </table>

  <h2>3. Chronological Autonomy, Airspace &amp; Security Log ({ev_count} Entries)</h2>
  <ul class="events">{event_items}</ul>
</div>
</body>
</html>"#,
        gen = escape_html(&report.generated_at_utc),
        base = escape_html(&report.active_base_id.to_uppercase()),
        lease = report.lease_epoch,
        cipher = escape_html(&report.security_cipher),
        sig = escape_html(&report.security_signature),
        dur = report.session_duration_s,
        frames = report.recorded_replay_frames,
        daa = report.daa_events,
        nfz = report.nfz_events,
        relief = report.relief_handoffs,
        sec = report.security_events,
        drone_count = report.drones.len(),
        drone_rows = drone_rows,
        track_count = report.tracks.len(),
        track_rows = track_rows,
        ev_count = report.events.len(),
        event_items = event_items,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use fleet_proto::{
        FlightStatus, Pose, PowerState, Provenance, Track, VehicleCapability, Wgs84Position,
    };

    #[test]
    fn aar_report_summarizes_fleet_tracks_and_safety_interventions() {
        let drone = Entity {
            id: "drone-1".into(),
            capability: Some(VehicleCapability::default()),
            pose: Some(Pose {
                global: Some(Wgs84Position {
                    lat_deg: 37.428,
                    lon_deg: -122.169,
                    alt_amsl_m: 65.0,
                    alt_rel_m: 35.0,
                }),
                ..Default::default()
            }),
            power: Some(PowerState {
                battery_pct: 84.5,
                time_to_rtb_s: 610.0,
                ..Default::default()
            }),
            flight_status: Some(FlightStatus {
                mode: FlightMode::Search as i32,
                armed: true,
                status_note: "Nominal".into(),
                ..Default::default()
            }),
            ..Default::default()
        };
        let track = Entity {
            id: "track-vehicle-1".into(),
            pose: Some(Pose {
                position_std_m: 0.9,
                ..Default::default()
            }),
            track: Some(Track {
                classification: "Pickup Truck".into(),
                confidence: 0.92,
                assigned_drone_id: "drone-4".into(),
                ..Default::default()
            }),
            provenance: Some(Provenance {
                contributing_ids: vec!["drone-1".into(), "drone-4".into()],
                ..Default::default()
            }),
            ..Default::default()
        };
        let events = vec![
            "ADS-B INTRUDER: MEDEVAC-1 entering sector".to_string(),
            "ZERO-GAP RELIEF: Launching DRONE-4".to_string(),
            "GEO-C2 LEASE HANDOFF: BASE-ALPHA -> BASE-BRAVO".to_string(),
        ];
        let report = build_aar_report(
            "2026-12-31T23:55:00Z".into(),
            "base-alpha".into(),
            2,
            "CHACHA20-POLY1305".into(),
            "ED25519".into(),
            125,
            120,
            &[drone, track],
            &events,
        );
        assert_eq!(report.daa_events, 1);
        assert_eq!(report.relief_handoffs, 1);
        assert_eq!(report.security_events, 1);
        assert_eq!(report.drones.len(), 1);
        assert_eq!(report.tracks.len(), 1);

        let html = render_aar_html(&report);
        assert!(html.contains("After-Action &amp; FAA Part 108 Audit Report"));
        assert!(html.contains("drone-1 + drone-4"));
    }
}
