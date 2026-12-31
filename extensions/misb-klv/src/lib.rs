//! Zero-dependency **MISB ST 0601.19** (UAS Datalink Local Set) binary KLV metadata encoder.
//!
//! Translates live [`fleet_proto::Entity`] aircraft telemetry (`Pose`, `VehicleCapability`,
//! `SensorFootprint`) into standards-compliant KLV packets suitable for NATO STANAG 4609
//! MPEG-TS streams, ATAK full-motion video overlays, and DoD/public-safety ISR exploitation tools.

use fleet_proto::Entity;

/// Official 16-byte SMPTE Universal Label (UL) key for MISB ST 0601 UAS Datalink Local Set.
pub const MISB_0601_UNIVERSAL_KEY: [u8; 16] = [
    0x06, 0x0E, 0x2B, 0x34, 0x02, 0x0B, 0x01, 0x01, 0x0E, 0x01, 0x03, 0x01, 0x01, 0x00, 0x00, 0x00,
];

/// MISB ST 0601 Local Set version number implemented by this encoder.
pub const MISB_0601_VERSION: u8 = 19;

/// Decoded summary of a generated MISB ST 0601 KLV packet for inspection / JSON APIs.
#[derive(Debug, Clone)]
pub struct MisbKlvPacket {
    pub bytes: Vec<u8>,
    pub timestamp_us: u64,
    pub sensor_lat_deg: f64,
    pub sensor_lon_deg: f64,
    pub sensor_alt_m: f64,
    pub platform_heading_deg: f64,
    pub frame_center_lat_deg: Option<f64>,
    pub frame_center_lon_deg: Option<f64>,
    pub checksum: u16,
}

/// Computes the exact MISB ST 0601 16-bit running Block Check Character (BCC-16) checksum.
pub fn misb_bcc16(data: &[u8]) -> u16 {
    let mut bcc: u16 = 0;
    for (i, &byte) in data.iter().enumerate() {
        let shift = 8 * ((i + 1) % 2);
        bcc = bcc.wrapping_add((byte as u16) << shift);
    }
    bcc
}

fn push_ber_length(out: &mut Vec<u8>, len: usize) {
    if len < 128 {
        out.push(len as u8);
    } else if len <= 0xFF {
        out.push(0x81);
        out.push(len as u8);
    } else {
        out.push(0x82);
        out.extend_from_slice(&(len as u16).to_be_bytes());
    }
}

fn push_tag(out: &mut Vec<u8>, tag: u8, value: &[u8]) {
    out.push(tag);
    push_ber_length(out, value.len());
    out.extend_from_slice(value);
}

/// Maps `[-90.0, +90.0]` degrees to MISB ST 0601 signed 32-bit latitude (`-(2^31-1)..(2^31-1)`).
fn encode_lat_i32(lat_deg: f64) -> [u8; 4] {
    let clamped = lat_deg.clamp(-90.0, 90.0);
    let max_i32 = (i32::MAX as f64) / 90.0;
    ((clamped * max_i32).round() as i32).to_be_bytes()
}

/// Maps `[-180.0, +180.0]` degrees to MISB ST 0601 signed 32-bit longitude (`-(2^31-1)..(2^31-1)`).
fn encode_lon_i32(lon_deg: f64) -> [u8; 4] {
    let clamped = lon_deg.clamp(-180.0, 180.0);
    let max_i32 = (i32::MAX as f64) / 180.0;
    ((clamped * max_i32).round() as i32).to_be_bytes()
}

/// Maps `[-900.0, +19000.0]` meters to MISB ST 0601 unsigned 16-bit Sensor True Altitude.
fn encode_alt_u16(alt_m: f64) -> [u8; 2] {
    let norm = ((alt_m.clamp(-900.0, 19_000.0) + 900.0) / 19_900.0) * (u16::MAX as f64);
    (norm.round() as u16).to_be_bytes()
}

/// Maps `[0.0, 360.0]` degrees to MISB ST 0601 unsigned 16-bit heading angle.
fn encode_heading_u16(deg: f64) -> [u8; 2] {
    let wrapped = deg.rem_euclid(360.0);
    let val = (wrapped / 360.0) * (u16::MAX as f64);
    (val.round() as u16).to_be_bytes()
}

/// Maps `[0.0, 180.0]` degrees to MISB ST 0601 unsigned 16-bit Sensor FOV.
fn encode_fov_u16(deg: f64) -> [u8; 2] {
    let clamped = deg.clamp(0.0, 180.0);
    let val = (clamped / 180.0) * (u16::MAX as f64);
    (val.round() as u16).to_be_bytes()
}

/// Encodes an OpenFleet aircraft [`Entity`] into a spec-compliant MISB ST 0601.19 KLV packet.
///
/// Returns `None` if the entity does not contain a global WGS84 `Pose`.
pub fn entity_to_misb_klv(
    entity: &Entity,
    mission_id: &str,
    now_unix_us: u64,
) -> Option<MisbKlvPacket> {
    let pose = entity.pose.as_ref()?;
    let global = pose.global.as_ref()?;

    let mut payload = Vec::with_capacity(96);

    // Tag 2: Precision Time Stamp (uint64 microseconds since 1970-01-01T00:00:00Z).
    push_tag(&mut payload, 2, &now_unix_us.to_be_bytes());
    // Tag 3: Mission ID (UTF-8).
    if !mission_id.is_empty() {
        push_tag(&mut payload, 3, mission_id.as_bytes());
    }
    // Tag 5: Platform Heading Angle (0..360 deg).
    push_tag(&mut payload, 5, &encode_heading_u16(pose.heading_deg));
    // Tag 10: Platform Designation.
    push_tag(&mut payload, 10, entity.id.as_bytes());
    // Tag 13, 14, 15: Sensor Latitude, Longitude, True Altitude (AMSL).
    push_tag(&mut payload, 13, &encode_lat_i32(global.lat_deg));
    push_tag(&mut payload, 14, &encode_lon_i32(global.lon_deg));
    push_tag(&mut payload, 15, &encode_alt_u16(global.alt_amsl_m));

    // Tag 16, 17: Sensor Horizontal & Vertical FOV.
    if let Some(cap) = entity.capability.as_ref() {
        push_tag(&mut payload, 16, &encode_fov_u16(cap.sensor_hfov_deg));
        push_tag(&mut payload, 17, &encode_fov_u16(cap.sensor_vfov_deg));
    }

    // Tag 23, 24: Frame Center Latitude & Longitude (from projected SensorFootprint centroid).
    let (frame_center_lat_deg, frame_center_lon_deg) = entity
        .sensor_footprint
        .as_ref()
        .filter(|fp| !fp.ground_corners.is_empty())
        .map(|fp| {
            let n = fp.ground_corners.len() as f64;
            let lat = fp.ground_corners.iter().map(|c| c.lat_deg).sum::<f64>() / n;
            let lon = fp.ground_corners.iter().map(|c| c.lon_deg).sum::<f64>() / n;
            (Some(lat), Some(lon))
        })
        .unwrap_or((None, None));
    if let (Some(fc_lat), Some(fc_lon)) = (frame_center_lat_deg, frame_center_lon_deg) {
        push_tag(&mut payload, 23, &encode_lat_i32(fc_lat));
        push_tag(&mut payload, 24, &encode_lon_i32(fc_lon));
    }

    // Tag 65: UAS Datalink Local Set Version Number.
    push_tag(&mut payload, 65, &[MISB_0601_VERSION]);

    // Total Local Set length includes the trailing 4-byte Tag 1 Checksum TLV (0x01 0x02 hi lo).
    let total_value_len = payload.len() + 4;
    let mut packet = Vec::with_capacity(16 + 3 + total_value_len);
    packet.extend_from_slice(&MISB_0601_UNIVERSAL_KEY);
    push_ber_length(&mut packet, total_value_len);
    packet.extend_from_slice(&payload);

    // Append Tag 1 header (tag=0x01, len=0x02), compute BCC-16 over everything so far, then append checksum.
    packet.push(1);
    packet.push(2);
    let checksum = misb_bcc16(&packet);
    packet.extend_from_slice(&checksum.to_be_bytes());

    Some(MisbKlvPacket {
        bytes: packet,
        timestamp_us: now_unix_us,
        sensor_lat_deg: global.lat_deg,
        sensor_lon_deg: global.lon_deg,
        sensor_alt_m: global.alt_amsl_m,
        platform_heading_deg: pose.heading_deg.rem_euclid(360.0),
        frame_center_lat_deg,
        frame_center_lon_deg,
        checksum,
    })
}

/// Verifies a MISB ST 0601 packet's 16-byte Universal Key and trailing Tag 1 BCC-16 checksum.
pub fn verify_misb_klv_checksum(packet: &[u8]) -> bool {
    if packet.len() < 22 || !packet.starts_with(&MISB_0601_UNIVERSAL_KEY) {
        return false;
    }
    let body_len = packet.len() - 2;
    if packet[body_len - 2] != 1 || packet[body_len - 1] != 2 {
        return false;
    }
    let expected = misb_bcc16(&packet[..body_len]);
    let actual = u16::from_be_bytes([packet[body_len], packet[body_len + 1]]);
    expected == actual
}

#[cfg(test)]
mod tests {
    use super::*;
    use fleet_proto::{Pose, SensorFootprint, VehicleCapability, Wgs84Position};

    #[test]
    fn encodes_and_verifies_spec_compliant_misb_0601_klv_packet() {
        let drone = Entity {
            id: "drone-1".into(),
            pose: Some(Pose {
                global: Some(Wgs84Position {
                    lat_deg: 37.4275,
                    lon_deg: -122.1697,
                    alt_amsl_m: 72.5,
                    alt_rel_m: 42.5,
                }),
                heading_deg: 135.0,
                ..Default::default()
            }),
            capability: Some(VehicleCapability {
                sensor_hfov_deg: 72.0,
                sensor_vfov_deg: 45.0,
                ..Default::default()
            }),
            sensor_footprint: Some(SensorFootprint {
                ground_corners: vec![
                    Wgs84Position {
                        lat_deg: 37.4277,
                        lon_deg: -122.1695,
                        alt_amsl_m: 30.0,
                        alt_rel_m: 0.0,
                    },
                    Wgs84Position {
                        lat_deg: 37.4279,
                        lon_deg: -122.1693,
                        alt_amsl_m: 30.0,
                        alt_rel_m: 0.0,
                    },
                ],
            }),
            ..Default::default()
        };

        let pkt = entity_to_misb_klv(&drone, "openfleet-isr", 1_767_200_000_000_000)
            .expect("encoded MISB KLV");
        assert!(pkt.bytes.starts_with(&MISB_0601_UNIVERSAL_KEY));
        assert!(verify_misb_klv_checksum(&pkt.bytes));
        assert!(pkt.frame_center_lat_deg.is_some());

        // Single-bit corruption must fail BCC-16 verification.
        let mut tampered = pkt.bytes.clone();
        tampered[20] ^= 0x01;
        assert!(!verify_misb_klv_checksum(&tampered));
    }
}
