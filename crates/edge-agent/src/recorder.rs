use std::collections::BTreeMap;
use std::fs::{self, File};
use std::io::BufWriter;
use std::path::Path;
use std::time::{SystemTime, UNIX_EPOCH};

use anyhow::Result;
use fleet_proto::Entity;
use mcap::records::MessageHeader;
use mcap::Writer;
use prost::Message;

/// Black-box MCAP flight recorder writing Protobuf Entity frames (Foxglove Studio compatible).
pub struct McapRecorder {
    writer: Writer<BufWriter<File>>,
    channel_id: u16,
    sequence: u32,
}

impl McapRecorder {
    pub fn create(path: impl AsRef<Path>) -> Result<Self> {
        let path = path.as_ref();
        if let Some(parent) = path.parent() {
            fs::create_dir_all(parent)?;
        }
        let file = File::create(path)?;
        let mut writer = Writer::new(BufWriter::new(file))?;

        let schema_id = writer.add_schema("fleet.v1.Entity", "protobuf", b"")?;
        let channel_id = writer.add_channel(
            schema_id,
            "/fleet/v1/entities",
            "protobuf",
            &BTreeMap::new(),
        )?;

        Ok(Self {
            writer,
            channel_id,
            sequence: 0,
        })
    }

    pub fn record_entity(&mut self, entity: &Entity) -> Result<()> {
        let now_ns = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap_or_default()
            .as_nanos() as u64;
        let payload = entity.encode_to_vec();
        self.sequence = self.sequence.wrapping_add(1);

        let header = MessageHeader {
            channel_id: self.channel_id,
            sequence: self.sequence,
            log_time: now_ns,
            publish_time: now_ns,
        };
        self.writer.write_to_known_channel(&header, &payload)?;
        Ok(())
    }

    pub fn count(&self) -> u32 {
        self.sequence
    }

    pub fn finish(mut self) -> Result<u32> {
        self.writer.finish()?;
        Ok(self.sequence)
    }

    /// Reads all recorded `(log_time_ns, Entity)` frames back from a finished MCAP file
    /// for deterministic Mission Replay and After-Action Report (AAR) analysis.
    pub fn read_entities(path: impl AsRef<Path>) -> Result<Vec<(u64, Entity)>> {
        let bytes = fs::read(path)?;
        let mut out = Vec::new();
        for msg in mcap::MessageStream::new(&bytes)? {
            let msg = msg?;
            if msg.channel.topic == "/fleet/v1/entities" {
                if let Ok(ent) = Entity::decode(msg.data.as_ref()) {
                    out.push((msg.log_time, ent));
                }
            }
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use fleet_proto::{Pose, Wgs84Position};

    #[test]
    fn mcap_recorder_roundtrips_entities_for_replay() {
        let path = std::env::temp_dir().join(format!(
            "openfleet_mcap_roundtrip_{}.mcap",
            std::process::id()
        ));
        let _ = fs::remove_file(&path);

        let mut rec = McapRecorder::create(&path).expect("create mcap");
        for i in 1..=3 {
            let ent = Entity {
                id: format!("drone-{i}"),
                updated_hlc_ms: 1_798_760_000_000 + i * 1000,
                origin_node_id: format!("drone-{i}"),
                pose: Some(Pose {
                    global: Some(Wgs84Position {
                        lat_deg: 37.4275 + i as f64 * 0.0001,
                        lon_deg: -122.1697,
                        alt_amsl_m: 65.0,
                        alt_rel_m: 35.0,
                    }),
                    ..Default::default()
                }),
                ..Default::default()
            };
            rec.record_entity(&ent).expect("record entity");
        }
        assert_eq!(rec.finish().expect("finish mcap"), 3);

        let frames = McapRecorder::read_entities(&path).expect("read mcap");
        assert_eq!(frames.len(), 3);
        assert_eq!(frames[0].1.id, "drone-1");
        assert_eq!(frames[2].1.id, "drone-3");
        let _ = fs::remove_file(&path);
    }
}
