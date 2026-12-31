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
}
