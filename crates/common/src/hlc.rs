use std::time::{SystemTime, UNIX_EPOCH};

/// Hybrid Logical Clock timestamp for total ordering across disconnected nodes.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord)]
pub struct HlcTimestamp {
    pub wall_ms: u64,
    pub counter: u32,
    pub node_id: String,
}

#[derive(Debug, Clone)]
pub struct Hlc {
    node_id: String,
    last_wall_ms: u64,
    counter: u32,
}

impl Hlc {
    pub fn new(node_id: impl Into<String>) -> Self {
        Self {
            node_id: node_id.into(),
            last_wall_ms: now_unix_ms(),
            counter: 0,
        }
    }

    pub fn tick(&mut self) -> HlcTimestamp {
        let phys = now_unix_ms();
        if phys > self.last_wall_ms {
            self.last_wall_ms = phys;
            self.counter = 0;
        } else {
            self.counter = self.counter.saturating_add(1);
        }
        HlcTimestamp {
            wall_ms: self.last_wall_ms,
            counter: self.counter,
            node_id: self.node_id.clone(),
        }
    }

    pub fn observe(&mut self, remote_wall_ms: u64, remote_counter: u32) -> HlcTimestamp {
        let phys = now_unix_ms();
        let max_wall = phys.max(self.last_wall_ms).max(remote_wall_ms);
        if max_wall == self.last_wall_ms && max_wall == remote_wall_ms {
            self.counter = self.counter.max(remote_counter).saturating_add(1);
        } else if max_wall == self.last_wall_ms {
            self.counter = self.counter.saturating_add(1);
        } else if max_wall == remote_wall_ms {
            self.counter = remote_counter.saturating_add(1);
        } else {
            self.counter = 0;
        }
        self.last_wall_ms = max_wall;
        HlcTimestamp {
            wall_ms: self.last_wall_ms,
            counter: self.counter,
            node_id: self.node_id.clone(),
        }
    }
}

pub fn now_unix_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_millis() as u64
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hlc_ticks_monotonically_and_advances_past_future_remote() {
        let mut hlc = Hlc::new("drone-1");
        let t1 = hlc.tick();
        let t2 = hlc.tick();
        assert!(t2 > t1);

        let future_wall = t2.wall_ms + 60_000;
        let t3 = hlc.observe(future_wall, 5);
        assert_eq!(t3.wall_ms, future_wall);
        assert_eq!(t3.counter, 6);
        assert!(t3 > t2);
    }
}
