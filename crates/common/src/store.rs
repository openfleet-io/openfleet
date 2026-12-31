use std::collections::HashMap;

use fleet_proto::Entity;

use crate::hlc::HlcTimestamp;

/// Partition-tolerant Last-Write-Wins (LWW) CRDT Entity-Component store.
#[derive(Debug, Default, Clone)]
pub struct EntityStore {
    entities: HashMap<String, Entity>,
}

impl EntityStore {
    pub fn new() -> Self {
        Self::default()
    }

    /// Merges an incoming Entity update using HLC + origin_node_id ordering.
    /// Returns true if the incoming update advanced local state.
    pub fn merge(&mut self, incoming: Entity) -> bool {
        let incoming_ts = entity_ts(&incoming);
        match self.entities.get_mut(&incoming.id) {
            None => {
                self.entities.insert(incoming.id.clone(), incoming);
                true
            }
            Some(existing) => {
                let existing_ts = entity_ts(existing);
                if incoming_ts > existing_ts {
                    existing.updated_hlc_ms = incoming.updated_hlc_ms;
                    existing.updated_hlc_counter = incoming.updated_hlc_counter;
                    existing.origin_node_id = incoming.origin_node_id;
                    if incoming.expires_at_ms > 0 {
                        existing.expires_at_ms = incoming.expires_at_ms;
                    }
                    // Component-level merge: preserve existing components when incoming omits them.
                    if incoming.pose.is_some() {
                        existing.pose = incoming.pose;
                    }
                    if incoming.kinematics.is_some() {
                        existing.kinematics = incoming.kinematics;
                    }
                    if incoming.capability.is_some() {
                        existing.capability = incoming.capability;
                    }
                    if incoming.power.is_some() {
                        existing.power = incoming.power;
                    }
                    if incoming.flight_status.is_some() {
                        existing.flight_status = incoming.flight_status;
                    }
                    if incoming.comms.is_some() {
                        existing.comms = incoming.comms;
                    }
                    if incoming.sensor_footprint.is_some() {
                        existing.sensor_footprint = incoming.sensor_footprint;
                    }
                    if incoming.track.is_some() {
                        existing.track = incoming.track;
                    }
                    if incoming.mission_task.is_some() {
                        existing.mission_task = incoming.mission_task;
                    }
                    if incoming.authority_lease.is_some() {
                        existing.authority_lease = incoming.authority_lease;
                    }
                    if incoming.air_traffic.is_some() {
                        existing.air_traffic = incoming.air_traffic;
                    }
                    if incoming.charging_dock.is_some() {
                        existing.charging_dock = incoming.charging_dock;
                    }
                    if incoming.geo_shape.is_some() {
                        existing.geo_shape = incoming.geo_shape;
                    }
                    if incoming.task_catalog.is_some() {
                        existing.task_catalog = incoming.task_catalog;
                    }
                    if incoming.task_status.is_some() {
                        existing.task_status = incoming.task_status;
                    }
                    if incoming.provenance.is_some() {
                        existing.provenance = incoming.provenance;
                    }
                    true
                } else {
                    false
                }
            }
        }
    }

    pub fn get(&self, id: &str) -> Option<&Entity> {
        self.entities.get(id)
    }

    pub fn all(&self) -> Vec<&Entity> {
        self.entities.values().collect()
    }

    pub fn len(&self) -> usize {
        self.entities.len()
    }

    pub fn is_empty(&self) -> bool {
        self.entities.is_empty()
    }

    /// Removes entities whose non-zero `expires_at_ms` TTL has passed (`expires_at_ms <= now_ms`).
    /// Returns the number of expired records pruned.
    pub fn prune_expired(&mut self, now_ms: u64) -> usize {
        let before = self.entities.len();
        self.entities
            .retain(|_, e| e.expires_at_ms == 0 || e.expires_at_ms > now_ms);
        before - self.entities.len()
    }
}

fn entity_ts(e: &Entity) -> HlcTimestamp {
    HlcTimestamp {
        wall_ms: e.updated_hlc_ms,
        counter: e.updated_hlc_counter,
        node_id: e.origin_node_id.clone(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use fleet_proto::{FlightMode, FlightStatus, Pose};

    #[test]
    fn crdt_merge_ignores_stale_and_merges_partial_components() {
        let mut store = EntityStore::new();

        let e1 = Entity {
            id: "drone-1".into(),
            updated_hlc_ms: 1000,
            updated_hlc_counter: 0,
            origin_node_id: "drone-1".into(),
            pose: Some(Pose::default()),
            ..Default::default()
        };
        assert!(store.merge(e1));

        // Stale update is ignored.
        let stale = Entity {
            id: "drone-1".into(),
            updated_hlc_ms: 900,
            updated_hlc_counter: 0,
            origin_node_id: "drone-1".into(),
            ..Default::default()
        };
        assert!(!store.merge(stale));

        // Newer partial update preserves existing Pose while adding FlightStatus.
        let newer = Entity {
            id: "drone-1".into(),
            updated_hlc_ms: 1100,
            updated_hlc_counter: 0,
            origin_node_id: "drone-1".into(),
            flight_status: Some(FlightStatus {
                mode: FlightMode::EnRoute as i32,
                armed: true,
                geofence_ok: true,
                remote_id_ok: true,
                status_note: "ok".into(),
            }),
            ..Default::default()
        };
        assert!(store.merge(newer));

        let merged = store.get("drone-1").unwrap();
        assert!(merged.pose.is_some());
        assert!(merged.flight_status.is_some());
    }

    #[test]
    fn crdt_merges_lattice_components_and_prunes_expired_entities() {
        let mut store = EntityStore::new();
        let nfz = Entity {
            id: "nfz-1".into(),
            updated_hlc_ms: 2000,
            origin_node_id: "base-alpha".into(),
            expires_at_ms: 5000,
            geo_shape: Some(fleet_proto::GeoShape {
                kind: fleet_proto::GeoShapeKind::KeepOut as i32,
                label: "Helipad".into(),
                ..Default::default()
            }),
            ..Default::default()
        };
        assert!(store.merge(nfz));

        // Partial update adding provenance preserves GeoShape.
        let prov_only = Entity {
            id: "nfz-1".into(),
            updated_hlc_ms: 2100,
            origin_node_id: "base-alpha".into(),
            provenance: Some(fleet_proto::Provenance {
                source_sensor: "utm-feed".into(),
                observed_at_ms: 2100,
                contributing_ids: vec!["utm-feed".into()],
            }),
            ..Default::default()
        };
        assert!(store.merge(prov_only));
        let stored = store.get("nfz-1").unwrap();
        assert!(stored.geo_shape.is_some());
        assert!(stored.provenance.is_some());
        assert_eq!(stored.expires_at_ms, 5000);

        // Not expired yet at t=4999, pruned at t=5000.
        assert_eq!(store.prune_expired(4999), 0);
        assert_eq!(store.prune_expired(5000), 1);
        assert!(store.is_empty());
    }
}
