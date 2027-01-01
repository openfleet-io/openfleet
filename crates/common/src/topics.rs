pub const ENTITY_PREFIX: &str = "fleet/v1/entities";
pub const CMD_PREFIX: &str = "fleet/v1/cmd";
pub const STATION_PREFIX: &str = "fleet/v1/stations";
pub const LEASE_TOPIC: &str = "fleet/v1/authority/lease";

pub fn entity_topic(entity_id: &str) -> String {
    format!("{ENTITY_PREFIX}/{entity_id}")
}

pub fn all_entities_selector() -> &'static str {
    "fleet/v1/entities/**"
}

pub fn command_topic(drone_id: &str) -> String {
    format!("{CMD_PREFIX}/{drone_id}")
}

pub fn station_topic(station_id: &str) -> String {
    format!("{STATION_PREFIX}/{station_id}")
}

pub fn all_stations_selector() -> &'static str {
    "fleet/v1/stations/**"
}
