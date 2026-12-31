pub const ENTITY_PREFIX: &str = "fleet/v1/entities";
pub const CMD_PREFIX: &str = "fleet/v1/cmd";

pub fn entity_topic(entity_id: &str) -> String {
    format!("{ENTITY_PREFIX}/{entity_id}")
}

pub fn all_entities_selector() -> &'static str {
    "fleet/v1/entities/**"
}

pub fn command_topic(drone_id: &str) -> String {
    format!("{CMD_PREFIX}/{drone_id}")
}
