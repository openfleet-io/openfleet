export interface Wgs84Position {
  lat_deg: number;
  lon_deg: number;
  alt_amsl_m: number;
  alt_rel_m: number;
}

export interface LocalEnuPosition {
  east_m: number;
  north_m: number;
  up_m: number;
}

export interface Pose {
  global?: Wgs84Position;
  local_enu?: LocalEnuPosition;
  heading_deg: number;
  position_std_m: number;
  nav_source: number;
}

export interface Kinematics {
  vx_east_mps: number;
  vy_north_mps: number;
  vz_up_mps: number;
  groundspeed_mps: number;
  wind_east_mps: number;
  wind_north_mps: number;
}

export interface PowerState {
  remaining_wh: number;
  battery_pct: number;
  voltage_v: number;
  current_a: number;
  temperature_c: number;
  required_rtb_wh: number;
  time_to_rtb_s: number;
  power_mode: number;
}

export interface FlightStatus {
  mode: number;
  armed: boolean;
  geofence_ok: boolean;
  remote_id_ok: boolean;
  status_note: string;
}

export interface SensorFootprint {
  ground_corners: Wgs84Position[];
}

export interface Track {
  classification: string;
  confidence: number;
  assigned_drone_id: string;
}

export interface MissionTask {
  mission_id: string;
  kind: number;
  waypoints: Wgs84Position[];
  assigned_altitude_m: number;
  progress_pct: number;
}

export interface CommsLink {
  bearer: number;
  rtt_ms: number;
  packet_loss_pct: number;
  tx_power_dbm: number;
  connected_peers: number;
}

export interface AirTraffic {
  icao_hex: string;
  callsign: string;
  source: string;
}

export interface GeoShape {
  kind: number;
  label: string;
  polygon: Wgs84Position[];
  min_alt_m: number;
  max_alt_m: number;
}

export interface TaskCatalog {
  supported_kinds: number[];
}

export interface TaskStatus {
  task_id: string;
  kind: number;
  state: number;
  progress_pct: number;
  detail: string;
}

export interface Provenance {
  source_sensor: string;
  observed_at_ms: number;
  contributing_ids: string[];
}

export interface Entity {
  id: string;
  updated_hlc_ms: number;
  origin_node_id: string;
  pose?: Pose;
  kinematics?: Kinematics;
  capability?: Record<string, unknown>;
  power?: PowerState;
  flight_status?: FlightStatus;
  comms?: CommsLink;
  sensor_footprint?: SensorFootprint;
  track?: Track;
  mission_task?: MissionTask;
  air_traffic?: AirTraffic;
  geo_shape?: GeoShape;
  task_catalog?: TaskCatalog;
  task_status?: TaskStatus;
  provenance?: Provenance;
}

export interface MissionAreaDto {
  mission_id: string;
  kind: string;
  polygon: [number, number][];
}

export interface ChaosConfig {
  cellular_enabled: boolean;
  gps_jamming_enabled?: boolean;
  rf_range_m: number;
  altitude_range_gain_per_m: number;
  cellular_dead_zones: [number, number][][];
  killed_drones: string[];
}

export interface MeshEdge {
  from_id: string;
  to_id: string;
  from_pos: [number, number, number];
  to_pos: [number, number, number];
  kind: string;
}

export interface NodeConnectivity {
  drone_id: string;
  bearer: number;
  can_reach_base: boolean;
  hop_count: number;
  rtt_ms: number;
  connected_peers: string[];
}

export interface MeshTopology {
  edges: MeshEdge[];
  nodes: Record<string, NodeConnectivity>;
}

export interface SecurityStatusDto {
  cipher: string;
  signature: string;
  replay_guard: boolean;
  revoked_drones: string[];
}

export interface StationPresence {
  station_id: string;
  label: string;
  role: string; // "PRIMARY" | "OBSERVER"
  lease_epoch: number;
  pos_wgs: [number, number, number];
  pos_enu: [number, number, number];
  rf_range_m: number;
  last_seen_ms: number;
}

export interface StateSnapshot {
  base_id: string;
  local_station_id?: string;
  observer_mode?: boolean;
  lease_epoch: number;
  origin: [number, number];
  active_scenario?: string;
  stations?: StationPresence[];
  entities: Entity[];
  active_mission?: MissionAreaDto | null;
  chaos?: ChaosConfig;
  topology?: MeshTopology;
  events?: string[];
  security?: SecurityStatusDto;
  thumbnails?: Record<string, number>;
}

export const FLIGHT_MODE_LABELS: Record<number, string> = {
  0: 'UNKNOWN',
  1: 'DISARMED',
  2: 'IDLE',
  3: 'TAKEOFF',
  4: 'EN_ROUTE',
  5: 'SEARCH',
  6: 'PATROL',
  7: 'TRACK_LOITER',
  8: 'COMMS_RELAY',
  9: 'POP_UP_SYNC',
  10: 'PERCH_STARE',
  11: 'RTB',
  12: 'LAND',
  13: 'EMERGENCY',
};

export const POWER_MODE_LABELS: Record<number, string> = {
  1: 'NORMAL',
  2: 'TRANSIT_LOW',
  3: 'SEARCH_ADAPT',
  4: 'ACTIVE_TRACK',
  5: 'PERCH_0W',
};

export const BEARER_LABELS: Record<number, string> = {
  1: 'LTE 4G/5G',
  2: 'STARLINK',
  3: 'RF MESH',
  4: 'RELAY HOP',
  5: 'OFFLINE',
  6: 'LOCAL SIM',
};

export const NAV_SOURCE_LABELS: Record<number, string> = {
  1: 'RTK',
  2: 'GPS',
  3: 'VIO',
  4: 'TRN',
  5: 'DR',
  6: 'GPS',
};

export const TASK_STATE_LABELS: Record<number, string> = {
  0: 'IDLE',
  1: 'CREATED',
  2: 'SENT',
  3: 'ACCEPTED',
  4: 'EXECUTING',
  5: 'SUCCEEDED',
  6: 'FAILED',
  7: 'CANCELLED',
};

export const VEHICLE_KIND_LABELS: Record<number, string> = {
  1: 'QUAD',
  2: 'VTOL',
  3: 'FW',
  4: 'UGV',
  5: 'USV',
};
