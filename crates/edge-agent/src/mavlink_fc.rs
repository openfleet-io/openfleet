use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, RwLock};
use std::time::{Duration, Instant};

use anyhow::Result;
use async_trait::async_trait;
use fleet_common::geo::{enu_distance_3d_m, GeoOrigin};
use fleet_mock_sim::DroneTelemetry;
use fleet_proto::{
    CommsLink, FlightMode, FlightStatus, Kinematics, LinkBearer, LocalEnuPosition, NavSource, Pose,
    PowerMode, PowerState, VehicleCapability, VehicleKind, Wgs84Position,
};
use mavlink::dialects::common::{
    MavAutopilot, MavCmd, MavFrame, MavLandedState, MavMessage, MavModeFlag, MavResult, MavState,
    MavType, PositionTargetTypemask, COMMAND_LONG_DATA, HEARTBEAT_DATA,
    SET_POSITION_TARGET_LOCAL_NED_DATA,
};
use mavlink::{MavConnection, MavHeader};
use tracing::{debug, info, warn};

use crate::flight_controller::FlightController;

/// PX4 custom main mode ID for OFFBOARD control (PX4 `px4_custom_mode.h`: `PX4_CUSTOM_MAIN_MODE_OFFBOARD = 6`).
const PX4_MAIN_MODE_OFFBOARD: f32 = 6.0;
/// ArduCopter custom mode IDs (`COPTER_MODE_GUIDED = 4`, `COPTER_MODE_LAND = 9`).
const ARDUCOPTER_MODE_GUIDED: u32 = 4;
const ARDUCOPTER_MODE_LAND: u32 = 9;
/// ArduPlane / QuadPlane custom mode IDs (`PLANE_MODE_GUIDED = 15`, `PLANE_MODE_RTL = 11`, `PLANE_MODE_QLAND = 20`).
const ARDUPLANE_MODE_GUIDED: u32 = 15;
const ARDUPLANE_MODE_RTL: u32 = 11;
const ARDUPLANE_MODE_QLAND: u32 = 20;
/// ArduRover / ArduBoat custom mode IDs (`ROVER_MODE_GUIDED = 15`, `ROVER_MODE_HOLD = 4`).
const ARDUROVER_MODE_GUIDED: u32 = 15;
const ARDUROVER_MODE_HOLD: u32 = 4;

/// Maps MAVLink `HEARTBEAT.mavtype` into OpenFleet's composable `VehicleKind`.
pub fn vehicle_kind_from_mav_type(mavtype: MavType) -> VehicleKind {
    match mavtype {
        MavType::MAV_TYPE_FIXED_WING => VehicleKind::FixedWing,
        MavType::MAV_TYPE_GROUND_ROVER => VehicleKind::Ground,
        MavType::MAV_TYPE_SURFACE_BOAT => VehicleKind::Maritime,
        MavType::MAV_TYPE_VTOL_TAILSITTER_DUOROTOR
        | MavType::MAV_TYPE_VTOL_TAILSITTER_QUADROTOR
        | MavType::MAV_TYPE_VTOL_TILTROTOR
        | MavType::MAV_TYPE_VTOL_FIXEDROTOR
        | MavType::MAV_TYPE_VTOL_TAILSITTER
        | MavType::MAV_TYPE_VTOL_TILTWING => VehicleKind::Vtol,
        _ => VehicleKind::Multirotor,
    }
}

/// Returns the firmware-accurate ArduPilot `GUIDED` custom mode ID for each vehicle class.
pub fn ardupilot_guided_mode_id(kind: VehicleKind) -> u32 {
    match kind {
        VehicleKind::FixedWing | VehicleKind::Vtol => ARDUPLANE_MODE_GUIDED,
        VehicleKind::Ground | VehicleKind::Maritime => ARDUROVER_MODE_GUIDED,
        _ => ARDUCOPTER_MODE_GUIDED,
    }
}

/// Returns the firmware-accurate ArduPilot stop/land custom mode ID for each vehicle class.
pub fn ardupilot_stop_or_land_mode_id(kind: VehicleKind) -> u32 {
    match kind {
        VehicleKind::Vtol => ARDUPLANE_MODE_QLAND,
        VehicleKind::FixedWing => ARDUPLANE_MODE_RTL,
        VehicleKind::Ground | VehicleKind::Maritime => ARDUROVER_MODE_HOLD,
        _ => ARDUCOPTER_MODE_LAND,
    }
}

/// Target flight-controller autopilot firmware dialect.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AutopilotStack {
    /// Detect automatically from incoming MAVLink `HEARTBEAT.autopilot` (defaults to PX4 until seen).
    Auto,
    /// PX4 Autopilot (requires setpoint pre-streaming before `OFFBOARD` mode switch).
    Px4,
    /// ArduPilot / ArduCopter (uses `GUIDED` mode + `MAV_CMD_NAV_TAKEOFF` + local NED setpoints).
    ArduPilot,
}

impl AutopilotStack {
    /// Parses a CLI flag value (`auto`, `px4`, `ardupilot`).
    pub fn parse_name(s: &str) -> Result<Self> {
        match s.trim().to_ascii_lowercase().as_str() {
            "auto" => Ok(Self::Auto),
            "px4" => Ok(Self::Px4),
            "ardupilot" | "arducopter" | "apm" => Ok(Self::ArduPilot),
            other => {
                anyhow::bail!("unsupported autopilot stack '{other}' (use auto, px4, or ardupilot)")
            }
        }
    }
}

/// Configuration for connecting `MavlinkController` to PX4 SITL, ArduPilot SITL, or real Pixhawk hardware.
#[derive(Debug, Clone)]
pub struct MavlinkConfig {
    /// MAVLink connection URL, e.g. `udpin:0.0.0.0:14540`, `udpout:127.0.0.1:14540`,
    /// `tcpout:127.0.0.1:5760`, or `serial:/dev/ttyAMA0:921600`.
    pub endpoint: String,
    pub origin: GeoOrigin,
    pub autopilot: AutopilotStack,
    pub target_system: u8,
    pub target_component: u8,
    pub battery_capacity_wh: f64,
    pub cruise_speed_mps: f64,
}

impl MavlinkConfig {
    pub fn px4_sitl_default(endpoint: impl Into<String>) -> Self {
        Self {
            endpoint: endpoint.into(),
            origin: GeoOrigin::new(37.4275, -122.1697, 30.0),
            autopilot: AutopilotStack::Auto,
            target_system: 1,
            target_component: 1,
            battery_capacity_wh: 110.0,
            cruise_speed_mps: 12.0,
        }
    }
}

#[derive(Debug, Clone)]
struct MavTelemetryState {
    pos_enu: LocalEnuPosition,
    home_enu: LocalEnuPosition,
    home_known: bool,
    position_telemetry_seen: bool,
    global_override: Option<Wgs84Position>,
    vel_enu: (f64, f64, f64),
    heading_deg: f64,
    armed: bool,
    detected_autopilot: Option<AutopilotStack>,
    detected_vehicle_kind: VehicleKind,
    observed_sysid: Option<u8>,
    custom_mode: u32,
    landed_state: MavLandedState,
    last_ack: Option<(MavCmd, MavResult)>,
    voltage_v: f64,
    current_a: f64,
    battery_pct: f64,
    nav_source: NavSource,
    position_std_m: f64,
    last_heartbeat: Option<Instant>,
    mode: FlightMode,
    power_mode: PowerMode,
    active_target: Option<LocalEnuPosition>,
}

impl Default for MavTelemetryState {
    fn default() -> Self {
        Self {
            pos_enu: LocalEnuPosition {
                east_m: 0.0,
                north_m: 0.0,
                up_m: 0.0,
            },
            home_enu: LocalEnuPosition {
                east_m: 0.0,
                north_m: 0.0,
                up_m: 0.0,
            },
            home_known: false,
            position_telemetry_seen: false,
            global_override: None,
            vel_enu: (0.0, 0.0, 0.0),
            heading_deg: 0.0,
            armed: false,
            detected_autopilot: None,
            detected_vehicle_kind: VehicleKind::Multirotor,
            observed_sysid: None,
            custom_mode: 0,
            landed_state: MavLandedState::MAV_LANDED_STATE_UNDEFINED,
            last_ack: None,
            voltage_v: 24.8,
            current_a: 0.5,
            battery_pct: 100.0,
            nav_source: NavSource::GpsStd,
            position_std_m: 1.5,
            last_heartbeat: None,
            mode: FlightMode::Disarmed,
            power_mode: PowerMode::Normal,
            active_target: None,
        }
    }
}

/// Hardware-agnostic MAVLink v2 FlightController driver for PX4 and ArduPilot (SITL and real hardware).
///
/// Features:
/// - Automatic PX4 vs. ArduPilot detection from `HEARTBEAT.autopilot` and vehicle sysid discovery.
/// - Automatic ArduPilot `REQUEST_DATA_STREAM` (`MAV_DATA_STREAM_ALL` at 10 Hz) negotiation.
/// - Real PX4 `OFFBOARD` mode switching with setpoint pre-streaming before mode transition.
/// - Real ArduCopter `GUIDED` mode switching -> verified ARM -> `MAV_CMD_NAV_TAKEOFF`.
/// - Multi-drone `GeoOrigin` ENU <-> vehicle-local NED frame conversion, `HOME_POSITION`,
///   `COMMAND_ACK`, `STATUSTEXT`, and `EXTENDED_SYS_STATE` tracking.
pub struct MavlinkController {
    cfg: MavlinkConfig,
    conn: Arc<Box<dyn MavConnection<MavMessage> + Send + Sync>>,
    state: Arc<RwLock<MavTelemetryState>>,
    shutdown: Arc<AtomicBool>,
    seq: u8,
    offboard_requested: bool,
    last_stream_request: Option<Instant>,
}

impl Drop for MavlinkController {
    fn drop(&mut self) {
        self.shutdown.store(true, Ordering::Relaxed);
    }
}

impl MavlinkController {
    pub fn connect(cfg: MavlinkConfig) -> Result<Self> {
        let raw_conn = mavlink::connect::<MavMessage>(&cfg.endpoint).map_err(|e| {
            anyhow::anyhow!("failed to open MAVLink endpoint '{}': {e}", cfg.endpoint)
        })?;
        let conn: Arc<Box<dyn MavConnection<MavMessage> + Send + Sync>> =
            Arc::new(Box::new(raw_conn));
        let state = Arc::new(RwLock::new(MavTelemetryState::default()));
        let shutdown = Arc::new(AtomicBool::new(false));

        // Spawn dedicated blocking reader thread so MAVLink RX never stalls Tokio worker tasks.
        let rx_conn = Arc::clone(&conn);
        let rx_state = Arc::clone(&state);
        let rx_shutdown = Arc::clone(&shutdown);
        let origin = cfg.origin;
        let endpoint_label = cfg.endpoint.clone();
        std::thread::Builder::new()
            .name("mavlink-rx".into())
            .spawn(move || {
                info!(endpoint = %endpoint_label, "MAVLink v2 RX loop started");
                while !rx_shutdown.load(Ordering::Relaxed) {
                    match rx_conn.recv() {
                        Ok((hdr, msg)) => {
                            apply_mavlink_message(&rx_state, origin, hdr.system_id as u8, &msg)
                        }
                        Err(e) => {
                            if rx_shutdown.load(Ordering::Relaxed) {
                                break;
                            }
                            debug!(endpoint = %endpoint_label, err = %e, "MAVLink RX read error");
                            std::thread::sleep(Duration::from_millis(20));
                        }
                    }
                }
            })?;

        Ok(Self {
            cfg,
            conn,
            state,
            shutdown,
            seq: 0,
            offboard_requested: false,
            last_stream_request: None,
        })
    }

    /// Returns the effective MAVLink target system ID (prefers the live vehicle `HEARTBEAT` sender).
    fn target_system(&self) -> u8 {
        self.state
            .read()
            .ok()
            .and_then(|s| s.observed_sysid)
            .unwrap_or(self.cfg.target_system)
    }

    /// Requests standard MAVLink v2 telemetry streams via `MAV_CMD_SET_MESSAGE_INTERVAL`
    /// (required by ArduPilot on TELEM/TCP links where default stream rates may be 0).
    fn request_ardupilot_streams(&mut self) -> Result<()> {
        const STREAMS: &[(f32, f32)] = &[
            (32.0, 100_000.0),    // LOCAL_POSITION_NED @ 10 Hz
            (33.0, 100_000.0),    // GLOBAL_POSITION_INT @ 10 Hz
            (1.0, 500_000.0),     // SYS_STATUS @ 2 Hz
            (24.0, 500_000.0),    // GPS_RAW_INT @ 2 Hz
            (242.0, 2_000_000.0), // HOME_POSITION @ 0.5 Hz
            (245.0, 500_000.0),   // EXTENDED_SYS_STATE @ 2 Hz
        ];
        for &(msg_id, interval_us) in STREAMS {
            self.send_command_long(
                MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL,
                [msg_id, interval_us, 0.0, 0.0, 0.0, 0.0, 0.0],
            )?;
        }
        self.last_stream_request = Some(Instant::now());
        Ok(())
    }

    /// Returns the active resolved autopilot stack (`Px4` or `ArduPilot`).
    pub fn resolved_autopilot(&self) -> AutopilotStack {
        match self.cfg.autopilot {
            AutopilotStack::Auto => self
                .state
                .read()
                .ok()
                .and_then(|s| s.detected_autopilot)
                .unwrap_or(AutopilotStack::Px4),
            explicit => explicit,
        }
    }

    /// Returns the last `COMMAND_ACK` received from the autopilot, if any.
    pub fn last_command_ack(&self) -> Option<(MavCmd, MavResult)> {
        self.state.read().ok().and_then(|s| s.last_ack)
    }

    fn next_header(&mut self) -> MavHeader {
        let hdr = MavHeader {
            system_id: 245,    // Onboard companion computer system ID
            component_id: 191, // MAV_COMP_ID_ONBOARD_COMPUTER
            sequence: self.seq,
        };
        self.seq = self.seq.wrapping_add(1);
        hdr
    }

    fn send_msg(&mut self, msg: &MavMessage) -> Result<()> {
        let hdr = self.next_header();
        self.conn
            .send(&hdr, msg)
            .map_err(|e| anyhow::anyhow!("MAVLink TX error: {e}"))?;
        Ok(())
    }

    fn send_companion_heartbeat(&mut self) -> Result<()> {
        let hb = MavMessage::HEARTBEAT(HEARTBEAT_DATA {
            custom_mode: 0,
            mavtype: MavType::MAV_TYPE_ONBOARD_CONTROLLER,
            autopilot: MavAutopilot::MAV_AUTOPILOT_INVALID,
            base_mode: MavModeFlag::empty(),
            system_status: MavState::MAV_STATE_ACTIVE,
            mavlink_version: 3,
        });
        self.send_msg(&hb)
    }

    fn send_command_long(&mut self, command: MavCmd, params: [f32; 7]) -> Result<()> {
        let msg = MavMessage::COMMAND_LONG(COMMAND_LONG_DATA {
            param1: params[0],
            param2: params[1],
            param3: params[2],
            param4: params[3],
            param5: params[4],
            param6: params[5],
            param7: params[6],
            command,
            target_system: self.target_system(),
            target_component: self.cfg.target_component,
            confirmation: 0,
        });
        self.send_msg(&msg)
    }

    /// Switches the autopilot into offboard/guided control mode cleanly for either PX4 or ArduPilot.
    ///
    /// For PX4, streams a short burst of local NED setpoints first so PX4 accepts the `OFFBOARD`
    /// transition without triggering an offboard-loss failsafe.
    async fn ensure_guided_or_offboard(&mut self, seed_target: &LocalEnuPosition) -> Result<()> {
        match self.resolved_autopilot() {
            AutopilotStack::ArduPilot => {
                let kind = self
                    .state
                    .read()
                    .map(|s| s.detected_vehicle_kind)
                    .unwrap_or(VehicleKind::Multirotor);
                let guided_mode = ardupilot_guided_mode_id(kind) as f32;
                self.send_command_long(
                    MavCmd::MAV_CMD_DO_SET_MODE,
                    [1.0, guided_mode, 0.0, 0.0, 0.0, 0.0, 0.0],
                )?;
                self.offboard_requested = true;
            }
            AutopilotStack::Px4 | AutopilotStack::Auto => {
                // PX4 rejects OFFBOARD unless it has already received recent setpoints (>2 Hz).
                if !self.offboard_requested {
                    for _ in 0..6 {
                        let _ = self.send_companion_heartbeat();
                        let _ = self.send_local_enu_setpoint(seed_target);
                        tokio::time::sleep(Duration::from_millis(25)).await;
                    }
                    // PX4: MAV_MODE_FLAG_CUSTOM_MODE_ENABLED (1) + main_mode = OFFBOARD (6)
                    self.send_command_long(
                        MavCmd::MAV_CMD_DO_SET_MODE,
                        [1.0, PX4_MAIN_MODE_OFFBOARD, 0.0, 0.0, 0.0, 0.0, 0.0],
                    )?;
                    self.offboard_requested = true;
                }
            }
        }
        Ok(())
    }

    /// Sends a vehicle-local NED position setpoint (`(target_enu - home_enu)` -> NED: north=N, east=E, down=-U).
    fn send_local_enu_setpoint(&mut self, target_enu: &LocalEnuPosition) -> Result<()> {
        let home_enu = self
            .state
            .read()
            .map(|s| s.home_enu)
            .unwrap_or(LocalEnuPosition {
                east_m: 0.0,
                north_m: 0.0,
                up_m: 0.0,
            });

        let typemask = PositionTargetTypemask::POSITION_TARGET_TYPEMASK_VX_IGNORE
            | PositionTargetTypemask::POSITION_TARGET_TYPEMASK_VY_IGNORE
            | PositionTargetTypemask::POSITION_TARGET_TYPEMASK_VZ_IGNORE
            | PositionTargetTypemask::POSITION_TARGET_TYPEMASK_AX_IGNORE
            | PositionTargetTypemask::POSITION_TARGET_TYPEMASK_AY_IGNORE
            | PositionTargetTypemask::POSITION_TARGET_TYPEMASK_AZ_IGNORE
            | PositionTargetTypemask::POSITION_TARGET_TYPEMASK_YAW_IGNORE
            | PositionTargetTypemask::POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE;

        let sp = MavMessage::SET_POSITION_TARGET_LOCAL_NED(SET_POSITION_TARGET_LOCAL_NED_DATA {
            time_boot_ms: 0,
            target_system: self.target_system(),
            target_component: self.cfg.target_component,
            coordinate_frame: MavFrame::MAV_FRAME_LOCAL_NED,
            type_mask: typemask,
            x: (target_enu.north_m - home_enu.north_m) as f32,
            y: (target_enu.east_m - home_enu.east_m) as f32,
            z: -(target_enu.up_m as f32),
            vx: 0.0,
            vy: 0.0,
            vz: 0.0,
            afx: 0.0,
            afy: 0.0,
            afz: 0.0,
            yaw: 0.0,
            yaw_rate: 0.0,
        });
        self.send_msg(&sp)
    }
}

fn apply_mavlink_message(
    state_lock: &Arc<RwLock<MavTelemetryState>>,
    origin: GeoOrigin,
    sender_sysid: u8,
    msg: &MavMessage,
) {
    let Ok(mut st) = state_lock.write() else {
        return;
    };
    match msg {
        MavMessage::HEARTBEAT(hb) => {
            // Ignore companion-computer heartbeats echoed back on shared links.
            if hb.mavtype == MavType::MAV_TYPE_ONBOARD_CONTROLLER
                || hb.mavtype == MavType::MAV_TYPE_GCS
            {
                return;
            }
            if sender_sysid > 0 {
                st.observed_sysid = Some(sender_sysid);
            }
            st.detected_vehicle_kind = vehicle_kind_from_mav_type(hb.mavtype);
            st.armed = hb
                .base_mode
                .contains(MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED);
            st.custom_mode = hb.custom_mode;
            st.last_heartbeat = Some(Instant::now());
            match hb.autopilot {
                MavAutopilot::MAV_AUTOPILOT_PX4 => {
                    st.detected_autopilot = Some(AutopilotStack::Px4);
                }
                MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA => {
                    st.detected_autopilot = Some(AutopilotStack::ArduPilot);
                }
                _ => {}
            }
            if !st.armed && st.mode != FlightMode::PerchAndStare {
                st.mode = FlightMode::Disarmed;
            }
        }
        MavMessage::LOCAL_POSITION_NED(p) => {
            // MAVLink NED (relative to vehicle EKF origin) -> OpenFleet shared GeoOrigin ENU.
            st.position_telemetry_seen = true;
            st.pos_enu = LocalEnuPosition {
                east_m: st.home_enu.east_m + p.y as f64,
                north_m: st.home_enu.north_m + p.x as f64,
                up_m: -(p.z as f64),
            };
            st.vel_enu = (p.vy as f64, p.vx as f64, -(p.vz as f64));
        }
        MavMessage::GLOBAL_POSITION_INT(g) => {
            let wgs = Wgs84Position {
                lat_deg: g.lat as f64 * 1e-7,
                lon_deg: g.lon as f64 * 1e-7,
                alt_amsl_m: g.alt as f64 * 1e-3,
                alt_rel_m: g.relative_alt as f64 * 1e-3,
            };
            // Seed home_enu on first valid GPS fix if HOME_POSITION hasn't arrived yet.
            if !st.home_known && (g.lat != 0 || g.lon != 0) && wgs.alt_rel_m.abs() < 3.0 {
                let mut h = origin.wgs84_to_enu(&wgs);
                h.up_m = 0.0;
                st.home_enu = h;
                st.home_known = true;
            }
            if !st.position_telemetry_seen && (g.lat != 0 || g.lon != 0) {
                let mut enu = origin.wgs84_to_enu(&wgs);
                enu.up_m = wgs.alt_rel_m;
                st.pos_enu = enu;
            }
            st.global_override = Some(wgs);
            if g.hdg != u16::MAX {
                st.heading_deg = g.hdg as f64 * 0.01;
            }
        }
        MavMessage::HOME_POSITION(home) => {
            let wgs = Wgs84Position {
                lat_deg: home.latitude as f64 * 1e-7,
                lon_deg: home.longitude as f64 * 1e-7,
                alt_amsl_m: home.altitude as f64 * 1e-3,
                alt_rel_m: 0.0,
            };
            st.home_enu = origin.wgs84_to_enu(&wgs);
            st.home_enu.up_m = 0.0;
            st.home_known = true;
        }
        MavMessage::STATUSTEXT(txt) => {
            let bytes: Vec<u8> = txt.text.iter().copied().take_while(|&b| b != 0).collect();
            let msg_str = String::from_utf8_lossy(&bytes);
            if !msg_str.is_empty() {
                info!(sysid = sender_sysid, severity = ?txt.severity, text = %msg_str, "Autopilot STATUSTEXT");
            }
        }
        MavMessage::EXTENDED_SYS_STATE(ext) => {
            st.landed_state = ext.landed_state;
            if ext.landed_state == MavLandedState::MAV_LANDED_STATE_ON_GROUND
                && st.mode == FlightMode::Land
            {
                st.mode = FlightMode::Disarmed;
            }
        }
        MavMessage::COMMAND_ACK(ack) => {
            st.last_ack = Some((ack.command, ack.result));
            if ack.result != MavResult::MAV_RESULT_ACCEPTED
                && ack.result != MavResult::MAV_RESULT_IN_PROGRESS
            {
                warn!(command = ?ack.command, result = ?ack.result, "Autopilot rejected MAVLink command");
            } else {
                debug!(command = ?ack.command, result = ?ack.result, "Autopilot accepted MAVLink command");
            }
        }
        MavMessage::SYS_STATUS(s) => {
            if s.voltage_battery != u16::MAX {
                st.voltage_v = s.voltage_battery as f64 * 1e-3;
            }
            if s.current_battery >= 0 {
                st.current_a = s.current_battery as f64 * 1e-2;
            }
            if s.battery_remaining >= 0 {
                st.battery_pct = s.battery_remaining as f64;
            }
        }
        MavMessage::GPS_RAW_INT(gps) => {
            st.nav_source = match gps.fix_type as u8 {
                6 => NavSource::GpsRtk,
                3..=5 => NavSource::GpsStd,
                _ => NavSource::DeadReckoning,
            };
            if gps.eph != u16::MAX {
                st.position_std_m = (gps.eph as f64 * 0.01).max(0.3);
            }
        }
        _ => {}
    }
}

#[async_trait]
impl FlightController for MavlinkController {
    async fn arm(&mut self, arm: bool) -> Result<()> {
        let val = if arm { 1.0 } else { 0.0 };
        self.send_command_long(
            MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
            [val, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        )?;
        if let Ok(mut st) = self.state.write() {
            st.armed = arm;
            st.mode = if arm {
                FlightMode::Idle
            } else {
                FlightMode::Disarmed
            };
        }
        if !arm {
            self.offboard_requested = false;
        }
        Ok(())
    }

    async fn takeoff(&mut self, alt_m: f64) -> Result<()> {
        let target = {
            let mut st = self.state.write().unwrap();
            let t = LocalEnuPosition {
                east_m: st.pos_enu.east_m,
                north_m: st.pos_enu.north_m,
                up_m: alt_m.max(5.0),
            };
            st.mode = FlightMode::Takeoff;
            st.power_mode = PowerMode::TransitLowPower;
            st.active_target = Some(t);
            t
        };

        match self.resolved_autopilot() {
            AutopilotStack::ArduPilot => {
                // ArduPilot requires GUIDED mode -> confirmed ARM -> MAV_CMD_NAV_TAKEOFF (airborne only).
                let kind = self
                    .state
                    .read()
                    .map(|s| s.detected_vehicle_kind)
                    .unwrap_or(VehicleKind::Multirotor);
                let guided_id = ardupilot_guided_mode_id(kind);
                let is_surface = matches!(kind, VehicleKind::Ground | VehicleKind::Maritime);
                let _ = self.request_ardupilot_streams();
                self.ensure_guided_or_offboard(&target).await?;
                for i in 0..10 {
                    if self
                        .state
                        .read()
                        .map(|s| s.custom_mode == guided_id)
                        .unwrap_or(false)
                    {
                        break;
                    }
                    if i == 5 {
                        let _ = self.ensure_guided_or_offboard(&target).await;
                    }
                    tokio::time::sleep(Duration::from_millis(150)).await;
                }
                self.send_command_long(
                    MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
                    [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                )?;
                for i in 0..20 {
                    if self.state.read().map(|s| s.armed).unwrap_or(false) {
                        break;
                    }
                    if i == 10 {
                        let _ = self.send_command_long(
                            MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
                            [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                        );
                    }
                    tokio::time::sleep(Duration::from_millis(200)).await;
                }
                if !is_surface {
                    self.send_command_long(
                        MavCmd::MAV_CMD_NAV_TAKEOFF,
                        [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, target.up_m as f32],
                    )?;
                }
                if let Ok(mut st) = self.state.write() {
                    st.mode = if is_surface {
                        FlightMode::Idle
                    } else {
                        FlightMode::Takeoff
                    };
                }
            }
            AutopilotStack::Px4 | AutopilotStack::Auto => {
                // PX4 requires setpoint pre-stream -> OFFBOARD mode -> ARM -> continuous NED setpoints.
                self.ensure_guided_or_offboard(&target).await?;
                self.arm(true).await?;
                self.send_local_enu_setpoint(&target)?;
            }
        }
        Ok(())
    }

    async fn goto_enu(
        &mut self,
        target: LocalEnuPosition,
        _speed_mps: f64,
        mode: FlightMode,
        power_mode: PowerMode,
    ) -> Result<()> {
        {
            let mut st = self.state.write().unwrap();
            st.mode = mode;
            st.power_mode = power_mode;
            st.active_target = Some(target);
        }
        if !self.offboard_requested {
            self.ensure_guided_or_offboard(&target).await?;
        }
        self.send_local_enu_setpoint(&target)?;
        Ok(())
    }

    async fn land(&mut self) -> Result<()> {
        {
            let mut st = self.state.write().unwrap();
            st.mode = FlightMode::Land;
            st.power_mode = PowerMode::TransitLowPower;
            st.active_target = None;
        }
        self.offboard_requested = false;
        if self.resolved_autopilot() == AutopilotStack::ArduPilot {
            let kind = self
                .state
                .read()
                .map(|s| s.detected_vehicle_kind)
                .unwrap_or(VehicleKind::Multirotor);
            let stop_mode = ardupilot_stop_or_land_mode_id(kind) as f32;
            let _ = self.send_command_long(
                MavCmd::MAV_CMD_DO_SET_MODE,
                [1.0, stop_mode, 0.0, 0.0, 0.0, 0.0, 0.0],
            );
            if matches!(kind, VehicleKind::Ground | VehicleKind::Maritime) {
                return Ok(());
            }
        }
        self.send_command_long(MavCmd::MAV_CMD_NAV_LAND, [0.0; 7])?;
        Ok(())
    }

    /// Commands a controlled landing and enters Perch-and-Stare sentinel mode.
    /// Intentionally relies on the flight controller's touchdown auto-disarm rather than
    /// sending an immediate disarm command while still airborne.
    async fn perch_and_stare(&mut self) -> Result<()> {
        self.land().await?;
        if let Ok(mut st) = self.state.write() {
            st.mode = FlightMode::PerchAndStare;
            st.power_mode = PowerMode::PerchAndStare;
        }
        Ok(())
    }

    async fn step(&mut self, _dt_s: f64) -> Result<()> {
        // Maintain companion heartbeat on both PX4 and ArduPilot links.
        if let Err(err) = self.send_companion_heartbeat() {
            warn!(%err, "Failed to send MAVLink companion heartbeat");
        }
        // ArduPilot TELEM/TCP links remain silent (except HEARTBEAT) until streams are requested.
        if self.resolved_autopilot() == AutopilotStack::ArduPilot {
            let need_streams = self
                .state
                .read()
                .map(|s| s.last_heartbeat.is_some() && !s.position_telemetry_seen)
                .unwrap_or(false);
            let due = self
                .last_stream_request
                .map(|t| t.elapsed() >= Duration::from_secs(2))
                .unwrap_or(true);
            if need_streams && due {
                let _ = self.request_ardupilot_streams();
            }
        }
        // Stream NED setpoints continuously; on ArduCopter, avoid interrupting NAV_TAKEOFF climb.
        let (target, mode) = self
            .state
            .read()
            .map(|s| (s.active_target, s.mode))
            .unwrap_or((None, FlightMode::Disarmed));
        let suppress_takeoff_setpoint =
            self.resolved_autopilot() == AutopilotStack::ArduPilot && mode == FlightMode::Takeoff;
        if let Some(t) = target {
            if !suppress_takeoff_setpoint {
                let _ = self.send_local_enu_setpoint(&t);
            }
        }
        Ok(())
    }

    fn has_reached_target(&self, tolerance_m: f64) -> bool {
        let st = self.state.read().unwrap();
        match &st.active_target {
            Some(t) => enu_distance_3d_m(&st.pos_enu, t) <= tolerance_m,
            None => true,
        }
    }

    fn home_enu(&self) -> LocalEnuPosition {
        self.state.read().unwrap().home_enu
    }

    fn pos_enu(&self) -> LocalEnuPosition {
        self.state.read().unwrap().pos_enu
    }

    fn snapshot(
        &self,
        geofence_ok: bool,
        required_rtb_wh: f64,
        time_to_rtb_s: f64,
    ) -> DroneTelemetry {
        let st = self.state.read().unwrap();
        let remaining_wh = self.cfg.battery_capacity_wh * (st.battery_pct / 100.0);
        let global = st
            .global_override
            .unwrap_or_else(|| self.cfg.origin.enu_to_wgs84(&st.pos_enu));
        let groundspeed_mps = (st.vel_enu.0.powi(2) + st.vel_enu.1.powi(2)).sqrt();
        let hb_alive = st
            .last_heartbeat
            .map(|t| t.elapsed().as_secs() < 5)
            .unwrap_or(false);
        let stack_tag = match st.detected_autopilot.unwrap_or(self.cfg.autopilot) {
            AutopilotStack::ArduPilot => "ardupilot",
            AutopilotStack::Px4 | AutopilotStack::Auto => "px4",
        };

        DroneTelemetry {
            pose: Pose {
                global: Some(global),
                local_enu: Some(st.pos_enu),
                heading_deg: st.heading_deg,
                position_std_m: st.position_std_m,
                nav_source: st.nav_source as i32,
            },
            kinematics: Kinematics {
                vx_east_mps: st.vel_enu.0,
                vy_north_mps: st.vel_enu.1,
                vz_up_mps: st.vel_enu.2,
                groundspeed_mps,
                wind_east_mps: 0.0,
                wind_north_mps: 0.0,
            },
            power: PowerState {
                remaining_wh,
                battery_pct: st.battery_pct,
                voltage_v: st.voltage_v,
                current_a: st.current_a,
                temperature_c: 20.0,
                required_rtb_wh,
                time_to_rtb_s,
                power_mode: st.power_mode as i32,
            },
            flight_status: FlightStatus {
                mode: st.mode as i32,
                armed: st.armed,
                geofence_ok,
                remote_id_ok: true,
                status_note: if hb_alive {
                    format!("mavlink-{stack_tag}-linked")
                } else {
                    "awaiting-fc-heartbeat".into()
                },
            },
            capability: VehicleCapability {
                kind: st.detected_vehicle_kind as i32,
                cruise_speed_mps: self.cfg.cruise_speed_mps,
                optimal_range_speed_mps: self.cfg.cruise_speed_mps * 0.85,
                max_altitude_m: if matches!(
                    st.detected_vehicle_kind,
                    VehicleKind::Ground | VehicleKind::Maritime
                ) {
                    0.0
                } else {
                    120.0
                },
                battery_capacity_wh: self.cfg.battery_capacity_wh,
                sensor_hfov_deg: 72.0,
                sensor_vfov_deg: 45.0,
            },
            comms: CommsLink {
                bearer: LinkBearer::RfMesh as i32,
                rtt_ms: 15,
                packet_loss_pct: 0.0,
                tx_power_dbm: 18.0,
                connected_peers: 1,
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mavlink::dialects::common::{
        COMMAND_ACK_DATA, HOME_POSITION_DATA, LOCAL_POSITION_NED_DATA, SYS_STATUS_DATA,
    };
    use std::net::UdpSocket;

    #[tokio::test]
    async fn mavlink_udp_loopback_parses_telemetry_and_sends_px4_offboard_and_ned_setpoint() {
        // Bind ephemeral UDP port so test never conflicts with running services.
        let autopilot_sock = UdpSocket::bind("127.0.0.1:0").unwrap();
        let autopilot_port = autopilot_sock.local_addr().unwrap().port();
        drop(autopilot_sock);

        let ap_endpoint = format!("udpin:127.0.0.1:{autopilot_port}");
        let fc_endpoint = format!("udpout:127.0.0.1:{autopilot_port}");

        let ap_conn = mavlink::connect::<MavMessage>(&ap_endpoint).expect("mock autopilot bind");
        let mut fc = MavlinkController::connect(MavlinkConfig::px4_sitl_default(fc_endpoint))
            .expect("connect MavlinkController");

        // Trigger PX4 takeoff (pre-streams setpoints -> DO_SET_MODE OFFBOARD -> ARM) + ENU goto.
        fc.takeoff(30.0).await.expect("send px4 takeoff");
        fc.goto_enu(
            LocalEnuPosition {
                east_m: 40.0,
                north_m: 120.0,
                up_m: 35.0,
            },
            10.0,
            FlightMode::Search,
            PowerMode::SearchAdaptive,
        )
        .await
        .expect("send goto");

        let mut saw_prestream_setpoint_before_mode = false;
        let mut saw_offboard_mode = false;
        let mut saw_arm = false;
        let mut saw_ned_goto = false;
        let mut setpoints_seen = 0usize;

        for _ in 0..32 {
            if let Ok((_hdr, msg)) = ap_conn.recv() {
                match msg {
                    MavMessage::SET_POSITION_TARGET_LOCAL_NED(sp) => {
                        setpoints_seen += 1;
                        if (sp.x - 120.0).abs() < 1e-3
                            && (sp.y - 40.0).abs() < 1e-3
                            && (sp.z - (-35.0)).abs() < 1e-3
                        {
                            saw_ned_goto = true;
                        }
                    }
                    MavMessage::COMMAND_LONG(c) if c.command == MavCmd::MAV_CMD_DO_SET_MODE => {
                        assert!((c.param2 - PX4_MAIN_MODE_OFFBOARD).abs() < 1e-3);
                        if setpoints_seen >= 1 {
                            saw_prestream_setpoint_before_mode = true;
                        }
                        saw_offboard_mode = true;
                    }
                    MavMessage::COMMAND_LONG(c)
                        if c.command == MavCmd::MAV_CMD_COMPONENT_ARM_DISARM && c.param1 == 1.0 =>
                    {
                        saw_arm = true;
                    }
                    _ => {}
                }
            }
            if saw_offboard_mode && saw_arm && saw_ned_goto {
                break;
            }
        }
        assert!(
            saw_prestream_setpoint_before_mode,
            "PX4 requires NED setpoint pre-stream BEFORE MAV_CMD_DO_SET_MODE OFFBOARD"
        );
        assert!(saw_offboard_mode, "expected MAV_CMD_DO_SET_MODE OFFBOARD");
        assert!(saw_arm, "expected MAV_CMD_COMPONENT_ARM_DISARM over UDP");
        assert!(
            saw_ned_goto,
            "expected SET_POSITION_TARGET_LOCAL_NED over UDP"
        );

        // Verify ArduPilot auto-detection, HOME_POSITION, COMMAND_ACK, and NED->ENU telemetry ingestion.
        let origin = GeoOrigin::new(37.4275, -122.1697, 30.0);
        let st = Arc::new(RwLock::new(MavTelemetryState::default()));
        apply_mavlink_message(
            &st,
            origin,
            2,
            &MavMessage::HEARTBEAT(HEARTBEAT_DATA {
                custom_mode: 4,
                mavtype: MavType::MAV_TYPE_QUADROTOR,
                autopilot: MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
                base_mode: MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED,
                system_status: MavState::MAV_STATE_ACTIVE,
                mavlink_version: 3,
            }),
        );
        apply_mavlink_message(
            &st,
            origin,
            2,
            &MavMessage::HOME_POSITION(HOME_POSITION_DATA {
                latitude: (37.4275 * 1e7) as i32,
                longitude: (-122.1697 * 1e7) as i32,
                altitude: 30_000,
                ..Default::default()
            }),
        );
        apply_mavlink_message(
            &st,
            origin,
            2,
            &MavMessage::COMMAND_ACK(COMMAND_ACK_DATA {
                command: MavCmd::MAV_CMD_DO_SET_MODE,
                result: MavResult::MAV_RESULT_ACCEPTED,
            }),
        );
        apply_mavlink_message(
            &st,
            origin,
            2,
            &MavMessage::LOCAL_POSITION_NED(LOCAL_POSITION_NED_DATA {
                time_boot_ms: 100,
                x: 85.0,
                y: -25.0,
                z: -42.0,
                vx: 4.0,
                vy: 1.0,
                vz: -0.5,
            }),
        );
        apply_mavlink_message(
            &st,
            origin,
            2,
            &MavMessage::SYS_STATUS(SYS_STATUS_DATA {
                voltage_battery: 23_400,
                current_battery: 1_250,
                battery_remaining: 78,
                ..Default::default()
            }),
        );

        let guard = st.read().unwrap();
        assert_eq!(guard.detected_autopilot, Some(AutopilotStack::ArduPilot));
        assert_eq!(guard.observed_sysid, Some(2));
        assert_eq!(
            guard.last_ack,
            Some((MavCmd::MAV_CMD_DO_SET_MODE, MavResult::MAV_RESULT_ACCEPTED))
        );
        assert!((guard.pos_enu.east_m - (-25.0)).abs() < 1e-5);
        assert!((guard.pos_enu.north_m - 85.0).abs() < 1e-5);
        assert!((guard.pos_enu.up_m - 42.0).abs() < 1e-5);
        assert!((guard.voltage_v - 23.4).abs() < 1e-3);
        assert!((guard.battery_pct - 78.0).abs() < 1e-3);
    }

    #[test]
    fn detects_ardupilot_fixed_wing_vtol_rover_and_boat_modes_from_heartbeat() {
        let origin = GeoOrigin::new(37.4275, -122.1697, 30.0);
        let cases = [
            (MavType::MAV_TYPE_QUADROTOR, VehicleKind::Multirotor, 4, 9),
            (MavType::MAV_TYPE_FIXED_WING, VehicleKind::FixedWing, 15, 11),
            (MavType::MAV_TYPE_VTOL_TILTROTOR, VehicleKind::Vtol, 15, 20),
            (MavType::MAV_TYPE_GROUND_ROVER, VehicleKind::Ground, 15, 4),
            (MavType::MAV_TYPE_SURFACE_BOAT, VehicleKind::Maritime, 15, 4),
        ];

        for (mavtype, expected_kind, expected_guided, expected_stop) in cases {
            let st = Arc::new(RwLock::new(MavTelemetryState::default()));
            apply_mavlink_message(
                &st,
                origin,
                5,
                &MavMessage::HEARTBEAT(HEARTBEAT_DATA {
                    custom_mode: expected_guided,
                    mavtype,
                    autopilot: MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
                    base_mode: MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED,
                    system_status: MavState::MAV_STATE_ACTIVE,
                    mavlink_version: 3,
                }),
            );
            let detected = st.read().unwrap().detected_vehicle_kind;
            assert_eq!(detected, expected_kind);
            assert_eq!(ardupilot_guided_mode_id(detected), expected_guided);
            assert_eq!(ardupilot_stop_or_land_mode_id(detected), expected_stop);
        }
    }
}
