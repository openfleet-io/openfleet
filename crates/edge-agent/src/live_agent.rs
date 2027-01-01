use std::collections::{HashMap, HashSet, VecDeque};
use std::sync::{Arc, Mutex, RwLock};
use std::time::Duration;

use anyhow::Result;
use fleet_common::auth::{CommandVerifier, Ed25519KeyringVerifier};
use fleet_common::cbba::{reallocate_unclaimed_lanes, CbbaBidder, SearchBundle};
use fleet_common::geo::{enu_horizontal_distance_m, GeoOrigin};
use fleet_common::hlc::{now_unix_ms, Hlc};
use fleet_common::planner::point_in_polygon_2d;
use fleet_common::security::{generate_payload_cipher, CipherSuite, PayloadCipher, ReplayGuard};
use fleet_common::topics::{command_topic, entity_topic};
use fleet_net_chaos::{ChaosConfig, MeshTopology};
use fleet_proto::command_payload::Command;
use fleet_proto::{
    CommsLink, Entity, FlightMode, Kinematics, LinkBearer, LocalEnuPosition, MissionKind,
    MissionTask, NavSource, Pose, PowerMode, Provenance, SensorFootprint, SignedCommand,
    TaskCatalog, TaskLifecycleState, TaskStatus, Track,
};
use prost::Message;
use tracing::{info, warn};
use zenoh::qos::CongestionControl;

use crate::daa::{evaluate_daa_conflict, AirTrafficContact, DaaConfig};
use crate::flight_controller::FlightController;
use crate::nav_supervisor::{NavSupervisor, NavTransition};
use crate::safety_guard::{KeepOutZone, SafetyEnergyGuard};

/// Moving ground target in the simulated ISR world.
#[derive(Debug, Clone)]
pub struct SimulatedTarget {
    pub id: String,
    pub classification: String,
    pub pos_enu: LocalEnuPosition,
    pub waypoints: Vec<LocalEnuPosition>,
    pub wp_idx: usize,
    pub speed_mps: f64,
    pub assigned_drone_id: Option<String>,
}

impl SimulatedTarget {
    pub fn step(&mut self, dt_s: f64) {
        if self.waypoints.is_empty() {
            return;
        }
        let target = &self.waypoints[self.wp_idx];
        let de = target.east_m - self.pos_enu.east_m;
        let dn = target.north_m - self.pos_enu.north_m;
        let dist = (de * de + dn * dn).sqrt();
        if dist <= 1.5 {
            self.wp_idx = (self.wp_idx + 1) % self.waypoints.len();
        } else {
            let move_d = (self.speed_mps * dt_s).min(dist);
            self.pos_enu.east_m += (de / dist) * move_d;
            self.pos_enu.north_m += (dn / dist) * move_d;
        }
    }
}

pub type SharedTargetWorld = Arc<RwLock<Vec<SimulatedTarget>>>;

/// Shared DDIL simulation context (chaos rules, live RF mesh topology, P2P CBBA mission bundles,
/// pluggable [`PayloadCipher`] and [`CommandVerifier`], node revocation list, and event log).
pub struct DdilSimContext {
    pub chaos: RwLock<ChaosConfig>,
    pub topology: RwLock<MeshTopology>,
    pub live_positions: RwLock<HashMap<String, LocalEnuPosition>>,
    pub live_usable_wh: RwLock<HashMap<String, f64>>,
    pub mission_bundles: Mutex<Vec<SearchBundle>>,
    pub cbba_epoch: Mutex<u64>,
    pub events: Mutex<Vec<String>>,
    /// Pluggable command signature verifier (defaults to [`Ed25519KeyringVerifier`]).
    pub verifier: RwLock<Arc<dyn CommandVerifier>>,
    /// Pluggable payload encryption cipher (defaults to ChaCha20-Poly1305 AEAD).
    pub cipher: Arc<dyn PayloadCipher>,
    pub revoked_drones: RwLock<HashSet<String>>,
    pub keep_out_zones: RwLock<Vec<KeepOutZone>>,
    /// Live cooperative crewed aircraft contacts (ADS-B In) monitored by `DaaSupervisor`.
    pub air_traffic: RwLock<Vec<AirTrafficContact>>,
}

impl Default for DdilSimContext {
    fn default() -> Self {
        Self {
            chaos: RwLock::new(ChaosConfig::default()),
            topology: RwLock::new(MeshTopology::default()),
            live_positions: RwLock::new(HashMap::new()),
            live_usable_wh: RwLock::new(HashMap::new()),
            mission_bundles: Mutex::new(Vec::new()),
            cbba_epoch: Mutex::new(0),
            events: Mutex::new(Vec::new()),
            verifier: RwLock::new(Arc::new(Ed25519KeyringVerifier::default())),
            cipher: generate_payload_cipher(CipherSuite::ChaCha20Poly1305),
            revoked_drones: RwLock::new(HashSet::new()),
            keep_out_zones: RwLock::new(Vec::new()),
            air_traffic: RwLock::new(Vec::new()),
        }
    }
}

impl DdilSimContext {
    pub fn push_event(&self, msg: impl Into<String>) {
        if let Ok(mut evs) = self.events.lock() {
            evs.push(msg.into());
            if evs.len() > 25 {
                let drain = evs.len() - 25;
                evs.drain(0..drain);
            }
        }
    }
}

pub type SharedDdilContext = Arc<DdilSimContext>;

/// Computes a realistic 4-corner camera ground-footprint polygon in ENU & WGS84.
pub fn project_sensor_footprint(
    origin: GeoOrigin,
    pos_enu: &LocalEnuPosition,
    heading_deg: f64,
    hfov_deg: f64,
    vfov_deg: f64,
) -> (Vec<(f64, f64)>, SensorFootprint) {
    let alt = pos_enu.up_m.max(8.0);
    let half_w = alt * (hfov_deg.to_radians() * 0.5).tan();
    let half_h = alt * (vfov_deg.to_radians() * 0.5).tan();
    let look_ahead = alt * 0.35;

    let heading_rad = heading_deg.to_radians();
    let sin_h = heading_rad.sin();
    let cos_h = heading_rad.cos();

    let local_corners = [
        (-half_w, look_ahead - half_h),
        (half_w, look_ahead - half_h),
        (half_w, look_ahead + half_h),
        (-half_w, look_ahead + half_h),
    ];

    let mut enu_poly = Vec::with_capacity(4);
    let mut wgs_corners = Vec::with_capacity(4);
    for (r, f) in local_corners {
        let east = pos_enu.east_m + r * cos_h + f * sin_h;
        let north = pos_enu.north_m - r * sin_h + f * cos_h;
        enu_poly.push((east, north));
        wgs_corners.push(origin.enu_to_wgs84(&LocalEnuPosition {
            east_m: east,
            north_m: north,
            up_m: 0.0,
        }));
    }

    (
        enu_poly,
        SensorFootprint {
            ground_corners: wgs_corners,
        },
    )
}

#[derive(Debug, Clone)]
enum ActiveBehavior {
    Idle,
    TakeoffThenMission {
        task: MissionTask,
    },
    Mission {
        task: MissionTask,
        wp_idx: usize,
    },
    TrackTarget {
        target_id: String,
        orbit_alt_m: f64,
        orbit_angle_rad: f64,
    },
    CommsRelay {
        relay_alt_m: f64,
    },
    PopUpSync {
        resume: Box<ActiveBehavior>,
        burst_alt_m: f64,
        hold_ticks: u32,
    },
    DaaYield {
        resume: Box<ActiveBehavior>,
        intruder_callsign: String,
        clear_ticks: u32,
    },
    Hold,
    Rtb,
    Land,
    PerchTransit {
        perch_enu: LocalEnuPosition,
    },
    PerchAndStare,
}

/// Real-time DDIL-resilient onboard EdgeAgent supporting cellular blackouts,
/// P0 store-and-forward sync, Pop-Up Climb-to-Transmit, Airborne Relay, and CBBA self-healing.
pub struct LiveEdgeAgent<F: FlightController> {
    drone_id: String,
    origin: GeoOrigin,
    fc: F,
    guard: SafetyEnergyGuard,
    nav_supervisor: NavSupervisor,
    min_lease_epoch: u64,
    replay_guard: ReplayGuard,
    hlc: Hlc,
    session: zenoh::Session,
    targets: SharedTargetWorld,
    ddil: SharedDdilContext,
    behavior: ActiveBehavior,
    default_alt_m: f64,
    seen_cbba_epoch: u64,
    buffered_p0_tracks: Vec<Entity>,
    was_connected_to_base: bool,
    popup_cooldown_ticks: u32,
    detour_queue: VecDeque<LocalEnuPosition>,
    detour_speed_mps: f64,
    detour_mode: FlightMode,
    detour_power: PowerMode,
    daa_cfg: DaaConfig,
}

impl<F: FlightController> LiveEdgeAgent<F> {
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        drone_id: impl Into<String>,
        origin: GeoOrigin,
        fc: F,
        guard: SafetyEnergyGuard,
        session: zenoh::Session,
        targets: SharedTargetWorld,
        ddil: SharedDdilContext,
        default_alt_m: f64,
    ) -> Self {
        let drone_id = drone_id.into();
        let hlc = Hlc::new(&drone_id);
        Self {
            drone_id,
            origin,
            fc,
            guard,
            nav_supervisor: NavSupervisor::default(),
            min_lease_epoch: 0,
            replay_guard: ReplayGuard::default_tactical(),
            hlc,
            session,
            targets,
            ddil,
            behavior: ActiveBehavior::Idle,
            default_alt_m,
            seen_cbba_epoch: 0,
            buffered_p0_tracks: Vec::new(),
            was_connected_to_base: true,
            popup_cooldown_ticks: 0,
            detour_queue: VecDeque::new(),
            detour_speed_mps: 11.0,
            detour_mode: FlightMode::EnRoute,
            detour_power: PowerMode::TransitLowPower,
            daa_cfg: DaaConfig::default(),
        }
    }

    pub async fn run_forever(mut self, sim_dt_s: f64, tick_interval: Duration) -> Result<()> {
        let ent_pub = self
            .session
            .declare_publisher(entity_topic(&self.drone_id))
            .congestion_control(CongestionControl::Drop)
            .await
            .map_err(|e| anyhow::anyhow!("zenoh entity publisher error: {e}"))?;

        let cmd_key = command_topic(&self.drone_id);
        let cmd_sub = self
            .session
            .declare_subscriber(&cmd_key)
            .await
            .map_err(|e| anyhow::anyhow!("zenoh cmd subscriber error: {e}"))?;

        let mut ticker = tokio::time::interval(tick_interval);
        info!(drone = %self.drone_id, "LiveEdgeAgent online (AEAD ChaCha20 + ReplayGuard + DDIL + CBBA)");

        loop {
            tokio::select! {
                Ok(sample) = cmd_sub.recv_async() => {
                    let wire = sample.payload().to_bytes();
                    match self.ddil.cipher.decrypt(cmd_key.as_bytes(), wire.as_ref()) {
                        Ok(plain) => match SignedCommand::decode(plain.as_slice()) {
                            Ok(signed) => {
                                if let Err(err) = self.handle_signed_command(&signed).await {
                                    warn!(drone = %self.drone_id, %err, "Rejected C2 command");
                                }
                            }
                            Err(err) => warn!(drone = %self.drone_id, %err, "Malformed SignedCommand"),
                        },
                        Err(err) => warn!(drone = %self.drone_id, %err, "AEAD decrypt rejected command packet"),
                    }
                }
                _ = ticker.tick() => {
                    self.step_once(sim_dt_s, &ent_pub).await?;
                }
            }
        }
    }

    async fn handle_signed_command(&mut self, signed: &SignedCommand) -> Result<()> {
        if self.is_killed() || self.is_revoked() {
            return Ok(());
        }
        // Only receive base commands if currently reachable from base (DDIL realism!).
        if !self.can_reach_base() {
            warn!(
                drone = %self.drone_id,
                "Dropped base command because aircraft is currently disconnected (DDIL blackout)"
            );
            return Ok(());
        }
        if signed.lease_epoch < self.min_lease_epoch {
            anyhow::bail!(
                "stale lease_epoch {} < {}",
                signed.lease_epoch,
                self.min_lease_epoch
            );
        }

        let verifier = self.ddil.verifier.read().unwrap().clone();
        let payload = verifier.verify_command(signed)?;
        self.replay_guard.check_and_record(
            &signed.issuer_base_id,
            signed.issued_at_ms,
            signed.nonce,
            now_unix_ms(),
        )?;
        self.min_lease_epoch = signed.lease_epoch;

        let Some(cmd) = payload.command else {
            return Ok(());
        };

        let is_surface = self.is_surface_vehicle();
        match cmd {
            Command::Arm(a) => {
                self.fc.arm(a.arm).await?;
            }
            Command::Takeoff(t) => {
                if is_surface {
                    self.fc.arm(true).await?;
                } else {
                    self.fc.takeoff(t.target_alt_rel_m.max(10.0)).await?;
                }
                self.behavior = ActiveBehavior::Hold;
            }
            Command::AssignMission(m) => {
                if let Some(task) = m.task {
                    let alt = if is_surface {
                        0.0
                    } else if task.assigned_altitude_m >= 10.0 {
                        task.assigned_altitude_m
                    } else {
                        self.default_alt_m
                    };
                    if task.kind == MissionKind::TrackTarget as i32 {
                        let target_id = task.mission_id.clone();
                        info!(drone = %self.drone_id, target = %target_id, alt, "Assigned active target tracking");
                        if !is_surface && self.fc.pos_enu().up_m < 8.0 {
                            self.fc.takeoff(alt).await?;
                        }
                        self.behavior = ActiveBehavior::TrackTarget {
                            target_id,
                            orbit_alt_m: alt,
                            orbit_angle_rad: 0.0,
                        };
                    } else if task.kind == MissionKind::CommsRelay as i32 {
                        info!(drone = %self.drone_id, alt, "Deploying as Comms Relay");
                        if !is_surface && self.fc.pos_enu().up_m < 8.0 {
                            self.fc.takeoff(alt).await?;
                        }
                        self.behavior = ActiveBehavior::CommsRelay { relay_alt_m: alt };
                    } else {
                        info!(
                            drone = %self.drone_id,
                            mission = %task.mission_id,
                            waypoints = task.waypoints.len(),
                            alt,
                            "Accepted signed mission assignment"
                        );
                        if !is_surface && self.fc.pos_enu().up_m < 8.0 {
                            self.fc.takeoff(alt).await?;
                            self.behavior = ActiveBehavior::TakeoffThenMission { task };
                        } else {
                            self.behavior = ActiveBehavior::Mission { task, wp_idx: 0 };
                            self.dispatch_next_waypoint().await?;
                        }
                    }
                }
            }
            Command::Rtb(r) => {
                info!(drone = %self.drone_id, reason = %r.reason, "Executing signed RTB");
                self.trigger_rtb(&r.reason).await?;
            }
            Command::Hold(_) => {
                let pos = self.fc.pos_enu();
                self.fc
                    .goto_enu(pos, 1.0, FlightMode::Idle, PowerMode::Normal)
                    .await?;
                self.behavior = ActiveBehavior::Hold;
            }
            Command::Land(_) => {
                self.fc.land().await?;
                self.behavior = ActiveBehavior::Land;
            }
            Command::Perch(p) => {
                let target_enu = match p.perch_point {
                    Some(wgs) => {
                        let mut enu = self.origin.wgs84_to_enu(&wgs);
                        enu.up_m = self.default_alt_m;
                        enu
                    }
                    None => self.fc.pos_enu(),
                };
                if enu_horizontal_distance_m(&self.fc.pos_enu(), &target_enu) < 5.0 {
                    self.fc.perch_and_stare().await?;
                    self.behavior = ActiveBehavior::PerchAndStare;
                } else {
                    if self.fc.pos_enu().up_m < 8.0 {
                        self.fc.takeoff(self.default_alt_m).await?;
                    }
                    self.fc
                        .goto_enu(
                            target_enu,
                            10.0,
                            FlightMode::EnRoute,
                            PowerMode::TransitLowPower,
                        )
                        .await?;
                    self.behavior = ActiveBehavior::PerchTransit {
                        perch_enu: target_enu,
                    };
                }
            }
            Command::GotoWaypoint(g) => {
                if let Some(wgs) = g.target {
                    let enu = self.origin.wgs84_to_enu(&wgs);
                    if self.guard.validate_target(&enu).is_ok() {
                        self.fc
                            .goto_enu(
                                enu,
                                g.speed_mps.max(5.0),
                                FlightMode::EnRoute,
                                PowerMode::TransitLowPower,
                            )
                            .await?;
                        self.behavior = ActiveBehavior::Hold;
                    }
                }
            }
        }
        Ok(())
    }

    fn is_killed(&self) -> bool {
        self.ddil
            .chaos
            .read()
            .map(|c| c.killed_drones.contains(&self.drone_id))
            .unwrap_or(false)
    }

    fn is_revoked(&self) -> bool {
        self.ddil
            .revoked_drones
            .read()
            .map(|r| r.contains(&self.drone_id))
            .unwrap_or(false)
    }

    fn can_reach_base(&self) -> bool {
        self.ddil
            .topology
            .read()
            .ok()
            .and_then(|t| t.nodes.get(&self.drone_id).map(|n| n.can_reach_base))
            .unwrap_or(true)
    }

    fn current_comms(&self) -> CommsLink {
        if let Ok(topo) = self.ddil.topology.read() {
            if let Some(node) = topo.nodes.get(&self.drone_id) {
                return CommsLink {
                    bearer: node.bearer,
                    rtt_ms: node.rtt_ms,
                    packet_loss_pct: if node.can_reach_base { 0.0 } else { 100.0 },
                    tx_power_dbm: if node.bearer == LinkBearer::RfMesh as i32
                        || node.bearer == LinkBearer::AirborneRelay as i32
                    {
                        20.0
                    } else {
                        14.0
                    },
                    connected_peers: node.connected_peers.len() as u32,
                };
            }
        }
        CommsLink {
            bearer: LinkBearer::Cellular as i32,
            rtt_ms: 25,
            packet_loss_pct: 0.0,
            tx_power_dbm: 14.0,
            connected_peers: 3,
        }
    }

    fn is_surface_vehicle(&self) -> bool {
        let k = self.fc.snapshot(true, 0.0, 0.0).capability.kind;
        k == 4 || k == 5
    }

    fn nominal_speed_mps(&self) -> f64 {
        let cap = self.fc.snapshot(true, 0.0, 0.0).capability;
        if cap.cruise_speed_mps >= 2.0 {
            cap.cruise_speed_mps
        } else {
            11.0
        }
    }

    async fn dispatch_next_waypoint(&mut self) -> Result<()> {
        let is_surface = self.is_surface_vehicle();
        let speed_mps = self.nominal_speed_mps();
        let mut attempts = 0usize;
        loop {
            let (next, max_attempts) = match &mut self.behavior {
                ActiveBehavior::Mission { task, wp_idx } => {
                    let len = task.waypoints.len();
                    if len == 0 {
                        return self.trigger_rtb("empty_mission").await;
                    }
                    if *wp_idx >= len {
                        if task.kind == MissionKind::PerimeterPatrol as i32 {
                            *wp_idx = 0;
                        } else {
                            return self.trigger_rtb("mission_complete").await;
                        }
                    }
                    let wgs = &task.waypoints[*wp_idx];
                    let mut enu = self.origin.wgs84_to_enu(wgs);
                    if is_surface {
                        enu.up_m = 0.0;
                    } else if enu.up_m < 5.0 {
                        enu.up_m = task.assigned_altitude_m.max(self.default_alt_m);
                    }
                    let kind = task.kind;
                    *wp_idx += 1;
                    task.progress_pct = ((*wp_idx as f32) / (len as f32)) * 100.0;
                    (Some((enu, kind)), len)
                }
                _ => (None, 0),
            };

            let Some((enu, kind)) = next else {
                return Ok(());
            };

            if let Err(err) = self.guard.validate_target(&enu) {
                warn!(drone = %self.drone_id, %err, "SafetyGuard blocked waypoint, skipping");
                self.ddil.push_event(format!(
                    "SAFETY GUARD ({}): {} (skipping waypoint)",
                    self.drone_id.to_uppercase(),
                    err
                ));
                attempts += 1;
                if attempts >= max_attempts {
                    let pos = self.fc.pos_enu();
                    self.fc
                        .goto_enu(pos, 1.0, FlightMode::Idle, PowerMode::Normal)
                        .await?;
                    self.behavior = ActiveBehavior::Hold;
                    return Ok(());
                }
                continue;
            }

            let mode = if kind == MissionKind::PerimeterPatrol as i32 {
                FlightMode::Patrol
            } else {
                FlightMode::Search
            };
            self.command_safe_goto(enu, speed_mps, mode, PowerMode::SearchAdaptive)
                .await?;
            return Ok(());
        }
    }

    /// Routes `pos -> goal` around any intersecting Keep-Out No-Fly Zones via visibility-graph detours.
    async fn command_safe_goto(
        &mut self,
        goal: LocalEnuPosition,
        speed_mps: f64,
        mode: FlightMode,
        power_mode: PowerMode,
    ) -> Result<()> {
        let start = self.fc.pos_enu();
        self.detour_queue.clear();
        self.detour_speed_mps = speed_mps;
        self.detour_mode = mode;
        self.detour_power = power_mode;

        let route = match self.guard.plan_safe_path(&start, &goal) {
            Ok(r) if !r.is_empty() => r,
            _ => vec![goal],
        };
        if route.len() > 1 {
            let detours = route.len() - 1;
            info!(
                drone = %self.drone_id,
                detours,
                "SafetyGuard computed visibility-graph detour around Keep-Out NFZ"
            );
            self.ddil.push_event(format!(
                "NFZ DETOUR ({}): Routing around Keep-Out zone via {} detour waypoint(s)",
                self.drone_id.to_uppercase(),
                detours
            ));
        }
        let mut iter = route.into_iter();
        if let Some(first) = iter.next() {
            for wp in iter {
                self.detour_queue.push_back(wp);
            }
            self.fc.goto_enu(first, speed_mps, mode, power_mode).await?;
        }
        Ok(())
    }

    async fn trigger_rtb(&mut self, reason: &str) -> Result<()> {
        let home = self.fc.home_enu();
        let alt = self.fc.pos_enu().up_m.max(self.default_alt_m);
        info!(drone = %self.drone_id, reason, "Transitioning to RTB");
        self.command_safe_goto(
            LocalEnuPosition {
                east_m: home.east_m,
                north_m: home.north_m,
                up_m: alt,
            },
            10.0,
            FlightMode::Rtb,
            PowerMode::TransitLowPower,
        )
        .await?;
        self.behavior = ActiveBehavior::Rtb;
        Ok(())
    }

    /// Checks whether a peer drone failed and runs decentralized CBBA to absorb orphaned search lanes!
    async fn check_cbba_self_healing(&mut self) -> Result<()> {
        let current_epoch = *self.ddil.cbba_epoch.lock().unwrap();
        if current_epoch == self.seen_cbba_epoch {
            return Ok(());
        }
        self.seen_cbba_epoch = current_epoch;

        // Only searching / idle / takeoff drones participate in search-lane healing.
        let is_eligible = matches!(
            self.behavior,
            ActiveBehavior::Mission { .. }
                | ActiveBehavior::TakeoffThenMission { .. }
                | ActiveBehavior::Idle
        );
        if !is_eligible {
            return Ok(());
        }

        let killed = self.ddil.chaos.read().unwrap().killed_drones.clone();
        let revoked = self.ddil.revoked_drones.read().unwrap().clone();
        if killed.contains(&self.drone_id) || revoked.contains(&self.drone_id) {
            return Ok(());
        }
        let bidders: Vec<CbbaBidder> = {
            let energies = self.ddil.live_usable_wh.read().unwrap();
            energies
                .iter()
                .filter(|(id, _)| !killed.contains(*id) && !revoked.contains(*id))
                .map(|(id, &wh)| CbbaBidder {
                    drone_id: id.clone(),
                    usable_wh: wh,
                    current_load: 0,
                })
                .collect()
        };

        let my_new_wps = {
            let mut bundles = self.ddil.mission_bundles.lock().unwrap();
            if bundles.is_empty() {
                None
            } else {
                let reallocated = reallocate_unclaimed_lanes(&mut bundles, &bidders);
                reallocated.get(&self.drone_id).cloned()
            }
        };

        if let Some(wps) = my_new_wps {
            if !wps.is_empty() {
                info!(
                    drone = %self.drone_id,
                    waypoints = wps.len(),
                    "CBBA Self-Healing: absorbed orphaned search lanes after peer dropout"
                );
                let task = MissionTask {
                    mission_id: format!("cbba-heal-{current_epoch}"),
                    kind: MissionKind::AreaSearch as i32,
                    waypoints: wps,
                    assigned_altitude_m: self.default_alt_m,
                    progress_pct: 0.0,
                };
                if self.fc.pos_enu().up_m < 8.0 {
                    self.fc.takeoff(self.default_alt_m).await?;
                    self.behavior = ActiveBehavior::TakeoffThenMission { task };
                } else {
                    self.behavior = ActiveBehavior::Mission { task, wp_idx: 0 };
                    self.dispatch_next_waypoint().await?;
                }
            }
        }
        Ok(())
    }

    async fn step_once(&mut self, dt_s: f64, ent_pub: &zenoh::pubsub::Publisher<'_>) -> Result<()> {
        // If simulated airframe failure is active, stop moving and emit no telemetry!
        if self.is_killed() {
            return Ok(());
        }

        self.check_cbba_self_healing().await?;

        if self.popup_cooldown_ticks > 0 {
            self.popup_cooldown_ticks -= 1;
        }

        // Sync latest replicated GeoShape Keep-Out No-Fly Zones into local SafetyEnergyGuard!
        if let Ok(zones) = self.ddil.keep_out_zones.read() {
            self.guard.set_keep_out_zones(zones.clone());
        }

        self.fc.step(dt_s).await?;
        let pos = self.fc.pos_enu();
        let home = self.fc.home_enu();
        let geofence_ok = self.guard.is_inside_geofence(&pos);

        // Publish true physical position to DDIL topology engine (for RF range computation).
        if let Ok(mut map) = self.ddil.live_positions.write() {
            map.insert(self.drone_id.clone(), pos);
        }

        let pre = self.fc.snapshot(geofence_ok, 0.0, 0.0);
        let power_w = pre.power.voltage_v * pre.power.current_a;
        let eval = self.guard.evaluate_energy(
            &pos,
            &home,
            pre.kinematics.wind_east_mps,
            pre.kinematics.wind_north_mps,
            pre.power.remaining_wh,
            pre.power.temperature_c,
            power_w,
        );

        if let Ok(mut map) = self.ddil.live_usable_wh.write() {
            map.insert(self.drone_id.clone(), eval.usable_mission_wh);
        }

        // Enforce cooperative ADS-B Detect-and-Avoid (FAA Part 108 right-of-way yielding).
        let can_daa_yield = pos.up_m >= 5.0
            && !matches!(
                self.behavior,
                ActiveBehavior::DaaYield { .. }
                    | ActiveBehavior::Land
                    | ActiveBehavior::PerchAndStare
                    | ActiveBehavior::Idle
            );
        if can_daa_yield {
            let contacts = self
                .ddil
                .air_traffic
                .read()
                .map(|c| c.clone())
                .unwrap_or_default();
            let own_vel = (
                pre.kinematics.vx_east_mps,
                pre.kinematics.vy_north_mps,
                pre.kinematics.vz_up_mps,
            );
            if let Some(adv) = evaluate_daa_conflict(&pos, own_vel, &contacts, &self.daa_cfg) {
                warn!(
                    drone = %self.drone_id,
                    intruder = %adv.intruder_callsign,
                    cpa_h_m = adv.cpa_horizontal_m,
                    "DAA Supervisor: yielding right-of-way to manned aircraft"
                );
                self.ddil.push_event(format!(
                    "DAA YIELD ({}): Yielding right-of-way to manned {} (CPA {:.0}m)",
                    self.drone_id.to_uppercase(),
                    adv.intruder_callsign,
                    adv.cpa_horizontal_m
                ));
                let resume = Box::new(self.behavior.clone());
                self.detour_queue.clear();
                self.behavior = ActiveBehavior::DaaYield {
                    resume,
                    intruder_callsign: adv.intruder_callsign,
                    clear_ticks: 0,
                };
                if self.guard.validate_target(&adv.yield_target_enu).is_ok() {
                    self.fc
                        .goto_enu(
                            adv.yield_target_enu,
                            13.0,
                            FlightMode::Emergency,
                            PowerMode::TransitLowPower,
                        )
                        .await?;
                }
            }
        }

        // Advance active NFZ detour leg before evaluating mission waypoint completion.
        let mut advancing_detour = false;
        if !self.detour_queue.is_empty()
            && !matches!(self.behavior, ActiveBehavior::DaaYield { .. })
        {
            advancing_detour = true;
            if self.fc.has_reached_target(4.0) {
                if let Some(next_wp) = self.detour_queue.pop_front() {
                    self.fc
                        .goto_enu(
                            next_wp,
                            self.detour_speed_mps,
                            self.detour_mode,
                            self.detour_power,
                        )
                        .await?;
                }
            }
        }

        // Enforce wind-aware RTB automatically.
        let can_auto_rtb = !matches!(
            self.behavior,
            ActiveBehavior::Idle
                | ActiveBehavior::Rtb
                | ActiveBehavior::Land
                | ActiveBehavior::PerchAndStare
                | ActiveBehavior::DaaYield { .. }
        );
        if eval.must_rtb && can_auto_rtb {
            warn!(drone = %self.drone_id, "EnergyGuard triggered automatic wind-aware RTB");
            self.trigger_rtb("wind_aware_energy_reserve").await?;
        }

        // Advance active behavior state machine.
        match self.behavior.clone() {
            ActiveBehavior::DaaYield {
                resume,
                intruder_callsign,
                mut clear_ticks,
            } => {
                let contacts = self
                    .ddil
                    .air_traffic
                    .read()
                    .map(|c| c.clone())
                    .unwrap_or_default();
                let own_vel = (
                    pre.kinematics.vx_east_mps,
                    pre.kinematics.vy_north_mps,
                    pre.kinematics.vz_up_mps,
                );
                if let Some(adv) = evaluate_daa_conflict(&pos, own_vel, &contacts, &self.daa_cfg) {
                    clear_ticks = 0;
                    if self.guard.validate_target(&adv.yield_target_enu).is_ok() {
                        self.fc
                            .goto_enu(
                                adv.yield_target_enu,
                                13.0,
                                FlightMode::Emergency,
                                PowerMode::TransitLowPower,
                            )
                            .await?;
                    }
                    self.behavior = ActiveBehavior::DaaYield {
                        resume,
                        intruder_callsign: adv.intruder_callsign,
                        clear_ticks,
                    };
                } else {
                    clear_ticks += 1;
                    if clear_ticks >= 12 {
                        info!(
                            drone = %self.drone_id,
                            intruder = %intruder_callsign,
                            "DAA clear: resuming interrupted mission"
                        );
                        self.ddil.push_event(format!(
                            "DAA CLEAR ({}): Manned {} passed -> resuming mission",
                            self.drone_id.to_uppercase(),
                            intruder_callsign
                        ));
                        self.behavior = *resume;
                        if matches!(self.behavior, ActiveBehavior::Mission { .. }) {
                            self.dispatch_next_waypoint().await?;
                        } else if matches!(self.behavior, ActiveBehavior::Rtb) {
                            self.trigger_rtb("resume_after_daa").await?;
                        }
                    } else {
                        self.behavior = ActiveBehavior::DaaYield {
                            resume,
                            intruder_callsign,
                            clear_ticks,
                        };
                    }
                }
            }
            ActiveBehavior::TakeoffThenMission { task } => {
                if self.fc.has_reached_target(2.0) {
                    self.behavior = ActiveBehavior::Mission { task, wp_idx: 0 };
                    self.dispatch_next_waypoint().await?;
                }
            }
            ActiveBehavior::Mission { .. } => {
                if !advancing_detour && self.fc.has_reached_target(3.5) {
                    self.dispatch_next_waypoint().await?;
                }
            }
            ActiveBehavior::TrackTarget {
                target_id,
                orbit_alt_m,
                mut orbit_angle_rad,
            } => {
                let target_pos = {
                    let world = self.targets.read().unwrap();
                    world.iter().find(|t| t.id == target_id).map(|t| t.pos_enu)
                };
                if let Some(tpos) = target_pos {
                    orbit_angle_rad += 0.28 * dt_s;
                    let orbit_r = 28.0;
                    let desired = LocalEnuPosition {
                        east_m: tpos.east_m + orbit_r * orbit_angle_rad.cos(),
                        north_m: tpos.north_m + orbit_r * orbit_angle_rad.sin(),
                        up_m: orbit_alt_m,
                    };
                    if self.guard.validate_target(&desired).is_ok() {
                        self.fc
                            .goto_enu(
                                desired,
                                12.0,
                                FlightMode::TrackLoiter,
                                PowerMode::ActiveTrack,
                            )
                            .await?;
                    }
                    self.behavior = ActiveBehavior::TrackTarget {
                        target_id,
                        orbit_alt_m,
                        orbit_angle_rad,
                    };
                }
            }
            ActiveBehavior::CommsRelay { relay_alt_m } => {
                // Dynamically hold midpoint between Base (0,0) and the farthest live peer drone!
                let midpoint = {
                    let positions = self.ddil.live_positions.read().unwrap();
                    let killed = self.ddil.chaos.read().unwrap().killed_drones.clone();
                    let base = LocalEnuPosition {
                        east_m: 0.0,
                        north_m: 0.0,
                        up_m: 0.0,
                    };
                    positions
                        .iter()
                        .filter(|(id, _)| *id != &self.drone_id && !killed.contains(*id))
                        .max_by(|a, b| {
                            enu_horizontal_distance_m(&base, a.1)
                                .total_cmp(&enu_horizontal_distance_m(&base, b.1))
                        })
                        .map(|(_, far)| LocalEnuPosition {
                            east_m: far.east_m * 0.5,
                            north_m: far.north_m * 0.5,
                            up_m: relay_alt_m,
                        })
                        .unwrap_or(LocalEnuPosition {
                            east_m: 80.0,
                            north_m: 120.0,
                            up_m: relay_alt_m,
                        })
                };
                if self.guard.validate_target(&midpoint).is_ok() {
                    self.fc
                        .goto_enu(
                            midpoint,
                            12.0,
                            FlightMode::CommsRelay,
                            PowerMode::TransitLowPower,
                        )
                        .await?;
                }
            }
            ActiveBehavior::PopUpSync {
                resume,
                burst_alt_m,
                mut hold_ticks,
            } => {
                let target = LocalEnuPosition {
                    east_m: pos.east_m,
                    north_m: pos.north_m,
                    up_m: burst_alt_m,
                };
                self.fc
                    .goto_enu(
                        target,
                        6.0,
                        FlightMode::PopUpSync,
                        PowerMode::TransitLowPower,
                    )
                    .await?;
                if (pos.up_m - burst_alt_m).abs() < 3.0 || self.can_reach_base() {
                    hold_ticks = hold_ticks.saturating_sub(1);
                    if hold_ticks == 0 {
                        info!(drone = %self.drone_id, "Pop-Up Sync burst complete, resuming mission");
                        self.behavior = *resume;
                        self.popup_cooldown_ticks = 60;
                        if matches!(self.behavior, ActiveBehavior::Mission { .. }) {
                            self.dispatch_next_waypoint().await?;
                        }
                    } else {
                        self.behavior = ActiveBehavior::PopUpSync {
                            resume,
                            burst_alt_m,
                            hold_ticks,
                        };
                    }
                }
            }
            ActiveBehavior::Rtb => {
                if !advancing_detour && self.fc.has_reached_target(2.5) {
                    self.fc.land().await?;
                    self.behavior = ActiveBehavior::Land;
                }
            }
            ActiveBehavior::Land => {
                if self.fc.pos_enu().up_m <= 0.3 {
                    self.behavior = ActiveBehavior::Idle;
                }
            }
            ActiveBehavior::PerchTransit { perch_enu } => {
                if enu_horizontal_distance_m(&pos, &perch_enu) < 4.0 {
                    self.fc.perch_and_stare().await?;
                    self.behavior = ActiveBehavior::PerchAndStare;
                }
            }
            ActiveBehavior::Idle | ActiveBehavior::Hold | ActiveBehavior::PerchAndStare => {}
        }

        let mut snap = self
            .fc
            .snapshot(geofence_ok, eval.required_rtb_wh, eval.time_to_rtb_s);

        // Evaluate GNSS integrity (GPS Jamming / Spoofing -> VIO -> Terrain-Relative Navigation).
        let gps_jammed = self
            .ddil
            .chaos
            .read()
            .map(|c| c.gps_jamming_enabled)
            .unwrap_or(false);
        match self.nav_supervisor.evaluate(gps_jammed, dt_s) {
            NavTransition::FailoverToVio => {
                self.ddil.push_event(format!(
                    "GPS JAMMING DETECTED on {} -> Switched to VIO_OPTICAL",
                    self.drone_id.to_uppercase()
                ));
            }
            NavTransition::TrnFixLocked => {
                self.ddil.push_event(format!(
                    "TRN VISUAL LOCK on {} -> Drift bounded via offline satellite match",
                    self.drone_id.to_uppercase()
                ));
            }
            NavTransition::RecoveredToGps => {
                self.ddil.push_event(format!(
                    "GNSS RESTORED on {} -> Resumed GPS_STD navigation",
                    self.drone_id.to_uppercase()
                ));
            }
            NavTransition::None => {}
        }
        snap.pose.nav_source = self.nav_supervisor.source() as i32;
        snap.pose.position_std_m = self.nav_supervisor.position_std_m();

        let comms = self.current_comms();
        let can_reach_base = comms.bearer != LinkBearer::Disconnected as i32;
        snap.comms = comms;

        if !can_reach_base {
            snap.flight_status.status_note = format!(
                "DDIL BUFFERING ({} P0 queued)",
                self.buffered_p0_tracks.len()
            );
        }

        // Compute ground sensor footprint & run onboard target detection.
        let (enu_poly, footprint) = project_sensor_footprint(
            self.origin,
            &pos,
            snap.pose.heading_deg,
            snap.capability.sensor_hfov_deg,
            snap.capability.sensor_vfov_deg,
        );

        let is_sensing =
            snap.flight_status.armed || matches!(self.behavior, ActiveBehavior::PerchAndStare);
        if is_sensing {
            let detected: Vec<SimulatedTarget> = {
                let world = self.targets.read().unwrap();
                world
                    .iter()
                    .filter(|t| {
                        point_in_polygon_2d(t.pos_enu.east_m, t.pos_enu.north_m, &enu_poly)
                            || enu_horizontal_distance_m(&pos, &t.pos_enu) < 55.0
                    })
                    .cloned()
                    .collect()
            };

            for t in detected {
                let ts = self.hlc.tick();
                let track_ent = Entity {
                    id: t.id.clone(),
                    updated_hlc_ms: ts.wall_ms,
                    updated_hlc_counter: ts.counter,
                    origin_node_id: self.drone_id.clone(),
                    expires_at_ms: ts.wall_ms + 25_000,
                    pose: Some(Pose {
                        global: Some(self.origin.enu_to_wgs84(&t.pos_enu)),
                        local_enu: Some(t.pos_enu),
                        heading_deg: 0.0,
                        position_std_m: 1.8,
                        nav_source: NavSource::VioOptical as i32,
                    }),
                    kinematics: Some(Kinematics {
                        groundspeed_mps: t.speed_mps,
                        ..Default::default()
                    }),
                    track: Some(Track {
                        classification: t.classification.clone(),
                        confidence: 0.92,
                        assigned_drone_id: t.assigned_drone_id.unwrap_or_default(),
                        reid_embedding: Vec::new(),
                        thumbnail_jpeg: Vec::new(),
                    }),
                    provenance: Some(Provenance {
                        source_sensor: format!("{}:eo-ir-edge", self.drone_id),
                        observed_at_ms: ts.wall_ms,
                        contributing_ids: vec![self.drone_id.clone()],
                    }),
                    ..Default::default()
                };

                if can_reach_base {
                    let tr_topic = entity_topic(&t.id);
                    if let Ok(ct) = self
                        .ddil
                        .cipher
                        .encrypt(tr_topic.as_bytes(), &track_ent.encode_to_vec())
                    {
                        let _ = self
                            .session
                            .put(&tr_topic, ct)
                            .congestion_control(CongestionControl::Drop)
                            .await;
                    }
                } else {
                    // Store-and-forward P0 buffer while cut off from base!
                    if self.buffered_p0_tracks.len() < 20 {
                        self.buffered_p0_tracks.push(track_ent);
                    }
                    // Trigger Spatial Recovery ("Pop-Up / Climb-to-Transmit") to clear terrain!
                    if self.popup_cooldown_ticks == 0
                        && matches!(self.behavior, ActiveBehavior::Mission { .. })
                    {
                        let burst_alt = (pos.up_m + 42.0).min(112.0);
                        info!(
                            drone = %self.drone_id,
                            burst_alt,
                            "Disconnected target detection! Initiating Pop-Up / Climb-to-Transmit burst"
                        );
                        self.ddil.push_event(format!(
                            "{} detected {} in blackout -> POP_UP_SYNC to {:.0}m",
                            self.drone_id.to_uppercase(),
                            t.classification,
                            burst_alt
                        ));
                        let prev = self.behavior.clone();
                        self.behavior = ActiveBehavior::PopUpSync {
                            resume: Box::new(prev),
                            burst_alt_m: burst_alt,
                            hold_ticks: 6,
                        };
                    }
                }
            }
        }

        // Priority Anti-Entropy Sync upon reconnecting to Base!
        if can_reach_base && !self.was_connected_to_base && !self.buffered_p0_tracks.is_empty() {
            let count = self.buffered_p0_tracks.len();
            for tr in self.buffered_p0_tracks.drain(..) {
                let tr_topic = entity_topic(&tr.id);
                if let Ok(ct) = self
                    .ddil
                    .cipher
                    .encrypt(tr_topic.as_bytes(), &tr.encode_to_vec())
                {
                    let _ = self.session.put(&tr_topic, ct).await;
                }
            }
            self.ddil.push_event(format!(
                "RECONCILED {} buffered P0 track alerts from {} via mesh",
                count,
                self.drone_id.to_uppercase()
            ));
            info!(drone = %self.drone_id, synced = count, "Anti-entropy P0 track buffer reconciled");
        }
        self.was_connected_to_base = can_reach_base;

        let (active_mission, task_status) = match &self.behavior {
            ActiveBehavior::Mission { task, .. } => (
                Some(task.clone()),
                Some(TaskStatus {
                    task_id: task.mission_id.clone(),
                    kind: task.kind,
                    state: TaskLifecycleState::Executing as i32,
                    progress_pct: task.progress_pct,
                    detail: "executing mission lanes".into(),
                }),
            ),
            ActiveBehavior::TakeoffThenMission { task } => (
                Some(task.clone()),
                Some(TaskStatus {
                    task_id: task.mission_id.clone(),
                    kind: task.kind,
                    state: TaskLifecycleState::Accepted as i32,
                    progress_pct: 0.0,
                    detail: "climbing to deconflicted altitude".into(),
                }),
            ),
            ActiveBehavior::TrackTarget { target_id, .. } => (
                None,
                Some(TaskStatus {
                    task_id: target_id.clone(),
                    kind: MissionKind::TrackTarget as i32,
                    state: TaskLifecycleState::Executing as i32,
                    progress_pct: 50.0,
                    detail: format!("orbiting {target_id}"),
                }),
            ),
            ActiveBehavior::CommsRelay { .. } => (
                None,
                Some(TaskStatus {
                    task_id: "airborne-relay".into(),
                    kind: MissionKind::CommsRelay as i32,
                    state: TaskLifecycleState::Executing as i32,
                    progress_pct: 100.0,
                    detail: "bridging RF mesh at 88m".into(),
                }),
            ),
            ActiveBehavior::PerchAndStare => (
                None,
                Some(TaskStatus {
                    task_id: "perch-sentinel".into(),
                    kind: MissionKind::PerchSentinel as i32,
                    state: TaskLifecycleState::Executing as i32,
                    progress_pct: 100.0,
                    detail: "0W propulsion sentinel watch".into(),
                }),
            ),
            _ => (None, None),
        };

        let catalog = TaskCatalog {
            supported_kinds: vec![
                MissionKind::AreaSearch as i32,
                MissionKind::PerimeterPatrol as i32,
                MissionKind::TrackTarget as i32,
                MissionKind::CommsRelay as i32,
                MissionKind::PerchSentinel as i32,
            ],
        };

        let ts = self.hlc.tick();
        let entity = Entity {
            id: self.drone_id.clone(),
            updated_hlc_ms: ts.wall_ms,
            updated_hlc_counter: ts.counter,
            origin_node_id: self.drone_id.clone(),
            expires_at_ms: ts.wall_ms + 30_000,
            pose: Some(snap.pose),
            kinematics: Some(snap.kinematics),
            capability: Some(snap.capability),
            power: Some(snap.power),
            flight_status: Some(snap.flight_status),
            comms: Some(snap.comms),
            sensor_footprint: if is_sensing { Some(footprint) } else { None },
            mission_task: active_mission,
            task_catalog: Some(catalog),
            task_status,
            ..Default::default()
        };

        // Encrypt Entity payload with ChaCha20-Poly1305 AEAD bound to its Zenoh topic!
        if can_reach_base && !self.is_revoked() {
            let ent_topic = entity_topic(&self.drone_id);
            let ct = self
                .ddil
                .cipher
                .encrypt(ent_topic.as_bytes(), &entity.encode_to_vec())
                .map_err(|e| anyhow::anyhow!("AEAD encrypt error: {e}"))?;
            ent_pub
                .put(ct)
                .await
                .map_err(|e| anyhow::anyhow!("zenoh publish error: {e}"))?;
        }

        Ok(())
    }
}
