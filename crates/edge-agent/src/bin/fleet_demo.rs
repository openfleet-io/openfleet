use std::path::PathBuf;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use anyhow::Result;
use fleet_common::store::EntityStore;
use fleet_common::topics::all_entities_selector;
use fleet_edge_agent::agent::EdgeAgent;
use fleet_edge_agent::flight_controller::MockSimController;
use fleet_edge_agent::recorder::McapRecorder;
use fleet_edge_agent::safety_guard::{EnergyGuardConfig, Geofence3d, SafetyEnergyGuard};
use fleet_mock_sim::MockDroneConfig;
use fleet_proto::{Entity, FlightMode, LocalEnuPosition};
use prost::Message;
use tracing::info;

#[tokio::main]
async fn main() -> Result<()> {
    tracing_subscriber::fmt()
        .with_env_filter(
            tracing_subscriber::EnvFilter::try_from_default_env()
                .unwrap_or_else(|_| tracing_subscriber::EnvFilter::new("info")),
        )
        .init();

    info!("Starting OpenFleet Phase 0 Demo (3 autonomous drones + Zenoh mesh + MCAP recorder)");

    let session = zenoh::open(zenoh::Config::default())
        .await
        .map_err(|e| anyhow::anyhow!("failed to open zenoh session: {e}"))?;

    let mcap_path = PathBuf::from("logs/phase0_demo.mcap");
    let recorder = Arc::new(Mutex::new(McapRecorder::create(&mcap_path)?));
    let store = Arc::new(Mutex::new(EntityStore::new()));

    // Spawn C2 observer subscribing to all Entity-Component frames over Zenoh and recording to MCAP.
    let sub_session = session.clone();
    let sub_recorder = Arc::clone(&recorder);
    let sub_store = Arc::clone(&store);
    let observer_handle = tokio::spawn(async move {
        let subscriber = sub_session
            .declare_subscriber(all_entities_selector())
            .await
            .expect("zenoh subscriber");
        let mut msg_count = 0u64;
        while let Ok(sample) = subscriber.recv_async().await {
            let bytes = sample.payload().to_bytes();
            if let Ok(entity) = Entity::decode(bytes.as_ref()) {
                msg_count += 1;
                if let Ok(mut rec) = sub_recorder.lock() {
                    let _ = rec.record_entity(&entity);
                }
                if let Ok(mut st) = sub_store.lock() {
                    st.merge(entity.clone());
                }
                if msg_count.is_multiple_of(30) {
                    if let (Some(pose), Some(power), Some(status)) =
                        (&entity.pose, &entity.power, &entity.flight_status)
                    {
                        if let Some(enu) = &pose.local_enu {
                            let mode = FlightMode::try_from(status.mode)
                                .unwrap_or(FlightMode::Unspecified);
                            info!(
                                drone = %entity.id,
                                mode = ?mode,
                                east_m = format!("{:.1}", enu.east_m),
                                north_m = format!("{:.1}", enu.north_m),
                                alt_m = format!("{:.1}", enu.up_m),
                                batt_pct = format!("{:.1}%", power.battery_pct),
                                rtb_wh = format!("{:.1}", power.required_rtb_wh),
                                time_to_rtb_min = format!("{:.1}", power.time_to_rtb_s / 60.0),
                                "Zenoh Entity telemetry"
                            );
                        }
                    }
                }
            }
        }
    });

    // Give Zenoh subscriber a moment to register.
    tokio::time::sleep(Duration::from_millis(150)).await;

    // Launch 3 independent drones on deconflicted altitude layers (35m, 45m, 55m).
    let fleet_plans = vec![
        (
            "drone-1",
            LocalEnuPosition {
                east_m: 0.0,
                north_m: 0.0,
                up_m: 0.0,
            },
            35.0,
            vec![
                LocalEnuPosition {
                    east_m: 120.0,
                    north_m: 0.0,
                    up_m: 35.0,
                },
                LocalEnuPosition {
                    east_m: 120.0,
                    north_m: 80.0,
                    up_m: 35.0,
                },
                LocalEnuPosition {
                    east_m: 0.0,
                    north_m: 80.0,
                    up_m: 35.0,
                },
            ],
        ),
        (
            "drone-2",
            LocalEnuPosition {
                east_m: 15.0,
                north_m: 0.0,
                up_m: 0.0,
            },
            45.0,
            vec![
                LocalEnuPosition {
                    east_m: -100.0,
                    north_m: 40.0,
                    up_m: 45.0,
                },
                LocalEnuPosition {
                    east_m: -100.0,
                    north_m: 140.0,
                    up_m: 45.0,
                },
                // Deliberately include an unsafe 200m altitude waypoint to verify SafetyGuard rejection!
                LocalEnuPosition {
                    east_m: -50.0,
                    north_m: 140.0,
                    up_m: 200.0,
                },
            ],
        ),
        (
            "drone-3",
            LocalEnuPosition {
                east_m: 30.0,
                north_m: 0.0,
                up_m: 0.0,
            },
            55.0,
            vec![
                LocalEnuPosition {
                    east_m: 80.0,
                    north_m: -90.0,
                    up_m: 55.0,
                },
                LocalEnuPosition {
                    east_m: 160.0,
                    north_m: -90.0,
                    up_m: 55.0,
                },
            ],
        ),
    ];

    let mut handles = Vec::new();
    for (id, home, alt, wps) in fleet_plans {
        let cfg = MockDroneConfig::default_for(id, home);
        let fc = MockSimController::new(cfg);
        let guard = SafetyEnergyGuard::new(Geofence3d::default(), EnergyGuardConfig::default());
        let drone_session = session.clone();
        handles.push(tokio::spawn(async move {
            // Sim runs at 20x wall-clock (dt = 0.5s every 25ms) so the full 3-drone mission finishes in ~3s!
            let mut agent =
                EdgeAgent::new(id, fc, guard, drone_session, 0.5, Duration::from_millis(25));
            agent.run_demo_mission(alt, wps).await
        }));
    }

    for h in handles {
        h.await??;
    }

    // Allow final Zenoh samples to flush into recorder, then stop observer cleanly.
    tokio::time::sleep(Duration::from_millis(200)).await;
    observer_handle.abort();
    let _ = observer_handle.await;

    let total_entities = store.lock().map(|s| s.len()).unwrap_or(0);
    let recorded_frames = {
        let rec = Arc::try_unwrap(recorder)
            .map_err(|_| anyhow::anyhow!("recorder still referenced"))?
            .into_inner()
            .map_err(|_| anyhow::anyhow!("recorder lock poisoned"))?;
        rec.finish()?
    };

    let file_size = std::fs::metadata(&mcap_path)?.len();
    info!(
        entities_tracked = total_entities,
        mcap_frames = recorded_frames,
        mcap_bytes = file_size,
        mcap_path = %mcap_path.display(),
        "Phase 0 Demo Complete! All 3 drones completed deconflicted missions and logged MCAP replay."
    );

    Ok(())
}
