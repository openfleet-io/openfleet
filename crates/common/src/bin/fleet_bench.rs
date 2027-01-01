//! OpenFleet 50-Drone & 100-Drone Swarm Scale Benchmark (`fleet-bench`).
//!
//! Measures real wall-clock throughput and microsecond latency for:
//! 1. Protobuf + AEAD (`ChaCha20-Poly1305` and `AES-256-GCM`) roundtrip frames/sec
//! 2. Ed25519 command sign + verify + `ReplayGuard` throughput
//! 3. Partition-tolerant CRDT `EntityStore::merge` at 50 and 100 concurrent agents
//! 4. Decentralized CBBA lane self-healing under 20% simultaneous attrition
//! 5. 2D Visibility-Graph NFZ Detour Pathfinder (`route_around_keep_out_zones`)
//! 6. 3-Drone RF Jammer Gauss-Newton TDOA/Range Triangulation

use std::collections::HashMap;
use std::time::Instant;

use ed25519_dalek::SigningKey;
use fleet_common::auth::{CommandSigner, CommandVerifier, Ed25519KeyringVerifier, Ed25519Signer};
use fleet_common::cbba::{reallocate_unclaimed_lanes, CbbaBidder, SearchBundle};
use fleet_common::emitter::{triangulate_rf_emitter, EmitterObservation};
use fleet_common::geo::GeoOrigin;
use fleet_common::planner::route_around_keep_out_zones;
use fleet_common::security::{generate_payload_cipher, CipherSuite, ReplayGuard};
use fleet_common::store::EntityStore;
use fleet_proto::command_payload::Command;
use fleet_proto::{
    CommandPayload, Entity, FlightMode, FlightStatus, HoldCommand, LocalEnuPosition, Pose,
    PowerState, VehicleCapability, Wgs84Position,
};
use prost::Message;
use rand::rngs::OsRng;

fn make_drone_entity(idx: usize, origin: GeoOrigin, ts_ms: u64) -> Entity {
    let angle = (idx as f64) * 0.25;
    let enu = LocalEnuPosition {
        east_m: 150.0 * angle.cos(),
        north_m: 150.0 * angle.sin(),
        up_m: 35.0 + (idx % 6) as f64 * 10.0,
    };
    Entity {
        id: format!("drone-{idx}"),
        updated_hlc_ms: ts_ms,
        updated_hlc_counter: idx as u32,
        origin_node_id: format!("drone-{idx}"),
        pose: Some(Pose {
            global: Some(origin.enu_to_wgs84(&enu)),
            local_enu: Some(enu),
            heading_deg: (idx as f64 * 17.0) % 360.0,
            position_std_m: 1.2,
            nav_source: 2,
        }),
        capability: Some(VehicleCapability::default()),
        power: Some(PowerState {
            battery_pct: 85.0 - (idx % 20) as f64,
            remaining_wh: 90.0,
            required_rtb_wh: 15.0,
            time_to_rtb_s: 900.0,
            ..Default::default()
        }),
        flight_status: Some(FlightStatus {
            mode: FlightMode::Search as i32,
            armed: true,
            geofence_ok: true,
            remote_id_ok: true,
            status_note: "nominal".into(),
        }),
        ..Default::default()
    }
}

fn bench_aead(suite: CipherSuite, origin: GeoOrigin, n_frames: usize) -> (f64, f64) {
    let cipher = generate_payload_cipher(suite);
    let sample = make_drone_entity(1, origin, 1_798_760_000_000);
    let aad = b"fleet/v1/entities/drone-1";

    let t0 = Instant::now();
    for _ in 0..n_frames {
        let raw = sample.encode_to_vec();
        let ct = cipher.encrypt(aad, &raw).expect("encrypt");
        let pt = cipher.decrypt(aad, &ct).expect("decrypt");
        let _decoded = Entity::decode(pt.as_slice()).expect("decode");
    }
    let elapsed_s = t0.elapsed().as_secs_f64();
    let fps = n_frames as f64 / elapsed_s;
    let us_per_frame = (elapsed_s * 1_000_000.0) / n_frames as f64;
    (fps, us_per_frame)
}

fn bench_ed25519(n_cmds: usize) -> (f64, f64) {
    let sk = SigningKey::generate(&mut OsRng);
    let mut keys = HashMap::new();
    keys.insert("base-alpha".to_string(), sk.verifying_key());
    let signer = Ed25519Signer::new(sk);
    let verifier = Ed25519KeyringVerifier::new(keys);
    let mut replay = ReplayGuard::default_tactical();
    let payload = CommandPayload {
        command: Some(Command::Hold(HoldCommand {})),
    };
    let now_ms = 1_798_760_000_000u64;

    let t0 = Instant::now();
    for i in 1..=(n_cmds as u64) {
        let signed = signer.sign_command(
            format!("cmd-{i}"),
            "drone-1".into(),
            "base-alpha".into(),
            1,
            now_ms,
            i,
            &payload,
        );
        verifier.verify_command(&signed).expect("verify");
        replay
            .check_and_record(
                &signed.issuer_base_id,
                signed.issued_at_ms,
                signed.nonce,
                now_ms,
            )
            .expect("replay");
    }
    let elapsed_s = t0.elapsed().as_secs_f64();
    let cps = n_cmds as f64 / elapsed_s;
    let us_per_cmd = (elapsed_s * 1_000_000.0) / n_cmds as f64;
    (cps, us_per_cmd)
}

fn bench_crdt_and_cbba(swarm_size: usize, origin: GeoOrigin) -> (f64, f64, usize) {
    let mut store = EntityStore::new();
    let base_ts = 1_798_760_000_000u64;
    let entities: Vec<Entity> = (1..=swarm_size)
        .map(|i| make_drone_entity(i, origin, base_ts + i as u64))
        .collect();

    let t_merge = Instant::now();
    for _ in 0..10 {
        for e in &entities {
            store.merge(e.clone());
        }
    }
    let merge_tick_us = t_merge.elapsed().as_secs_f64() * 1_000_000.0 / 10.0;

    // Arm 2 search lanes per drone, then simulate 20% simultaneous attrition!
    let mut bundles: Vec<SearchBundle> = (0..(swarm_size * 2))
        .map(|idx| SearchBundle {
            lane_id: idx,
            owner_drone_id: Some(format!("drone-{}", (idx % swarm_size) + 1)),
            completed: false,
            waypoints: vec![
                Wgs84Position {
                    lat_deg: 37.428,
                    lon_deg: -122.170,
                    alt_amsl_m: 70.0,
                    alt_rel_m: 40.0,
                },
                Wgs84Position {
                    lat_deg: 37.430,
                    lon_deg: -122.166,
                    alt_amsl_m: 70.0,
                    alt_rel_m: 40.0,
                },
            ],
        })
        .collect();

    let lost_count = swarm_size / 5;
    let survivors: Vec<CbbaBidder> = ((lost_count + 1)..=swarm_size)
        .map(|i| CbbaBidder {
            drone_id: format!("drone-{i}"),
            usable_wh: 75.0 - (i % 15) as f64,
            current_load: 2,
        })
        .collect();

    let t_cbba = Instant::now();
    let healed_map = reallocate_unclaimed_lanes(&mut bundles, &survivors);
    let cbba_us = t_cbba.elapsed().as_secs_f64() * 1_000_000.0;
    assert!(!healed_map.is_empty());
    (merge_tick_us, cbba_us, lost_count * 2)
}

fn bench_nfz_detour(iters: usize) -> f64 {
    let nfz = vec![(100.0, 40.0), (220.0, 40.0), (220.0, 180.0), (100.0, 180.0)];
    let start = LocalEnuPosition {
        east_m: 0.0,
        north_m: 110.0,
        up_m: 45.0,
    };
    let goal = LocalEnuPosition {
        east_m: 320.0,
        north_m: 110.0,
        up_m: 45.0,
    };
    let t0 = Instant::now();
    for _ in 0..iters {
        let path = route_around_keep_out_zones(start, goal, std::slice::from_ref(&nfz), 15.0);
        assert!(path.len() >= 3);
    }
    t0.elapsed().as_secs_f64() * 1_000_000.0 / iters as f64
}

fn bench_jammer_tdoa(iters: usize) -> f64 {
    let obs = vec![
        EmitterObservation {
            observer_id: "drone-1".into(),
            observer_enu: LocalEnuPosition {
                east_m: 40.0,
                north_m: 60.0,
                up_m: 45.0,
            },
            slant_range_m: 221.0,
            weight: 1.0,
        },
        EmitterObservation {
            observer_id: "drone-2".into(),
            observer_enu: LocalEnuPosition {
                east_m: 340.0,
                north_m: 80.0,
                up_m: 55.0,
            },
            slant_range_m: 173.0,
            weight: 1.0,
        },
        EmitterObservation {
            observer_id: "drone-3".into(),
            observer_enu: LocalEnuPosition {
                east_m: 190.0,
                north_m: 330.0,
                up_m: 65.0,
            },
            slant_range_m: 161.0,
            weight: 1.0,
        },
    ];
    let t0 = Instant::now();
    for _ in 0..iters {
        let fix = triangulate_rf_emitter(&obs).expect("fix");
        assert!(fix.contributing_ids.len() == 3);
    }
    t0.elapsed().as_secs_f64() * 1_000_000.0 / iters as f64
}

fn main() {
    let origin = GeoOrigin::new(37.4275, -122.1697, 30.0);
    let (chacha_fps, chacha_us) = bench_aead(CipherSuite::ChaCha20Poly1305, origin, 20_000);
    let (aes_fps, aes_us) = bench_aead(CipherSuite::Aes256Gcm, origin, 20_000);
    let (ed_cps, ed_us) = bench_ed25519(2_000);
    let (merge50_us, cbba50_us, moved50) = bench_crdt_and_cbba(50, origin);
    let (merge100_us, cbba100_us, moved100) = bench_crdt_and_cbba(100, origin);
    let nfz_us = bench_nfz_detour(2_000);
    let tdoa_us = bench_jammer_tdoa(5_000);

    println!("=== OpenFleet Swarm Scale Benchmark (Release Pure Rust) ===");
    println!(
        "AEAD ChaCha20-Poly1305 + Protobuf RT : {:>9.0} frames/sec ({:.2} us/frame)",
        chacha_fps, chacha_us
    );
    println!(
        "AEAD AES-256-GCM + Protobuf RT       : {:>9.0} frames/sec ({:.2} us/frame)",
        aes_fps, aes_us
    );
    println!(
        "Ed25519 Sign+Verify+ReplayGuard      : {:>9.0} cmds/sec   ({:.2} us/cmd)",
        ed_cps, ed_us
    );
    println!(
        "50-Drone CRDT Full-Fleet Merge       : {:>9.2} us/tick    (CBBA 20% attrition: {:.2} us, {} lanes healed)",
        merge50_us, cbba50_us, moved50
    );
    println!(
        "100-Drone CRDT Full-Fleet Merge      : {:>9.2} us/tick    (CBBA 20% attrition: {:.2} us, {} lanes healed)",
        merge100_us, cbba100_us, moved100
    );
    println!(
        "2D Visibility-Graph NFZ Detour       : {:>9.2} us/route",
        nfz_us
    );
    println!(
        "3-Drone RF Jammer TDOA Multilateration: {:>8.2} us/solve",
        tdoa_us
    );
}
