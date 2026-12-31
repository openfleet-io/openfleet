use std::fs;
use std::path::PathBuf;

use anyhow::Result;
use clap::Parser;
use fleet_common::security::{CipherSuite, MissionKeyBundle};

#[derive(Parser, Debug)]
#[command(
    name = "fleet-keygen",
    about = "Offline Mission Key Provisioner (Ed25519 + ChaCha20-Poly1305 AEAD, zero cloud CA)"
)]
struct Args {
    #[arg(long, default_value = "mission-001")]
    mission_id: String,

    #[arg(long, default_value = "base-alpha,base-bravo")]
    bases: String,

    #[arg(long, default_value = "drone-1,drone-2,drone-3,drone-4")]
    drones: String,

    #[arg(long, default_value_t = 24)]
    ttl_hours: u64,

    /// Payload cipher suite: `chacha20`, `aes256gcm`, or `noop` (for hardware-encrypted radios).
    #[arg(long, default_value = "chacha20")]
    cipher: String,

    #[arg(long, default_value = "logs/mission_keys.json")]
    out: PathBuf,
}

fn main() -> Result<()> {
    let args = Args::parse();
    let bases: Vec<String> = args
        .bases
        .split(',')
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty())
        .collect();
    let drones: Vec<String> = args
        .drones
        .split(',')
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty())
        .collect();

    let suite = CipherSuite::parse_name(&args.cipher)?;
    let bundle = MissionKeyBundle::generate_with_suite(
        &args.mission_id,
        &bases,
        &drones,
        args.ttl_hours,
        suite,
    );
    if let Some(parent) = args.out.parent() {
        fs::create_dir_all(parent)?;
    }
    fs::write(&args.out, serde_json::to_string_pretty(&bundle)?)?;

    println!(
        "Generated offline Mission Key Bundle '{}' -> {} (bases={}, drones={}, ttl={}h, cipher={}, sig={})",
        bundle.mission_id,
        args.out.display(),
        bases.len(),
        drones.len(),
        args.ttl_hours,
        suite.display_name(),
        bundle.signature_suite
    );
    Ok(())
}
