//! CLI utility for signing, verifying, staging, confirming, and rolling back
//! air-gapped OpenFleet A/B OTA software bundles on field companion computers.

use std::fs;
use std::path::PathBuf;
use std::time::{SystemTime, UNIX_EPOCH};

use anyhow::{anyhow, Result};
use clap::{Parser, Subcommand};
use ed25519_dalek::{SigningKey, VerifyingKey};
use fleet_ota::{sign_ota_bundle, verify_manifest_and_payload, AbSlotManager, OtaManifest};

#[derive(Parser, Debug)]
#[command(
    name = "fleet-ota-cli",
    about = "OpenFleet signed air-gapped A/B OTA bundler and edge slot manager"
)]
struct Cli {
    #[command(subcommand)]
    cmd: Command,
}

#[derive(Subcommand, Debug)]
enum Command {
    /// Sign a release binary with an Ed25519 private key (32-byte hex) and write manifest JSON.
    Sign {
        #[arg(long)]
        binary: PathBuf,
        #[arg(long)]
        version: String,
        #[arg(long, default_value = "aarch64-unknown-linux-gnu")]
        arch: String,
        #[arg(long, default_value = "base-alpha")]
        issuer: String,
        #[arg(long, default_value = "Air-gapped OpenFleet release")]
        notes: String,
        #[arg(long)]
        signing_key_hex: String,
        #[arg(long)]
        out_manifest: PathBuf,
    },
    /// Verify a signed OTA manifest and binary payload against an Ed25519 public key (32-byte hex).
    Verify {
        #[arg(long)]
        manifest: PathBuf,
        #[arg(long)]
        binary: PathBuf,
        #[arg(long)]
        verifying_key_hex: String,
    },
    /// Verify, stage into the inactive A/B slot, and flip active_slot.json with pending health check.
    Stage {
        #[arg(long)]
        ota_root: PathBuf,
        #[arg(long)]
        manifest: PathBuf,
        #[arg(long)]
        binary: PathBuf,
        #[arg(long)]
        verifying_key_hex: String,
    },
    /// Mark the currently booted A/B slot healthy (called by fleet-edge-agent after startup).
    Confirm {
        #[arg(long)]
        ota_root: PathBuf,
    },
    /// Roll back to the previous known-good A/B slot if the pending slot failed to confirm healthy.
    Rollback {
        #[arg(long)]
        ota_root: PathBuf,
        #[arg(long, default_value = "watchdog_timeout")]
        reason: String,
    },
    /// Print current A/B slot state JSON.
    Status {
        #[arg(long)]
        ota_root: PathBuf,
    },
}

fn decode_key_32(hex_str: &str) -> Result<[u8; 32]> {
    let bytes = hex::decode(hex_str.trim())?;
    bytes
        .try_into()
        .map_err(|_| anyhow!("expected 32-byte (64 hex char) Ed25519 key"))
}

fn main() -> Result<()> {
    let cli = Cli::parse();
    match cli.cmd {
        Command::Sign {
            binary,
            version,
            arch,
            issuer,
            notes,
            signing_key_hex,
            out_manifest,
        } => {
            let sk = SigningKey::from_bytes(&decode_key_32(&signing_key_hex)?);
            let payload = fs::read(&binary)?;
            let bin_name = binary
                .file_name()
                .and_then(|n| n.to_str())
                .unwrap_or("fleet-edge-agent");
            let now_ms = SystemTime::now()
                .duration_since(UNIX_EPOCH)
                .unwrap_or_default()
                .as_millis() as u64;
            let manifest = sign_ota_bundle(
                version, arch, bin_name, issuer, notes, now_ms, &payload, &sk,
            );
            fs::write(&out_manifest, serde_json::to_string_pretty(&manifest)?)?;
            println!(
                "Signed {} ({} bytes, sha256={}) -> {}",
                bin_name,
                manifest.size_bytes,
                &manifest.sha256_hex[..16],
                out_manifest.display()
            );
        }
        Command::Verify {
            manifest,
            binary,
            verifying_key_hex,
        } => {
            let vk = VerifyingKey::from_bytes(&decode_key_32(&verifying_key_hex)?)?;
            let m: OtaManifest = serde_json::from_str(&fs::read_to_string(&manifest)?)?;
            let payload = fs::read(&binary)?;
            verify_manifest_and_payload(&m, &payload, &vk)?;
            println!(
                "OK: verified {} v{} ({} bytes, Ed25519+SHA256 valid)",
                m.binary_name, m.version, m.size_bytes
            );
        }
        Command::Stage {
            ota_root,
            manifest,
            binary,
            verifying_key_hex,
        } => {
            let vk = VerifyingKey::from_bytes(&decode_key_32(&verifying_key_hex)?)?;
            let m: OtaManifest = serde_json::from_str(&fs::read_to_string(&manifest)?)?;
            let payload = fs::read(&binary)?;
            let mgr = AbSlotManager::open(&ota_root, "0.0.0")?;
            let (st, path) = mgr.stage_and_activate(&m, &payload, &vk)?;
            println!(
                "Staged v{} into {:?} ({}); pending_health_check={}",
                st.active_version,
                st.active_slot,
                path.display(),
                st.pending_health_check
            );
        }
        Command::Confirm { ota_root } => {
            let mgr = AbSlotManager::open(&ota_root, "0.0.0")?;
            let st = mgr.confirm_healthy()?;
            println!("{}", serde_json::to_string_pretty(&st)?);
        }
        Command::Rollback { ota_root, reason } => {
            let mgr = AbSlotManager::open(&ota_root, "0.0.0")?;
            let st = mgr.rollback_if_unconfirmed(&reason)?;
            println!("{}", serde_json::to_string_pretty(&st)?);
        }
        Command::Status { ota_root } => {
            let mgr = AbSlotManager::open(&ota_root, "0.0.0")?;
            println!("{}", serde_json::to_string_pretty(&mgr.state()?)?);
        }
    }
    Ok(())
}
