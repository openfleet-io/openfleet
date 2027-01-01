//! Signed air-gapped A/B OTA software update engine for OpenFleet edge nodes.
//!
//! Designed for DDIL / internet-free field deployments (Jetson Orin Nano, Raspberry Pi 5):
//! 1. Release bundles are signed offline by a Base Station or release authority using Ed25519.
//! 2. Companion computers verify the Ed25519 signature and SHA-256 payload digest prior to staging.
//! 3. `AbSlotManager` writes the verified binary into the inactive slot (`slot_a` or `slot_b`),
//!    flips `active_slot.json` with `pending_health_check = true`, and automatically rolls back
//!    to the previous known-good slot if the newly booted agent fails to call `confirm_healthy()`.

use std::fs;
use std::path::{Path, PathBuf};

use ed25519_dalek::{Signature, Signer, SigningKey, Verifier, VerifyingKey};
use serde::{Deserialize, Serialize};
use sha2::{Digest, Sha256};
use thiserror::Error;

/// Errors returned during OTA manifest signing, verification, or A/B slot transitions.
#[derive(Debug, Error)]
pub enum OtaError {
    #[error("I/O error: {0}")]
    Io(#[from] std::io::Error),
    #[error("JSON serialization error: {0}")]
    Json(#[from] serde_json::Error),
    #[error("invalid hex encoding: {0}")]
    Hex(#[from] hex::FromHexError),
    #[error("invalid Ed25519 signature length or encoding")]
    InvalidSignatureEncoding,
    #[error("Ed25519 signature verification failed")]
    SignatureMismatch,
    #[error("payload size mismatch: manifest={expected} bytes, actual={actual} bytes")]
    SizeMismatch { expected: u64, actual: u64 },
    #[error("SHA-256 digest mismatch: manifest={expected}, actual={actual}")]
    DigestMismatch { expected: String, actual: String },
    #[error("no fallback slot available for rollback")]
    NoRollbackSlot,
}

/// Cryptographically signed metadata describing an air-gapped OTA release artifact.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct OtaManifest {
    pub version: String,
    pub target_arch: String,
    pub binary_name: String,
    pub sha256_hex: String,
    pub size_bytes: u64,
    pub issued_at_ms: u64,
    pub issuer_id: String,
    pub release_notes: String,
    pub ed25519_signature_hex: String,
}

impl OtaManifest {
    /// Deterministic length-separated signing transcript covering every security-critical field.
    pub fn canonical_transcript(&self) -> Vec<u8> {
        let mut buf = Vec::with_capacity(256);
        buf.extend_from_slice(b"openfleet-ota-v1\0");
        buf.extend_from_slice(self.version.as_bytes());
        buf.push(0);
        buf.extend_from_slice(self.target_arch.as_bytes());
        buf.push(0);
        buf.extend_from_slice(self.binary_name.as_bytes());
        buf.push(0);
        buf.extend_from_slice(self.sha256_hex.as_bytes());
        buf.push(0);
        buf.extend_from_slice(&self.size_bytes.to_le_bytes());
        buf.extend_from_slice(&self.issued_at_ms.to_le_bytes());
        buf.extend_from_slice(self.issuer_id.as_bytes());
        buf.push(0);
        buf.extend_from_slice(self.release_notes.as_bytes());
        buf
    }
}

/// Computes lowercase hex SHA-256 digest of a binary payload.
pub fn sha256_hex(payload: &[u8]) -> String {
    let mut hasher = Sha256::new();
    hasher.update(payload);
    hex::encode(hasher.finalize())
}

/// Builds and signs an `OtaManifest` for a release binary payload using an Ed25519 signing key.
#[allow(clippy::too_many_arguments)]
pub fn sign_ota_bundle(
    version: impl Into<String>,
    target_arch: impl Into<String>,
    binary_name: impl Into<String>,
    issuer_id: impl Into<String>,
    release_notes: impl Into<String>,
    issued_at_ms: u64,
    payload: &[u8],
    signing_key: &SigningKey,
) -> OtaManifest {
    let mut manifest = OtaManifest {
        version: version.into(),
        target_arch: target_arch.into(),
        binary_name: binary_name.into(),
        sha256_hex: sha256_hex(payload),
        size_bytes: payload.len() as u64,
        issued_at_ms,
        issuer_id: issuer_id.into(),
        release_notes: release_notes.into(),
        ed25519_signature_hex: String::new(),
    };
    let sig: Signature = signing_key.sign(&manifest.canonical_transcript());
    manifest.ed25519_signature_hex = hex::encode(sig.to_bytes());
    manifest
}

/// Verifies an `OtaManifest` signature against `verifying_key`, plus exact payload size & SHA-256.
pub fn verify_manifest_and_payload(
    manifest: &OtaManifest,
    payload: &[u8],
    verifying_key: &VerifyingKey,
) -> Result<(), OtaError> {
    let sig_bytes = hex::decode(&manifest.ed25519_signature_hex)?;
    let sig_arr: [u8; 64] = sig_bytes
        .try_into()
        .map_err(|_| OtaError::InvalidSignatureEncoding)?;
    let sig = Signature::from_bytes(&sig_arr);
    verifying_key
        .verify(&manifest.canonical_transcript(), &sig)
        .map_err(|_| OtaError::SignatureMismatch)?;

    let actual_size = payload.len() as u64;
    if actual_size != manifest.size_bytes {
        return Err(OtaError::SizeMismatch {
            expected: manifest.size_bytes,
            actual: actual_size,
        });
    }

    let actual_hash = sha256_hex(payload);
    if actual_hash != manifest.sha256_hex {
        return Err(OtaError::DigestMismatch {
            expected: manifest.sha256_hex.clone(),
            actual: actual_hash,
        });
    }

    Ok(())
}

/// Physical A/B installation slot on an onboard companion computer.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum AbSlot {
    SlotA,
    SlotB,
}

impl AbSlot {
    pub fn other(self) -> Self {
        match self {
            AbSlot::SlotA => AbSlot::SlotB,
            AbSlot::SlotB => AbSlot::SlotA,
        }
    }

    pub fn dir_name(self) -> &'static str {
        match self {
            AbSlot::SlotA => "slot_a",
            AbSlot::SlotB => "slot_b",
        }
    }
}

/// Persistent A/B boot metadata stored in `<root>/active_slot.json`.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct AbSlotState {
    pub active_slot: AbSlot,
    pub active_version: String,
    pub previous_slot: Option<AbSlot>,
    pub previous_version: Option<String>,
    pub pending_health_check: bool,
    pub last_rollback_reason: Option<String>,
}

/// Atomic A/B slot manager supporting staging, activation, health confirmation, and rollback.
pub struct AbSlotManager {
    root: PathBuf,
}

impl AbSlotManager {
    /// Initializes or opens an A/B OTA root directory.
    pub fn open(root: impl AsRef<Path>, initial_version: &str) -> Result<Self, OtaError> {
        let root = root.as_ref().to_path_buf();
        fs::create_dir_all(root.join(AbSlot::SlotA.dir_name()))?;
        fs::create_dir_all(root.join(AbSlot::SlotB.dir_name()))?;
        let mgr = Self { root };
        if !mgr.state_path().exists() {
            let init = AbSlotState {
                active_slot: AbSlot::SlotA,
                active_version: initial_version.to_string(),
                previous_slot: None,
                previous_version: None,
                pending_health_check: false,
                last_rollback_reason: None,
            };
            mgr.write_state_atomic(&init)?;
        }
        Ok(mgr)
    }

    fn state_path(&self) -> PathBuf {
        self.root.join("active_slot.json")
    }

    pub fn state(&self) -> Result<AbSlotState, OtaError> {
        let raw = fs::read_to_string(self.state_path())?;
        Ok(serde_json::from_str(&raw)?)
    }

    fn write_state_atomic(&self, state: &AbSlotState) -> Result<(), OtaError> {
        let tmp = self.root.join("active_slot.json.tmp");
        let json = serde_json::to_string_pretty(state)?;
        fs::write(&tmp, json)?;
        fs::rename(&tmp, self.state_path())?;
        Ok(())
    }

    /// Verifies the signed bundle, stages the binary into the inactive slot, and atomically flips
    /// `active_slot.json` into `pending_health_check = true`.
    pub fn stage_and_activate(
        &self,
        manifest: &OtaManifest,
        payload: &[u8],
        verifying_key: &VerifyingKey,
    ) -> Result<(AbSlotState, PathBuf), OtaError> {
        verify_manifest_and_payload(manifest, payload, verifying_key)?;
        let current = self.state()?;
        let target_slot = current.active_slot.other();
        let target_dir = self.root.join(target_slot.dir_name());
        fs::create_dir_all(&target_dir)?;

        let tmp_bin = target_dir.join(format!("{}.staging", manifest.binary_name));
        let final_bin = target_dir.join(&manifest.binary_name);
        fs::write(&tmp_bin, payload)?;
        fs::rename(&tmp_bin, &final_bin)?;
        fs::write(
            target_dir.join("manifest.json"),
            serde_json::to_string_pretty(manifest)?,
        )?;

        let next = AbSlotState {
            active_slot: target_slot,
            active_version: manifest.version.clone(),
            previous_slot: Some(current.active_slot),
            previous_version: Some(current.active_version),
            pending_health_check: true,
            last_rollback_reason: None,
        };
        self.write_state_atomic(&next)?;
        Ok((next, final_bin))
    }

    /// Marks the currently booted slot healthy, clearing the rollback latch.
    pub fn confirm_healthy(&self) -> Result<AbSlotState, OtaError> {
        let mut st = self.state()?;
        st.pending_health_check = false;
        self.write_state_atomic(&st)?;
        Ok(st)
    }

    /// Called by the watchdog/supervisor on boot if a pending slot crashed or failed health checks.
    pub fn rollback_if_unconfirmed(&self, reason: &str) -> Result<AbSlotState, OtaError> {
        let st = self.state()?;
        if !st.pending_health_check {
            return Ok(st);
        }
        let prev_slot = st.previous_slot.ok_or(OtaError::NoRollbackSlot)?;
        let prev_ver = st.previous_version.ok_or(OtaError::NoRollbackSlot)?;
        let rolled = AbSlotState {
            active_slot: prev_slot,
            active_version: prev_ver,
            previous_slot: Some(st.active_slot),
            previous_version: Some(st.active_version),
            pending_health_check: false,
            last_rollback_reason: Some(reason.to_string()),
        };
        self.write_state_atomic(&rolled)?;
        Ok(rolled)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn test_signing_key() -> SigningKey {
        SigningKey::from_bytes(&[42u8; 32])
    }

    #[test]
    fn signs_verifies_and_rejects_tampered_ota_payload() {
        let sk = test_signing_key();
        let vk = sk.verifying_key();
        let binary = b"\x7fELF-mock-aarch64-fleet-edge-agent-v0.6";

        let manifest = sign_ota_bundle(
            "0.6.0",
            "aarch64-unknown-linux-gnu",
            "fleet-edge-agent",
            "base-alpha",
            "ADS-B DAA + NFZ visibility-graph detours",
            1_798_760_000_000,
            binary,
            &sk,
        );

        assert!(verify_manifest_and_payload(&manifest, binary, &vk).is_ok());

        // Single-bit payload tampering must fail SHA-256 verification.
        let mut tampered = binary.to_vec();
        tampered[10] ^= 0x01;
        assert!(matches!(
            verify_manifest_and_payload(&manifest, &tampered, &vk),
            Err(OtaError::DigestMismatch { .. })
        ));

        // Version downgrade / manifest tampering must fail Ed25519 signature verification.
        let mut bad_manifest = manifest.clone();
        bad_manifest.version = "0.5.9".into();
        assert!(matches!(
            verify_manifest_and_payload(&bad_manifest, binary, &vk),
            Err(OtaError::SignatureMismatch)
        ));
    }

    #[test]
    fn ab_slot_manager_stages_switches_confirms_and_rolls_back_on_unhealthy_boot() {
        let sk = test_signing_key();
        let vk = sk.verifying_key();
        let dir = std::env::temp_dir().join(format!("openfleet_ota_test_{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);

        let mgr = AbSlotManager::open(&dir, "0.5.0").expect("open ota root");
        assert_eq!(mgr.state().unwrap().active_slot, AbSlot::SlotA);

        // Stage v0.6.0 into SlotB.
        let payload_v6 = b"elf-v0.6.0-payload";
        let m6 = sign_ota_bundle(
            "0.6.0",
            "aarch64-unknown-linux-gnu",
            "fleet-edge-agent",
            "base-alpha",
            "Stable v0.6.0",
            1_798_760_000_000,
            payload_v6,
            &sk,
        );
        let (st6, bin_path) = mgr.stage_and_activate(&m6, payload_v6, &vk).unwrap();
        assert_eq!(st6.active_slot, AbSlot::SlotB);
        assert!(st6.pending_health_check);
        assert!(bin_path.exists());

        // Confirm v0.6.0 healthy.
        let confirmed = mgr.confirm_healthy().unwrap();
        assert!(!confirmed.pending_health_check);
        assert_eq!(confirmed.active_version, "0.6.0");

        // Stage buggy v0.7.0 into SlotA, simulate watchdog detecting crash -> rollback to SlotB v0.6.0!
        let payload_v7 = b"elf-v0.7.0-bad-boot";
        let m7 = sign_ota_bundle(
            "0.7.0",
            "aarch64-unknown-linux-gnu",
            "fleet-edge-agent",
            "base-alpha",
            "Experimental v0.7.0",
            1_798_760_100_000,
            payload_v7,
            &sk,
        );
        let (st7, _) = mgr.stage_and_activate(&m7, payload_v7, &vk).unwrap();
        assert_eq!(st7.active_slot, AbSlot::SlotA);
        assert!(st7.pending_health_check);

        let rolled = mgr
            .rollback_if_unconfirmed("edge-agent exited before health ping")
            .unwrap();
        assert_eq!(rolled.active_slot, AbSlot::SlotB);
        assert_eq!(rolled.active_version, "0.6.0");
        assert!(!rolled.pending_health_check);
        assert!(rolled.last_rollback_reason.is_some());

        let _ = fs::remove_dir_all(&dir);
    }
}
