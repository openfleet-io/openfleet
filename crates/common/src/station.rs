use std::collections::HashMap;

use anyhow::{bail, Result};
use ed25519_dalek::{Signature, Signer, SigningKey, Verifier, VerifyingKey};
use serde::{Deserialize, Serialize};

/// Distributed ground control station presence broadcast over Zenoh (`fleet/v1/stations/{id}`).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct StationPresence {
    pub station_id: String,
    pub label: String,
    /// `"PRIMARY"` (holds active command authority lease) or `"OBSERVER"` (read-only fenced).
    pub role: String,
    pub lease_epoch: u64,
    /// `[lon_deg, lat_deg, alt_amsl_m]`
    pub pos_wgs: [f64; 3],
    /// `[east_m, north_m, up_m]` relative to mission `GeoOrigin`.
    pub pos_enu: [f64; 3],
    pub rf_range_m: f64,
    pub last_seen_ms: u64,
}

/// Cryptographically signed distributed command authority lease (`fleet/v1/authority/lease`).
///
/// Any station claiming command authority broadcasts an Ed25519-signed lease with a strictly
/// higher monotonic `lease_epoch`. Peer stations verify the signature against the mission
/// keyring and automatically fence themselves into `OBSERVER` mode when superseded.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct SignedAuthorityLease {
    pub holder_base_id: String,
    pub lease_epoch: u64,
    pub issued_at_ms: u64,
    pub reason: String,
    pub signer_base_id: String,
    pub signature_hex: String,
}

fn canonical_lease_bytes(
    holder_base_id: &str,
    lease_epoch: u64,
    issued_at_ms: u64,
    reason: &str,
    signer_base_id: &str,
) -> Vec<u8> {
    let mut buf = Vec::with_capacity(128);
    buf.extend_from_slice(b"openfleet-authority-lease-v1\0");
    buf.extend_from_slice(holder_base_id.as_bytes());
    buf.push(0);
    buf.extend_from_slice(&lease_epoch.to_le_bytes());
    buf.extend_from_slice(&issued_at_ms.to_le_bytes());
    buf.extend_from_slice(reason.as_bytes());
    buf.push(0);
    buf.extend_from_slice(signer_base_id.as_bytes());
    buf
}

pub fn sign_authority_lease(
    signing_key: &SigningKey,
    signer_base_id: impl Into<String>,
    holder_base_id: impl Into<String>,
    lease_epoch: u64,
    issued_at_ms: u64,
    reason: impl Into<String>,
) -> SignedAuthorityLease {
    let signer_base_id = signer_base_id.into();
    let holder_base_id = holder_base_id.into();
    let reason = reason.into();
    let msg = canonical_lease_bytes(
        &holder_base_id,
        lease_epoch,
        issued_at_ms,
        &reason,
        &signer_base_id,
    );
    let sig = signing_key.sign(&msg);
    SignedAuthorityLease {
        holder_base_id,
        lease_epoch,
        issued_at_ms,
        reason,
        signer_base_id,
        signature_hex: hex::encode(sig.to_bytes()),
    }
}

pub fn verify_authority_lease(
    lease: &SignedAuthorityLease,
    base_keys: &HashMap<String, VerifyingKey>,
) -> Result<()> {
    let Some(vk) = base_keys.get(&lease.signer_base_id) else {
        bail!("unknown lease signer '{}'", lease.signer_base_id);
    };
    let sig_bytes = hex::decode(&lease.signature_hex)?;
    let sig_arr: [u8; 64] = sig_bytes
        .try_into()
        .map_err(|_| anyhow::anyhow!("invalid Ed25519 signature length"))?;
    let sig = Signature::from_bytes(&sig_arr);
    let msg = canonical_lease_bytes(
        &lease.holder_base_id,
        lease.lease_epoch,
        lease.issued_at_ms,
        &lease.reason,
        &lease.signer_base_id,
    );
    vk.verify(&msg, &sig)
        .map_err(|_| anyhow::anyhow!("authority lease Ed25519 verification failed"))?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use rand::rngs::OsRng;

    #[test]
    fn signed_authority_lease_verifies_and_rejects_tampering() {
        let mut rng = OsRng;
        let sk_alpha = SigningKey::generate(&mut rng);
        let sk_bravo = SigningKey::generate(&mut rng);
        let mut keys = HashMap::new();
        keys.insert("base-alpha".to_string(), sk_alpha.verifying_key());
        keys.insert("base-bravo".to_string(), sk_bravo.verifying_key());

        let mut lease = sign_authority_lease(
            &sk_bravo,
            "base-bravo",
            "base-bravo",
            3,
            1_700_000_000_000,
            "operator_claim",
        );
        verify_authority_lease(&lease, &keys).expect("valid Ed25519 lease must pass");

        // Tampering with lease_epoch must fail verification.
        lease.lease_epoch = 99;
        assert!(verify_authority_lease(&lease, &keys).is_err());

        // Unknown signer must be rejected.
        let rogue = sign_authority_lease(
            &sk_alpha,
            "rogue-station",
            "rogue-station",
            4,
            1_700_000_000_000,
            "spoof",
        );
        assert!(verify_authority_lease(&rogue, &keys).is_err());
    }
}
