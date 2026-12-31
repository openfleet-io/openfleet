use std::collections::HashMap;

use ed25519_dalek::{Signature, Signer, SigningKey, Verifier, VerifyingKey};
use fleet_proto::{CommandPayload, SignedCommand};
use prost::Message;
use thiserror::Error;

/// Canonical suite name for the default Open-Core Ed25519 authenticator.
pub const ED25519_SUITE: &str = "ed25519";

#[derive(Debug, Error)]
pub enum AuthError {
    #[error("invalid signature encoding")]
    InvalidSignatureEncoding,
    #[error("signature verification failed")]
    VerificationFailed,
    #[error("unknown command issuer '{0}'")]
    UnknownIssuer(String),
    #[error("signature suite mismatch: expected '{expected}', got '{actual}'")]
    SuiteMismatch { expected: String, actual: String },
    #[error("failed to decode command payload: {0}")]
    DecodeError(#[from] prost::DecodeError),
}

/// Pluggable command signer abstraction for Base Stations.
///
/// Ships with [`Ed25519Signer`] in Open Core; enterprise or defense extensions can
/// implement this trait for ECDSA P-256/P-384 (FIPS/CNSA), TPM/PKCS#11 HSM keys,
/// or post-quantum ML-DSA (Dilithium) signatures without touching mission or gateway logic.
pub trait CommandSigner: Send + Sync {
    /// Suite identifier embedded in [`SignedCommand::signature_suite`].
    fn suite_name(&self) -> &'static str;

    /// Signs `payload` for `target_drone_id` under `issuer_base_id` and `lease_epoch`.
    #[allow(clippy::too_many_arguments)]
    fn sign_command(
        &self,
        command_id: String,
        target_drone_id: String,
        issuer_base_id: String,
        lease_epoch: u64,
        issued_at_ms: u64,
        nonce: u64,
        payload: &CommandPayload,
    ) -> SignedCommand;
}

/// Pluggable command verifier abstraction enforced on every aircraft before execution.
pub trait CommandVerifier: Send + Sync {
    /// Human-readable / protocol suite identifier (e.g. `"ed25519"`).
    fn suite_name(&self) -> &'static str;

    /// Verifies cryptographic authenticity and returns the decoded [`CommandPayload`].
    fn verify_command(&self, cmd: &SignedCommand) -> Result<CommandPayload, AuthError>;
}

/// Generates a deterministic signing transcript binding suite, metadata, and payload.
pub fn signing_transcript(cmd: &SignedCommand) -> Vec<u8> {
    let suite = if cmd.signature_suite.is_empty() {
        ED25519_SUITE
    } else {
        cmd.signature_suite.as_str()
    };
    let mut buf = Vec::with_capacity(144 + cmd.payload_bytes.len());
    buf.extend_from_slice(suite.as_bytes());
    buf.push(0);
    buf.extend_from_slice(cmd.command_id.as_bytes());
    buf.push(0);
    buf.extend_from_slice(cmd.target_drone_id.as_bytes());
    buf.push(0);
    buf.extend_from_slice(cmd.issuer_base_id.as_bytes());
    buf.push(0);
    buf.extend_from_slice(&cmd.lease_epoch.to_le_bytes());
    buf.extend_from_slice(&cmd.issued_at_ms.to_le_bytes());
    buf.extend_from_slice(&cmd.nonce.to_le_bytes());
    buf.extend_from_slice(&cmd.payload_bytes);
    buf
}

/// Default Open-Core [`CommandSigner`] backed by Ed25519 (`ed25519-dalek`).
#[derive(Clone)]
pub struct Ed25519Signer {
    signing_key: SigningKey,
}

impl Ed25519Signer {
    pub fn new(signing_key: SigningKey) -> Self {
        Self { signing_key }
    }

    pub fn verifying_key(&self) -> VerifyingKey {
        self.signing_key.verifying_key()
    }
}

impl CommandSigner for Ed25519Signer {
    fn suite_name(&self) -> &'static str {
        ED25519_SUITE
    }

    fn sign_command(
        &self,
        command_id: String,
        target_drone_id: String,
        issuer_base_id: String,
        lease_epoch: u64,
        issued_at_ms: u64,
        nonce: u64,
        payload: &CommandPayload,
    ) -> SignedCommand {
        sign_command(
            &self.signing_key,
            command_id,
            target_drone_id,
            issuer_base_id,
            lease_epoch,
            issued_at_ms,
            nonce,
            payload,
        )
    }
}

/// Default Open-Core [`CommandVerifier`] backed by a map of trusted Base Station Ed25519 public keys.
#[derive(Debug, Clone, Default)]
pub struct Ed25519KeyringVerifier {
    keys: HashMap<String, VerifyingKey>,
}

impl Ed25519KeyringVerifier {
    pub fn new(keys: HashMap<String, VerifyingKey>) -> Self {
        Self { keys }
    }

    pub fn insert(&mut self, base_id: impl Into<String>, key: VerifyingKey) {
        self.keys.insert(base_id.into(), key);
    }
}

impl CommandVerifier for Ed25519KeyringVerifier {
    fn suite_name(&self) -> &'static str {
        ED25519_SUITE
    }

    fn verify_command(&self, cmd: &SignedCommand) -> Result<CommandPayload, AuthError> {
        let suite = if cmd.signature_suite.is_empty() {
            ED25519_SUITE
        } else {
            cmd.signature_suite.as_str()
        };
        if suite != ED25519_SUITE {
            return Err(AuthError::SuiteMismatch {
                expected: ED25519_SUITE.into(),
                actual: suite.into(),
            });
        }
        let vkey = self
            .keys
            .get(&cmd.issuer_base_id)
            .ok_or_else(|| AuthError::UnknownIssuer(cmd.issuer_base_id.clone()))?;
        verify_command(vkey, cmd)
    }
}

/// Signs a [`CommandPayload`] with the issuer base's Ed25519 private key, binding
/// command metadata (`command_id`, `target_drone_id`, `issuer_base_id`, `lease_epoch`,
/// `issued_at_ms`, `nonce`, `signature_suite`) and serialized payload bytes into a canonical transcript.
#[allow(clippy::too_many_arguments)]
pub fn sign_command(
    signing_key: &SigningKey,
    command_id: impl Into<String>,
    target_drone_id: impl Into<String>,
    issuer_base_id: impl Into<String>,
    lease_epoch: u64,
    issued_at_ms: u64,
    nonce: u64,
    payload: &CommandPayload,
) -> SignedCommand {
    let mut cmd = SignedCommand {
        command_id: command_id.into(),
        target_drone_id: target_drone_id.into(),
        issuer_base_id: issuer_base_id.into(),
        lease_epoch,
        issued_at_ms,
        nonce,
        payload_bytes: payload.encode_to_vec(),
        ed25519_signature: Vec::new(),
        signature_suite: ED25519_SUITE.into(),
    };
    let transcript = signing_transcript(&cmd);
    let sig = signing_key.sign(&transcript);
    cmd.ed25519_signature = sig.to_bytes().to_vec();
    cmd
}

/// Verifies an Ed25519 [`SignedCommand`] against `verifying_key` and decodes its [`CommandPayload`].
pub fn verify_command(
    verifying_key: &VerifyingKey,
    cmd: &SignedCommand,
) -> Result<CommandPayload, AuthError> {
    if !cmd.signature_suite.is_empty() && cmd.signature_suite != ED25519_SUITE {
        return Err(AuthError::SuiteMismatch {
            expected: ED25519_SUITE.into(),
            actual: cmd.signature_suite.clone(),
        });
    }
    let sig_bytes: [u8; 64] = cmd
        .ed25519_signature
        .as_slice()
        .try_into()
        .map_err(|_| AuthError::InvalidSignatureEncoding)?;
    let sig = Signature::from_bytes(&sig_bytes);
    let transcript = signing_transcript(cmd);
    verifying_key
        .verify(&transcript, &sig)
        .map_err(|_| AuthError::VerificationFailed)?;
    Ok(CommandPayload::decode(cmd.payload_bytes.as_slice())?)
}

#[cfg(test)]
mod tests {
    use super::*;
    use fleet_proto::{command_payload::Command, ReturnToBaseCommand};
    use rand::rngs::OsRng;

    #[test]
    fn sign_and_verify_command_rejects_tampering() {
        let mut csprng = OsRng;
        let signing_key = SigningKey::generate(&mut csprng);
        let verifying_key = signing_key.verifying_key();

        let payload = CommandPayload {
            command: Some(Command::Rtb(ReturnToBaseCommand {
                reason: "low_energy".into(),
            })),
        };
        let mut signed = sign_command(
            &signing_key,
            "cmd-1",
            "drone-1",
            "base-a",
            1,
            1_700_000_000_000,
            42,
            &payload,
        );

        let decoded = verify_command(&verifying_key, &signed).expect("valid signature");
        assert_eq!(decoded, payload);

        // Tamper with lease epoch -> verification must fail.
        signed.lease_epoch = 99;
        assert!(verify_command(&verifying_key, &signed).is_err());

        // Wrong verifying key must fail.
        let other_key = SigningKey::generate(&mut csprng).verifying_key();
        let fresh = sign_command(
            &signing_key,
            "cmd-2",
            "drone-1",
            "base-a",
            1,
            1_700_000_000_000,
            43,
            &payload,
        );
        assert!(matches!(
            verify_command(&other_key, &fresh),
            Err(AuthError::VerificationFailed)
        ));

        // Truncated signature must fail encoding check.
        let mut bad_sig = fresh;
        bad_sig.ed25519_signature.truncate(32);
        assert!(matches!(
            verify_command(&verifying_key, &bad_sig),
            Err(AuthError::InvalidSignatureEncoding)
        ));
    }

    #[test]
    fn pluggable_signer_and_keyring_verifier_enforce_suite_and_issuer() {
        let mut csprng = OsRng;
        let signer = Ed25519Signer::new(SigningKey::generate(&mut csprng));
        let mut verifier = Ed25519KeyringVerifier::default();
        verifier.insert("base-alpha", signer.verifying_key());

        let payload = CommandPayload {
            command: Some(Command::Rtb(ReturnToBaseCommand {
                reason: "pluggable_test".into(),
            })),
        };
        let mut cmd = signer.sign_command(
            "cmd-p1".into(),
            "drone-1".into(),
            "base-alpha".into(),
            2,
            1_750_000_000_000,
            7,
            &payload,
        );

        assert_eq!(verifier.verify_command(&cmd).expect("valid"), payload);

        // Unknown issuer rejected.
        let mut unknown = cmd.clone();
        unknown.issuer_base_id = "rogue-base".into();
        assert!(matches!(
            verifier.verify_command(&unknown),
            Err(AuthError::UnknownIssuer(_))
        ));

        // Suite downgrade rejected.
        cmd.signature_suite = "none".into();
        assert!(matches!(
            verifier.verify_command(&cmd),
            Err(AuthError::SuiteMismatch { .. })
        ));
    }
}
