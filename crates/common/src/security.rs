use std::collections::{HashMap, HashSet, VecDeque};
use std::sync::Arc;

use aes_gcm::{Aes256Gcm, Key as AesKey, Nonce as AesNonce};
use chacha20poly1305::aead::{Aead, KeyInit, Payload};
use chacha20poly1305::{ChaCha20Poly1305, Key, Nonce};
use ed25519_dalek::{SigningKey, VerifyingKey};
use rand::rngs::OsRng;
use rand::RngCore;
use serde::{Deserialize, Serialize};
use thiserror::Error;

use crate::auth::ED25519_SUITE;
use crate::hlc::now_unix_ms;

/// 2-byte algorithm-agility envelope header: `[suite_id (1B) || key_epoch (1B)]`.
const HEADER_LEN: usize = 2;

#[derive(Debug, Error)]
pub enum SecurityError {
    #[error("wire frame too short to contain header, nonce, and tag")]
    ShortCiphertext,
    #[error("cipher suite mismatch: expected 0x{expected:02x}, got 0x{actual:02x}")]
    SuiteMismatch { expected: u8, actual: u8 },
    #[error("unsupported cipher suite '{0}'")]
    UnsupportedSuite(String),
    #[error("AEAD encryption failed")]
    EncryptFailed,
    #[error("AEAD decryption/authentication failed (tampered payload or wrong AAD/key)")]
    DecryptFailed,
    #[error("command timestamp expired or skewed by {0}ms")]
    StaleTimestamp(i64),
    #[error("replayed command nonce {0} from issuer {1}")]
    ReplayedNonce(u64, String),
    #[error("node {0} has been cryptographically revoked")]
    NodeRevoked(String),
    #[error("invalid key bundle: {0}")]
    InvalidKeyBundle(String),
}

/// Wire identifier for pluggable payload encryption protocols.
///
/// Every encrypted Zenoh frame begins with `[suite_id (1B) || key_epoch (1B)]`
/// authenticated inside the AEAD Associated Data so attackers cannot downgrade suites
/// or alter key epochs in transit.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[repr(u8)]
pub enum CipherSuite {
    /// Plaintext passthrough for deployments where a hardware Type-1 / MANET radio handles link crypto.
    Noop = 0x00,
    /// ChaCha20-Poly1305 AEAD (256-bit key, 96-bit nonce). Default Open-Core software cipher.
    ChaCha20Poly1305 = 0x01,
    /// AES-256-GCM AEAD (256-bit key, 96-bit nonce). FIPS 140-3 compatible enterprise/hardware-accelerated suite.
    Aes256Gcm = 0x02,
}

impl CipherSuite {
    /// Parses a CLI or config suite name (`chacha20`, `aes256gcm`, `noop`, etc.).
    pub fn parse_name(name: &str) -> Result<Self, SecurityError> {
        match name.trim().to_ascii_lowercase().as_str() {
            "chacha20" | "chacha20-poly1305" | "chacha20poly1305" => Ok(Self::ChaCha20Poly1305),
            "aes256gcm" | "aes-256-gcm" | "aes" => Ok(Self::Aes256Gcm),
            "noop" | "none" | "hardware-radio" => Ok(Self::Noop),
            other => Err(SecurityError::UnsupportedSuite(other.to_string())),
        }
    }

    pub fn id(self) -> u8 {
        self as u8
    }

    pub fn display_name(self) -> &'static str {
        match self {
            Self::Noop => "Hardware Link / No-Op Passthrough",
            Self::ChaCha20Poly1305 => "ChaCha20-Poly1305 AEAD",
            Self::Aes256Gcm => "AES-256-GCM AEAD",
        }
    }

    pub fn config_name(self) -> &'static str {
        match self {
            Self::Noop => "noop",
            Self::ChaCha20Poly1305 => "chacha20-poly1305",
            Self::Aes256Gcm => "aes-256-gcm",
        }
    }
}

/// Pluggable application-layer payload encryption trait for Zenoh mesh frames.
///
/// Implement this trait to drop in custom enterprise, FIPS 140-3, HSM/TPM, or
/// post-quantum symmetric ciphers without modifying `LiveEdgeAgent` or `fleet-c2-gateway`.
pub trait PayloadCipher: Send + Sync {
    /// Protocol suite identifier embedded in the 2-byte wire header.
    fn suite(&self) -> CipherSuite;

    /// Human-readable name displayed in C2 security telemetry.
    fn name(&self) -> &'static str {
        self.suite().display_name()
    }

    /// Monotonic key-rotation epoch byte embedded in the wire header.
    fn key_epoch(&self) -> u8 {
        1
    }

    /// Encrypts `plaintext`, binding `aad` (e.g., Zenoh key expression) and header bytes.
    fn encrypt(&self, aad: &[u8], plaintext: &[u8]) -> Result<Vec<u8>, SecurityError>;

    /// Authenticates and decrypts `wire`, rejecting tampered payloads, header downgrades, or AAD swaps.
    fn decrypt(&self, aad: &[u8], wire: &[u8]) -> Result<Vec<u8>, SecurityError>;
}

fn bound_aad(header: [u8; HEADER_LEN], aad: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(HEADER_LEN + aad.len());
    out.extend_from_slice(&header);
    out.extend_from_slice(aad);
    out
}

/// 256-bit ChaCha20-Poly1305 AEAD cipher bound to a Zenoh topic + wire header as Associated Data (AAD).
#[derive(Clone)]
pub struct MissionCipher {
    key_bytes: [u8; 32],
    key_epoch: u8,
}

impl MissionCipher {
    pub fn generate() -> Self {
        let mut key_bytes = [0u8; 32];
        OsRng.fill_bytes(&mut key_bytes);
        Self {
            key_bytes,
            key_epoch: 1,
        }
    }

    pub fn from_bytes(key_bytes: [u8; 32]) -> Self {
        Self {
            key_bytes,
            key_epoch: 1,
        }
    }

    pub fn with_epoch(mut self, key_epoch: u8) -> Self {
        self.key_epoch = key_epoch;
        self
    }

    pub fn key_hex(&self) -> String {
        hex::encode(self.key_bytes)
    }

    /// Encrypts `plaintext` with a random 96-bit nonce and binds `aad` + 2-byte header.
    /// Wire format: `[suite_id (1B) || key_epoch (1B) || 12-byte nonce || ciphertext || 16-byte Poly1305 tag]`.
    pub fn encrypt(&self, aad: &[u8], plaintext: &[u8]) -> Result<Vec<u8>, SecurityError> {
        <Self as PayloadCipher>::encrypt(self, aad, plaintext)
    }

    pub fn decrypt(&self, aad: &[u8], wire: &[u8]) -> Result<Vec<u8>, SecurityError> {
        <Self as PayloadCipher>::decrypt(self, aad, wire)
    }
}

impl PayloadCipher for MissionCipher {
    fn suite(&self) -> CipherSuite {
        CipherSuite::ChaCha20Poly1305
    }

    fn key_epoch(&self) -> u8 {
        self.key_epoch
    }

    fn encrypt(&self, aad: &[u8], plaintext: &[u8]) -> Result<Vec<u8>, SecurityError> {
        let header = [self.suite().id(), self.key_epoch];
        let full_aad = bound_aad(header, aad);
        let cipher = ChaCha20Poly1305::new(Key::from_slice(&self.key_bytes));
        let mut nonce_bytes = [0u8; 12];
        OsRng.fill_bytes(&mut nonce_bytes);
        let nonce = Nonce::from_slice(&nonce_bytes);
        let ct = cipher
            .encrypt(
                nonce,
                Payload {
                    msg: plaintext,
                    aad: &full_aad,
                },
            )
            .map_err(|_| SecurityError::EncryptFailed)?;
        let mut out = Vec::with_capacity(HEADER_LEN + 12 + ct.len());
        out.extend_from_slice(&header);
        out.extend_from_slice(&nonce_bytes);
        out.extend_from_slice(&ct);
        Ok(out)
    }

    fn decrypt(&self, aad: &[u8], wire: &[u8]) -> Result<Vec<u8>, SecurityError> {
        if wire.len() < HEADER_LEN {
            return Err(SecurityError::ShortCiphertext);
        }
        if wire[0] != self.suite().id() {
            return Err(SecurityError::SuiteMismatch {
                expected: self.suite().id(),
                actual: wire[0],
            });
        }
        if wire.len() < HEADER_LEN + 12 + 16 {
            return Err(SecurityError::ShortCiphertext);
        }
        let header = [wire[0], wire[1]];
        let full_aad = bound_aad(header, aad);
        let cipher = ChaCha20Poly1305::new(Key::from_slice(&self.key_bytes));
        let nonce = Nonce::from_slice(&wire[HEADER_LEN..HEADER_LEN + 12]);
        cipher
            .decrypt(
                nonce,
                Payload {
                    msg: &wire[HEADER_LEN + 12..],
                    aad: &full_aad,
                },
            )
            .map_err(|_| SecurityError::DecryptFailed)
    }
}

/// 256-bit AES-256-GCM AEAD cipher (FIPS 140-3 / AES-NI & ARMv8 crypto-accelerated suite).
#[derive(Clone)]
pub struct Aes256GcmCipher {
    key_bytes: [u8; 32],
    key_epoch: u8,
}

impl Aes256GcmCipher {
    pub fn generate() -> Self {
        let mut key_bytes = [0u8; 32];
        OsRng.fill_bytes(&mut key_bytes);
        Self {
            key_bytes,
            key_epoch: 1,
        }
    }

    pub fn from_bytes(key_bytes: [u8; 32]) -> Self {
        Self {
            key_bytes,
            key_epoch: 1,
        }
    }

    pub fn with_epoch(mut self, key_epoch: u8) -> Self {
        self.key_epoch = key_epoch;
        self
    }
}

impl PayloadCipher for Aes256GcmCipher {
    fn suite(&self) -> CipherSuite {
        CipherSuite::Aes256Gcm
    }

    fn key_epoch(&self) -> u8 {
        self.key_epoch
    }

    fn encrypt(&self, aad: &[u8], plaintext: &[u8]) -> Result<Vec<u8>, SecurityError> {
        let header = [self.suite().id(), self.key_epoch];
        let full_aad = bound_aad(header, aad);
        let cipher = Aes256Gcm::new(AesKey::<Aes256Gcm>::from_slice(&self.key_bytes));
        let mut nonce_bytes = [0u8; 12];
        OsRng.fill_bytes(&mut nonce_bytes);
        let nonce = AesNonce::from_slice(&nonce_bytes);
        let ct = cipher
            .encrypt(
                nonce,
                Payload {
                    msg: plaintext,
                    aad: &full_aad,
                },
            )
            .map_err(|_| SecurityError::EncryptFailed)?;
        let mut out = Vec::with_capacity(HEADER_LEN + 12 + ct.len());
        out.extend_from_slice(&header);
        out.extend_from_slice(&nonce_bytes);
        out.extend_from_slice(&ct);
        Ok(out)
    }

    fn decrypt(&self, aad: &[u8], wire: &[u8]) -> Result<Vec<u8>, SecurityError> {
        if wire.len() < HEADER_LEN {
            return Err(SecurityError::ShortCiphertext);
        }
        if wire[0] != self.suite().id() {
            return Err(SecurityError::SuiteMismatch {
                expected: self.suite().id(),
                actual: wire[0],
            });
        }
        if wire.len() < HEADER_LEN + 12 + 16 {
            return Err(SecurityError::ShortCiphertext);
        }
        let header = [wire[0], wire[1]];
        let full_aad = bound_aad(header, aad);
        let cipher = Aes256Gcm::new(AesKey::<Aes256Gcm>::from_slice(&self.key_bytes));
        let nonce = AesNonce::from_slice(&wire[HEADER_LEN..HEADER_LEN + 12]);
        cipher
            .decrypt(
                nonce,
                Payload {
                    msg: &wire[HEADER_LEN + 12..],
                    aad: &full_aad,
                },
            )
            .map_err(|_| SecurityError::DecryptFailed)
    }
}

/// Passthrough [`PayloadCipher`] for hardware-encrypted Type-1 or tactical MANET links
/// where double software encryption is undesired (Ed25519 command signatures still apply).
#[derive(Debug, Clone, Default)]
pub struct NoopCipher;

impl PayloadCipher for NoopCipher {
    fn suite(&self) -> CipherSuite {
        CipherSuite::Noop
    }

    fn encrypt(&self, _aad: &[u8], plaintext: &[u8]) -> Result<Vec<u8>, SecurityError> {
        let mut out = Vec::with_capacity(HEADER_LEN + plaintext.len());
        out.extend_from_slice(&[self.suite().id(), 0]);
        out.extend_from_slice(plaintext);
        Ok(out)
    }

    fn decrypt(&self, _aad: &[u8], wire: &[u8]) -> Result<Vec<u8>, SecurityError> {
        if wire.len() < HEADER_LEN {
            return Err(SecurityError::ShortCiphertext);
        }
        if wire[0] != self.suite().id() {
            return Err(SecurityError::SuiteMismatch {
                expected: self.suite().id(),
                actual: wire[0],
            });
        }
        Ok(wire[HEADER_LEN..].to_vec())
    }
}

/// Constructs a boxed/shared [`PayloadCipher`] from a [`CipherSuite`] and 256-bit key material.
pub fn build_payload_cipher(
    suite: CipherSuite,
    key_bytes: [u8; 32],
    key_epoch: u8,
) -> Arc<dyn PayloadCipher> {
    match suite {
        CipherSuite::ChaCha20Poly1305 => {
            Arc::new(MissionCipher::from_bytes(key_bytes).with_epoch(key_epoch))
        }
        CipherSuite::Aes256Gcm => {
            Arc::new(Aes256GcmCipher::from_bytes(key_bytes).with_epoch(key_epoch))
        }
        CipherSuite::Noop => Arc::new(NoopCipher),
    }
}

/// Generates a fresh random [`PayloadCipher`] for the requested [`CipherSuite`].
pub fn generate_payload_cipher(suite: CipherSuite) -> Arc<dyn PayloadCipher> {
    let mut key_bytes = [0u8; 32];
    OsRng.fill_bytes(&mut key_bytes);
    build_payload_cipher(suite, key_bytes, 1)
}

/// Per-issuer replay protection & timestamp freshness window for SignedCommands.
#[derive(Debug, Default)]
pub struct ReplayGuard {
    max_age_ms: u64,
    max_future_skew_ms: u64,
    window_size: usize,
    seen: HashMap<String, (VecDeque<u64>, HashSet<u64>)>,
}

impl ReplayGuard {
    pub fn new(max_age_ms: u64, max_future_skew_ms: u64, window_size: usize) -> Self {
        Self {
            max_age_ms,
            max_future_skew_ms,
            window_size: window_size.max(16),
            seen: HashMap::new(),
        }
    }

    pub fn default_tactical() -> Self {
        Self::new(30_000, 5_000, 256)
    }

    pub fn check_and_record(
        &mut self,
        issuer_id: &str,
        issued_at_ms: u64,
        nonce: u64,
        now_ms: u64,
    ) -> Result<(), SecurityError> {
        let delta = now_ms as i64 - issued_at_ms as i64;
        if delta > self.max_age_ms as i64 || delta < -(self.max_future_skew_ms as i64) {
            return Err(SecurityError::StaleTimestamp(delta));
        }

        let entry = self
            .seen
            .entry(issuer_id.to_string())
            .or_insert_with(|| (VecDeque::new(), HashSet::new()));
        if entry.1.contains(&nonce) {
            return Err(SecurityError::ReplayedNonce(nonce, issuer_id.to_string()));
        }

        entry.0.push_back(nonce);
        entry.1.insert(nonce);
        while entry.0.len() > self.window_size {
            if let Some(old) = entry.0.pop_front() {
                entry.1.remove(&old);
            }
        }
        Ok(())
    }
}

fn default_cipher_suite() -> String {
    CipherSuite::ChaCha20Poly1305.config_name().to_string()
}

fn default_signature_suite() -> String {
    ED25519_SUITE.to_string()
}

/// Offline-provisioned Mission Security Bundle ("Mission Fill" JSON, zero cloud CA required).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MissionKeyBundle {
    pub mission_id: String,
    pub issued_at_ms: u64,
    pub expires_at_ms: u64,
    #[serde(default = "default_cipher_suite")]
    pub cipher_suite: String,
    #[serde(default = "default_signature_suite")]
    pub signature_suite: String,
    pub aead_group_key_hex: String,
    pub base_public_keys_hex: HashMap<String, String>,
    pub base_private_keys_hex: HashMap<String, String>,
    pub drone_public_keys_hex: HashMap<String, String>,
}

impl MissionKeyBundle {
    pub fn generate(
        mission_id: impl Into<String>,
        base_ids: &[String],
        drone_ids: &[String],
        ttl_hours: u64,
    ) -> Self {
        Self::generate_with_suite(
            mission_id,
            base_ids,
            drone_ids,
            ttl_hours,
            CipherSuite::ChaCha20Poly1305,
        )
    }

    pub fn generate_with_suite(
        mission_id: impl Into<String>,
        base_ids: &[String],
        drone_ids: &[String],
        ttl_hours: u64,
        suite: CipherSuite,
    ) -> Self {
        let now = now_unix_ms();
        let cipher = MissionCipher::generate();
        let mut base_public_keys_hex = HashMap::new();
        let mut base_private_keys_hex = HashMap::new();
        let mut drone_public_keys_hex = HashMap::new();

        for b in base_ids {
            let sk = SigningKey::generate(&mut OsRng);
            base_private_keys_hex.insert(b.clone(), hex::encode(sk.to_bytes()));
            base_public_keys_hex.insert(b.clone(), hex::encode(sk.verifying_key().to_bytes()));
        }
        for d in drone_ids {
            let sk = SigningKey::generate(&mut OsRng);
            drone_public_keys_hex.insert(d.clone(), hex::encode(sk.verifying_key().to_bytes()));
        }

        Self {
            mission_id: mission_id.into(),
            issued_at_ms: now,
            expires_at_ms: now + ttl_hours * 3_600_000,
            cipher_suite: suite.config_name().to_string(),
            signature_suite: ED25519_SUITE.to_string(),
            aead_group_key_hex: cipher.key_hex(),
            base_public_keys_hex,
            base_private_keys_hex,
            drone_public_keys_hex,
        }
    }

    /// Reconstructs a concrete ChaCha20-Poly1305 [`MissionCipher`] from the bundle key.
    pub fn to_cipher(&self) -> Result<MissionCipher, SecurityError> {
        let bytes = hex::decode(&self.aead_group_key_hex)
            .map_err(|e| SecurityError::InvalidKeyBundle(e.to_string()))?;
        let key: [u8; 32] = bytes
            .try_into()
            .map_err(|_| SecurityError::InvalidKeyBundle("AEAD key must be 32 bytes".into()))?;
        Ok(MissionCipher::from_bytes(key))
    }

    /// Reconstructs the pluggable [`PayloadCipher`] matching `self.cipher_suite`.
    pub fn to_payload_cipher(&self) -> Result<Arc<dyn PayloadCipher>, SecurityError> {
        let suite = CipherSuite::parse_name(&self.cipher_suite)?;
        let bytes = hex::decode(&self.aead_group_key_hex)
            .map_err(|e| SecurityError::InvalidKeyBundle(e.to_string()))?;
        let key: [u8; 32] = bytes
            .try_into()
            .map_err(|_| SecurityError::InvalidKeyBundle("AEAD key must be 32 bytes".into()))?;
        Ok(build_payload_cipher(suite, key, 1))
    }

    /// Parses all base station Ed25519 public keys from the bundle for offline verification.
    pub fn base_verifying_keys(&self) -> Result<HashMap<String, VerifyingKey>, SecurityError> {
        let mut out = HashMap::new();
        for (id, hex_pk) in &self.base_public_keys_hex {
            let bytes =
                hex::decode(hex_pk).map_err(|e| SecurityError::InvalidKeyBundle(e.to_string()))?;
            let pk_bytes: [u8; 32] = bytes.try_into().map_err(|_| {
                SecurityError::InvalidKeyBundle("Ed25519 pubkey must be 32 bytes".into())
            })?;
            let vk = VerifyingKey::from_bytes(&pk_bytes)
                .map_err(|e| SecurityError::InvalidKeyBundle(e.to_string()))?;
            out.insert(id.clone(), vk);
        }
        Ok(out)
    }

    /// Parses all base station Ed25519 private signing keys from the bundle.
    pub fn base_signing_keys(&self) -> Result<HashMap<String, SigningKey>, SecurityError> {
        let mut out = HashMap::new();
        for (id, hex_sk) in &self.base_private_keys_hex {
            let bytes =
                hex::decode(hex_sk).map_err(|e| SecurityError::InvalidKeyBundle(e.to_string()))?;
            let sk_bytes: [u8; 32] = bytes.try_into().map_err(|_| {
                SecurityError::InvalidKeyBundle("Ed25519 privkey must be 32 bytes".into())
            })?;
            out.insert(id.clone(), SigningKey::from_bytes(&sk_bytes));
        }
        Ok(out)
    }

    /// Loads an offline Mission Key Bundle from a JSON file produced by `fleet-keygen`.
    pub fn load_from_file(path: impl AsRef<std::path::Path>) -> Result<Self, SecurityError> {
        let raw = std::fs::read_to_string(path)
            .map_err(|e| SecurityError::InvalidKeyBundle(e.to_string()))?;
        serde_json::from_str(&raw).map_err(|e| SecurityError::InvalidKeyBundle(e.to_string()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn aead_encrypt_decrypt_rejects_tampering_and_topic_swap() {
        let cipher = MissionCipher::generate();
        let aad = b"fleet/v1/entities/drone-1";
        let pt = b"secret-telemetry-payload";

        let mut ct = cipher.encrypt(aad, pt).expect("encrypt");
        let recovered = cipher.decrypt(aad, &ct).expect("decrypt");
        assert_eq!(recovered, pt);

        // Cross-topic spoofing (wrong AAD) must fail authentication.
        assert!(cipher.decrypt(b"fleet/v1/entities/drone-2", &ct).is_err());

        // Tampering with key_epoch header byte must fail AEAD authentication.
        let mut bad_epoch = ct.clone();
        bad_epoch[1] ^= 0x01;
        assert!(matches!(
            cipher.decrypt(aad, &bad_epoch),
            Err(SecurityError::DecryptFailed)
        ));

        // Single bit flip in ciphertext must fail Poly1305 tag check.
        let last = ct.len() - 1;
        ct[last] ^= 0x01;
        assert!(cipher.decrypt(aad, &ct).is_err());
    }

    #[test]
    fn pluggable_aes256gcm_and_noop_ciphers_enforce_suite_isolation() {
        let aad = b"fleet/v1/cmd/drone-1";
        let pt = b"signed-mission-payload";

        let aes = generate_payload_cipher(CipherSuite::Aes256Gcm);
        let chacha = generate_payload_cipher(CipherSuite::ChaCha20Poly1305);
        let noop = generate_payload_cipher(CipherSuite::Noop);

        let aes_ct = aes.encrypt(aad, pt).expect("aes encrypt");
        assert_eq!(aes.decrypt(aad, &aes_ct).expect("aes decrypt"), pt);
        // Cross-suite decryption must fail with SuiteMismatch!
        assert!(matches!(
            chacha.decrypt(aad, &aes_ct),
            Err(SecurityError::SuiteMismatch { .. })
        ));
        assert!(aes.decrypt(b"fleet/v1/cmd/drone-2", &aes_ct).is_err());

        let noop_wire = noop.encrypt(aad, pt).expect("noop encrypt");
        assert_eq!(noop.decrypt(aad, &noop_wire).expect("noop decrypt"), pt);
        assert!(matches!(
            aes.decrypt(aad, &noop_wire),
            Err(SecurityError::SuiteMismatch { .. })
        ));
    }

    #[test]
    fn replay_guard_blocks_duplicate_nonce_and_expired_timestamp() {
        let mut guard = ReplayGuard::default_tactical();
        let now = 1_750_000_000_000u64;

        // First delivery passes.
        assert!(guard
            .check_and_record("base-alpha", now - 500, 101, now)
            .is_ok());
        // Exact replay is blocked.
        assert!(matches!(
            guard.check_and_record("base-alpha", now - 400, 101, now),
            Err(SecurityError::ReplayedNonce(101, _))
        ));
        // Stale command (> 30s old) is blocked.
        assert!(matches!(
            guard.check_and_record("base-alpha", now - 45_000, 102, now),
            Err(SecurityError::StaleTimestamp(_))
        ));
        // Future clock-skew (> 5s ahead) is blocked.
        assert!(matches!(
            guard.check_and_record("base-alpha", now + 10_000, 103, now),
            Err(SecurityError::StaleTimestamp(_))
        ));
    }

    #[test]
    fn mission_key_bundle_roundtrip_and_short_ciphertext_rejected() {
        let bases = vec!["base-alpha".to_string(), "base-bravo".to_string()];
        let drones = vec!["drone-1".to_string()];
        let bundle = MissionKeyBundle::generate_with_suite(
            "op-fips",
            &bases,
            &drones,
            12,
            CipherSuite::Aes256Gcm,
        );

        let cipher = bundle
            .to_payload_cipher()
            .expect("valid AES-256-GCM cipher");
        assert_eq!(cipher.suite(), CipherSuite::Aes256Gcm);
        let mut short_aes = [0u8; 10];
        short_aes[0] = CipherSuite::Aes256Gcm.id();
        assert!(matches!(
            cipher.decrypt(b"aad", &short_aes),
            Err(SecurityError::ShortCiphertext)
        ));

        let vkeys = bundle.base_verifying_keys().expect("valid pubkeys");
        let skeys = bundle.base_signing_keys().expect("valid privkeys");
        assert_eq!(vkeys.len(), 2);
        assert_eq!(skeys["base-alpha"].verifying_key(), vkeys["base-alpha"]);
    }
}
