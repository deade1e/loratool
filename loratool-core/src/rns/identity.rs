//! Reticulum identities: an X25519 key (encryption) and an Ed25519 key
//! (signatures). The identity hash is also a transport node's transport id.

use super::{Hash, truncated_hash};
use ed25519_dalek::hazmat::ExpandedSecretKey;
use ed25519_dalek::{Signature, Signer, SigningKey, VerifyingKey};

/// X25519 private key, then Ed25519 private key: the content of a Reticulum
/// identity file.
pub const SECRET_LEN: usize = 64;
/// X25519 public key, then Ed25519 public key.
pub const PUBLIC_LEN: usize = 64;
pub const SIGNATURE_LEN: usize = 64;

/// A secret as kept in flash: magic, secret, checksum.
pub const STORED_LEN: usize = 4 + SECRET_LEN + 4;
const MAGIC: [u8; 4] = *b"LRI\x01";

pub fn to_stored(secret: &[u8; SECRET_LEN]) -> [u8; STORED_LEN] {
    let mut b = [0; STORED_LEN];
    b[..4].copy_from_slice(&MAGIC);
    b[4..4 + SECRET_LEN].copy_from_slice(secret);
    let sum = crate::hash(&b[..4 + SECRET_LEN]);
    b[4 + SECRET_LEN..].copy_from_slice(&sum.to_le_bytes());
    b
}

/// `None` for erased flash or garbage.
pub fn from_stored(b: &[u8; STORED_LEN]) -> Option<[u8; SECRET_LEN]> {
    let mut secret = [0; SECRET_LEN];
    secret.copy_from_slice(&b[4..4 + SECRET_LEN]);
    (to_stored(&secret) == *b).then_some(secret)
}

/// Our own identity.
pub struct Identity {
    signing: SigningKey,
    public: [u8; PUBLIC_LEN],
    hash: Hash,
}

impl Identity {
    /// `secret` must come from a hardware RNG, and be kept: a new secret is
    /// a new node to the network.
    pub fn from_secret(secret: &[u8; SECRET_LEN]) -> Self {
        // X25519 public key, computed on the equivalent Edwards curve, so no
        // separate X25519 crate is needed. Only the first half of
        // `expanded` (the scalar, clamped by `from_bytes`) is used.
        let mut expanded = [0; 64];
        expanded[..32].copy_from_slice(&secret[..32]);
        let encryption = VerifyingKey::from(&ExpandedSecretKey::from_bytes(&expanded)).to_montgomery();

        let mut seed = [0; 32];
        seed.copy_from_slice(&secret[32..]);
        let signing = SigningKey::from_bytes(&seed);

        let mut public = [0; PUBLIC_LEN];
        public[..32].copy_from_slice(encryption.as_bytes());
        public[32..].copy_from_slice(signing.verifying_key().as_bytes());
        Self { signing, public, hash: hash_of(&public) }
    }

    pub fn hash(&self) -> &Hash {
        &self.hash
    }

    pub fn public(&self) -> &[u8; PUBLIC_LEN] {
        &self.public
    }

    pub fn sign(&self, message: &[u8]) -> [u8; SIGNATURE_LEN] {
        self.signing.sign(message).to_bytes()
    }
}

/// Identity hash of a public key.
pub fn hash_of(public: &[u8; PUBLIC_LEN]) -> Hash {
    truncated_hash(&[public])
}

/// Is `signature` over `message` by the identity with this public key?
pub fn verify(public: &[u8; PUBLIC_LEN], message: &[u8], signature: &[u8; SIGNATURE_LEN]) -> bool {
    verify_with(&signing_key(public), message, signature)
}

/// The Ed25519 half of a public key.
pub fn signing_key(public: &[u8; PUBLIC_LEN]) -> [u8; 32] {
    let mut key = [0; 32];
    key.copy_from_slice(&public[32..]);
    key
}

/// Like [`verify`], with only the Ed25519 key.
pub fn verify_with(key: &[u8; 32], message: &[u8], signature: &[u8; SIGNATURE_LEN]) -> bool {
    // `verify_strict` also refuses the few weak keys anyone could sign for.
    VerifyingKey::from_bytes(key).is_ok_and(|k| k.verify_strict(message, &Signature::from_bytes(signature)).is_ok())
}

#[cfg(test)]
pub(super) mod tests {
    use super::*;
    use crate::rns::announce::tests::{PUBLIC, unhex};

    pub fn test_identity() -> Identity {
        Identity::from_secret(&core::array::from_fn(|i| i as u8))
    }

    #[test]
    fn keys_match_openssl() {
        let id = test_identity();
        assert_eq!(id.public(), &unhex::<64>(PUBLIC));
        assert_eq!(id.hash(), &unhex::<16>("aca31af0441d81dbec71e82da0b4b5f5"));
    }

    #[test]
    fn stored_secret() {
        let secret = [0x5A; SECRET_LEN];
        let mut b = to_stored(&secret);
        assert_eq!(from_stored(&b), Some(secret));
        b[20] ^= 1;
        assert_eq!(from_stored(&b), None);
        assert_eq!(from_stored(&[0xFF; STORED_LEN]), None);
        assert_eq!(from_stored(&[0; STORED_LEN]), None);
    }

    #[test]
    fn signatures() {
        let id = test_identity();
        let mut sig = id.sign(b"hello");
        assert!(verify(id.public(), b"hello", &sig));
        assert!(!verify(id.public(), b"hellO", &sig));
        sig[0] ^= 1;
        assert!(!verify(id.public(), b"hello", &sig));
    }
}
