//! Reticulum identities: an X25519 key (encryption) and an Ed25519 key
//! (signatures). The identity hash is also a transport node's transport id.

use super::{Hash, truncated_hash};
use aes::Aes256;
use aes::cipher::{BlockDecrypt, BlockEncrypt, KeyInit};
use ed25519_dalek::hazmat::ExpandedSecretKey;
use ed25519_dalek::{Signature, Signer, SigningKey, VerifyingKey};
use heapless::Vec;
use hkdf::Hkdf;
use hmac::{Hmac, Mac};
use sha2::Sha256;

/// X25519 private key, then Ed25519 private key: the content of a Reticulum
/// identity file.
pub const SECRET_LEN: usize = 64;
/// X25519 public key, then Ed25519 public key.
pub const PUBLIC_LEN: usize = 64;
pub const SIGNATURE_LEN: usize = 64;

const AES_BLOCK: usize = 16;
const HMAC_LEN: usize = 32;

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
    /// X25519 private key.
    encryption: [u8; 32],
    signing: SigningKey,
    public: [u8; PUBLIC_LEN],
    hash: Hash,
}

impl Identity {
    /// `secret` must come from a hardware RNG, and be kept: a new secret is
    /// a new node to the network.
    pub fn from_secret(secret: &[u8; SECRET_LEN]) -> Self {
        let mut seed = [0; 32];
        seed.copy_from_slice(&secret[32..]);
        let signing = SigningKey::from_bytes(&seed);

        let mut public = [0; PUBLIC_LEN];
        public[32..].copy_from_slice(signing.verifying_key().as_bytes());
        let mut encryption = [0; 32];
        encryption.copy_from_slice(&secret[..32]);
        public[..32].copy_from_slice(&x25519_public(&encryption));
        Self { encryption, signing, public, hash: hash_of(&public) }
    }

    pub fn hash(&self) -> &Hash {
        &self.hash
    }

    pub fn public(&self) -> &[u8; PUBLIC_LEN] {
        &self.public
    }

    /// Decrypt data sent to us: the sender's one-time X25519 key, then an IV,
    /// AES-256-CBC data and an HMAC-SHA256 over both. `None` unless it was
    /// encrypted for us and is unchanged.
    pub(super) fn decrypt<const N: usize>(&self, data: &[u8]) -> Option<Vec<u8, N>> {
        let (one_time, data) = data.split_first_chunk::<32>()?;
        let (token, mac) = data.split_last_chunk::<HMAC_LEN>()?;
        let (iv, encrypted) = token.split_first_chunk::<AES_BLOCK>()?;
        if encrypted.is_empty() || !encrypted.len().is_multiple_of(AES_BLOCK) {
            return None;
        }
        let keys = session_keys(&self.encryption, one_time, &self.hash)?;
        let (mac_key, aes_key) = keys.split_at(32);

        let mut check = <Hmac<Sha256> as Mac>::new_from_slice(mac_key).ok()?;
        check.update(token);
        check.verify_slice(mac).ok()?;

        let aes = Aes256::new_from_slice(aes_key).ok()?;
        let mut out = Vec::<u8, N>::new();
        let mut previous = iv;
        for block in encrypted.as_chunks::<AES_BLOCK>().0 {
            let mut plain = (*block).into();
            aes.decrypt_block(&mut plain);
            for (p, x) in plain.iter_mut().zip(previous) {
                *p ^= x;
            }
            out.extend_from_slice(&plain).ok()?;
            previous = block;
        }
        // PKCS7 padding.
        let pad = *out.last()? as usize;
        if pad == 0 || pad > AES_BLOCK || !out[out.len() - pad..].iter().all(|b| *b as usize == pad) {
            return None;
        }
        out.truncate(out.len() - pad);
        Some(out)
    }

    /// Secret bytes for one encryption, for [`encrypt`]. Made from our own
    /// secret and `unique`, as the board's fast random numbers are guessable.
    /// `unique` must not repeat with another message.
    pub(super) fn one_time(&self, unique: &[&[u8]]) -> OneTime {
        let mut out = [0; 48];
        // Can't fail: 48 bytes is far below HKDF's limit.
        let _ = Hkdf::<Sha256>::new(Some(b"loratool one-time key"), &self.encryption)
            .expand(&super::sha256(unique), &mut out);
        OneTime(out)
    }

    pub fn sign(&self, message: &[u8]) -> [u8; SIGNATURE_LEN] {
        self.signing.sign(message).to_bytes()
    }
}

/// X25519 private key and AES IV, to use once.
pub(super) struct OneTime([u8; 48]);

/// Encrypt for the holder of the X25519 key `to`, whose identity hash is
/// `identity`; see [`Identity::decrypt`]. `None` if it doesn't fit in `N`.
pub(super) fn encrypt<const N: usize>(plain: &[u8], to: &[u8; 32], identity: &Hash, once: OneTime) -> Option<Vec<u8, N>> {
    let (private, iv) = once.0.split_first_chunk::<32>()?;
    let mut previous: [u8; AES_BLOCK] = *iv.first_chunk()?;
    let keys = session_keys(private, to, identity)?;
    let (mac_key, aes_key) = keys.split_at(32);

    let mut out = Vec::new();
    out.extend_from_slice(&x25519_public(private)).ok()?;
    out.extend_from_slice(&previous).ok()?;
    let aes = Aes256::new_from_slice(aes_key).ok()?;
    // PKCS7: 1 to 16 bytes of padding, each saying how many.
    let pad = AES_BLOCK - plain.len() % AES_BLOCK;
    for i in (0..plain.len() + pad).step_by(AES_BLOCK) {
        for (k, p) in previous.iter_mut().enumerate() {
            *p ^= plain.get(i + k).copied().unwrap_or(pad as u8);
        }
        let mut block = previous.into();
        aes.encrypt_block(&mut block);
        previous = block.into();
        out.extend_from_slice(&previous).ok()?;
    }
    let mut mac = <Hmac<Sha256> as Mac>::new_from_slice(mac_key).ok()?;
    mac.update(&out[32..]);
    out.extend_from_slice(&mac.finalize().into_bytes()).ok()?;
    Some(out)
}

/// X25519 public key, computed on the equivalent Edwards curve, so no separate
/// X25519 crate is needed.
fn x25519_public(private: &[u8; 32]) -> [u8; 32] {
    // Only the first half (the scalar, clamped by `from_bytes`) is used.
    let mut expanded = [0; 64];
    expanded[..32].copy_from_slice(private);
    VerifyingKey::from(&ExpandedSecretKey::from_bytes(&expanded)).to_montgomery().to_bytes()
}

/// HMAC key, then AES key, for data between these X25519 keys. `identity`: the
/// receiver's.
fn session_keys(private: &[u8; 32], public: &[u8; 32], identity: &Hash) -> Option<[u8; 64]> {
    // X25519 with what ed25519-dalek has: any point, set to the key.
    let mut point = VerifyingKey::default().to_montgomery();
    point.0 = *public;
    let shared = point.mul_clamped(*private);
    let mut keys = [0; 64];
    Hkdf::<Sha256>::new(Some(identity), shared.as_bytes()).expand(&[], &mut keys).ok()?;
    Some(keys)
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
