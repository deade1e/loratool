//! Reticulum transport mode (`reticulum transport on`): a node that learns paths
//! from announces and forwards packets along them, instead of blindly
//! repeating everything.
//!
//! Written from the behaviour of the reference implementation (Reticulum's
//! `Packet.py`, `Identity.py`, `Stamps.py`, `Transport.py`).

pub mod announce;
pub mod identity;
mod lxmf;
pub mod lxmf_service;
pub mod packet;
mod stamp;
pub mod transport;

use sha2::{Digest, Sha256};

/// Length of Reticulum's truncated hashes: destinations, identities,
/// transport ids.
pub const HASH_LEN: usize = 16;
pub type Hash = [u8; HASH_LEN];

/// SHA-256 over the concatenation of `parts`.
pub(crate) fn sha256(parts: &[&[u8]]) -> [u8; 32] {
    let mut h = Sha256::new();
    for p in parts {
        h.update(p);
    }
    h.finalize().into()
}

/// First 16 bytes of [`sha256`].
pub(crate) fn truncated_hash(parts: &[&[u8]]) -> Hash {
    let mut out = [0; HASH_LEN];
    out.copy_from_slice(&sha256(parts)[..HASH_LEN]);
    out
}
