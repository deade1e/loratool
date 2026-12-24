//! Announces: how a destination makes itself and its keys known. Transport
//! nodes learn paths from them, so a forged one must never get through.
//!
//! | size | field                                                     |
//! |------|-----------------------------------------------------------|
//! | 64   | public key of the announcing identity                     |
//! | 10   | hash of the destination's name                            |
//! | 10   | 5 random bytes, then the emission time (unix s, 5 bytes BE) |
//! | 32   | ratchet key (only if the packet's context flag is set)    |
//! | 64   | signature over destination hash + all other fields        |
//! | ..   | application data, may end with a stamp                    |
//!
//! Stamp (proof of work, required by default in current Reticulum), 18 bytes:
//! marker `0xC1`, flags, 14 stamp bytes, link request cost (fraction, then
//! integer part with a reserved top bit).

use super::identity::{self, PUBLIC_LEN, SIGNATURE_LEN};
use super::packet::{DestinationType, Packet, PacketType};
use super::{HASH_LEN, Hash, stamp, truncated_hash};
use heapless::Vec;

pub const NAME_HASH_LEN: usize = 10;
pub const RANDOM_LEN: usize = 10;
const RATCHET_LEN: usize = 32;

pub(super) const STAMP_EXT_LEN: usize = 18;
/// Highest link request cost Reticulum accepts, in 1/256 bits.
const COST_CAP: u16 = 100 * 256;

/// Signed bytes of the largest packet an RNode carries.
const SIGNED_MAX: usize = crate::rnode::MTU;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Error {
    NotAnAnnounce,
    TooShort,
    TooLong,
    /// The destination hash doesn't belong to the announced key and name.
    WrongDestination,
    BadSignature,
    /// No valid proof of work.
    Stamp,
}

/// Proof of work attached to an announce.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Stamp {
    /// None, or in an unknown format.
    Missing,
    /// Below Reticulum's default cost.
    Insufficient,
    Valid,
}

/// An announce whose signature and destination hash are verified.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Announce<'a> {
    pub destination: &'a Hash,
    pub public: &'a [u8; PUBLIC_LEN],
    pub name_hash: &'a [u8; NAME_HASH_LEN],
    pub random: &'a [u8; RANDOM_LEN],
    /// Including the stamp, if any.
    pub app_data: &'a [u8],
}

impl<'a> Announce<'a> {
    /// `need_stamp`: refuse announces without a valid proof of work.
    pub fn verify(p: &Packet<'a>, need_stamp: bool) -> Result<Self, Error> {
        if p.packet_type != PacketType::Announce || p.destination_type != DestinationType::Single {
            return Err(Error::NotAnAnnounce);
        }
        let (public, rest) = p.data.split_first_chunk::<PUBLIC_LEN>().ok_or(Error::TooShort)?;
        let (name_hash, rest) = rest.split_first_chunk::<NAME_HASH_LEN>().ok_or(Error::TooShort)?;
        let (random, rest) = rest.split_first_chunk::<RANDOM_LEN>().ok_or(Error::TooShort)?;
        let ratchet_len = if p.context_flag { RATCHET_LEN } else { 0 };
        let (ratchet, rest) = rest.split_at_checked(ratchet_len).ok_or(Error::TooShort)?;
        let (signature, app_data) = rest.split_first_chunk::<SIGNATURE_LEN>().ok_or(Error::TooShort)?;

        // Cheapest checks first: verifying a signature takes far longer.
        if truncated_hash(&[name_hash, &identity::hash_of(public)]) != *p.destination {
            return Err(Error::WrongDestination);
        }
        let announce = Self { destination: p.destination, public, name_hash, random, app_data };
        if need_stamp && announce.stamp() != Stamp::Valid {
            return Err(Error::Stamp);
        }
        let mut signed: Vec<u8, SIGNED_MAX> = Vec::new();
        for part in [&p.destination[..], public, name_hash, random, ratchet, app_data] {
            signed.extend_from_slice(part).map_err(|_| Error::TooLong)?;
        }
        if !identity::verify(public, &signed, signature) {
            return Err(Error::BadSignature);
        }
        Ok(announce)
    }

    /// When it was emitted, by the sender's clock (unix seconds).
    pub fn emitted(&self) -> u64 {
        emitted(self.random)
    }

    /// Check the proof of work against Reticulum's default cost. Nodes that
    /// enforce stamps drop announces without a valid one.
    pub fn stamp(&self) -> Stamp {
        let Some(ext) = self.app_data.last_chunk::<STAMP_EXT_LEN>() else { return Stamp::Missing };
        // With the reserved bit set the cost is above the cap as well.
        let link_cost = u16::from_be_bytes([ext[17], ext[16]]);
        if ext[0] != stamp::MARKER || link_cost > COST_CAP {
            return Stamp::Missing;
        }
        let mut value = [0; stamp::STAMP_LEN];
        value.copy_from_slice(&ext[2..16]);
        if stamp::valid(&[self.destination, self.public, self.name_hash], &value, stamp::ANNOUNCE) {
            Stamp::Valid
        } else {
            Stamp::Insufficient
        }
    }
}

fn emitted(random: &[u8; RANDOM_LEN]) -> u64 {
    random[5..].iter().fold(0, |t, b| t << 8 | *b as u64)
}

/// What it takes to write to a destination, and to check its signatures.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(super) struct Keys {
    pub identity: Hash,
    /// X25519: its ratchet key if it has one, otherwise the identity's.
    pub encryption: [u8; 32],
    /// Ed25519.
    pub signing: [u8; 32],
}

impl Keys {
    /// From the data of a verified announce.
    pub fn of(data: &[u8], context_flag: bool) -> Option<Self> {
        let public = data.first_chunk::<PUBLIC_LEN>()?;
        let ratchet = if context_flag { PUBLIC_LEN + NAME_HASH_LEN + RANDOM_LEN } else { 0 };
        Some(Self {
            identity: identity::hash_of(public),
            encryption: *data.get(ratchet..)?.first_chunk()?,
            signing: identity::signing_key(public),
        })
    }
}

/// Emission time claimed by an announce that isn't verified (yet).
pub(super) fn claimed_emission(p: &Packet) -> Option<u64> {
    p.data.get(PUBLIC_LEN + NAME_HASH_LEN..)?.first_chunk().map(emitted)
}

const _: () = assert!(SIGNED_MAX >= HASH_LEN + PUBLIC_LEN + NAME_HASH_LEN + RANDOM_LEN + RATCHET_LEN);

#[cfg(test)]
pub(super) mod tests {
    use super::*;

    // Made with openssl (keys, signatures) and Python's hashlib, not with
    // this code: identity secret 00 01 .. 3F, name "loratool.test".
    pub const PUBLIC: &str = "8f40c5adb68f25624ae5b214ea767a6ec94d829d3d7b5e1ad1ba6f3e2138285f29acbae141bccaf0b22e1a94d34d0bc7361e526d0bfe12c89794bc9322966dd7";
    /// App data "node", no ratchet, no stamp.
    const PLAIN: &str = "01005db59b997f30f4186f9f57a4bb6e258d008f40c5adb68f25624ae5b214ea767a6ec94d829d3d7b5e1ad1ba6f3e2138285f29acbae141bccaf0b22e1a94d34d0bc7361e526d0bfe12c89794bc9322966dd7c095ac2aaa223751fca40102030405006553f1009748cfac3f832b9e7c7da38ec8631a8870e052bc2619b8195e07a7318e731d47ea7225f758d46f3bf2a8a0b0fca378455aaf75a5e67a332b77e3351466bfda036e6f6465";
    /// App data "node", with a ratchet and a stamp.
    const STAMPED: &str = "21005db59b997f30f4186f9f57a4bb6e258d008f40c5adb68f25624ae5b214ea767a6ec94d829d3d7b5e1ad1ba6f3e2138285f29acbae141bccaf0b22e1a94d34d0bc7361e526d0bfe12c89794bc9322966dd7c095ac2aaa223751fca40102030405006553f10007070707070707070707070707070707070707070707070707070707070707075444653d693ff8d94f584a4f327e6a9659727e4f4bc76b0e3abbb25931d7246f275ac6a6ffca90036941a2d4f95edcfb07ba7b4f1cc9fde067387b3238ded00a6e6f6465c100000000000000000000000002e6718017";
    const PLAIN_LEN: usize = 171;
    const STAMPED_LEN: usize = PLAIN_LEN + RATCHET_LEN + STAMP_EXT_LEN;

    pub fn unhex<const N: usize>(s: &str) -> [u8; N] {
        assert_eq!(s.len(), 2 * N);
        core::array::from_fn(|i| u8::from_str_radix(&s[2 * i..2 * i + 2], 16).unwrap())
    }

    #[test]
    fn valid_announces() {
        let raw = unhex::<PLAIN_LEN>(PLAIN);
        let p = Packet::parse(&raw).unwrap();
        assert_eq!(p.hash(), unhex("883bc2ddea61ea2b930388402bac2f2926e61e172ed3e3b4e7ca074aa2aa5574"));
        let a = Announce::verify(&p, false).unwrap();
        assert_eq!(a.public, &unhex::<64>(PUBLIC));
        assert_eq!((a.app_data, a.emitted(), a.stamp()), (&b"node"[..], 1_700_000_000, Stamp::Missing));
        assert_eq!(claimed_emission(&p), Some(1_700_000_000));
        assert_eq!(Announce::verify(&p, true), Err(Error::Stamp));

        let raw = unhex::<STAMPED_LEN>(STAMPED);
        let a = Announce::verify(&Packet::parse(&raw).unwrap(), false).unwrap();
        assert_eq!((&a.app_data[..4], a.stamp()), (&b"node"[..], Stamp::Valid));
        assert!(Announce::verify(&Packet::parse(&raw).unwrap(), true).is_ok());
    }

    #[test]
    fn any_changed_byte_is_rejected() {
        let good = unhex::<STAMPED_LEN>(STAMPED);
        for i in 2..STAMPED_LEN {
            if i == 18 {
                continue; // context: not covered by the signature
            }
            let mut raw = good;
            raw[i] ^= 1;
            assert!(Announce::verify(&Packet::parse(&raw).unwrap(), false).is_err(), "byte {i}");
        }
    }

    #[test]
    fn truncated_or_not_an_announce() {
        let mut raw = unhex::<PLAIN_LEN>(PLAIN);
        for n in 20..PLAIN_LEN {
            assert!(Announce::verify(&Packet::parse(&raw[..n]).unwrap(), false).is_err());
        }
        raw[0] = 0x00;
        assert_eq!(Announce::verify(&Packet::parse(&raw).unwrap(), false), Err(Error::NotAnAnnounce));
    }

    #[test]
    fn oversized() {
        // Correct destination hash, too much data to have come from an RNode.
        let mut raw = [0u8; 600];
        raw[..PLAIN_LEN].copy_from_slice(&unhex::<PLAIN_LEN>(PLAIN));
        assert_eq!(Announce::verify(&Packet::parse(&raw).unwrap(), false), Err(Error::TooLong));
    }

    #[test]
    fn stamps() {
        let raw = unhex::<STAMPED_LEN>(STAMPED);
        let a = Announce::verify(&Packet::parse(&raw).unwrap(), false).unwrap();
        let ext: [u8; STAMP_EXT_LEN] = *a.app_data.last_chunk().unwrap();
        let with = |i: usize, v: u8| {
            let mut e = ext;
            e[i] = v;
            Announce { app_data: &e, ..a }.stamp()
        };
        assert_eq!(with(2, 1), Stamp::Insufficient);
        assert_eq!(with(0, 0xC0), Stamp::Missing);
        assert_eq!(with(17, 0x97), Stamp::Missing); // reserved bit
        assert_eq!(with(17, 101), Stamp::Missing); // above the cap
        assert_eq!(with(17, 99), Stamp::Valid); // the cost isn't stamped
    }
}
