//! LXMF messages: what messaging apps send to our own address.
//!
//! A short message fits in one packet and is, once decrypted: sender's
//! address (16 bytes), signature (64), then a msgpack list: time (float64),
//! title, text, attachments, and maybe a proof of work (not signed). Longer
//! ones go over a link, which we don't accept.

use super::identity::{self, Identity, SIGNATURE_LEN};
use super::{HASH_LEN, Hash, sha256};
use crate::rnode::MTU;
use heapless::Vec;

/// A message, not verified yet.
#[derive(Clone, Copy, Debug)]
pub(super) struct Message<'a> {
    pub sender: &'a Hash,
    signature: &'a [u8; SIGNATURE_LEN],
    /// Unix seconds, by the sender's clock.
    pub time: f64,
    pub text: &'a [u8],
    /// The list without its first byte and the proof of work.
    fields: &'a [u8],
}

impl<'a> Message<'a> {
    pub fn parse(plain: &'a [u8]) -> Option<Self> {
        let (sender, rest) = plain.split_first_chunk()?;
        let (signature, list) = rest.split_first_chunk()?;
        let (0x94 | 0x95, body) = list.split_first()? else { return None };
        let (0xCB, time) = body.split_first()? else { return None };
        let time = f64::from_be_bytes(*time.first_chunk()?);
        let title = 9;
        let text = title + item_len(&body[title..])?;
        let attachments = text + item_len(&body[text..])?;
        let end = attachments + item_len(&body[attachments..])?;
        Some(Self { sender, signature, time, text: string(&body[text..attachments])?, fields: &body[..end] })
    }

    /// Was it signed by the sender, whose Ed25519 key this is, for `to`?
    pub fn verify(&self, to: &Hash, key: &[u8; 32]) -> bool {
        let mut signed: Vec<u8, { MTU + HASH_LEN + 32 }> = Vec::new();
        for part in [&to[..], self.sender, &[0x94], self.fields] {
            if signed.extend_from_slice(part).is_err() {
                return false;
            }
        }
        let id = sha256(&[&signed]);
        signed.extend_from_slice(&id).is_ok() && identity::verify_with(key, &signed, self.signature)
    }
}

/// A short message from `from` (whose identity is `identity`) to `to`, ready
/// to be encrypted. `None` if the text is too long.
pub(super) fn compose<const N: usize>(identity: &Identity, from: &Hash, to: &Hash, time: u64, text: &str) -> Option<Vec<u8, N>> {
    let mut signed: Vec<u8, MTU> = Vec::new();
    let len = u16::try_from(text.len()).ok()?.to_be_bytes();
    // Time, no title, the text, no attachments.
    let time = (time as f64).to_be_bytes();
    for part in [&to[..], from, &[0x94, 0xCB], &time, &[0xC4, 0, 0xC5, len[0], len[1]], text.as_bytes(), &[0x80]] {
        signed.extend_from_slice(part).ok()?;
    }
    let list = 2 * HASH_LEN..signed.len();
    let id = sha256(&[&signed]);
    signed.extend_from_slice(&id).ok()?;
    let mut out = Vec::new();
    for part in [&from[..], &identity.sign(&signed), &signed[list]] {
        out.extend_from_slice(part).ok()?;
    }
    Some(out)
}

/// Content of a msgpack string or byte string.
fn string(item: &[u8]) -> Option<&[u8]> {
    let header = match item.first()? {
        0xA0..=0xBF => 1,
        0xC4 | 0xD9 => 2,
        0xC5 | 0xDA => 3,
        _ => return None,
    };
    item.get(header..)
}

/// Length of the msgpack value `b` starts with. `None` if it's cut short, or
/// has lengths no packet can hold.
fn item_len(b: &[u8]) -> Option<usize> {
    let mut at = 0;
    let mut left = 1usize; // values still to skip, including nested ones
    while left > 0 {
        let c = *b.get(at)?;
        at += 1;
        let mut number = |n: usize| -> Option<usize> {
            let v = b.get(at..at + n)?.iter().fold(0, |v, x| v << 8 | *x as usize);
            at += n;
            Some(v)
        };
        let (skip, nested) = match c {
            0x00..=0x7F | 0xE0..=0xFF | 0xC0 | 0xC2 | 0xC3 => (0, 0),
            0x80..=0x8F => (0, 2 * (c & 0x0F) as usize),
            0x90..=0x9F => (0, (c & 0x0F) as usize),
            0xA0..=0xBF => ((c & 0x1F) as usize, 0),
            0xC4 | 0xD9 => (number(1)?, 0),
            0xC5 | 0xDA => (number(2)?, 0),
            0xC7 => (number(1)? + 1, 0),
            0xCC | 0xD0 => (1, 0),
            0xCD | 0xD1 | 0xD4 => (2, 0),
            0xCA | 0xCE | 0xD2 => (4, 0),
            0xCB | 0xCF | 0xD3 => (8, 0),
            0xD5 => (3, 0),
            0xD6 => (5, 0),
            0xD7 => (9, 0),
            0xD8 => (17, 0),
            0xDC => (0, number(2)?),
            0xDE => (0, 2 * number(2)?),
            _ => return None,
        };
        at += skip;
        left = left - 1 + nested;
        // Every value takes a byte at least.
        if at + left > b.len() {
            return None;
        }
    }
    Some(at)
}

#[cfg(test)]
pub(super) mod tests {
    use super::*;
    use crate::rns::announce::tests::unhex;

    const HEADER_LEN: usize = HASH_LEN + SIGNATURE_LEN;

    // Encrypted by a separate Python implementation for identity secret
    // 00 01 .. 3F, from the identity with secret 09 09 .., at 1700000100.5.
    /// Text "status?".
    pub const PLAIN: &str = "1086ddf023190b33d32de56c62e94ea98b9ee96e18dcdf709f997488a783c476fe71c768c0017127b3c99df8d89efcc23a18c231a04e80446c0838bb30d8a05df7a30775e707a872b6b25cfc36c92c21654d3db12a5732c73725afd21f047dbfb08db62bedfb125ebed706337963ee8e00866edee254d041a10c73a64074e8556c943aee9751b7f2e27d43cc5eee8393c0bf094acaa8fe1820eb841bf5f620aadc12dcf6c22fb26b240821ddaff2156fa2af826b53231ea3cf526a946c5fe341";
    /// Title "hi", text "abc", an image, and a proof of work.
    pub const STAMPED: &str = "5051662ee726c140e172f546b78150f92f8bdb9a5c8b7d1877dcaa16405124592768a5a7ee271d9bef5edd5565f69cb83dc5ac5ee36872116d417407c03f56360d20c615a0c12e33a690e75ee77d72f4a21fe8cd557547c299dab632ba6011217634c15df916074667b08697a5e26149b7893e645690fa24b2f9aa6073f2755f49e49999e160966b3f169bd139ed175915aaed5137f98a6dac4e8e571bf7bbe9c37247473c6c4f326ebeeb4d325589fa9c27cef99c0d3e0a00453ed25ca13ccbe44806711d0f289d889a313ebfe255f192ce6c10949b17c18a3d006e56dd12b8";
    pub const PLAIN_LEN: usize = 192;
    pub const STAMPED_LEN: usize = 224;
    pub const SENDER: &str = "3f2502e3bd7ba1f6f90bf5e73e1c2ff4";

    fn open(token: &[u8]) -> Vec<u8, MTU> {
        Identity::from_secret(&core::array::from_fn(|i| i as u8)).decrypt(token).unwrap()
    }

    #[test]
    fn messages() {
        let to = unhex::<16>("fae321c442e3c9bdcd7a3e79d850e03c");
        let key = identity::signing_key(Identity::from_secret(&[9; 64]).public());
        for (plain, text) in [(open(&unhex::<PLAIN_LEN>(PLAIN)), "status?"), (open(&unhex::<STAMPED_LEN>(STAMPED)), "abc")] {
            let m = Message::parse(&plain).unwrap();
            assert_eq!((m.sender, m.text, m.time), (&unhex::<16>(SENDER), text.as_bytes(), 1_700_000_100.5));
            assert!(m.verify(&to, &key));
            assert!(!m.verify(&[1; 16], &key));
            assert!(!m.verify(&to, &[3; 32]));
            // Any changed byte: refused (the proof of work isn't signed).
            for i in 0..HEADER_LEN + 1 + m.fields.len() {
                let mut bad = plain.clone();
                bad[i] ^= 1;
                let accepted = Message::parse(&bad).is_some_and(|m| m.verify(&to, &key));
                // The first list byte only tells if there is a proof of work.
                assert!(!accepted || i == HEADER_LEN, "byte {i}");
            }
            for n in 0..HEADER_LEN + 1 + m.fields.len() {
                assert!(Message::parse(&plain[..n]).is_none());
            }
        }
    }

    #[test]
    fn hostile_msgpack() {
        for b in [&[0x9F; 40][..], &[0xDC, 0xFF, 0xFF], &[0xDE, 0xFF, 0xFF, 1], &[0xC5, 0xFF, 0xFF], &[0xC1], &[0xC6, 0, 0, 0, 1, 1], &[]] {
            assert_eq!(item_len(b), None);
        }
        // Random bytes never panic.
        let mut x = 1u32;
        for _ in 0..20_000 {
            let b: [u8; 24] = core::array::from_fn(|_| {
                x ^= x << 13;
                x ^= x >> 17;
                x ^= x << 5;
                x as u8
            });
            assert!(item_len(&b).is_none_or(|n| n <= b.len()));
            let mut m = [0x94; HEADER_LEN + 26];
            m[HEADER_LEN + 1] = 0xCB;
            m[HEADER_LEN + 2..].copy_from_slice(&b);
            let _ = Message::parse(&m);
        }
    }
}
