//! Stamps: proof of work Reticulum requires on announces and path requests.
//!
//! A stamp is 14 bytes chosen so that the hash of what it's attached to,
//! plus the stamp, is a small enough number. The cost is in bits, with a
//! fraction: `target = floor(2^33 * 2^f) << i`, for 256 - cost = i + f.

use super::sha256;

pub const STAMP_LEN: usize = 14;
/// First byte of the extension that carries a stamp.
pub const MARKER: u8 = 0xC1;

/// Highest hash value accepted: `mantissa << shift`.
#[derive(Clone, Copy)]
pub struct Target {
    mantissa: u64,
    shift: u32,
}

/// Reticulum's default costs.
/// Announces: 23.5 bits.
pub const ANNOUNCE: Target = Target { mantissa: 0x2_D413_CCCF, shift: 199 };
/// Path requests: 15.8 bits (rounded to 4045 / 256).
pub const PATH_REQUEST: Target = Target { mantissa: 0x2_4BD0_AE23, shift: 207 };

impl Target {
    fn met_by(&self, h: &[u8; 32]) -> bool {
        let (top, rest) = h.split_at(8);
        let top = top.iter().fold(0u64, |v, b| v << 8 | *b as u64);
        // Bits of `top` below the mantissa; the target has only zeros there.
        let low = self.shift - 192;
        let high = top >> low;
        high < self.mantissa
            || (high == self.mantissa && top & ((1 << low) - 1) == 0 && rest.iter().all(|b| *b == 0))
    }
}

/// Is `stamp` valid for `material` at this cost?
pub fn valid(material: &[&[u8]], stamp: &[u8; STAMP_LEN], target: Target) -> bool {
    let mut parts: heapless::Vec<&[u8], 4> = heapless::Vec::new();
    parts.extend_from_slice(material).is_ok() && parts.push(stamp).is_ok() && target.met_by(&sha256(&parts))
}

/// Find a stamp by brute force, for tests.
#[cfg(test)]
pub(super) fn make(material: &[&[u8]], target: Target) -> [u8; STAMP_LEN] {
    (0u64..)
        .map(|n| {
            let mut s = [0; STAMP_LEN];
            s[..8].copy_from_slice(&n.to_le_bytes());
            s
        })
        .find(|s| valid(material, s, target))
        .unwrap()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn exact_targets() {
        for t in [ANNOUNCE, PATH_REQUEST] {
            let mut h = [0u8; 32];
            h[..8].copy_from_slice(&(t.mantissa << (t.shift - 192)).to_be_bytes());
            assert!(t.met_by(&h));
            for i in [7, 31] {
                let mut above = h;
                above[i] |= 1;
                assert!(!t.met_by(&above));
            }
            h[0] = 1;
            assert!(!t.met_by(&h));
            assert!(t.met_by(&[0; 32]));
        }
    }
}
