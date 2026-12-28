//! Plain text messages: `loratool.py send`.
//!
//! Frame: magic `b"LRT"` (LoRa Text), sender node id (4 bytes, little
//! endian), then the message as UTF-8. Repeaters forward it like any other
//! frame; other LoRa software just sees an unknown packet.

pub const MAGIC: [u8; 3] = *b"LRT";
const HEADER: usize = 7;
/// Longest message that fits in one LoRa frame.
pub const MAX_LEN: usize = 255 - HEADER;

/// Build the frame; `None` if the text is empty or too long.
pub fn encode(node_id: u32, text: &str) -> Option<([u8; 255], usize)> {
    if text.is_empty() || text.len() > MAX_LEN {
        return None;
    }
    let mut b = [0u8; 255];
    b[0..3].copy_from_slice(&MAGIC);
    b[3..7].copy_from_slice(&node_id.to_le_bytes());
    b[HEADER..HEADER + text.len()].copy_from_slice(text.as_bytes());
    Some((b, HEADER + text.len()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn layout() {
        let (b, n) = encode(0x3de3_70a2, "ciao").unwrap();
        assert_eq!(&b[..n], b"LRT\xa2\x70\xe3\x3dciao");
        assert!(encode(1, "").is_none());
        let long = [b'a'; MAX_LEN + 1];
        let long = core::str::from_utf8(&long).unwrap();
        assert!(encode(1, long).is_none());
        assert_eq!(encode(1, &long[1..]).unwrap().1, 255);
    }
}
