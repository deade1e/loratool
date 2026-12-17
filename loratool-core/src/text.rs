//! Plain text messages: the `send` shell command.
//!
//! Frame: magic `b"LRT"` (LoRa Text), sender node id (4 bytes, little
//! endian), then the message as UTF-8. Receivers log it as a normal `FRAME`
//! line; showing it as text is the client's job (`decode` is here for that
//! and for tests). Repeaters forward it like any other frame; other LoRa
//! software just sees an unknown packet.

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

/// `(sender node id, message)` if `buf` is a text frame with valid UTF-8.
pub fn decode(buf: &[u8]) -> Option<(u32, &str)> {
    if buf.len() <= HEADER || buf[0..3] != MAGIC {
        return None;
    }
    let id = u32::from_le_bytes([buf[3], buf[4], buf[5], buf[6]]);
    core::str::from_utf8(&buf[HEADER..]).ok().map(|t| (id, t))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip() {
        let (b, n) = encode(0x3de3_70a2, "ciao da Palermo").unwrap();
        assert_eq!(&b[..3], b"LRT");
        assert_eq!(decode(&b[..n]), Some((0x3de3_70a2, "ciao da Palermo")));
        assert!(encode(1, "").is_none());
        assert!(decode(b"LRT\x01\x00\x00\x00").is_none()); // no text
        assert!(decode(b"LRB\x01\x00\x00\x00hi").is_none()); // other magic
    }
}
