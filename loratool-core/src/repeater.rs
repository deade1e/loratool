//! Blind repeater: decides whether a received frame is retransmitted.
//!
//! "Blind" = payloads are never parsed. A frame is forwarded unchanged unless
//! its hash was seen in the last `DEDUP_EXPIRY_MS` (e.g. another repeater
//! echoing it back). The node does the actual queueing, channel access
//! and transmission, which it shares with our own packets.

use crate::config::*;
use embassy_time::{Duration, Instant};

/// Fixed-size table of recently seen frame hashes with a timestamp each.
/// 64 entries, linear scan: trivially fast at LoRa data rates.
struct Dedup {
    entries: [(u32, Instant); DEDUP_ENTRIES],
    used: [bool; DEDUP_ENTRIES],
}

impl Dedup {
    const fn new() -> Self {
        Self { entries: [(0, Instant::from_ticks(0)); DEDUP_ENTRIES], used: [false; DEDUP_ENTRIES] }
    }

    /// Expire old entries, then report whether `h` is still in the table.
    fn seen(&mut self, h: u32, now: Instant) -> bool {
        let expiry = Duration::from_millis(DEDUP_EXPIRY_MS);
        // Saturating: our answer to this frame may be in the table already, a
        // moment after `now`.
        for i in 0..DEDUP_ENTRIES {
            if self.used[i] && now.saturating_duration_since(self.entries[i].1) >= expiry {
                self.used[i] = false;
            }
        }
        (0..DEDUP_ENTRIES).any(|i| self.used[i] && self.entries[i].0 == h)
    }

    fn insert(&mut self, h: u32, now: Instant) {
        // Free slot, else evict the oldest.
        let idx = (0..DEDUP_ENTRIES).find(|&i| !self.used[i]).unwrap_or_else(|| {
            (0..DEDUP_ENTRIES).min_by_key(|&i| self.entries[i].1).unwrap_or(0)
        });
        self.entries[idx] = (h, now);
        self.used[idx] = true;
    }
}

/// What to do with a received frame.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum Verdict {
    /// Seen recently: drop.
    Duplicate,
    /// Repeating is off: only logged (hash remembered, so echoes still show
    /// as duplicates).
    Heard,
    /// Would be forwarded, but the transmit queue is full: drop.
    QueueFull,
    /// Queue it for retransmission.
    Forward,
}

pub(crate) struct Repeater {
    dedup: Dedup,
}

impl Repeater {
    pub(crate) const fn new() -> Self {
        Self { dedup: Dedup::new() }
    }

    /// Decide about a received frame with payload hash `h`.
    pub(crate) fn on_frame(&mut self, h: u32, now: Instant, repeat: bool, queue_full: bool) -> Verdict {
        if self.dedup.seen(h, now) {
            return Verdict::Duplicate;
        }
        if !repeat {
            self.dedup.insert(h, now);
            return Verdict::Heard;
        }
        if queue_full {
            return Verdict::QueueFull;
        }
        self.dedup.insert(h, now);
        Verdict::Forward
    }

    /// Remember a frame we transmit ourselves (e.g. our announce), so we don't
    /// forward it when another repeater echoes it back.
    pub(crate) fn remember(&mut self, h: u32, now: Instant) {
        self.dedup.insert(h, now);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn verdicts() {
        let mut r = Repeater::new();
        let t = Instant::from_secs(1);
        assert_eq!(r.on_frame(1, t, true, false), Verdict::Forward);
        assert_eq!(r.on_frame(1, t, true, false), Verdict::Duplicate);
        assert_eq!(r.on_frame(2, t, true, true), Verdict::QueueFull);
        assert_eq!(r.on_frame(3, t, false, false), Verdict::Heard);
        assert_eq!(r.on_frame(3, t, true, false), Verdict::Duplicate);
        // Expired entries are forgotten.
        let later = t + Duration::from_millis(DEDUP_EXPIRY_MS);
        assert_eq!(r.on_frame(1, later, true, false), Verdict::Forward);
        r.remember(9, later);
        assert_eq!(r.on_frame(9, later, true, false), Verdict::Duplicate);
        // One of ours remembered while the frame was being handled.
        r.remember(10, later + Duration::from_millis(5));
        assert_eq!(r.on_frame(11, later, true, false), Verdict::Forward);
    }
}
