//! RNode airtime locks: the limits a Reticulum host sets with
//! `CMD_ST_ALOCK` / `CMD_LT_ALOCK` (`airtime_limit_short` / `_long`).
//!
//! Same accounting as RNode_Firmware (`add_airtime` / `update_airtime`):
//! transmit time goes into 7.5 s bins covering one hour (480 bins).
//! - short-term airtime = the current and previous bin, averaged (~15 s);
//! - long-term airtime = all bins summed over the hour.
//!
//! While either is at or above its limit the node is "locked": queued
//! frames are held (not dropped, unlike the duty-cycle limit) until enough
//! airtime has aged out. Limits are percent * 100 (1000 = 10 %), 0 = off.

use embassy_time::Instant;

const BIN_MS: u64 = 7_500;
const BINS: usize = 480; // 3600 s / 7.5 s
const LONG_MS: u64 = BIN_MS * BINS as u64;

pub(crate) struct Airtime {
    /// Milliseconds of airtime per bin (at most 7500... or a bit more for a
    /// long frame accounted at once; saturates).
    ms: [u16; BINS],
    /// Absolute bin number (since boot) each slot currently holds.
    bin: [u32; BINS],
}

impl Airtime {
    pub(crate) const fn new() -> Self {
        Self { ms: [0; BINS], bin: [u32::MAX; BINS] }
    }

    fn bin_of(now: Instant) -> u32 {
        (now.as_millis() / BIN_MS) as u32
    }

    /// Airtime in absolute bin `b` (0 if that slot holds an older bin).
    fn get(&self, b: u32) -> u64 {
        let i = b as usize % BINS;
        if self.bin[i] == b { self.ms[i] as u64 } else { 0 }
    }

    /// Account a transmission.
    pub(crate) fn record(&mut self, now: Instant, airtime_ms: u64) {
        let b = Self::bin_of(now);
        let i = b as usize % BINS;
        if self.bin[i] != b {
            self.bin[i] = b;
            self.ms[i] = 0;
        }
        self.ms[i] = self.ms[i].saturating_add(airtime_ms.min(u16::MAX as u64) as u16);
    }

    /// Short-term airtime, percent * 100.
    pub(crate) fn short_term(&self, now: Instant) -> u64 {
        let b = Self::bin_of(now);
        let sum = self.get(b) + b.checked_sub(1).map_or(0, |p| self.get(p));
        sum * 10_000 / (2 * BIN_MS)
    }

    /// Long-term airtime over the last hour, percent * 100.
    pub(crate) fn long_term(&self, now: Instant) -> u64 {
        let b = Self::bin_of(now);
        let sum: u64 = (0..BINS as u32).filter_map(|k| b.checked_sub(k)).map(|x| self.get(x)).sum();
        sum * 10_000 / LONG_MS
    }

    /// Must transmissions wait? `st`/`lt` are the limits (percent * 100, 0 = off).
    pub(crate) fn locked(&self, now: Instant, st: u16, lt: u16) -> bool {
        (st != 0 && self.short_term(now) >= st as u64) || (lt != 0 && self.long_term(now) >= lt as u64)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn locks_like_rnode() {
        let mut a = Airtime::new();
        let t0 = Instant::from_millis(100_000);
        assert!(!a.locked(t0, 1000, 1000));
        // 1.5 s in a 15 s window = 10 % short-term.
        a.record(t0, 1_500);
        assert_eq!(a.short_term(t0), 1000);
        assert!(a.locked(t0, 1000, 0));
        assert!(!a.locked(t0, 1001, 0));
        // Off = never locked.
        assert!(!a.locked(t0, 0, 0));
        // Two bins later the short-term window has moved on...
        let t1 = t0 + embassy_time::Duration::from_millis(2 * BIN_MS);
        assert_eq!(a.short_term(t1), 0);
        // ...but the hour still counts it: 1.5 s / 3600 s = 0.04 %.
        assert_eq!(a.long_term(t1), 4);
        assert!(a.locked(t1, 0, 4));
        // Gone after an hour.
        let t2 = t0 + embassy_time::Duration::from_millis(LONG_MS);
        assert_eq!(a.long_term(t2), 0);
    }
}
