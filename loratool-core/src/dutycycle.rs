//! Duty-cycle limit: caps how much of each hour we spend transmitting.
//!
//! In the EU, the 869.4–869.65 MHz sub-band allows at most 10% duty cycle,
//! i.e. 360 s of transmission per hour (ERC Rec. 70-03 / ETSI EN 300 220);
//! other bands and regions have other limits, so the percentage is a setting.
//!
//! Airtime is accounted in 60 one-minute buckets covering the last hour (a
//! rolling window, accurate to one minute). Before each transmission the
//! node asks [`DutyCycle::allows`]; a frame that doesn't fit is dropped, not
//! delayed, so a busy channel can't build up a backlog of stale frames.

use embassy_time::Instant;

pub(crate) struct DutyCycle {
    /// Milliseconds of airtime per minute bucket.
    ms: [u32; 60],
    /// Which absolute minute (since boot) each bucket currently holds.
    minute: [u64; 60],
}

impl DutyCycle {
    pub(crate) const fn new() -> Self {
        Self { ms: [0; 60], minute: [u64::MAX; 60] }
    }

    /// Airtime used in the last hour, in ms.
    pub(crate) fn used_ms(&self, now: Instant) -> u64 {
        let m = now.as_secs() / 60;
        (0..60)
            .filter(|&i| self.minute[i] != u64::MAX && m.saturating_sub(self.minute[i]) < 60)
            .map(|i| self.ms[i] as u64)
            .sum()
    }

    /// Budget per hour in ms for `percent` (1..=100).
    pub(crate) fn budget_ms(percent: u8) -> u64 {
        3_600_000 * percent as u64 / 100
    }

    /// May we transmit `airtime_ms` now? `percent` 0 = no limit.
    pub(crate) fn allows(&self, now: Instant, airtime_ms: u64, percent: u8) -> bool {
        percent == 0 || self.used_ms(now) + airtime_ms <= Self::budget_ms(percent)
    }

    /// Account a transmission.
    pub(crate) fn record(&mut self, now: Instant, airtime_ms: u64) {
        let m = now.as_secs() / 60;
        let i = (m % 60) as usize;
        if self.minute[i] != m {
            self.minute[i] = m;
            self.ms[i] = 0;
        }
        self.ms[i] = self.ms[i].saturating_add(airtime_ms as u32);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rolling_hour() {
        let mut d = DutyCycle::new();
        let t0 = Instant::from_secs(10);
        // 10% of an hour = 360 s.
        assert!(d.allows(t0, 360_000, 10));
        assert!(!d.allows(t0, 360_001, 10));
        d.record(t0, 300_000);
        assert!(d.allows(t0, 60_000, 10));
        assert!(!d.allows(t0, 60_001, 10));
        // Still counted 59 minutes later...
        assert_eq!(d.used_ms(Instant::from_secs(10 + 59 * 60)), 300_000);
        // ...gone after an hour.
        assert_eq!(d.used_ms(Instant::from_secs(10 + 60 * 60)), 0);
        // 0 = unlimited.
        assert!(d.allows(t0, u64::MAX / 2, 0));
    }
}
