//! Channel access: when the node may transmit.
//!
//! Same rules as RNode_Firmware (`tx_queue_handler`, `update_csma_parameters`,
//! `updateBitrate`, `medium_free`):
//! - the medium is busy while a frame is being received, or while the RSSI
//!   is more than 11 dB above the noise floor (interference);
//! - before transmitting, the medium must stay free for DIFS (2 slots), then
//!   for a random number of slots from the contention window; time spent in
//!   the window is kept if the medium turns busy meanwhile, DIFS restarts;
//! - the window moves up with our own short-term airtime: band 1 (0..14
//!   slots) up to 7 %, then bands 2..4 (15..29, 30..44, 45..59);
//! - a slot is 12 symbols, clamped to 24..100 ms (6 ms minimum above 30 kbps).
//!
//! Different from RNode: loud interference that never stops doesn't block us
//! forever (`LOUD_RECAL_MS`).
//!
//! It samples the channel every [`SAMPLE_MS`] while something is queued, and
//! every [`IDLE_SAMPLE_MS`] otherwise, so the CPU can sleep.

use crate::settings::Settings;
use embassy_time::{Duration, Instant};

/// How often the channel is sampled (RSSI) in CSMA mode, with something to
/// send. RNode: 3 ms, always.
pub(crate) const SAMPLE_MS: u64 = 10;
/// The same with nothing to send: only keeps the noise floor up to date.
const IDLE_SAMPLE_MS: u64 = 1000;
/// The same with `rxsleep`: the radio has to stay awake for it.
pub(crate) const SLEEP_SAMPLE_MS: u64 = 10_000;
/// Time for the radio to start receiving before a sample.
pub(crate) const SETTLE_MS: u64 = 15;
/// RSSI this far above the noise floor counts as interference.
pub(crate) const INTERFERENCE_DB: i16 = 11;
/// Interference that lasts this long below `RECAL_LIMIT_DBM` is taken as a
/// wrong noise floor (LNA gain change, new antenna...): estimate it again.
const RECAL_MS: u64 = 2500;
const RECAL_LIMIT_DBM: i16 = -83;
/// The same at any level. Longer than any transmission, so that we don't take
/// one for noise and talk over it.
const LOUD_RECAL_MS: u64 = 30_000;
const BANDS: u8 = 4;
const WINDOWS_PER_BAND: u8 = 15;
const BAND_1_MAX_AIRTIME_PCT: i64 = 7;
const BAND_N_MIN_AIRTIME_PCT: i64 = 85;

/// Timing derived from the radio settings.
#[derive(Clone, Copy, PartialEq, Debug)]
pub(crate) struct Timing {
    pub(crate) slot_ms: u16,
    pub(crate) difs_ms: u16,
    /// Send the whole queue once access is won (RNode: unless the bitrate
    /// is above 14 kbps, then one frame per access).
    pub(crate) flush: bool,
}

pub(crate) fn timing(s: &Settings) -> Timing {
    let bitrate = s.bitrate();
    let slot_min = if bitrate > 30_000.0 { 24 - 18 } else { 24 };
    let mut slot = ((s.symbol_ms() * 12.0) as u16).min(100);
    if slot < 24 {
        slot = slot_min;
    }
    Timing { slot_ms: slot, difs_ms: 2 * slot, flush: bitrate <= 14_000.0 }
}

/// Contention-window band (1..=4) for our short-term airtime (percent * 100).
pub(crate) fn band(airtime_short: u64) -> u8 {
    let pct = (airtime_short / 100) as i64;
    if pct <= BAND_1_MAX_AIRTIME_PCT {
        return 1;
    }
    // Arduino `map(pct + 7, 7, 85, 2, 4)`, as RNode does it.
    let at = pct + BAND_1_MAX_AIRTIME_PCT;
    let b = (at - BAND_1_MAX_AIRTIME_PCT) * (BANDS as i64 - 2) / (BAND_N_MIN_AIRTIME_PCT - BAND_1_MAX_AIRTIME_PCT) + 2;
    b.clamp(2, BANDS as i64) as u8
}

/// Window of a band: (first, last) slot count.
pub(crate) fn window(band: u8) -> (u8, u8) {
    ((band - 1) * WINDOWS_PER_BAND, band * WINDOWS_PER_BAND - 1)
}

/// Access state for the frame at the head of the queue.
pub(crate) struct Access {
    /// Slots to wait (drawn once per frame), as ms.
    cw_target_ms: Option<u64>,
    difs_start: Option<Instant>,
    cw_start: Option<Instant>,
    cw_passed_ms: u64,
}

impl Access {
    pub(crate) const fn new() -> Self {
        Self { cw_target_ms: None, difs_start: None, cw_start: None, cw_passed_ms: 0 }
    }

    /// Advance with the medium state at `now`; true = transmit now (the
    /// state is then reset for the next frame). `random` draws the slot
    /// count: any u32, reduced to the band's window here.
    pub(crate) fn step(&mut self, now: Instant, free: bool, t: &Timing, band: u8, random: u32) -> bool {
        let target = *self.cw_target_ms.get_or_insert_with(|| {
            // Arduino `random(min, max)` = min..max-1.
            let (lo, hi) = window(band);
            (lo as u32 + random % (hi - lo) as u32) as u64 * t.slot_ms as u64
        });
        let Some(difs_start) = self.difs_start else {
            if free {
                self.difs_start = Some(now);
            }
            return false;
        };
        if !free {
            // Busy again: DIFS starts over; window time already waited is kept.
            self.difs_start = None;
            self.cw_start = None;
            return false;
        }
        if now < difs_start + Duration::from_millis(t.difs_ms as u64) {
            return false;
        }
        let Some(cw_start) = self.cw_start else {
            self.cw_start = Some(now);
            return false;
        };
        self.cw_passed_ms += (now - cw_start).as_millis();
        self.cw_start = Some(now);
        if self.cw_passed_ms < target {
            return false;
        }
        *self = Self::new();
        true
    }
}

/// Noise floor (average of the last 128 quiet RSSI samples, like RNode)
/// and interference detection.
pub(crate) struct NoiseFloor {
    samples: [i16; 128],
    n: usize,
    next: usize,
    /// Start of the current interference: at any level, and below
    /// `RECAL_LIMIT_DBM`.
    interference_since: Option<Instant>,
    low_since: Option<Instant>,
}

impl NoiseFloor {
    pub(crate) const fn new() -> Self {
        Self { samples: [0; 128], n: 0, next: 0, interference_since: None, low_since: None }
    }

    pub(crate) fn reset(&mut self) {
        *self = Self::new();
    }

    /// Current estimate (dBm), `None` before the first sample.
    pub(crate) fn get(&self) -> Option<i16> {
        (self.n > 0).then(|| (self.samples[..self.n].iter().map(|&v| v as i32).sum::<i32>() / self.n as i32) as i16)
    }

    /// Is `rssi` interference (well above the floor, no frame arriving)?
    pub(crate) fn is_interference(&self, rssi: i16) -> bool {
        self.get().is_some_and(|nf| rssi > nf + INTERFERENCE_DB)
    }

    /// When to take the next sample, in ms. Slowly only if nothing is queued,
    /// the estimate is complete and the channel is free: whether interference
    /// lasts (`RECAL_MS`) can't be told from samples far apart.
    pub(crate) fn next_sample_ms(&self, queued: bool, busy: bool) -> u64 {
        if queued || busy || self.n < self.samples.len() { SAMPLE_MS } else { IDLE_SAMPLE_MS }
    }

    /// Feed a valid RSSI sample taken while no frame was arriving.
    pub(crate) fn sample(&mut self, rssi: i16, now: Instant) {
        if self.is_interference(rssi) {
            // Persistent: it's the noise floor that changed.
            let since = *self.interference_since.get_or_insert(now);
            let low_since = (rssi < RECAL_LIMIT_DBM).then(|| self.low_since.unwrap_or(now));
            self.low_since = low_since;
            if now - since >= Duration::from_millis(LOUD_RECAL_MS)
                || low_since.is_some_and(|t| now - t >= Duration::from_millis(RECAL_MS))
            {
                self.reset();
            }
            return;
        }
        (self.interference_since, self.low_since) = (None, None);
        self.samples[self.next] = rssi;
        self.next = (self.next + 1) % self.samples.len();
        self.n = (self.n + 1).min(self.samples.len());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ms(v: u64) -> Instant {
        Instant::from_millis(v)
    }

    #[test]
    fn timing_like_rnode() {
        // SF8 / 62.5 kHz: symbol 4.096 ms -> slot 49 ms, DIFS 98 ms, slow -> flush.
        let s = Settings { sf: 8, bandwidth_hz: 62_500, cr: 5, ..Settings::UNCONFIGURED };
        assert_eq!(timing(&s), Timing { slot_ms: 49, difs_ms: 98, flush: true });
        // SF7 / 500 kHz (21.9 kbps): 12 symbols = 3 ms -> 24 ms minimum,
        // above 14 kbps -> one frame per access.
        let s = Settings { sf: 7, bandwidth_hz: 500_000, cr: 5, ..Settings::UNCONFIGURED };
        assert_eq!(timing(&s), Timing { slot_ms: 24, difs_ms: 48, flush: false });
    }

    #[test]
    fn samples_slowly_only_when_idle() {
        let mut nf = NoiseFloor::new();
        assert_eq!(nf.next_sample_ms(false, false), SAMPLE_MS); // no estimate yet
        for i in 0..128 {
            nf.sample(-110, ms(i * SAMPLE_MS));
        }
        assert_eq!(nf.next_sample_ms(false, false), IDLE_SAMPLE_MS);
        assert_eq!(nf.next_sample_ms(true, false), SAMPLE_MS);
        assert_eq!(nf.next_sample_ms(false, true), SAMPLE_MS);
    }

    #[test]
    fn bands() {
        assert_eq!(band(0), 1);
        assert_eq!(band(700), 1);
        assert_eq!(band(800), 2);
        assert_eq!(band(4000), 3);
        assert_eq!(band(10_000), 4);
        assert_eq!(window(1), (0, 14));
        assert_eq!(window(4), (45, 59));
    }

    #[test]
    fn access_waits_difs_then_window() {
        let t = Timing { slot_ms: 50, difs_ms: 100, flush: true };
        let mut a = Access::new();
        // random 3 in band 1 -> 3 slots = 150 ms after DIFS.
        assert!(!a.step(ms(0), true, &t, 1, 3)); // DIFS starts
        assert!(!a.step(ms(90), true, &t, 1, 3));
        assert!(!a.step(ms(100), true, &t, 1, 3)); // window starts
        assert!(!a.step(ms(200), true, &t, 1, 3)); // 100 of 150
        // Busy: DIFS again, the 100 ms already waited are kept.
        assert!(!a.step(ms(210), false, &t, 1, 3));
        assert!(!a.step(ms(300), true, &t, 1, 3)); // DIFS starts
        assert!(!a.step(ms(400), true, &t, 1, 3)); // window resumes
        assert!(!a.step(ms(440), true, &t, 1, 3)); // 140
        assert!(a.step(ms(450), true, &t, 1, 3)); // 150: go
        // Fresh state for the next frame.
        assert!(!a.step(ms(460), true, &t, 1, 3));
    }

    #[test]
    fn noise_floor_and_interference() {
        let mut nf = NoiseFloor::new();
        assert_eq!(nf.get(), None);
        for i in 0..10 {
            nf.sample(-110, ms(i));
        }
        assert_eq!(nf.get(), Some(-110));
        assert!(!nf.is_interference(-100));
        assert!(nf.is_interference(-98));
        // Interference isn't averaged in.
        nf.sample(-60, ms(20));
        assert_eq!(nf.get(), Some(-110));
        // Low-level "interference" for 2.5 s: floor re-estimated.
        nf.sample(-90, ms(1000));
        nf.sample(-90, ms(3500));
        assert_eq!(nf.get(), None);
    }

    #[test]
    fn loud_noise_doesnt_block_forever() {
        let mut nf = NoiseFloor::new();
        nf.sample(-110, ms(0));
        // Loud for 29 s, then a quiet moment: a transmission, floor kept.
        for t in 1..30 {
            nf.sample(-60, ms(t * 1000));
        }
        nf.sample(-110, ms(30_000));
        assert_eq!(nf.get(), Some(-110));
        // Loud without a break, moving around the limit: after 30 s it's the
        // new floor.
        for t in 31..61 {
            nf.sample(if t % 2 == 0 { -84 } else { -80 }, ms(t * 1000));
            assert!(nf.is_interference(-80));
        }
        nf.sample(-80, ms(61_000));
        assert_eq!(nf.get(), None);
        nf.sample(-80, ms(61_010));
        assert!(!nf.is_interference(-80));
        // Quiet again: it follows down.
        for t in 0..128 {
            nf.sample(-110, ms(62_000 + t * 10));
        }
        assert_eq!(nf.get(), Some(-110));
    }
}
