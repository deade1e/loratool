//! The board's status: a record for the host (INFO), and a short version for
//! our announces.
//!
//! The record: binary, little-endian, fixed 61 bytes:
//!
//! | offset | size | field                                   |
//! |--------|------|-----------------------------------------|
//! | 0      | 3    | magic `b"LRB"`   |
//! | 3      | 3    | firmware version: major, minor, patch   |
//! | 6      | 4    | node id (board-specific unique id)      |
//! | 10     | 4    | uptime, seconds                         |
//! | 14     | 2    | battery mV (`0xFFFF` = unknown)         |
//! | 16     | 4    | frames received with valid CRC          |
//! | 20     | 4    | frames transmitted (all, ours too)      |
//! | 24     | 4    | dropped: duplicate                      |
//! | 28     | 4    | dropped: CRC error                      |
//! | 32     | 4    | dropped: header error                   |
//! | 36     | 4    | dropped: queue full                     |
//! | 40     | 4    | unused, 0 (was: CAD found channel busy) |
//! | 44     | 2    | temperature, 0.25 °C units, signed (`0x7FFF` = unknown) |
//! | 46     | 1    | cause of the last reboot ([`ResetReason`])               |
//! | 47     | 2    | watchdog resets since power-on                           |
//! | 49     | 4    | low-battery shutdowns since boot                         |
//! | 53     | 4    | seconds spent in low-battery shutdown since boot         |
//! | 57     | 4    | frames not sent: duty-cycle limit reached                |
//!
//! `tools/loratool.py` decodes it: change both together.

pub const MAGIC: [u8; 3] = *b"LRB";
pub const LEN: usize = 61;
/// Size of [`Status::announce_info`].
pub const INFO_LEN: usize = 14;
const TEMP_UNKNOWN: i16 = 0x7FFF;

/// Counters since boot.
#[derive(Clone, Copy, Default)]
pub struct Stats {
    pub rx_ok: u32,
    pub tx: u32,
    pub dup: u32,
    pub crc_err: u32,
    pub header_err: u32,
    pub queue_full: u32,
    /// Times the low-battery cutoff shut the repeater down.
    pub lowbatt_shutdowns: u32,
    /// Total seconds spent shut down by the cutoff (counted on resume).
    pub lowbatt_s: u32,
    /// Frames dropped because sending them would exceed the duty cycle.
    pub duty_drops: u32,
}

/// Why the board last (re)booted, as reported by the board crate.
/// Portable codes; each board maps its MCU's reset register onto them.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u8)]
pub enum ResetReason {
    Unknown = 0,
    /// Power applied (or brown-out).
    PowerOn = 1,
    /// Reset pin (e.g. double-tap to the bootloader and back).
    Pin = 2,
    /// Hardware watchdog: the main loop hung.
    Watchdog = 3,
    /// Software-requested reset (panic handler, radio init failure, ...).
    Software = 4,
    /// CPU lockup (hard fault while handling a fault).
    Lockup = 5,
}

impl ResetReason {
    pub fn name(self) -> &'static str {
        match self {
            Self::Unknown => "unknown",
            Self::PowerOn => "power-on",
            Self::Pin => "reset pin",
            Self::Watchdog => "watchdog",
            Self::Software => "software",
            Self::Lockup => "lockup",
        }
    }
}

/// Reset information the board supplies (see `Board::reset_info`).
#[derive(Clone, Copy)]
pub struct ResetInfo {
    pub reason: ResetReason,
    /// Watchdog resets since the last power-on.
    pub watchdog_resets: u16,
}

impl ResetInfo {
    /// Count watchdog resets. Call once at boot; `kept`: memory that survives
    /// a reset but not power loss (magic, count, check). Garbage in it, e.g.
    /// after power-on or from the bootloader, restarts the count.
    pub fn at_boot(reason: ResetReason, kept: &mut [u32; 3]) -> Self {
        const MAGIC: u32 = 0x4C52_4250; // "LRBP"
        let check = |count: u32| MAGIC ^ count ^ 0xA5A5_A5A5;
        let [magic, mut count, sum] = *kept;
        if reason == ResetReason::PowerOn || magic != MAGIC || sum != check(count) {
            count = 0;
        }
        if reason == ResetReason::Watchdog {
            count = count.saturating_add(1);
        }
        *kept = [MAGIC, count, check(count)];
        Self { reason, watchdog_resets: count.min(u16::MAX as u32) as u16 }
    }
}

pub struct Status {
    /// Firmware version (major, minor, patch).
    pub firmware: [u8; 3],
    pub node_id: u32,
    pub uptime_s: u32,
    pub battery_mv: Option<u16>,
    /// Board temperature in 0.25 °C units (e.g. 128 = 32.0 °C).
    pub temp_quarter_c: Option<i16>,
    pub reset: ResetInfo,
    pub stats: Stats,
}

/// [`crate::VERSION`] as bytes (major, minor, patch).
pub const FIRMWARE: [u8; 3] = parse_version(crate::VERSION);

/// Parse "major.minor.patch" at compile time, e.g.
/// `const V: [u8; 3] = parse_version(env!("CARGO_PKG_VERSION"));`
/// Missing or non-numeric parts become 0; each part is truncated to a byte.
pub const fn parse_version(s: &str) -> [u8; 3] {
    let b = s.as_bytes();
    let mut out = [0u8; 3];
    let (mut part, mut i) = (0, 0);
    while i < b.len() && part < 3 {
        match b[i] {
            b'.' => part += 1,
            c @ b'0'..=b'9' => out[part] = out[part].wrapping_mul(10).wrapping_add(c - b'0'),
            _ => break, // e.g. "-alpha" suffix
        }
        i += 1;
    }
    out
}

fn put_u32(b: &mut [u8], o: usize, v: u32) {
    b[o..o + 4].copy_from_slice(&v.to_le_bytes());
}

impl Status {
    pub fn encode(&self) -> [u8; LEN] {
        let s = &self.stats;
        let mut b = [0u8; LEN];
        b[0..3].copy_from_slice(&MAGIC);
        b[3..6].copy_from_slice(&self.firmware);
        put_u32(&mut b, 6, self.node_id);
        put_u32(&mut b, 10, self.uptime_s);
        b[14..16].copy_from_slice(&self.battery_mv.unwrap_or(0xFFFF).to_le_bytes());
        let counters = [s.rx_ok, s.tx, s.dup, s.crc_err, s.header_err, s.queue_full, 0];
        for (i, c) in counters.iter().enumerate() {
            put_u32(&mut b, 16 + i * 4, *c);
        }
        b[44..46].copy_from_slice(&self.temp_quarter_c.unwrap_or(TEMP_UNKNOWN).to_le_bytes());
        b[46] = self.reset.reason as u8;
        b[47..49].copy_from_slice(&self.reset.watchdog_resets.to_le_bytes());
        put_u32(&mut b, 49, s.lowbatt_shutdowns);
        put_u32(&mut b, 53, s.lowbatt_s);
        put_u32(&mut b, 57, s.duty_drops);
        b
    }

    /// What our announce says besides the name (node id, battery, days up).
    /// Small, so the announce still fits in one frame when another node adds
    /// its id. A msgpack byte string:
    ///
    /// | offset | size | field                                       |
    /// |--------|------|---------------------------------------------|
    /// | 0      | 3    | firmware version: major, minor, patch       |
    /// | 3      | 1    | temperature, °C, signed (-128 = unknown)    |
    /// | 4      | 1    | cause of the last reboot ([`ResetReason`])  |
    /// | 5      | 1    | watchdog resets since power-on (at most 255) |
    /// | 6      | 2    | frames received, little-endian, wraps around |
    /// | 8      | 2    | frames transmitted, same                    |
    /// | 10     | 1    | frames not sent: queue full or duty-cycle limit (at most 255) |
    /// | 11     | 1    | low-battery shutdowns since boot (at most 255) |
    pub fn announce_info(&self) -> [u8; INFO_LEN] {
        let s = &self.stats;
        let small = |v: u32| v.min(255) as u8;
        let [major, minor, patch] = self.firmware;
        let temp = self.temp_quarter_c.map_or(-128, |t| (t / 4).clamp(-127, 127) as i8);
        let ([rx0, rx1, ..], [tx0, tx1, ..]) = (s.rx_ok.to_le_bytes(), s.tx.to_le_bytes());
        let watchdog = small(self.reset.watchdog_resets.into());
        let dropped = small(s.queue_full.saturating_add(s.duty_drops));
        let (reason, low) = (self.reset.reason as u8, small(s.lowbatt_shutdowns));
        [0xC4, 12, major, minor, patch, temp as u8, reason, watchdog, rx0, rx1, tx0, tx1, dropped, low]
    }
}

#[cfg(test)]
mod tests {
    // Host-side tests: `cargo test` in loratool-core (runs on the PC, not the board).
    extern crate std;
    use super::*;

    fn sample() -> Status {
        Status {
            firmware: [0, 2, 0],
            node_id: 0x3de3_70a2,
            uptime_s: 1862,
            battery_mv: Some(4383),
            temp_quarter_c: Some(-7), // -1.75 °C
            reset: ResetInfo { reason: ResetReason::Watchdog, watchdog_resets: 2 },
            stats: Stats {
                rx_ok: 3,
                tx: 3,
                dup: 1,
                crc_err: 0,
                header_err: 2,
                queue_full: 0,
                lowbatt_shutdowns: 1,
                lowbatt_s: 3600,
                duty_drops: 4,
            },
        }
    }

    #[test]
    fn watchdog_resets_counted_until_power_on() {
        let mut kept = [0x1234, 5, 6]; // garbage
        let mut boot = |r| ResetInfo::at_boot(r, &mut kept).watchdog_resets;
        assert_eq!(boot(ResetReason::Watchdog), 1);
        assert_eq!(boot(ResetReason::Software), 1);
        assert_eq!(boot(ResetReason::Watchdog), 2);
        assert_eq!(boot(ResetReason::PowerOn), 0);
    }

    /// Fields at their documented offsets.
    #[test]
    fn layout() {
        let b = sample().encode();
        assert_eq!(&b[0..6], b"LRB\x00\x02\x00");
        assert_eq!(b[6..10], 0x3de3_70a2u32.to_le_bytes());
        assert_eq!(b[14..16], 4383u16.to_le_bytes());
        assert_eq!(b[44..46], (-7i16).to_le_bytes());
        assert_eq!(b[46], ResetReason::Watchdog as u8);
        assert_eq!(b[47..49], 2u16.to_le_bytes());
        assert_eq!(b[53..57], 3600u32.to_le_bytes());
        assert_eq!(b[57..61], 4u32.to_le_bytes());
    }

    #[test]
    fn announce_info() {
        let mut s = sample();
        assert_eq!(s.announce_info(), [0xC4, 12, 0, 2, 0, 0xFF, 3, 2, 3, 0, 3, 0, 4, 1]);
        s.temp_quarter_c = None;
        s.reset.watchdog_resets = 300;
        s.stats = Stats { rx_ok: 0x1_0203, tx: 0x0405, queue_full: u32::MAX, lowbatt_shutdowns: 256, ..s.stats };
        assert_eq!(s.announce_info(), [0xC4, 12, 0, 2, 0, 0x80, 3, 255, 3, 2, 5, 4, 255, 255]);
    }

    #[test]
    fn version_parse() {
        assert_eq!(parse_version("0.2.0"), [0, 2, 0]);
        assert_eq!(parse_version("1.12.3-alpha"), [1, 12, 3]);
        assert_eq!(parse_version("3"), [3, 0, 0]);
    }
}
