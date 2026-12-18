//! Status beacon frame format.
//!
//! Binary, little-endian, fixed 61 bytes:
//!
//! | offset | size | field                                   |
//! |--------|------|-----------------------------------------|
//! | 0      | 3    | magic `b"LRB"` (LoRa Repeater Beacon)   |
//! | 3      | 3    | firmware version: major, minor, patch   |
//! | 6      | 4    | node id (board-specific unique id)      |
//! | 10     | 4    | uptime, seconds                         |
//! | 14     | 2    | battery mV (`0xFFFF` = unknown)         |
//! | 16     | 4    | frames received with valid CRC          |
//! | 20     | 4    | frames transmitted (incl. beacons)      |
//! | 24     | 4    | dropped: duplicate                      |
//! | 28     | 4    | dropped: CRC error                      |
//! | 32     | 4    | dropped: header error                   |
//! | 36     | 4    | dropped: queue full                     |
//! | 40     | 4    | CAD found channel busy (back-offs)      |
//! | 44     | 2    | temperature, 0.25 °C units, signed (`0x7FFF` = unknown) |
//! | 46     | 1    | cause of the last reboot ([`ResetReason`])               |
//! | 47     | 2    | watchdog resets since power-on                           |
//! | 49     | 4    | low-battery shutdowns since boot                         |
//! | 53     | 4    | seconds spent in low-battery shutdown since boot         |
//! | 57     | 4    | frames not sent: duty-cycle limit reached                |
//!
//! There is no separate format-version byte: the layout is identified by the
//! firmware version right after the magic. Every firmware since 0.2.0 uses
//! this layout. **If a future firmware changes the layout, `decode` must pick
//! the layout from the firmware version.**
//!
//! MeshCore / Reticulum nodes that hear a beacon treat it as an invalid packet
//! and ignore it. Uptime changes every beacon, so two beacons never hash the same.

pub const MAGIC: [u8; 3] = *b"LRB";
pub const LEN: usize = 61;
const TEMP_UNKNOWN: i16 = 0x7FFF;

/// Counters kept by the repeater, reported in beacons.
#[derive(Clone, Copy, Default)]
pub struct Stats {
    pub rx_ok: u32,
    pub tx: u32,
    pub dup: u32,
    pub crc_err: u32,
    pub header_err: u32,
    pub queue_full: u32,
    pub cad_busy: u32,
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
    fn from_u8(v: u8) -> Self {
        match v {
            1 => Self::PowerOn,
            2 => Self::Pin,
            3 => Self::Watchdog,
            4 => Self::Software,
            5 => Self::Lockup,
            _ => Self::Unknown,
        }
    }

    fn name(self) -> &'static str {
        match self {
            Self::Unknown => "unknown",
            Self::PowerOn => "power-on",
            Self::Pin => "pin",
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

/// [`crate::VERSION`] as sent in beacons (major, minor, patch).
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

fn u32_at(b: &[u8], o: usize) -> u32 {
    u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]])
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
        let counters = [s.rx_ok, s.tx, s.dup, s.crc_err, s.header_err, s.queue_full, s.cad_busy];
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

    /// `None` if `buf` is not a beacon we understand.
    pub fn decode(buf: &[u8]) -> Option<Self> {
        if buf.len() != LEN || buf[0..3] != MAGIC {
            return None;
        }
        let mv = u16::from_le_bytes([buf[14], buf[15]]);
        let t = i16::from_le_bytes([buf[44], buf[45]]);
        let c = |i: usize| u32_at(buf, 16 + i * 4);
        Some(Self {
            firmware: [buf[3], buf[4], buf[5]],
            node_id: u32_at(buf, 6),
            uptime_s: u32_at(buf, 10),
            battery_mv: (mv != 0xFFFF).then_some(mv),
            temp_quarter_c: (t != TEMP_UNKNOWN).then_some(t),
            reset: ResetInfo {
                reason: ResetReason::from_u8(buf[46]),
                watchdog_resets: u16::from_le_bytes([buf[47], buf[48]]),
            },
            stats: Stats {
                rx_ok: c(0),
                tx: c(1),
                dup: c(2),
                crc_err: c(3),
                header_err: c(4),
                queue_full: c(5),
                cad_busy: c(6),
                lowbatt_shutdowns: u32_at(buf, 49),
                lowbatt_s: u32_at(buf, 53),
                duty_drops: u32_at(buf, 57),
            },
        })
    }
}

impl core::fmt::Display for Status {
    fn fmt(&self, f: &mut core::fmt::Formatter) -> core::fmt::Result {
        let s = &self.stats;
        let [a, b, c] = self.firmware;
        write!(f, "id={:08x} fw={}.{}.{} up={}s bat=", self.node_id, a, b, c, self.uptime_s)?;
        match self.battery_mv {
            Some(mv) => write!(f, "{}mV", mv)?,
            None => write!(f, "?")?,
        }
        match self.temp_quarter_c {
            // Print quarter degrees as e.g. "31.25C" without floats.
            Some(q) => {
                let sign = if q < 0 { "-" } else { "" };
                let a = q.unsigned_abs();
                write!(f, " temp={}{}.{:02}C", sign, a / 4, (a % 4) * 25)?
            }
            None => write!(f, " temp=?")?,
        }
        write!(
            f,
            " rx={} tx={} dup={} crc={} hdr={} qfull={} cadbusy={} duty={} reset={} wdt={} lowbatt={}x/{}s",
            s.rx_ok,
            s.tx,
            s.dup,
            s.crc_err,
            s.header_err,
            s.queue_full,
            s.cad_busy,
            s.duty_drops,
            self.reset.reason.name(),
            self.reset.watchdog_resets,
            s.lowbatt_shutdowns,
            s.lowbatt_s
        )
    }
}

/// When the node's own beacon is due. Interval 0 = beacons off.
pub(crate) struct Schedule {
    next: Option<embassy_time::Instant>,
}

impl Schedule {
    pub(crate) const fn new() -> Self {
        Self { next: None }
    }

    pub(crate) fn next(&self) -> Option<embassy_time::Instant> {
        self.next
    }

    /// Settings (re)applied: switch beacons off, or schedule the first one
    /// soon if they were off.
    pub(crate) fn apply(&mut self, interval_s: u32, now: embassy_time::Instant) {
        match (interval_s, self.next) {
            (0, _) => self.next = None,
            (_, None) => self.soon(interval_s, now),
            _ => {}
        }
    }

    /// Next one `BEACON_FIRST_S` from now (after boot or resuming).
    pub(crate) fn soon(&mut self, interval_s: u32, now: embassy_time::Instant) {
        self.next = (interval_s != 0).then(|| now + embassy_time::Duration::from_secs(crate::config::BEACON_FIRST_S));
    }

    /// One was just sent (or skipped): schedule the following one.
    pub(crate) fn sent(&mut self, interval_s: u32, now: embassy_time::Instant) {
        self.next = (interval_s != 0).then(|| now + embassy_time::Duration::from_secs(interval_s as u64));
    }
}

#[cfg(test)]
mod tests {
    // Host-side tests: `cargo test` in loratool-core (runs on the PC, not the board).
    extern crate std;
    use super::*;
    use std::format;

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
                cad_busy: 1,
                lowbatt_shutdowns: 1,
                lowbatt_s: 3600,
                duty_drops: 4,
            },
        }
    }

    #[test]
    fn roundtrip() {
        let b = sample().encode();
        assert_eq!(&b[0..6], b"LRB\x00\x02\x00");
        let d = Status::decode(&b).unwrap();
        let text = format!("{}", d);
        assert_eq!(text, format!("{}", sample()));
        assert!(text.contains("fw=0.2.0"));
        assert!(text.contains("temp=-1.75C"));
        assert!(text.contains("bat=4383mV"));
        assert!(text.contains("duty=4 reset=watchdog wdt=2 lowbatt=1x/3600s"));
    }

    #[test]
    fn rejects_other_frames() {
        assert!(Status::decode(b"hello").is_none());
        assert!(Status::decode(&sample().encode()[..LEN - 1]).is_none());
    }

    #[test]
    fn version_parse() {
        assert_eq!(parse_version("0.2.0"), [0, 2, 0]);
        assert_eq!(parse_version("1.12.3-alpha"), [1, 12, 3]);
        assert_eq!(parse_version("3"), [3, 0, 0]);
    }
}
