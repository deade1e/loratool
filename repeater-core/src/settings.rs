//! Runtime radio settings: changed from the USB shell, saved in flash by the
//! board, applied by the repeater without a reboot.
//!
//! One global copy lives here. The shell calls [`set`]; the repeater loop
//! notices through [`CHANGED`], stops listening, and re-configures the radio
//! with [`get`]. Saving to flash is the board's job ([`Settings::to_bytes`] /
//! [`Settings::from_bytes`]), since flash access is MCU-specific.

use crate::config::*;
use core::cell::Cell;
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use lora_phy::mod_params::{Bandwidth, CodingRate, SpreadingFactor};

/// LoRa bandwidths the SX126x supports, in Hz (rounded the way Semtech does).
pub const BANDWIDTHS_HZ: [u32; 10] = [7_810, 10_420, 15_630, 20_830, 31_250, 41_670, 62_500, 125_000, 250_000, 500_000];

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Settings {
    pub frequency_hz: u32,
    /// One of [`BANDWIDTHS_HZ`].
    pub bandwidth_hz: u32,
    /// Spreading factor, 7..=12.
    pub sf: u8,
    /// Coding rate denominator, 5..=8 (4/5 .. 4/8).
    pub cr: u8,
    /// Legacy one-byte sync word (0x12 private, 0x34 LoRaWAN public, ...).
    pub sync_word: u8,
    pub tx_preamble: u16,
    pub rx_preamble: u16,
    /// SX1262 output power, -9..=22 dBm.
    pub tx_power_dbm: i8,
    /// Seconds between status beacons; 0 = off.
    pub beacon_interval_s: u32,
}

impl Settings {
    pub const DEFAULT: Self = Self {
        frequency_hz: DEFAULT_FREQUENCY_HZ,
        bandwidth_hz: DEFAULT_BANDWIDTH_HZ,
        sf: DEFAULT_SF,
        cr: DEFAULT_CR,
        sync_word: DEFAULT_SYNC_WORD,
        tx_preamble: DEFAULT_TX_PREAMBLE,
        rx_preamble: DEFAULT_RX_PREAMBLE,
        tx_power_dbm: DEFAULT_TX_POWER_DBM,
        beacon_interval_s: DEFAULT_BEACON_INTERVAL_S,
    };

    /// Reject anything the radio can't do, so a typo can't leave it in an
    /// endless error / re-init loop.
    pub fn validate(&self) -> Result<(), &'static str> {
        if !(150_000_000..=960_000_000).contains(&self.frequency_hz) {
            return Err("freq must be 150..960 MHz (SX1262 range)");
        }
        if !BANDWIDTHS_HZ.contains(&self.bandwidth_hz) {
            return Err("bw must be one of 7.8 10.4 15.6 20.8 31.25 41.7 62.5 125 250 500 kHz");
        }
        if !(7..=12).contains(&self.sf) {
            return Err("sf must be 7..12");
        }
        if !(5..=8).contains(&self.cr) {
            return Err("cr must be 5..8 (4/5..4/8)");
        }
        if !(6..=1000).contains(&self.tx_preamble) || !(6..=1000).contains(&self.rx_preamble) {
            return Err("preambles must be 6..1000 symbols");
        }
        if !(-9..=22).contains(&self.tx_power_dbm) {
            return Err("power must be -9..22 dBm");
        }
        if self.beacon_interval_s != 0 && self.beacon_interval_s < 60 {
            return Err("beacon interval must be 0 (off) or >= 60 s");
        }
        Ok(())
    }

    // ---- lora-phy types ----

    pub fn bandwidth(&self) -> Bandwidth {
        match self.bandwidth_hz {
            7_810 => Bandwidth::_7KHz,
            10_420 => Bandwidth::_10KHz,
            15_630 => Bandwidth::_15KHz,
            20_830 => Bandwidth::_20KHz,
            31_250 => Bandwidth::_31KHz,
            41_670 => Bandwidth::_41KHz,
            125_000 => Bandwidth::_125KHz,
            250_000 => Bandwidth::_250KHz,
            500_000 => Bandwidth::_500KHz,
            _ => Bandwidth::_62KHz,
        }
    }

    pub fn spreading_factor(&self) -> SpreadingFactor {
        match self.sf {
            7 => SpreadingFactor::_7,
            9 => SpreadingFactor::_9,
            10 => SpreadingFactor::_10,
            11 => SpreadingFactor::_11,
            12 => SpreadingFactor::_12,
            _ => SpreadingFactor::_8,
        }
    }

    pub fn coding_rate(&self) -> CodingRate {
        match self.cr {
            6 => CodingRate::_4_6,
            7 => CodingRate::_4_7,
            8 => CodingRate::_4_8,
            _ => CodingRate::_4_5,
        }
    }

    /// SX126x two-byte form of the legacy sync word: 0xYZ -> 0xY4Z4
    /// (0x12 -> 0x1424, 0x34 -> 0x3444).
    pub fn sync_word_sx126x(&self) -> u16 {
        let s = self.sync_word as u16;
        ((s & 0xF0) << 8) | 0x0400 | ((s & 0x0F) << 4) | 0x0004
    }

    // ---- Airtime ----

    pub fn symbol_us(&self) -> u64 {
        ((1u64 << self.sf) * 1_000_000) / self.bandwidth_hz as u64
    }

    /// Time-on-air in microseconds for a payload of `len` bytes (Semtech's
    /// formula, explicit header). Low Data Rate Optimisation is switched on
    /// by the radio driver when a symbol lasts 16 ms or more.
    pub fn airtime_us(&self, len: u32, preamble: u16) -> u64 {
        let sf = self.sf as i64;
        let ldro = if self.symbol_us() >= 16_000 { 1 } else { 0 };
        let crc = if CRC_ON { 16 } else { 0 };
        let num = 8 * len as i64 - 4 * sf + 28 + crc;
        let den = 4 * (sf - 2 * ldro);
        let blocks = if num > 0 { (num + den - 1) / den } else { 0 };
        let payload_syms = 8 + blocks as u64 * self.cr as u64;
        // preamble + 4.25 symbols of sync word / start-of-frame
        (preamble as u64 * 4 + 17) * self.symbol_us() / 4 + payload_syms * self.symbol_us()
    }

    /// After a "preamble detected" interrupt, don't transmit for at most this
    /// long: the longest possible frame plus margin. After that we assume a
    /// false detection.
    pub fn rx_guard_ms(&self) -> u64 {
        self.airtime_us(255, self.rx_preamble) / 1000 + 200
    }

    // ---- Flash storage ----

    /// Stored size; a multiple of 4 so it can be written to NOR flash as is.
    pub const STORED_LEN: usize = 28;
    const MAGIC: [u8; 3] = *b"LRS";
    /// Bump if the stored layout changes; old data is then ignored (defaults).
    const LAYOUT: u8 = 1;

    pub fn to_bytes(&self) -> [u8; Self::STORED_LEN] {
        let mut b = [0u8; Self::STORED_LEN];
        b[0..3].copy_from_slice(&Self::MAGIC);
        b[3] = Self::LAYOUT;
        b[4..8].copy_from_slice(&self.frequency_hz.to_le_bytes());
        b[8..12].copy_from_slice(&self.bandwidth_hz.to_le_bytes());
        b[12] = self.sf;
        b[13] = self.cr;
        b[14] = self.sync_word;
        b[15] = self.tx_power_dbm as u8;
        b[16..18].copy_from_slice(&self.tx_preamble.to_le_bytes());
        b[18..20].copy_from_slice(&self.rx_preamble.to_le_bytes());
        b[20..24].copy_from_slice(&self.beacon_interval_s.to_le_bytes());
        let sum = crate::repeater::hash(&b[..24]);
        b[24..28].copy_from_slice(&sum.to_le_bytes());
        b
    }

    /// `None` for erased flash, garbage, another layout, or invalid values.
    pub fn from_bytes(b: &[u8]) -> Option<Self> {
        if b.len() < Self::STORED_LEN || b[0..3] != Self::MAGIC || b[3] != Self::LAYOUT {
            return None;
        }
        let sum = u32::from_le_bytes([b[24], b[25], b[26], b[27]]);
        if sum != crate::repeater::hash(&b[..24]) {
            return None;
        }
        let u32_at = |o: usize| u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]);
        let s = Self {
            frequency_hz: u32_at(4),
            bandwidth_hz: u32_at(8),
            sf: b[12],
            cr: b[13],
            sync_word: b[14],
            tx_power_dbm: b[15] as i8,
            tx_preamble: u16::from_le_bytes([b[16], b[17]]),
            rx_preamble: u16::from_le_bytes([b[18], b[19]]),
            beacon_interval_s: u32_at(20),
        };
        s.validate().ok().map(|_| s)
    }
}

impl core::fmt::Display for Settings {
    fn fmt(&self, f: &mut core::fmt::Formatter) -> core::fmt::Result {
        let f_khz = self.frequency_hz / 1000;
        write!(
            f,
            "freq={}.{:03} MHz bw={}.{:02} kHz sf={} cr=4/{} sync=0x{:02x} txpre={} rxpre={} power={} dBm beacon=",
            f_khz / 1000,
            f_khz % 1000,
            self.bandwidth_hz / 1000,
            (self.bandwidth_hz % 1000) / 10,
            self.sf,
            self.cr,
            self.sync_word,
            self.tx_preamble,
            self.rx_preamble,
            self.tx_power_dbm
        )?;
        match self.beacon_interval_s {
            0 => write!(f, "off"),
            s => write!(f, "{}s", s),
        }
    }
}

static CURRENT: Mutex<CriticalSectionRawMutex, Cell<Settings>> = Mutex::new(Cell::new(Settings::DEFAULT));

/// Signalled by [`set`]; the repeater loop waits on it to re-configure the radio.
pub static CHANGED: Signal<CriticalSectionRawMutex, ()> = Signal::new();

/// The settings currently in use.
pub fn get() -> Settings {
    CURRENT.lock(|c| c.get())
}

/// Install settings loaded at boot (e.g. from flash), before the repeater
/// starts. Unlike [`set`] it doesn't signal a change.
pub fn init(s: Settings) -> Result<(), &'static str> {
    s.validate()?;
    CURRENT.lock(|c| c.set(s));
    Ok(())
}

/// Validate and apply new settings (not saved to flash: the board does that).
pub fn set(s: Settings) -> Result<(), &'static str> {
    s.validate()?;
    CURRENT.lock(|c| c.set(s));
    CHANGED.signal(());
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sync_word_conversion() {
        let mut s = Settings::DEFAULT;
        assert_eq!(s.sync_word_sx126x(), 0x1424);
        s.sync_word = 0x34;
        assert_eq!(s.sync_word_sx126x(), 0x3444);
        s.sync_word = 0x2b;
        assert_eq!(s.sync_word_sx126x(), 0x24b4);
    }

    #[test]
    fn storage_roundtrip_and_rejects() {
        let s = Settings { sf: 11, bandwidth_hz: 250_000, tx_power_dbm: -3, ..Settings::DEFAULT };
        let b = s.to_bytes();
        assert_eq!(Settings::from_bytes(&b), Some(s));
        assert_eq!(Settings::from_bytes(&[0xFF; 28]), None); // erased flash
        let mut bad = b;
        bad[5] ^= 1;
        assert_eq!(Settings::from_bytes(&bad), None); // checksum
    }

    #[test]
    fn airtime_matches_observed() {
        // Measured on the HT-RA62: 12-byte frame 275 ms, 57-byte beacon 501 ms
        // (both include ~10 ms of SPI/ramp overhead).
        let s = Settings::DEFAULT;
        assert_eq!(s.airtime_us(12, 32) / 1000, 263);
        assert_eq!(s.airtime_us(57, 32) / 1000, 488);
    }
}
