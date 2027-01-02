//! Runtime radio settings: changed from the host tool, saved in flash by the
//! board, applied by the repeater without a reboot.
//!
//! A fresh board has no network settings: frequency, bandwidth, SF and coding
//! rate start "unset" (0) and the radio stays silent until all four are
//! chosen ([`Settings::is_complete`]). They can be set one at a time.
//!
//! One global copy lives here. The host tool (via `rnode.rs`) calls [`set`]; the repeater loop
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

/// Stored for `announce` on; any value but 0 is read as on. Older firmware had
/// the seconds between status beacons there.
const ANNOUNCE_ON: u32 = 1800;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Settings {
    /// 0 = unset.
    pub frequency_hz: u32,
    /// One of [`BANDWIDTHS_HZ`]; 0 = unset.
    pub bandwidth_hz: u32,
    /// Spreading factor, 7..=12; 0 = unset.
    pub sf: u8,
    /// Coding rate denominator, 5..=8 (4/5 .. 4/8); 0 = unset.
    pub cr: u8,
    /// Legacy one-byte sync word (0x12 private, 0x34 LoRaWAN public, ...).
    pub sync_word: u8,
    /// Preamble symbols the network uses; see [`Self::tx_preamble`] and
    /// [`Self::rx_preamble`].
    pub preamble: u16,
    /// SX1262 output power, -9..=22 dBm.
    pub tx_power_dbm: i8,
    /// Announce our own Reticulum address (see `rns::lxmf_service`).
    pub announce: bool,
    /// Retransmit received frames (blind repeater). Off = listen and log only.
    pub repeat: bool,
    /// Reticulum transport node (see `rns`). Not together with `repeat`.
    pub transport: bool,
    /// MeshCore repeater (see `meshcore`). Not together with `repeat`.
    pub meshcore: bool,
    /// Max percent of each hour spent transmitting (1..=100); 0 = no limit.
    pub duty_percent: u8,
    /// While idle, let the radio sleep for as long as it can still catch the
    /// network's preamble; see [`Self::rx_sleep_us`].
    pub rx_sleep: bool,
    /// LoRa header mode. 0 = explicit (default; MeshCore, Meshtastic and
    /// RNode use it): each frame starts with a small header holding payload
    /// length, coding rate and "has CRC". N = implicit: no header, every
    /// frame is N bytes and all sides must agree on length, CR and CRC in
    /// advance. Only an RNode host sets it (CMD_IMPLICIT); never saved.
    pub implicit_len: u8,
}

impl Settings {
    /// A fresh board: no network chosen, only neutral defaults.
    pub const UNCONFIGURED: Self = Self {
        frequency_hz: 0,
        bandwidth_hz: 0,
        sf: 0,
        cr: 0,
        sync_word: DEFAULT_SYNC_WORD,
        preamble: DEFAULT_PREAMBLE,
        tx_power_dbm: DEFAULT_TX_POWER_DBM,
        announce: true,
        repeat: false,
        transport: false,
        meshcore: false,
        duty_percent: DEFAULT_DUTY_PERCENT,
        rx_sleep: false,
        implicit_len: 0,
    };

    /// Reject anything the radio can't do, so a typo can't leave it in an
    /// endless error / re-init loop. Unset (0) network fields are allowed
    /// here; see [`Settings::is_complete`].
    pub fn validate(&self) -> Result<(), &'static str> {
        // The SX1262 is specified from 150 MHz, but on our boards it hangs
        // (BUSY stays high, forever) at 350 MHz and below.
        if self.frequency_hz != 0 && !(400_000_000..=960_000_000).contains(&self.frequency_hz) {
            return Err("freq must be 400..960 MHz");
        }
        if self.bandwidth_hz != 0 && !BANDWIDTHS_HZ.contains(&self.bandwidth_hz) {
            return Err("bw must be one of 7.8 10.4 15.6 20.8 31.25 41.7 62.5 125 250 500 kHz");
        }
        if self.sf != 0 && !(7..=12).contains(&self.sf) {
            return Err("sf must be 7..12");
        }
        if self.cr != 0 && !(5..=8).contains(&self.cr) {
            return Err("cr must be 5..8 (4/5..4/8)");
        }
        if !(6..=1000).contains(&self.preamble) {
            return Err("preamble must be 6..1000 symbols");
        }
        if !(-9..=22).contains(&self.tx_power_dbm) {
            return Err("power must be -9..22 dBm");
        }
        if self.repeat && self.transport {
            return Err("repeat and transport can't both be on");
        }
        if self.repeat && self.meshcore {
            return Err("repeat and meshcore can't both be on");
        }
        if self.duty_percent > 100 {
            return Err("duty must be 1..100 percent, or off");
        }
        if self.is_complete() && self.airtime_us(255, self.tx_preamble()) > MAX_FRAME_S * 1_000_000 {
            return Err("a frame could take over 280 s: lower preamble or sf, or raise bw");
        }
        Ok(())
    }

    /// All network parameters chosen: the radio may run.
    pub fn is_complete(&self) -> bool {
        self.frequency_hz != 0 && self.bandwidth_hz != 0 && self.sf != 0 && self.cr != 0
    }

    // ---- lora-phy types (only meaningful when complete) ----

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

    /// Shortest and longest preamble of the networks we're part of: RNode's
    /// for transport, MeshCore's, or else the setting.
    fn preambles(&self) -> (u16, u16) {
        let rnode = (self.transport && self.is_complete()).then(|| crate::rnode::rnode_preamble(self));
        // `preambleLengthForSF` in MeshCore.
        let meshcore = (self.meshcore && self.is_complete()).then_some(if self.sf <= 8 { 32 } else { 16 });
        let (a, b) = (rnode.or(meshcore), meshcore.or(rnode));
        let (a, b) = (a.unwrap_or(self.preamble), b.unwrap_or(self.preamble));
        (a.min(b), a.max(b))
    }

    /// Preamble length to send: long enough for all our networks.
    pub fn tx_preamble(&self) -> u16 {
        self.preambles().1
    }

    /// Preamble length the receiver is set to. It must not be shorter than the
    /// senders', or some of their frames are missed, while longer is fine: so
    /// the longest of ours, RNode's and `MIN_RX_PREAMBLE`.
    pub fn rx_preamble(&self) -> u16 {
        let rnode = if self.is_complete() { crate::rnode::rnode_preamble(self) } else { 0 };
        self.preamble.max(rnode).max(MIN_RX_PREAMBLE)
    }

    /// `rxsleep`: how long the radio may listen and sleep in turn (µs) without
    /// missing a preamble, or `None` if it has to listen all the time.
    ///
    /// Worst case: a preamble starts when a listening window is a bit too
    /// short to notice it. The radio then sleeps, wakes up (`wake_us`) and
    /// needs a whole window before the preamble ends. So what's left to sleep
    /// is the preamble minus two windows. Relies on senders using at least the
    /// shortest of [`Self::preambles`].
    pub fn rx_sleep_us(&self, wake_us: u32) -> Option<(u32, u32)> {
        if !self.rx_sleep || !self.is_complete() {
            return None;
        }
        let symbols = (self.preambles().0 as u64).checked_sub(2 * RX_DETECT_SYMBOLS)?;
        let sleep = (symbols * self.symbol_us()).checked_sub(wake_us as u64)?;
        // One symbol more: windows don't start on a symbol's edge.
        let listen = (RX_DETECT_SYMBOLS + 1) * self.symbol_us();
        (sleep >= RX_SLEEP_MIN_US).then_some((listen as u32, sleep as u32))
    }

    // ---- Airtime ----

    pub fn symbol_us(&self) -> u64 {
        ((1u64 << self.sf) * 1_000_000) / self.bandwidth_hz as u64
    }

    /// Symbol time in ms, in floats like RNode_Firmware (same rounding).
    pub(crate) fn symbol_ms(&self) -> f32 {
        (1u32 << self.sf) as f32 / self.bandwidth_hz as f32 * 1000.0
    }

    /// Bits per second, as RNode_Firmware calculates it (`updateBitrate`).
    pub(crate) fn bitrate(&self) -> f32 {
        self.sf as f32 * ((4.0 / self.cr as f32) / ((1u32 << self.sf) as f32 / (self.bandwidth_hz as f32 / 1000.0))) * 1000.0
    }

    /// Time-on-air in microseconds for a payload of `len` bytes (Semtech's
    /// formula, explicit header). Low Data Rate Optimisation is switched on
    /// by the radio driver when a symbol lasts 16 ms or more.
    pub fn airtime_us(&self, len: u32, preamble: u16) -> u64 {
        let sf = self.sf as i64;
        let ldro = if self.symbol_us() >= 16_000 { 1 } else { 0 };
        let crc = if CRC_ON { 16 } else { 0 };
        let header = if self.implicit_len != 0 { 20 } else { 0 };
        let num = 8 * len as i64 - 4 * sf + 28 + crc - header;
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
        self.airtime_us(255, self.rx_preamble()) / 1000 + 200
    }

    // ---- Flash storage ----

    /// Stored size; a multiple of 4 so it can be written to NOR flash as is.
    pub const STORED_LEN: usize = 32;
    const MAGIC: [u8; 3] = *b"LRS";
    /// Bump if the stored layout changes; data in another layout is ignored
    /// and the board boots unconfigured.
    const LAYOUT: u8 = 4;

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
        b[16..18].copy_from_slice(&self.preamble.to_le_bytes());
        // Not read any more; older versions had a setting for it.
        b[18..20].copy_from_slice(&self.rx_preamble().to_le_bytes());
        b[20..24].copy_from_slice(&if self.announce { ANNOUNCE_ON } else { 0 }.to_le_bytes());
        b[24] = self.repeat as u8 | (self.transport as u8) << 1 | (self.rx_sleep as u8) << 2 | (self.meshcore as u8) << 3;
        b[25] = self.duty_percent;
        // b[26] and b[27] are unused; older versions had settings there.
        let sum = crate::hash(&b[..28]);
        b[28..32].copy_from_slice(&sum.to_le_bytes());
        b
    }

    /// `None` for erased flash, garbage, another layout, invalid values or
    /// incomplete settings (only complete settings are ever saved).
    pub fn from_bytes(b: &[u8]) -> Option<Self> {
        Self::decode(b).ok().filter(|s| s.is_complete())
    }

    /// The same layout, also used by the host's configuration tool (see
    /// `rnode.rs`, KISS SetHardware). Incomplete settings are allowed here.
    pub fn decode(b: &[u8]) -> Result<Self, &'static str> {
        if b.len() < Self::STORED_LEN || b[0..3] != Self::MAGIC || b[3] != Self::LAYOUT {
            return Err("unknown settings layout");
        }
        let sum = u32::from_le_bytes([b[28], b[29], b[30], b[31]]);
        if sum != crate::hash(&b[..28]) {
            return Err("settings checksum mismatch");
        }
        let u32_at = |o: usize| u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]]);
        let s = Self {
            frequency_hz: u32_at(4),
            bandwidth_hz: u32_at(8),
            sf: b[12],
            cr: b[13],
            sync_word: b[14],
            tx_power_dbm: b[15] as i8,
            preamble: u16::from_le_bytes([b[16], b[17]]),
            announce: u32_at(20) != 0,
            repeat: b[24] & 1 != 0,
            transport: b[24] & 2 != 0,
            rx_sleep: b[24] & 4 != 0,
            meshcore: b[24] & 8 != 0,
            duty_percent: b[25],
            implicit_len: 0,
        };
        s.validate()?;
        Ok(s)
    }
}

impl core::fmt::Display for Settings {
    fn fmt(&self, f: &mut core::fmt::Formatter) -> core::fmt::Result {
        if self.frequency_hz == 0 {
            write!(f, "freq=unset")?;
        } else {
            let f_khz = self.frequency_hz / 1000;
            write!(f, "freq={}.{:03} MHz", f_khz / 1000, f_khz % 1000)?;
        }
        if self.bandwidth_hz == 0 {
            write!(f, " bw=unset")?;
        } else {
            write!(f, " bw={}.{:02} kHz", self.bandwidth_hz / 1000, (self.bandwidth_hz % 1000) / 10)?;
        }
        match self.sf {
            0 => write!(f, " sf=unset")?,
            sf => write!(f, " sf={}", sf)?,
        }
        match self.cr {
            0 => write!(f, " cr=unset")?,
            cr => write!(f, " cr=4/{}", cr)?,
        }
        write!(
            f,
            " sync=0x{:02x} preamble={} power={} dBm",
            self.sync_word, self.tx_preamble(), self.tx_power_dbm
        )?;
        let onoff = |b: bool| if b { "on" } else { "off" };
        write!(f, " announce={}", onoff(self.announce))?;
        write!(f, " repeat={} transport={}", onoff(self.repeat), onoff(self.transport))?;
        write!(f, " meshcore={} duty=", onoff(self.meshcore))?;
        match self.duty_percent {
            0 => write!(f, "off")?,
            p => write!(f, "{}%", p)?,
        }
        write!(f, " rxsleep={}", onoff(self.rx_sleep))?;
        if self.implicit_len != 0 {
            write!(f, " implicit={}", self.implicit_len)?;
        }
        Ok(())
    }
}

static CURRENT: Mutex<CriticalSectionRawMutex, Cell<Settings>> = Mutex::new(Cell::new(Settings::UNCONFIGURED));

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
    extern crate std;

    /// The settings the boards were tested with.
    const EU_NARROW: Settings =
        Settings { frequency_hz: 869_618_000, bandwidth_hz: 62_500, sf: 8, cr: 5, ..Settings::UNCONFIGURED };

    #[test]
    fn frequencies_that_hang_the_radio_are_refused() {
        let at = |mhz: u32| Settings { frequency_hz: mhz * 1_000_000, ..EU_NARROW }.validate().is_ok();
        assert!(!at(150) && !at(350) && !at(399) && !at(961));
        assert!(at(400) && at(433) && at(869) && at(960));
    }

    /// Longer than the watchdog's timeout: the board would reboot mid-frame.
    #[test]
    fn endless_frames_are_refused() {
        let slowest = Settings { bandwidth_hz: 7_810, sf: 12, cr: 8, preamble: 32, ..EU_NARROW };
        assert_eq!(slowest.validate(), Ok(()));
        assert!(Settings { preamble: 1000, ..slowest }.validate().is_err());
        assert_eq!(Settings { preamble: 1000, bandwidth_hz: 62_500, ..slowest }.validate(), Ok(()));
        // Incomplete: can't be computed yet.
        assert_eq!(Settings { preamble: 1000, bandwidth_hz: 0, ..slowest }.validate(), Ok(()));
    }

    #[test]
    fn preamble_lengths() {
        let s = Settings { bandwidth_hz: 250_000, ..EU_NARROW };
        assert_eq!((s.tx_preamble(), s.rx_preamble()), (16, 32));
        let long = Settings { preamble: 40, ..s };
        assert_eq!((long.tx_preamble(), long.rx_preamble()), (40, 40));
        // Transport: what RNodes send.
        let t = Settings { transport: true, ..s };
        assert_eq!((t.tx_preamble(), t.rx_preamble()), (24, 32));
        // RNodes' is longer than the minimum: we can hear them in any mode.
        let fast = Settings { bandwidth_hz: 500_000, ..s };
        assert_eq!((fast.tx_preamble(), fast.rx_preamble()), (16, 47));
        // MeshCore's depends on the SF; with both on, the longer one is sent.
        let m = Settings { meshcore: true, ..s };
        assert_eq!((m.tx_preamble(), Settings { sf: 9, ..m }.tx_preamble()), (32, 16));
        let both = Settings { transport: true, ..m };
        assert_eq!((both.preambles(), both.tx_preamble(), both.rx_preamble()), ((24, 32), 32, 32));
        let unset = Settings { transport: true, ..Settings::UNCONFIGURED };
        assert_eq!((unset.tx_preamble(), unset.rx_preamble()), (16, 32));
    }

    #[test]
    fn rx_sleep_fits_the_preamble() {
        let on = Settings { rx_sleep: true, bandwidth_hz: 250_000, transport: true, ..EU_NARROW };
        // 24 symbols of 1024 us: 8 left to sleep, minus the wake-up.
        assert_eq!(on.rx_sleep_us(1_000), Some((9 * 1024, 8 * 1024 - 1_000)));
        // A TCXO takes longer than that to start.
        assert_eq!(on.rx_sleep_us(11_000), None);
        // SF7/500 kHz: 94 symbols of 256 us.
        let fast = Settings { sf: 7, bandwidth_hz: 500_000, ..on };
        assert_eq!(fast.rx_sleep_us(11_000), Some((9 * 256, 78 * 256 - 11_000)));
        // 18 symbols of 4096 us, and 16 (not transport): nothing worth it.
        assert_eq!(Settings { bandwidth_hz: 62_500, ..on }.rx_sleep_us(1_000), Some((9 * 4096, 2 * 4096 - 1_000)));
        assert_eq!(Settings { transport: false, ..on }.rx_sleep_us(1_000), None);
        assert_eq!(Settings { transport: false, preamble: 6, ..on }.rx_sleep_us(1_000), None);
        assert_eq!(Settings { rx_sleep: false, ..on }.rx_sleep_us(1_000), None);
        assert_eq!(Settings::from_bytes(&on.to_bytes()), Some(on));
    }

    /// Saved by a version that had a setting for the receive length.
    #[test]
    fn stored_receive_preamble_is_ignored() {
        let mut b = EU_NARROW.to_bytes();
        b[18] = 24;
        let sum = crate::hash(&b[..28]);
        b[28..].copy_from_slice(&sum.to_le_bytes());
        assert_eq!(Settings::from_bytes(&b), Some(EU_NARROW));
    }

    /// `tools/loratool.py` builds the same bytes (its `encode`); if this
    /// changes, update the tool (and bump LAYOUT).
    #[test]
    fn layout_matches_host_tool() {
        let hex: std::string::String = EU_NARROW.to_bytes().iter().map(|b| std::format!("{:02x}", b)).collect();
        assert_eq!(hex, "4c5253045051d53324f40000080512161000200008070000000a00006f7a3fcc");
    }

    /// The host tool's path: incomplete settings decode (but don't load
    /// from flash), invalid ones are refused with a reason.
    #[test]
    fn decode_for_host() {
        let partial = Settings { sf: 9, ..Settings::UNCONFIGURED };
        assert_eq!(Settings::decode(&partial.to_bytes()), Ok(partial));
        assert_eq!(Settings::from_bytes(&partial.to_bytes()), None);
        assert_eq!(Settings::decode(&EU_NARROW.to_bytes()), Ok(EU_NARROW));
        let mut bad = Settings { sf: 13, ..EU_NARROW }.to_bytes();
        assert!(Settings::decode(&bad).is_err());
        bad[4] ^= 1; // checksum no longer matches
        assert_eq!(Settings::decode(&bad), Err("settings checksum mismatch"));
    }

    #[test]
    fn unconfigured_and_partial() {
        let s = Settings::UNCONFIGURED;
        assert_eq!(s.validate(), Ok(()));
        assert!(!s.is_complete());
        let p = Settings { sf: 8, cr: 5, ..s };
        assert!(!p.is_complete());
        assert!(EU_NARROW.is_complete());
    }

    #[test]
    fn sync_word_conversion() {
        let mut s = Settings::UNCONFIGURED;
        assert_eq!(s.sync_word_sx126x(), 0x1424);
        s.sync_word = 0x34;
        assert_eq!(s.sync_word_sx126x(), 0x3444);
        s.sync_word = 0x2b;
        assert_eq!(s.sync_word_sx126x(), 0x24b4);
    }

    #[test]
    fn storage_roundtrip_and_rejects() {
        let s = Settings {
            sf: 11,
            bandwidth_hz: 250_000,
            tx_power_dbm: -3,
            duty_percent: 1,
            ..EU_NARROW
        };
        let b = s.to_bytes();
        assert_eq!(Settings::from_bytes(&b), Some(s));
        let t = Settings { transport: true, ..EU_NARROW };
        assert_eq!(Settings::from_bytes(&t.to_bytes()), Some(t));
        let r = Settings { repeat: true, ..EU_NARROW };
        assert_eq!(Settings::from_bytes(&r.to_bytes()), Some(r));
        assert!(Settings { repeat: true, ..t }.validate().is_err());
        let m = Settings { meshcore: true, ..t };
        assert_eq!(Settings::from_bytes(&m.to_bytes()), Some(m));
        assert!(Settings { repeat: true, transport: false, ..m }.validate().is_err());
        // Incomplete settings are never loaded.
        assert_eq!(Settings::from_bytes(&Settings::UNCONFIGURED.to_bytes()), None);
        assert_eq!(Settings::from_bytes(&[0xFF; 28]), None); // erased flash
        let mut bad = b;
        bad[5] ^= 1;
        assert_eq!(Settings::from_bytes(&bad), None); // checksum
    }

    #[test]
    fn implicit_header_saves_airtime() {
        // SF8, CR 4/5, 20 bytes: no header = 20 bits less = one block
        // (5 symbols at CR 4/5) less.
        let e = Settings { sf: 8, bandwidth_hz: 62_500, cr: 5, ..Settings::UNCONFIGURED };
        let i = Settings { implicit_len: 20, ..e };
        assert_eq!(e.airtime_us(20, 16) - i.airtime_us(20, 16), 5 * e.symbol_us());
    }

    #[test]
    fn airtime_matches_observed() {
        // Measured on the HT-RA62: 12-byte frame 275 ms, 57-byte beacon 501 ms
        // (both include ~10 ms of SPI/ramp overhead).
        let s = EU_NARROW;
        assert_eq!(s.airtime_us(12, 32) / 1000, 263);
        assert_eq!(s.airtime_us(57, 32) / 1000, 488);
    }
}
