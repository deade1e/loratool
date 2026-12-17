//! Radio and repeater settings shared by every board.
//! Board-specific settings (pins, TCXO, ...) live in each board crate.
//!
//! LoRa crash course for this file:
//! - LoRa encodes data as "chirps": tones that sweep across the channel bandwidth.
//!   One chirp = one *symbol*.
//! - Every node that wants to talk to another must agree on frequency, bandwidth,
//!   spreading factor, coding rate, sync word and IQ polarity. If any one of them
//!   differs, the radio sees nothing at all (not even garbage).
//! - Preamble length and TX power do NOT need to match between nodes.

use lora_phy::mod_params::{Bandwidth, CodingRate, SpreadingFactor};

// ---- Radio ----

/// Centre frequency. 869.4–869.65 MHz is the EU "g3" sub-band (higher power
/// allowed, 10% duty cycle limit).
pub const FREQUENCY_HZ: u32 = 869_618_000;

/// Channel width. Narrower = more sensitive (longer range) but slower.
/// `lora-phy` names 62.5 kHz `_62KHz`; `BANDWIDTH_HZ` is the exact value for maths.
pub const BANDWIDTH: Bandwidth = Bandwidth::_62KHz;
pub const BANDWIDTH_HZ: u32 = 62_500;

/// Spreading factor (7..12): each symbol carries SF bits and lasts 2^SF / BW
/// seconds. SF8 @ 62.5 kHz = 256 / 62500 = 4.096 ms per symbol. Each +1 SF
/// roughly doubles airtime and adds ~2.5 dB of link budget.
pub const SPREADING_FACTOR: SpreadingFactor = SpreadingFactor::_8;
pub const SF: u32 = 8;

/// Forward error correction: 4/5 means every 4 data bits are sent as 5.
/// The receiver doesn't need it configured in explicit-header mode (the header
/// carries it), but our TX uses it.
pub const CODING_RATE: CodingRate = CodingRate::_4_5;
pub const CR_DENOM_MINUS_4: u32 = 1; // 4/5 -> 1, 4/8 -> 4 (used in airtime maths)

/// Sync word: a network "ID" byte the radio matches in hardware after the
/// preamble; frames with a different one are ignored. Not security, just
/// separation (0x34 = public LoRaWAN, 0x12 = "private", used by MeshCore/RNode).
/// Older chips (SX127x) used one byte; the SX126x uses 2 bytes and lora-phy
/// converts 0x12 -> 0x1424 for us.
pub const SYNC_WORD: u8 = 0x12;

/// Explicit header = each frame starts with a small header holding payload
/// length, coding rate and "has CRC". Implicit = both sides must know these
/// in advance. MeshCore and RNode use explicit.
pub const IMPLICIT_HEADER: bool = false;
/// Append a 16-bit payload CRC so the receiver can detect corrupted frames.
pub const CRC_ON: bool = true;
/// Inverted IQ flips the chirp direction. LoRaWAN uses it for downlinks so
/// gateways don't hear each other; peer-to-peer meshes use normal IQ.
pub const IQ_INVERTED: bool = false;

/// Preamble = run of plain up-chirps before the frame so a receiver can wake up,
/// detect the signal and lock timing. Longer preamble = easier to catch, but
/// more airtime. Sender and receiver lengths don't have to match exactly: a
/// receiver just needs to see enough of it.
pub const TX_PREAMBLE_SYMBOLS: u16 = 32;
/// What the SX1262 expects to see when receiving.
/// RNode sends 18-symbol preambles at these settings; drop to 18 if RNode
/// frames are missed.
pub const RX_PREAMBLE_SYMBOLS: u16 = 32;

/// SX126x output power in dBm (-9..=22 on SX1262). HT-RA62 max is 22 (~160 mW).
/// Modules with an external PA (e.g. E22-900M30S) need a lower value here.
/// Never transmit without an antenna: the reflected power can kill the PA.
pub const TX_POWER_DBM: i32 = 22;

// ---- Repeater ----

/// How many recent frame hashes we remember to avoid repeating a frame twice
/// (e.g. when another repeater forwards it back to us).
pub const DEDUP_ENTRIES: usize = 64;
pub const DEDUP_EXPIRY_MS: u64 = 60_000;
/// Max frames waiting to be forwarded. Each slot is ~260 bytes of RAM.
pub const QUEUE_LEN: usize = 8;
/// Random wait before checking the channel and transmitting. The randomness
/// keeps several repeaters that heard the same frame from all transmitting at
/// the same instant and colliding. (One symbol at SF8/62.5k is ~4.1 ms.)
pub const RANDOM_DELAY_MIN_MS: u64 = 20;
pub const RANDOM_DELAY_MAX_MS: u64 = 300;

/// Time-on-air in microseconds for a payload of `len` bytes.
/// Semtech's time-on-air formula, explicit header, LDRO off
/// (Low Data Rate Optimisation is only needed when a symbol is > 16 ms).
/// `const fn` so it is evaluated at compile time.
pub const fn airtime_us(len: u32, preamble: u32) -> u64 {
    let sym_us = ((1u64 << SF) * 1_000_000) / BANDWIDTH_HZ as u64;
    let crc = if CRC_ON { 16 } else { 0 };
    let num = 8 * len as i64 - 4 * SF as i64 + 28 + crc;
    let den = 4 * SF as i64;
    let blocks = if num > 0 { (num + den - 1) / den } else { 0 };
    let payload_syms = 8 + blocks as u64 * (CR_DENOM_MINUS_4 as u64 + 4);
    // preamble + 4.25 symbols of sync word / start-of-frame
    (preamble as u64 * 4 + 17) * sym_us / 4 + payload_syms * sym_us
}

/// Once the radio reports "preamble detected", we must not transmit until the
/// frame is fully received. This is the longest possible frame (255 bytes,
/// ~1.5 s here) plus margin, after which we give up waiting (false detection).
pub const RX_IN_PROGRESS_GUARD_MS: u64 = airtime_us(255, RX_PREAMBLE_SYMBOLS as u32) / 1000 + 200;

// ---- Status beacon ----

/// Periodically transmit a small status frame (see `beacon.rs`) so a remote
/// repeater can be monitored: any board running this firmware that hears it
/// logs it decoded on its own USB serial, and forwards it like any frame.
pub const BEACON_ENABLED: bool = true;
/// First beacon this long after boot (lets you check a fresh install quickly).
pub const BEACON_FIRST_S: u64 = 60;
/// Then one beacon every this many seconds. Each one is ~0.4 s of airtime.
pub const BEACON_INTERVAL_S: u64 = 1800;

// ---- Low-battery cutoff ----
//
// Li-ion cells are damaged by deep discharge and the board has no protection
// of its own. Below the cutoff the repeater sends a last beacon, puts the
// radio to sleep and idles, waking periodically to see if the battery has
// recharged (e.g. from a solar panel). The gap between cutoff and resume
// (hysteresis) stops it from flapping on and off around one threshold.

/// How often the battery is measured during normal operation.
pub const BATT_CHECK_S: u64 = 60;
/// Shut down below this voltage (resting Li-ion at ~3.3 V is nearly empty)...
pub const BATT_CUTOFF_MV: u16 = 3300;
/// ...after this many consecutive low readings (ignores a single TX dip/glitch).
pub const BATT_CUTOFF_READINGS: u8 = 3;
/// While shut down, wake this often to measure the battery.
pub const BATT_SLEEP_CHECK_S: u64 = 1800;
/// Resume normal operation at or above this voltage.
pub const BATT_RESUME_MV: u16 = 3600;
/// Readings below this are treated as "no battery / broken divider", not as
/// a flat cell: a board that is running can't be on a battery this low (the
/// nRF52840 stops around 1.7 V). Prevents a battery-less board (USB or solar
/// regulator only) from shutting itself down forever. Beacons still report
/// the raw value, so you can spot the problem remotely.
pub const BATT_MIN_PLAUSIBLE_MV: u16 = 2000;

// ---- Watchdog ----

/// The repeater loop calls `Board::feed_watchdog` at least this often, even
/// while sleeping in low-battery mode. The board's hardware watchdog timeout
/// must be comfortably longer (the Faketec uses 300 s). In normal operation
/// the loop also wakes for every battery check (`BATT_CHECK_S`).
pub const WATCHDOG_FEED_S: u64 = 60;
