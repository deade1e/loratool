//! Radio and repeater settings shared by every board.
//! Board-specific settings (pins, TCXO, ...) live in each board crate.
//!
//! Radio settings are chosen at runtime with tools/loratool.py and saved in flash
//! (see `settings.rs`); the `DEFAULT_*` values here only fill in parameters
//! that don't identify a network. Everything else is compile-time.
//!
//! LoRa crash course for this file:
//! - LoRa encodes data as "chirps": tones that sweep across the channel bandwidth.
//!   One chirp = one *symbol*.
//! - Every node that wants to talk to another must agree on frequency, bandwidth,
//!   spreading factor, coding rate, sync word and IQ polarity. If any one of them
//!   differs, the radio sees nothing at all (not even garbage).
//! - TX power does NOT need to match between nodes, nor does preamble length
//!   (but see `DEFAULT_RX_PREAMBLE`).

// ---- Radio ----
//
// There are deliberately no defaults for frequency, bandwidth, spreading
// factor or coding rate: they depend on which network the node joins, so a
// fresh board stays silent until they're chosen with tools/loratool.py
// (`preset <name>` or `set ...`, then `save`; see settings.rs).
//
// What they mean:
// - Frequency: centre of the channel. 869.4–869.65 MHz is the EU "g3"
//   sub-band (higher power allowed, 10% duty cycle limit).
// - Bandwidth: channel width. Narrower = more sensitive (longer range) but slower.
// - Spreading factor (7..12): each symbol carries SF bits and lasts 2^SF / BW
//   seconds (SF8 @ 62.5 kHz = 4.096 ms). Each +1 SF roughly doubles airtime
//   and adds ~2.5 dB of link budget.
// - Coding rate: forward error correction, 4/5 means every 4 data bits are
//   sent as 5. Receivers read it from each frame's header, so it only
//   affects what we transmit.
//
// The values below are defaults for parameters that don't identify a network.

/// Sync word: a network "ID" byte the radio matches in hardware after the
/// preamble; frames with a different one are ignored. Not security, just
/// separation (0x34 = public LoRaWAN, 0x12 = "private", the LoRa default used
/// by MeshCore/RNode, 0x2B = Meshtastic).
/// Older chips (SX127x) used one byte; the SX126x uses 2 bytes and lora-phy
/// converts 0x12 -> 0x1424 for us.
pub const DEFAULT_SYNC_WORD: u8 = 0x12;

/// Append a 16-bit payload CRC so the receiver can detect corrupted frames.
pub const CRC_ON: bool = true;
/// Inverted IQ flips the chirp direction. LoRaWAN uses it for downlinks so
/// gateways don't hear each other; peer-to-peer meshes use normal IQ.
pub const IQ_INVERTED: bool = false;

/// Preamble = run of plain up-chirps before the frame so a receiver can wake up,
/// detect the signal and lock timing. Longer preamble = easier to catch, but
/// more airtime.
/// 16 is what MeshCore and Meshtastic use.
pub const DEFAULT_TX_PREAMBLE: u16 = 16;
/// What the SX1262 expects to see when receiving. Longer than what's sent is
/// fine; frames whose preamble is 3 to 7 symbols longer than this are almost
/// all missed (measured at SF8 and SF9). Networks use 16 to 32, some RNodes 47 or more.
pub const DEFAULT_RX_PREAMBLE: u16 = 32;

/// SX126x output power in dBm (-9..=22 on SX1262). HT-RA62 max is 22 (~160 mW).
/// Modules with an external PA (e.g. E22-900M30S) need a lower value, and
/// some regions allow less: check yours and `set power` accordingly.
/// Never transmit without an antenna: the reflected power can kill the PA.
pub const DEFAULT_TX_POWER_DBM: i8 = 22;

// ---- Repeater ----

/// How many recent frame hashes we remember to avoid repeating a frame twice
/// (e.g. when another repeater forwards it back to us).
pub const DEDUP_ENTRIES: usize = 64;
pub const DEDUP_EXPIRY_MS: u64 = 60_000;
/// Max frames waiting to be transmitted (forwarded, beacons, RNode host
/// packets). Each slot is ~260 bytes of RAM.
pub const QUEUE_LEN: usize = 32;
/// Random wait before checking the channel and transmitting. The randomness
/// keeps several repeaters that heard the same frame from all transmitting at
/// the same instant and colliding. (One symbol at SF8/62.5k is ~4.1 ms.)
pub const RANDOM_DELAY_MIN_MS: u64 = 20;
pub const RANDOM_DELAY_MAX_MS: u64 = 300;

// ---- Status beacon ----

/// Periodically transmit a small status frame (see `beacon.rs`) so a remote
/// repeater can be monitored: any board running this firmware that hears it
/// logs it decoded on its own USB serial, and forwards it like any frame.
///
/// First beacon this long after boot (lets you check a fresh install quickly).
pub const BEACON_FIRST_S: u64 = 60;
/// Then one beacon every this many seconds (0 = beacons off). Each one is
/// ~0.5 s of airtime at the default radio settings. Runtime-changeable.
pub const DEFAULT_BEACON_INTERVAL_S: u32 = 1800;

/// Maximum share of each hour spent transmitting, in percent (0 = no
/// limit). 10% is the EU limit for 869.4–869.65 MHz; check your band.
pub const DEFAULT_DUTY_PERCENT: u8 = 10;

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

/// Longest time one frame may take to send. The watchdog (300 s) can't be fed
/// meanwhile, so settings that need longer are refused.
pub const MAX_FRAME_S: u64 = 280;
