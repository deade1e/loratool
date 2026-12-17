//! loratool, hardware-independent part: a LoRa tool that listens on a
//! channel and logs every frame, sends status beacons, and can act as a
//! blind repeater (`set repeat on`).
//!
//! "Blind" repeating = it never parses payloads: it receives a LoRa frame,
//! checks it hasn't seen it recently, waits a random moment, checks the
//! channel is free and retransmits the exact same bytes.
//!
//! This crate knows nothing about the MCU. A board crate (e.g.
//! `boards/faketec-nrf52840`) must:
//! - build a `lora_phy::LoRa` for its radio chip and pins,
//! - provide an `embassy-time` time driver (comes with the HAL's embassy feature),
//! - install a `log` backend (USB serial, UART, RTT...),
//! - pass a random seed (hardware RNG),
//! - implement [`Board`] (node id, battery reading, low-power hooks, watchdog),
//! then call [`run_forever`].
//!
//! Embedded Rust primer for readers coming from std Rust:
//! - `no_std`: no OS, no heap, no threads. Everything is statically sized
//!   (`heapless` collections, fixed arrays).
//! - Concurrency comes from Embassy: an async executor where `.await` puts the
//!   CPU to sleep until a hardware interrupt (timer, pin change, SPI done)
//!   wakes the waiting future. No busy loops.
//!
//! Radio stack: `lora-phy` drives Semtech chips (SX126x, SX127x, LR11xx) over
//! SPI. The chip does all the RF work (modulation, preamble detection, CRC
//! check); we only send it commands and read results.

// No standard library: only `core` is available. Lets this crate build for
// any microcontroller target.
#![no_std]

pub mod beacon;
pub mod config;
pub mod presets;
mod repeater;
pub mod settings;
pub mod shell;

pub use repeater::{Repeater, run_forever};

/// What the repeater needs from the hardware besides the radio.
/// Implemented once per board crate.
pub trait Board {
    /// Stable unique id of this node, shown in its status beacons
    /// (e.g. a chip serial number).
    fn node_id(&self) -> u32;

    /// Battery voltage in millivolts, or `None` if the board can't measure it.
    /// Written as `-> impl Future` rather than `async fn` because public
    /// traits with `async fn` trigger a lint (callers can't add `Send` bounds).
    /// Return `None` and the low-battery cutoff never triggers.
    fn battery_mv(&mut self) -> impl core::future::Future<Output = Option<u16>>;

    /// Firmware version reported in status beacons (major, minor, patch).
    /// Typically `beacon::parse_version(env!("CARGO_PKG_VERSION"))` of the
    /// board crate, so bumping its `Cargo.toml` version is all it takes.
    fn firmware_version(&self) -> [u8; 3];

    /// Cause of the last reboot and the watchdog-reset count since power-on,
    /// for status beacons. Default: unknown / 0.
    fn reset_info(&self) -> beacon::ResetInfo {
        beacon::ResetInfo { reason: beacon::ResetReason::Unknown, watchdog_resets: 0 }
    }

    /// Board / chip temperature in 0.25 °C units, for status beacons.
    /// Default: unknown.
    fn temperature_quarter_c(&mut self) -> impl core::future::Future<Output = Option<i16>> {
        async { None }
    }

    /// Called after the radio has been put to sleep by the low-battery
    /// cutoff: switch off whatever the board can while still keeping a timer
    /// running (the repeater wakes periodically to re-check the battery).
    /// Default: nothing.
    fn enter_low_power(&mut self) -> impl core::future::Future<Output = ()> {
        async {}
    }

    /// Reset the hardware watchdog. The repeater calls this from its main
    /// loop only (never from a background task), so if the loop hangs, e.g.
    /// waiting forever on a radio that stopped responding, the watchdog
    /// reboots the board. Called at least every `WATCHDOG_FEED_S`.
    /// Default: nothing (no watchdog).
    fn feed_watchdog(&mut self) {}

    /// Undo [`Board::enter_low_power`] before the radio is re-initialised.
    fn exit_low_power(&mut self) -> impl core::future::Future<Output = ()> {
        async {}
    }
}
