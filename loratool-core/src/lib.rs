//! loratool, hardware-independent part: a LoRa tool that listens on a
//! channel and logs every frame, works as a KISS / RNode modem, announces
//! itself on Reticulum, and can act as a transport node or a blind repeater.
//!
//! "Blind" repeating = it never parses payloads: it receives a LoRa frame,
//! checks it hasn't seen it recently, waits a random moment, checks the
//! channel is free and retransmits the exact same bytes.
//!
//! This crate knows nothing about the MCU. A board crate (e.g.
//! `boards/faketec-nrf52840`) must:
//! - build a `lora_phy::LoRa` for its radio chip and pins ([`Node::radio_failed`]
//!   if that fails),
//! - provide an `embassy-time` time driver (comes with the HAL's embassy feature),
//! - install the logger and send out its text ([`console`]),
//! - give access to its flash ([`storage::Storage`]) and load what's saved there,
//! - pass a random seed (hardware RNG),
//! - implement [`Board`] (node id, battery, watchdog, low power, flash,
//!   reboots),
//! - spawn [`ble::run`] with its Bluetooth controller, if it has one,
//! - feed its console's received bytes to [`host::Input`],
//!
//! then call [`Node::start`], start the radio and call [`run`], which owns the
//! radio and the board from then on.
//!
//! Layout: `node` is the main loop; `repeater`, `rns` and `battery` are
//! the features it runs; `host`, `rnode`, `ble` and `settings` are the
//! interface to the host.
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

mod airtime;
mod battery;
pub mod ble;
mod board;
pub mod config;
pub mod console;
mod csma;
mod dutycycle;
pub mod host;
mod node;
mod repeater;
pub mod rnode;
pub mod rns;
mod rom;
pub mod settings;
pub mod status;
pub mod storage;
pub mod text;

pub use board::Board;
pub use node::{Node, run};

/// loratool's version: this crate's `Cargo.toml` version. Returned by INFO
/// and sent in our announces,
/// the same on every board. Bump it for every firmware you deploy.
pub const VERSION: &str = env!("CARGO_PKG_VERSION");

/// FNV-1a 32-bit hash. Used to recognise frames already seen and as the
/// settings checksum; not security-relevant, so a tiny fast hash is enough.
pub(crate) fn hash(data: &[u8]) -> u32 {
    let mut h: u32 = 0x811c_9dc5;
    for b in data {
        h ^= *b as u32;
        h = h.wrapping_mul(0x0100_0193);
    }
    h
}
