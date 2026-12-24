//! The [`Board`] trait: everything the node needs from the hardware besides
//! the radio. Implemented once per board crate (pins, ADC, flash, reboots
//! are MCU-specific); the node owns the board and is the only caller.

use crate::beacon;
use crate::rns::own::Config;
use crate::settings::Settings;
use core::future::Future;

pub trait Board {
    /// Stable unique id of this node, shown in its status beacons
    /// (e.g. a chip serial number).
    fn node_id(&self) -> u32;

    /// Battery voltage in millivolts, or `None` if the board can't measure it
    /// (then the low-battery cutoff never triggers).
    /// Written as `-> impl Future` rather than `async fn` because public
    /// traits with `async fn` trigger a lint (callers can't add `Send` bounds).
    fn battery_mv(&mut self) -> impl Future<Output = Option<u16>>;

    /// Cause of the last reboot and the watchdog-reset count since power-on,
    /// for status beacons. Default: unknown / 0.
    fn reset_info(&self) -> beacon::ResetInfo {
        beacon::ResetInfo { reason: beacon::ResetReason::Unknown, watchdog_resets: 0 }
    }

    /// Is the board powered over USB (so its charger can charge the
    /// battery)? `None` if the board can't tell. Default: can't tell.
    fn usb_powered(&self) -> Option<bool> {
        None
    }

    /// Board / chip temperature in 0.25 °C units, for status beacons.
    /// Default: unknown.
    fn temperature_quarter_c(&mut self) -> impl Future<Output = Option<i16>> {
        async { None }
    }

    /// Reset the hardware watchdog. Called only from the node's main loop
    /// (never from a background task), so if that loop hangs, e.g. waiting
    /// forever on a radio that stopped responding, the watchdog reboots the
    /// board. Called at least every `WATCHDOG_FEED_S`. Default: no watchdog.
    fn feed_watchdog(&mut self) {}

    /// Called after the radio has been put to sleep by the low-battery
    /// cutoff: switch off whatever the board can while still keeping a timer
    /// running (the node wakes periodically to re-check the battery).
    /// Default: nothing.
    fn enter_low_power(&mut self) -> impl Future<Output = ()> {
        async {}
    }

    /// Undo [`Board::enter_low_power`] before the radio is re-initialised.
    fn exit_low_power(&mut self) -> impl Future<Output = ()> {
        async {}
    }

    /// Store complete settings in non-volatile memory, or erase the stored
    /// settings when `s` is incomplete (the board then boots unconfigured).
    fn save_settings(&mut self, s: &Settings) -> impl Future<Output = Result<(), ()>>;

    /// Store the Bluetooth state (on/off, paired devices); the board passes
    /// it to [`crate::ble::init`] at boot. Default: no Bluetooth, fails.
    fn save_ble(&mut self, _b: &[u8; crate::ble::STORED_LEN]) -> impl Future<Output = Result<(), ()>> {
        async { Err(()) }
    }

    /// The secret of this node's Reticulum identity, needed for transport
    /// mode: made once with a true random generator, then kept in
    /// non-volatile memory. Default: none, so no transport mode.
    fn identity_secret(&mut self) -> Option<[u8; crate::rns::identity::SECRET_LEN]> {
        None
    }

    /// The contacts our own announces take the time from (`rns::own`).
    /// Default: none, so no announces.
    fn load_contacts(&mut self) -> Option<Config> {
        None
    }

    fn save_contacts(&mut self, _c: &Config) -> impl Future<Output = Result<(), ()>> {
        async { Err(()) }
    }

    /// Restart the board.
    fn reboot(&mut self) -> !;

    /// Restart into the board's firmware-update bootloader. Boards without
    /// one can just reboot.
    fn enter_bootloader(&mut self) -> !;
}
