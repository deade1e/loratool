//! The [`Board`] trait: everything the node needs from the hardware besides
//! the radio. Implemented once per board crate (pins, ADC, flash, reboots
//! are MCU-specific); the node owns the board and is the only caller.

use crate::status;
use crate::storage::Storage;
use core::future::Future;

pub trait Board {
    /// Stable unique id of this node, shown in its name
    /// (e.g. a chip serial number).
    fn node_id(&self) -> u32;

    /// Battery voltage in millivolts, or `None` if the board can't measure it
    /// (then the low-battery cutoff never triggers).
    /// Written as `-> impl Future` rather than `async fn` because public
    /// traits with `async fn` trigger a lint (callers can't add `Send` bounds).
    fn battery_mv(&mut self) -> impl Future<Output = Option<u16>>;

    /// Cause of the last reboot and the watchdog-reset count since power-on,
    /// for its status. Default: unknown / 0.
    fn reset_info(&self) -> status::ResetInfo {
        status::ResetInfo { reason: status::ResetReason::Unknown, watchdog_resets: 0 }
    }

    /// Is the board powered over USB (so its charger can charge the
    /// battery)? `None` if the board can't tell. Default: can't tell.
    fn usb_powered(&self) -> Option<bool> {
        None
    }

    /// Board / chip temperature in 0.25 °C units, for its status.
    /// Default: unknown.
    fn temperature_quarter_c(&mut self) -> impl Future<Output = Option<i16>> {
        async { None }
    }

    /// Reset the hardware watchdog. Called only from the node's main loop
    /// (never from a background task), so if that loop hangs, e.g. waiting
    /// forever on a radio that stopped responding, the watchdog reboots the
    /// board. Called at least every `WATCHDOG_FEED_S`. Default: no watchdog.
    fn feed_watchdog(&mut self) {}

    /// Time the radio takes from sleep to receiving, in µs. Default: for one
    /// with a TCXO, which the driver gives 10 ms to start.
    fn radio_wake_us(&self) -> u32 {
        11_000
    }

    /// The board's non-volatile memory.
    fn storage(&mut self) -> &mut impl Storage;

    /// Restart the board.
    fn reboot(&mut self) -> !;

    /// Restart into the board's firmware-update bootloader. Boards without
    /// one can just reboot.
    fn enter_bootloader(&mut self) -> !;
}
