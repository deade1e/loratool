//! Low-battery cutoff decisions: when to measure, when to shut down, when
//! the battery counts as recovered. The node carries out the shutdown (radio
//! asleep, board in low power) since it owns the radio and the board.

use crate::board::Board;
use crate::config::*;
use embassy_time::{Duration, Instant};
use log::warn;

pub(crate) struct Battery {
    next_check: Option<Instant>,
    /// Consecutive readings below the cutoff.
    low_readings: u8,
    /// Cutoff decided: the node stops accepting frames, sends what's queued
    /// (including a final announce), then powers down.
    pub(crate) shutdown_pending: bool,
}

impl Battery {
    pub(crate) const fn new() -> Self {
        Self { next_check: None, low_readings: 0, shutdown_pending: false }
    }

    /// (Re)start periodic checks, e.g. at boot or after resuming.
    pub(crate) fn start(&mut self, now: Instant) {
        self.next_check = Some(now + Duration::from_secs(BATT_CHECK_S));
        self.low_readings = 0;
        self.shutdown_pending = false;
    }

    pub(crate) fn next_check(&self) -> Option<Instant> {
        self.next_check
    }

    /// Periodic measurement. Returns `true` when the cutoff has just been
    /// armed (after `BATT_CUTOFF_READINGS` low readings in a row).
    pub(crate) async fn check<B: Board>(&mut self, board: &mut B) -> bool {
        self.next_check = Some(Instant::now() + Duration::from_secs(BATT_CHECK_S));
        let Some(mv) = cutoff_mv(board.battery_mv().await, board.usb_powered()) else {
            self.low_readings = 0;
            return false;
        };
        if mv < BATT_CUTOFF_MV {
            self.low_readings = self.low_readings.saturating_add(1);
            warn!("battery low: {} mV ({}/{})", mv, self.low_readings, BATT_CUTOFF_READINGS);
        } else {
            self.low_readings = 0;
        }
        if self.low_readings >= BATT_CUTOFF_READINGS && !self.shutdown_pending {
            self.shutdown_pending = true;
            return true;
        }
        false
    }
}

/// Reading for the cutoff decision, or `None` if it doesn't matter: on USB
/// power the board can't run out, and without a battery the input floats
/// (any voltage, even a plausible one).
fn cutoff_mv(mv: Option<u16>, usb: Option<bool>) -> Option<u16> {
    if usb == Some(true) { None } else { plausible_mv(mv) }
}

/// Battery reading, or `None` if unknown or implausibly low (see
/// `BATT_MIN_PLAUSIBLE_MV`).
pub(crate) fn plausible_mv(mv: Option<u16>) -> Option<u16> {
    mv.filter(|&v| v >= BATT_MIN_PLAUSIBLE_MV)
}

/// While shut down: has the battery recovered, or USB power come back? An
/// implausible reading also
/// counts as "resume": better to run than to stay asleep forever on a broken
/// measurement.
pub(crate) fn recovered(mv: Option<u16>, usb: Option<bool>) -> bool {
    cutoff_mv(mv, usb).is_none_or(|v| v >= BATT_RESUME_MV)
}

/// Battery charge state, as far as we can infer it.
#[derive(Clone, Copy, PartialEq, Debug)]
pub(crate) enum ChargeState {
    Unknown,
    Discharging,
    Charging,
    Charged,
}

/// At or above this with USB power, the battery counts as full.
const CHARGED_MV: u16 = 4150;

/// Inferred from USB power and voltage: no USB = discharging; USB and
/// below `CHARGED_MV` = charging; USB and above = charged. Only a guess
/// (USB power doesn't prove the charger is actually charging), but the
/// boards have no charger status line.
pub(crate) fn charge_state(mv: u16, usb: Option<bool>) -> ChargeState {
    match usb {
        None => ChargeState::Unknown,
        Some(false) => ChargeState::Discharging,
        Some(true) if mv >= CHARGED_MV => ChargeState::Charged,
        Some(true) => ChargeState::Charging,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::storage::tests::Ram;

    struct TestBoard {
        flash: Ram,
        mv: u16,
        usb: Option<bool>,
    }

    impl Board for TestBoard {
        fn node_id(&self) -> u32 {
            0
        }
        async fn battery_mv(&mut self) -> Option<u16> {
            Some(self.mv)
        }
        fn usb_powered(&self) -> Option<bool> {
            self.usb
        }
        fn feed_watchdog(&mut self) {}
        fn storage(&mut self) -> &mut impl crate::storage::Storage {
            &mut self.flash
        }
        fn reboot(&mut self) -> ! {
            unreachable!()
        }
        fn enter_bootloader(&mut self) -> ! {
            unreachable!()
        }
    }

    /// Does the cutoff trigger within `n` checks?
    fn cuts_off(mv: u16, usb: Option<bool>, n: u8) -> bool {
        let mut b = Battery::new();
        let mut board = TestBoard { flash: Ram::ERASED, mv, usb };
        (0..n).any(|_| embassy_futures::block_on(b.check(&mut board)))
    }

    #[test]
    fn cutoff_only_on_battery_power() {
        for usb in [Some(false), None] {
            assert!(!cuts_off(2218, usb, BATT_CUTOFF_READINGS - 1));
            assert!(cuts_off(2218, usb, BATT_CUTOFF_READINGS));
            assert!(!cuts_off(BATT_CUTOFF_MV, usb, 10));
            assert!(!recovered(Some(3500), usb));
            assert!(recovered(Some(BATT_RESUME_MV), usb));
        }
        // On USB, maybe without a battery (floating input).
        assert!(!cuts_off(2218, Some(true), 10));
        assert!(recovered(Some(2218), Some(true)));
    }

    #[test]
    fn charge_state_from_usb_and_voltage() {
        assert_eq!(charge_state(3900, None), ChargeState::Unknown);
        assert_eq!(charge_state(3900, Some(false)), ChargeState::Discharging);
        assert_eq!(charge_state(3900, Some(true)), ChargeState::Charging);
        assert_eq!(charge_state(4150, Some(true)), ChargeState::Charged);
    }
}
