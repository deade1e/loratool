//! Text command shell, transport-independent: the board feeds it one line at
//! a time (from USB serial, UART, ...) and gets the reply text back, plus an
//! [`Action`] for things only the board can do (flash, reboot).
//!
//! ```text
//! help                     this list
//! show                     current settings
//! set freq 869.618         MHz (or Hz)
//! set bw 62.5              kHz: 7.8 10.4 15.6 20.8 31.25 41.7 62.5 125 250 500
//! set sf 8                 7..12
//! set cr 5                 5..8 for 4/5..4/8 (also accepts "4/5")
//! set sync 0x12            legacy one-byte sync word
//! set txpre 32 / rxpre 32  preamble symbols
//! set power 22             dBm, -9..22
//! set beacon 1800          seconds between beacons, 0 = off
//! set repeat on|off        retransmit received frames (default off)
//! preset                   list named presets (MeshCore, Meshtastic)
//! preset mc-eu-uk-narrow   apply one (not saved)
//! clear                    unset everything: radio goes silent (not saved)
//! save                     store current settings in flash (erases the
//!                          stored ones if the settings are incomplete)
//! reboot                   restart
//! dfu                      restart into the UF2 bootloader (for flashing)
//! ```
//!
//! A fresh board has no network settings and its radio stays silent until
//! freq, bw, sf and cr are all set (one `preset` does it in one go).
//! Changes apply immediately; they survive a reboot only after `save`.

use crate::presets;
use crate::settings::{self, BANDWIDTHS_HZ, Settings};
use core::fmt::Write;

/// What the board must do after a command.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Action {
    None,
    /// Write `settings::get()` to flash, or erase the stored settings if
    /// they're incomplete.
    Save,
    Reboot,
    /// Reboot into the bootloader.
    Bootloader,
}

const HELP: &str = "\
commands:
  show                     current settings
  set freq <MHz|Hz>        e.g. set freq 869.618
  set bw <kHz>             7.8 10.4 15.6 20.8 31.25 41.7 62.5 125 250 500
  set sf <7..12>
  set cr <5..8>            4/5..4/8
  set sync <byte>          e.g. set sync 0x12
  set txpre <n> / rxpre <n>  preamble symbols
  set power <dBm>          -9..22
  set beacon <s>           seconds between beacons, 0 = off
  set repeat <on|off>      repeat received frames (off = listen/log only)
  preset                   list presets (MeshCore mc-*, Meshtastic mt-*)
  preset <name>            apply a preset (not saved)
  clear                    unset everything, radio silent (not saved)
  save                     store settings in flash
  reboot
  dfu                      reboot into the UF2 bootloader
The radio runs once freq, bw, sf and cr are set (a preset sets them all).
Changes apply immediately; use 'save' to keep them after a reboot.";

/// Run one command line, writing the reply (possibly several lines, without
/// a trailing newline) into `out`.
pub fn handle(line: &str, out: &mut impl Write) -> Action {
    let mut words = line.split_ascii_whitespace();
    let Some(cmd) = words.next() else {
        return Action::None;
    };
    match cmd {
        "help" | "?" => {
            let _ = out.write_str(HELP);
        }
        "show" => {
            let s = settings::get();
            let _ = write!(out, "{}", s);
            if !s.is_complete() {
                let _ = write!(out, "\nradio OFF, missing: {} (try 'preset')", s.missing());
            }
        }
        "set" => {
            let (Some(key), Some(val), None) = (words.next(), words.next(), words.next()) else {
                let _ = out.write_str("usage: set <key> <value> (see 'help')");
                return Action::None;
            };
            match apply_set(key, val) {
                Ok(s) => report_applied(out, &s),
                Err(e) => {
                    let _ = write!(out, "error: {}", e);
                }
            }
        }
        "preset" | "presets" => match words.next() {
            None | Some("list") => {
                for p in presets::PRESETS {
                    let khz = p.frequency_hz / 1000;
                    let _ = writeln!(
                        out,
                        "  {:<28} {}.{:03} MHz bw={} sf={} cr=4/{} sync=0x{:02x}  {}",
                        p.name,
                        khz / 1000,
                        khz % 1000,
                        BwKhz(p.bandwidth_hz),
                        p.sf,
                        p.cr,
                        p.sync_word,
                        p.label
                    );
                }
                let _ = out.write_str("apply with: preset <name>");
            }
            Some(name) => match presets::find(name) {
                Some(p) => {
                    let s = Settings {
                        frequency_hz: p.frequency_hz,
                        bandwidth_hz: p.bandwidth_hz,
                        sf: p.sf,
                        cr: p.cr,
                        sync_word: p.sync_word,
                        tx_preamble: p.preamble,
                        rx_preamble: p.preamble,
                        ..settings::get()
                    };
                    match settings::set(s) {
                        Ok(()) => {
                            let _ = write!(out, "{}: ", p.label);
                            report_applied(out, &s);
                        }
                        Err(e) => {
                            let _ = write!(out, "error: {}", e);
                        }
                    }
                }
                None => {
                    let _ = write!(out, "unknown preset '{}', type 'preset' for the list", name);
                }
            },
        },
        "clear" => {
            let _ = settings::set(Settings::UNCONFIGURED);
            let _ = out.write_str("ok, all cleared, radio OFF (not saved; 'save' erases the stored settings)");
        }
        "save" => return Action::Save,
        "reboot" => return Action::Reboot,
        "dfu" | "bootloader" => return Action::Bootloader,
        _ => {
            let _ = write!(out, "unknown command '{}', try 'help'", cmd);
        }
    }
    Action::None
}

fn report_applied(out: &mut impl Write, s: &Settings) {
    if s.is_complete() {
        let _ = write!(out, "ok (applied, not saved): {}", s);
    } else {
        let _ = write!(out, "ok, radio stays OFF until set: {}", s.missing());
    }
}

/// Bandwidth in kHz without floats: 62500 -> "62.5", 125000 -> "125".
struct BwKhz(u32);

impl core::fmt::Display for BwKhz {
    fn fmt(&self, f: &mut core::fmt::Formatter) -> core::fmt::Result {
        let (k, r) = (self.0 / 1000, self.0 % 1000);
        match r {
            0 => write!(f, "{}", k),
            _ if r % 100 == 0 => write!(f, "{}.{}", k, r / 100),
            _ => write!(f, "{}.{:02}", k, r / 10),
        }
    }
}

fn apply_set(key: &str, val: &str) -> Result<Settings, &'static str> {
    let mut s = settings::get();
    match key {
        "freq" | "frequency" => s.frequency_hz = parse_freq_hz(val).ok_or("bad frequency")?,
        "bw" | "bandwidth" => s.bandwidth_hz = parse_bw_hz(val).ok_or("bad bandwidth, see 'help'")?,
        "sf" => s.sf = val.parse().map_err(|_| "bad sf")?,
        "cr" => s.cr = val.strip_prefix("4/").unwrap_or(val).parse().map_err(|_| "bad cr")?,
        "sync" => s.sync_word = parse_u8(val).ok_or("bad sync word")?,
        "txpre" => s.tx_preamble = val.parse().map_err(|_| "bad preamble")?,
        "rxpre" => s.rx_preamble = val.parse().map_err(|_| "bad preamble")?,
        "power" => s.tx_power_dbm = val.parse().map_err(|_| "bad power")?,
        "beacon" => s.beacon_interval_s = val.parse().map_err(|_| "bad interval")?,
        "repeat" | "repeater" => {
            s.repeat = match val {
                "on" | "1" | "true" | "yes" => true,
                "off" | "0" | "false" | "no" => false,
                _ => return Err("use on or off"),
            }
        }
        _ => return Err("unknown key, see 'help'"),
    }
    settings::set(s)?;
    Ok(s)
}

/// Decimal number with up to 6 fractional digits, scaled by 10^6
/// ("869.618" -> 869_618_000). No floats needed.
fn parse_micro(s: &str) -> Option<u64> {
    let (int, frac) = s.split_once('.').unwrap_or((s, ""));
    if int.is_empty() && frac.is_empty() || frac.len() > 6 {
        return None;
    }
    let i: u64 = if int.is_empty() { 0 } else { int.parse().ok()? };
    let mut f: u64 = if frac.is_empty() { 0 } else { frac.parse().ok()? };
    for _ in frac.len()..6 {
        f *= 10;
    }
    i.checked_mul(1_000_000)?.checked_add(f)
}

/// "869.618" or "869" -> MHz; a big integer like "869618000" -> Hz.
fn parse_freq_hz(s: &str) -> Option<u32> {
    let v = parse_micro(s)?;
    let hz = if v >= 10_000 * 1_000_000 { v / 1_000_000 } else { v };
    u32::try_from(hz).ok()
}

/// kHz ("62.5", "7.8") or Hz ("62500"), matched to the nearest supported
/// bandwidth within 1%.
fn parse_bw_hz(s: &str) -> Option<u32> {
    let v = parse_micro(s)?; // value * 1e6
    let hz = if v >= 1_000 * 1_000_000 { v / 1_000_000 } else { v / 1_000 };
    BANDWIDTHS_HZ.iter().copied().find(|&b| (hz as i64 - b as i64).unsigned_abs() * 100 <= b as u64)
}

fn parse_u8(s: &str) -> Option<u8> {
    match s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        Some(hex) => u8::from_str_radix(hex, 16).ok(),
        None => s.parse().ok(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parsers() {
        assert_eq!(parse_freq_hz("869.618"), Some(869_618_000));
        assert_eq!(parse_freq_hz("869618000"), Some(869_618_000));
        assert_eq!(parse_freq_hz("915"), Some(915_000_000));
        assert_eq!(parse_bw_hz("62.5"), Some(62_500));
        assert_eq!(parse_bw_hz("7.8"), Some(7_810));
        assert_eq!(parse_bw_hz("125"), Some(125_000));
        assert_eq!(parse_bw_hz("250000"), Some(250_000));
        assert_eq!(parse_bw_hz("100"), None);
        assert_eq!(parse_u8("0x2b"), Some(0x2b));
        assert_eq!(parse_u8("18"), Some(18));
    }
}
