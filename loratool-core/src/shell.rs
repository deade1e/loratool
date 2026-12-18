//! Text command shell, transport-independent. The board's console code (USB
//! serial, UART, ...) feeds it the raw bytes it receives through
//! [`Shell::feed`] and implements [`Console`] for the output. The shell does
//! the line editing (echo, backspace, Ctrl-C) and runs commands.
//!
//! Commands that need the hardware (save to flash, reboot, bootloader) are
//! sent as [`Request`]s to the node, which owns the board; settings changes
//! go through `settings::set`, which the node also watches.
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
//! set duty 10              max % of each hour transmitting, off = no limit
//! set presetduty on|off    `preset` also sets the band's duty limit (default on)
//! set access cad|csma      channel access: back-off + CAD (default) or RNode CSMA
//! send <text>              transmit a text message (see `text.rs`)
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
use core::future::Future;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;

/// Where the shell's output goes: the transport only (USB serial, UART...).
pub trait Console {
    /// Send text to the user. Line endings are already `\r\n`. May wait
    /// for room in the output buffer.
    fn write(&mut self, text: &str) -> impl Future<Output = ()>;
}

/// Actions the shell asks the node to carry out (it owns the board and radio).
#[derive(Clone, PartialEq, Eq, Debug)]
pub(crate) enum Request {
    /// Save `settings::get()`; the result comes back on [`REPLY`].
    Save,
    /// Queue a text message; the result comes back on [`REPLY`].
    Send(Line),
    /// RNode mode: transmit a packet from the host.
    HostData(heapless::Vec<u8, { crate::rnode::MTU }>),
    /// RNode mode: apply and save these settings (host's CONF_SAVE);
    /// nobody waits for a reply.
    HostSave(crate::settings::Settings),
    Reboot,
    Bootloader,
}

/// A shell line (the line editor's capacity).
pub(crate) type Line = heapless::String<96>;

pub(crate) static REQUESTS: Channel<CriticalSectionRawMutex, Request, 1> = Channel::new();
/// The node's answer to `Save` / `Send`: `Err` carries the reason.
pub(crate) static REPLY: Signal<CriticalSectionRawMutex, Result<(), &'static str>> = Signal::new();

/// Line editor + command runner. One per console (e.g. per serial port).
pub struct Shell {
    line: Line,
    /// RNode mode input (see `rnode.rs`).
    kiss: crate::rnode::Decoder,
}

impl Default for Shell {
    fn default() -> Self {
        Self::new()
    }
}

impl Shell {
    pub const fn new() -> Self {
        Self { line: heapless::String::new(), kiss: crate::rnode::Decoder::new() }
    }

    /// Process received bytes: echo printable characters, handle backspace
    /// and Ctrl-C/Ctrl-U, and run the line on Enter.
    pub async fn feed<C: Console>(&mut self, bytes: &[u8], p: &mut C) {
        for &c in bytes {
            // A KISS frame byte switches the console to RNode mode (it never
            // occurs in typed text); from then on bytes go to the KISS decoder.
            if c == crate::rnode::FEND || crate::rnode::active() {
                self.line.clear();
                match self.kiss.feed(c).await {
                    crate::rnode::HostAction::Data(v) => REQUESTS.send(Request::HostData(v)).await,
                    crate::rnode::HostAction::Reboot => REQUESTS.send(Request::Reboot).await,
                    crate::rnode::HostAction::Save(s) => REQUESTS.send(Request::HostSave(s)).await,
                    crate::rnode::HostAction::None => {}
                }
                continue;
            }
            match c {
                b'\r' | b'\n' => {
                    p.write("\r\n").await;
                    if !self.line.is_empty() {
                        let line = core::mem::take(&mut self.line);
                        run(&line, p).await;
                    }
                }
                // Ctrl-C / Ctrl-U: discard the line.
                0x03 | 0x15 => {
                    self.line.clear();
                    p.write("^C\r\n> ").await;
                }
                // Backspace / DEL: erase the last character on screen too.
                0x08 | 0x7f => {
                    if self.line.pop().is_some() {
                        p.write("\x08 \x08").await;
                    }
                }
                c if c == b' ' || c.is_ascii_graphic() => {
                    if self.line.push(c as char).is_ok() {
                        let buf = [c];
                        // Printable ASCII, so always valid UTF-8.
                        p.write(core::str::from_utf8(&buf).unwrap_or("")).await;
                    }
                }
                _ => {}
            }
        }
    }
}

/// Write `text`, turning `\n` into the `\r\n` terminals expect.
async fn write_text<C: Console>(p: &mut C, text: &str) {
    for (i, part) in text.split('\n').enumerate() {
        if i > 0 {
            p.write("\r\n").await;
        }
        p.write(part).await;
    }
}

/// Run one command line; hardware actions are handed to the node.
async fn run<C: Console>(line: &str, p: &mut C) {
    // Big enough for the `preset` list (~45 lines of ~95 characters).
    let mut out: heapless::String<6144> = heapless::String::new();
    let action = handle(line, &mut out);
    write_text(p, &out).await;
    match action {
        Action::None => {}
        Action::Save => {
            let s = settings::get();
            REPLY.reset();
            REQUESTS.send(Request::Save).await;
            match REPLY.wait().await {
                Ok(()) if s.is_complete() => write_text(p, "saved").await,
                Ok(()) => write_text(p, "stored settings erased: the board will boot unconfigured").await,
                Err(e) => {
                    write_text(p, "error: ").await;
                    write_text(p, e).await;
                }
            }
        }
        Action::Send(text) => {
            REPLY.reset();
            REQUESTS.send(Request::Send(text)).await;
            match REPLY.wait().await {
                Ok(()) => write_text(p, "queued, sent after the usual back-off").await,
                Err(e) => {
                    write_text(p, "error: ").await;
                    write_text(p, e).await;
                }
            }
        }
        Action::Reboot | Action::Bootloader => {
            let bootloader = action == Action::Bootloader;
            write_text(p, if bootloader { "rebooting into the bootloader" } else { "rebooting" }).await;
            // Let the reply reach the host before the connection drops.
            embassy_time::Timer::after_millis(200).await;
            REQUESTS.send(if bootloader { Request::Bootloader } else { Request::Reboot }).await;
            return;
        }
    }
    write_text(p, "\n> ").await;
}

/// What has to happen after a command, besides its text reply.
#[derive(Clone, PartialEq, Eq, Debug)]
enum Action {
    None,
    /// Save `settings::get()` (see `Board::save_settings`).
    Save,
    /// Transmit a text message.
    Send(Line),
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
  set duty <percent|off>   max share of each hour transmitting (EU 869.4-869.65: 10)
  set presetduty <on|off>  'preset' also sets the band's duty limit (default on)
  set access <cad|csma>    channel access: back-off+CAD (default, low power)
                           or RNode-style CSMA (samples every 10 ms)
  send <text>              transmit a text message, shown by loratool nodes that hear it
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
fn handle(line: &str, out: &mut impl Write) -> Action {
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
                    let _ = write!(
                        out,
                        "  {:<28} {}.{:03} MHz bw={} sf={} cr=4/{} sync=0x{:02x} duty=",
                        p.name,
                        khz / 1000,
                        khz % 1000,
                        BwKhz(p.bandwidth_hz),
                        p.sf,
                        p.cr,
                        p.sync_word,
                    );
                    let _ = match p.duty_percent {
                        Some(0) => write!(out, "off"),
                        Some(d) => write!(out, "{}%", d),
                        None => write!(out, "?"),
                    };
                    let _ = writeln!(out, "  {}", p.label);
                }
                let _ = out.write_str("apply with: preset <name>");
            }
            Some(name) => match presets::find(name) {
                Some(p) => {
                    let cur = settings::get();
                    let duty = match (cur.preset_duty, p.duty_percent) {
                        (true, Some(d)) => d,
                        _ => cur.duty_percent,
                    };
                    let s = Settings {
                        frequency_hz: p.frequency_hz,
                        bandwidth_hz: p.bandwidth_hz,
                        sf: p.sf,
                        cr: p.cr,
                        sync_word: p.sync_word,
                        tx_preamble: p.preamble,
                        rx_preamble: p.preamble,
                        duty_percent: duty,
                        ..cur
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
        "send" => {
            // Keep the text as typed, spaces included.
            let text = line.trim_start().strip_prefix("send").unwrap_or("").trim();
            if text.is_empty() {
                let _ = out.write_str("usage: send <text>");
            } else if let Ok(t) = Line::try_from(text) {
                return Action::Send(t);
            }
        }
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
        "repeat" | "repeater" => s.repeat = parse_on_off(val)?,
        "presetduty" => s.preset_duty = parse_on_off(val)?,
        "access" => {
            s.csma = match val {
                "cad" => false,
                "csma" => true,
                _ => return Err("access must be cad or csma"),
            }
        }
        "duty" | "dutycycle" => {
            s.duty_percent = match val.trim_end_matches('%') {
                "off" | "0" => 0,
                v => match v.parse::<u8>() {
                    Ok(p @ 1..=100) => p,
                    _ => return Err("duty must be 1..100 percent, or off"),
                },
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

fn parse_on_off(s: &str) -> Result<bool, &'static str> {
    match s {
        "on" | "1" | "true" | "yes" => Ok(true),
        "off" | "0" | "false" | "no" => Ok(false),
        _ => Err("use on or off"),
    }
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
    extern crate std;
    use std::string::String;

    /// Records what the shell writes.
    struct Mock {
        out: String,
    }

    impl Console for Mock {
        async fn write(&mut self, text: &str) {
            self.out.push_str(text);
        }
    }

    #[test]
    fn line_editing_and_commands() {
        let mut m = Mock { out: String::new() };
        let mut sh = Shell::new();
        embassy_futures::block_on(async {
            // Typo corrected with backspace, then Enter.
            sh.feed(b"set sf 99\x7f\x7f9\r", &mut m).await;
            assert!(m.out.contains("set sf 9"), "{}", m.out);
            assert_eq!(settings::get().sf, 9);
            // Ctrl-C discards a half-typed line.
            m.out.clear();
            sh.feed(b"set sf 1\x03", &mut m).await;
            assert!(m.out.ends_with("^C\r\n> "), "{}", m.out);
            assert_eq!(settings::get().sf, 9);
            // save is a request to the node (played here by `fake_node`).
            let fake_node = async {
                assert_eq!(REQUESTS.receive().await, Request::Save);
                REPLY.signal(Ok(()));
            };
            embassy_futures::join::join(sh.feed(b"save\r", &mut m), fake_node).await;
            // Only sf is set, so the settings are incomplete: save erases.
            assert!(m.out.contains("stored settings erased"), "{}", m.out);
            // Replies use \r\n line endings only.
            m.out.clear();
            sh.feed(b"help\r", &mut m).await;
            assert!(!m.out.replace("\r\n", "").contains('\n'));
            // Presets set the band's duty limit, unless presetduty is off.
            sh.feed(b"preset mt-longfast-us\r", &mut m).await;
            assert_eq!(settings::get().duty_percent, 0);
            sh.feed(b"preset mc-eu-uk-narrow\r", &mut m).await;
            assert_eq!(settings::get().duty_percent, 10);
            sh.feed(b"set presetduty off\r", &mut m).await;
            sh.feed(b"preset mt-longfast-us\r", &mut m).await;
            assert_eq!(settings::get().duty_percent, 10);
            // Unknown duty (None) leaves it unchanged too.
            sh.feed(b"set presetduty on\r", &mut m).await;
            sh.feed(b"preset mc-vietnam-narrow\r", &mut m).await;
            assert_eq!(settings::get().duty_percent, 10);
        });
    }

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
