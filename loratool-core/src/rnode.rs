//! RNode-compatible modem mode (USB serial or Bluetooth LE), so Reticulum (and other
//! software that speaks the RNode protocol) can use a loratool board as its
//! radio. Protocol details: `docs/rnode-protocol-notes.md`, taken from the
//! official RNode firmware and Reticulum's `RNodeInterface`.
//!
//! Entering and leaving: the console switches to KISS by itself when the
//! first complete KISS frame arrives; it then carries only binary KISS
//! frames and logs are muted. It ends with the host's `LEAVE` command, when
//! the host closes the port or USB is unplugged (boards that can tell), or a
//! reboot; and after `CONFIG_IDLE` without frames if the host only used
//! loratool's configuration commands.
//!
//! One host at a time: a Bluetooth host takes over from a USB one, and USB
//! input is ignored until it disconnects.
//!
//! While active, the node stops repeating and announcing: received frames go
//! to the host, frames from the host go on air. Plain KISS programs get raw
//! frames; after RNode's DETECT the host owns the radio settings (never
//! saved) and packets up to 508 bytes are split over two LoRa frames exactly
//! like a real RNode, so both interoperate. See `docs/kiss-and-rnode.md`.
//!
//! Configuration: before DETECT, KISS SetHardware (`0x06`) carries
//! loratool's own commands (`HW_*`), used by `tools/loratool.py`. After
//! DETECT, `0x06` is RNode's RADIO_STATE.

use crate::ble::Command;
use crate::rns::own;
use crate::rom::{ROM_LEN, Rom, TncConfig};
use crate::settings::{self, Settings};
use core::cell::RefCell;
use core::sync::atomic::{AtomicU32, Ordering};
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::pipe::Pipe;
use embassy_time::{Duration, Instant};

// ---- KISS framing ----

pub const FEND: u8 = 0xC0;
const FESC: u8 = 0xDB;
const TFEND: u8 = 0xDC;
const TFESC: u8 = 0xDD;

// ---- RNode commands (Framing.h) ----

const CMD_DATA: u8 = 0x00;
const CMD_FREQUENCY: u8 = 0x01;
const CMD_BANDWIDTH: u8 = 0x02;
const CMD_TXPOWER: u8 = 0x03;
const CMD_SF: u8 = 0x04;
const CMD_CR: u8 = 0x05;
const CMD_RADIO_STATE: u8 = 0x06;
const CMD_DETECT: u8 = 0x08;
const CMD_IMPLICIT: u8 = 0x09;
const CMD_LEAVE: u8 = 0x0A;
const CMD_ST_ALOCK: u8 = 0x0B;
const CMD_LT_ALOCK: u8 = 0x0C;
const CMD_PROMISC: u8 = 0x0E;
const CMD_READY: u8 = 0x0F;
const CMD_STAT_RX: u8 = 0x21;
const CMD_STAT_TX: u8 = 0x22;
const CMD_STAT_RSSI: u8 = 0x23;
const CMD_STAT_SNR: u8 = 0x24;
const CMD_STAT_CHTM: u8 = 0x25;
const CMD_STAT_PHYPRM: u8 = 0x26;
const CMD_STAT_BAT: u8 = 0x27;
const CMD_STAT_CSMA: u8 = 0x28;
const CMD_STAT_TEMP: u8 = 0x29;
const CMD_BOARD: u8 = 0x47;
const CMD_PLATFORM: u8 = 0x48;
const CMD_MCU: u8 = 0x49;
const CMD_FW_VERSION: u8 = 0x50;
/// 0 = Bluetooth off, 1 = on, 2 = pair (`rnodeconf -B`, `-b`, `-p`).
const CMD_BT_CTRL: u8 = 0x46;
/// Pairing PIN for the user, u32 BE.
const CMD_BT_PIN: u8 = 0x62;
/// 1 = forget all paired devices.
const CMD_BT_UNPAIR: u8 = 0x70;
const CMD_ROM_READ: u8 = 0x51;
const CMD_CONF_SAVE: u8 = 0x53;
const CMD_CONF_DELETE: u8 = 0x54;
const CMD_RESET: u8 = 0x55;

const DETECT_REQ: u8 = 0x73;
const DETECT_RESP: u8 = 0x46;
const RESET_BYTE: u8 = 0xF8;

/// Reported firmware version: same as the official firmware these notes come
/// from (1.86); Reticulum requires at least 1.52.
const FW_VERSION: [u8; 2] = [0x01, 0x56];
/// RSSI is sent as `dBm + 157` in one byte.
const RSSI_OFFSET: i16 = 157;

/// Largest packet the host may send (two LoRa frames minus their headers).
pub const MTU: usize = 508;
/// LoRa frame payload: one header byte + 254 data bytes.
const SINGLE_DATA: usize = 254;
const FLAG_SPLIT: u8 = 0x01;

/// Platform / MCU bytes reported to the host (Boards.h).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Platform {
    Nrf52,
    Esp32,
}

impl Platform {
    fn bytes(self) -> (u8, u8) {
        match self {
            Platform::Nrf52 => (0x70, 0x71),
            Platform::Esp32 => (0x80, 0x81),
        }
    }
}

// ---- Mode state ----

/// What a host is connected through.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum Link {
    /// The board's serial console (USB).
    Console,
    Ble,
}

#[derive(Clone, Copy)]
struct State {
    active: bool,
    /// Link of the host in charge, while active.
    link: Link,
    radio_on: bool,
    platform: Platform,
    /// Host-provided radio settings (never saved).
    settings: Settings,
    st_alock: u16,
    lt_alock: u16,
    /// Promiscuous: frames go to/from the air as-is (no RNode header,
    /// no splitting), so any LoRa traffic can be seen and sent.
    promisc: bool,
    /// The host sent DETECT, so it speaks RNode (e.g. Reticulum): its radio
    /// commands apply. Plain KISS programs never send it; their KISS
    /// parameters (TXDELAY, SLOTTIME, TXTAIL...) reuse the same command
    /// bytes as frequency / power / SF and are ignored.
    detected: bool,
    /// The host uses the board as a modem, not just for configuration.
    modem: bool,
    /// Last frame from the host.
    last_frame: Instant,
    /// Changes whenever packets still queued for the host become stale: a
    /// host arrives, or turns the radio off.
    session: u32,
}

/// A configuration session (`tools/loratool.py`) left open this long is over:
/// not every board can tell that the program is gone. Longer than the
/// pairing window, during which the host only listens.
const CONFIG_IDLE: Duration = Duration::from_secs(180);

static STATE: Mutex<CriticalSectionRawMutex, RefCell<State>> = Mutex::new(RefCell::new(State {
    active: false,
    link: Link::Console,
    radio_on: false,
    platform: Platform::Nrf52,
    settings: Settings::UNCONFIGURED,
    st_alock: 0,
    lt_alock: 0,
    promisc: false,
    detected: false,
    modem: false,
    last_frame: Instant::from_ticks(0),
    session: 0,
}));

/// Everything for a host on the console in RNode mode (command replies,
/// received packets). The board's console task sends it out.
pub static HOST_OUT: Pipe<CriticalSectionRawMutex, 2048> = Pipe::new();
/// Same for a Bluetooth host; sent out by `ble.rs`.
pub(crate) static BLE_OUT: Pipe<CriticalSectionRawMutex, 2048> = Pipe::new();

/// Board init: which platform/MCU bytes to report.
pub fn set_platform(p: Platform) {
    STATE.lock(|s| s.borrow_mut().platform = p);
}

/// Does a host (on any link) drive the board?
pub(crate) fn active() -> bool {
    STATE.lock(|s| s.borrow().active)
}

/// Is the host on this link in charge?
pub(crate) fn owned_by(link: Link) -> bool {
    STATE.lock(|s| {
        let s = s.borrow();
        s.active && s.link == link
    })
}

/// Is the console in RNode mode? Boards mute their logs while it is.
pub fn console_active() -> bool {
    owned_by(Link::Console)
}

/// The console's host went away (e.g. closed the port): back to normal operation.
pub fn host_disconnected() {
    if owned_by(Link::Console) {
        leave();
    }
}

/// Same for the Bluetooth host.
pub(crate) fn ble_disconnected() {
    if owned_by(Link::Ble) {
        leave();
    }
    BLE_OUT.clear();
}

#[derive(PartialEq, Eq, Debug)]
enum Enter {
    /// This link is now in charge (its decoder must start afresh).
    New,
    /// It already was.
    Already,
    /// A Bluetooth host is in charge.
    Refused,
}

fn enter(link: Link) -> Enter {
    let base = settings::get();
    // Returns whether we just entered (the closure's `return` only leaves
    // the closure: without this flag every FEND restarted the radio).
    let entered = STATE.lock(|s| {
        let mut s = s.borrow_mut();
        if s.active && s.link == link {
            return Enter::Already;
        }
        if s.active && link == Link::Console {
            return Enter::Refused;
        }
        s.active = true;
        s.link = link;
        // Start with the saved radio settings and the radio on (if they
        // are complete), so plain KISS programs work as is; an RNode host
        // sets its own after DETECT.
        s.settings = from_base(&base);
        s.radio_on = s.settings.is_complete();
        s.detected = false;
        s.modem = false;
        s.session = s.session.wrapping_add(1);
        s.last_frame = Instant::now();
        normalize(&mut *s);
        s.st_alock = 0;
        s.lt_alock = 0;
        s.promisc = false;
        Enter::New
    });
    if entered == Enter::New {
        settings::CHANGED.signal(());
    }
    entered
}

/// The board's settings as KISS mode uses them. RNode framing: sync word
/// 0x12, no repeating or announces (see `normalize`). The preamble stays the
/// board's until an RNode host shows up: receivers with `rxsleep` count on it.
fn from_base(base: &Settings) -> Settings {
    Settings {
        frequency_hz: base.frequency_hz,
        bandwidth_hz: base.bandwidth_hz,
        sf: base.sf,
        cr: base.cr,
        tx_power_dbm: base.tx_power_dbm,
        duty_percent: base.duty_percent,
        csma: base.csma,
        preamble: base.tx_preamble(),
        ..Settings::UNCONFIGURED
    }
}

/// End a configuration session whose program is gone (see `CONFIG_IDLE`).
/// Modem hosts may listen forever without sending anything, so they stay.
pub(crate) fn leave_if_idle(now: Instant) {
    if STATE.lock(|s| {
        let s = s.borrow();
        s.active && !s.modem && now >= s.last_frame + CONFIG_IDLE
    }) {
        leave();
    }
}

fn leave() {
    let was = STATE.lock(|s| core::mem::replace(&mut s.borrow_mut().active, false));
    if was {
        settings::CHANGED.signal(());
    }
}

/// Radio settings the node should use in RNode mode: `None` while the host
/// hasn't turned the radio on (or the configuration is incomplete).
pub(crate) fn radio_settings() -> Option<Settings> {
    STATE.lock(|s| {
        let s = s.borrow();
        (s.radio_on && s.settings.is_complete()).then_some(s.settings)
    })
}

/// Raw frames, no RNode header or splitting? In promiscuous mode (see
/// `State::promisc`), and for plain KISS programs (no DETECT), which expect
/// their bytes on air unchanged, like any KISS modem. Only in RNode mode.
pub(crate) fn raw() -> bool {
    STATE.lock(|s| {
        let s = s.borrow();
        s.active && (s.promisc || !s.detected)
    })
}

/// The RNode host's session, `None` without one. Its packets are only for its
/// own radio settings, so they must not outlive it. (Plain KISS programs use
/// the board's settings: what they sent may still go out after they leave.)
pub(crate) fn session() -> Option<u32> {
    STATE.lock(|s| {
        let s = s.borrow();
        (s.active && s.detected).then_some(s.session)
    })
}

/// Host's airtime locks (short, long), percent * 100, 0 = off. Both 0
/// outside RNode mode.
pub(crate) fn airtime_limits() -> (u16, u16) {
    STATE.lock(|s| {
        let s = s.borrow();
        if s.active { (s.st_alock, s.lt_alock) } else { (0, 0) }
    })
}

/// RNode's preamble: enough symbols for ~24 ms (6 ms above 30 kbps), at
/// least 18 (RNode_Firmware `Utilities.h`).
pub(crate) fn rnode_preamble(s: &Settings) -> u16 {
    let bw = s.bandwidth_hz as f32;
    let sym_ms = (1u32 << s.sf) as f32 / bw * 1000.0;
    let bitrate = s.sf as f32 * ((4.0 / s.cr as f32) / ((1u32 << s.sf) as f32 / (bw / 1000.0))) * 1000.0;
    let target_ms = if bitrate > 30_000.0 { 24.0 - 18.0 } else { 24.0 };
    let symbols = target_ms / sym_ms;
    if symbols < 18.0 { 18 } else { libm_ceil(symbols) as u16 }
}

fn libm_ceil(x: f32) -> f32 {
    let t = x as i32 as f32;
    if t < x { t + 1.0 } else { t }
}

// ---- Output helpers ----

/// One KISS frame: FEND, command, escaped payload, FEND.
fn encode(cmd: u8, payload: &[u8]) -> heapless::Vec<u8, { 2 * MTU + 4 }> {
    let mut buf = heapless::Vec::new();
    let _ = buf.push(FEND);
    let _ = buf.push(cmd);
    for &b in payload {
        let _ = match b {
            FEND => buf.extend_from_slice(&[FESC, TFEND]),
            FESC => buf.extend_from_slice(&[FESC, TFESC]),
            b => buf.extend_from_slice(&[b]),
        };
    }
    let _ = buf.push(FEND);
    buf
}

/// The output of the link in charge.
fn out() -> &'static Pipe<CriticalSectionRawMutex, 2048> {
    match STATE.lock(|s| s.borrow().link) {
        Link::Console => &HOST_OUT,
        Link::Ble => &BLE_OUT,
    }
}

/// Write one frame to the host (waits for room: the host is reading).
async fn send(cmd: u8, payload: &[u8]) {
    out().write_all(&encode(cmd, payload)).await;
}

/// Same, but never waits: used from the radio loop for received packets
/// and RNode status frames (dropped whole if the host isn't reading).
/// Plain KISS programs (no DETECT) get data frames only: RNode's status
/// and flow-control frames would look like other KISS ports or commands
/// to them (Linux mkiss even reads 0x2X as FlexNet CRC frames).
fn try_send(cmd: u8, payload: &[u8]) {
    if cmd != CMD_DATA && !STATE.lock(|s| s.borrow().detected) {
        return;
    }
    try_write(out(), cmd, payload);
}

fn try_write(pipe: &Pipe<CriticalSectionRawMutex, 2048>, cmd: u8, payload: &[u8]) {
    let buf = encode(cmd, payload);
    // `try_write_all`, not `try_write`: the latter stops at the ring buffer's
    // wrap-around point, which silently cut frames short.
    if pipe.free_capacity() >= buf.len() {
        let _ = pipe.try_write_all(&buf);
    }
}

// ---- Host -> device: KISS decoder and command handling ----

/// What the console must hand to the node after a frame from the host.
pub(crate) enum HostAction {
    None,
    /// Transmit this packet.
    Data(heapless::Vec<u8, MTU>),
    /// Say "ready" once there's room for a packet.
    Ready,
    Reboot,
    Bootloader,
    /// Apply and save these settings (CONF_SAVE, CONF_DELETE).
    Save(Settings),
    /// Bluetooth command from the console; `hw`: reply as SetHardware.
    Ble { cmd: Command, hw: bool },
    /// SetHardware INFO: ask the node for its status, then [`hw_reply_data`].
    HwInfo,
    /// SetHardware ALLOW: set (if given) and report our own address' contacts.
    HwAllow(Option<own::Config>),
    /// SetHardware SAVE: save `settings::get()`, then [`hw_reply`].
    HwSave,
    /// SetHardware SEND: queue a text message, then [`hw_reply`].
    HwSend(crate::host::Text),
}

/// KISS frame decoder for the console's input. One per console.
pub(crate) struct Decoder {
    link: Link,
    in_frame: bool,
    escape: bool,
    cmd: Option<u8>,
    buf: heapless::Vec<u8, MTU>,
}

impl Decoder {
    pub(crate) const fn new(link: Link) -> Self {
        Self { link, in_frame: false, escape: false, cmd: None, buf: heapless::Vec::new() }
    }

    /// Feed one byte from the host. On the closing FEND of a complete frame,
    /// returns `(command, payload)`.
    fn push(&mut self, b: u8) -> Option<(u8, heapless::Vec<u8, MTU>)> {
        if b == FEND {
            let done = match (self.in_frame, self.cmd) {
                (true, Some(c)) => Some((c, core::mem::take(&mut self.buf))),
                _ => None,
            };
            self.in_frame = true;
            self.escape = false;
            self.cmd = None;
            self.buf.clear();
            return done;
        }
        if !self.in_frame {
            return None;
        }
        if self.cmd.is_none() {
            self.cmd = Some(b);
            return None;
        }
        let b = if self.escape {
            self.escape = false;
            match b {
                TFEND => FEND,
                TFESC => FESC,
                other => other,
            }
        } else if b == FESC {
            self.escape = true;
            return None;
        } else {
            b
        };
        if self.buf.push(b).is_err() {
            // Too long: drop it all, but a host may be waiting for "ready".
            self.cmd = Some(CMD_READY);
        }
        None
    }

    /// Feed host bytes. The first complete frame enters KISS mode (not the
    /// first FEND: a stray byte must not stop the repeater). Replies go to the
    /// link's output; packets and resets are returned for the node.
    pub(crate) async fn feed(&mut self, b: u8) -> HostAction {
        let Some((cmd, payload)) = self.push(b) else { return HostAction::None };
        if cmd == CMD_LEAVE && !owned_by(self.link) {
            return HostAction::None;
        }
        if enter(self.link) == Enter::Refused {
            return HostAction::None;
        }
        STATE.lock(|s| {
            let mut s = s.borrow_mut();
            s.last_frame = Instant::now();
            // Packets, KISS parameters or radio settings, DETECT, promiscuous.
            s.modem |= matches!(cmd, CMD_DATA..=CMD_CR | CMD_DETECT | CMD_PROMISC);
        });
        handle(self.link, cmd, &payload).await
    }
}

fn u32_be(p: &[u8]) -> Option<u32> {
    (p.len() >= 4).then(|| u32::from_be_bytes([p[0], p[1], p[2], p[3]]))
}

fn u16_be(p: &[u8]) -> Option<u16> {
    (p.len() >= 2).then(|| u16::from_be_bytes([p[0], p[1]]))
}

/// Update the host settings, re-check whether the radio can run, and tell
/// the node (it restarts its radio session).
fn update(f: impl FnOnce(&mut State)) -> State {
    let s = STATE.lock(|s| {
        let mut s = s.borrow_mut();
        f(&mut s);
        normalize(&mut *s);
        *s
    });
    settings::CHANGED.signal(());
    s
}

/// Invalid config = radio off (like the real firmware), plus the
/// network-neutral bits a real RNode uses.
fn normalize(s: &mut State) {
    if s.radio_on && (!s.settings.is_complete() || s.settings.validate().is_err()) {
        s.radio_on = false;
    }
    s.settings.sync_word = 0x12;
    s.settings.repeat = false;
    s.settings.announce = false;
    if s.detected && s.settings.is_complete() {
        s.settings.preamble = rnode_preamble(&s.settings);
    }
}

async fn handle(link: Link, cmd: u8, p: &[u8]) -> HostAction {
    let arg = p.first().copied();
    match cmd {
        CMD_DATA => {
            if p.is_empty() {
                return HostAction::None;
            }
            let mut v = heapless::Vec::new();
            let _ = v.extend_from_slice(p);
            return HostAction::Data(v);
        }
        CMD_DETECT if arg == Some(DETECT_REQ) => {
            if !STATE.lock(|s| s.borrow().detected) {
                update(|s| s.detected = true); // RNode's preamble from now on
            }
            send(CMD_DETECT, &[DETECT_RESP]).await
        }
        // Plain KISS (no DETECT): 0x06 is KISS SetHardware, loratool's
        // configuration commands.
        CMD_RADIO_STATE if !STATE.lock(|s| s.borrow().detected) => return hw(link, p).await,
        // Plain KISS program (no DETECT): these bytes are its KISS
        // parameters, not radio settings. Ignored, no reply (like a TNC).
        // Likewise those that erase or save settings, restart the board or
        // hold back packets: here they're parameters of other KISS ports.
        CMD_FREQUENCY | CMD_BANDWIDTH | CMD_TXPOWER | CMD_SF | CMD_CR | CMD_IMPLICIT | CMD_ST_ALOCK | CMD_LT_ALOCK
        | CMD_CONF_SAVE | CMD_CONF_DELETE | CMD_RESET
            if !STATE.lock(|s| s.borrow().detected) => {}
        CMD_FW_VERSION => send(CMD_FW_VERSION, &FW_VERSION).await,
        CMD_PLATFORM | CMD_MCU => {
            let (platform, mcu) = STATE.lock(|s| s.borrow().platform).bytes();
            send(cmd, &[if cmd == CMD_PLATFORM { platform } else { mcu }]).await
        }
        CMD_FREQUENCY => {
            if let Some(f) = u32_be(p) {
                let s = if f == 0 { STATE.lock(|s| *s.borrow()) } else { update(|s| s.settings.frequency_hz = f) };
                send(CMD_FREQUENCY, &s.settings.frequency_hz.to_be_bytes()).await
            }
        }
        CMD_BANDWIDTH => {
            if let Some(bw) = u32_be(p) {
                // Only bandwidths the SX126x has are accepted; the echo then
                // differs and the host rejects the setup, as with a real RNode.
                let s = if bw == 0 || !settings::BANDWIDTHS_HZ.contains(&bw) {
                    STATE.lock(|s| *s.borrow())
                } else {
                    update(|s| s.settings.bandwidth_hz = bw)
                };
                send(CMD_BANDWIDTH, &s.settings.bandwidth_hz.to_be_bytes()).await
            }
        }
        CMD_TXPOWER => {
            if let Some(v) = arg {
                let s = if v == 0xFF {
                    STATE.lock(|s| *s.borrow())
                } else {
                    update(|s| s.settings.tx_power_dbm = (v as i8).clamp(-9, 22))
                };
                send(CMD_TXPOWER, &[s.settings.tx_power_dbm as u8]).await
            }
        }
        CMD_SF => {
            if let Some(v) = arg {
                // Clamped to what this firmware supports (7..12).
                let s = if v == 0xFF { STATE.lock(|s| *s.borrow()) } else { update(|s| s.settings.sf = v.clamp(7, 12)) };
                send(CMD_SF, &[s.settings.sf]).await
            }
        }
        CMD_CR => {
            if let Some(v) = arg {
                let s = if v == 0xFF { STATE.lock(|s| *s.borrow()) } else { update(|s| s.settings.cr = v.clamp(5, 8)) };
                send(CMD_CR, &[s.settings.cr]).await
            }
        }
        // Implicit header with this frame length (RNode framing included:
        // the host sends packets of length - 1, or raw ones in promiscuous
        // mode); 0 = explicit header again.
        CMD_IMPLICIT => {
            if let Some(v) = arg {
                let s = update(|s| s.settings.implicit_len = v);
                send(CMD_IMPLICIT, &[s.settings.implicit_len]).await
            }
        }
        CMD_RADIO_STATE => {
            let s = match arg {
                Some(0x00) => update(|s| {
                    s.radio_on = false;
                    s.session = s.session.wrapping_add(1);
                }),
                Some(0x01) => update(|s| s.radio_on = true),
                _ => STATE.lock(|s| *s.borrow()),
            };
            send(CMD_RADIO_STATE, &[s.radio_on as u8]).await
        }
        CMD_ST_ALOCK | CMD_LT_ALOCK => {
            if let Some(at) = u16_be(p) {
                let at = if at >= 10_000 { 0 } else { at };
                let s = update(|s| {
                    if cmd == CMD_ST_ALOCK {
                        s.st_alock = at;
                    } else {
                        s.lt_alock = at;
                    }
                });
                let v = if cmd == CMD_ST_ALOCK { s.st_alock } else { s.lt_alock };
                send(cmd, &v.to_be_bytes()).await
            }
        }
        CMD_PROMISC => {
            let on = STATE.lock(|s| {
                let mut s = s.borrow_mut();
                match arg {
                    Some(0x00) => s.promisc = false,
                    Some(0x01) => s.promisc = true,
                    _ => {}
                }
                s.promisc
            });
            send(CMD_PROMISC, &[on as u8]).await
        }
        CMD_STAT_RX => send(CMD_STAT_RX, &RX_PACKETS.load(Ordering::Relaxed).to_be_bytes()).await,
        CMD_STAT_TX => send(CMD_STAT_TX, &TX_PACKETS.load(Ordering::Relaxed).to_be_bytes()).await,
        CMD_READY => return HostAction::Ready,
        // Homebrew board (rnodeconf `BOARD_HMBRW`).
        CMD_BOARD => send(CMD_BOARD, &[0x32]).await,
        // Device info + TNC config for rnodeconf, built from the node id and
        // the saved settings (see rom.rs).
        CMD_ROM_READ => {
            let rom = Rom { serial: SERIAL.load(Ordering::Relaxed), tnc: TncConfig::try_from(&settings::get()).ok() };
            let image: [u8; ROM_LEN] = (&rom).into();
            send(CMD_ROM_READ, &image).await
        }
        // `rnodeconf -N`: like `loratool.py clear` (+ save): stored settings
        // erased, radio off once RNode mode ends.
        CMD_CONF_DELETE => return HostAction::Save(Settings::UNCONFIGURED),
        // The current radio settings become the board's saved ones, used
        // whenever KISS mode starts (only with the radio on, like RNode).
        CMD_CONF_SAVE => {
            let st = STATE.lock(|s| *s.borrow());
            if st.radio_on {
                let r = st.settings;
                let base = settings::get();
                return HostAction::Save(Settings {
                    frequency_hz: r.frequency_hz,
                    bandwidth_hz: r.bandwidth_hz,
                    sf: r.sf,
                    cr: r.cr,
                    tx_power_dbm: r.tx_power_dbm,
                    ..base
                });
            }
        }
        CMD_LEAVE => leave(),
        CMD_BT_CTRL | CMD_BT_UNPAIR if link == Link::Console && STATE.lock(|s| s.borrow().detected) => {
            let cmd = match (cmd, arg) {
                (CMD_BT_CTRL, Some(0x00)) => Command::Off,
                (CMD_BT_CTRL, Some(0x01)) => Command::On,
                (CMD_BT_CTRL, Some(0x02)) => Command::Pair,
                (CMD_BT_UNPAIR, Some(0x01)) => Command::Unpair,
                _ => return HostAction::None,
            };
            return HostAction::Ble { cmd, hw: false };
        }
        CMD_RESET if arg == Some(RESET_BYTE) => return HostAction::Reboot,
        // Stats, display, ROM writes, firmware update...: not supported.
        _ => {}
    }
    HostAction::None
}

/// Flow control: tell the host we can take the next packet. Sent after
/// each frame goes out (or is dropped). Hosts using flow control (e.g.
/// Columba over USB) send one packet and wait for this; others ignore it.
pub(crate) fn tx_ready() {
    try_send(CMD_READY, &[0x01]);
}

// ---- KISS SetHardware: loratool's configuration (plain KISS only) ----
//
// Host -> board: `0x06 <op> [data]`. Board -> host: `0x06 <op> <status>
// [data]`, status 0 = ok (data as below), 1 = error (data = UTF-8 reason).
// Settings travel in the flash layout (`Settings::to_bytes`, 32 bytes); the
// host reads them, changes fields and writes them back.

/// -> status record (61 bytes, `status.rs` layout) + radio state (u8: 0 on,
/// 1 off, 2 low battery, 3 failed, 4 on with `rxsleep`) + radio errors since boot (u32 LE) + airtime used
/// in the last hour, ms (u32 LE) + loratool version (ASCII, e.g. "0.4.0").
pub(crate) const HW_INFO: u8 = 0x01;
/// -> current settings (32 bytes).
const HW_GET: u8 = 0x02;
/// <- settings (32 bytes): validated and applied, not saved.
const HW_SET: u8 = 0x03;
/// Save the current settings in flash (incomplete settings erase them).
pub(crate) const HW_SAVE: u8 = 0x04;
/// <- UTF-8 text: transmit a text message (`text.rs`).
pub(crate) const HW_SEND: u8 = 0x05;
const HW_REBOOT: u8 = 0x06;
const HW_BOOTLOADER: u8 = 0x07;

/// <- 0 off, 1 on, 2 pair, 3 forget all devices, nothing = query. Console only.
/// -> on/off (u8), paired devices (u8).
pub(crate) const HW_BLUETOOTH: u8 = 0x08;
/// Sent unasked while pairing: PIN (u32 BE), then nothing = paired, or an error.
const HW_PAIRING: u8 = 0x09;
/// Our own Reticulum address and its contacts (`rns::own`): no data = report
/// them, stamp + confirm + contacts = set and save them first. Only over USB.
pub(crate) const HW_ALLOW: u8 = 0x0A;

/// Pairing progress, for the console's user.
pub(crate) enum Pairing {
    Pin(u32),
    Done,
    Failed,
}

/// Always to the console, never over Bluetooth. An RNode host only knows the PIN.
pub(crate) fn pairing(p: Pairing) {
    if !console_active() {
        return;
    }
    let rnode = STATE.lock(|s| s.borrow().detected);
    match p {
        Pairing::Pin(pin) if rnode => try_write(&HOST_OUT, CMD_BT_PIN, &pin.to_be_bytes()),
        _ if rnode => {}
        Pairing::Pin(pin) => {
            let [a, b, c, d] = pin.to_be_bytes();
            try_write(&HOST_OUT, CMD_RADIO_STATE, &[HW_PAIRING, 0, a, b, c, d]);
        }
        Pairing::Done => try_write(&HOST_OUT, CMD_RADIO_STATE, &[HW_PAIRING, 0]),
        Pairing::Failed => try_write(&HOST_OUT, CMD_RADIO_STATE, b"\x09\x01pairing failed"),
    }
}

async fn hw(link: Link, p: &[u8]) -> HostAction {
    let Some((&op, data)) = p.split_first() else {
        return HostAction::None;
    };
    match op {
        HW_INFO => return HostAction::HwInfo,
        HW_GET => {
            let mut out = [0u8; 2 + Settings::STORED_LEN];
            out[0] = op;
            out[2..].copy_from_slice(&settings::get().to_bytes());
            send(CMD_RADIO_STATE, &out).await;
        }
        HW_SET => {
            let r = Settings::decode(data).and_then(|s| {
                settings::set(s)?;
                // KISS mode runs on its own copy: follow the new settings.
                update(|st| {
                    st.settings = from_base(&s);
                    st.radio_on = st.settings.is_complete();
                });
                Ok(())
            });
            hw_reply(op, r).await;
        }
        HW_SAVE => return HostAction::HwSave,
        HW_BLUETOOTH | HW_ALLOW if link == Link::Ble => hw_reply(op, Err("only over USB")).await,
        HW_BLUETOOTH => {
            let cmd = match data.first() {
                None => Command::Status,
                Some(0) => Command::Off,
                Some(1) => Command::On,
                Some(2) => Command::Pair,
                Some(3) => Command::Unpair,
                Some(_) => {
                    hw_reply(op, Err("unknown Bluetooth command")).await;
                    return HostAction::None;
                }
            };
            return HostAction::Ble { cmd, hw: true };
        }
        HW_ALLOW if data.is_empty() => return HostAction::HwAllow(None),
        HW_ALLOW => match own::Config::from_host(data) {
            Some(c) => return HostAction::HwAllow(Some(c)),
            None => hw_reply(op, Err("bad contact list")).await,
        },
        HW_SEND => match core::str::from_utf8(data).ok().and_then(|t| crate::host::Text::try_from(t).ok()) {
            Some(t) if !t.is_empty() => return HostAction::HwSend(t),
            _ => hw_reply(op, Err("text empty, too long or not UTF-8")).await,
        },
        HW_REBOOT => {
            hw_reply(op, Ok(())).await;
            return HostAction::Reboot;
        }
        HW_BOOTLOADER => {
            hw_reply(op, Ok(())).await;
            return HostAction::Bootloader;
        }
        _ => hw_reply(op, Err("unknown command")).await,
    }
    HostAction::None
}

/// Successful reply to a SetHardware command, with data.
pub(crate) async fn hw_reply_data(op: u8, data: &[u8]) {
    let mut out: heapless::Vec<u8, { 2 + own::REPORT_LEN }> = heapless::Vec::new();
    let _ = out.extend_from_slice(&[op, 0]);
    let _ = out.extend_from_slice(data);
    send(CMD_RADIO_STATE, &out).await;
}

/// Status reply to a SetHardware command.
pub(crate) async fn hw_reply(op: u8, r: Result<(), &'static str>) {
    let mut out: heapless::Vec<u8, 96> = heapless::Vec::new();
    let _ = out.push(op);
    match r {
        Ok(()) => {
            let _ = out.push(0);
        }
        Err(e) => {
            let _ = out.push(1);
            let _ = out.extend_from_slice(&e.as_bytes()[..e.len().min(94)]);
        }
    }
    send(CMD_RADIO_STATE, &out).await;
}

// ---- Over the air ----

/// Split a host packet into one or two LoRa frames, each starting with the
/// RNode header byte (random sequence nibble + split flag).
/// `raw` (promiscuous): the packet is one frame as-is; none if it's over
/// 255 bytes (a LoRa frame can't hold it).
pub(crate) fn frames(packet: &[u8], random: u8, raw: bool) -> heapless::Vec<heapless::Vec<u8, 255>, 2> {
    let mut out = heapless::Vec::new();
    if raw {
        if let Ok(f) = heapless::Vec::from_slice(packet) {
            let _ = out.push(f);
        }
        return out;
    }
    let split = packet.len() > SINGLE_DATA;
    let header = (random & 0xF0) | if split { FLAG_SPLIT } else { 0 };
    for chunk in packet.chunks(SINGLE_DATA).take(2) {
        let mut f = heapless::Vec::new();
        let _ = f.push(header);
        let _ = f.extend_from_slice(chunk);
        let _ = out.push(f);
    }
    out
}

/// Time on air of a packet of `len` bytes, sent as [`frames`] does.
pub(crate) fn airtime_ms(s: &Settings, len: usize) -> u64 {
    let frame = |data: usize| s.airtime_us(data as u32 + 1, s.tx_preamble());
    let us = if len > SINGLE_DATA { frame(SINGLE_DATA) + frame(len - SINGLE_DATA) } else { frame(len) };
    us.div_ceil(1000)
}

/// Reassembles received LoRa frames into host packets (RNode receive logic),
/// with one addition: a repeated copy of the first half (e.g. echoed by a
/// repeater) is ignored instead of being glued on as the second half.
/// Known limit: a packet with two equal halves is lost (see
/// `docs/rnode-protocol-notes.md`).
pub(crate) struct Reassembler {
    seq: Option<u8>,
    first_hash: u32,
    buf: heapless::Vec<u8, MTU>,
}

impl Reassembler {
    pub(crate) const fn new() -> Self {
        Self { seq: None, first_hash: 0, buf: heapless::Vec::new() }
    }

    /// Feed one received LoRa frame; returns a complete packet when ready.
    pub(crate) fn push(&mut self, frame: &[u8]) -> Option<heapless::Vec<u8, MTU>> {
        let (&header, data) = frame.split_first()?;
        let seq = header >> 4;
        if header & FLAG_SPLIT == 0 {
            self.seq = None;
            self.buf.clear();
            let mut v = heapless::Vec::new();
            let _ = v.extend_from_slice(data);
            return Some(v);
        }
        if self.seq == Some(seq) {
            if crate::hash(data) == self.first_hash {
                return None; // the first half again: keep waiting
            }
            let _ = self.buf.extend_from_slice(data);
            self.seq = None;
            return Some(core::mem::take(&mut self.buf));
        }
        // First half (or a new split packet replacing a stale half).
        self.seq = Some(seq);
        self.first_hash = crate::hash(data);
        self.buf.clear();
        let _ = self.buf.extend_from_slice(data);
        None
    }
}

// ---- Statistics (sent unasked, like RNode_Firmware) ----

/// Packets received / transmitted in RNode mode (`CMD_STAT_RX` / `_TX`).
static RX_PACKETS: AtomicU32 = AtomicU32::new(0);
static TX_PACKETS: AtomicU32 = AtomicU32::new(0);

/// Serial number reported to rnodeconf (the node id).
static SERIAL: AtomicU32 = AtomicU32::new(0);

pub(crate) fn set_serial(id: u32) {
    SERIAL.store(id, Ordering::Relaxed);
}

pub(crate) fn count_rx() {
    RX_PACKETS.fetch_add(1, Ordering::Relaxed);
}

pub(crate) fn count_tx() {
    TX_PACKETS.fetch_add(1, Ordering::Relaxed);
}

/// Radio timing, sent when the radio (re)starts with new settings
/// (RNode: `kiss_indicate_phy_stats`, `updateBitrate`). CSMA slot and DIFS
/// are those of `set access csma` (also reported with CAD access).
pub(crate) fn send_phy_stats(s: &Settings) {
    try_send(CMD_STAT_PHYPRM, &phy_stats(s));
}

/// `CMD_STAT_PHYPRM` payload: symbol time (µs), symbol rate (baud),
/// preamble (symbols, ms), CSMA slot (ms), DIFS (ms), each u16 BE.
fn phy_stats(s: &Settings) -> [u8; 12] {
    let sym_ms = (1u32 << s.sf) as f32 / s.bandwidth_hz as f32 * 1000.0;
    let lst = (sym_ms * 1000.0).min(u16::MAX as f32) as u16;
    let lsr = (s.bandwidth_hz >> s.sf).min(u16::MAX as u32) as u16;
    let prs = s.tx_preamble();
    let prt = libm_ceil(prs as f32 * sym_ms).min(u16::MAX as f32) as u16;
    let t = crate::csma::timing(s);
    let (cst, dft) = (t.slot_ms, t.difs_ms);
    let mut p = [0u8; 12];
    for (i, v) in [lst, lsr, prs, prt, cst, dft].iter().enumerate() {
        p[2 * i..2 * i + 2].copy_from_slice(&v.to_be_bytes());
    }
    p
}

/// CSMA contention window: band and its first/last slot (sent when the
/// band changes, in CSMA mode).
pub(crate) fn send_csma_stats(band: u8) {
    let (lo, hi) = crate::csma::window(band);
    try_send(CMD_STAT_CSMA, &[band, lo, hi]);
}

/// Channel statistics, sent every second while the radio is on.
pub(crate) struct ChannelStats {
    /// Our transmit airtime, short (~15 s) and long (1 h), percent * 100.
    pub(crate) airtime_short: u16,
    pub(crate) airtime_long: u16,
    /// Channel load (received + transmitted airtime), percent * 100.
    pub(crate) load_short: u16,
    pub(crate) load_long: u16,
    /// Current RSSI and noise floor, dBm.
    pub(crate) rssi: i16,
    pub(crate) noise_floor: i16,
    /// RSSI of detected interference, if any.
    pub(crate) interference: Option<i16>,
}

pub(crate) fn send_channel_stats(c: &ChannelStats) {
    let dbm = |v: i16| (v + RSSI_OFFSET).clamp(0, 255) as u8;
    let mut p = [0u8; 11];
    for (i, v) in [c.airtime_short, c.airtime_long, c.load_short, c.load_long].iter().enumerate() {
        p[2 * i..2 * i + 2].copy_from_slice(&v.to_be_bytes());
    }
    p[8] = dbm(c.rssi);
    p[9] = dbm(c.noise_floor);
    p[10] = c.interference.map_or(0xFF, dbm);
    try_send(CMD_STAT_CHTM, &p);
}

/// Battery: charge state and percent, linear between 3.15 V and 4.2 V.
/// Nothing is sent without a reading. (Reticulum hides the battery when
/// the state is "unknown".)
pub(crate) fn send_battery(mv: Option<u16>, usb: Option<bool>) {
    use crate::battery::{ChargeState, charge_state};
    if let Some(mv) = mv {
        let pct = (mv.clamp(3150, 4200) - 3150) as u32 * 100 / (4200 - 3150);
        let state = match charge_state(mv, usb) {
            ChargeState::Unknown => 0x00,
            ChargeState::Discharging => 0x01,
            ChargeState::Charging => 0x02,
            ChargeState::Charged => 0x03,
        };
        try_send(CMD_STAT_BAT, &[state, pct as u8]);
    }
}

/// Temperature in °C, sent as `°C + 120` (Reticulum's decoding).
pub(crate) fn send_temperature(quarter_c: Option<i16>) {
    if let Some(q) = quarter_c {
        try_send(CMD_STAT_TEMP, &[(q / 4 + 120).clamp(0, 255) as u8]);
    }
}

/// Deliver a received packet to the host: RSSI, SNR, then the data.
pub(crate) fn deliver(packet: &[u8], rssi_q: i16, snr_q: i16) {
    let rssi = ((rssi_q >> 2) + RSSI_OFFSET).clamp(0, 255) as u8;
    let snr = snr_q.clamp(-128, 127) as i8 as u8;
    try_send(CMD_STAT_RSSI, &[rssi]);
    try_send(CMD_STAT_SNR, &[snr]);
    try_send(CMD_DATA, packet);
}

#[cfg(test)]
mod tests {
    use super::*;

    fn feed_all(d: &mut Decoder, bytes: &[u8]) -> heapless::Vec<(u8, heapless::Vec<u8, MTU>), 8> {
        let mut out = heapless::Vec::new();
        for &b in bytes {
            if let Some(f) = d.push(b) {
                let _ = out.push(f);
            }
        }
        out
    }

    #[test]
    fn phy_stats_like_rnode() {
        // SF8 / 62.5 kHz / CR 4/5, preamble 18: symbol 4.096 ms, 244 baud,
        // preamble 74 ms, CSMA slot 49 ms, DIFS 98 ms.
        let s = Settings { sf: 8, bandwidth_hz: 62_500, cr: 5, preamble: 18, ..Settings::UNCONFIGURED };
        let p = phy_stats(&s);
        let v: heapless::Vec<u16, 6> = p.chunks(2).map(|c| u16::from_be_bytes([c[0], c[1]])).collect();
        assert_eq!(v.as_slice(), &[4096, 244, 18, 74, 49, 98]);
    }

    #[test]
    fn promiscuous_frames_are_raw() {
        let fr = frames(b"hello", 0x30, true);
        assert_eq!(fr.len(), 1);
        assert_eq!(fr[0].as_slice(), b"hello");
        assert!(frames(&[0u8; 256], 0x30, true).is_empty());
    }

    #[test]
    fn kiss_decoding() {
        let mut d = Decoder::new(Link::Console);
        // Reticulum's detect bundle.
        let f = feed_all(&mut d, &[0xC0, 0x08, 0x73, 0xC0, 0x50, 0x00, 0xC0, 0x48, 0x00, 0xC0, 0x49, 0x00, 0xC0]);
        assert_eq!(f.len(), 4);
        assert_eq!((f[0].0, f[0].1.as_slice()), (0x08, &[0x73][..]));
        assert_eq!(f[3].0, 0x49);
        // Escaped data.
        let f = feed_all(&mut d, &[0xC0, 0x00, 0x01, 0xDB, 0xDC, 0xDB, 0xDD, 0x02, 0xC0]);
        assert_eq!(f[0].1.as_slice(), &[0x01, 0xC0, 0xDB, 0x02]);
    }

    #[test]
    fn oversize_packet_is_dropped() {
        let mut d = Decoder::new(Link::Console);
        for (len, cmd) in [(MTU, CMD_DATA), (MTU + 1, CMD_READY), (MTU + 300, CMD_READY), (3, CMD_DATA)] {
            assert!(feed_all(&mut d, &[FEND, CMD_DATA]).is_empty());
            for _ in 0..len {
                assert!(d.push(b'x').is_none());
            }
            assert_eq!(d.push(FEND).map(|f| f.0), Some(cmd), "{len}");
        }
    }

    #[test]
    fn split_and_reassemble() {
        let packet: heapless::Vec<u8, MTU> = (0..400u16).map(|i| i as u8).collect();
        let fr = frames(&packet, 0xA7, false);
        assert_eq!(fr.len(), 2);
        assert_eq!(fr[0][0], 0xA1); // seq 0xA, split flag
        assert_eq!(fr[0].len(), 255);
        assert_eq!(fr[1].len(), 1 + 400 - 254);
        let mut r = Reassembler::new();
        assert!(r.push(&fr[0]).is_none());
        // A repeater's echo of the first half must not complete the packet.
        assert!(r.push(&fr[0]).is_none());
        assert_eq!(r.push(&fr[1]).unwrap().as_slice(), packet.as_slice());
        // Small packet: one frame, no split flag.
        let fr = frames(b"hello", 0x30, false);
        assert_eq!(fr.len(), 1);
        assert_eq!(fr[0].as_slice(), b"\x30hello");
        assert_eq!(r.push(&fr[0]).unwrap().as_slice(), b"hello");
    }

    /// Regression: a frame written across the pipe's wrap-around point must
    /// arrive whole (`try_write` used to stop at the wrap and cut it short).
    #[test]
    fn frames_survive_pipe_wrap() {
        let mut sink = [0u8; 2048];
        // Move the ring's write position near its end.
        let _ = HOST_OUT.try_write_all(&[0u8; 1900]);
        let mut n = 0;
        while n < 1900 {
            n += HOST_OUT.try_read(&mut sink[..1900 - n]).unwrap();
        }
        let packet: heapless::Vec<u8, MTU> = (0..400u16).map(|i| (i * 7) as u8).collect();
        try_write(&HOST_OUT, CMD_DATA, &packet);
        let mut got: heapless::Vec<u8, 1024> = heapless::Vec::new();
        while let Ok(k) = HOST_OUT.try_read(&mut sink) {
            let _ = got.extend_from_slice(&sink[..k]);
        }
        assert_eq!(got.as_slice(), encode(CMD_DATA, &packet).as_slice());
    }

    /// Bluetooth takes over from USB; USB is refused until it's gone.
    #[test]
    fn one_host_at_a_time() {
        assert_eq!(enter(Link::Console), Enter::New);
        assert_eq!(enter(Link::Console), Enter::Already);
        assert_eq!(enter(Link::Ble), Enter::New);
        assert!(!console_active());
        assert_eq!(enter(Link::Console), Enter::Refused);
        host_disconnected(); // the USB port closing changes nothing
        assert!(owned_by(Link::Ble));
        ble_disconnected();
        assert!(!active());
        assert_eq!(enter(Link::Console), Enter::New);
        host_disconnected();
        assert!(!active());

        // The rest is here because the mode is global and tests run in parallel.
        let feed = |d: &mut Decoder, bytes: &[u8]| {
            bytes.iter().map(|&b| embassy_futures::block_on(d.feed(b))).filter(|a| !matches!(a, HostAction::None)).count()
        };
        // A stray FEND or LEAVE changes nothing; a complete frame enters.
        let mut d = Decoder::new(Link::Console);
        assert_eq!(feed(&mut d, &[FEND, FEND, b'x', CMD_LEAVE]), 0);
        assert!(!active());
        assert_eq!(feed(&mut d, &[FEND, CMD_LEAVE, FEND]), 0);
        // (the first FEND above ended a frame of noise, which LEAVE undid)
        assert!(!active());
        // Without DETECT these belong to other KISS ports.
        for cmd in [CMD_CONF_SAVE, CMD_CONF_DELETE, CMD_RESET] {
            assert_eq!(feed(&mut d, &[FEND, cmd, RESET_BYTE, FEND]), 0);
        }
        assert!(console_active());
        // Only configuration so far: over after a while...
        let now = Instant::now();
        leave_if_idle(now);
        assert!(console_active());
        leave_if_idle(now + CONFIG_IDLE);
        assert!(!active());
        // ...but a KISS program (here setting TXDELAY) may just listen.
        assert_eq!(feed(&mut d, &[FEND, CMD_FREQUENCY, 30, FEND]), 0);
        leave_if_idle(now + CONFIG_IDLE * 10);
        assert!(console_active());
        host_disconnected();

        // Every RNode host has its own session; others have none.
        let detected = || {
            enter(Link::Console);
            assert_eq!(session(), None);
            STATE.lock(|s| s.borrow_mut().detected = true);
            session()
        };
        let first = detected();
        assert!(first.is_some());
        host_disconnected();
        assert_eq!(session(), None);
        assert_ne!(detected(), first);
        host_disconnected();
    }

    /// Plain KISS programs and `loratool.py send` use the board's preamble.
    #[test]
    fn preamble_until_detect() {
        let base = Settings {
            frequency_hz: 869_618_000,
            bandwidth_hz: 62_500,
            sf: 8,
            cr: 5,
            preamble: 32,
            ..Settings::UNCONFIGURED
        };
        let mut st = State { settings: from_base(&base), radio_on: true, detected: false, ..STATE.lock(|s| *s.borrow()) };
        normalize(&mut st);
        assert_eq!(st.settings.tx_preamble(), 32);
        st.detected = true;
        normalize(&mut st);
        assert_eq!(st.settings.tx_preamble(), 18);
        // A transport node already uses RNode's.
        assert_eq!(from_base(&Settings { transport: true, ..base }).tx_preamble(), 18);
    }

    #[test]
    fn preamble_like_rnode() {
        let s = Settings { frequency_hz: 869_618_000, bandwidth_hz: 62_500, sf: 8, cr: 5, ..Settings::UNCONFIGURED };
        assert_eq!(rnode_preamble(&s), 18);
        // SF12 @ 125 kHz: 32.8 ms symbols -> still the 18 minimum.
        let s = Settings { sf: 12, bandwidth_hz: 125_000, ..s };
        assert_eq!(rnode_preamble(&s), 18);
        // SF7 @ 500 kHz: 21.9 kbps (below RNode's 30 kbps "fast" threshold),
        // so 24 ms / 0.256 ms = 93.75 -> 94 symbols.
        let s = Settings { sf: 7, bandwidth_hz: 500_000, ..s };
        assert_eq!(rnode_preamble(&s), 94);
    }
}
