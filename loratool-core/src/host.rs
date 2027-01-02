//! Console input from the host, transport-independent. The board's console
//! code (USB serial, UART, ...) feeds every received byte to
//! [`Input::feed`]. There is no text shell: the console only accepts KISS
//! frames (see `rnode.rs`), and the first complete one switches it from text logs to
//! KISS. Settings are changed with `tools/loratool.py`, which uses KISS
//! SetHardware commands.
//!
//! Commands that need the hardware (save to flash, send, reboot, bootloader)
//! are sent as [`Request`]s to the node, which owns the board; settings
//! changes go through `settings::set`, which the node also watches.

use crate::ble;
use crate::rnode::{self, HostAction, Link};
use crate::rns::lxmf_service;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;

/// Actions the host asks the node to carry out (it owns the board and radio).
#[derive(Clone, PartialEq, Eq, Debug)]
pub(crate) enum Request {
    /// Save `settings::get()`; the result comes back on [`REPLY`].
    Save,
    /// Save the Bluetooth state; the result comes back on [`REPLY`] if `reply`.
    SaveBle { reply: bool },
    /// Set the contacts of our own address if given; the state comes back on
    /// [`ALLOW_REPLY`].
    Allow(Option<lxmf_service::Config>),
    /// Queue a text message; the result comes back on [`REPLY`].
    Send(Text),
    /// Status for the host; the answer comes back on [`INFO_REPLY`].
    Info,
    /// Transmit a packet from the host. `raw` and `session` (see `rnode`) as
    /// they were when it came: the host may be gone by now.
    HostData { packet: heapless::Vec<u8, { rnode::MTU }>, raw: bool, session: Option<u32> },
    /// The host asks if it can send a packet.
    Ready,
    /// Apply and save these settings (RNode host's CONF_SAVE / CONF_DELETE);
    /// nobody waits for a reply.
    HostSave(crate::settings::Settings),
    Reboot,
    Bootloader,
}

/// A text message to send (see `text.rs`).
pub(crate) type Text = heapless::String<{ crate::text::MAX_LEN }>;

pub(crate) static REQUESTS: Channel<CriticalSectionRawMutex, Request, 1> = Channel::new();
/// The node's answer to `Save` / `Send`: `Err` carries the reason.
pub(crate) static REPLY: Signal<CriticalSectionRawMutex, Result<(), &'static str>> = Signal::new();

pub(crate) static ALLOW_REPLY: Signal<CriticalSectionRawMutex, Result<lxmf_service::Report, &'static str>> = Signal::new();

/// INFO data from the node: the status record (`status.rs` layout), the
/// radio state (0 on, 1 off, 2 low battery, 3 failed, 4 on with `rxsleep`), radio errors since boot (u32
/// LE) and airtime used in the last hour, ms (u32 LE, what the duty-cycle
/// limit counts); the version string goes here when replying; then, in
/// transport or MeshCore mode, a 0 byte and [`ModeInfo`].
pub(crate) const INFO_LEN: usize = crate::status::LEN + 1 + 4 + 4;
/// Only for the modes that are on. Transport: id, number of paths and links
/// (u8 each), packets forwarded (u32 LE). MeshCore: public key (zeros: ours
/// can't be used there), packets forwarded (u32 LE).
pub(crate) const MODE_INFO_MAX: usize = (crate::rns::HASH_LEN + 1 + 1 + 4) + (32 + 4);
pub(crate) type ModeInfo = heapless::Vec<u8, MODE_INFO_MAX>;
pub(crate) static INFO_REPLY: Signal<CriticalSectionRawMutex, ([u8; INFO_LEN], ModeInfo)> =
    Signal::new();

/// KISS input from the host. One per link (serial port, Bluetooth connection).
pub struct Input {
    kiss: rnode::Decoder,
}

impl Default for Input {
    fn default() -> Self {
        Self::new()
    }
}

impl Input {
    /// For the board's console (USB serial).
    pub const fn new() -> Self {
        Self { kiss: rnode::Decoder::new(Link::Console) }
    }

    /// For a Bluetooth connection.
    pub(crate) const fn ble() -> Self {
        Self { kiss: rnode::Decoder::new(Link::Ble) }
    }

    /// Process received bytes. Anything outside KISS frames is ignored.
    pub async fn feed(&mut self, bytes: &[u8]) {
        for &c in bytes {
            match self.kiss.feed(c).await {
                HostAction::None => {}
                HostAction::Data(packet) => {
                    let (raw, session) = (rnode::raw(), rnode::session());
                    REQUESTS.send(Request::HostData { packet, raw, session }).await
                }
                HostAction::Ready => REQUESTS.send(Request::Ready).await,
                HostAction::Save(s) => REQUESTS.send(Request::HostSave(s)).await,
                HostAction::Reboot => restart(Request::Reboot).await,
                HostAction::Bootloader => restart(Request::Bootloader).await,
                HostAction::HwSave => {
                    REPLY.reset();
                    REQUESTS.send(Request::Save).await;
                    rnode::hw_reply(rnode::HW_SAVE, REPLY.wait().await).await;
                }
                HostAction::Ble { cmd, hw } => {
                    let mut r = Ok(());
                    if ble::command(cmd) {
                        REPLY.reset();
                        REQUESTS.send(Request::SaveBle { reply: true }).await;
                        r = REPLY.wait().await;
                    }
                    match r {
                        _ if !hw => {} // RNode's command has no reply
                        Ok(()) => rnode::hw_reply_data(rnode::HW_BLUETOOTH, &ble::status()).await,
                        Err(_) => rnode::hw_reply(rnode::HW_BLUETOOTH, r).await,
                    }
                }
                HostAction::HwAllow(config) => {
                    ALLOW_REPLY.reset();
                    REQUESTS.send(Request::Allow(config)).await;
                    match ALLOW_REPLY.wait().await {
                        Ok(report) => rnode::hw_reply_data(rnode::HW_ALLOW, &report).await,
                        Err(e) => rnode::hw_reply(rnode::HW_ALLOW, Err(e)).await,
                    }
                }
                HostAction::HwInfo => {
                    INFO_REPLY.reset();
                    REQUESTS.send(Request::Info).await;
                    let mut data: heapless::Vec<u8, { INFO_LEN + 16 + 1 + MODE_INFO_MAX }> = heapless::Vec::new();
                    let (info, modes) = INFO_REPLY.wait().await;
                    let _ = data.extend_from_slice(&info);
                    let _ = data.extend_from_slice(crate::VERSION.as_bytes());
                    if !modes.is_empty() {
                        let _ = data.push(0);
                        let _ = data.extend_from_slice(&modes);
                    }
                    rnode::hw_reply_data(rnode::HW_INFO, &data).await;
                }
                HostAction::HwSend(t) => {
                    REPLY.reset();
                    REQUESTS.send(Request::Send(t)).await;
                    rnode::hw_reply(rnode::HW_SEND, REPLY.wait().await).await;
                }
            }
        }
    }
}

/// Let the reply reach the host before the connection drops, then restart.
async fn restart(r: Request) {
    embassy_time::Timer::after_millis(200).await;
    REQUESTS.send(r).await;
}
