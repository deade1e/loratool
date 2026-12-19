//! Console input from the host, transport-independent. The board's console
//! code (USB serial, UART, ...) feeds every received byte to
//! [`Input::feed`]. There is no text shell: the console only accepts KISS
//! frames (see `rnode.rs`), and the first one switches it from text logs to
//! KISS. Settings are changed with `tools/loratool.py`, which uses KISS
//! SetHardware commands.
//!
//! Commands that need the hardware (save to flash, send, reboot, bootloader)
//! are sent as [`Request`]s to the node, which owns the board; settings
//! changes go through `settings::set`, which the node also watches.

use crate::rnode::{self, FEND, HostAction};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;

/// Actions the host asks the node to carry out (it owns the board and radio).
#[derive(Clone, PartialEq, Eq, Debug)]
pub(crate) enum Request {
    /// Save `settings::get()`; the result comes back on [`REPLY`].
    Save,
    /// Queue a text message; the result comes back on [`REPLY`].
    Send(Text),
    /// Transmit a packet from the host.
    HostData(heapless::Vec<u8, { rnode::MTU }>),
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

/// KISS input from the host. One per console (e.g. per serial port).
pub struct Input {
    kiss: rnode::Decoder,
}

impl Default for Input {
    fn default() -> Self {
        Self::new()
    }
}

impl Input {
    pub const fn new() -> Self {
        Self { kiss: rnode::Decoder::new() }
    }

    /// Process received bytes. Anything before the first KISS frame byte is
    /// ignored; from then on bytes go to the KISS decoder.
    pub async fn feed(&mut self, bytes: &[u8]) {
        for &c in bytes {
            if c != FEND && !rnode::active() {
                continue;
            }
            match self.kiss.feed(c).await {
                HostAction::None => {}
                HostAction::Data(v) => REQUESTS.send(Request::HostData(v)).await,
                HostAction::Save(s) => REQUESTS.send(Request::HostSave(s)).await,
                HostAction::Reboot => restart(Request::Reboot).await,
                HostAction::Bootloader => restart(Request::Bootloader).await,
                HostAction::HwSave => {
                    REPLY.reset();
                    REQUESTS.send(Request::Save).await;
                    rnode::hw_reply(rnode::HW_SAVE, REPLY.wait().await).await;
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
