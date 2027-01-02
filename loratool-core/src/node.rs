//! The node: the main loop that owns the radio and the board and runs the
//! features on top of them.
//!
//! - always: listen (counters in [`crate::status::Stats`]); a KISS host on
//!   the console gets the received frames ([`crate::rnode`])
//! - `repeat on`: forward frames ([`crate::repeater`])
//! - `transport on`: Reticulum transport node ([`crate::rns::transport`])
//! - `meshcore on`: MeshCore repeater ([`crate::meshcore`]), with or without
//!   transport
//! - `announce on`: announce our own Reticulum address, answer its messages
//!   ([`crate::rns::lxmf_service`]), with or without transport
//! - low-battery cutoff ([`crate::battery`])
//! - duty-cycle limit on everything we transmit ([`crate::airtime`])
//! - RNode modem mode: a host on the console drives the radio
//!   ([`crate::rnode`]); all of the above pauses meanwhile
//! - hardware requests from the host: save settings, send text, reboot, bootloader
//!
//! Radio cycle: listen -> channel free for a random time -> transmit ...
//! Everything we transmit, forwarded frames and our own, goes through
//! one queue and the same channel access ([`crate::csma`]).

use crate::battery::{self, Battery};
use crate::status::{self, Stats, Status};
use crate::board::Board;
use crate::config::*;
use crate::csma::{self, NoiseFloor};
use crate::airtime::Airtime;
use crate::hash;
use crate::meshcore::Meshcore;
use crate::repeater::{Repeater, Verdict};
use crate::rnode::{self, Reassembler};
use crate::rns::identity::{Identity, SECRET_LEN};
use crate::rns::lxmf_service::{NAME_MAX, LxmfService, STATUS_MAX};
use crate::rns::transport::Transport;
use crate::settings::{self, Settings};
use crate::storage;
use crate::host::{self, Request};
use crate::text;
use core::fmt::Write;
use embassy_futures::select::{Either, Either3, Either4, select, select3, select4};
use embassy_time::{Delay, Duration, Instant, Timer, with_timeout};
use heapless::Deque;
use log::{info, warn};
use lora_phy::mod_params::{ModulationParams, PacketParams, RadioError};
use lora_phy::mod_traits::{IrqState, RadioKind};
use lora_phy::mod_params::DutyCycleParams;
use lora_phy::{DelayNs, LoRa, RxMode};
use static_cell::ConstStaticCell;

/// One frame waiting to be transmitted. LoRa payloads are at most 255
/// bytes, so a fixed array avoids any allocation.
struct Frame {
    /// The RNode host session it belongs to; `None` = ours, or from a plain
    /// KISS program.
    session: Option<u32>,
    len: u8,
    data: [u8; 255],
}

/// Tiny xorshift32 PRNG, seeded once by the board (from a hardware RNG).
/// Only used for random delays.
struct Prng(u32);

impl Prng {
    fn next(&mut self) -> u32 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.0 = x;
        x
    }
}

/// Node state that survives radio re-initialisations and settings changes.
/// Made by [`Node::start`], then used by [`Node::start_radio`].
///
/// The board and the radio are passed in rather than kept here. The board so
/// that `Node` stays a plain type, which tests can make without a fake board;
/// the radio because it's built again after every failed start.
pub struct Node {
    /// Frames to transmit: forwarded ones and our own.
    queue: Deque<Frame, QUEUE_LEN>,
    rng: Prng,
    stats: Stats,
    /// Radio errors that forced a re-init since boot (reported by INFO).
    radio_errors: u32,
    repeater: Repeater,
    battery: Battery,
    /// Sent airtime, for the duty cycle and the RNode airtime locks.
    airtime: Airtime,
    /// Received airtime, for the RNode channel-load statistics.
    rx_air: Airtime,
    /// RNode statistics: next report (None outside RNode mode), reports sent.
    next_stats: Option<Instant>,
    stats_sent: u32,
    /// Last valid RSSI sample (dBm) and the noise floor.
    rssi: i16,
    noise: NoiseFloor,
    /// Channel access: next channel sample, state for the head-of-queue
    /// frame, contention band.
    next_sample: Instant,
    access: csma::Access,
    cw_band: u8,
    /// RNode and transport mode: halves of split packets.
    rnode_rx: Reassembler,
    transport: &'static mut Transport,
    meshcore: &'static mut Meshcore,
}

// Large, so they're statics rather than part of `Node`, which is built on the
// stack.
static TRANSPORT: ConstStaticCell<Transport> = ConstStaticCell::new(Transport::new());
static MESHCORE: ConstStaticCell<Meshcore> = ConstStaticCell::new(Meshcore::new());

/// Why the listen phase ended.
enum Listen {
    /// Time to transmit, or to power down.
    Done,
    /// Settings changed: re-configure the radio.
    SettingsChanged,
}

impl Node {
    /// `seed` should come from a hardware RNG so that several nodes powered
    /// up together don't pick identical delays.
    const fn new(seed: u32, transport: &'static mut Transport, meshcore: &'static mut Meshcore) -> Self {
        Self {
            queue: Deque::new(),
            rng: Prng(seed | 1), // xorshift must never be seeded with 0
            stats: Stats {
                rx_ok: 0,
                tx: 0,
                dup: 0,
                crc_err: 0,
                header_err: 0,
                queue_full: 0,
                lowbatt_shutdowns: 0,
                lowbatt_s: 0,
                duty_drops: 0,
            },
            repeater: Repeater::new(),
            battery: Battery::new(),
            airtime: Airtime::new(),
            rx_air: Airtime::new(),
            next_stats: None,
            stats_sent: 0,
            radio_errors: 0,
            rssi: -128,
            noise: NoiseFloor::new(),
            next_sample: Instant::from_ticks(0),
            access: csma::Access::new(),
            cw_band: 1,
            rnode_rx: Reassembler::new(),
            transport,
            meshcore,
        }
    }

    /// Get ready, before starting the radio. Only once. `seed` should come
    /// from a hardware RNG (random delays), `identity` from
    /// [`storage::load_or_make_identity`]; without one there's no transport
    /// or MeshCore mode and no address of our own.
    pub fn start<B: Board>(board: &mut B, seed: u32, identity: Option<[u8; SECRET_LEN]>) -> Self {
        let (transport, meshcore) = (TRANSPORT.take(), MESHCORE.take());
        if let Some(secret) = identity {
            meshcore.set_identity(Identity::from_secret(&secret));
            let identity = Identity::from_secret(&secret);
            transport.set_id(*identity.hash());
            transport.set_lxmf(LxmfService::new(identity, storage::load_contacts(board.storage()).unwrap_or_default()));
        }
        // rnodeconf shows the node id as the device serial number.
        rnode::set_serial(board.node_id());
        Self::new(seed, transport, meshcore)
    }

    /// Start the radio and run the node on it, forever. Returns only if the
    /// radio doesn't start, when it's time to try again with a new `chip`
    /// (the lora-phy driver; any will do).
    pub async fn start_radio<RK: RadioKind, B: Board>(&mut self, chip: RK, board: &mut B) {
        // Reset the chip, start the TCXO, calibrate, set the sync word.
        let start = LoRa::with_syncword(chip, settings::get().sync_word, Delay);
        let error = match with_timeout(Duration::from_secs(RADIO_START_S), start).await {
            Ok(Ok(mut lora)) => run(&mut lora, board, self).await,
            Ok(Err(e)) => Some(e),
            Err(_) => None,
        };
        self.radio_failed(board, error).await;
    }

    /// The radio doesn't start (`None`: it never got ready): serve the host
    /// for `RADIO_RETRY_S`, then it's time to try again.
    async fn radio_failed<B: Board>(&mut self, board: &mut B, error: Option<RadioError>) {
        match error {
            Some(e) => warn!("radio doesn't start: {:?}, trying again in {} s", e, RADIO_RETRY_S),
            None => warn!("radio doesn't start: always busy, trying again in {} s", RADIO_RETRY_S),
        }
        self.radio_errors = self.radio_errors.saturating_add(1);
        let retry = Instant::now() + Duration::from_secs(RADIO_RETRY_S);
        board.feed_watchdog();
        while let Either::Second(req) = select(Timer::at(retry), host::REQUESTS.receive()).await {
            serve(req, board, self, Radio::Failed).await;
        }
        check_host(board);
    }

    /// We may queue packets of our own now: one can take two frames.
    fn can_queue(&self) -> bool {
        !rnode::active() && !self.battery.shutdown_pending && QUEUE_LEN - self.queue.len() >= 2
    }

    /// Queue what our own address and transport mode want to send by now.
    async fn run_reticulum<B: Board>(&mut self, board: &mut B, s: &Settings) {
        if self.can_queue() && self.transport.next_lxmf().is_some_and(|t| Instant::now() >= t) {
            let record = self.status(board).await;
            let (name, text) = (own_name(&record), own_status(&record, self.transport.forwarded()));
            let random = self.rng.next();
            if let Some(p) = self.transport.poll_lxmf(Instant::now(), random, &name, &record.announce_info(), &text) {
                self.queue_packet(&p, false, None);
            }
        }
        while s.transport && self.can_queue() {
            let airtime = |len| rnode::airtime_ms(s, len);
            let Some(p) = self.transport.poll(Instant::now(), airtime) else { return };
            self.queue_packet(&p, false, None);
        }
    }

    /// Queue what the MeshCore repeater wants to send by now.
    async fn run_meshcore<B: Board>(&mut self, board: &mut B) {
        if self.can_queue() && self.meshcore.advert_due(Instant::now()) {
            let name = own_name(&self.status(board).await);
            let now = Instant::now();
            self.meshcore.advert(now, self.transport.lxmf().and_then(|l| l.time(now)), &name);
        }
        while self.can_queue() {
            let Some(f) = self.meshcore.poll(Instant::now()) else { return };
            self.queue_frame(&f, None);
        }
    }

    /// Drop queued frames meant for other radio settings: an RNode host's once
    /// it left or turned the radio off, and ours once an RNode host has set its own.
    /// `session`: the current one.
    fn drop_stale(&mut self, session: Option<u32>) {
        for _ in 0..self.queue.len() {
            if let Some(f) = self.queue.pop_front()
                && f.session == session
            {
                let _ = self.queue.push_back(f);
            }
        }
    }

    /// Tell the RNode host it can send, if a packet (up to two frames) fits.
    /// If not, this runs again after each frame sent.
    fn say_ready(&self) {
        if QUEUE_LEN - self.queue.len() >= 2 {
            rnode::tx_ready();
        }
    }

    /// Queue a packet as one or two RNode frames (both, or none, so a half
    /// never goes out alone).
    fn queue_packet(&mut self, packet: &[u8], raw: bool, session: Option<u32>) {
        let frames = rnode::frames(packet, self.rng.next() as u8, raw);
        if QUEUE_LEN - self.queue.len() < frames.len() {
            return;
        }
        for f in frames {
            self.queue_frame(&f, session);
        }
    }

    /// Queue one frame as is, if there's room.
    fn queue_frame(&mut self, f: &[u8], session: Option<u32>) {
        let mut data = [0u8; 255];
        data[..f.len()].copy_from_slice(f);
        let _ = self.queue.push_back(Frame { session, len: f.len() as u8, data });
        // Ours: don't repeat it when another repeater echoes it back.
        if session.is_none() {
            self.repeater.remember(hash(f), Instant::now());
        }
    }

    /// Called for every frame that passed the radio's CRC check: log it,
    /// let the repeater decide.
    ///
    /// RSSI = received signal strength (dBm, closer to 0 is stronger).
    /// SNR = signal-to-noise ratio (dB). LoRa can decode below the noise floor,
    /// so negative SNR (down to about -10 dB at SF8) is normal for weak links.
    /// The chip reports both in quarter units, hence the `/ 4.0`.
    fn on_rx(&mut self, buf: &[u8], rssi_q: i16, snr_q: i16, s: &Settings) {
        self.stats.rx_ok += 1;
        let air_ms = s.airtime_us(buf.len() as u32, s.tx_preamble()).div_ceil(1000);
        self.rx_air.record(Instant::now(), air_ms);
        if rnode::active() {
            rnode::count_rx();
            // RNode host: whole packets to the host, nothing else.
            // Promiscuous or plain KISS: every frame as received.
            if rnode::raw() {
                rnode::deliver(buf, rssi_q, snr_q);
            } else if let Some(packet) = self.rnode_rx.push(buf) {
                rnode::deliver(&packet, rssi_q, snr_q);
            }
            return;
        }
        let now = Instant::now();
        let h = hash(buf);
        // Shutting down for low battery: nothing more to forward.
        if self.battery.shutdown_pending {
            return;
        }
        if s.meshcore {
            let random = self.rng.next();
            let airtime = |len| s.airtime_us(len as u32, s.tx_preamble()).div_ceil(1000);
            if !self.meshcore.on_frame(buf, snr_q, now, random, airtime) {
                self.stats.queue_full += 1;
            }
        }
        // With MeshCore around, skip what can't be from an RNode: taken for
        // half of a split packet it would spoil a real one.
        let reticulum = !s.meshcore || rnode::is_frame(buf);
        // Without transport it only handles our own address.
        if reticulum && let Some(packet) = self.rnode_rx.push(buf) {
            let random = self.rng.next();
            let airtime = |len| rnode::airtime_ms(s, len);
            if let Some(out) = self.transport.on_packet(&packet, now, random, airtime) {
                if QUEUE_LEN - self.queue.len() < 2 {
                    self.stats.queue_full += 1;
                }
                self.queue_packet(&out, false, None);
            }
        }
        match self.repeater.on_frame(h, now, s.repeat, self.queue.is_full()) {
            Verdict::Duplicate => self.stats.dup += 1,
            Verdict::Heard => {}
            Verdict::QueueFull => self.stats.queue_full += 1,
            Verdict::Forward => {
                let mut f = Frame { session: None, len: buf.len() as u8, data: [0; 255] };
                f.data[..buf.len()].copy_from_slice(buf);
                let _ = self.queue.push_back(f);
            }
        }
    }

    /// For the host (INFO), our announces and the answer to "status".
    async fn status<B: Board>(&self, board: &mut B) -> Status {
        Status {
            node_id: board.node_id(),
            uptime_s: Instant::now().as_secs() as u32,
            battery_mv: board.battery_mv().await,
            temp_quarter_c: board.temperature_quarter_c().await,
            reset: board.reset_info(),
            firmware: status::FIRMWARE,
            stats: self.stats,
        }
    }

    /// `send` from the host tool: queue a text message (same channel
    /// access and duty cycle as the rest), remembering its hash so an echo
    /// from a repeater isn't forwarded back.
    fn queue_text<B: Board>(&mut self, board: &mut B, msg: &str) -> Result<(), &'static str> {
        if self.battery.shutdown_pending {
            return Err("low battery: shutting down");
        }
        if self.queue.is_full() {
            return Err("transmit queue full, try again");
        }
        let (bytes, len) = text::encode(board.node_id(), msg).ok_or("message empty or too long")?;
        let h = hash(&bytes[..len]);
        let _ = self.queue.push_back(Frame { session: None, len: len as u8, data: bytes });
        self.repeater.remember(h, Instant::now());
        Ok(())
    }

    /// Periodic battery check; on cutoff, count it, so our last announce
    /// already says it, and queue that one.
    async fn check_battery<B: Board>(&mut self, board: &mut B) {
        if self.battery.check(board).await {
            warn!("battery cutoff: last announce, then sleeping");
            self.stats.lowbatt_shutdowns += 1;
            if rnode::active() {
                return; // the host owns the channel
            }
            let record = self.status(board).await;
            let random = self.rng.next();
            let name = own_name(&record);
            if let Some(p) = self.transport.announce_now(Instant::now(), random, &name, &record.announce_info()) {
                self.queue_packet(&p, false, None);
            }
        }
    }
}

/// The name our own address announces: node id, battery, days up.
fn own_name(r: &Status) -> heapless::String<NAME_MAX> {
    let mut name = heapless::String::new();
    // Can't fail: NAME_MAX fits the longest one.
    let _ = write!(name, "loratool {:08x}", r.node_id);
    if let Some(mv) = battery::plausible_mv(r.battery_mv) {
        let _ = write!(name, " {}.{:02}V", mv / 1000, mv % 1000 / 10);
    }
    let _ = write!(name, " up {}d", r.uptime_s / 86400);
    name
}

/// The answer to a contact's "status".
fn own_status(r: &Status, forwarded: u32) -> heapless::String<STATUS_MAX> {
    let mut text = heapless::String::new();
    // STATUS_MAX is enough up to 100 million of each counter, many years.
    let _ = match battery::plausible_mv(r.battery_mv) {
        Some(mv) => write!(text, "battery {}.{:02} V", mv / 1000, mv % 1000 / 10),
        None => write!(text, "battery unknown"),
    };
    if let Some(t) = r.temp_quarter_c {
        let _ = write!(text, ", {} °C", t / 4);
    }
    let (min, s) = (r.uptime_s / 60, &r.stats);
    let _ = write!(text, "\nup {}d {}h {}m", min / 1440, min / 60 % 24, min % 60);
    let _ = write!(text, "\nreset: {}, {} by watchdog", r.reset.reason.name(), r.reset.watchdog_resets);
    let _ = write!(text, "\nreceived {}, sent {}, forwarded {forwarded}", s.rx_ok, s.tx);
    let _ = write!(text, "\nbad: CRC {}, header {}, duplicate {}", s.crc_err, s.header_err, s.dup);
    let _ = write!(text, "\ndropped: queue {}, duty {}", s.queue_full, s.duty_drops);
    let _ = write!(text, "\nlow battery {}, off {} s", s.lowbatt_shutdowns, s.lowbatt_s);
    text
}

/// Radio state in INFO when it's on with `rxsleep` in use.
const INFO_SLEEPING: u8 = 4;

/// What the radio is doing, for [`serve`] and INFO.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Radio {
    On = 0,
    /// Not configured (or the RNode host turned it off).
    Off = 1,
    LowBattery = 2,
    /// Doesn't start: tried again every `RADIO_RETRY_S`.
    Failed = 3,
}

/// Carry out a request from the host. Nothing can be transmitted unless the
/// radio is on.
async fn serve<B: Board>(req: Request, board: &mut B, n: &mut Node, radio: Radio) {
    let on = radio == Radio::On;
    match req {
        Request::Save => {
            host::REPLY.signal(storage::save_settings(board.storage(), &settings::get()).await.map_err(|_| "saving failed"))
        }
        Request::SaveBle { reply } => {
            let r = storage::save_bluetooth(board.storage()).await.map_err(|_| "saving failed");
            if reply {
                host::REPLY.signal(r);
            }
        }
        Request::Allow(config) => {
            let r = match (config, n.transport.lxmf()) {
                (_, None) => Err("no Reticulum identity"),
                (Some(c), Some(lxmf)) if !c.contacts.is_empty() && !lxmf.stamp_valid(&c.stamp) => Err("bad stamp"),
                (Some(c), _) if storage::save_contacts(board.storage(), &c).await.is_err() => Err("saving failed"),
                (Some(c), _) => {
                    n.transport.set_contacts(c, Instant::now());
                    Ok(())
                }
                (None, _) => Ok(()),
            };
            let now = Instant::now();
            host::ALLOW_REPLY.signal(r.map(|()| n.transport.lxmf().map(|o| o.report(now)).unwrap_or_default()));
        }
        Request::Send(t) => host::REPLY.signal(match on {
            true => n.queue_text(board, &t),
            false => Err("radio is off (see info)"),
        }),
        // Status record + radio state + radio errors + airtime this hour
        // (see `host::INFO_REPLY`).
        Request::Info => {
            let mut b = [0u8; host::INFO_LEN];
            b[..status::LEN].copy_from_slice(&n.status(board).await.encode());
            // The host's session itself keeps the radio awake: say what
            // happens outside it.
            let sleeps = on && settings::get().rx_sleep_us(board.radio_wake_us()).is_some();
            b[status::LEN] = if sleeps { INFO_SLEEPING } else { radio as u8 };
            b[status::LEN + 1..status::LEN + 5].copy_from_slice(&n.radio_errors.to_le_bytes());
            b[status::LEN + 5..].copy_from_slice(&(n.airtime.used_ms(Instant::now()) as u32).to_le_bytes());
            // `MODE_INFO_MAX` fits both.
            let mut modes = host::ModeInfo::new();
            if settings::get().transport {
                let _ = modes.extend_from_slice(n.transport.id().unwrap_or(&[0; 16]));
                let _ = modes.extend_from_slice(&[n.transport.path_count() as u8, n.transport.link_count() as u8]);
                let _ = modes.extend_from_slice(&n.transport.forwarded().to_le_bytes());
            }
            if settings::get().meshcore {
                let _ = modes.extend_from_slice(n.meshcore.key().unwrap_or(&[0; 32]));
                let _ = modes.extend_from_slice(&n.meshcore.forwarded().to_le_bytes());
            }
            host::INFO_REPLY.signal((b, modes));
        }
        // RNode mode. Dropped while the radio is off.
        Request::HostData { packet, raw, session } => {
            if on && session == rnode::session() {
                // Queue full: the packet is dropped. Deliberately no RNode
                // `CMD_ERROR` "queue full" frame: the official firmware never
                // sends it, and Reticulum treats unknown errors as a hardware
                // failure and drops the interface.
                n.queue_packet(&packet, raw, session);
            }
        }
        Request::Ready => n.say_ready(),
        // Nobody to tell: the host doesn't wait for an answer, and logs are
        // muted in RNode mode.
        Request::HostSave(s) => {
            if settings::set(s).is_ok() {
                let _ = storage::save_settings(board.storage(), &s).await;
            }
        }
        Request::Reboot => board.reboot(),
        Request::Bootloader => board.enter_bootloader(),
    }
}

/// Listen phase. Stays in receive mode until:
/// - at least one frame is queued, AND
/// - the channel has been free long enough (see [`crate::csma`])
///
/// (or the low-battery shutdown is due, or the settings changed).
///
/// Every frame received meanwhile is handled, so back-to-back frames (e.g.
/// RNode splitting a large packet into two) are all queued in order.
///
/// How waiting works: the SX1262 raises its DIO1 pin when something happens
/// (preamble detected, frame done, CRC error...). We `select` between "DIO1
/// went high", "timer expired", "settings changed" and "host request",
/// whichever comes first. Waiting on the pin is safe to cancel; the lora-phy
/// calls that talk to the chip are not, so those only run outside the `select`.
#[allow(clippy::too_many_arguments)]
async fn listen<RK: RadioKind, DLY: DelayNs, B: Board>(
    lora: &mut LoRa<RK, DLY>,
    node: &mut Node,
    board: &mut B,
    s: &Settings,
    mdl: &ModulationParams,
    rx_params: &PacketParams,
    buf: &mut [u8; 255],
) -> Result<Listen, RadioError> {
    // `rxsleep`: while idle the chip listens and sleeps in turn by itself.
    // Units of 15.625 us.
    let sleeping = s.rx_sleep_us(board.radio_wake_us()).map(|(listen, sleep)| {
        RxMode::DutyCycle(DutyCycleParams { rx_time: listen * 8 / 125, sleep_time: sleep * 8 / 125 })
    });
    // What the chip is doing. None: to be started (again).
    let mut mode: Option<RxMode> = None;

    // Set when the chip saw a preamble: a frame is arriving, don't transmit
    // over it. Cleared when it completes, fails, or the guard time runs out.
    let mut in_flight_until: Option<Instant> = None;

    loop {
        // Every wake-up of this loop (frame, timer, battery check at least
        // every BATT_CHECK_S) proves the main loop is alive.
        board.feed_watchdog();
        check_host(board);
        node.run_reticulum(board, s).await;
        if s.meshcore {
            node.run_meshcore(board).await;
        }

        // Something queued (received, ours, `send`): back to sampling the
        // channel quickly.
        if !node.queue.is_empty() {
            node.next_sample = node.next_sample.min(Instant::now() + Duration::from_millis(csma::SAMPLE_MS));
        }

        // Continuous RX: the chip keeps listening after each frame instead of
        // returning to standby, so we never miss a frame between reads. With
        // `rxsleep` only while something is queued or the noise floor is due.
        // Never changed while a frame arrives.
        if in_flight_until.is_none() {
            let now = Instant::now();
            let measuring = node.next_sample <= now + Duration::from_millis(50);
            let want = sleeping.filter(|_| node.queue.is_empty() && !measuring).unwrap_or(RxMode::Continuous);
            if mode != Some(want) {
                lora.prepare_for_rx(want, mdl, rx_params).await?;
                lora.clear_irq_status().await?;
                lora.start_rx().await?;
                mode = Some(want);
                if sleeping.is_some() {
                    let ms = if want == RxMode::Continuous { csma::SETTLE_MS } else { csma::SLEEP_SAMPLE_MS };
                    node.next_sample = now + Duration::from_millis(ms);
                }
            }
        }
        let asleep = mode.is_some() && mode == sleeping;

        // Wake up for the next channel sample, battery check, announce,
        // transport or MeshCore packet, or when a frame should have arrived by now.
        let transport = if s.transport && node.can_queue() { node.transport.next() } else { None };
        let lxmf = if node.can_queue() { node.transport.next_lxmf() } else { None };
        let meshcore = if s.meshcore && node.can_queue() { node.meshcore.next() } else { None };
        let wake = [lxmf, in_flight_until, node.battery.next_check(), node.next_stats, Some(node.next_sample), transport, meshcore]
            .into_iter()
            .flatten()
            .min();
        let timer = async {
            match wake {
                Some(t) => Timer::at(t).await,
                None => core::future::pending().await,
            }
        };

        match select4(lora.wait_for_irq(), timer, settings::CHANGED.wait(), host::REQUESTS.receive()).await {
            Either4::Third(()) => return Ok(Listen::SettingsChanged),
            Either4::Fourth(req) => serve(req, board, node, Radio::On).await,
            Either4::First(r) => {
                r?;
                // Read which interrupt flags are set, then clear them so DIO1
                // goes low again (otherwise the next wait returns immediately).
                let state = lora.process_irq_event().await;
                lora.clear_irq_status().await?;
                match state {
                    // A full frame arrived with a valid CRC.
                    Ok(Some(IrqState::Done)) => {
                        in_flight_until = None;
                        let (len, st) = lora.get_rx_result(rx_params, buf).await?;
                        node.on_rx(&buf[..len as usize], st.rssi.quarter_dbm(), st.snr.quarter_db(), s);
                    }
                    // Preamble or header seen: a frame is on its way.
                    Ok(Some(IrqState::PreambleReceived)) => {
                        if in_flight_until.is_none() {
                            in_flight_until = Some(Instant::now() + Duration::from_millis(s.rx_guard_ms()));
                        }
                    }
                    Ok(_) => {}
                    // Frame received but payload corrupted: drop it.
                    Err(RadioError::CrcError) => {
                        in_flight_until = None;
                        node.stats.crc_err += 1;
                    }
                    // Header corrupted: the chip couldn't even read the length.
                    Err(RadioError::HeaderError) => {
                        in_flight_until = None;
                        node.stats.header_err += 1;
                    }
                    Err(e) => return Err(e),
                }
                // With `rxsleep` the chip stops after a frame.
                if asleep && in_flight_until.is_none() {
                    mode = None;
                }
            }
            Either4::Second(()) => {
                let sample = Instant::now() >= node.next_sample;
                if sample && asleep {
                    // Can't measure now: see above.
                    node.next_sample = Instant::now() + Duration::from_millis(csma::SAMPLE_MS);
                } else if sample
                    && csma_step(lora, node, &csma::timing(s), in_flight_until.is_some()).await?
                {
                    return Ok(Listen::Done);
                }
                if node.next_stats.is_some_and(|t| Instant::now() >= t) {
                    send_rnode_stats(node, board).await;
                }
                // Battery check due (the radio keeps receiving meanwhile).
                if node.battery.next_check().is_some_and(|b| Instant::now() >= b) {
                    node.check_battery(board).await;
                    // Start it again now and then, in case it got stuck.
                    if asleep {
                        mode = None;
                    }
                }
                if in_flight_until.is_some_and(|f| Instant::now() >= f) {
                    // Preamble seen but frame never completed.
                    in_flight_until = None;
                    // The chip stays awake after a preamble.
                    if asleep {
                        mode = None;
                    }
                }
                // Cutoff armed and everything sent: power down.
                if node.battery.shutdown_pending && node.queue.is_empty() && in_flight_until.is_none() {
                    return Ok(Listen::Done);
                }
            }
        }
    }
}

/// One radio session with fixed settings: configure the radio, then cycle
/// listen -> transmit. Returns `Ok` when the settings changed (the
/// caller starts a new session) or `Err` on a radio error (the caller
/// re-initialises the chip).
async fn session<RK: RadioKind, DLY: DelayNs, B: Board>(
    lora: &mut LoRa<RK, DLY>,
    node: &mut Node,
    board: &mut B,
) -> Result<(), RadioError> {
    // Snapshot of the settings for this session; a change ends it.
    let Some(s) = effective() else { return Ok(()) };
    node.drop_stale(rnode::session());
    lora.set_lora_sync_word(s.sync_word_sx126x()).await?;
    // "Modulation params" = how bits become chirps (SF, BW, CR, frequency).
    // "Packet params" = frame layout (preamble, header mode, CRC, IQ).
    // 255 = max payload length we accept.
    let mdl = lora.create_modulation_params(s.spreading_factor(), s.bandwidth(), s.coding_rate(), s.frequency_hz)?;
    // Implicit header: every frame has the agreed length (see `Settings`).
    let implicit = s.implicit_len != 0;
    let max_len = if implicit { s.implicit_len } else { 255 };
    let rx_params = lora.create_rx_packet_params(s.rx_preamble(), implicit, max_len, CRC_ON, IQ_INVERTED, &mdl)?;
    let mut tx_params = lora.create_tx_packet_params(s.tx_preamble(), implicit, CRC_ON, IQ_INVERTED, &mdl)?;
    let mut buf = [0u8; 255];
    // An RNode host's settings are only for the radio.
    if !rnode::active() {
        node.transport.set_routing(s.transport);
        node.meshcore.set_on(s.meshcore, Instant::now());
        node.transport.set_announce(s.announce, Instant::now());
    }
    // RNode mode: report the radio timing now, channel statistics every second.
    node.next_stats = rnode::active().then(Instant::now);
    node.noise.reset();
    node.rssi = -128;
    node.next_sample = Instant::now();
    node.access = csma::Access::new();
    if rnode::active() {
        rnode::send_phy_stats(&s);
        rnode::send_csma_stats(node.cw_band);
    }

    loop {
        // Low-battery cutoff armed and the last announce (and anything else
        // queued) has been sent: power down until the battery recovers.
        if node.battery.shutdown_pending && node.queue.is_empty() {
            low_power(lora, node, board).await?;
        }

        if let Listen::SettingsChanged = listen(lora, node, board, &s, &mdl, &rx_params, &mut buf).await? {
            return Ok(());
        }
        if node.queue.is_empty() {
            continue; // listen ended only to power down (see top of loop)
        }

        // One frame per access; at low bitrates the whole queue (RNode
        // `flush_queue`).
        let burst = if csma::timing(&s).flush { node.queue.len() } else { 1 };
        for _ in 0..burst {
            let Some(f) = node.queue.pop_front() else { break };
            let data = &f.data[..f.len as usize];
            // Duty cycle: drop the frame if sending it would exceed the
            // hourly airtime budget (computed airtime, not measured).
            let airtime_ms = s.airtime_us(f.len as u32, s.tx_preamble()).div_ceil(1000);
            let now = Instant::now();
            if !node.airtime.allows(now, airtime_ms, s.duty_percent) {
                node.stats.duty_drops += 1;
                if rnode::active() {
                    node.say_ready();
                }
                continue;
            }
            node.airtime.record(now, airtime_ms);
            // Load payload into the chip's buffer, set power, then transmit
            // and wait for the "TX done" interrupt. The bytes are unchanged.
            board.feed_watchdog(); // full time for a slow frame (`MAX_FRAME_S`)
            lora.prepare_for_tx(&mdl, &mut tx_params, s.tx_power_dbm as i32, data).await?;
            lora.tx().await?;
            board.feed_watchdog();
            node.stats.tx += 1;
            if rnode::active() {
                rnode::count_tx();
                node.say_ready();
            }
        }
    }
}

/// Read the RSSI into `node.rssi` and the noise floor. Only call it while
/// no frame is arriving (the RSSI would be that frame, not the channel).
/// Returns whether the sample is interference.
async fn sample_rssi<RK: RadioKind, DLY: DelayNs>(
    lora: &mut LoRa<RK, DLY>,
    node: &mut Node,
    now: Instant,
) -> Result<bool, RadioError> {
    let rssi = lora.get_rssi().await?;
    // -128 dBm (the register's floor) = no valid reading yet, e.g. right
    // after the radio started.
    if rssi <= -128 {
        return Ok(false);
    }
    node.rssi = rssi;
    let interference = node.noise.is_interference(rssi);
    node.noise.sample(rssi, now);
    Ok(interference)
}

/// Channel access, at every `next_sample`: sample the channel and advance the
/// access state of the head-of-queue frame. True = transmit now.
async fn csma_step<RK: RadioKind, DLY: DelayNs>(
    lora: &mut LoRa<RK, DLY>,
    node: &mut Node,
    t: &csma::Timing,
    receiving: bool,
) -> Result<bool, RadioError> {
    let now = Instant::now();
    // Busy while a frame arrives (RNode: "carrier detected") or with interference.
    let busy = receiving || sample_rssi(lora, node, now).await?;
    let next = node.noise.next_sample_ms(!node.queue.is_empty(), busy);
    node.next_sample = now + Duration::from_millis(next);
    // Contention band follows our airtime, also while nothing is queued.
    let band = csma::band(node.airtime.short_term(now));
    if band != node.cw_band {
        node.cw_band = band;
        if rnode::active() {
            rnode::send_csma_stats(band);
        }
    }
    let (st, lt) = rnode::airtime_limits();
    if node.queue.is_empty() || node.airtime.locked(now, st, lt) {
        return Ok(false);
    }
    let random = node.rng.next();
    Ok(node.access.step(now, !busy, t, band, random))
}

/// RNode mode, every second: channel statistics (airtime, channel load,
/// RSSI, noise floor); every 5 s also battery and temperature, like
/// RNode_Firmware. The channel load is the airtime of decoded frames (ours
/// and received ones).
async fn send_rnode_stats<B: Board>(node: &mut Node, board: &mut B) {
    let now = Instant::now();
    node.next_stats = Some(now + Duration::from_secs(1));
    node.stats_sent = node.stats_sent.wrapping_add(1);
    let nf = node.noise.get().unwrap_or(node.rssi);
    let pct = |v: u64| v.min(10_000) as u16;
    let (ats, atl) = (node.airtime.short_term(now), node.airtime.long_term(now));
    rnode::send_channel_stats(&rnode::ChannelStats {
        airtime_short: pct(ats),
        airtime_long: pct(atl),
        load_short: pct(ats + node.rx_air.short_term(now)),
        load_long: pct(atl + node.rx_air.long_term(now)),
        rssi: node.rssi,
        noise_floor: nf,
        interference: node.noise.is_interference(node.rssi).then_some(node.rssi),
    });
    if node.stats_sent.is_multiple_of(5) {
        rnode::send_battery(battery::plausible_mv(board.battery_mv().await), board.usb_powered());
        rnode::send_temperature(board.temperature_quarter_c().await);
    }
}

/// No network chosen yet (fresh board, or `clear`): keep the radio in
/// standby, so it neither listens nor transmits, until the host completes
/// the settings. Reminds on the log every `WATCHDOG_FEED_S`.
async fn wait_for_settings<RK: RadioKind, DLY: DelayNs, B: Board>(
    lora: &mut LoRa<RK, DLY>,
    node: &mut Node,
    board: &mut B,
) {
    let _ = lora.enter_standby().await;
    loop {
        check_host(board);
        node.drop_stale(rnode::session());
        if effective().is_some() {
            return;
        }
        board.feed_watchdog();
        let wait = Timer::after_secs(WATCHDOG_FEED_S);
        if let Either3::Third(req) = select3(settings::CHANGED.wait(), wait, host::REQUESTS.receive()).await {
            serve(req, board, node, Radio::Off).await;
        }
    }
}

/// Low-battery mode: radio asleep, board in low-power idle, waking every
/// `BATT_SLEEP_CHECK_S` to measure. Returns once the battery is back above
/// `BATT_RESUME_MV`, with the radio re-initialised.
async fn low_power<RK: RadioKind, DLY: DelayNs, B: Board>(
    lora: &mut LoRa<RK, DLY>,
    node: &mut Node,
    board: &mut B,
) -> Result<(), RadioError> {
    warn!(
        "LOW BATTERY: radio off, checking every {} s, resuming at {} mV",
        BATT_SLEEP_CHECK_S, BATT_RESUME_MV
    );
    // Cold sleep: lowest radio current (well under 1 uA); needs a full
    // re-init afterwards, which `lora.init()` below does.
    let slept_since = Instant::now();
    lora.sleep(false).await?;
    crate::ble::suspend(true);
    loop {
        // Wait in chunks so the watchdog is fed; still serve the host.
        for _ in 0..BATT_SLEEP_CHECK_S.div_ceil(WATCHDOG_FEED_S) {
            if let Either::Second(req) = select(Timer::after_secs(WATCHDOG_FEED_S), host::REQUESTS.receive()).await {
                serve(req, board, node, Radio::LowBattery).await;
            }
            check_host(board);
            board.feed_watchdog();
        }
        let mv = board.battery_mv().await;
        if battery::recovered(mv, board.usb_powered()) {
            info!("battery recovered ({:?} mV) or on USB, resuming", mv);
            break;
        }
        info!("still low: {:?} mV", mv);
    }
    crate::ble::suspend(false);
    node.stats.lowbatt_s = node.stats.lowbatt_s.saturating_add(slept_since.elapsed().as_secs() as u32);
    lora.init().await?;
    let now = Instant::now();
    node.battery.start(now);
    // Announce we're back soon, like after a boot.
    node.transport.plan_announce(now + Duration::from_secs(ANNOUNCE_FIRST_S));
    Ok(())
}

/// Is the console's host gone without telling? Then back to normal operation
/// (repeating, transport, announces). Called at least every minute.
fn check_host<B: Board>(board: &B) {
    // Without USB power there's nobody on the console.
    if board.usb_powered() == Some(false) {
        rnode::host_disconnected();
    }
    rnode::leave_if_idle(Instant::now());
}

/// The radio settings in force: the host's in RNode mode, otherwise the
/// saved/host ones. `None` = the radio must stay off.
fn effective() -> Option<Settings> {
    if rnode::active() {
        rnode::radio_settings()
    } else {
        Some(settings::get()).filter(|s| s.is_complete())
    }
}

/// Runs the node forever on a started radio.
///
/// On a radio error it logs, re-initialises the chip and resumes; the queue,
/// dedup table and counters survive. Settings changed from the host are
/// applied without a reboot.
async fn run<RK: RadioKind, DLY: DelayNs, B: Board>(lora: &mut LoRa<RK, DLY>, board: &mut B, node: &mut Node) -> ! {
    node.battery.start(Instant::now());
    loop {
        if effective().is_none() {
            wait_for_settings(lora, node, board).await;
            continue;
        }
        if let Err(e) = session(lora, node, board).await {
            warn!("radio error: {:?}, re-init", e);
            node.radio_errors = node.radio_errors.saturating_add(1);
            Timer::after_millis(500).await;
            if let Err(e) = lora.init().await {
                node.radio_failed(board, Some(e)).await;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn record(node_id: u32, battery_mv: Option<u16>, uptime_s: u32, n: u32) -> Status {
        let reset = status::ResetInfo { reason: status::ResetReason::Unknown, watchdog_resets: n as u16 };
        let stats = Stats {
            rx_ok: n,
            tx: n,
            dup: n,
            crc_err: n,
            header_err: n,
            queue_full: n,
            lowbatt_shutdowns: n,
            lowbatt_s: n,
            duty_drops: n,
        };
        Status { firmware: [0, 4, 0], node_id, uptime_s, battery_mv, temp_quarter_c: Some(-160), reset, stats }
    }

    #[test]
    fn own_texts() {
        let r = record(0x12ab, Some(3909), 9999 * 86400, 0);
        assert_eq!(own_name(&r).as_str(), "loratool 000012ab 3.90V up 9999d");
        assert_eq!(own_name(&record(1, None, 0, 0)).as_str(), "loratool 00000001 up 0d");
        assert_eq!(
            own_status(&Status { temp_quarter_c: None, ..record(1, None, 93_784, 0) }, 5).as_str(),
            "battery unknown\nup 1d 2h 3m\nreset: unknown, 0 by watchdog\nreceived 0, sent 0, forwarded 5\n\
             bad: CRC 0, header 0, duplicate 0\ndropped: queue 0, duty 0\nlow battery 0, off 0 s"
        );
        // The longest one isn't cut short.
        let r = record(1, Some(u16::MAX), u32::MAX, 99_999_999);
        let text = own_status(&r, 99_999_999);
        assert!(text.starts_with("battery 65.53 V, -40 °C\nup 49710d 6h 28m\n") && text.ends_with("off 99999999 s"));
    }

    #[test]
    fn stale_frames_are_dropped() {
        static T: ConstStaticCell<Transport> = ConstStaticCell::new(Transport::new());
        static M: ConstStaticCell<Meshcore> = ConstStaticCell::new(Meshcore::new());
        let mut n = Node::new(1, T.take(), M.take());
        for (byte, session) in [(1, None), (2, Some(7)), (3, None), (4, Some(8))] {
            n.queue_packet(&[byte], true, session);
        }
        // No RNode host here: only our own frames stay, in order.
        n.drop_stale(None);
        let left: heapless::Vec<u8, 4> = n.queue.iter().map(|f| f.data[0]).collect();
        assert_eq!(left.as_slice(), &[1, 3]);
    }
}
