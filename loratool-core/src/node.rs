//! The node: the main loop that owns the radio and the board and runs the
//! features on top of them.
//!
//! - always: listen and log every frame as a machine-readable `FRAME` line
//!   (see `log_frame`); decoding protocols is a job for the client
//! - `repeat on`: forward frames ([`crate::repeater`])
//! - `beacon <s>`: send our own status beacon ([`crate::beacon`])
//! - low-battery cutoff ([`crate::battery`])
//! - duty-cycle limit on everything we transmit ([`crate::dutycycle`])
//! - RNode modem mode: a host on the console drives the radio
//!   ([`crate::rnode`]); repeating and beacons pause meanwhile
//! - hardware requests from the shell: save settings, reboot, bootloader
//!
//! Radio cycle: listen -> (random back-off) -> CAD -> transmit -> listen ...
//! Everything we transmit, forwarded frames and our beacons, goes through
//! one queue and the same back-off + CAD.

use crate::battery::{self, Battery};
use crate::beacon::{self, Stats, Status};
use crate::board::Board;
use crate::config::*;
use crate::csma::{self, NoiseFloor};
use crate::airtime::Airtime;
use crate::dutycycle::DutyCycle;
use crate::hash;
use crate::repeater::{Repeater, Verdict};
use crate::rnode::{self, Reassembler};
use crate::settings::{self, Settings};
use crate::shell::{self, Request};
use crate::text;
use embassy_futures::select::{Either, Either3, Either4, select, select3, select4};
use embassy_time::{Duration, Instant, Timer};
use heapless::Deque;
use log::{info, warn};
use lora_phy::mod_params::{ModulationParams, PacketParams, RadioError};
use lora_phy::mod_traits::{IrqState, RadioKind};
use lora_phy::{DelayNs, LoRa, RxMode};

/// While an RNode airtime lock holds the queue, re-check this often.
const AIRTIME_RECHECK_MS: u64 = 500;

/// One frame waiting to be transmitted. LoRa payloads are at most 255
/// bytes, so a fixed array avoids any allocation.
struct Frame {
    len: u8,
    hash: u32,
    data: [u8; 255],
}

/// Tiny xorshift32 PRNG, seeded once by the board (from a hardware RNG).
/// Only used for random back-off delays.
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

    /// Random wait before transmitting, so several nodes that heard the same
    /// frame don't all transmit at the same instant.
    fn delay(&mut self) -> Duration {
        let span = RANDOM_DELAY_MAX_MS - RANDOM_DELAY_MIN_MS + 1;
        Duration::from_millis(RANDOM_DELAY_MIN_MS + (self.next() as u64 % span))
    }
}

/// Node state that survives radio re-initialisations and settings changes.
struct Node {
    /// Frames to transmit: forwarded ones and our beacons.
    queue: Deque<Frame, QUEUE_LEN>,
    rng: Prng,
    tx_count: u32,
    /// Counters reported in status beacons.
    stats: Stats,
    repeater: Repeater,
    beacons: beacon::Schedule,
    battery: Battery,
    duty: DutyCycle,
    /// RNode airtime locks (frames wait while locked).
    airtime: Airtime,
    /// Received airtime, for the RNode channel-load statistics.
    rx_air: Airtime,
    /// RNode statistics: next report (None outside RNode mode), reports sent.
    next_stats: Option<Instant>,
    stats_sent: u32,
    /// Last valid RSSI sample (dBm) and the noise floor.
    rssi: i16,
    noise: NoiseFloor,
    /// CSMA access (`set access csma`): next channel sample (None with
    /// CAD access), state for the head-of-queue frame, contention band.
    next_sample: Option<Instant>,
    access: csma::Access,
    cw_band: u8,
    /// RNode mode: halves of split packets.
    rnode_rx: Reassembler,
}

/// Why the listen phase ended.
enum Listen {
    /// Time to run CAD and transmit, or to power down.
    Done,
    /// Settings changed: re-configure the radio.
    SettingsChanged,
}

impl Node {
    /// `seed` should come from a hardware RNG so that several nodes powered
    /// up together don't pick identical back-off delays.
    const fn new(seed: u32) -> Self {
        Self {
            queue: Deque::new(),
            rng: Prng(seed | 1), // xorshift must never be seeded with 0
            tx_count: 0,
            stats: Stats {
                rx_ok: 0,
                tx: 0,
                dup: 0,
                crc_err: 0,
                header_err: 0,
                queue_full: 0,
                cad_busy: 0,
                lowbatt_shutdowns: 0,
                lowbatt_s: 0,
                duty_drops: 0,
            },
            repeater: Repeater::new(),
            beacons: beacon::Schedule::new(),
            battery: Battery::new(),
            duty: DutyCycle::new(),
            airtime: Airtime::new(),
            rx_air: Airtime::new(),
            next_stats: None,
            stats_sent: 0,
            rssi: -128,
            noise: NoiseFloor::new(),
            next_sample: None,
            access: csma::Access::new(),
            cw_band: 1,
            rnode_rx: Reassembler::new(),
        }
    }

    /// Called for every frame that passed the radio's CRC check: log it,
    /// let the repeater decide, decode it if it's a status beacon.
    ///
    /// RSSI = received signal strength (dBm, closer to 0 is stronger).
    /// SNR = signal-to-noise ratio (dB). LoRa can decode below the noise floor,
    /// so negative SNR (down to about -10 dB at SF8) is normal for weak links.
    /// The chip reports both in quarter units, hence the `/ 4.0`.
    fn on_rx(&mut self, buf: &[u8], rssi_q: i16, snr_q: i16, s: &Settings) {
        self.stats.rx_ok += 1;
        let air_ms = s.airtime_us(buf.len() as u32, s.rx_preamble).div_ceil(1000);
        self.rx_air.record(Instant::now(), air_ms);
        if rnode::active() {
            rnode::count_rx();
            // Modem mode: whole packets to the host, nothing else.
            // Promiscuous: every frame as received.
            if rnode::promiscuous() {
                rnode::deliver(buf, rssi_q, snr_q);
            } else if let Some(packet) = self.rnode_rx.push(buf) {
                rnode::deliver(&packet, rssi_q, snr_q);
            }
            return;
        }
        let now = Instant::now();
        let h = hash(buf);
        let action = if self.battery.shutdown_pending {
            "low-battery"
        } else {
            match self.repeater.on_frame(h, now, s.repeat, self.queue.is_full()) {
                Verdict::Duplicate => {
                    self.stats.dup += 1;
                    "dup"
                }
                Verdict::Heard => "heard",
                Verdict::QueueFull => {
                    self.stats.queue_full += 1;
                    "queue-full"
                }
                Verdict::Forward => {
                    let mut f = Frame { len: buf.len() as u8, hash: h, data: [0; 255] };
                    f.data[..buf.len()].copy_from_slice(buf);
                    let _ = self.queue.push_back(f);
                    "queued"
                }
            }
        };
        log_frame(buf, rssi_q, snr_q, h, action);
    }

    /// Build our own status beacon and queue it, so it goes through the same
    /// back-off + CAD as forwarded frames. The repeater remembers its hash so
    /// we don't forward it if another repeater echoes it back.
    async fn queue_beacon<B: Board>(&mut self, board: &mut B) {
        let now = Instant::now();
        if rnode::active() {
            return; // the host owns the channel
        }
        self.beacons.sent(settings::get().beacon_interval_s, now);
        let st = Status {
            node_id: board.node_id(),
            uptime_s: now.as_secs() as u32,
            battery_mv: board.battery_mv().await,
            temp_quarter_c: board.temperature_quarter_c().await,
            reset: board.reset_info(),
            firmware: beacon::FIRMWARE,
            stats: self.stats,
        };
        if self.queue.is_full() {
            info!("BEACON skipped, queue full: {}", st);
            return;
        }
        let bytes = st.encode();
        let h = hash(&bytes);
        let mut f = Frame { len: beacon::LEN as u8, hash: h, data: [0; 255] };
        f.data[..beacon::LEN].copy_from_slice(&bytes);
        let _ = self.queue.push_back(f);
        self.repeater.remember(h, now);
        info!("BEACON queued: {}", st);
    }

    /// `send` from the shell: queue a text message like a beacon (same
    /// back-off, CAD and duty cycle), remembering its hash so an echo from a
    /// repeater isn't forwarded back.
    fn queue_text<B: Board>(&mut self, board: &mut B, msg: &str) -> Result<(), &'static str> {
        if self.battery.shutdown_pending {
            return Err("low battery: shutting down");
        }
        if self.queue.is_full() {
            return Err("transmit queue full, try again");
        }
        let (bytes, len) = text::encode(board.node_id(), msg).ok_or("message empty or too long")?;
        let h = hash(&bytes[..len]);
        let _ = self.queue.push_back(Frame { len: len as u8, hash: h, data: bytes });
        self.repeater.remember(h, Instant::now());
        info!("TEXT queued: {}", msg);
        Ok(())
    }

    /// Periodic battery check; on cutoff, count it (so the final beacon
    /// already reports it) and queue that final beacon.
    async fn check_battery<B: Board>(&mut self, board: &mut B) {
        if self.battery.check(board).await {
            warn!("battery cutoff: sending final beacon, then sleeping");
            self.stats.lowbatt_shutdowns += 1;
            self.queue_beacon(board).await;
        }
    }
}

/// One machine-readable line per received frame, for clients on the
/// console (decoding protocols is their job, not the board's):
///
/// `FRAME rssi=<dBm> snr=<dB> len=<bytes> hash=<fnv1a hex> action=<a> data=<hex>`
///
/// `action`: `queued` (will be repeated), `heard` (repeat off), `dup`
/// (seen recently), `queue-full`, `low-battery` (shutting down). RSSI and
/// SNR come in 0.25 steps. Frames that failed the CRC or header check are
/// `FRAME_ERR crc` / `FRAME_ERR header` (the chip doesn't hand over their
/// bytes). The log prefix `[seconds.millis]` is the board's uptime.
fn log_frame(buf: &[u8], rssi_q: i16, snr_q: i16, h: u32, action: &str) {
    use core::fmt::Write;
    let mut hex: heapless::String<510> = heapless::String::new();
    for b in buf {
        let _ = write!(hex, "{:02x}", b);
    }
    info!(
        "FRAME rssi={} snr={} len={} hash={:08x} action={} data={}",
        Quarter(rssi_q),
        Quarter(snr_q),
        buf.len(),
        h,
        action,
        hex
    );
}

/// A value in 0.25 units printed as a decimal without floats: -61 -> "-15.25".
struct Quarter(i16);

impl core::fmt::Display for Quarter {
    fn fmt(&self, f: &mut core::fmt::Formatter) -> core::fmt::Result {
        let sign = if self.0 < 0 { "-" } else { "" };
        let a = self.0.unsigned_abs();
        match a % 4 {
            0 => write!(f, "{}{}", sign, a / 4),
            r => write!(f, "{}{}.{}", sign, a / 4, ["", "25", "5", "75"][r as usize]),
        }
    }
}

/// Carry out a request from the shell. `node` is `None` while the radio is
/// off (unconfigured or low battery): then nothing can be transmitted.
fn serve<B: Board>(req: Request, board: &mut B, node: Option<&mut Node>) {
    match req {
        Request::Save => shell::REPLY.signal(board.save_settings(&settings::get()).map_err(|_| "saving failed")),
        Request::Send(t) => shell::REPLY.signal(match node {
            Some(n) => n.queue_text(board, &t),
            None => Err("radio is off (not configured, or low battery)"),
        }),
        // RNode mode: queue the packet as one or two RNode frames (both, or
        // none, so a half never goes out alone). Dropped while the radio is off.
        Request::HostData(p) => {
            if let Some(n) = node {
                let fr = rnode::frames(&p, n.rng.next() as u8, rnode::promiscuous());
                if QUEUE_LEN - n.queue.len() < fr.len() {
                    rnode::queue_full();
                    return;
                }
                for f in fr {
                    let mut data = [0u8; 255];
                    data[..f.len()].copy_from_slice(&f);
                    let _ = n.queue.push_back(Frame { len: f.len() as u8, hash: hash(&f), data });
                }
            }
        }
        Request::HostSave(s) => {
            let r = settings::set(s).and_then(|_| board.save_settings(&s).map_err(|_| "saving failed"));
            match r {
                Ok(()) => info!("settings saved (from host): {}", s),
                Err(e) => warn!("host save: {}", e),
            }
        }
        Request::Reboot => board.reboot(),
        Request::Bootloader => board.enter_bootloader(),
    }
}

/// Listen phase. Stays in receive mode until:
/// - at least one frame is queued, AND
/// - the random back-off has expired, AND
/// - no frame is currently being received
///
/// (or the low-battery shutdown is due, or the settings changed).
///
/// Every frame received meanwhile is handled, so back-to-back frames (e.g.
/// RNode splitting a large packet into two) are all queued in order.
///
/// How waiting works: the SX1262 raises its DIO1 pin when something happens
/// (preamble detected, frame done, CRC error...). We `select` between "DIO1
/// went high", "timer expired", "settings changed" and "shell request",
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
    // Continuous RX: the chip keeps listening after each frame instead of
    // returning to standby, so we never miss a frame between reads.
    lora.prepare_for_rx(RxMode::Continuous, mdl, rx_params).await?;
    lora.clear_irq_status().await?;
    lora.start_rx().await?;

    // When to stop listening and try to transmit (None = nothing queued).
    let mut deadline: Option<Instant> = (!s.csma && !node.queue.is_empty()).then(|| Instant::now() + node.rng.delay());
    // Set when the chip saw a preamble: a frame is arriving, don't transmit
    // over it. Cleared when it completes, fails, or the guard time runs out.
    let mut in_flight_until: Option<Instant> = None;

    loop {
        // Every wake-up of this loop (frame, timer, battery check at least
        // every BATT_CHECK_S) proves the main loop is alive.
        board.feed_watchdog();

        // Something queued (received, beacon, `send`): start the back-off.
        if !s.csma && deadline.is_none() && !node.queue.is_empty() {
            deadline = Some(Instant::now() + node.rng.delay());
        }

        // Next moment we may be allowed to transmit...
        let tx_wake = match (deadline, in_flight_until) {
            (Some(d), Some(f)) => Some(d.max(f)),
            (Some(d), None) => Some(d),
            (None, f) => f,
        };
        // ...or the next beacon or battery check, whichever comes first.
        let wake = [tx_wake, node.beacons.next(), node.battery.next_check(), node.next_stats, node.next_sample]
            .into_iter()
            .flatten()
            .min();
        let timer = async {
            match wake {
                Some(t) => Timer::at(t).await,
                None => core::future::pending().await,
            }
        };

        match select4(lora.wait_for_irq(), timer, settings::CHANGED.wait(), shell::REQUESTS.receive()).await {
            Either4::Third(()) => return Ok(Listen::SettingsChanged),
            Either4::Fourth(req) => serve(req, board, Some(node)),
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
                        info!("FRAME_ERR crc");
                    }
                    // Header corrupted: the chip couldn't even read the length.
                    Err(RadioError::HeaderError) => {
                        in_flight_until = None;
                        node.stats.header_err += 1;
                        info!("FRAME_ERR header");
                    }
                    Err(e) => return Err(e),
                }
                // First frame queued: start the random back-off.
                if !s.csma && deadline.is_none() && !node.queue.is_empty() {
                    deadline = Some(Instant::now() + node.rng.delay());
                }
            }
            Either4::Second(()) => {
                if node.next_sample.is_some_and(|t| Instant::now() >= t)
                    && csma_step(lora, node, &csma::timing(s), in_flight_until.is_some()).await?
                {
                    return Ok(Listen::Done);
                }
                if node.next_stats.is_some_and(|t| Instant::now() >= t) {
                    send_rnode_stats(lora, node, board, in_flight_until.is_some() || s.csma).await?;
                }
                // Beacon / battery check due (the radio keeps receiving meanwhile).
                if node.beacons.next().is_some_and(|b| Instant::now() >= b) {
                    node.queue_beacon(board).await;
                }
                if node.battery.next_check().is_some_and(|b| Instant::now() >= b) {
                    node.check_battery(board).await;
                }
                if !s.csma && deadline.is_none() && !node.queue.is_empty() {
                    deadline = Some(Instant::now() + node.rng.delay());
                }
                let now = Instant::now();
                if in_flight_until.is_some_and(|f| now >= f) {
                    // Preamble seen but frame never completed.
                    in_flight_until = None;
                }
                if in_flight_until.is_none() && deadline.is_some_and(|d| now >= d) {
                    // RNode airtime lock: hold the queue, check again shortly.
                    let (st, lt) = rnode::airtime_limits();
                    if node.airtime.locked(now, st, lt) {
                        deadline = Some(now + Duration::from_millis(AIRTIME_RECHECK_MS));
                    } else {
                        return Ok(Listen::Done);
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
/// listen -> CAD -> transmit. Returns `Ok` when the settings changed (the
/// caller starts a new session) or `Err` on a radio error (the caller
/// re-initialises the chip).
async fn session<RK: RadioKind, DLY: DelayNs, B: Board>(
    lora: &mut LoRa<RK, DLY>,
    node: &mut Node,
    board: &mut B,
) -> Result<(), RadioError> {
    // Snapshot of the settings for this session; a change ends it.
    let Some(s) = effective() else { return Ok(()) };
    info!("radio ON: {}", s);
    lora.set_lora_sync_word(s.sync_word_sx126x()).await?;
    // "Modulation params" = how bits become chirps (SF, BW, CR, frequency).
    // "Packet params" = frame layout (preamble, header mode, CRC, IQ).
    // 255 = max payload length we accept.
    let mdl = lora.create_modulation_params(s.spreading_factor(), s.bandwidth(), s.coding_rate(), s.frequency_hz)?;
    // Implicit header: every frame has the agreed length (see `Settings`).
    let implicit = s.implicit_len != 0;
    let max_len = if implicit { s.implicit_len } else { 255 };
    let rx_params = lora.create_rx_packet_params(s.rx_preamble, implicit, max_len, CRC_ON, IQ_INVERTED, &mdl)?;
    let mut tx_params = lora.create_tx_packet_params(s.tx_preamble, implicit, CRC_ON, IQ_INVERTED, &mdl)?;
    let mut buf = [0u8; 255];
    node.beacons.apply(s.beacon_interval_s, Instant::now());
    // RNode mode: report the radio timing now, channel statistics every second.
    node.next_stats = rnode::active().then(Instant::now);
    node.noise.reset();
    node.rssi = -128;
    node.next_sample = s.csma.then(Instant::now);
    node.access = csma::Access::new();
    if rnode::active() {
        rnode::send_phy_stats(&s);
        if s.csma {
            rnode::send_csma_stats(node.cw_band);
        }
    }

    loop {
        // Low-battery cutoff armed and the final beacon (and anything else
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

        // CAD = Channel Activity Detection: the SX1262 listens for a few
        // symbols and reports whether it sees LoRa chirps. Plain RSSI
        // ("is there energy?") is useless for LoRa, which works below the
        // noise floor. If busy, go back to listening with a fresh random delay.
        // (With CSMA access, listen already made sure the channel is free.)
        if !s.csma {
            lora.prepare_for_cad(&mdl).await?;
            lora.clear_irq_status().await?;
            if lora.cad(&mdl).await? {
                node.stats.cad_busy += 1;
                info!("CAD busy, backing off (q={})", node.queue.len());
                continue;
            }
        }

        // One frame per access; CSMA at low bitrates sends the whole queue
        // (RNode `flush_queue`).
        let burst = if s.csma && csma::timing(&s).flush { node.queue.len() } else { 1 };
        for _ in 0..burst {
            let Some(f) = node.queue.pop_front() else { break };
            let data = &f.data[..f.len as usize];
            // Duty cycle: drop the frame if sending it would exceed the
            // hourly airtime budget (computed airtime, not measured).
            let airtime_ms = s.airtime_us(f.len as u32, s.tx_preamble).div_ceil(1000);
            let now = Instant::now();
            if !node.duty.allows(now, airtime_ms, s.duty_percent) {
                node.stats.duty_drops += 1;
                if rnode::active() {
                    rnode::tx_ready();
                }
                warn!(
                    "DROP duty-cycle: len={} hash={:08x} needs {}ms, used {}ms of {}ms this hour (q={})",
                    f.len,
                    f.hash,
                    airtime_ms,
                    node.duty.used_ms(now),
                    DutyCycle::budget_ms(s.duty_percent),
                    node.queue.len()
                );
                continue;
            }
            node.duty.record(now, airtime_ms);
            node.airtime.record(now, airtime_ms);
            let t0 = Instant::now();
            // Load payload into the chip's buffer, set power, then transmit
            // and wait for the "TX done" interrupt. The bytes are unchanged.
            lora.prepare_for_tx(&mdl, &mut tx_params, s.tx_power_dbm as i32, data).await?;
            lora.tx().await?;
            board.feed_watchdog();
            node.tx_count += 1;
            node.stats.tx += 1;
            if rnode::active() {
                rnode::count_tx();
                rnode::tx_ready();
            }
            info!(
                "TX #{} len={} hash={:08x} {}ms (q={}) airtime this hour {}.{}s",
                node.tx_count,
                f.len,
                f.hash,
                t0.elapsed().as_millis(),
                node.queue.len(),
                node.duty.used_ms(Instant::now()) / 1000,
                node.duty.used_ms(Instant::now()) % 1000 / 100
            );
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

/// CSMA access, every `csma::SAMPLE_MS`: sample the channel and advance the
/// access state of the head-of-queue frame. True = transmit now.
async fn csma_step<RK: RadioKind, DLY: DelayNs>(
    lora: &mut LoRa<RK, DLY>,
    node: &mut Node,
    t: &csma::Timing,
    receiving: bool,
) -> Result<bool, RadioError> {
    let now = Instant::now();
    node.next_sample = Some(now + Duration::from_millis(csma::SAMPLE_MS));
    // Busy while a frame arrives (RNode: "carrier detected") or with interference.
    let busy = receiving || sample_rssi(lora, node, now).await?;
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
/// RNode_Firmware. With CAD access one RSSI sample per second feeds the
/// noise floor (CSMA samples every 10 ms anyway); the channel load is the
/// airtime of decoded frames (ours and received ones).
async fn send_rnode_stats<RK: RadioKind, DLY: DelayNs, B: Board>(
    lora: &mut LoRa<RK, DLY>,
    node: &mut Node,
    board: &mut B,
    skip_sample: bool,
) -> Result<(), RadioError> {
    let now = Instant::now();
    node.next_stats = Some(now + Duration::from_secs(1));
    node.stats_sent = node.stats_sent.wrapping_add(1);
    if !skip_sample {
        sample_rssi(lora, node, now).await?;
    }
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
    Ok(())
}

/// No network chosen yet (fresh board, or `clear`): keep the radio in
/// standby, so it neither listens nor transmits, until the shell completes
/// the settings. Reminds on the log every `WATCHDOG_FEED_S`.
async fn wait_for_settings<RK: RadioKind, DLY: DelayNs, B: Board>(lora: &mut LoRa<RK, DLY>, board: &mut B) {
    let _ = lora.enter_standby().await;
    loop {
        if effective().is_some() {
            return;
        }
        let s = settings::get();
        // In RNode mode the host turns the radio on; the console is binary.
        if !rnode::active() {
            warn!(
            "radio OFF, not configured (missing: {}). Pick a network: 'preset' to list, 'preset <name>' or 'set ...', then 'save'",
                s.missing()
            );
        }
        board.feed_watchdog();
        let wait = Timer::after_secs(WATCHDOG_FEED_S);
        if let Either3::Third(req) = select3(settings::CHANGED.wait(), wait, shell::REQUESTS.receive()).await {
            serve(req, board, None);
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
    board.enter_low_power().await;
    loop {
        // Wait in chunks so the watchdog is fed; still serve the shell.
        for _ in 0..BATT_SLEEP_CHECK_S.div_ceil(WATCHDOG_FEED_S) {
            if let Either::Second(req) = select(Timer::after_secs(WATCHDOG_FEED_S), shell::REQUESTS.receive()).await {
                serve(req, board, None);
            }
            board.feed_watchdog();
        }
        let mv = board.battery_mv().await;
        if battery::recovered(mv) {
            info!("battery recovered ({:?} mV), resuming", mv);
            break;
        }
        info!("still low: {:?} mV", mv);
    }
    board.exit_low_power().await;
    node.stats.lowbatt_s = node.stats.lowbatt_s.saturating_add(slept_since.elapsed().as_secs() as u32);
    lora.init().await?;
    let now = Instant::now();
    node.battery.start(now);
    // Announce we're back soon, like after a boot.
    node.beacons.soon(effective().map_or(0, |s| s.beacon_interval_s), now);
    Ok(())
}

/// The radio settings in force: the host's in RNode mode, otherwise the
/// saved/shell ones. `None` = the radio must stay off.
fn effective() -> Option<Settings> {
    if rnode::active() {
        rnode::radio_settings()
    } else {
        Some(settings::get()).filter(|s| s.is_complete())
    }
}

/// Entry point for board crates: runs the node forever. Takes an
/// already-initialised radio and the board, which the node owns from now on.
///
/// Generic over the radio: `RK` is the lora-phy chip driver (SX1262, SX1276,
/// LR1110...), `DLY` the delay provider. Any board that can build a
/// `lora_phy::LoRa` can use this unchanged.
///
/// `seed` should come from a hardware RNG (random back-off delays).
///
/// On a radio error it logs, re-initialises the chip and resumes; the queue,
/// dedup table and counters survive. Settings changed from the shell are
/// applied without a reboot.
pub async fn run<RK: RadioKind, DLY: DelayNs, B: Board>(lora: &mut LoRa<RK, DLY>, board: &mut B, seed: u32) -> ! {
    let mut node = Node::new(seed);
    // rnodeconf shows the node id as the device serial number.
    rnode::set_serial(board.node_id());
    // The first beacon is scheduled by `session` from the current settings.
    node.battery.start(Instant::now());
    loop {
        if effective().is_none() {
            wait_for_settings(lora, board).await;
            continue;
        }
        if let Err(e) = session(lora, &mut node, board).await {
            warn!("radio error: {:?}, re-init", e);
            Timer::after_millis(500).await;
            if let Err(e) = lora.init().await {
                warn!("re-init failed: {:?}", e);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::Quarter;
    extern crate std;
    use std::format;

    #[test]
    fn quarter_units() {
        assert_eq!(format!("{}", Quarter(-61)), "-15.25");
        assert_eq!(format!("{}", Quarter(47)), "11.75");
        assert_eq!(format!("{}", Quarter(-2)), "-0.5");
        assert_eq!(format!("{}", Quarter(0)), "0");
    }
}
