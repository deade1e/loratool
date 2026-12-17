//! The node: the main loop that owns the radio and the board and runs the
//! features on top of them.
//!
//! - always: listen and log every frame, decode status beacons heard
//! - `sniff on`: also hex dump every received payload
//! - `repeat on`: forward frames ([`crate::repeater`])
//! - `beacon <s>`: send our own status beacon ([`crate::beacon`])
//! - low-battery cutoff ([`crate::battery`])
//! - duty-cycle limit on everything we transmit ([`crate::dutycycle`])
//! - hardware requests from the shell: save settings, reboot, bootloader
//!
//! Radio cycle: listen -> (random back-off) -> CAD -> transmit -> listen ...
//! Everything we transmit, forwarded frames and our beacons, goes through
//! one queue and the same back-off + CAD.

use crate::battery::{self, Battery};
use crate::beacon::{self, Stats, Status};
use crate::board::Board;
use crate::config::*;
use crate::dutycycle::DutyCycle;
use crate::hash;
use crate::repeater::{Repeater, Verdict};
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
    rx_count: u32,
    tx_count: u32,
    /// Counters reported in status beacons.
    stats: Stats,
    repeater: Repeater,
    beacons: beacon::Schedule,
    battery: Battery,
    duty: DutyCycle,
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
            rx_count: 0,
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
        let repeat = s.repeat;
        self.rx_count += 1;
        self.stats.rx_ok += 1;
        let now = Instant::now();
        let h = hash(buf);
        let verdict = if self.battery.shutdown_pending {
            "DROP low-battery"
        } else {
            match self.repeater.on_frame(h, now, repeat, self.queue.is_full()) {
                Verdict::Duplicate => {
                    self.stats.dup += 1;
                    "DROP dup"
                }
                Verdict::Heard => "heard (repeat off)",
                Verdict::QueueFull => {
                    self.stats.queue_full += 1;
                    "DROP queue-full"
                }
                Verdict::Forward => {
                    let mut f = Frame { len: buf.len() as u8, hash: h, data: [0; 255] };
                    f.data[..buf.len()].copy_from_slice(buf);
                    let _ = self.queue.push_back(f);
                    "QUEUED"
                }
            }
        };
        info!(
            "RX #{} len={} rssi={} snr={} hash={:08x} {} (q={})",
            self.rx_count,
            buf.len(),
            rssi_q as f32 / 4.0,
            snr_q as f32 / 4.0,
            h,
            verdict,
            self.queue.len()
        );
        if s.sniff {
            for (i, chunk) in buf.chunks(16).enumerate() {
                info!("  {}", hexdump_line(i * 16, chunk));
            }
        }
        // Another node's status beacon or text message: show it decoded
        // (first copy only).
        if !verdict.starts_with("DROP") {
            if let Some(st) = Status::decode(buf) {
                info!("BEACON heard: {}", st);
            } else if let Some((id, msg)) = text::decode(buf) {
                info!("TEXT from {:08x}: {}", id, msg);
            }
        }
    }

    /// Build our own status beacon and queue it, so it goes through the same
    /// back-off + CAD as forwarded frames. The repeater remembers its hash so
    /// we don't forward it if another repeater echoes it back.
    async fn queue_beacon<B: Board>(&mut self, board: &mut B) {
        let now = Instant::now();
        self.beacons.sent(settings::get().beacon_interval_s, now);
        let st = Status {
            node_id: board.node_id(),
            uptime_s: now.as_secs() as u32,
            battery_mv: board.battery_mv().await,
            temp_quarter_c: board.temperature_quarter_c().await,
            reset: board.reset_info(),
            firmware: board.firmware_version(),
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

/// One line of a `hexdump -C`-style dump: offset, up to 16 bytes in hex,
/// then the printable ASCII characters (others shown as '.').
/// e.g. `0010  4c 52 42 00 02 00 a2 70  e3 3d 3e 00 00 00 a8 10  |LRB....p.=>.....|`
fn hexdump_line(offset: usize, chunk: &[u8]) -> heapless::String<80> {
    use core::fmt::Write;
    let mut line = heapless::String::new();
    let _ = write!(line, "{:04x} ", offset);
    for i in 0..16 {
        if i == 8 {
            let _ = line.push(' ');
        }
        match chunk.get(i) {
            Some(b) => {
                let _ = write!(line, " {:02x}", b);
            }
            None => {
                let _ = line.push_str("   ");
            }
        }
    }
    let _ = line.push_str("  |");
    for &b in chunk {
        let _ = line.push(if b.is_ascii_graphic() || b == b' ' { b as char } else { '.' });
    }
    let _ = line.push('|');
    line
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
    let mut deadline: Option<Instant> = (!node.queue.is_empty()).then(|| Instant::now() + node.rng.delay());
    // Set when the chip saw a preamble: a frame is arriving, don't transmit
    // over it. Cleared when it completes, fails, or the guard time runs out.
    let mut in_flight_until: Option<Instant> = None;

    loop {
        // Every wake-up of this loop (frame, timer, battery check at least
        // every BATT_CHECK_S) proves the main loop is alive.
        board.feed_watchdog();

        // Something queued (received, beacon, `send`): start the back-off.
        if deadline.is_none() && !node.queue.is_empty() {
            deadline = Some(Instant::now() + node.rng.delay());
        }

        // Next moment we may be allowed to transmit...
        let tx_wake = match (deadline, in_flight_until) {
            (Some(d), Some(f)) => Some(d.max(f)),
            (Some(d), None) => Some(d),
            (None, f) => f,
        };
        // ...or the next beacon or battery check, whichever comes first.
        let wake = [tx_wake, node.beacons.next(), node.battery.next_check()].into_iter().flatten().min();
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
                        node.rx_count += 1;
                        info!("RX #{} DROP crc-error", node.rx_count);
                    }
                    // Header corrupted: the chip couldn't even read the length.
                    Err(RadioError::HeaderError) => {
                        in_flight_until = None;
                        node.stats.header_err += 1;
                        info!("RX DROP header-error");
                    }
                    Err(e) => return Err(e),
                }
                // First frame queued: start the random back-off.
                if deadline.is_none() && !node.queue.is_empty() {
                    deadline = Some(Instant::now() + node.rng.delay());
                }
            }
            Either4::Second(()) => {
                // Beacon / battery check due (the radio keeps receiving meanwhile).
                if node.beacons.next().is_some_and(|b| Instant::now() >= b) {
                    node.queue_beacon(board).await;
                }
                if node.battery.next_check().is_some_and(|b| Instant::now() >= b) {
                    node.check_battery(board).await;
                }
                if deadline.is_none() && !node.queue.is_empty() {
                    deadline = Some(Instant::now() + node.rng.delay());
                }
                let now = Instant::now();
                if in_flight_until.is_some_and(|f| now >= f) {
                    // Preamble seen but frame never completed.
                    in_flight_until = None;
                }
                if in_flight_until.is_none() && deadline.is_some_and(|d| now >= d) {
                    return Ok(Listen::Done);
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
    let s = settings::get();
    info!("radio ON: {}", s);
    lora.set_lora_sync_word(s.sync_word_sx126x()).await?;
    // "Modulation params" = how bits become chirps (SF, BW, CR, frequency).
    // "Packet params" = frame layout (preamble, header mode, CRC, IQ).
    // 255 = max payload length we accept.
    let mdl = lora.create_modulation_params(s.spreading_factor(), s.bandwidth(), s.coding_rate(), s.frequency_hz)?;
    let rx_params = lora.create_rx_packet_params(s.rx_preamble, IMPLICIT_HEADER, 255, CRC_ON, IQ_INVERTED, &mdl)?;
    let mut tx_params = lora.create_tx_packet_params(s.tx_preamble, IMPLICIT_HEADER, CRC_ON, IQ_INVERTED, &mdl)?;
    let mut buf = [0u8; 255];
    node.beacons.apply(s.beacon_interval_s, Instant::now());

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
        lora.prepare_for_cad(&mdl).await?;
        lora.clear_irq_status().await?;
        if lora.cad(&mdl).await? {
            node.stats.cad_busy += 1;
            info!("CAD busy, backing off (q={})", node.queue.len());
            continue;
        }

        if let Some(f) = node.queue.pop_front() {
            let data = &f.data[..f.len as usize];
            // Duty cycle: drop the frame if sending it would exceed the
            // hourly airtime budget (computed airtime, not measured).
            let airtime_ms = s.airtime_us(f.len as u32, s.tx_preamble).div_ceil(1000);
            let now = Instant::now();
            if !node.duty.allows(now, airtime_ms, s.duty_percent) {
                node.stats.duty_drops += 1;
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
            let t0 = Instant::now();
            // Load payload into the chip's buffer, set power, then transmit
            // and wait for the "TX done" interrupt. The bytes are unchanged.
            lora.prepare_for_tx(&mdl, &mut tx_params, s.tx_power_dbm as i32, data).await?;
            lora.tx().await?;
            board.feed_watchdog();
            node.tx_count += 1;
            node.stats.tx += 1;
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

/// No network chosen yet (fresh board, or `clear`): keep the radio in
/// standby, so it neither listens nor transmits, until the shell completes
/// the settings. Reminds on the log every `WATCHDOG_FEED_S`.
async fn wait_for_settings<RK: RadioKind, DLY: DelayNs, B: Board>(lora: &mut LoRa<RK, DLY>, board: &mut B) {
    let _ = lora.enter_standby().await;
    loop {
        let s = settings::get();
        if s.is_complete() {
            return;
        }
        warn!(
            "radio OFF, not configured (missing: {}). Pick a network: 'preset' to list, 'preset <name>' or 'set ...', then 'save'",
            s.missing()
        );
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
    node.beacons.soon(settings::get().beacon_interval_s, now);
    Ok(())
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
    // The first beacon is scheduled by `session` from the current settings.
    node.battery.start(Instant::now());
    loop {
        if !settings::get().is_complete() {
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
    use super::hexdump_line;

    #[test]
    fn hexdump_format() {
        let full = hexdump_line(0x10, b"LRB\x00\x02\x00\xa2\x70\xe3\x3d\x3e\x00\x00\x00\xa8\x10");
        assert_eq!(full.as_str(), "0010  4c 52 42 00 02 00 a2 70  e3 3d 3e 00 00 00 a8 10  |LRB....p.=>.....|");
        let short = hexdump_line(0x20, b"hi");
        assert_eq!(short.as_str(), "0020  68 69                                             |hi|");
    }
}
