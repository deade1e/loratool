//! The repeater state machine: listen -> back-off -> CAD -> transmit.

use crate::Board;
use crate::beacon::{self, Stats, Status};
use crate::config::*;
use crate::settings::{self, Settings};
use embassy_futures::select::{Either, Either3, select, select3};
use embassy_time::{Duration, Instant, Timer};
use heapless::Deque;
use log::{info, warn};
use lora_phy::mod_params::{ModulationParams, PacketParams, RadioError};
use lora_phy::mod_traits::{IrqState, RadioKind};
use lora_phy::{DelayNs, LoRa, RxMode};

/// One queued LoRa frame. LoRa payloads are at most 255 bytes, so a fixed
/// array avoids any allocation.
struct Frame {
    len: u8,
    hash: u32,
    data: [u8; 255],
}

/// FNV-1a 32-bit hash of the whole payload. Only used to recognise frames we
/// already forwarded; not security-relevant, so a tiny fast hash is enough.
pub(crate) fn hash(data: &[u8]) -> u32 {
    let mut h: u32 = 0x811c_9dc5;
    for b in data {
        h ^= *b as u32;
        h = h.wrapping_mul(0x0100_0193);
    }
    h
}

/// Fixed-size table of recently seen frame hashes with a timestamp each.
/// 64 entries, linear scan: trivially fast at LoRa data rates.
struct Dedup {
    entries: [(u32, Instant); DEDUP_ENTRIES],
    used: [bool; DEDUP_ENTRIES],
}

impl Dedup {
    const fn new() -> Self {
        Self { entries: [(0, Instant::from_ticks(0)); DEDUP_ENTRIES], used: [false; DEDUP_ENTRIES] }
    }

    /// Expire old entries, then report whether `h` is still in the table.
    fn seen(&mut self, h: u32, now: Instant) -> bool {
        let expiry = Duration::from_millis(DEDUP_EXPIRY_MS);
        for i in 0..DEDUP_ENTRIES {
            if self.used[i] && now.duration_since(self.entries[i].1) >= expiry {
                self.used[i] = false;
            }
        }
        (0..DEDUP_ENTRIES).any(|i| self.used[i] && self.entries[i].0 == h)
    }

    fn insert(&mut self, h: u32, now: Instant) {
        // Free slot, else evict the oldest.
        let idx = (0..DEDUP_ENTRIES).find(|&i| !self.used[i]).unwrap_or_else(|| {
            (0..DEDUP_ENTRIES).min_by_key(|&i| self.entries[i].1).unwrap_or(0)
        });
        self.entries[idx] = (h, now);
        self.used[idx] = true;
    }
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
    fn delay(&mut self) -> Duration {
        let span = RANDOM_DELAY_MAX_MS - RANDOM_DELAY_MIN_MS + 1;
        Duration::from_millis(RANDOM_DELAY_MIN_MS + (self.next() as u64 % span))
    }
}

/// Repeater state that survives radio re-initialisations.
pub struct Repeater {
    queue: Deque<Frame, QUEUE_LEN>,
    dedup: Dedup,
    rng: Prng,
    rx_count: u32,
    tx_count: u32,
    /// Counters reported in status beacons.
    stats: Stats,
    /// When the next local status beacon is due (None = beacons disabled).
    next_beacon: Option<Instant>,
    /// When the battery is next measured.
    next_batt_check: Option<Instant>,
    /// Consecutive readings below the cutoff.
    low_batt_readings: u8,
    /// Battery cutoff decided: stop accepting frames, send what's queued
    /// (including a final beacon), then go to low-power mode.
    shutdown_pending: bool,
}

impl Repeater {
    /// Called for every frame that passed the radio's CRC check. With
    /// `repeat` off the frame is only logged (and its hash remembered, so
    /// echoes still show as duplicates); nothing is queued for transmission.
    ///
    /// RSSI = received signal strength (dBm, closer to 0 is stronger).
    /// SNR = signal-to-noise ratio (dB). LoRa can decode below the noise floor,
    /// so negative SNR (down to about -10 dB at SF8) is normal for weak links.
    /// The chip reports both in quarter units, hence the `/ 4.0`.
    fn on_rx(&mut self, buf: &[u8], rssi_q: i16, snr_q: i16, repeat: bool) {
        self.rx_count += 1;
        let now = Instant::now();
        let h = hash(buf);
        let rssi = rssi_q as f32 / 4.0;
        let snr = snr_q as f32 / 4.0;
        self.stats.rx_ok += 1;
        let verdict = if self.shutdown_pending {
            "DROP low-battery"
        } else if self.dedup.seen(h, now) {
            self.stats.dup += 1;
            "DROP dup"
        } else if !repeat {
            self.dedup.insert(h, now);
            "heard (repeat off)"
        } else if self.queue.is_full() {
            self.stats.queue_full += 1;
            "DROP queue-full"
        } else {
            let mut f = Frame { len: buf.len() as u8, hash: h, data: [0; 255] };
            f.data[..buf.len()].copy_from_slice(buf);
            let _ = self.queue.push_back(f);
            self.dedup.insert(h, now);
            "QUEUED"
        };
        info!(
            "RX #{} len={} rssi={} snr={} hash={:08x} {} (q={})",
            self.rx_count,
            buf.len(),
            rssi,
            snr,
            h,
            verdict,
            self.queue.len()
        );
        // Another node's status beacon: show it decoded (first copy only).
        // The frame itself was handled above like any other.
        if (verdict == "QUEUED" || !repeat)
            && !verdict.starts_with("DROP")
            && let Some(st) = Status::decode(buf)
        {
            info!("BEACON heard: {}", st);
        }
    }

    /// Periodic battery measurement. After enough consecutive low readings,
    /// arm the shutdown and queue a final beacon so the remote monitor sees
    /// why this node is about to go quiet.
    async fn check_battery<B: Board>(&mut self, board: &mut B) {
        self.next_batt_check = Some(Instant::now() + Duration::from_secs(BATT_CHECK_S));
        let Some(mv) = plausible_mv(board.battery_mv().await) else {
            self.low_batt_readings = 0;
            return;
        };
        if mv < BATT_CUTOFF_MV {
            self.low_batt_readings = self.low_batt_readings.saturating_add(1);
            warn!("battery low: {} mV ({}/{})", mv, self.low_batt_readings, BATT_CUTOFF_READINGS);
        } else {
            self.low_batt_readings = 0;
        }
        if self.low_batt_readings >= BATT_CUTOFF_READINGS && !self.shutdown_pending {
            warn!("battery cutoff: sending final beacon, then sleeping");
            self.shutdown_pending = true;
            // Counted now so the final beacon already reports it.
            self.stats.lowbatt_shutdowns += 1;
            self.queue_beacon(board).await;
        }
    }

    /// Build our own status beacon and queue it like a received frame, so it
    /// goes through the same back-off + CAD before transmission. Its hash goes
    /// in the dedup table so we don't re-forward it if another repeater echoes it.
    async fn queue_beacon<B: Board>(&mut self, board: &mut B) {
        let now = Instant::now();
        self.next_beacon = match settings::get().beacon_interval_s {
            0 => None,
            s => Some(now + Duration::from_secs(s as u64)),
        };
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
        self.dedup.insert(h, now);
        info!("BEACON queued: {}", st);
    }
}

/// Listen phase. Stays in receive mode until:
/// - at least one frame is queued, AND
/// - the random back-off has expired, AND
/// - no frame is currently being received.
///
/// Every frame received meanwhile is handled, so back-to-back frames (e.g.
/// RNode splitting a large packet into two) are all queued in order.
///
/// How waiting works: the SX1262 raises its DIO1 pin when something happens
/// (preamble detected, frame done, CRC error...). We `select` between "DIO1
/// went high", "timer expired" and "settings changed from the shell",
/// whichever comes first. Waiting on the pin is safe to cancel; the lora-phy
/// calls that talk to the chip are not, so those only run outside the `select`.
///
/// Returns `Ok(true)` if the settings changed (the caller re-configures the
/// radio), `Ok(false)` when it's time to transmit or power down.
async fn rx_phase<RK: RadioKind, DLY: DelayNs, B: Board>(
    lora: &mut LoRa<RK, DLY>,
    rep: &mut Repeater,
    board: &mut B,
    s: &Settings,
    mdl: &ModulationParams,
    rx_params: &PacketParams,
    buf: &mut [u8; 255],
) -> Result<bool, RadioError> {
    // Continuous RX: the chip keeps listening after each frame instead of
    // returning to standby, so we never miss a frame between reads.
    lora.prepare_for_rx(RxMode::Continuous, mdl, rx_params).await?;
    lora.clear_irq_status().await?;
    lora.start_rx().await?;

    // When to stop listening and try to transmit (None = nothing queued).
    let mut deadline: Option<Instant> = (!rep.queue.is_empty()).then(|| Instant::now() + rep.rng.delay());
    // Set when the chip saw a preamble: a frame is arriving, don't transmit
    // over it. Cleared when it completes, fails, or the guard time runs out.
    let mut in_flight_until: Option<Instant> = None;

    loop {
        // Every wake-up of this loop (frame, timer, battery check at least
        // every BATT_CHECK_S) proves the radio loop is alive.
        board.feed_watchdog();

        // Next moment we may be allowed to transmit...
        let tx_wake = match (deadline, in_flight_until) {
            (Some(d), Some(f)) => Some(d.max(f)),
            (Some(d), None) => Some(d),
            (None, f) => f,
        };
        // ...or the next beacon or battery check, whichever comes first.
        let wake = [tx_wake, rep.next_beacon, rep.next_batt_check].into_iter().flatten().min();
        let timer = async {
            match wake {
                Some(t) => Timer::at(t).await,
                None => core::future::pending().await,
            }
        };

        match select3(lora.wait_for_irq(), timer, settings::CHANGED.wait()).await {
            Either3::Third(()) => return Ok(true),
            Either3::First(r) => {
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
                        rep.on_rx(&buf[..len as usize], st.rssi.quarter_dbm(), st.snr.quarter_db(), s.repeat);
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
                        rep.stats.crc_err += 1;
                        rep.rx_count += 1;
                        info!("RX #{} DROP crc-error", rep.rx_count);
                    }
                    // Header corrupted: the chip couldn't even read the length.
                    Err(RadioError::HeaderError) => {
                        in_flight_until = None;
                        rep.stats.header_err += 1;
                        info!("RX DROP header-error");
                    }
                    Err(e) => return Err(e),
                }
                // First frame queued: start the random back-off.
                if deadline.is_none() && !rep.queue.is_empty() {
                    deadline = Some(Instant::now() + rep.rng.delay());
                }
            }
            Either3::Second(()) => {
                // Beacon / battery check due (the radio keeps receiving meanwhile).
                if rep.next_beacon.is_some_and(|b| Instant::now() >= b) {
                    rep.queue_beacon(board).await;
                }
                if rep.next_batt_check.is_some_and(|b| Instant::now() >= b) {
                    rep.check_battery(board).await;
                }
                if deadline.is_none() && !rep.queue.is_empty() {
                    deadline = Some(Instant::now() + rep.rng.delay());
                }
                let now = Instant::now();
                if in_flight_until.is_some_and(|f| now >= f) {
                    // Preamble seen but frame never completed.
                    in_flight_until = None;
                }
                if in_flight_until.is_none() && deadline.is_some_and(|d| now >= d) {
                    return Ok(false);
                }
                // Cutoff armed and everything sent: let `run` power down.
                if rep.shutdown_pending && rep.queue.is_empty() && in_flight_until.is_none() {
                    return Ok(false);
                }
            }
        }
    }
}

/// Main repeater loop: listen -> channel check -> transmit -> listen ...
/// Returns `Ok` when the settings changed (so [`run_forever`] calls it again
/// with the new ones) or `Err` on a radio error ([`run_forever`] then
/// re-initialises the chip).
async fn run<RK: RadioKind, DLY: DelayNs, B: Board>(
    lora: &mut LoRa<RK, DLY>,
    rep: &mut Repeater,
    board: &mut B,
) -> Result<(), RadioError> {
    // Snapshot of the settings for this run; a change ends the run.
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

    // Beacons switched on or off since the last run?
    match (s.beacon_interval_s, rep.next_beacon) {
        (0, _) => rep.next_beacon = None,
        (_, None) => rep.next_beacon = Some(Instant::now() + Duration::from_secs(BEACON_FIRST_S)),
        _ => {}
    }

    loop {
        // Low-battery cutoff armed and the final beacon (and anything else
        // queued) has been sent: power down until the battery recovers.
        if rep.shutdown_pending && rep.queue.is_empty() {
            low_power(lora, rep, board).await?;
        }

        if rx_phase(lora, rep, board, &s, &mdl, &rx_params, &mut buf).await? {
            return Ok(()); // `run_forever` re-runs with the new settings
        }
        if rep.queue.is_empty() {
            continue; // returned only to power down (see top of loop)
        }

        // CAD = Channel Activity Detection: the SX1262 listens for a few
        // symbols and reports whether it sees LoRa chirps. Plain RSSI
        // ("is there energy?") is useless for LoRa, which works below the
        // noise floor. If busy, go back to listening with a fresh random delay.
        lora.prepare_for_cad(&mdl).await?;
        lora.clear_irq_status().await?;
        if lora.cad(&mdl).await? {
            rep.stats.cad_busy += 1;
            info!("CAD busy, backing off (q={})", rep.queue.len());
            continue;
        }

        if let Some(f) = rep.queue.pop_front() {
            let data = &f.data[..f.len as usize];
            let t0 = Instant::now();
            // Load payload into the chip's buffer, set power, then transmit
            // and wait for the "TX done" interrupt. The bytes are unchanged.
            lora.prepare_for_tx(&mdl, &mut tx_params, s.tx_power_dbm as i32, data).await?;
            lora.tx().await?;
            board.feed_watchdog();
            rep.tx_count += 1;
            rep.stats.tx += 1;
            info!(
                "TX #{} len={} hash={:08x} {}ms (q={})",
                rep.tx_count,
                f.len,
                f.hash,
                t0.elapsed().as_millis(),
                rep.queue.len()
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
        if let Either::First(()) = select(settings::CHANGED.wait(), Timer::after_secs(WATCHDOG_FEED_S)).await {
            // Re-checked at the top of the loop.
        }
    }
}

/// Battery reading usable for the cutoff decision, or `None` if unknown or
/// implausibly low (see `BATT_MIN_PLAUSIBLE_MV`).
fn plausible_mv(mv: Option<u16>) -> Option<u16> {
    mv.filter(|&v| v >= BATT_MIN_PLAUSIBLE_MV)
}

/// Low-battery mode: radio asleep, board in low-power idle, waking every
/// `BATT_SLEEP_CHECK_S` to measure. Returns once the battery is back above
/// `BATT_RESUME_MV`, with the radio re-initialised.
async fn low_power<RK: RadioKind, DLY: DelayNs, B: Board>(
    lora: &mut LoRa<RK, DLY>,
    rep: &mut Repeater,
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
        // Sleep in chunks so the watchdog is fed while we wait.
        for _ in 0..BATT_SLEEP_CHECK_S.div_ceil(WATCHDOG_FEED_S) {
            Timer::after_secs(WATCHDOG_FEED_S).await;
            board.feed_watchdog();
        }
        // An implausible reading (`None`) also resumes: better to run than to
        // stay asleep forever on a broken measurement.
        match plausible_mv(board.battery_mv().await) {
            Some(mv) if mv < BATT_RESUME_MV => info!("still low: {} mV", mv),
            Some(mv) => {
                info!("battery recovered: {} mV, resuming", mv);
                break;
            }
            None => break,
        }
    }
    board.exit_low_power().await;
    rep.stats.lowbatt_s = rep.stats.lowbatt_s.saturating_add(slept_since.elapsed().as_secs() as u32);
    lora.init().await?;
    let now = Instant::now();
    rep.shutdown_pending = false;
    rep.low_batt_readings = 0;
    rep.next_batt_check = Some(now + Duration::from_secs(BATT_CHECK_S));
    // Announce we're back soon, like after a boot.
    if settings::get().beacon_interval_s != 0 {
        rep.next_beacon = Some(now + Duration::from_secs(BEACON_FIRST_S));
    }
    Ok(())
}

impl Repeater {
    /// `seed` should come from a hardware RNG so that several repeaters
    /// powered up together don't pick identical back-off delays.
    pub const fn new(seed: u32) -> Self {
        Self {
            queue: Deque::new(),
            dedup: Dedup::new(),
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
            },
            next_beacon: None,
            next_batt_check: None,
            low_batt_readings: 0,
            shutdown_pending: false,
        }
    }
}

/// Entry point for board crates. Takes an already-initialised radio (sync word
/// set, chip configured for the board) and repeats forever.
///
/// Generic over the radio: `RK` is the lora-phy chip driver (SX1262, SX1276,
/// LR1110...), `DLY` the delay provider. Any board that can build a
/// `lora_phy::LoRa` can use this unchanged.
///
/// `board` supplies the node id and battery reading for status beacons.
///
/// On a radio error it logs, re-initialises the chip and resumes; the queue,
/// dedup table and counters survive. Settings changed from the shell are
/// applied between runs, without a reboot.
pub async fn run_forever<RK: RadioKind, DLY: DelayNs, B: Board>(
    lora: &mut LoRa<RK, DLY>,
    rep: &mut Repeater,
    board: &mut B,
) -> ! {
    // The first beacon is scheduled by `run` from the current settings.
    rep.next_batt_check = Some(Instant::now() + Duration::from_secs(BATT_CHECK_S));
    loop {
        if !settings::get().is_complete() {
            wait_for_settings(lora, board).await;
            continue;
        }
        if let Err(e) = run(lora, rep, board).await {
            warn!("radio error: {:?}, re-init", e);
            Timer::after_millis(500).await;
            if let Err(e) = lora.init().await {
                warn!("re-init failed: {:?}", e);
            }
        }
    }
}
