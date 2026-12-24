//! Faketec v4 (ProMicro nRF52840) + HT-RA62 or RA-01SH (SX1262 modules) hardware settings.
//!
//! Pin names are nRF52840 "Port.Pin" numbers (P1.11 = port 1, pin 11).
//!   SCK P1.11, MISO P0.02, MOSI P1.15  -> SPI bus to the radio
//!   NSS  P1.13 -> SPI chip select (active low)
//!   RESET P0.09 -> radio reset (active low)
//!   BUSY P0.29 -> radio says "I'm still processing the last command, wait"
//!   DIO1 P0.10 -> radio interrupt line (RX done, TX done, CAD done, ...)
//!   RXEN P0.17 -> antenna switch "receive" enable (harmless if unconnected)
//!   P0.13      -> ProMicro external 3V3 rail switch (HIGH = on)
//! The pins themselves are wired up in `main.rs` (Embassy hands them out as
//! typed singletons, so they can't be plain constants).

/// The HT-RA62 uses a TCXO (temperature-compensated crystal oscillator) for
/// frequency stability; the SX1262 powers it from its DIO3 pin at 1.8 V.
/// The RA-01SH has a plain crystal instead (build with `--features ra01sh`).
/// Same pins on both. Wrong setting = radio never finishes RX/TX (no clock).
pub const TCXO_1V8: bool = !cfg!(feature = "ra01sh");

// DIO2 as RF switch: the SX1262 itself drives the antenna TX/RX switch via
// DIO2. Enabled by default by lora-phy's `Sx1262` variant.

/// Use the SX1262's internal DC-DC converter instead of its LDO: same
/// performance, less current.
pub const USE_DCDC: bool = true;
/// "Boosted" receive gain: a few dB more sensitivity for ~0.7 mA more
/// current (SX1262 datasheet: 4.6 mA vs 5.3 mA in RX with DC-DC).
pub const RX_BOOST: bool = true;

// ---- Status beacon, low-power and watchdog support ----

/// Hardware watchdog timeout. Must be well above `WATCHDOG_FEED_S` (60 s).
/// Also leaves 5 minutes to copy a UF2: a soft reset (e.g. panic reboot) does
/// not stop a running nRF52 watchdog, and it may keep counting inside the
/// bootloader too (not verified for these bootloader versions).
pub const WATCHDOG_TIMEOUT_S: u32 = 300;

use embassy_nrf::pac;
use embassy_nrf::pac::saadc::vals::Resp;
use embassy_nrf::saadc::Saadc;
use embassy_nrf::wdt::WatchdogHandle;

/// Faketec battery divider: 2x 1 MOhm, so P0.31 sees half the battery voltage.
/// Calibrate against a multimeter if the reading is off.
pub const VBAT_DIVIDER: u32 = 2;
/// ADC full scale: internal 0.6 V reference with gain 1/6 = 3.6 V over 12 bits.
const ADC_FULL_SCALE_MV: u32 = 3600;
const ADC_MAX: u32 = 4096;
/// Is the divider there? With the ADC's pull-down (160 kOhm) on, a missing one
/// reads 0; the divider (500 kOhm source) still holds the pin at about a
/// quarter of its voltage, ~0.4 V at the cutoff. Below this (mV at the pin):
/// not there.
const DIVIDER_MIN_MV: u32 = 50;

/// What `loratool-core` needs from this board besides the radio. The node
/// owns it and is the only one calling it.
pub struct Faketec {
    pub adc: Saadc<'static, 1>,
    /// Owns the clocks and the temperature sensor.
    pub mpsl: &'static MultiprotocolServiceLayer<'static>,
    /// Keeps the 32 MHz crystal running (USB needs it) while held.
    pub hfclk: Option<Hfclk>,
    /// `None` if the watchdog couldn't be started (see `main.rs`).
    pub wdt: Option<WatchdogHandle>,
    /// From `reset_info_at_boot`.
    pub reset: ResetInfo,
    /// For the saved settings and Bluetooth state.
    pub flash: Flash<'static>,
    pub identity: Option<[u8; identity::SECRET_LEN]>,
}

impl loratool_core::Board for Faketec {
    fn reset_info(&self) -> ResetInfo {
        self.reset
    }

    async fn save_settings(&mut self, s: &Settings) -> Result<(), ()> {
        save_settings(&mut self.flash, s).await
    }

    fn identity_secret(&mut self) -> Option<[u8; identity::SECRET_LEN]> {
        self.identity
    }

    async fn save_ble(&mut self, b: &[u8; ble::STORED_LEN]) -> Result<(), ()> {
        write_page(&mut self.flash, BLE_ADDR, b).await?;
        if load_ble(&mut self.flash).as_ref() == Some(b) { Ok(()) } else { Err(()) }
    }

    fn load_contacts(&mut self) -> Option<own::Config> {
        let mut b = [0u8; own::STORED_LEN];
        self.flash.read(CONTACTS_ADDR, &mut b).ok()?;
        own::Config::from_stored(&b)
    }

    async fn save_contacts(&mut self, c: &own::Config) -> Result<(), ()> {
        if self.load_contacts().as_ref() == Some(c) {
            return Ok(()); // spare the flash
        }
        write_page(&mut self.flash, CONTACTS_ADDR, &c.to_stored()).await?;
        if self.load_contacts().as_ref() == Some(c) { Ok(()) } else { Err(()) }
    }

    fn reboot(&mut self) -> ! {
        reboot()
    }

    fn enter_bootloader(&mut self) -> ! {
        enter_bootloader()
    }

    /// Factory-programmed 64-bit device ID (FICR), lower 32 bits.
    fn node_id(&self) -> u32 {
        node_id()
    }

    /// The main remaining draw once the radio sleeps is the 32 MHz crystal
    /// (forced on at boot for USB, a few hundred uA). Stop it unless USB is
    /// plugged in; the CPU then idles on the internal clock with only the
    /// 32 kHz timer running, waking for the periodic battery check.
    fn feed_watchdog(&mut self) {
        if let Some(w) = &mut self.wdt {
            w.pet();
        }
    }

    /// VBUS (5 V from the USB connector) present, per the nRF52's own detector.
    fn usb_powered(&self) -> Option<bool> {
        Some(pac::POWER.usbregstatus().read().vbusdetect())
    }

    async fn enter_low_power(&mut self) {
        if !pac::POWER.usbregstatus().read().vbusdetect() {
            self.hfclk = None;
        }
    }

    async fn exit_low_power(&mut self) {
        if self.hfclk.is_none() {
            self.hfclk = start_hfclk(self.mpsl).await;
        }
    }

    async fn temperature_quarter_c(&mut self) -> Option<i16> {
        // On-die sensor (±5 °C accuracy), 0.25 °C units. The chip barely
        // self-heats, so it tracks the inside of the box.
        Some(self.mpsl.get_temperature().raw() as i16)
    }

    async fn battery_mv(&mut self) -> Option<u16> {
        // Without the divider resistors the pin floats and reads anything.
        if self.pin_mv(Resp::Pulldown).await < DIVIDER_MIN_MV {
            return None;
        }
        Some((self.pin_mv(Resp::Bypass).await * VBAT_DIVIDER) as u16)
    }
}

impl Faketec {
    /// Voltage at the battery pin, with the given ADC input resistor.
    async fn pin_mv(&mut self, resistor: Resp) -> u32 {
        // embassy-nrf sets it only at init. No conversion is running here.
        pac::SAADC.ch(0).config().modify(|w| w.set_resp(resistor));
        let mut buf = [0i16; 1];
        self.adc.sample(&mut buf).await;
        // Can read slightly negative near 0 V due to offset error.
        buf[0].max(0) as u32 * ADC_FULL_SCALE_MV / ADC_MAX
    }
}

pub fn node_id() -> u32 {
    pac::FICR.deviceid(0).read()
}

/// Start the 32 MHz crystal and wait until it runs; it stops when the
/// returned guard is dropped (unless Bluetooth needs it).
pub async fn start_hfclk(mpsl: &MultiprotocolServiceLayer<'static>) -> Option<Hfclk> {
    let guard = mpsl.request_hfclk().await.ok()?;
    Hfclk::wait().await.ok()?;
    Some(guard)
}

// ---- Reset reason and watchdog-reset counter ----

use loratool_core::beacon::{ResetInfo, ResetReason};

/// Kept in RAM the startup code does not clear (`.uninit` section), so it
/// survives watchdog and software resets. Power loss scrambles RAM: the magic
/// and check fields detect that, and the count restarts from 0. Something
/// else (e.g. the bootloader) could also overwrite it; same outcome.
#[repr(C)]
struct Persist {
    magic: u32,
    watchdog_resets: u32,
    check: u32,
}

const PERSIST_MAGIC: u32 = 0x4C52_4250; // "LRBP"

impl Persist {
    fn checksum(&self) -> u32 {
        self.magic ^ self.watchdog_resets ^ 0xA5A5_A5A5
    }
}

#[unsafe(link_section = ".uninit.persist")]
static mut PERSIST: core::mem::MaybeUninit<Persist> = core::mem::MaybeUninit::uninit();

/// Decode the nRF52840 RESETREAS register value (read once at boot) and
/// update the persistent watchdog counter. Call once, before any task runs.
pub fn reset_info_at_boot(resetreas: u32) -> ResetInfo {
    // Bits: 0 reset pin, 1 watchdog, 2 soft reset, 3 CPU lockup.
    // No bit set = power-on or brown-out.
    let reason = if resetreas & 0b0010 != 0 {
        ResetReason::Watchdog
    } else if resetreas & 0b1000 != 0 {
        ResetReason::Lockup
    } else if resetreas & 0b0100 != 0 {
        ResetReason::Software
    } else if resetreas & 0b0001 != 0 {
        ResetReason::Pin
    } else if resetreas == 0 {
        ResetReason::PowerOn
    } else {
        ResetReason::Unknown
    };

    // SAFETY: called once at boot from `main` before anything else touches
    // PERSIST; raw-pointer volatile access, no references to the static mut.
    unsafe {
        let p = &raw mut PERSIST as *mut Persist;
        let mut v = core::ptr::read_volatile(p);
        if reason == ResetReason::PowerOn || v.magic != PERSIST_MAGIC || v.check != v.checksum() {
            v = Persist { magic: PERSIST_MAGIC, watchdog_resets: 0, check: 0 };
        }
        if reason == ResetReason::Watchdog {
            v.watchdog_resets = v.watchdog_resets.saturating_add(1);
        }
        v.check = v.checksum();
        core::ptr::write_volatile(p, Persist { ..v });
        ResetInfo { reason, watchdog_resets: v.watchdog_resets.min(u16::MAX as u32) as u16 }
    }
}

// ---- Settings storage in flash ----

use embassy_nrf::rng::Rng;
use loratool_core::ble;
use loratool_core::rns::identity;
use loratool_core::rns::own;
use nrf_mpsl::{Flash, Hfclk, MultiprotocolServiceLayer};
use loratool_core::settings::Settings;

/// One 4 KB flash page just below the UF2 bootloader (0xF4000), excluded
/// from the application in `memory.x`. Flashing a UF2 only writes the pages
/// the file contains, so saved settings survive firmware updates.
const SETTINGS_ADDR: u32 = 0xF3000;
/// The page below it: Bluetooth on/off and paired devices.
const BLE_ADDR: u32 = 0xF2000;
/// And below that: the secret of our Reticulum identity.
const IDENTITY_ADDR: u32 = 0xF1000;
/// And the contacts our own address takes the time from.
const CONTACTS_ADDR: u32 = 0xF0000;
const PAGE_SIZE: u32 = 4096;

/// Settings saved with `loratool.py`, or `None` (erased page,
/// leftovers from another firmware, invalid values) -> use the defaults.
pub fn load_settings(flash: &mut Flash<'static>) -> Option<Settings> {
    let mut b = [0u8; Settings::STORED_LEN];
    flash.read(SETTINGS_ADDR, &mut b).ok()?;
    Settings::from_bytes(&b)
}

/// Raw Bluetooth state (`ble::init` checks it).
pub fn load_ble(flash: &mut Flash<'static>) -> Option<[u8; ble::STORED_LEN]> {
    let mut b = [0u8; ble::STORED_LEN];
    flash.read(BLE_ADDR, &mut b).ok()?;
    Some(b)
}

/// Our Reticulum identity's secret; at the first boot it's made with the
/// hardware RNG and saved. `None` if saving failed (try again next boot).
pub async fn load_or_make_identity(
    flash: &mut Flash<'static>,
    rng: &mut Rng<'static, embassy_nrf::mode::Blocking>,
) -> Option<[u8; identity::SECRET_LEN]> {
    let mut b = [0u8; identity::STORED_LEN];
    flash.read(IDENTITY_ADDR, &mut b).ok()?;
    if let Some(secret) = identity::from_stored(&b) {
        return Some(secret);
    }
    let mut secret = [0u8; identity::SECRET_LEN];
    rng.blocking_fill_bytes(&mut secret);
    write_page(flash, IDENTITY_ADDR, &identity::to_stored(&secret)).await.ok()?;
    flash.read(IDENTITY_ADDR, &mut b).ok()?;
    identity::from_stored(&b)
}

/// Erase a page and write `b` at its start. MPSL runs this in slices between
/// Bluetooth radio events, so connections survive it.
async fn write_page<const N: usize>(flash: &mut Flash<'static>, addr: u32, b: &[u8; N]) -> Result<(), ()> {
    // The driver copies whole words from the buffer: it must be aligned.
    #[repr(C, align(4))]
    struct Aligned<const N: usize>([u8; N]);
    let b = Aligned(*b);
    flash.erase(addr, addr + PAGE_SIZE).await.map_err(|_| ())?;
    flash.write(addr, &b.0).await.map_err(|_| ())
}

/// Erase the page and write the settings; incomplete settings (e.g. after
/// `clear`) just erase it, so the board boots unconfigured. Skipped if
/// nothing would change, to spare the flash (rated ~10,000 erase cycles).
async fn save_settings(flash: &mut Flash<'static>, s: &Settings) -> Result<(), ()> {
    let stored = load_settings(flash);
    if !s.is_complete() {
        if stored.is_some() {
            flash.erase(SETTINGS_ADDR, SETTINGS_ADDR + PAGE_SIZE).await.map_err(|_| ())?;
        }
        return if load_settings(flash).is_none() { Ok(()) } else { Err(()) };
    }
    // Compare what would be stored (session-only fields like `sniff` aren't).
    if stored.map(|x| x.to_bytes()) == Some(s.to_bytes()) {
        return Ok(());
    }
    write_page(flash, SETTINGS_ADDR, &s.to_bytes()).await?;
    // Read back to be sure.
    if load_settings(flash).map(|x| x.to_bytes()) == Some(s.to_bytes()) { Ok(()) } else { Err(()) }
}

// ---- Reboots ----

/// Adafruit nRF52 bootloader: if this value is in the GPREGRET register
/// (a register that survives a soft reset) the bootloader stays in UF2 mode.
const DFU_MAGIC_UF2_RESET: u8 = 0x57;

pub fn reboot() -> ! {
    cortex_m::peripheral::SCB::sys_reset()
}

/// Restart into the UF2 bootloader: the NICENANO drive appears, ready for a
/// new firmware. Same as double-tapping reset.
pub fn enter_bootloader() -> ! {
    pac::POWER.gpregret().write(|w| w.set_gpregret(DFU_MAGIC_UF2_RESET));
    cortex_m::peripheral::SCB::sys_reset()
}
