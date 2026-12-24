//! Heltec WiFi LoRa 32 V3 (ESP32-S3 + SX1262) hardware.
//!
//! Pins (from the Meshtastic `heltec_v3` and MeshCore `heltec_v3` variants):
//!   SX1262: SCK 9, MOSI 10, MISO 11, NSS 8, RESET 12, BUSY 13, DIO1 14,
//!           TCXO 1.8 V on DIO3, DIO2 drives the antenna switch
//!   Battery: GPIO1 (ADC1) through a divider, enabled by GPIO37 (ADC_CTRL)
//!   Console: UART0 TX 43 / RX 44 -> CP2102 -> USB-C
//!   (not used here: OLED SDA 17 / SCL 18 / RST 21, Vext 36, LED 35, button 0)

use esp_hal::analog::adc::{Adc, AdcCalCurve, AdcPin};
use esp_hal::gpio::{Level, Output};
use esp_hal::peripherals::{ADC1, GPIO1, RNG};
use esp_hal::rng::{Trng, TrngSource};
use esp_hal::rtc_cntl::{Rtc, SocResetReason};
use esp_hal::tsens::TemperatureSensor;
use esp_storage::FlashStorage;
use loratool_core::ble;
use loratool_core::beacon::{ResetInfo, ResetReason};
use loratool_core::rns::identity;
use loratool_core::rns::own;
use loratool_core::settings::Settings;


/// Hardware watchdog timeout; must be well above `WATCHDOG_FEED_S` (60 s).
pub const WATCHDOG_TIMEOUT_S: u64 = 300;

/// Battery divider ratio from Meshtastic's `heltec_v3` variant (4.9, with a
/// 1.045 correction). Calibrate against a multimeter if the reading is off.
const VBAT_MULTIPLIER_X1000: u32 = 5120;

/// Saved Bluetooth state: the next sector of the same partition.
const BLE_ADDR: u32 = 0xA000;

/// The secret of our Reticulum identity: the sector after that.
const IDENTITY_ADDR: u32 = 0xB000;

/// The contacts our own address takes the time from: the next one.
const CONTACTS_ADDR: u32 = 0xC000;

/// Saved settings: first 4 KB sector of the `nvs` partition (0x9000) in the
/// default partition table espflash writes. Nothing else uses it: this
/// firmware doesn't use ESP-IDF's NVS. Flashing a new firmware leaves it alone.
const SETTINGS_ADDR: u32 = 0x9000;

type BattPin = AdcPin<GPIO1<'static>, ADC1<'static>, AdcCalCurve<ADC1<'static>>>;

pub struct Heltec {
    pub adc: Adc<'static, ADC1<'static>, esp_hal::Blocking>,
    pub batt: BattPin,
    /// Switches the battery divider on; idle at the "off" level so it
    /// doesn't drain the battery.
    pub adc_ctrl: Output<'static>,
    /// Level that turns the divider on: LOW on V3.0/3.1, HIGH on V3.2.
    /// Detected at boot like Meshtastic does (see `adc_ctrl_enable_level`).
    pub adc_ctrl_on: Level,
    pub temp: TemperatureSensor<'static>,
    pub rtc: Rtc<'static>,
    pub flash: FlashStorage<'static>,
    pub reset: ResetInfo,
    pub identity: Option<[u8; identity::SECRET_LEN]>,
}

/// The divider-enable pin has a pull-up on V3.0/3.1 (enable = LOW) and a
/// pull-down on V3.2 (enable = HIGH): read its idle level, enable is the
/// opposite. Same trick as Meshtastic's `Power.cpp`.
pub fn adc_ctrl_enable_level(idle: Level) -> Level {
    match idle {
        Level::High => Level::Low,
        Level::Low => Level::High,
    }
}

/// Lower 32 bits of the factory MAC address (eFuse).
pub fn node_id() -> u32 {
    let mac = esp_hal::efuse::base_mac_address();
    let b = mac.as_bytes();
    u32::from_be_bytes([b[2], b[3], b[4], b[5]])
}

impl loratool_core::Board for Heltec {
    fn node_id(&self) -> u32 {
        node_id()
    }

    fn reset_info(&self) -> ResetInfo {
        self.reset
    }

    async fn battery_mv(&mut self) -> Option<u16> {
        self.adc_ctrl.set_level(self.adc_ctrl_on);
        embassy_time::Timer::after_millis(10).await; // let the divider settle
        // Average a few samples; the calibrated reading is in mV at the pin.
        let mut sum = 0u32;
        let mut n = 0u32;
        for _ in 0..8 {
            if let Ok(mv) = self.adc.read_blocking(&mut self.batt) {
                sum += mv as u32;
                n += 1;
            }
        }
        let off = adc_ctrl_enable_level(self.adc_ctrl_on);
        self.adc_ctrl.set_level(off);
        (n > 0).then(|| (sum / n * VBAT_MULTIPLIER_X1000 / 1000) as u16)
    }

    async fn temperature_quarter_c(&mut self) -> Option<i16> {
        // On-chip sensor: the die temperature, a few degrees above ambient.
        let c = self.temp.get_temperature().to_celsius()?;
        Some((c * 4.0) as i16)
    }

    fn feed_watchdog(&mut self) {
        self.rtc.rwdt.feed();
    }

    async fn save_settings(&mut self, s: &Settings) -> Result<(), ()> {
        let stored = load_settings(&mut self.flash);
        if !s.is_complete() {
            if stored.is_some() {
                // Overwrite with an invalid record = erased.
                self.flash.write(SETTINGS_ADDR, &[0xFF; Settings::STORED_LEN]).map_err(|_| ())?;
            }
            return if load_settings(&mut self.flash).is_none() { Ok(()) } else { Err(()) };
        }
        if stored.map(|x| x.to_bytes()) == Some(s.to_bytes()) {
            return Ok(());
        }
        // `FlashStorage::write` does the read-modify-erase-write of the sector.
        self.flash.write(SETTINGS_ADDR, &s.to_bytes()).map_err(|_| ())?;
        if load_settings(&mut self.flash).map(|x| x.to_bytes()) == Some(s.to_bytes()) { Ok(()) } else { Err(()) }
    }

    fn identity_secret(&mut self) -> Option<[u8; identity::SECRET_LEN]> {
        self.identity
    }

    async fn save_ble(&mut self, b: &[u8; ble::STORED_LEN]) -> Result<(), ()> {
        self.flash.write(BLE_ADDR, b).map_err(|_| ())?;
        if load_ble(&mut self.flash).as_ref() == Some(b) { Ok(()) } else { Err(()) }
    }

    fn load_contacts(&mut self) -> Option<own::Config> {
        let mut b = [0u8; own::STORED_LEN];
        self.flash.read(CONTACTS_ADDR, &mut b).ok()?;
        own::Config::from_stored(&b)
    }

    async fn save_contacts(&mut self, c: &own::Config) -> Result<(), ()> {
        if self.load_contacts().as_ref() != Some(c) {
            self.flash.write(CONTACTS_ADDR, &c.to_stored()).map_err(|_| ())?;
        }
        if self.load_contacts().as_ref() == Some(c) { Ok(()) } else { Err(()) }
    }

    fn reboot(&mut self) -> ! {
        esp_hal::system::software_reset()
    }

    /// The ESP32-S3 has no UF2 drive: it's flashed over the serial port with
    /// `espflash`, which puts it into its ROM download mode by itself (via the
    /// CP2102's DTR/RTS lines). So a plain reboot is all that's needed here.
    fn enter_bootloader(&mut self) -> ! {
        esp_hal::system::software_reset()
    }
}

/// Settings saved with `loratool.py`, or `None` -> unconfigured.
pub fn load_settings(flash: &mut FlashStorage<'static>) -> Option<Settings> {
    let mut b = [0u8; Settings::STORED_LEN];
    flash.read(SETTINGS_ADDR, &mut b).ok()?;
    Settings::from_bytes(&b)
}

/// Raw Bluetooth state (`ble::init` checks it).
pub fn load_ble(flash: &mut FlashStorage<'static>) -> Option<[u8; ble::STORED_LEN]> {
    let mut b = [0u8; ble::STORED_LEN];
    flash.read(BLE_ADDR, &mut b).ok()?;
    Some(b)
}

/// Our Reticulum identity's secret; at the first boot it's made with the
/// hardware RNG and saved. `None` if that failed (try again next boot).
/// The RNG is only truly random with an entropy source: the ADC, borrowed
/// for this before the battery reading needs it.
pub fn load_or_make_identity(
    flash: &mut FlashStorage<'static>,
    rng: RNG<'_>,
    adc: ADC1<'_>,
) -> Option<[u8; identity::SECRET_LEN]> {
    let mut b = [0u8; identity::STORED_LEN];
    flash.read(IDENTITY_ADDR, &mut b).ok()?;
    if let Some(secret) = identity::from_stored(&b) {
        return Some(secret);
    }
    let mut secret = [0u8; identity::SECRET_LEN];
    {
        let _source = TrngSource::new(rng, adc);
        let trng = Trng::try_new().ok()?;
        trng.read(&mut secret);
        // `trng` must go before `_source`: dropped in reverse order.
    }
    flash.write(IDENTITY_ADDR, &identity::to_stored(&secret)).ok()?;
    flash.read(IDENTITY_ADDR, &mut b).ok()?;
    identity::from_stored(&b)
}

// ---- Reset reason and watchdog-reset counter ----

/// Kept in RTC fast memory, which survives software and watchdog resets but
/// not power loss. Magic + check detect garbage (e.g. after power-on).
#[esp_hal::ram(unstable(rtc_fast, persistent))]
static mut PERSIST: [u32; 3] = [0; 3];

const PERSIST_MAGIC: u32 = 0x4C52_4250; // "LRBP"

/// Map the ESP32-S3 reset cause and update the persistent watchdog counter.
/// Call once at boot, before anything else touches `PERSIST`.
pub fn reset_info_at_boot(cause: Option<SocResetReason>) -> ResetInfo {
    let reason = match cause {
        Some(SocResetReason::ChipPowerOn) | Some(SocResetReason::SysBrownOut) => ResetReason::PowerOn,
        Some(
            SocResetReason::CoreMwdt0
            | SocResetReason::CoreMwdt1
            | SocResetReason::CoreRtcWdt
            | SocResetReason::CpuMwdt0
            | SocResetReason::CpuMwdt1
            | SocResetReason::CpuRtcWdt
            | SocResetReason::SysRtcWdt
            | SocResetReason::SysSuperWdt,
        ) => ResetReason::Watchdog,
        Some(SocResetReason::CoreSw) | Some(SocResetReason::CpuSw) => ResetReason::Software,
        _ => ResetReason::Unknown,
    };
    // SAFETY: called once at boot from `main`, before any task runs; raw
    // pointer access, no references to the `static mut`.
    unsafe {
        let p = &raw mut PERSIST;
        let mut v = core::ptr::read_volatile(p);
        let valid = v[0] == PERSIST_MAGIC && v[2] == (v[0] ^ v[1] ^ 0xA5A5_A5A5);
        if reason == ResetReason::PowerOn || !valid {
            v = [PERSIST_MAGIC, 0, 0];
        }
        if reason == ResetReason::Watchdog {
            v[1] = v[1].saturating_add(1);
        }
        v[2] = v[0] ^ v[1] ^ 0xA5A5_A5A5;
        core::ptr::write_volatile(p, v);
        ResetInfo { reason, watchdog_resets: v[1].min(u16::MAX as u32) as u16 }
    }
}
