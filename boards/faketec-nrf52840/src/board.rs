//! Faketec v4 (ProMicro nRF52840) + HT-RA62 or RA-01SH (SX1262 modules) hardware settings.
//!
//! Pin names are nRF52840 "Port.Pin" numbers (P1.11 = port 1, pin 11).
//!   SCK P1.11, MISO P0.02, MOSI P1.15  -> SPI bus to the radio
//!   NSS  P1.13 -> SPI chip select (active low)
//!   RESET P0.09 -> radio reset (active low)
//!   BUSY P0.29 -> radio says "I'm still processing the last command, wait"
//!   DIO1 P0.10 -> radio interrupt line (RX done, TX done, ...)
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

// ---- Status, low-power and watchdog support ----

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
    /// `None` if the watchdog couldn't be started (see `main.rs`).
    pub wdt: Option<WatchdogHandle>,
    /// From `reset_info_at_boot`.
    pub reset: ResetInfo,
    pub flash: BoardFlash,
}

impl loratool_core::Board for Faketec {
    fn reset_info(&self) -> ResetInfo {
        self.reset
    }

    fn storage(&mut self) -> &mut impl Storage {
        &mut self.flash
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

    fn feed_watchdog(&mut self) {
        if let Some(w) = &mut self.wdt {
            w.pet();
        }
    }

    /// VBUS (5 V from the USB connector) present, per the nRF52's own detector.
    fn usb_powered(&self) -> Option<bool> {
        Some(pac::POWER.usbregstatus().read().vbusdetect())
    }

    fn radio_wake_us(&self) -> u32 {
        if TCXO_1V8 { 11_000 } else { 1_000 }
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

// ---- Reset reason and watchdog-reset counter ----

use loratool_core::status::{ResetInfo, ResetReason};

/// Watchdog resets (see `ResetInfo::at_boot`), in RAM the startup code does
/// not clear (`.uninit` section), so it survives watchdog and software resets.
#[unsafe(link_section = ".uninit.persist")]
static mut PERSIST: core::mem::MaybeUninit<[u32; 3]> = core::mem::MaybeUninit::uninit();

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
        let p = &raw mut PERSIST as *mut [u32; 3];
        let mut kept = core::ptr::read_volatile(p);
        let info = ResetInfo::at_boot(reason, &mut kept);
        core::ptr::write_volatile(p, kept);
        info
    }
}

// ---- Flash storage ----

use loratool_core::storage::{Record, Storage};
use nrf_mpsl::{Flash, MultiprotocolServiceLayer};

/// One 4 KB flash page per record, just below the UF2 bootloader (0xF4000),
/// excluded from the application in `memory.x`. Flashing a UF2 only writes the
/// pages the file contains, so they survive firmware updates.
const PAGE_SIZE: u32 = 4096;

fn page(r: Record) -> u32 {
    match r {
        Record::Settings => 0xF3000,
        Record::Bluetooth => 0xF2000,
        Record::Identity => 0xF1000,
        Record::Contacts => 0xF0000,
    }
}

pub struct BoardFlash(pub Flash<'static>);

impl Storage for BoardFlash {
    fn read<const N: usize>(&mut self, r: Record) -> Option<[u8; N]> {
        let mut b = [0; N];
        self.0.read(page(r), &mut b).ok()?;
        Some(b)
    }

    /// MPSL runs this in slices between Bluetooth radio events, so
    /// connections survive it.
    async fn write<const N: usize>(&mut self, r: Record, b: &[u8; N]) -> Result<(), ()> {
        // The driver copies whole words from the buffer: it must be aligned.
        #[repr(C, align(4))]
        struct Aligned<const N: usize>([u8; N]);
        let (at, b) = (page(r), Aligned(*b));
        self.0.erase(at, at + PAGE_SIZE).await.map_err(|_| ())?;
        self.0.write(at, &b.0).await.map_err(|_| ())
    }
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
