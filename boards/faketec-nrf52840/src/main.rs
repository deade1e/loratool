//! Faketec v4 (ProMicro nRF52840 + HT-RA62) board crate.
//!
//! Everything nRF52840-specific lives here: clocks, pins, SPI, USB logging,
//! hardware RNG, panic handling. The repeater itself is `loratool-core`.
//! To port to another MCU (e.g. ESP32), write a new board crate that does the
//! same setup with that chip's HAL and calls `loratool_core::run`.
//!
//! Embedded notes: hardware blocks (pins, SPI, USB, RNG) are singleton values
//! handed out once by `embassy_nrf::init()`. Owning `p.P0_13` is what lets you
//! drive that pin; the borrow checker prevents two drivers using the same pin.

// No standard library (no OS to provide files, threads, allocation...).
#![no_std]
// No normal `fn main`: the entry point comes from cortex-m-rt / embassy
// (see `#[embassy_executor::main]` below).
#![no_main]

mod board;
mod usblog;

use board::*;
use embassy_executor::Spawner;
use embassy_nrf::gpio::{Input, Level, Output, OutputDrive, Pull};
use embassy_nrf::usb::Driver;
use embassy_nrf::usb::vbus_detect::HardwareVbusDetect;
use embassy_nrf::{bind_interrupts, pac, peripherals, rng, saadc, spim, temp, usb, wdt};
use embassy_time::{Delay, Timer};
use embedded_hal_bus::spi::ExclusiveDevice;
use log::{error, info};
use lora_phy::LoRa;
use lora_phy::iv::GenericSx126xInterfaceVariant;
use lora_phy::sx126x::{self, Sx1262, Sx126x, TcxoCtrlVoltage};
use loratool_core::settings;

// Hook hardware interrupt vectors to the Embassy drivers that need them.
// Each driver wakes its pending futures from its interrupt handler.
// (TWISPI1 is the SPI peripheral we use for the radio.)
bind_interrupts!(struct Irqs {
    TWISPI1 => spim::InterruptHandler<peripherals::TWISPI1>;
    USBD => usb::InterruptHandler<peripherals::USBD>;
    CLOCK_POWER => usb::vbus_detect::InterruptHandler;
    RNG => rng::InterruptHandler<peripherals::RNG>;
    SAADC => saadc::InterruptHandler;
    TEMP => temp::InterruptHandler;
});

// In no_std we must provide the panic handler ourselves. A repeater should
// recover on its own, so log the reason and reboot.
#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    error!("PANIC: {}", info);
    // Give USB a moment to flush (~1 s busy wait at 64 MHz), then reboot.
    cortex_m::asm::delay(64_000_000);
    cortex_m::peripheral::SCB::sys_reset();
}

/// Background task: periodic sign of life on the USB log.
/// `#[embassy_executor::task]` turns an async fn into something the executor
/// can run concurrently; task arguments must be `'static`.
#[embassy_executor::task]
async fn heartbeat() {
    loop {
        Timer::after_secs(10).await;
        info!("alive");
    }
}

// Real entry point: Embassy sets up the executor and runs this as the first task.
#[embassy_executor::main]
async fn main(spawner: Spawner) {
    // Clocks: USB needs the precise external 32 MHz crystal. The 32 kHz clock
    // (used by the timer) comes from the internal RC oscillator, which avoids
    // depending on the ProMicro's 32 kHz crystal.
    // `Debug::NotConfigured` = don't touch the chip's debug-lock (APPROTECT)
    // settings in UICR (on-chip config flash).
    let mut cfg = embassy_nrf::config::Config::default();
    cfg.hfclk_source = embassy_nrf::config::HfclkSource::ExternalXtal;
    cfg.lfclk_source = embassy_nrf::config::LfclkSource::InternalRC;
    cfg.debug = embassy_nrf::config::Debug::NotConfigured;
    let p = embassy_nrf::init(cfg);

    // Hardware watchdog: reboots the chip unless `feed_watchdog` is called
    // within WATCHDOG_TIMEOUT_S. It keeps counting while the CPU sleeps, and
    // once started it can't be stopped until a power-on reset, so it is set
    // up first to also cover a hang during boot.
    let mut wdt_cfg = wdt::Config::default();
    wdt_cfg.timeout_ticks = WATCHDOG_TIMEOUT_S * 32_768; // 32.768 kHz ticks
    let wdt_handle = match wdt::Watchdog::try_new::<_, 1>(p.WDT, wdt_cfg) {
        Ok((_wdt, [h])) => Some(h),
        // Already running with a different config (left over from another
        // firmware across a soft reset): we can't change it. It will reboot
        // us once, after which it comes up with ours.
        Err(_) => None,
    };

    // Why did we (re)boot? The register accumulates bits until cleared, so
    // clear it (write back) after reading. Also bumps the watchdog counter.
    let reset_reason = pac::POWER.resetreas().read();
    pac::POWER.resetreas().write_value(reset_reason);
    let reset_info = reset_info_at_boot(reset_reason.0);

    // Radio settings saved with the shell's `save` command, else defaults.
    let mut nvmc = embassy_nrf::nvmc::Nvmc::new(p.NVMC);
    let saved = load_settings(&mut nvmc);
    if let Some(s) = saved {
        let _ = settings::init(s);
    }

    // USB serial for logs. VBUS detection = notice the cable being plugged.
    usblog::init();
    // RNode mode reports an nRF52 to the host.
    loratool_core::rnode::set_platform(loratool_core::rnode::Platform::Nrf52);
    let driver = Driver::new(p.USBD, Irqs, HardwareVbusDetect::new(Irqs));
    spawner.spawn(usblog::usb_task(driver).unwrap());
    spawner.spawn(heartbeat().unwrap());
    info!("boot: usb up");
    info!(
        "boot: reset reason {:?} (0x{:08x}), watchdog resets {}, watchdog {}",
        reset_info.reason,
        reset_reason.0,
        reset_info.watchdog_resets,
        if wdt_handle.is_some() { "on" } else { "NOT started" }
    );

    // Seed for the repeater's random back-off, from the hardware RNG.
    let mut hwrng = rng::Rng::new(p.RNG, Irqs);
    let mut seed = [0u8; 4];
    hwrng.fill_bytes(&mut seed).await;
    info!("boot: rng ok");

    // Battery voltage on P0.31 (analog input 7) via the 2x 1M divider.
    // 8x oversampling averages out noise. The divider is high-impedance, so
    // the ADC needs a long acquisition time (40 us) to charge its sampling cap.
    let mut adc_cfg = saadc::Config::default();
    adc_cfg.oversample = saadc::Oversample::Over8x;
    let mut ch = saadc::ChannelConfig::single_ended(p.P0_31);
    ch.time = saadc::Time::_40US;
    let adc = saadc::Saadc::new(p.SAADC, Irqs, adc_cfg, [ch]);
    adc.calibrate().await;
    let temp = temp::Temp::new(p.TEMP, Irqs);
    let mut board = Faketec { adc, temp, wdt: wdt_handle, reset: reset_info, nvmc };

    // ProMicro: P0.13 switches the external 3V3 rail. Turn it on and give the
    // radio a moment to power up. Kept in a variable so the pin isn't released.
    let _vext = Output::new(p.P0_13, Level::High, OutputDrive::Standard);
    Timer::after_millis(10).await;

    // Radio control pins. NSS (chip select) and RESET idle high (both active low).
    // DIO1 is the interrupt line: pulled down so it reads low until the chip drives it.
    let nss = Output::new(p.P1_13, Level::High, OutputDrive::Standard);
    let reset = Output::new(p.P0_09, Level::High, OutputDrive::Standard);
    let dio1 = Input::new(p.P0_10, Pull::Down);
    let busy = Input::new(p.P0_29, Pull::None);
    let rxen = Output::new(p.P0_17, Level::Low, OutputDrive::Standard);

    // SPI bus to the SX1262 at 8 MHz (chip max is 16 MHz).
    // `ExclusiveDevice` bundles bus + chip-select pin into one SPI "device".
    let mut spi_cfg = spim::Config::default();
    spi_cfg.frequency = spim::Frequency::M8;
    let spim = spim::Spim::new(p.TWISPI1, Irqs, p.P1_11, p.P0_02, p.P1_15, spi_cfg);
    let spi = ExclusiveDevice::new(spim, nss, Delay).unwrap();

    let radio_cfg = sx126x::Config {
        chip: Sx1262,
        tcxo_ctrl: if TCXO_1V8 { Some(TcxoCtrlVoltage::Ctrl1V8) } else { None },
        use_dcdc: USE_DCDC,
        rx_boost: RX_BOOST,
    };
    // RXEN is given as the RX antenna-switch pin; TX switching is done by the
    // chip itself through DIO2, so no TX pin.
    let iv = GenericSx126xInterfaceVariant::new(reset, dio1, busy, Some(rxen), None).unwrap();

    // Give the host time to open the serial port before the banner.
    Timer::after_secs(2).await;
    info!(
        "loratool v{} ({})",
        env!("CARGO_PKG_VERSION"),
        BOARD_NAME
    );
    match saved {
        Some(s) => info!("settings (from flash): {}", s),
        None => info!("settings: none saved, radio stays OFF until configured"),
    }
    info!("type 'help' + Enter for commands");

    // Reset the chip, start the TCXO, calibrate, set the sync word.
    let mut lora = match LoRa::with_syncword(Sx126x::new(spi, iv, radio_cfg), settings::get().sync_word, Delay).await {
        Ok(l) => l,
        Err(e) => {
            error!("radio init failed: {:?}, rebooting", e);
            Timer::after_secs(3).await;
            cortex_m::peripheral::SCB::sys_reset();
        }
    };

    info!("boot: radio init ok");
    // From here on the node owns the radio and the board.
    loratool_core::run(&mut lora, &mut board, u32::from_le_bytes(seed)).await
}
