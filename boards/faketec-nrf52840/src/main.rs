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
use embassy_nrf::interrupt::{self, InterruptExt, Priority};
use embassy_nrf::{bind_interrupts, pac, peripherals, rng, saadc, spim, usb, wdt};
use embassy_time::{Delay, Duration, Timer, with_timeout};
use embedded_hal_bus::spi::ExclusiveDevice;
use log::{error, warn};
use lora_phy::LoRa;
use lora_phy::iv::GenericSx126xInterfaceVariant;
use lora_phy::sx126x::{self, Sx1262, Sx126x, TcxoCtrlVoltage};
use loratool_core::config::RADIO_START_S;
use loratool_core::{Node, ble, settings};
use nrf_mpsl::MultiprotocolServiceLayer;
use nrf_sdc::SoftdeviceController;
use static_cell::StaticCell;

// Hook hardware interrupt vectors to the Embassy drivers that need them.
// Each driver wakes its pending futures from its interrupt handler.
// (TWISPI1 is the SPI peripheral we use for the radio.)
bind_interrupts!(struct Irqs {
    TWISPI1 => spim::InterruptHandler<peripherals::TWISPI1>;
    USBD => usb::InterruptHandler<peripherals::USBD>;
    CLOCK_POWER => nrf_mpsl::ClockInterruptHandler, usb::vbus_detect::InterruptHandler;
    SAADC => saadc::InterruptHandler;
    // Bluetooth (MPSL): the last three run at the highest priority.
    EGU0_SWI0 => nrf_mpsl::LowPrioInterruptHandler;
    RADIO => nrf_mpsl::HighPrioInterruptHandler;
    TIMER0 => nrf_mpsl::HighPrioInterruptHandler;
    RTC0 => nrf_mpsl::HighPrioInterruptHandler;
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

#[embassy_executor::task]
async fn mpsl_task(mpsl: &'static MultiprotocolServiceLayer<'static>) -> ! {
    mpsl.run().await
}

#[embassy_executor::task]
async fn ble_task(controller: SoftdeviceController<'static>) {
    ble::run(controller, node_id()).await
}

/// Nordic's Bluetooth controller: one connection, full-size packets.
fn build_ble(
    p: nrf_sdc::Peripherals<'static>,
    rng: &'static mut rng::Rng<'static, embassy_nrf::mode::Blocking>,
    mpsl: &'static MultiprotocolServiceLayer<'static>,
) -> Result<SoftdeviceController<'static>, nrf_sdc::Error> {
    /// Largest link-layer packet (trouble's default buffer size) and how
    /// many are buffered each way.
    const PACKET: u16 = 251;
    const BUFFERS: u8 = 3;
    static MEM: StaticCell<nrf_sdc::Mem<8192>> = StaticCell::new();
    nrf_sdc::Builder::new()?
        .support_adv()
        .support_peripheral()
        .support_dle_peripheral()
        .peripheral_count(1)?
        .buffer_cfg(PACKET, PACKET, BUFFERS, BUFFERS)?
        .build(p, rng, mpsl, MEM.init(nrf_sdc::Mem::new()))
}

// Real entry point: Embassy sets up the executor and runs this as the first task.
#[embassy_executor::main]
async fn main(spawner: Spawner) {
    // Clocks: the 32 kHz clock (used by the timer) comes from the internal RC
    // oscillator, which avoids depending on the ProMicro's 32 kHz crystal.
    // The 32 MHz crystal is started through MPSL below.
    // `Debug::NotConfigured` = don't touch the chip's debug-lock (APPROTECT)
    // settings in UICR (on-chip config flash).
    let mut cfg = embassy_nrf::config::Config::default();
    cfg.lfclk_source = embassy_nrf::config::LfclkSource::InternalRC;
    cfg.debug = embassy_nrf::config::Debug::NotConfigured;
    // MPSL reserves the highest interrupt priority: all our drivers go lower.
    cfg.gpiote_interrupt_priority = Priority::P2;
    cfg.time_interrupt_priority = Priority::P2;
    let p = embassy_nrf::init(cfg);
    interrupt::TWISPI1.set_priority(Priority::P2);
    interrupt::USBD.set_priority(Priority::P2);
    interrupt::SAADC.set_priority(Priority::P2);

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

    // MPSL: Nordic's layer under the Bluetooth controller. Always running,
    // since it also owns the clocks, flash and temperature sensor. The RC
    // oscillator is recalibrated against the crystal as Nordic recommends.
    let lfclk = nrf_mpsl::raw::mpsl_clock_lfclk_cfg_t {
        source: nrf_mpsl::raw::MPSL_CLOCK_LF_SRC_RC as u8,
        rc_ctiv: nrf_mpsl::raw::MPSL_RECOMMENDED_RC_CTIV as u8,
        rc_temp_ctiv: nrf_mpsl::raw::MPSL_RECOMMENDED_RC_TEMP_CTIV as u8,
        accuracy_ppm: nrf_mpsl::raw::MPSL_DEFAULT_CLOCK_ACCURACY_PPM as u16,
        skip_wait_lfclk_started: nrf_mpsl::raw::MPSL_DEFAULT_SKIP_WAIT_LFCLK_STARTED != 0,
    };
    let mpsl_p = nrf_mpsl::Peripherals::new(p.RTC0, p.TIMER0, p.TEMP, p.PPI_CH19, p.PPI_CH30, p.PPI_CH31);
    static MPSL: StaticCell<MultiprotocolServiceLayer> = StaticCell::new();
    static SESSION: StaticCell<nrf_mpsl::SessionMem<1>> = StaticCell::new(); // for flash writes
    let mpsl: &'static MultiprotocolServiceLayer = MPSL.init(
        MultiprotocolServiceLayer::with_timeslots(mpsl_p, Irqs, lfclk, SESSION.init(nrf_mpsl::SessionMem::new()))
            .expect("MPSL"),
    );
    spawner.spawn(mpsl_task(mpsl).unwrap());
    // USB needs the precise external 32 MHz crystal.
    let hfclk = start_hfclk(mpsl).await;

    // Radio settings saved with `loratool.py`, else defaults.
    let mut flash = nrf_mpsl::Flash::take(mpsl, p.NVMC);
    let saved = load_settings(&mut flash);
    if let Some(s) = saved {
        let _ = settings::init(s);
    }
    if let Some(b) = load_ble(&mut flash) {
        ble::init(&b);
    }

    // USB serial for logs. VBUS detection = notice the cable being plugged.
    usblog::init();
    // RNode mode reports an nRF52 to the host.
    loratool_core::rnode::set_platform(loratool_core::rnode::Platform::Nrf52);
    let driver = Driver::new(p.USBD, Irqs, HardwareVbusDetect::new(Irqs));
    spawner.spawn(usblog::usb_task(driver).unwrap());
    if wdt_handle.is_none() {
        warn!("boot: watchdog NOT started (left running by the previous firmware), it will reboot us once");
    }

    // Seed for the repeater's random back-off, from the hardware RNG.
    static RNG: StaticCell<rng::Rng<'static, embassy_nrf::mode::Blocking>> = StaticCell::new();
    let hwrng = RNG.init(rng::Rng::new_blocking(p.RNG));
    let mut seed = [0u8; 4];
    hwrng.blocking_fill_bytes(&mut seed);
    let identity = load_or_make_identity(&mut flash, hwrng).await;

    // Bluetooth, which takes the RNG from here on. Silent unless enabled.
    let sdc_p = nrf_sdc::Peripherals::new(
        p.PPI_CH17, p.PPI_CH18, p.PPI_CH20, p.PPI_CH21, p.PPI_CH22, p.PPI_CH23, p.PPI_CH24, p.PPI_CH25, p.PPI_CH26,
        p.PPI_CH27, p.PPI_CH28, p.PPI_CH29,
    );
    match build_ble(sdc_p, hwrng, mpsl) {
        Ok(c) => spawner.spawn(ble_task(c).unwrap()),
        Err(e) => error!("bluetooth init failed: {:?}", e),
    }

    // Battery voltage on P0.31 (analog input 7) via the 2x 1M divider.
    // 8x oversampling averages out noise. The divider is high-impedance, so
    // the ADC needs a long acquisition time (40 us) to charge its sampling cap.
    let mut adc_cfg = saadc::Config::default();
    adc_cfg.oversample = saadc::Oversample::Over8x;
    let mut ch = saadc::ChannelConfig::single_ended(p.P0_31);
    ch.time = saadc::Time::_40US;
    let adc = saadc::Saadc::new(p.SAADC, Irqs, adc_cfg, [ch]);
    adc.calibrate().await;
    let mut board = Faketec { adc, mpsl, hfclk, wdt: wdt_handle, reset: reset_info, flash, identity };

    // ProMicro: P0.13 switches the external 3V3 rail. Turn it on and give the
    // radio a moment to power up. Kept in a variable so the pin isn't released.
    let _vext = Output::new(p.P0_13, Level::High, OutputDrive::Standard);
    Timer::after_millis(10).await;

    // Radio control pins. NSS (chip select) and RESET idle high (both active low).
    // DIO1 is the interrupt line: pulled down so it reads low until the chip drives it.
    let nss = Output::new(p.P1_13, Level::High, OutputDrive::Standard);
    let mut reset = Output::new(p.P0_09, Level::High, OutputDrive::Standard);
    let mut dio1 = Input::new(p.P0_10, Pull::Down);
    let mut busy = Input::new(p.P0_29, Pull::None);
    let mut rxen = Output::new(p.P0_17, Level::Low, OutputDrive::Standard);

    // SPI bus to the SX1262 at 8 MHz (chip max is 16 MHz).
    // `ExclusiveDevice` bundles bus + chip-select pin into one SPI "device".
    let mut spi_cfg = spim::Config::default();
    spi_cfg.frequency = spim::Frequency::M8;
    let spim = spim::Spim::new(p.TWISPI1, Irqs, p.P1_11, p.P0_02, p.P1_15, spi_cfg);
    let mut spi = ExclusiveDevice::new(spim, nss, Delay).unwrap();

    let radio_cfg = || sx126x::Config {
        chip: Sx1262,
        tcxo_ctrl: if TCXO_1V8 { Some(TcxoCtrlVoltage::Ctrl1V8) } else { None },
        use_dcdc: USE_DCDC,
        rx_boost: RX_BOOST,
    };

    let mut node = Node::start(&mut board, u32::from_le_bytes(seed));
    loop {
        // RXEN is given as the RX antenna-switch pin; TX switching is done by the
        // chip itself through DIO2, so no TX pin.
        let iv = GenericSx126xInterfaceVariant::new(&mut reset, &mut dio1, &mut busy, Some(&mut rxen), None).unwrap();
        // Reset the chip, start the TCXO, calibrate, set the sync word.
        let start = LoRa::with_syncword(Sx126x::new(&mut spi, iv, radio_cfg()), settings::get().sync_word, Delay);
        let error = match with_timeout(Duration::from_secs(RADIO_START_S), start).await {
            // From here on the node owns the radio and the board.
            Ok(Ok(mut lora)) => loratool_core::run(&mut lora, &mut board, &mut node).await,
            Ok(Err(e)) => Some(e),
            Err(_) => None,
        };
        node.radio_failed(&mut board, error).await;
    }
}
