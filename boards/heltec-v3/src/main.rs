//! Heltec WiFi LoRa 32 V3 (ESP32-S3 + SX1262) board crate.
//!
//! Everything ESP32-specific lives here: clocks and the Embassy runtime
//! (esp-rtos), pins, SPI, UART console, battery ADC, watchdog, flash. The
//! node itself is `loratool-core`.
//!
//! Build/flash (inside the FHS environment, see fhs.nix):
//!   . ~/export-esp.sh && cargo run --release     # builds, flashes, opens the monitor

// No standard library and no normal `fn main`: the entry point comes from
// `esp_rtos::main` below.
#![no_std]
#![no_main]

mod board;
mod console;

use board::*;
use embassy_executor::Spawner;
use embassy_time::{Delay, with_timeout};
use embedded_hal_bus::spi::ExclusiveDevice;
use esp_hal::analog::adc::{Adc, AdcCalCurve, AdcConfig, Attenuation};
use esp_hal::gpio::{Input, InputConfig, Level, Output, OutputConfig, Pull};
use esp_hal::rng::{Trng, TrngSource};
use esp_hal::rtc_cntl::{Rtc, RwdtStage};
use esp_hal::spi::master::{Config as SpiConfig, Spi};
use esp_hal::system::Cpu;
use esp_hal::time::{Duration, Rate};
use esp_hal::timer::timg::TimerGroup;
use esp_hal::uart::{Config as UartConfig, Uart};
use esp_storage::FlashStorage;
use log::error;
use lora_phy::LoRa;
use lora_phy::iv::GenericSx126xInterfaceVariant;
use lora_phy::sx126x::{self, Sx1262, Sx126x, TcxoCtrlVoltage};
use loratool_core::config::RADIO_START_S;
use loratool_core::{Node, ble, settings, storage};
use esp_radio::ble::controller::BleConnector;
use trouble_host::prelude::ExternalController;

// App descriptor the ESP-IDF second-stage bootloader (written by espflash)
// checks before starting the firmware.
esp_bootloader_esp_idf::esp_app_desc!();

// No standard library, so we provide the panic handler: log and reboot.
#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    error!("PANIC: {}", info);
    // Give the UART a moment (~1 s busy wait), then reboot.
    let start = esp_hal::time::Instant::now();
    while start.elapsed() < Duration::from_millis(1000) {}
    esp_hal::system::software_reset()
}

/// Bluetooth. The controller is started only once it's enabled, since it
/// draws power from then on, even when turned off again (until a reboot).
#[embassy_executor::task]
async fn ble_task(bt: esp_hal::peripherals::BT<'static>) {
    ble::wait_enabled().await;
    match BleConnector::new(bt, Default::default()) {
        Ok(c) => ble::run(ExternalController::<_, 20>::new(c), node_id()).await,
        Err(e) => error!("bluetooth init failed: {:?}", e),
    }
}

#[esp_rtos::main]
async fn main(spawner: Spawner) {
    let mut p = esp_hal::init(esp_hal::Config::default());

    // Heap, used only by the Bluetooth controller.
    esp_alloc::heap_allocator!(size: 72 * 1024);

    // Embassy runtime: esp-rtos drives the executor and timers from TIMG0.
    let timg0 = TimerGroup::new(p.TIMG0);
    esp_rtos::start(timg0.timer0);

    // Hardware watchdog (RTC watchdog): reboots the chip unless the node's
    // main loop feeds it within WATCHDOG_TIMEOUT_S. Started first so a hang
    // during boot is covered too.
    let mut rtc = Rtc::new(p.RTC_TIMER);
    rtc.rwdt.set_timeout(RwdtStage::Stage0, Duration::from_secs(WATCHDOG_TIMEOUT_S));
    rtc.rwdt.enable();

    let reset_info = reset_info_at_boot(esp_hal::rtc_cntl::reset_reason(Cpu::ProCpu));

    // Console: UART0 on the CP2102 (USB-C), 115200 baud.
    console::init();
    // RNode mode reports an ESP32 to the host.
    loratool_core::rnode::set_platform(loratool_core::rnode::Platform::Esp32);
    let uart = Uart::new(p.UART0, UartConfig::default().with_baudrate(115_200))
        .unwrap()
        .with_tx(p.GPIO43)
        .with_rx(p.GPIO44)
        .into_async();
    spawner.spawn(console::uart_task(uart).unwrap());

    let mut flash = BoardFlash(FlashStorage::new(p.FLASH));
    storage::load(&mut flash);
    spawner.spawn(ble_task(p.BT).unwrap());

    // The RNG is only truly random with an entropy source: the ADC, borrowed
    // for this before the battery reading needs it.
    let identity = storage::load_or_make_identity(&mut flash, |secret| {
        let _source = TrngSource::new(p.RNG.reborrow(), p.ADC1.reborrow());
        // Must go before `_source`: dropped in reverse order.
        let trng = Trng::try_new().ok()?;
        trng.read(secret);
        Some(())
    })
    .await;

    // Random seed for the node's random delays.
    let seed = esp_hal::rng::Rng::new().random();

    // Battery: ADC1 on GPIO1 with the curve calibration (reads mV), divider
    // switched by GPIO37 whose enable level depends on the board revision.
    let idle = Input::new(p.GPIO37, InputConfig::default().with_pull(Pull::None)).level();
    let adc_ctrl_on = adc_ctrl_enable_level(idle);
    // SAFETY: the Input above was dropped; we re-take the same pin once.
    let adc_ctrl = Output::new(unsafe { esp_hal::peripherals::GPIO37::steal() }, idle, OutputConfig::default());
    let mut adc_cfg = AdcConfig::new();
    let batt = adc_cfg
        .enable_pin_with_cal::<_, AdcCalCurve<_>>(p.GPIO1, Attenuation::_2p5dB)
        .unwrap();
    let adc = Adc::new(p.ADC1, adc_cfg).unwrap();
    let temp = esp_hal::tsens::TemperatureSensor::new(p.TSENS, Default::default()).unwrap();

    let mut board = Heltec { adc, batt, adc_ctrl, adc_ctrl_on, temp, rtc, flash, reset: reset_info };

    // SX1262 control pins. NSS and RESET idle high (active low); DIO1 is the
    // interrupt line, pulled down until the chip drives it.
    let nss = Output::new(p.GPIO8, Level::High, OutputConfig::default());
    let mut reset = Output::new(p.GPIO12, Level::High, OutputConfig::default());
    let mut dio1 = Input::new(p.GPIO14, InputConfig::default().with_pull(Pull::Down));
    let mut busy = Input::new(p.GPIO13, InputConfig::default().with_pull(Pull::None));

    // SPI bus to the SX1262 at 8 MHz.
    let spi = Spi::new(p.SPI2, SpiConfig::default().with_frequency(Rate::from_mhz(8)))
        .unwrap()
        .with_sck(p.GPIO9)
        .with_mosi(p.GPIO10)
        .with_miso(p.GPIO11)
        .into_async();
    let mut spi = ExclusiveDevice::new(spi, nss, Delay).unwrap();

    let radio_cfg = || sx126x::Config {
        chip: Sx1262,
        tcxo_ctrl: Some(TcxoCtrlVoltage::Ctrl1V8),
        use_dcdc: true,
        rx_boost: true,
    };

    let mut node = Node::start(&mut board, seed, identity);
    loop {
        // No separate antenna-switch pins: the SX1262 drives the switch via DIO2.
        let iv = GenericSx126xInterfaceVariant::new(&mut reset, &mut dio1, &mut busy, None, None).unwrap();
        // Reset the chip, start the TCXO, calibrate, set the sync word.
        let start = LoRa::with_syncword(Sx126x::new(&mut spi, iv, radio_cfg()), settings::get().sync_word, Delay);
        let error = match with_timeout(embassy_time::Duration::from_secs(RADIO_START_S), start).await {
            // From here on the node owns the radio and the board.
            Ok(Ok(mut lora)) => loratool_core::run(&mut lora, &mut board, &mut node).await,
            Ok(Err(e)) => Some(e),
            Err(_) => None,
        };
        node.radio_failed(&mut board, error).await;
    }
}
