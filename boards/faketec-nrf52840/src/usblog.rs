//! Text logging over USB CDC-ACM (shows up as /dev/ttyACM* on Linux).
//! Also: 1200-baud touch -> reboot into the UF2 bootloader.
//!
//! Design: this module is the backend for the standard `log` crate facade, so
//! `log::info!()` etc. work from any crate (including `repeater-core`). A call
//! never blocks: it formats into a stack buffer and pushes the bytes into a
//! global `Pipe` (a fixed-size byte ring buffer). The USB task drains the pipe to the host. If nobody is
//! reading, the pipe fills and new lines are dropped, so the radio loop is
//! never slowed down by logging.

use core::fmt::Write as _;
use embassy_futures::join::join3;
use embassy_nrf::usb::Driver;
use embassy_nrf::usb::vbus_detect::HardwareVbusDetect;
use embassy_nrf::pac;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::pipe::Pipe;
use embassy_usb::class::cdc_acm::{CdcAcmClass, State};
use embassy_usb::{Builder, Config};
use static_cell::StaticCell;

// `CriticalSectionRawMutex` = safe to touch from any task or interrupt
// (briefly disables interrupts while accessing the buffer).
pub static LOG_PIPE: Pipe<CriticalSectionRawMutex, 4096> = Pipe::new();

/// Adafruit nRF52 bootloader: if this value is in the GPREGRET register
/// (a register that survives a soft reset) the bootloader stays in UF2 mode.
const DFU_MAGIC_UF2_RESET: u32 = 0x57;

fn write_line(args: core::fmt::Arguments) {
    // Fixed-capacity string on the stack (no heap in no_std). Lines longer
    // than 256 bytes are truncated.
    let mut s: heapless::String<256> = heapless::String::new();
    let ms = embassy_time::Instant::now().as_millis();
    let _ = write!(s, "[{:>8}.{:03}] ", ms / 1000, ms % 1000);
    let _ = s.write_fmt(args);
    let _ = s.push_str("\r\n");
    // Drop the line if the host isn't reading and the pipe is full.
    let _ = LOG_PIPE.try_write(s.as_bytes());
}

/// `log` crate backend. Info lines are printed as-is; other levels get a
/// prefix such as `WARN `.
struct UsbLogger;

impl log::Log for UsbLogger {
    fn enabled(&self, _: &log::Metadata) -> bool {
        true
    }
    fn log(&self, r: &log::Record) {
        if r.level() == log::Level::Info {
            write_line(*r.args());
        } else {
            write_line(format_args!("{} {}", r.level(), r.args()));
        }
    }
    fn flush(&self) {}
}

static LOGGER: UsbLogger = UsbLogger;

/// Install the logger. Call once, before the first `log::info!`.
pub fn init() {
    if log::set_logger(&LOGGER).is_ok() {
        log::set_max_level(log::LevelFilter::Info);
    }
}

type UsbDriver = Driver<'static, HardwareVbusDetect>;

#[embassy_executor::task]
pub async fn usb_task(driver: UsbDriver) {
    // USB device descriptor: vendor/product IDs and the strings the host shows.
    let mut config = Config::new(0x1209, 0x0001); // pid.codes test VID/PID
    config.manufacturer = Some("lora-repeater");
    config.product = Some("LoRa blind repeater");
    config.serial_number = Some("0001");
    config.max_power = 100;
    config.max_packet_size_0 = 64;

    // Buffers the USB stack keeps for its whole life, so they must be
    // `'static`. `StaticCell` gives a `&'static mut` to a static, once,
    // without `unsafe` (a second `init` would panic).
    static CFG: StaticCell<[u8; 256]> = StaticCell::new();
    static BOS: StaticCell<[u8; 256]> = StaticCell::new();
    static MSOS: StaticCell<[u8; 256]> = StaticCell::new();
    static CTRL: StaticCell<[u8; 64]> = StaticCell::new();
    static STATE: StaticCell<State> = StaticCell::new();

    let mut builder = Builder::new(
        driver,
        config,
        CFG.init([0; 256]),
        BOS.init([0; 256]),
        MSOS.init([0; 256]),
        CTRL.init([0; 64]),
    );
    // CDC-ACM = the standard "USB serial port" class; no driver needed on the host.
    let class = CdcAcmClass::new(&mut builder, STATE.init(State::new()), 64);
    let mut usb = builder.build();

    // Split into: sender (device -> host), receiver (host -> device, only
    // used here to read the baud rate), and control-line change events.
    let (mut tx, rx, ctrl) = class.split_with_control();

    // Copy log bytes to the host, max 64 bytes per USB packet.
    let log_fut = async {
        let mut buf = [0u8; 64];
        loop {
            tx.wait_connection().await;
            loop {
                let n = LOG_PIPE.read(&mut buf).await;
                if tx.write_packet(&buf[..n]).await.is_err() {
                    break;
                }
            }
        }
    };

    // Arduino-style "1200 baud touch": when the host opens the port at 1200
    // baud and closes it (DTR drops), reboot into the bootloader so a new
    // firmware can be flashed without pressing reset. E.g.:
    //   stty -F /dev/ttyACM0 1200
    // (Not confirmed working on this board yet; double-tap reset always works.)
    let touch_fut = async {
        loop {
            ctrl.control_changed().await;
            let is_1200 = rx.line_coding().data_rate() == 1200;
            if is_1200 && !ctrl.dtr() {
                pac::POWER.gpregret().write(|w| w.set_gpregret(DFU_MAGIC_UF2_RESET as u8));
                embassy_time::Timer::after_millis(50).await;
                cortex_m::peripheral::SCB::sys_reset();
            }
        }
    };

    // Run the USB stack and both helpers concurrently inside this one task.
    join3(usb.run(), log_fut, touch_fut).await;
}
