//! USB serial (CDC-ACM, shows up as /dev/ttyACM* on Linux): logs out, command
//! shell in.
//!
//! Logs: this module is the backend for the standard `log` crate facade, so
//! `log::info!()` etc. work from any crate (including `loratool-core`). A call
//! never blocks: it formats into a stack buffer and pushes the bytes into a
//! global `Pipe` (a fixed-size byte ring buffer). The USB task drains the pipe
//! to the host. If nobody is reading, the pipe fills and new lines are
//! dropped, so the radio loop is never slowed down by logging.
//!
//! Shell: received bytes are passed to `loratool_core::shell::Shell`, which
//! does the line editing and runs commands; this module implements its
//! `Platform` trait (output, flash, reboot, bootloader).

use crate::board;
use core::fmt::Write as _;
use embassy_futures::join::join3;
use embassy_nrf::nvmc::Nvmc;
use embassy_nrf::pac;
use embassy_nrf::usb::Driver;
use embassy_nrf::usb::vbus_detect::HardwareVbusDetect;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::pipe::Pipe;
use embassy_time::Timer;
use embassy_usb::class::cdc_acm::{CdcAcmClass, State};
use embassy_usb::{Builder, Config};
use loratool_core::settings::Settings;
use loratool_core::shell::{self, Shell};
use static_cell::StaticCell;

// `CriticalSectionRawMutex` = safe to touch from any task or interrupt
// (briefly disables interrupts while accessing the buffer).
pub static LOG_PIPE: Pipe<CriticalSectionRawMutex, 4096> = Pipe::new();

/// Adafruit nRF52 bootloader: if this value is in the GPREGRET register
/// (a register that survives a soft reset) the bootloader stays in UF2 mode.
const DFU_MAGIC_UF2_RESET: u8 = 0x57;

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

/// What the core shell needs from this board: output on the USB serial
/// port, settings in flash, and the two kinds of reboot.
struct UsbShellPlatform {
    nvmc: Nvmc<'static>,
}

impl shell::Platform for UsbShellPlatform {
    /// Waits for room in the pipe: the user is at the terminal, so it's
    /// being read (unlike logs, which are dropped when the pipe is full).
    async fn write(&mut self, text: &str) {
        LOG_PIPE.write_all(text.as_bytes()).await;
    }

    fn save_settings(&mut self, s: &Settings) -> Result<(), ()> {
        board::save_settings(&mut self.nvmc, s)
    }

    fn reboot(&mut self) -> ! {
        cortex_m::peripheral::SCB::sys_reset()
    }

    /// The Adafruit UF2 bootloader stays in UF2 mode (NICENANO drive) when
    /// it finds this value in GPREGRET, a register that survives a reset.
    fn enter_bootloader(&mut self) -> ! {
        pac::POWER.gpregret().write(|w| w.set_gpregret(DFU_MAGIC_UF2_RESET));
        cortex_m::peripheral::SCB::sys_reset()
    }
}

type UsbDriver = Driver<'static, HardwareVbusDetect>;

#[embassy_executor::task]
pub async fn usb_task(driver: UsbDriver, nvmc: Nvmc<'static>) {
    // USB device descriptor: vendor/product IDs and the strings the host shows.
    let mut config = Config::new(0x1209, 0x0001); // pid.codes test VID/PID
    config.manufacturer = Some("loratool");
    config.product = Some("loratool");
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

    // Sender (device -> host) carries logs and shell output; receiver
    // (host -> device) carries typed commands; `ctrl` reports DTR (port open).
    let (mut tx, mut rx, ctrl) = class.split_with_control();

    // Copy log/shell bytes to the host, max 64 bytes per USB packet.
    let out_fut = async {
        let mut buf = [0u8; 64];
        loop {
            tx.wait_connection().await;
            // Wait until a program opens the port (DTR), then a bit more: a
            // Linux tty starts in "echo" mode until the program switches it to
            // raw, and anything we sent meanwhile would be echoed back to us as
            // if typed, garbling the first command.
            while !ctrl.dtr() {
                ctrl.control_changed().await;
            }
            Timer::after_millis(300).await;
            loop {
                let n = LOG_PIPE.read(&mut buf).await;
                if tx.write_packet(&buf[..n]).await.is_err() {
                    break;
                }
            }
        }
    };

    // Typed bytes go straight to the core shell, which does the rest.
    let in_fut = async {
        let mut pkt = [0u8; 64];
        let mut sh = Shell::new();
        let mut platform = UsbShellPlatform { nvmc };
        loop {
            rx.wait_connection().await;
            while let Ok(n) = rx.read_packet(&mut pkt).await {
                sh.feed(&pkt[..n], &mut platform).await;
            }
        }
    };

    // Run the USB stack and both directions concurrently inside this one task.
    join3(usb.run(), out_fut, in_fut).await;
}
