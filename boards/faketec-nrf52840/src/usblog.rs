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
//! does the line editing and runs commands; this module only provides its
//! output (`shell::Console`).

use core::fmt::Write as _;
use embassy_futures::join::join3;
use embassy_futures::select::{Either3, select3};
use embassy_nrf::usb::Driver;
use embassy_nrf::usb::vbus_detect::HardwareVbusDetect;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::pipe::Pipe;
use embassy_time::Timer;
use embassy_usb::class::cdc_acm::{CdcAcmClass, State};
use embassy_usb::{Builder, Config};
use loratool_core::rnode;
use loratool_core::shell::{self, Shell};
use static_cell::StaticCell;

// `CriticalSectionRawMutex` = safe to touch from any task or interrupt
// (briefly disables interrupts while accessing the buffer).
pub static LOG_PIPE: Pipe<CriticalSectionRawMutex, 4096> = Pipe::new();

fn write_line(args: core::fmt::Arguments) {
    // In RNode mode the port carries only binary KISS frames.
    if rnode::active() {
        return;
    }
    // Fixed-capacity string on the stack (no heap in no_std). Lines longer
    // than 640 bytes (a full 255-byte FRAME line is ~580) are truncated.
    let mut s: heapless::String<640> = heapless::String::new();
    let ms = embassy_time::Instant::now().as_millis();
    let _ = write!(s, "[{:>8}.{:03}] ", ms / 1000, ms % 1000);
    let _ = s.write_fmt(args);
    let _ = s.push_str("\r\n");
    // Whole line or nothing: a partial write would leave a cut-off line.
    // (Dropped when the host isn't reading and the pipe is full.)
    if LOG_PIPE.free_capacity() >= s.len() {
        // `try_write_all`: `try_write` stops at the ring buffer's wrap point.
        let _ = LOG_PIPE.try_write_all(s.as_bytes());
    }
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

/// Shell output goes to the USB serial port. Hardware actions (save,
/// reboot, bootloader) are done by the node through `Board` (board.rs).
struct UsbConsole;

impl shell::Console for UsbConsole {
    /// Waits for room in the pipe: the user is at the terminal, so it's
    /// being read (unlike logs, which are dropped when the pipe is full).
    async fn write(&mut self, text: &str) {
        LOG_PIPE.write_all(text.as_bytes()).await;
    }
}

type UsbDriver = Driver<'static, HardwareVbusDetect>;

#[embassy_executor::task]
pub async fn usb_task(driver: UsbDriver) {
    // USB device descriptor: vendor/product IDs and the strings the host shows.
    // Adafruit VID + the RAK4630 PID, as the official RNode firmware on nRF52
    // uses: Android RNode apps (Columba) only open USB serial devices whose
    // IDs they know. The Faketec's bootloader uses Adafruit's VID too.
    let mut config = Config::new(0x239A, 0x8029);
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
        let mut kiss = [0u8; 64];
        loop {
            tx.wait_connection().await;
            // Text (logs, shell) waits until a program opens the port (DTR),
            // then a bit more: a Linux tty starts in "echo" mode until the
            // program switches it to raw, and anything we sent meanwhile would
            // be echoed back to us as if typed, garbling the first command.
            // Meanwhile logs queue up in the pipe (and drop when full).
            // RNode frames go out regardless, for hosts that talk to the port
            // without raising DTR (an RNode host uses the port in raw mode, so
            // the echo problem doesn't apply). The official RNode firmware on
            // nRF52 drops all output while DTR is low.
            let mut text_ok = false;
            if ctrl.dtr() {
                Timer::after_millis(300).await;
                text_ok = true;
            }
            loop {
                let text = async {
                    if text_ok { LOG_PIPE.read(&mut buf).await } else { core::future::pending().await }
                };
                let n = match select3(text, rnode::HOST_OUT.read(&mut kiss), ctrl.control_changed()).await {
                    // In RNode mode the port carries only KISS frames.
                    Either3::First(_) if rnode::active() => continue,
                    Either3::First(n) => &buf[..n],
                    Either3::Second(n) => &kiss[..n],
                    Either3::Third(()) if ctrl.dtr() && !text_ok => {
                        Timer::after_millis(300).await;
                        text_ok = true;
                        continue;
                    }
                    Either3::Third(()) if !ctrl.dtr() && text_ok => {
                        // Port closed: a host in RNode mode is gone.
                        text_ok = false;
                        rnode::host_disconnected();
                        continue;
                    }
                    Either3::Third(()) => continue,
                };
                if tx.write_packet(n).await.is_err() {
                    break;
                }
            }
        }
    };

    // Typed bytes go straight to the core shell, which does the rest.
    let in_fut = async {
        let mut pkt = [0u8; 64];
        let mut sh = Shell::new();
        let mut console = UsbConsole;
        loop {
            rx.wait_connection().await;
            while let Ok(n) = rx.read_packet(&mut pkt).await {
                sh.feed(&pkt[..n], &mut console).await;
            }
        }
    };

    // Run the USB stack and both directions concurrently inside this one task.
    join3(usb.run(), out_fut, in_fut).await;
}
