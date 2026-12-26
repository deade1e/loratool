//! USB serial (CDC-ACM, shows up as /dev/ttyACM* on Linux): logs out, KISS
//! in (configuration with tools/loratool.py, KISS / RNode modem).
//!
//! Logs: this module is the backend for the standard `log` crate facade, so
//! `log::info!()` etc. work from any crate (including `loratool-core`). A call
//! never blocks: it formats into a stack buffer and pushes the bytes into a
//! global `Pipe` (a fixed-size byte ring buffer). The USB task drains the pipe
//! to the host. If nobody is reading, the pipe fills and new lines are
//! dropped, so the radio loop is never slowed down by logging.
//!
//! Input: received bytes are passed to `loratool_core::host::Input`.

use core::cell::Cell;
use core::fmt::Write as _;
use embassy_futures::join::join3;
use embassy_futures::select::{Either3, select3};
use embassy_nrf::usb::Driver;
use embassy_nrf::usb::vbus_detect::{HardwareVbusDetect, VbusDetect};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::pipe::Pipe;
use embassy_time::Timer;
use embassy_usb::class::cdc_acm::{CdcAcmClass, State};
use embassy_usb::{Builder, Config};
use loratool_core::rnode;
use loratool_core::host::Input;
use nrf_mpsl::{Hfclk, MultiprotocolServiceLayer};
use static_cell::StaticCell;

// `CriticalSectionRawMutex` = safe to touch from any task or interrupt
// (briefly disables interrupts while accessing the buffer).
pub static LOG_PIPE: Pipe<CriticalSectionRawMutex, 4096> = Pipe::new();

fn write_line(args: core::fmt::Arguments) {
    // In RNode mode the port carries only binary KISS frames.
    if rnode::console_active() {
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

/// USB cable detection that also runs the 32 MHz crystal: USB needs it, and
/// without a cable it would only waste power (Bluetooth starts it by itself).
pub struct UsbPower {
    vbus: HardwareVbusDetect,
    mpsl: &'static MultiprotocolServiceLayer<'static>,
    /// The crystal runs while this is held.
    crystal: Cell<Option<Hfclk>>,
}

impl UsbPower {
    pub fn new(vbus: HardwareVbusDetect, mpsl: &'static MultiprotocolServiceLayer<'static>) -> Self {
        Self { vbus, mpsl, crystal: Cell::new(None) }
    }
}

impl VbusDetect for UsbPower {
    /// The driver asks at every USB event, so also when the cable goes.
    fn is_usb_detected(&self) -> bool {
        let detected = self.vbus.is_usb_detected();
        if !detected {
            self.crystal.set(None);
        }
        detected
    }

    /// The driver shows up on the bus only after this.
    async fn wait_power_ready(&mut self) -> Result<(), ()> {
        self.vbus.wait_power_ready().await?;
        if self.crystal.get_mut().is_none() {
            self.crystal.set(Some(self.mpsl.request_hfclk().await.map_err(|_| ())?));
        }
        Hfclk::wait().await.map_err(|_| ())
    }
}

type UsbDriver = Driver<'static, UsbPower>;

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

    // Sender (device -> host) carries logs and KISS frames; receiver
    // (host -> device) carries KISS frames; `ctrl` reports DTR (port open).
    let (mut tx, mut rx, ctrl) = class.split_with_control();

    // Copy log / KISS bytes to the host, max 64 bytes per USB packet.
    let out_fut = async {
        let mut buf = [0u8; 64];
        let mut kiss = [0u8; 64];
        loop {
            tx.wait_connection().await;
            // Text logs wait until a program opens the port (DTR),
            // then a bit more: a Linux tty starts in "echo" mode until the
            // program switches it to raw, and anything we sent meanwhile would
            // be echoed back to us as input.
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
                    Either3::First(_) if rnode::console_active() => continue,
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
                // The host's driver holds back a full packet until a shorter
                // one follows: end those with an empty one.
                let full = n.len() == 64;
                if tx.write_packet(n).await.is_err() || (full && tx.write_packet(&[]).await.is_err()) {
                    // USB is gone (unplugged, or the bus was reset).
                    rnode::host_disconnected();
                    break;
                }
            }
        }
    };

    // Received bytes go straight to the core, which does the rest.
    let in_fut = async {
        let mut pkt = [0u8; 64];
        let mut input = Input::new();
        loop {
            rx.wait_connection().await;
            while let Ok(n) = rx.read_packet(&mut pkt).await {
                input.feed(&pkt[..n]).await;
            }
        }
    };

    // Run the USB stack and both directions concurrently inside this one task.
    join3(usb.run(), out_fut, in_fut).await;
}
