//! Console on UART0, which the Heltec V3 routes to its USB-C port through a
//! CP2102 USB-serial chip (shows up as /dev/ttyUSB* on Linux, 115200 baud).
//!
//! Logs: backend for the `log` crate. A call never blocks: it formats into a
//! stack buffer and pushes the bytes into a global `Pipe` (a fixed-size byte
//! ring buffer); the TX task drains it to the UART. If the pipe is full,
//! lines are dropped, so the radio loop is never slowed down by logging.
//!
//! Input: received bytes go to `loratool_core::host::Input` (KISS only:
//! configuration with tools/loratool.py, KISS / RNode modem).

use core::fmt::Write as _;
use embassy_futures::join::join3;
use embassy_futures::select::{Either, select};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::pipe::Pipe;
use esp_hal::Async;
use esp_hal::uart::Uart;
use loratool_core::rnode;
use loratool_core::host::Input;

// `CriticalSectionRawMutex` = safe to touch from any task or interrupt.
static OUT_PIPE: Pipe<CriticalSectionRawMutex, 4096> = Pipe::new();

/// Bytes received and not processed yet. `Input::feed` waits while the node
/// transmits, and the UART itself holds only 128 bytes (11 ms) without flow
/// control: room for a burst of packets from the host.
static IN_PIPE: Pipe<CriticalSectionRawMutex, 8192> = Pipe::new();

fn write_line(args: core::fmt::Arguments) {
    // In RNode mode the port carries only binary KISS frames.
    if rnode::console_active() {
        return;
    }
    // Fixed-capacity string on the stack (no heap), big enough for a full
    // 255-byte FRAME line (~580 chars); longer lines are truncated.
    let mut s: heapless::String<640> = heapless::String::new();
    let ms = embassy_time::Instant::now().as_millis();
    let _ = write!(s, "[{:>8}.{:03}] ", ms / 1000, ms % 1000);
    let _ = s.write_fmt(args);
    let _ = s.push_str("\r\n");
    // Whole line or nothing: a partial write would leave a cut-off line.
    if OUT_PIPE.free_capacity() >= s.len() {
        // `try_write_all`: `try_write` stops at the ring buffer's wrap point.
        let _ = OUT_PIPE.try_write_all(s.as_bytes());
    }
}

/// `log` crate backend. Info lines are printed as-is; other levels get a
/// prefix such as `WARN `.
struct Logger;

impl log::Log for Logger {
    fn enabled(&self, m: &log::Metadata) -> bool {
        // Only our own crates: the HAL logs at info level too.
        m.target().starts_with("loratool") || m.target().starts_with("heltec")
    }
    fn log(&self, r: &log::Record) {
        if !self.enabled(r.metadata()) {
            return;
        }
        if r.level() == log::Level::Info {
            write_line(*r.args());
        } else {
            write_line(format_args!("{} {}", r.level(), r.args()));
        }
    }
    fn flush(&self) {}
}

static LOGGER: Logger = Logger;

/// Install the logger. Call once, before the first `log::info!`.
pub fn init() {
    if log::set_logger(&LOGGER).is_ok() {
        log::set_max_level(log::LevelFilter::Info);
    }
}

/// Moves bytes both ways between the UART and the log pipe / KISS.
#[embassy_executor::task]
pub async fn uart_task(uart: Uart<'static, Async>) {
    let (mut rx, mut tx) = uart.split();
    let out = async {
        let mut buf = [0u8; 64];
        let mut kiss = [0u8; 64];
        loop {
            // Text logs, or binary KISS frames when a host drives the
            // board as an RNode (logs are discarded then).
            let data = match select(OUT_PIPE.read(&mut buf), rnode::HOST_OUT.read(&mut kiss)).await {
                Either::First(_) if rnode::console_active() => continue,
                Either::First(n) => &buf[..n],
                Either::Second(n) => &kiss[..n],
            };
            let n = data.len();
            let mut sent = 0;
            while sent < n {
                match tx.write_async(&data[sent..n]).await {
                    Ok(k) => sent += k,
                    Err(_) => break,
                }
            }
        }
    };
    let receive = async {
        let mut buf = [0u8; 64];
        loop {
            if let Ok(n) = rx.read_async(&mut buf).await {
                IN_PIPE.write_all(&buf[..n]).await;
            }
        }
    };
    let input = async {
        let mut buf = [0u8; 64];
        let mut input = Input::new();
        loop {
            let n = IN_PIPE.read(&mut buf).await;
            input.feed(&buf[..n]).await;
        }
    };
    join3(out, receive, input).await;
}
