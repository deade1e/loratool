//! Console on UART0, which the Heltec V3 routes to its USB-C port through a
//! CP2102 USB-serial chip (shows up as /dev/ttyUSB* on Linux, 115200 baud).
//!
//! Logs: `loratool_core::console`; the TX task sends them out.
//!
//! Input: received bytes go to `loratool_core::host::Input` (KISS only:
//! configuration with tools/loratool.py, KISS / RNode modem).

use embassy_futures::join::join3;
use embassy_futures::select::{Either, select};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::pipe::Pipe;
use esp_hal::Async;
use esp_hal::uart::Uart;
use loratool_core::console::{LOG_OUT, Logger};
use loratool_core::rnode;
use loratool_core::host::Input;

/// Bytes received and not processed yet. `Input::feed` waits while the node
/// transmits, and the UART itself holds only 128 bytes (11 ms) without flow
/// control: room for a burst of packets from the host.
static IN_PIPE: Pipe<CriticalSectionRawMutex, 8192> = Pipe::new();

/// Only our own crates: the HAL logs at info level too.
static LOGGER: Logger = Logger::new(|target| target.starts_with("loratool") || target.starts_with("heltec"));

/// Install the logger. Call once, before the first `log::info!`.
pub fn init() {
    LOGGER.init();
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
            let data = match select(LOG_OUT.read(&mut buf), rnode::HOST_OUT.read(&mut kiss)).await {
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
