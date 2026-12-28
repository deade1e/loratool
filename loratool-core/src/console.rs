//! Text logs for the board's console: the backend for the `log` crate.
//!
//! A call never blocks: it formats into a stack buffer and pushes the bytes
//! into [`LOG_OUT`], which the board's console task sends out. If nobody is
//! reading, the pipe fills and new lines are dropped, so the radio loop is
//! never slowed down by logging.

use crate::rnode;
use core::fmt::Write as _;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::pipe::Pipe;

/// Log text to send out (`CriticalSectionRawMutex`: safe to touch from any
/// task or interrupt).
pub static LOG_OUT: Pipe<CriticalSectionRawMutex, 4096> = Pipe::new();

/// Info lines are printed as-is; other levels get a prefix such as `WARN `.
pub struct Logger {
    wanted: fn(&str) -> bool,
}

impl Logger {
    /// `wanted`: log lines from this module path?
    pub const fn new(wanted: fn(&str) -> bool) -> Self {
        Self { wanted }
    }

    /// Install it. Call once, before the first `log::info!`.
    pub fn init(&'static self) {
        if log::set_logger(self).is_ok() {
            log::set_max_level(log::LevelFilter::Info);
        }
    }
}

impl log::Log for Logger {
    fn enabled(&self, m: &log::Metadata) -> bool {
        (self.wanted)(m.target())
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

fn write_line(args: core::fmt::Arguments) {
    // In RNode mode the port carries only binary KISS frames.
    if rnode::console_active() {
        return;
    }
    // On the stack (no heap in no_std); longer lines are cut.
    let mut s: heapless::String<640> = heapless::String::new();
    let ms = embassy_time::Instant::now().as_millis();
    let _ = write!(s, "[{:>8}.{:03}] ", ms / 1000, ms % 1000);
    let _ = s.write_fmt(args);
    let _ = s.push_str("\r\n");
    // Whole line or nothing: a partial write would leave a cut-off line.
    // `try_write_all`: `try_write` stops at the ring buffer's wrap point.
    if LOG_OUT.free_capacity() >= s.len() {
        let _ = LOG_OUT.try_write_all(s.as_bytes());
    }
}
