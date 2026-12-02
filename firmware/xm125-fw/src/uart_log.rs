//! The log to the host UART: one global buffer that the RSS log callback and the firmware
//! events fill, and that the link empties at message boundaries.
//!
//! The RSS log callback has no context argument, so the buffer is a global. The
//! firmware writes the waiting lines out before the next header line (see
//! [`xm125_fw::log::Framer`]) and never during a result payload.
//!
//! # Synchronization
//!
//! The buffer is in a `critical_section::Mutex`. The critical section covers only the
//! encoding of one line and the swap in [`write_pending`], never a UART write: a
//! blocking UART write can wait for CTS for a long time.

use core::cell::RefCell;
use core::fmt;

use critical_section::Mutex;
use xm125_fw::log::{Buffer, Level};

use crate::board;

/// Capacity of the log buffer in bytes: about 20 typical lines. Lines that do not fit
/// are dropped and counted.
pub const CAPACITY: usize = 2048;

/// The least important level that goes to the UART. Feature `uart-log-warning` keeps
/// only warnings and errors.
const LEVEL: Level = if cfg!(feature = "uart-log-warning") {
    Level::Warning
} else {
    Level::Info
};

/// The log lines that wait for a message boundary.
///
/// It is all zeros at start, so it takes RAM (`.bss`) but no flash.
static PENDING: Mutex<RefCell<Buffer<CAPACITY>>> = Mutex::new(RefCell::new(Buffer::new()));

/// Adds a log line for the host if `level` passes [`LEVEL`]. Does not log to defmt.
pub fn push(level: Level, module: &str, message: fmt::Arguments<'_>) {
    if level > LEVEL {
        return;
    }

    let timestamp_ms = board::millis();
    critical_section::with(|cs| {
        PENDING
            .borrow_ref_mut(cs)
            .push(level, timestamp_ms, module, message);
    });
}

/// Logs a firmware event over defmt and adds it as a log line for the host.
pub fn event(level: Level, module: &str, message: fmt::Arguments<'_>) {
    let text = defmt::Display2Format(&message);
    match level {
        Level::Error => defmt::error!("{=str}: {}", module, text),
        Level::Warning => defmt::warn!("{=str}: {}", module, text),
        Level::Info => defmt::info!("{=str}: {}", module, text),
        Level::Debug => defmt::debug!("{=str}: {}", module, text),
    }

    push(level, module, message);
}

/// Writes the waiting log lines to `w` and empties the buffer.
///
/// Call it only at a message boundary.
///
/// # Errors
///
/// Returns the error of the writer. The lines are gone then.
pub fn write_pending(w: &mut impl fmt::Write) -> fmt::Result {
    let pending = critical_section::with(|cs| PENDING.borrow_ref_mut(cs).take());
    pending.write_to(w, board::millis())
}
