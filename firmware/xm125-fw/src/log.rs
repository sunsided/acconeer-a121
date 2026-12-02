//! Log messages to the host: their encoding, their buffer, and where they may go out.
//!
//! The server sends log output as Exploration protocol log messages, one JSON line each,
//! in the shape of the stock server:
//!
//! ```text
//! {"status":"log","level":"INFO","timestamp":1234,"module":"rss","log":"text"}
//! ```
//!
//! The `timestamp` is in milliseconds since boot. A log line must never go into the middle
//! of a header line or into the binary payload of a result. The firmware therefore keeps
//! log lines in a [`Buffer`] and writes them out only at a message boundary, which
//! [`Framer`] tracks:
//!
//! ```mermaid
//! flowchart LR
//!     rss[RSS log callback] --> buffer[Buffer]
//!     fw[firmware events] --> buffer
//!     buffer -->|before the next header line| uart[host UART]
//!     header[header line] --> uart
//!     payload[result payload] --> uart
//! ```

use core::fmt::{self, Write};

use crate::response::{Escaped, string};

/// Module name of the log messages of the firmware itself.
pub const FIRMWARE_MODULE: &str = "xm125-fw";

/// Level of a log message, from the most to the least important.
///
/// The order is the filter order: a filter at one level passes that level and the
/// levels before it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Level {
    /// A failure.
    Error,
    /// A problem that the firmware continues after.
    Warning,
    /// An important event, for example startup or a calibration.
    Info,
    /// Details for debugging.
    Debug,
}

impl Level {
    /// Returns the level name that the Exploration protocol uses.
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Error => "ERROR",
            Self::Warning => "WARNING",
            Self::Info => "INFO",
            Self::Debug => "DEBUG",
        }
    }
}

/// Writes one log message line, newline included.
///
/// `module` and `message` are escaped for JSON.
///
/// # Errors
///
/// Returns the error of the writer.
pub fn write(
    w: &mut impl Write,
    level: Level,
    timestamp_ms: u32,
    module: &str,
    message: fmt::Arguments<'_>,
) -> fmt::Result {
    write!(
        w,
        "{{\"status\":\"log\",\"level\":\"{}\",\"timestamp\":{timestamp_ms},\"module\":",
        level.as_str()
    )?;
    string(w, module)?;
    w.write_str(",\"log\":\"")?;
    Escaped(&mut *w).write_fmt(message)?;
    w.write_str("\"}\n")
}

/// Complete log lines that wait for a message boundary.
///
/// The capacity `N` is in bytes. A line that does not fit is dropped and counted;
/// [`Buffer::write_to`] reports the count. Memory use is fixed: `N` bytes plus a few words.
///
/// The buffer has no level filter: an empty buffer is all zeros, so a `static` buffer
/// takes no flash for its initial value. Filter before [`Buffer::push`].
#[derive(Debug)]
pub struct Buffer<const N: usize> {
    /// The encoded log lines, each with its newline. Never holds a partial line.
    lines: heapless::String<N>,
    /// Number of lines dropped because the buffer was full.
    dropped: u32,
}

impl<const N: usize> Default for Buffer<N> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const N: usize> Buffer<N> {
    /// Returns an empty buffer.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            lines: heapless::String::new(),
            dropped: 0,
        }
    }

    /// Encodes a log line and adds it.
    ///
    /// A line that does not fit is dropped and counted.
    pub fn push(
        &mut self,
        level: Level,
        timestamp_ms: u32,
        module: &str,
        message: fmt::Arguments<'_>,
    ) {
        let length = self.lines.len();
        if write(&mut self.lines, level, timestamp_ms, module, message).is_err() {
            self.lines.truncate(length);
            self.dropped = self.dropped.saturating_add(1);
        }
    }

    /// Returns the waiting lines and leaves an empty buffer.
    #[must_use]
    pub fn take(&mut self) -> Self {
        core::mem::take(self)
    }

    /// Writes the lines, then a warning line with the drop count if lines were dropped.
    ///
    /// # Errors
    ///
    /// Returns the error of the writer.
    pub fn write_to(&self, w: &mut impl Write, timestamp_ms: u32) -> fmt::Result {
        w.write_str(&self.lines)?;
        if self.dropped == 0 {
            return Ok(());
        }

        write(
            w,
            Level::Warning,
            timestamp_ms,
            FIRMWARE_MODULE,
            format_args!("{} log lines dropped: log buffer full", self.dropped),
        )
    }
}

/// Tracks the line boundaries of the header text, so log lines go out only between
/// messages.
///
/// Write all header text through [`Framer::write_header`]. Write the binary payload of a
/// result directly to the link, right after its header line and before the next header
/// text. The payload then always stays in one piece: the next log lines go out with the
/// next header, after the payload.
#[derive(Debug, Default, Clone, Copy)]
pub struct Framer {
    /// The last header text did not end with a newline: a header line is open.
    in_line: bool,
}

impl Framer {
    /// Returns a framer at a message boundary.
    #[must_use]
    pub const fn new() -> Self {
        Self { in_line: false }
    }

    /// Writes header `text` to `w`. If `text` starts a new line, `pending` writes the
    /// waiting log lines first.
    ///
    /// # Errors
    ///
    /// Returns the error of `pending` or of the writer.
    pub fn write_header<W: Write>(
        &mut self,
        w: &mut W,
        text: &str,
        pending: impl FnOnce(&mut W) -> fmt::Result,
    ) -> fmt::Result {
        if text.is_empty() {
            return Ok(());
        }

        if !self.in_line {
            pending(w)?;
        }

        w.write_str(text)?;
        self.in_line = !text.ends_with('\n');

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn message_is_valid_json_with_escapes() {
        let mut line = String::new();
        let text = "a \"quoted\" \\ path\n\ttab \u{1}";
        write(
            &mut line,
            Level::Warning,
            42,
            "rss\"x",
            format_args!("{text}"),
        )
        .unwrap();

        assert!(line.ends_with("\"}\n"));
        assert_eq!(line.matches('\n').count(), 1, "one line only: {line}");
        let value: serde_json::Value = serde_json::from_str(&line).unwrap();
        assert_eq!(value["status"], "log");
        assert_eq!(value["level"], "WARNING");
        assert_eq!(value["timestamp"], 42);
        assert_eq!(value["module"], "rss\"x");
        assert_eq!(value["log"], text);
    }

    #[test]
    fn level_names() {
        let names = [Level::Error, Level::Warning, Level::Info, Level::Debug].map(Level::as_str);
        assert_eq!(names, ["ERROR", "WARNING", "INFO", "DEBUG"]);
    }

    #[test]
    fn full_buffer_drops_whole_lines_and_reports() {
        let mut buffer = Buffer::<160>::new();
        buffer.push(Level::Info, 1, "m", format_args!("first"));
        buffer.push(Level::Info, 2, "m", format_args!("{}", "x".repeat(200)));
        buffer.push(Level::Info, 3, "m", format_args!("second"));

        let mut out = String::new();
        buffer.take().write_to(&mut out, 4).unwrap();
        let logs: Vec<serde_json::Value> = out
            .lines()
            .map(|line| serde_json::from_str(line).unwrap())
            .collect();
        let texts: Vec<&str> = logs
            .iter()
            .map(|log| log["log"].as_str().unwrap())
            .collect();
        assert_eq!(
            texts,
            ["first", "second", "1 log lines dropped: log buffer full"]
        );
        assert_eq!(logs[2]["level"], "WARNING");
    }

    #[test]
    fn take_empties_the_buffer() {
        let mut buffer = Buffer::<256>::new();
        buffer.push(Level::Info, 1, "m", format_args!("once"));
        let _first = buffer.take();

        let mut out = String::new();
        buffer.take().write_to(&mut out, 2).unwrap();
        assert!(out.is_empty(), "{out}");
    }

    #[test]
    fn framer_flushes_only_before_a_new_line() {
        let mut out = String::new();
        let mut framer = Framer::new();
        let mut flushes = 0;
        let mut header = |out: &mut String, text: &str| {
            framer
                .write_header(out, text, |out| {
                    flushes += 1;
                    out.write_str("<log>\n")
                })
                .unwrap();
        };

        header(&mut out, "{\"a\":");
        header(&mut out, "1}\n");
        header(&mut out, "{\"b\":2}\n");
        header(&mut out, "");

        assert_eq!(out, "<log>\n{\"a\":1}\n<log>\n{\"b\":2}\n");
        assert_eq!(flushes, 2);
    }
}
