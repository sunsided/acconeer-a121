//! Message framing on a link: commands out, decoded messages in, server logs kept.

use std::collections::VecDeque;
use std::io::{BufRead, BufReader, Read};

use serde_json::{Map, Value};

use super::protocol::{self, Message, ServerLog};
use super::{Error, Link};

/// Largest accepted header line, in bytes. Setup answers with calibration data are a few KiB.
const MAX_HEADER_BYTES: usize = 64 * 1024;

/// Largest accepted payload, in bytes. One full sensor buffer is 16 KiB.
const MAX_PAYLOAD_BYTES: usize = 1024 * 1024;

/// Largest number of log messages to skip while the client waits for an answer.
const MAX_SKIPPED_MESSAGES: usize = 10_000;

/// Largest number of server log lines kept for [`Stream::take_logs`]. Older lines drop out.
pub const MAX_KEPT_LOGS: usize = 256;

/// Part of a module name that marks the logs of the Exploration Server itself.
///
/// The Python tool leaves these logs out of the error context: they repeat the error.
const EXPLORATION_SERVER_MODULE: &str = "exploration_server";

/// A link with message framing and a log buffer.
pub struct Stream<L: Link> {
    /// The buffered link. Writes go to the inner link directly.
    reader: BufReader<L>,
    /// The most recent server log lines, oldest first. At most [`MAX_KEPT_LOGS`] entries.
    logs: VecDeque<ServerLog>,
    /// Text of the most recent `ERROR` log of a module other than the Exploration Server.
    ///
    /// [`Stream::receive`] appends it to server errors. [`Stream::clear_error_context`]
    /// resets it.
    last_error_log: Option<String>,
}

impl<L: Link> Stream<L> {
    /// Wraps a link that has no buffered input.
    pub fn new(link: L) -> Self {
        Self {
            reader: BufReader::new(link),
            logs: VecDeque::new(),
            last_error_log: None,
        }
    }

    /// Returns the link for settings changes. Do not read from it: input can be buffered.
    pub fn link_mut(&mut self) -> &mut L {
        self.reader.get_mut()
    }

    /// Returns the link. Buffered input is lost.
    pub fn into_inner(self) -> L {
        self.reader.into_inner()
    }

    /// Removes and returns the kept server log lines, oldest first.
    pub fn take_logs(&mut self) -> Vec<ServerLog> {
        self.logs.drain(..).collect()
    }

    /// Forgets the error log that [`Stream::receive`] appends to server errors.
    pub fn clear_error_context(&mut self) {
        self.last_error_log = None;
    }

    /// Writes one command line and flushes it.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Io`] if the link fails.
    pub fn send(&mut self, line: &[u8]) -> Result<(), Error> {
        let inner = self.reader.get_mut();
        inner.write_all(line)?;
        inner.flush()?;

        Ok(())
    }

    /// Reads messages until one is not a log line.
    ///
    /// Log lines go into the log buffer.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Server`] for a server error, with the most recent error log as
    /// context. Returns [`Error::Protocol`] for an empty result: the server then streams
    /// without a session that the client knows (the Python tool also fails). Returns
    /// framing and link errors.
    pub fn receive(&mut self) -> Result<Message, Error> {
        for _ in 0..MAX_SKIPPED_MESSAGES {
            match read_message(&mut self.reader)? {
                Message::Log(log) => self.keep_log(log),
                Message::Error(text) => return Err(self.server_error(text)),
                Message::EmptyResult => {
                    return Err(Error::Protocol(
                        "empty result: the server streams without a set-up session".into(),
                    ));
                }
                message => return Ok(message),
            }
        }

        Err(Error::Protocol("too many log messages".into()))
    }

    /// Adds a log line to the buffer and notes it if it is error context.
    fn keep_log(&mut self, log: ServerLog) {
        if log.level == "ERROR" && !log.module.contains(EXPLORATION_SERVER_MODULE) {
            self.last_error_log = Some(log.log.clone());
        }

        if self.logs.len() == MAX_KEPT_LOGS {
            self.logs.pop_front();
        }

        self.logs.push_back(log);
    }

    /// Builds the error for a server error message, with the error context appended.
    fn server_error(&self, text: String) -> Error {
        match &self.last_error_log {
            Some(log) => Error::Server(format!("{text} ({log})")),
            None => Error::Server(text),
        }
    }
}

/// Reads one header line and its payload, then decodes them.
fn read_message<L: Link>(reader: &mut BufReader<L>) -> Result<Message, Error> {
    let line = read_header_line(reader)?;
    let header: Map<String, Value> = serde_json::from_slice(&line)?;

    let payload = match header.get("payload_size") {
        None => Vec::new(),
        Some(size) => read_payload(reader, size)?,
    };

    protocol::parse(header, payload)
}

/// Reads one header line, bounded by [`MAX_HEADER_BYTES`]. The newline stays in the line.
fn read_header_line<L: Link>(reader: &mut BufReader<L>) -> Result<Vec<u8>, Error> {
    let mut line = Vec::new();
    let limit = u64::try_from(MAX_HEADER_BYTES).expect("64 KiB fits into u64") + 1;
    reader.by_ref().take(limit).read_until(b'\n', &mut line)?;

    if line.last() == Some(&b'\n') {
        return Ok(line);
    }

    if line.len() > MAX_HEADER_BYTES {
        return Err(Error::HeaderTooLong {
            limit: MAX_HEADER_BYTES,
        });
    }

    Err(Error::Disconnected)
}

/// Reads a payload of the size the header announces, bounded by [`MAX_PAYLOAD_BYTES`].
fn read_payload<L: Link>(reader: &mut BufReader<L>, size: &Value) -> Result<Vec<u8>, Error> {
    let size = size
        .as_u64()
        .ok_or_else(|| Error::Protocol(format!("invalid payload_size {size}")))?;
    let length = usize::try_from(size)
        .ok()
        .filter(|&n| n <= MAX_PAYLOAD_BYTES)
        .ok_or(Error::PayloadTooLarge {
            size,
            limit: MAX_PAYLOAD_BYTES,
        })?;

    let mut payload = vec![0; length];
    reader.read_exact(&mut payload)?;

    Ok(payload)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::{self, Cursor, Write};

    /// A link that replays fixed input and drops output.
    struct Replay(Cursor<Vec<u8>>);

    impl Read for Replay {
        fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
            self.0.read(buf)
        }
    }

    impl Write for Replay {
        fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
            Ok(buf.len())
        }

        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    impl Link for Replay {}

    /// Returns a stream that replays `lines`, one header per entry.
    fn stream(lines: &[&str]) -> Stream<Replay> {
        let text = lines.join("\n") + "\n";
        Stream::new(Replay(Cursor::new(text.into_bytes())))
    }

    /// Returns a log header line.
    fn log(level: &str, module: &str, text: &str) -> String {
        format!(
            r#"{{"status":"log","level":"{level}","timestamp":1,"module":"{module}","log":"{text}"}}"#
        )
    }

    #[test]
    fn server_error_gets_the_last_foreign_error_log() {
        let lines = [
            log("ERROR", "rss", "first"),
            log("ERROR", "sensor", "sensor fault"),
            log("ERROR", "exploration_server", "setup failed"),
            log("INFO", "rss", "info"),
            r#"{"status":"error","message":"setup failed"}"#.to_owned(),
        ];
        let lines: Vec<&str> = lines.iter().map(String::as_str).collect();
        let mut stream = stream(&lines);

        let error = stream.receive().unwrap_err();
        assert!(
            matches!(&error, Error::Server(text) if text == "setup failed (sensor fault)"),
            "{error:?}"
        );
        let modules: Vec<String> = stream.take_logs().into_iter().map(|l| l.module).collect();
        assert_eq!(modules, ["rss", "sensor", "exploration_server", "rss"]);
        assert_eq!(stream.take_logs(), Vec::<ServerLog>::new());
    }

    #[test]
    fn server_error_without_context() {
        let mut stream = stream(&[
            &log("ERROR", "rss", "old"),
            r#"{"status":"start"}"#,
            r#"{"status":"error","message":"bad"}"#,
        ]);
        assert!(matches!(stream.receive(), Ok(Message::Started)));
        stream.clear_error_context();
        assert!(matches!(stream.receive(), Err(Error::Server(text)) if text == "bad"));
    }

    #[test]
    fn log_buffer_is_bounded() {
        let line = log("INFO", "rss", "x");
        let mut lines = vec![line.as_str(); MAX_KEPT_LOGS + 5];
        lines.push(r#"{"status":"start"}"#);
        let mut stream = stream(&lines);

        assert!(matches!(stream.receive(), Ok(Message::Started)));
        assert_eq!(stream.take_logs().len(), MAX_KEPT_LOGS);
    }

    #[test]
    fn empty_result_is_an_error() {
        let mut stream = stream(&[r#"{"result_info":[],"payload_size":0}"#]);
        assert!(matches!(stream.receive(), Err(Error::Protocol(_))));
    }
}
