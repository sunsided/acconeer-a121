//! Errors of the Exploration Server client.

use std::io;

/// An error of the Exploration Server client.
///
/// After an [`Error::Io`] or a framing error, the byte stream can be out of step. Open
/// a new [`Client`](super::Client) to recover.
#[derive(Debug, thiserror::Error)]
pub enum Error {
    /// The link failed or timed out.
    #[error("link I/O failed: {0}")]
    Io(#[from] io::Error),
    /// The serial port could not be opened or configured.
    #[error("serial port failed: {0}")]
    Serial(#[from] serialport::Error),
    /// A header is not valid JSON, or a command could not be encoded.
    #[error("invalid JSON: {0}")]
    Json(#[from] serde_json::Error),
    /// A header line is longer than the limit.
    #[error("header is longer than {limit} bytes")]
    HeaderTooLong {
        /// The limit in bytes.
        limit: usize,
    },
    /// A payload is larger than the limit.
    #[error("payload of {size} bytes is larger than {limit} bytes")]
    PayloadTooLarge {
        /// The announced size in bytes.
        size: u64,
        /// The limit in bytes.
        limit: usize,
    },
    /// The link closed.
    #[error("link closed by the server")]
    Disconnected,
    /// The server reported an error.
    #[error("server error: {0}")]
    Server(String),
    /// The server sent a message that is not valid here.
    #[error("unexpected message: {0}")]
    Unexpected(String),
    /// The server sent a message that does not match the protocol.
    #[error("protocol violation: {0}")]
    Protocol(String),
    /// The session configuration (or a sensor configuration in it) is not valid.
    #[error("invalid session config: {0}")]
    Session(#[from] crate::SessionError),
    /// The operation needs a set-up session.
    #[error("no session is set up")]
    NoSession,
}
