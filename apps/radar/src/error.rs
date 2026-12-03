//! Errors of the radar core.

use std::io;

/// An error of a source, a recording or the session.
#[derive(Debug, thiserror::Error)]
pub enum Error {
    /// The Exploration Server client failed.
    #[error(transparent)]
    Exploration(#[from] a121::exploration::Error),
    /// A file operation failed.
    #[error("file I/O failed: {0}")]
    Io(#[from] io::Error),
    /// A recording file is not valid.
    #[error("invalid recording: {0}")]
    Format(String),
    /// The sensor configuration is not valid.
    #[error("invalid sensor config: {0}")]
    Config(#[from] a121::ConfigError),
    /// The source cannot do this, for example reconfigure a replay.
    #[error("{0} is not supported by this source")]
    Unsupported(&'static str),
    /// The distance detector failed, for example in a calibration step.
    #[error("distance detector: {0}")]
    Distance(#[from] a121_dsp::distance::DistanceError),
    /// The speed detector failed.
    #[error("speed detector: {0}")]
    Speed(#[from] a121_dsp::speed::SpeedError),
    /// The bilateration processor of a two-sensor session failed.
    #[error("bilateration: {0}")]
    Bilateration(#[from] a121_dsp::bilateration::BilaterationError),
    /// A part of the source stopped, for example the reader thread of one board of a
    /// [`DualSource`](crate::DualSource).
    #[error("source stopped: {0}")]
    Stopped(String),
    /// The HDF5 library failed to read an exptool recording.
    #[cfg(feature = "h5")]
    #[error("HDF5: {0}")]
    Hdf5(#[from] hdf5::Error),
    /// The recording has no more frames.
    #[error("end of recording")]
    EndOfRecording,
}
