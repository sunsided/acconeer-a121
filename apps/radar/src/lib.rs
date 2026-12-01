//! Shared core of the A121 radar apps (TUI and GUI).
//!
//! A [`Session`] runs a [`Source`] and a [`Pipeline`] on a background thread and
//! sends one [`View`] per frame to the UI:
//!
//! ```mermaid
//! flowchart LR
//!     Live[LiveSource: Exploration Server] --> Session
//!     Replay[ReplaySource: recording file] --> Session
//!     Session -- frames --> Recorder
//!     Session -- frames --> Pipeline
//!     Pipeline -- View --> UI
//!     UI -- Command --> Session
//! ```
#![forbid(unsafe_code)]

pub mod cli;
pub mod cluster;
pub mod colormap;
mod error;
pub mod pipeline;
pub mod presets;
pub mod record;
pub mod session;
pub mod source;
pub mod tracking;

pub use a121_dsp::Grid;
pub use a121_dsp::presence::PresenceResult;
pub use a121_dsp::sparse_iq::AmplitudeMethod;
pub use error::Error;
pub use pipeline::{Pipeline, PipelineConfig, Target, View};
pub use session::{Command, Event, Session};
pub use source::{LiveSource, ReplaySource, Setup, Source};
