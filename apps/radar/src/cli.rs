//! Command line options that both apps share.

use std::path::PathBuf;

use crate::presets::Preset;
use crate::{Command, Error, LiveSource, PipelineConfig, ReplaySource, Session, Source};

/// Serial port used when no source option is given.
const DEFAULT_PORT: &str = "/dev/ttyUSB0";

/// Where frames come from and where they go.
#[derive(Debug, Clone, clap::Args)]
pub struct SourceArgs {
    /// Serial port of an Exploration Server (default: /dev/ttyUSB0).
    #[arg(long, conflicts_with_all = ["tcp", "replay"])]
    pub port: Option<String>,
    /// TCP address of an Exploration Server, for example 192.168.1.10:6110.
    #[arg(long, conflicts_with = "replay")]
    pub tcp: Option<String>,
    /// Replays a recording instead of a live sensor. Loops at the end. Reads `.a121rec`
    /// files, and exptool `.h5` files with the `h5` feature.
    #[arg(long)]
    pub replay: Option<PathBuf>,
    /// Sensor configuration or detector preset for live sources. A replay uses the
    /// setup of the recording.
    #[arg(long, value_enum, default_value_t = Preset::RangeDoppler)]
    pub preset: Preset,
    /// Records all frames into this file.
    #[arg(long)]
    pub record: Option<PathBuf>,
}

impl SourceArgs {
    /// Opens the selected source.
    ///
    /// # Errors
    ///
    /// Returns the open errors of the source.
    pub fn open(&self) -> Result<Box<dyn Source>, Error> {
        if let Some(path) = &self.replay {
            return Ok(Box::new(ReplaySource::open(path, true)?));
        }

        let mode = self.preset.mode();
        if let Some(address) = &self.tcp {
            return Ok(Box::new(LiveSource::open_tcp(address, &mode)?));
        }

        let port = self.port.as_deref().unwrap_or(DEFAULT_PORT);
        Ok(Box::new(LiveSource::open_serial(port, &mode)?))
    }

    /// Opens the source and starts a session, with recording if requested.
    ///
    /// # Errors
    ///
    /// Returns the errors of [`SourceArgs::open`].
    pub fn spawn(&self) -> Result<Session, Error> {
        let session = Session::spawn(self.open()?, PipelineConfig::default());

        if let Some(path) = &self.record {
            session.send(Command::StartRecording(path.clone()));
        }

        Ok(session)
    }
}
