//! Command line options that both apps share.

use std::path::PathBuf;

use crate::presets::Preset;
use crate::{
    Command, DualSource, Error, LiveSource, PipelineConfig, ReplaySource, Session, Source,
};

/// Serial port used when no source option is given.
const DEFAULT_PORT: &str = "/dev/ttyUSB0";

/// Where frames come from and where they go.
#[derive(Debug, Clone, clap::Args)]
pub struct SourceArgs {
    /// Serial port of an Exploration Server (default: /dev/ttyUSB0).
    ///
    /// Give two ports (`--port A --port B`) for two XE125 boards, each with a single-sensor
    /// Exploration Server. They form one session: port A is sensor 1, port B is sensor 2.
    /// The frames are paired by host time; the two sensors are not hardware-synchronized.
    #[arg(long, num_args = 1, conflicts_with_all = ["tcp", "replay"])]
    pub port: Vec<String>,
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
    /// Distance between the centers of the two sensors, in meters. A session with two
    /// sensors (two ports, or the replay of their recording) shows their bilateration.
    #[arg(long, default_value_t = 0.1, value_parser = parse_sensor_spacing)]
    pub sensor_spacing: f64,
}

/// Parses `--sensor-spacing`: a finite distance greater than 0, in meters.
fn parse_sensor_spacing(text: &str) -> Result<f64, String> {
    let spacing: f64 = text.parse().map_err(|e| format!("{e}"))?;

    if spacing.is_finite() && spacing > 0.0 {
        Ok(spacing)
    } else {
        Err(format!("{spacing} is not a distance greater than 0"))
    }
}

impl SourceArgs {
    /// Opens the selected source.
    ///
    /// # Errors
    ///
    /// Returns the open errors of the source, and [`Error::Unsupported`] for more than two
    /// ports.
    pub fn open(&self) -> Result<Box<dyn Source>, Error> {
        if let Some(path) = &self.replay {
            return Ok(Box::new(ReplaySource::open(path, true)?));
        }

        let mode = self.preset.mode();
        if let Some(address) = &self.tcp {
            return Ok(Box::new(LiveSource::open_tcp(address, &mode)?));
        }

        match self.port.as_slice() {
            [] => Ok(Box::new(LiveSource::open_serial(DEFAULT_PORT, &mode)?)),
            [port] => Ok(Box::new(LiveSource::open_serial(port, &mode)?)),
            [left, right] => Ok(Box::new(DualSource::new(
                Box::new(LiveSource::open_serial(left, &mode)?),
                Box::new(LiveSource::open_serial(right, &mode)?),
            )?)),
            _ => Err(Error::Unsupported("more than two ports")),
        }
    }

    /// Returns the default pipeline parameters with the sensor spacing of the options.
    #[must_use]
    pub fn pipeline_config(&self) -> PipelineConfig {
        let mut config = PipelineConfig::default();
        config.bilateration.sensor_spacing_m = self.sensor_spacing;

        config
    }

    /// Opens the source and starts a session, with recording if requested.
    ///
    /// # Errors
    ///
    /// Returns the errors of [`SourceArgs::open`].
    pub fn spawn(&self) -> Result<Session, Error> {
        let session = Session::spawn(self.open()?, self.pipeline_config());

        if let Some(path) = &self.record {
            session.send(Command::StartRecording(path.clone()));
        }

        Ok(session)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sensor_spacing_must_be_finite_and_positive() {
        assert_eq!(parse_sensor_spacing("0.25"), Ok(0.25));

        for text in ["0", "-0.1", "NaN", "inf", "ten"] {
            assert!(parse_sensor_spacing(text).is_err(), "{text}");
        }
    }
}
