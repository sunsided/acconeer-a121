//! Frame sources: a live Exploration Server or a recording.

use std::net::TcpStream;
use std::path::Path;
use std::thread;
use std::time::{Duration, Instant};

use a121::exploration::{Client, Link, XM125_SENSOR_ID};
use a121::{Iq, Metadata, ResultInfo, SensorConfig, SessionConfig};
use serde::{Deserialize, Serialize};

use crate::Error;
use crate::detector::{DetectorSetup, Mode};
use crate::record::{self, Recording};

mod calibration;

/// Tick rate of the XM125 Exploration Server. Used if the server does not report one.
const DEFAULT_TICKS_PER_SECOND: u32 = 1000;

/// Longest pause between two replayed frames.
const MAX_REPLAY_GAP: Duration = Duration::from_secs(1);

/// The frames of one measurement: status and IQ points (sweep-major) of the first sensor
/// of each group, in group order. A source never returns an empty list.
pub type Frames = Vec<(ResultInfo, Vec<Iq>)>;

/// Everything needed to interpret the frames of a session.
///
/// The range-Doppler pipeline uses the first group only. The detectors and the recordings
/// use the first sensor of each group.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Setup {
    /// The session configuration. Holds one sensor or more.
    pub session: SessionConfig,
    /// The frame layout that the first sensor of the first group reported.
    pub metadata: Metadata,
    /// Number of [`ResultInfo::tick`] units per second.
    pub ticks_per_second: u32,
    /// The detector that processes the frames. `None` selects the range-Doppler pipeline.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub detector: Option<DetectorSetup>,
}

impl Setup {
    /// Returns the config of the first sensor in the first group.
    ///
    /// # Panics
    ///
    /// Panics if the session has no sensor. All constructors in this crate check that:
    /// the live source sets up one sensor, and [`record::open`] validates the session.
    #[must_use]
    pub fn config(&self) -> &SensorConfig {
        &self
            .session
            .first()
            .expect("a setup holds one sensor or more: checked by its constructors")
            .config
    }
}

/// A stream of frames with a fixed setup.
pub trait Source: Send {
    /// Returns the current setup.
    fn setup(&self) -> &Setup;

    /// Waits for the next measurement and returns one frame per group.
    ///
    /// # Errors
    ///
    /// Returns source-specific errors, for example link failures or a bad recording.
    fn next_frames(&mut self) -> Result<Frames, Error>;

    /// Applies a new sensor configuration or detector.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Unsupported`] by default, and source-specific errors.
    fn reconfigure(&mut self, mode: &Mode) -> Result<(), Error> {
        let _ = mode;
        Err(Error::Unsupported("reconfiguration"))
    }

    /// Returns a short description, for example the port name.
    fn describe(&self) -> String;

    /// Returns the RSS version that the server reports. `None` by default and for
    /// recordings.
    fn rss_version(&self) -> Option<String> {
        None
    }
}

/// A live Exploration Server.
pub struct LiveSource<L: Link> {
    /// The connected client.
    client: Client<L>,
    /// The current setup.
    setup: Setup,
    /// Port name or address.
    name: String,
}

impl LiveSource<Box<dyn serialport::SerialPort>> {
    /// Opens a serial port, sets up `mode` and starts streaming.
    ///
    /// # Errors
    ///
    /// Returns connect, calibration, setup and start errors.
    pub fn open_serial(port: &str, mode: &Mode) -> Result<Self, Error> {
        Self::start(Client::open_serial(port)?, mode, port.into())
    }
}

impl LiveSource<TcpStream> {
    /// Connects to a TCP server, sets up `mode` and starts streaming.
    ///
    /// # Errors
    ///
    /// Returns connect, calibration, setup and start errors.
    pub fn open_tcp(address: &str, mode: &Mode) -> Result<Self, Error> {
        Self::start(Client::open_tcp(address)?, mode, address.into())
    }
}

impl<L: Link + Send> LiveSource<L> {
    /// Sets up `mode` on a connected client and starts streaming.
    fn start(mut client: Client<L>, mode: &Mode, name: String) -> Result<Self, Error> {
        let setup = start_mode(&mut client, mode)?;

        Ok(Self {
            client,
            setup,
            name,
        })
    }
}

/// Calibrates if the mode needs it, sets up the mode, starts streaming and returns the
/// setup.
fn start_mode<L: Link>(client: &mut Client<L>, mode: &Mode) -> Result<Setup, Error> {
    match mode {
        Mode::Sensor(config) => setup_and_start(client, config),
        Mode::Speed(config) => Ok(Setup {
            detector: Some(DetectorSetup::Speed {
                config: config.clone(),
            }),
            ..setup_and_start(client, &config.sensor_config()?)?
        }),
        Mode::Distance(config) => calibration::start_distance(client, config),
    }
}

/// Sets up `config`, starts streaming and returns the setup.
fn setup_and_start<L: Link>(client: &mut Client<L>, config: &SensorConfig) -> Result<Setup, Error> {
    let metadata = client.setup_single(config, None)?.clone();
    client.start()?;

    Ok(Setup {
        session: SessionConfig::single(XM125_SENSOR_ID, config.clone()),
        metadata,
        ticks_per_second: ticks_per_second(client),
        detector: None,
    })
}

/// Returns the tick rate that the server reports, or the XM125 default.
fn ticks_per_second<L: Link>(client: &Client<L>) -> u32 {
    client
        .system_info()
        .ticks_per_second()
        .unwrap_or(DEFAULT_TICKS_PER_SECOND)
}

impl<L: Link + Send> Source for LiveSource<L> {
    fn setup(&self) -> &Setup {
        &self.setup
    }

    fn next_frames(&mut self) -> Result<Frames, Error> {
        // A missing group would shift the group order, so it fails the measurement.
        self.client
            .next_measurement()?
            .into_groups()
            .into_iter()
            .map(|group| {
                group
                    .into_iter()
                    .next()
                    .map(a121::exploration::SensorResult::into_parts)
                    .ok_or_else(|| Error::Format("measurement with an empty group".into()))
            })
            .collect()
    }

    fn reconfigure(&mut self, mode: &Mode) -> Result<(), Error> {
        self.setup = start_mode(&mut self.client, mode)?;
        Ok(())
    }

    fn describe(&self) -> String {
        format!("live {}", self.name)
    }

    fn rss_version(&self) -> Option<String> {
        self.client.system_info().rss_version().map(String::from)
    }
}

/// A recording, replayed at the recorded frame rate.
pub struct ReplaySource {
    /// The recording reader.
    reader: Box<dyn Recording>,
    /// Starts again at the end of the recording.
    looping: bool,
    /// Tick of the previous frame and the time it was returned.
    previous: Option<(u32, Instant)>,
    /// File name.
    name: String,
}

impl ReplaySource {
    /// Opens a recording of any supported format, see [`record::open`].
    ///
    /// # Errors
    ///
    /// Returns the errors of [`record::open`].
    pub fn open(path: &Path, looping: bool) -> Result<Self, Error> {
        Ok(Self {
            reader: record::open(path)?,
            looping,
            previous: None,
            name: path.display().to_string(),
        })
    }

    /// Reads the next measurement, and starts again at the end if looping is enabled.
    fn read(&mut self) -> Result<Frames, Error> {
        match self.reader.next_frames() {
            Err(Error::EndOfRecording) if self.looping => {
                self.reader.rewind()?;
                self.previous = None;
                self.reader.next_frames()
            }
            other => other,
        }
    }

    /// Sleeps until the time of `tick`, relative to the previous frame.
    fn pace(&mut self, tick: u32) {
        let tps = self.reader.setup().ticks_per_second.max(1);

        if let Some((previous_tick, previous_time)) = self.previous {
            let ticks = tick.wrapping_sub(previous_tick);
            let gap =
                Duration::from_secs_f64(f64::from(ticks) / f64::from(tps)).min(MAX_REPLAY_GAP);
            let due = previous_time + gap;
            thread::sleep(due.saturating_duration_since(Instant::now()));
        }

        self.previous = Some((tick, Instant::now()));
    }
}

impl Source for ReplaySource {
    fn setup(&self) -> &Setup {
        self.reader.setup()
    }

    fn next_frames(&mut self) -> Result<Frames, Error> {
        let frames = self.read()?;
        if let Some((info, _)) = frames.first() {
            self.pace(info.tick);
        }

        Ok(frames)
    }

    fn describe(&self) -> String {
        format!("replay {}", self.name)
    }
}

#[cfg(test)]
impl Setup {
    /// Builds a setup with synthetic metadata for tests.
    pub(crate) fn offline(config: SensorConfig, ticks_per_second: u32) -> Self {
        let sweep = config.sweep_points();
        let mut offsets = a121::metadata::SubsweepValues::new();
        let mut lengths = a121::metadata::SubsweepValues::new();
        let mut offset = 0;
        for subsweep in &config.subsweeps {
            offsets.push(offset).expect("at most 4 subsweeps");
            lengths
                .push(u32::from(subsweep.num_points))
                .expect("at most 4 subsweeps");
            offset += u32::from(subsweep.num_points);
        }

        Self {
            metadata: Metadata {
                frame_data_length: config.frame_points(),
                sweep_data_length: sweep,
                subsweep_data_offset: offsets,
                subsweep_data_length: lengths,
                calibration_temperature: 25,
                base_step_length_m: a121::APPROX_BASE_STEP_LENGTH_M,
                max_sweep_rate: 1000.0,
                high_speed_mode: None,
                tick_period_us: 0,
            },
            session: SessionConfig::single(XM125_SENSOR_ID, config),
            ticks_per_second,
            detector: None,
        }
    }
}
