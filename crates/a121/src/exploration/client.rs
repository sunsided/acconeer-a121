//! Session handling on top of the message framing.

use std::net::{TcpStream, ToSocketAddrs};
use std::time::Duration;

use crate::{Metadata, SensorConfig, SessionConfig, TickUnwrapper};

use super::measurement::{Measurement, check_metadata, decode_measurement};
use super::protocol::{CalibrationInfo, Message, SensorInfo, ServerLog};
use super::stream::Stream;
use super::version::Features;
use super::{DEFAULT_BAUDRATE, DEFAULT_TIMEOUT, Error, Link, SystemInfo, XM125_SENSOR_ID, wire};

/// Duration of the UART break that resets the server (pyserial default).
const BREAK_DURATION: Duration = Duration::from_millis(250);

/// Wait after the break until the server accepts commands (Python tool value).
const BREAK_RECOVERY: Duration = Duration::from_secs(1);

/// Largest number of stale results to drop while the client waits for the stop answer.
const MAX_DRAINED_RESULTS: usize = 10_000;

/// Longest link timeout that [`stream_timeout`] returns. Bounds absurd (tiny) update rates.
const MAX_STREAM_TIMEOUT: Duration = Duration::from_secs(24 * 60 * 60);

/// State of a set-up session.
#[derive(Debug)]
struct Session {
    /// The validated session config.
    config: SessionConfig,
    /// Frame layout per group and sensor from the setup answer. Same shape as `config`.
    metadata: Vec<Vec<Metadata>>,
    /// Calibration results from the setup answer, one per sensor.
    calibrations: Vec<CalibrationInfo>,
    /// `true` between [`Client::start`] and [`Client::stop`].
    streaming: bool,
}

/// A connection to an Exploration Server with one or more A121 sensors.
///
/// [`Client::setup`] takes a full [`SessionConfig`]. [`Client::setup_single`] is the short
/// path for one sensor, for example on an XM125.
///
/// # Examples
///
/// ```no_run
/// use a121::SensorConfig;
/// use a121::exploration::Client;
///
/// let mut client = Client::open_serial("/dev/ttyUSB0")?;
/// client.setup_single(&SensorConfig::default(), None)?;
/// client.start()?;
/// let measurement = client.next_measurement()?;
/// println!("{} sweeps", measurement.frame().num_sweeps());
/// client.stop()?;
/// # Ok::<(), a121::exploration::Error>(())
/// ```
pub struct Client<L: Link> {
    /// The link with message framing and the server log buffer.
    stream: Stream<L>,
    /// System information from the connect handshake.
    system_info: SystemInfo,
    /// Sensor list from the connect handshake. Entry 0 is sensor ID 1.
    sensors: Vec<SensorInfo>,
    /// Protocol features of the server, from its RSS version.
    features: Features,
    /// The set-up session, if any.
    session: Option<Session>,
    /// Unwrapper for the ticks of all measurements of this connection.
    ticks: TickUnwrapper,
}

impl Client<Box<dyn serialport::SerialPort>> {
    /// Opens a serial port, connects, and raises the baud rate to the server maximum.
    ///
    /// The port uses RTS/CTS flow control and a read timeout of [`DEFAULT_TIMEOUT`]. A UART
    /// break first resets the server to 115200 baud, like the Python tool does: a server left
    /// at a higher baud rate by an earlier session does not answer otherwise. Use
    /// [`Client::connect`] with an own port for other settings.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Serial`] if the port cannot be opened, and the errors of
    /// [`Client::connect`] and [`Client::set_baud_rate`].
    pub fn open_serial(path: &str) -> Result<Self, Error> {
        // The server UART drops bytes above 115200 baud without RTS/CTS (the Python tool enables it too).
        let mut port = serialport::new(path, DEFAULT_BAUDRATE)
            .flow_control(serialport::FlowControl::Hardware)
            .timeout(DEFAULT_TIMEOUT)
            .open()?;
        reset_with_break(port.as_mut())?;
        let mut client = Self::connect(port)?;

        if let Some(max) = client.system_info.max_baudrate()
            && max > DEFAULT_BAUDRATE
        {
            client.set_baud_rate(max)?;
        }

        Ok(client)
    }
}

impl Client<TcpStream> {
    /// Opens a TCP connection (the server listens on port 6110) and connects.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Io`] if the connection fails, and the errors of [`Client::connect`].
    pub fn open_tcp(address: impl ToSocketAddrs) -> Result<Self, Error> {
        let stream = TcpStream::connect(address)?;
        stream.set_read_timeout(Some(DEFAULT_TIMEOUT))?;
        stream.set_nodelay(true)?;

        Self::connect(stream)
    }
}

impl<L: Link> Client<L> {
    /// Connects over an open link, reads the system and sensor information, and checks them.
    ///
    /// # Errors
    ///
    /// - [`Error::Unsupported`] if the server is not for the A121 (`sensor` is not `a121`)
    ///   or its RSS version is 0.2.0 or older.
    /// - [`Error::Protocol`] if the RSS version is missing or not valid.
    /// - [`Error::NoSensor`] if the server reports no connected sensor.
    /// - Link errors, and [`Error::Unexpected`] for a wrong answer.
    pub fn connect(link: L) -> Result<Self, Error> {
        let mut stream = Stream::new(link);
        let system_info = request_system_info(&mut stream)?;
        let features = Features::of(system_info.parsed_rss_version()?)?;

        let sensors = request_sensor_info(&mut stream)?;
        if !sensors.iter().any(|sensor| sensor.connected) {
            return Err(Error::NoSensor);
        }

        Ok(Self {
            stream,
            system_info,
            sensors,
            features,
            session: None,
            ticks: TickUnwrapper::new(),
        })
    }

    /// Returns the system information from the connect handshake.
    #[must_use]
    pub fn system_info(&self) -> &SystemInfo {
        &self.system_info
    }

    /// Returns the sensor list from the connect handshake. Entry 0 is sensor ID 1.
    ///
    /// At least one sensor is connected: [`Client::connect`] checks it.
    #[must_use]
    pub fn sensor_info(&self) -> &[SensorInfo] {
        &self.sensors
    }

    /// Returns the metadata of the first sensor in the first group of the set-up session.
    #[must_use]
    pub fn metadata(&self) -> Option<&Metadata> {
        self.session_metadata()?.first()?.first()
    }

    /// Returns the metadata per group and sensor of the set-up session.
    ///
    /// The shape equals the groups of [`Client::session_config`].
    #[must_use]
    pub fn session_metadata(&self) -> Option<&[Vec<Metadata>]> {
        self.session.as_ref().map(|s| s.metadata.as_slice())
    }

    /// Returns the config of the set-up session.
    #[must_use]
    pub fn session_config(&self) -> Option<&SessionConfig> {
        self.session.as_ref().map(|s| &s.config)
    }

    /// Returns the calibration results of the set-up session, one per sensor.
    ///
    /// Empty without a session, or if the server sends no calibration. Store them and give
    /// them to [`Client::setup_with_calibrations`] to skip the calibration in a later setup.
    #[must_use]
    pub fn calibrations(&self) -> &[CalibrationInfo] {
        self.session
            .as_ref()
            .map_or(&[], |s| s.calibrations.as_slice())
    }

    /// Removes and returns the server log lines received so far, oldest first.
    ///
    /// The client keeps the most recent 256 lines. Older lines drop out.
    pub fn take_logs(&mut self) -> Vec<ServerLog> {
        self.stream.take_logs()
    }

    /// Changes the UART baud rate of the server, then of the link.
    ///
    /// The baud rate must be in `115200..=max_baudrate` of the system info. If the server
    /// does not report `max_baudrate`, only the lower bound applies.
    ///
    /// # Errors
    ///
    /// Returns [`Error::BaudRate`] for a baud rate out of range, link errors, and
    /// [`Error::Unexpected`] if the server does not confirm.
    pub fn set_baud_rate(&mut self, baud_rate: u32) -> Result<(), Error> {
        let max = self.system_info.max_baudrate().unwrap_or(u32::MAX);
        if !(DEFAULT_BAUDRATE..=max).contains(&baud_rate) {
            return Err(Error::BaudRate {
                baud_rate,
                min: DEFAULT_BAUDRATE,
                max,
            });
        }

        self.stream.send(&wire::set_uart_baudrate(baud_rate))?;
        match self.stream.receive()? {
            Message::BaudrateSet => {}
            other => return Err(unexpected(&other)),
        }

        self.stream.link_mut().set_baud_rate(baud_rate)?;

        Ok(())
    }

    /// Validates `session` and sets it up on the server. The server calibrates the sensors.
    ///
    /// Returns the metadata per group and sensor, in the shape of `session.groups`. A
    /// streaming session stops first.
    ///
    /// # Errors
    ///
    /// Returns the errors of [`Client::setup_with_calibrations`].
    pub fn setup(&mut self, session: &SessionConfig) -> Result<&[Vec<Metadata>], Error> {
        self.setup_with_calibrations(session, &[])
    }

    /// Sets up `session` like [`Client::setup`], but with stored calibration results.
    ///
    /// The server uses the given calibrations instead of a new calibration for their
    /// sensors. Get them from [`Client::calibrations`] after an earlier setup.
    ///
    /// # Errors
    ///
    /// - [`Error::Session`] for an invalid session config.
    /// - [`Error::Unsupported`] if the RSS version of the server does not support the
    ///   config (5.2 or 15.6 MHz PRF, IQ imbalance compensation) or calibration reuse.
    /// - [`Error::Server`] if the server rejects the setup.
    /// - [`Error::Protocol`] if the metadata does not match the session, and link errors.
    pub fn setup_with_calibrations(
        &mut self,
        session: &SessionConfig,
        calibrations: &[CalibrationInfo],
    ) -> Result<&[Vec<Metadata>], Error> {
        session.validate()?;
        self.features.check(session, !calibrations.is_empty())?;
        self.stop()?;
        self.session = None;

        let command = wire::setup(session, self.features, calibrations)?;
        self.stream.send(&command)?;
        let (metadata, calibrations) = match self.stream.receive()? {
            Message::Setup {
                metadata,
                calibrations,
            } => (metadata, calibrations),
            other => return Err(unexpected(&other)),
        };

        check_metadata(session, &metadata)?;
        let session = self.session.insert(Session {
            config: session.clone(),
            metadata,
            calibrations,
            streaming: false,
        });

        Ok(&session.metadata)
    }

    /// Sets up a session with only `config` on sensor [`XM125_SENSOR_ID`].
    ///
    /// `update_rate` limits the frame rate on the server side, in hertz. Returns the
    /// metadata of the sensor.
    ///
    /// # Errors
    ///
    /// Returns the errors of [`Client::setup`].
    ///
    /// # Panics
    ///
    /// Never. A single-sensor setup returns metadata for one sensor.
    pub fn setup_single(
        &mut self,
        config: &SensorConfig,
        update_rate: Option<f32>,
    ) -> Result<&Metadata, Error> {
        let session = SessionConfig {
            update_rate,
            ..SessionConfig::single(XM125_SENSOR_ID, config.clone())
        };
        let metadata = self.setup(&session)?;

        Ok(metadata
            .first()
            .and_then(|group| group.first())
            .expect("metadata has the shape of the session: checked in check_metadata"))
    }

    /// Starts streaming frames of the set-up session.
    ///
    /// The link read timeout becomes `max(1.5 × frame period + 1 s, 2 s)`, like in the
    /// Python tool, so slow sessions do not time out. [`Client::stop`] restores
    /// [`DEFAULT_TIMEOUT`].
    ///
    /// # Errors
    ///
    /// Returns [`Error::NoSession`] without a session, and link and protocol errors.
    pub fn start(&mut self) -> Result<(), Error> {
        let session = self.session.as_mut().ok_or(Error::NoSession)?;
        if session.streaming {
            return Ok(());
        }

        self.stream
            .link_mut()
            .set_timeout(stream_timeout(&session.config))?;
        self.stream.send(wire::start_streaming())?;
        match self.stream.receive()? {
            Message::Started => {}
            other => return Err(unexpected(&other)),
        }

        session.streaming = true;

        Ok(())
    }

    /// Waits for the next frame of a streaming session.
    ///
    /// # Errors
    ///
    /// Returns [`Error::NoSession`] if no session streams, [`Error::Protocol`] if the
    /// payload does not match the metadata or the server sends an empty result, and link
    /// errors (also on timeout).
    pub fn next_measurement(&mut self) -> Result<Measurement, Error> {
        let session = self.session.as_ref().ok_or(Error::NoSession)?;
        if !session.streaming {
            return Err(Error::NoSession);
        }

        match self.stream.receive()? {
            Message::Result {
                result_info,
                payload,
            } => decode_measurement(
                &session.config,
                &session.metadata,
                &result_info,
                &payload,
                &mut self.ticks,
            ),
            other => Err(unexpected(&other)),
        }
    }

    /// Stops streaming and drops the frames that are still in transit.
    ///
    /// Does nothing if no session streams. Restores the link timeout to
    /// [`DEFAULT_TIMEOUT`] and forgets the error log context, like the Python tool.
    ///
    /// # Errors
    ///
    /// Returns link and protocol errors.
    pub fn stop(&mut self) -> Result<(), Error> {
        let Some(session) = self.session.as_mut().filter(|s| s.streaming) else {
            return Ok(());
        };

        self.stream.send(wire::stop_streaming())?;
        for _ in 0..MAX_DRAINED_RESULTS {
            match self.stream.receive()? {
                Message::Stopped => {
                    session.streaming = false;
                    self.stream.link_mut().set_timeout(DEFAULT_TIMEOUT)?;
                    self.stream.clear_error_context();
                    return Ok(());
                }
                Message::Result { .. } => {}
                other => return Err(unexpected(&other)),
            }
        }

        Err(Error::Protocol("server did not confirm stop".into()))
    }

    /// Returns the link and drops the client. A streaming session keeps streaming.
    pub fn into_inner(self) -> L {
        self.stream.into_inner()
    }
}

/// Asks for the system information and checks that the server is for the A121.
fn request_system_info<L: Link>(stream: &mut Stream<L>) -> Result<SystemInfo, Error> {
    stream.send(wire::get_system_info())?;
    let system_info = match stream.receive()? {
        Message::SystemInfo(raw) => SystemInfo { raw },
        other => return Err(unexpected(&other)),
    };

    match system_info.sensor() {
        Some("a121") => Ok(system_info),
        other => Err(Error::Unsupported(format!(
            "wrong sensor version, expected a121 but got {other:?}"
        ))),
    }
}

/// Asks for the sensor list.
fn request_sensor_info<L: Link>(stream: &mut Stream<L>) -> Result<Vec<SensorInfo>, Error> {
    stream.send(wire::get_sensor_info())?;

    match stream.receive()? {
        Message::SensorInfo(infos) => Ok(infos),
        other => Err(unexpected(&other)),
    }
}

/// Sends a UART break, which resets the server, then waits and drops stale input.
fn reset_with_break(port: &mut dyn serialport::SerialPort) -> Result<(), Error> {
    port.set_break()?;
    std::thread::sleep(BREAK_DURATION);
    port.clear_break()?;
    std::thread::sleep(BREAK_RECOVERY);
    port.clear(serialport::ClearBuffer::Input)?;

    Ok(())
}

/// Returns the link read timeout for a streaming session.
///
/// The value is `max(1.5 × period + 1 s, DEFAULT_TIMEOUT)`, like in the Python tool. The
/// period is the longer of the update period and the frame duration estimate, capped at
/// [`MAX_STREAM_TIMEOUT`].
fn stream_timeout(config: &SessionConfig) -> Duration {
    let period = update_period_s(config).max(frame_duration_s(config));
    let timeout = Duration::try_from_secs_f64(1.5 * period + 1.0).unwrap_or(MAX_STREAM_TIMEOUT);

    timeout.clamp(DEFAULT_TIMEOUT, MAX_STREAM_TIMEOUT)
}

/// Returns `1 / update rate` in seconds, or 0 without a rate.
///
/// The rate is the session update rate, else the frame rate of a single-sensor session.
fn update_period_s(config: &SessionConfig) -> f64 {
    let single_sensor_rate = match config.groups.as_slice() {
        [group] if group.len() == 1 => group.first().and_then(|e| e.config.frame_rate),
        _ => None,
    };

    config
        .update_rate
        .or(single_sensor_rate)
        .filter(|rate| rate.is_finite() && *rate > 0.0)
        .map_or(0.0, |rate| 1.0 / f64::from(rate))
}

/// Returns an estimate of one update in seconds: per group, the slowest sensor frame.
///
/// shortcut: counts only `sweeps_per_frame / sweep_rate`, not the measured sweep time
/// that the Python tool models; add that model if fast sessions with long sweeps time out.
fn frame_duration_s(config: &SessionConfig) -> f64 {
    let frame = |sensor: &SensorConfig| {
        sensor
            .sweep_rate
            .filter(|rate| rate.is_finite() && *rate > 0.0)
            .map_or(0.0, |rate| {
                f64::from(sensor.sweeps_per_frame) / f64::from(rate)
            })
    };

    config
        .groups
        .iter()
        .map(|group| group.iter().map(|e| frame(&e.config)).fold(0.0, f64::max))
        .sum()
}

/// Builds the error for a message that is not valid in the current step.
fn unexpected(message: &Message) -> Error {
    Error::Unexpected(format!("{message:?}"))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Returns a single-sensor session with the given rates.
    fn session(update_rate: Option<f32>, frame_rate: Option<f32>) -> SessionConfig {
        let config = SensorConfig {
            frame_rate,
            ..SensorConfig::default()
        };
        SessionConfig {
            update_rate,
            ..SessionConfig::single(1, config)
        }
    }

    #[test]
    fn timeout_is_at_least_the_default() {
        assert_eq!(stream_timeout(&session(None, None)), DEFAULT_TIMEOUT);
        assert_eq!(stream_timeout(&session(Some(10.0), None)), DEFAULT_TIMEOUT);
    }

    #[test]
    fn timeout_grows_with_the_period() {
        assert_eq!(
            stream_timeout(&session(Some(0.5), None)),
            Duration::from_secs(4)
        );
        assert_eq!(
            stream_timeout(&session(None, Some(0.25))),
            Duration::from_secs(7)
        );
        assert_eq!(
            stream_timeout(&session(Some(1e-30), None)),
            MAX_STREAM_TIMEOUT
        );
    }

    #[test]
    fn timeout_follows_slow_sweeps() {
        let mut config = session(None, None);
        config.groups[0][0].config.sweeps_per_frame = 40;
        config.groups[0][0].config.sweep_rate = Some(10.0);
        assert_eq!(stream_timeout(&config), Duration::from_secs(7));
    }
}
