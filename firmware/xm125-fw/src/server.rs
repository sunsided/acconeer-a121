//! The Exploration Server: command handling, sensor setup and the frame stream.
//!
//! ```mermaid
//! stateDiagram-v2
//!     [*] --> WaitForSetup: create sensor
//!     WaitForSetup --> Ready: setup (calibrate, prepare)
//!     Ready --> Streaming: start_streaming
//!     Streaming --> Ready: stop_streaming
//!     Streaming --> Streaming: frame (recalibrate if needed)
//!     Ready --> Ready: setup
//!     Streaming --> [*]: sensor error
//!     Ready --> [*]: sensor error
//! ```
//!
//! A sensor error sends an error message to the host. Then the server creates the sensor
//! again and waits for the next setup.

use core::convert::Infallible;
use core::fmt;

use a121::SensorConfig;
use a121_rss::{Error, Idle, Prepared, Rss, Sensor};
use embassy_stm32::gpio::{Input, Output};
use embassy_time::{Delay, Duration, Instant};
use xm125_fw::command::{Command, ParseError, SENSOR_ID, Setup};
use xm125_fw::response::{self, BYTES_PER_POINT, SystemInfo};

use crate::board::Pins;
use crate::link::{Link, MAX_BAUDRATE};

/// Number of [`a121::ResultInfo::tick`] units per second: the tick is a millisecond clock.
const TICKS_PER_SECOND: u32 = 1000;

/// Longest wait for one interrupt of the calibration, in milliseconds.
const CALIBRATION_TIMEOUT_MS: u32 = 1000;

/// Part of the measurement timeout that does not depend on the rates, in milliseconds.
const BASE_MEASURE_TIMEOUT_MS: u32 = 1000;

/// Longest duration that the rate-based timeouts and periods use, in milliseconds.
const MAX_DURATION_MS: f32 = 3_600_000.0;

/// The sensor without a config.
type IdleSensor<'a> = Sensor<'a, Output<'static>, Input<'static>, Delay, Idle>;

/// The sensor with a config.
type PreparedSensor<'a> = Sensor<'a, Output<'static>, Input<'static>, Delay, Prepared>;

/// What the session must do after a command.
enum Action {
    /// Nothing: the command is answered.
    None,
    /// Set up the sensor with a new config.
    Setup(Setup),
    /// Start the frame stream.
    Start,
    /// Stop the frame stream.
    Stop,
}

/// Serves the host until the power goes off.
///
/// Sensor errors go to the host as error messages; the server then starts again.
pub fn run(rss: &Rss, pins: &mut Pins, link: &mut Link, buffer: &mut [u8]) -> ! {
    loop {
        let Err(error) = serve(rss, pins, link, buffer);
        let text = ErrorText(error);
        defmt::error!("sensor error: {}", defmt::Display2Format(&text));
        reply(response::error(link, &text));
    }
}

/// The text of a sensor error for the host and the log.
///
/// It does not use the `Display` of [`Error`]: the config error text formats floats, and
/// the `core` float formatter does not fit into the flash (see `xm125_fw::decimal`). The
/// client checks the same config rules before it sends a setup.
struct ErrorText(Error);

impl fmt::Display for ErrorText {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.0 {
            Error::AlreadyInitialized => f.write_str("RSS is initialized already"),
            Error::Config(_) => f.write_str("invalid sensor config"),
            Error::InvalidParameter(name) => write!(f, "invalid detector parameter: {name}"),
            Error::Rss(operation) => write!(f, "RSS call failed: {operation:?}"),
            Error::Spi => f.write_str("SPI transfer failed"),
            Error::Pin => f.write_str("sensor pin failed"),
            Error::InterruptTimeout => f.write_str("sensor interrupt timeout"),
            Error::BufferMisaligned => f.write_str("buffer is not aligned to 8 bytes"),
            Error::BufferTooSmall {
                required,
                available,
            } => write!(
                f,
                "config needs {required} bytes of buffer, the firmware has {available}"
            ),
            Error::InvalidFrame => f.write_str("RSS returned an invalid frame"),
        }
    }
}

/// Creates the sensor and serves setups until a sensor call fails.
fn serve(
    rss: &Rss,
    pins: &mut Pins,
    link: &mut Link,
    buffer: &mut [u8],
) -> Result<Infallible, Error> {
    let mut sensor = Sensor::create(rss, u32::from(SENSOR_ID), pins)?;
    let mut setup = wait_for_setup(rss, link);

    loop {
        let session = Session::prepare(sensor, setup, buffer)?;
        reply(response::setup(link, session.sensor.metadata()));
        defmt::info!(
            "set up, {} points per frame",
            session.sensor.metadata().frame_data_length
        );

        (sensor, setup) = session.serve(rss, link, buffer)?;
    }
}

/// Answers commands until a setup arrives, and returns it.
fn wait_for_setup(rss: &Rss, link: &mut Link) -> Setup {
    loop {
        let received = link.read_command();
        match dispatch(rss, link, received) {
            Action::None => {}
            Action::Setup(setup) => return setup,
            Action::Start => reply(response::error(link, &"no session; send setup first")),
            Action::Stop => reply(response::stopped(link)),
        }
    }
}

/// Answers the commands that do not change the session, and returns the others.
fn dispatch(rss: &Rss, link: &mut Link, received: Result<Command, ParseError>) -> Action {
    let command = match received {
        Ok(command) => command,
        Err(error) => {
            reply(response::error(link, &error.message()));
            return Action::None;
        }
    };

    match command {
        Command::GetSystemInfo => reply(response::system_info(link, &system_info())),
        Command::GetSensorInfo => {
            let connected = rss.sensor_connected(u32::from(SENSOR_ID));
            reply(response::sensor_info(link, connected));
        }
        Command::SetUartBaudrate(baudrate) => set_baudrate(link, baudrate),
        Command::Setup(setup) => return Action::Setup(setup),
        Command::StartStreaming => return Action::Start,
        Command::StopStreaming => return Action::Stop,
    }

    Action::None
}

/// Returns the `get_system_info` content of this server.
fn system_info() -> SystemInfo<'static> {
    SystemInfo {
        rss_version: a121_rss::version(),
        hw: "xm125",
        sensor_count: 1,
        ticks_per_second: TICKS_PER_SECOND,
        max_baudrate: MAX_BAUDRATE,
    }
}

/// Confirms a baud rate change, then changes it. The answer goes out at the old rate.
fn set_baudrate(link: &mut Link, baudrate: u32) {
    if let Err(error) = Link::check_baudrate(baudrate) {
        reply(response::error(link, &error));
        return;
    }

    reply(response::baudrate_set(link));
    if let Err(error) = link.set_baudrate(baudrate) {
        defmt::error!("baud rate change failed: {}", defmt::Display2Format(&error));
    }
}

/// Logs a failed write of an answer. The UART writer never fails, so this is a guard only.
fn reply(result: fmt::Result) {
    if result.is_err() {
        defmt::warn!("answer not sent");
    }
}

/// A prepared sensor and the setup it runs.
struct Session<'a> {
    /// The sensor, prepared with `config`.
    sensor: PreparedSensor<'a>,
    /// The config, kept for a new prepare after a recalibration.
    config: SensorConfig,
    /// The shortest time between two frames, from the update rate. `None` sends frames
    /// as fast as the sensor measures them.
    frame_period: Option<Duration>,
    /// Longest wait for the interrupt of one frame, in milliseconds.
    measure_timeout_ms: u32,
    /// A measurement was started and not yet read.
    measuring: bool,
}

impl<'a> Session<'a> {
    /// Calibrates the sensor and prepares it with the config of `setup`.
    fn prepare(sensor: IdleSensor<'a>, setup: Setup, buffer: &mut [u8]) -> Result<Self, Error> {
        let sensor = calibrate_and_prepare(sensor, &setup.config, buffer)?;

        Ok(Self {
            sensor,
            measure_timeout_ms: measure_timeout_ms(&setup.config),
            frame_period: setup
                .update_rate
                .map(|rate| Duration::from_micros(seconds_to_us(1.0 / rate))),
            measuring: false,
            config: setup.config,
        })
    }

    /// Answers commands and streams frames until a new setup arrives.
    ///
    /// Returns the sensor without a config and the new setup.
    fn serve(
        mut self,
        rss: &Rss,
        link: &mut Link,
        buffer: &mut [u8],
    ) -> Result<(IdleSensor<'a>, Setup), Error> {
        let mut streaming = false;
        let mut next_frame = Instant::now();

        loop {
            if streaming && Instant::now() >= next_frame {
                if let Some(period) = self.frame_period {
                    // A fixed grid keeps the rate; slots missed while busy are skipped.
                    next_frame += period;
                    let now = Instant::now();
                    if next_frame < now {
                        next_frame = now + period;
                    }
                }
                self = self.stream_frame(link, buffer)?;
            }

            let received = if streaming {
                link.poll_command()
            } else {
                Some(link.read_command())
            };
            let Some(received) = received else {
                continue;
            };

            match dispatch(rss, link, received) {
                Action::None => {}
                Action::Setup(setup) => {
                    self.finish_measurement(buffer)?;
                    return Ok((self.sensor.into_idle(), setup));
                }
                Action::Start => {
                    streaming = true;
                    next_frame = Instant::now();
                    reply(response::started(link));
                }
                Action::Stop => {
                    streaming = false;
                    self.finish_measurement(buffer)?;
                    reply(response::stopped(link));
                }
            }
        }
    }

    /// Waits for and drops a measurement that was started ahead, so the sensor is idle.
    fn finish_measurement(&mut self, buffer: &mut [u8]) -> Result<(), Error> {
        if self.measuring {
            self.measuring = false;
            self.sensor.wait_for_interrupt(self.measure_timeout_ms)?;
            self.sensor.read(buffer)?;
        }

        Ok(())
    }

    /// Measures one frame and sends it. Recalibrates if the result asks for it.
    ///
    /// Without an update rate, the next measurement starts right after the read, before
    /// the frame goes out over the UART, so the sending time does not slow the sensor's
    /// frame rate down. `measure` does not touch `buffer`; only `read` does.
    fn stream_frame(mut self, link: &mut Link, buffer: &mut [u8]) -> Result<Self, Error> {
        if !self.measuring {
            self.sensor.measure()?;
        }
        self.sensor.wait_for_interrupt(self.measure_timeout_ms)?;
        let (mut info, frame) = self.sensor.read(buffer)?;
        info.tick = tick();
        self.measuring = self.frame_period.is_none() && !info.calibration_needed;
        if self.measuring {
            self.sensor.measure()?;
        }

        let points = frame.data();
        reply(response::result(
            link,
            &info,
            points.len().saturating_mul(BYTES_PER_POINT),
        ));
        link.write_iq(points);

        if !info.calibration_needed {
            return Ok(self);
        }

        defmt::info!("temperature changed: recalibrate");
        let sensor = calibrate_and_prepare(self.sensor.into_idle(), &self.config, buffer)?;

        Ok(Self { sensor, ..self })
    }
}

/// Calibrates the sensor, then prepares it with `config`.
fn calibrate_and_prepare<'a>(
    mut sensor: IdleSensor<'a>,
    config: &SensorConfig,
    buffer: &mut [u8],
) -> Result<PreparedSensor<'a>, Error> {
    let calibration = sensor.calibrate(buffer, CALIBRATION_TIMEOUT_MS)?;
    sensor.prepare(config, &calibration, buffer)
}

/// Returns the longest wait for one frame: a base time plus one frame period and the
/// duration of all sweeps of the frame.
fn measure_timeout_ms(config: &SensorConfig) -> u32 {
    let frame_s = config.frame_rate.map_or(0.0, |rate| 1.0 / rate);
    let sweeps_s = config
        .sweep_rate
        .map_or(0.0, |rate| f32::from(config.sweeps_per_frame) / rate);

    BASE_MEASURE_TIMEOUT_MS.saturating_add(seconds_to_ms(frame_s + sweeps_s))
}

/// Converts seconds to microseconds, clamped like [`seconds_to_ms`].
///
/// Keeps update rates above 1 kHz from truncating to a zero period.
fn seconds_to_us(seconds: f32) -> u64 {
    let us = (seconds * 1_000_000.0).clamp(0.0, MAX_DURATION_MS * 1000.0);
    if us.is_nan() {
        return 0;
    }

    #[expect(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "0 <= us <= MAX_DURATION_MS * 1000, checked above; fits into u64"
    )]
    let us = us as u64;

    us
}

/// Converts seconds to milliseconds, clamped to 0 to [`MAX_DURATION_MS`].
///
/// NaN and negative values give 0. The config validation rejects such rates before this
/// runs, so the clamp is a guard only.
fn seconds_to_ms(seconds: f32) -> u32 {
    let ms = (seconds * 1000.0).clamp(0.0, MAX_DURATION_MS);
    if ms.is_nan() {
        return 0;
    }

    #[expect(
        clippy::cast_possible_truncation,
        clippy::cast_sign_loss,
        reason = "0 <= ms <= MAX_DURATION_MS, checked above; fits into u32"
    )]
    let ms = ms as u32;

    ms
}

/// Returns the time since boot in milliseconds, wrapped to 32 bits.
fn tick() -> u32 {
    #[expect(
        clippy::cast_possible_truncation,
        reason = "the tick wraps at 2^32 ms by design; clients use wrapping deltas"
    )]
    let tick = Instant::now().as_millis() as u32;

    tick
}
