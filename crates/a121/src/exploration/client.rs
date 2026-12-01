//! Session handling on top of the message framing.

use std::io::{BufRead, BufReader, Read};
use std::net::{TcpStream, ToSocketAddrs};
use std::time::Duration;

use crate::{Frame, Iq, Metadata, ResultInfo, SensorConfig, SessionConfig};
use serde_json::{Map, Value};

use super::protocol::{self, Message, SensorInfo};
use super::{DEFAULT_BAUDRATE, Error, Link, XM125_SENSOR_ID, wire};

/// Largest accepted header line, in bytes. Setup answers with calibration data are a few KiB.
const MAX_HEADER_BYTES: usize = 64 * 1024;

/// Largest accepted payload, in bytes. One full sensor buffer is 16 KiB.
const MAX_PAYLOAD_BYTES: usize = 1024 * 1024;

/// Duration of the UART break that resets the server (pyserial default).
const BREAK_DURATION: Duration = Duration::from_millis(250);

/// Wait after the break until the server accepts commands (Python tool value).
const BREAK_RECOVERY: Duration = Duration::from_secs(1);

/// Largest number of log or empty messages to skip while the client waits for an answer.
const MAX_SKIPPED_MESSAGES: usize = 10_000;

/// System information that the server reports on connect.
#[derive(Debug, Clone)]
pub struct SystemInfo {
    /// All keys as the server sends them. The key set depends on the server version.
    pub raw: Map<String, Value>,
}

impl SystemInfo {
    /// Returns the RSS (radar system software) version, for example `a121-v1.8.0`.
    #[must_use]
    pub fn rss_version(&self) -> Option<&str> {
        self.raw.get("rss_version").and_then(Value::as_str)
    }

    /// Returns the number of [`ResultInfo::tick`] units per second.
    #[must_use]
    pub fn ticks_per_second(&self) -> Option<u32> {
        let value = self.raw.get("ticks_per_second").and_then(Value::as_u64)?;
        u32::try_from(value).ok()
    }

    /// Returns the highest UART baud rate the server supports.
    #[must_use]
    pub fn max_baudrate(&self) -> Option<u32> {
        let value = self.raw.get("max_baudrate").and_then(Value::as_u64)?;
        u32::try_from(value).ok()
    }
}

/// The frame of one sensor in a measurement, with its status.
#[derive(Debug, Clone)]
pub struct SensorResult {
    /// ID of the sensor that measured the frame.
    pub sensor_id: u8,
    /// Status of the frame.
    pub info: ResultInfo,
    /// The IQ points in sweep-major order. The length is a multiple of `sweep_len`.
    data: Vec<Iq>,
    /// Number of points in one sweep. Never zero.
    sweep_len: usize,
}

impl SensorResult {
    /// Returns a `sweeps × points` view of the frame.
    ///
    /// # Panics
    ///
    /// Never. The decoder checks that the data holds whole sweeps.
    #[must_use]
    pub fn frame(&self) -> Frame<'_> {
        Frame::new(&self.data, self.sweep_len)
            .expect("data holds whole sweeps: checked in check_layout and split_payload")
    }

    /// Returns the status and the IQ points (sweep-major) without a copy.
    #[must_use]
    pub fn into_parts(self) -> (ResultInfo, Vec<Iq>) {
        (self.info, self.data)
    }
}

/// One measurement of a session: one frame per sensor and group.
///
/// The single-sensor accessors ([`Measurement::info`], [`Measurement::frame`] and
/// [`Measurement::into_parts`]) use the first sensor of the first group.
#[derive(Debug, Clone)]
pub struct Measurement {
    /// The frames in the group and sensor order of the session config. Never empty, and
    /// the first group is never empty.
    groups: Vec<Vec<SensorResult>>,
}

impl Measurement {
    /// Returns the frames per group, in the order of the session config.
    #[must_use]
    pub fn groups(&self) -> &[Vec<SensorResult>] {
        &self.groups
    }

    /// Returns the frame of the first sensor in the first group.
    ///
    /// # Panics
    ///
    /// Never. The decoder only builds measurements with a first sensor.
    #[must_use]
    pub fn first(&self) -> &SensorResult {
        self.groups
            .first()
            .and_then(|group| group.first())
            .expect("a measurement has a first sensor: checked in decode_measurement")
    }

    /// Returns the status of the first sensor in the first group.
    #[must_use]
    pub fn info(&self) -> &ResultInfo {
        &self.first().info
    }

    /// Returns a `sweeps × points` view of the frame of the first sensor in the first group.
    #[must_use]
    pub fn frame(&self) -> Frame<'_> {
        self.first().frame()
    }

    /// Returns the status and the IQ points of the first sensor in the first group.
    ///
    /// Drops the frames of all other sensors.
    ///
    /// # Panics
    ///
    /// Never. The decoder only builds measurements with a first sensor.
    #[must_use]
    pub fn into_parts(self) -> (ResultInfo, Vec<Iq>) {
        self.groups
            .into_iter()
            .next()
            .and_then(|group| group.into_iter().next())
            .expect("a measurement has a first sensor: checked in decode_measurement")
            .into_parts()
    }

    /// Returns the frames per group, in the order of the session config.
    #[must_use]
    pub fn into_groups(self) -> Vec<Vec<SensorResult>> {
        self.groups
    }
}

/// State of a set-up session.
#[derive(Debug)]
struct Session {
    /// The validated session config.
    config: SessionConfig,
    /// Frame layout per group and sensor from the setup answer. Same shape as `config`.
    metadata: Vec<Vec<Metadata>>,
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
    /// The buffered link. Writes go to the inner link directly.
    reader: BufReader<L>,
    /// System information from the connect handshake.
    system_info: SystemInfo,
    /// The set-up session, if any.
    session: Option<Session>,
}

impl Client<Box<dyn serialport::SerialPort>> {
    /// Opens a serial port, connects, and raises the baud rate to the server maximum.
    ///
    /// The port uses RTS/CTS flow control and a read timeout of 2 seconds. A UART break
    /// first resets the server to 115200 baud, like the Python tool does: a server left
    /// at a higher baud rate by an earlier session does not answer otherwise. Use [`Client::connect`] with an own port for other
    /// settings.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Serial`] if the port cannot be opened, and the errors of
    /// [`Client::connect`] and [`Client::set_baud_rate`].
    pub fn open_serial(path: &str) -> Result<Self, Error> {
        // The server UART drops bytes above 115200 baud without RTS/CTS (the Python tool enables it too).
        let mut port = serialport::new(path, DEFAULT_BAUDRATE)
            .flow_control(serialport::FlowControl::Hardware)
            .timeout(Duration::from_secs(2))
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
        stream.set_read_timeout(Some(Duration::from_secs(2)))?;
        stream.set_nodelay(true)?;

        Self::connect(stream)
    }
}

impl<L: Link> Client<L> {
    /// Connects over an open link and reads the system information.
    ///
    /// # Errors
    ///
    /// Returns an error if the link fails or the server does not answer with system info.
    pub fn connect(link: L) -> Result<Self, Error> {
        let mut reader = BufReader::new(link);
        send(&mut reader, wire::get_system_info())?;

        let raw = match receive(&mut reader)? {
            Message::SystemInfo(raw) => raw,
            other => return Err(unexpected(&other)),
        };

        Ok(Self {
            reader,
            system_info: SystemInfo { raw },
            session: None,
        })
    }

    /// Returns the system information from the connect handshake.
    #[must_use]
    pub fn system_info(&self) -> &SystemInfo {
        &self.system_info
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

    /// Asks the server for the sensor list. Entry 0 is sensor ID 1.
    ///
    /// # Errors
    ///
    /// Returns an error if the link fails or the server answers with another message.
    pub fn sensor_info(&mut self) -> Result<Vec<SensorInfo>, Error> {
        send(&mut self.reader, wire::get_sensor_info())?;

        match receive(&mut self.reader)? {
            Message::SensorInfo(infos) => Ok(infos),
            other => Err(unexpected(&other)),
        }
    }

    /// Changes the UART baud rate of the server, then of the link.
    ///
    /// # Errors
    ///
    /// Returns an error if the link fails or the server does not confirm.
    pub fn set_baud_rate(&mut self, baud_rate: u32) -> Result<(), Error> {
        send(&mut self.reader, &wire::set_uart_baudrate(baud_rate))?;

        match receive(&mut self.reader)? {
            Message::BaudrateSet => {}
            other => return Err(unexpected(&other)),
        }

        self.reader.get_mut().set_baud_rate(baud_rate)?;

        Ok(())
    }

    /// Validates `session` and sets it up on the server.
    ///
    /// Returns the metadata per group and sensor, in the shape of `session.groups`. A
    /// streaming session stops first.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Session`] for an invalid session config, [`Error::Server`] if the
    /// server rejects it, [`Error::Protocol`] if the metadata does not match the session,
    /// and link errors.
    pub fn setup(&mut self, session: &SessionConfig) -> Result<&[Vec<Metadata>], Error> {
        session.validate()?;
        self.stop()?;
        self.session = None;

        send(&mut self.reader, &wire::setup(session)?)?;
        let metadata = match receive(&mut self.reader)? {
            Message::Setup { metadata } => metadata,
            other => return Err(unexpected(&other)),
        };

        check_metadata(session, &metadata)?;
        let session = self.session.insert(Session {
            config: session.clone(),
            metadata,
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
    /// # Errors
    ///
    /// Returns [`Error::NoSession`] without a session, and link and protocol errors.
    pub fn start(&mut self) -> Result<(), Error> {
        let session = self.session.as_mut().ok_or(Error::NoSession)?;
        if session.streaming {
            return Ok(());
        }

        send(&mut self.reader, wire::start_streaming())?;
        match receive(&mut self.reader)? {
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
    /// payload does not match the metadata, and link errors (also on timeout).
    pub fn next_measurement(&mut self) -> Result<Measurement, Error> {
        let session = self.session.as_ref().ok_or(Error::NoSession)?;
        if !session.streaming {
            return Err(Error::NoSession);
        }

        for _ in 0..MAX_SKIPPED_MESSAGES {
            match receive(&mut self.reader)? {
                Message::EmptyResult => {}
                Message::Result {
                    result_info,
                    payload,
                } => return decode_measurement(session, &result_info, &payload),
                other => return Err(unexpected(&other)),
            }
        }

        Err(Error::Protocol("too many empty results".into()))
    }

    /// Stops streaming and drops the frames that are still in transit.
    ///
    /// Does nothing if no session streams.
    ///
    /// # Errors
    ///
    /// Returns link and protocol errors.
    pub fn stop(&mut self) -> Result<(), Error> {
        let Some(session) = self.session.as_mut().filter(|s| s.streaming) else {
            return Ok(());
        };

        send(&mut self.reader, wire::stop_streaming())?;
        for _ in 0..MAX_SKIPPED_MESSAGES {
            match receive(&mut self.reader)? {
                Message::Stopped => {
                    session.streaming = false;
                    return Ok(());
                }
                Message::Result { .. } | Message::EmptyResult => {}
                other => return Err(unexpected(&other)),
            }
        }

        Err(Error::Protocol("server did not confirm stop".into()))
    }

    /// Returns the link and drops the client. A streaming session keeps streaming.
    pub fn into_inner(self) -> L {
        self.reader.into_inner()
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

/// Writes one command line and flushes it.
fn send<L: Link>(reader: &mut BufReader<L>, line: &[u8]) -> Result<(), Error> {
    let inner = reader.get_mut();
    inner.write_all(line)?;
    inner.flush()?;

    Ok(())
}

/// Reads messages until one is not a log line. Returns server errors as [`Error::Server`].
fn receive<L: Link>(reader: &mut BufReader<L>) -> Result<Message, Error> {
    for _ in 0..MAX_SKIPPED_MESSAGES {
        match read_message(reader)? {
            Message::Log => {}
            Message::Error(text) => return Err(Error::Server(text)),
            message => return Ok(message),
        }
    }

    Err(Error::Protocol("too many log messages".into()))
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

/// Checks that the metadata has the shape of the session and describes whole sweeps.
fn check_metadata(session: &SessionConfig, metadata: &[Vec<Metadata>]) -> Result<(), Error> {
    let same_shape = metadata.len() == session.groups.len()
        && metadata
            .iter()
            .zip(&session.groups)
            .all(|(entries, group)| entries.len() == group.len());
    if !same_shape {
        return Err(Error::Protocol(
            "metadata groups do not match the session config".into(),
        ));
    }

    metadata.iter().flatten().try_for_each(check_layout)
}

/// Checks that the metadata describes whole sweeps.
fn check_layout(metadata: &Metadata) -> Result<(), Error> {
    let sweep = metadata.sweep_data_length;
    if sweep == 0 || !metadata.frame_data_length.is_multiple_of(sweep) {
        return Err(Error::Protocol(format!(
            "frame length {} is not a multiple of sweep length {sweep}",
            metadata.frame_data_length
        )));
    }

    Ok(())
}

/// Decodes the frames of all sensors and checks their sizes against the metadata.
fn decode_measurement(
    session: &Session,
    result_info: &[Vec<ResultInfo>],
    payload: &[u8],
) -> Result<Measurement, Error> {
    let same_shape = result_info.len() == session.metadata.len()
        && result_info
            .iter()
            .zip(&session.metadata)
            .all(|(infos, group)| infos.len() == group.len());
    if !same_shape {
        return Err(Error::Protocol(
            "result_info groups do not match the session".into(),
        ));
    }

    let mut parts = split_payload(&session.metadata, payload)?.into_iter();
    let groups = session
        .config
        .groups
        .iter()
        .zip(result_info)
        .map(|(group, infos)| {
            group
                .iter()
                .zip(infos)
                .zip(parts.by_ref())
                .map(|((entry, &info), (data, sweep_len))| SensorResult {
                    sensor_id: entry.sensor_id,
                    info,
                    data,
                    sweep_len,
                })
                .collect()
        })
        .collect();

    Ok(Measurement { groups })
}

/// Splits a result payload into one frame per sensor, in group and sensor order.
///
/// Each frame takes `frame_data_length` points of its metadata. Returns the points and
/// the sweep length of each frame.
fn split_payload(
    metadata: &[Vec<Metadata>],
    payload: &[u8],
) -> Result<Vec<(Vec<Iq>, usize)>, Error> {
    let mut rest = payload;
    let mut parts = Vec::new();

    for entry in metadata.iter().flatten() {
        let points = usize::try_from(entry.frame_data_length)
            .map_err(|_| Error::Protocol("frame length does not fit into usize".into()))?;
        let bytes = points.saturating_mul(crate::iq::IQ_BYTES);
        let (part, tail) = rest.split_at_checked(bytes).ok_or_else(|| {
            Error::Protocol(format!(
                "payload has {} bytes, metadata needs more",
                payload.len()
            ))
        })?;

        let mut data = vec![Iq::default(); points];
        crate::iq::decode_le(part, &mut data);
        let sweep_len = usize::try_from(entry.sweep_data_length)
            .expect("sweep length <= frame length, which fits into usize");
        parts.push((data, sweep_len));
        rest = tail;
    }

    if !rest.is_empty() {
        return Err(Error::Protocol(format!(
            "payload has {} bytes more than the metadata needs",
            rest.len()
        )));
    }

    Ok(parts)
}

/// Builds the error for a message that is not valid in the current step.
fn unexpected(message: &Message) -> Error {
    Error::Unexpected(format!("{message:?}"))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::SensorEntry;

    /// Builds metadata for frames of `sweeps` sweeps with `sweep_len` points.
    fn layout(sweeps: u32, sweep_len: u32) -> Metadata {
        Metadata {
            frame_data_length: sweeps * sweep_len,
            sweep_data_length: sweep_len,
            subsweep_data_offset: heapless::Vec::from_slice(&[0]).unwrap(),
            subsweep_data_length: heapless::Vec::from_slice(&[sweep_len]).unwrap(),
            calibration_temperature: 25,
            base_step_length_m: 0.0025,
            max_sweep_rate: 1000.0,
            high_speed_mode: None,
            tick_period_us: 0,
        }
    }

    /// Builds a session of 2 groups × 2 sensors: (1, 2) then (3, 1), with point counts 2, 3, 4, 6.
    fn two_by_two() -> Session {
        let mut config = SessionConfig::single(1, SensorConfig::default());
        let entry = |sensor_id| SensorEntry {
            sensor_id,
            config: SensorConfig::default(),
        };
        config.groups[0].push(entry(2)).unwrap();
        let mut second = crate::SensorGroup::new();
        second.push(entry(3)).unwrap();
        second.push(entry(1)).unwrap();
        config.groups.push(second).unwrap();

        Session {
            config,
            metadata: vec![
                vec![layout(1, 2), layout(1, 3)],
                vec![layout(2, 2), layout(3, 2)],
            ],
            streaming: true,
        }
    }

    /// Encodes points `0..count` as IQ pairs `(i, -i)`, little endian.
    fn payload(count: i16) -> Vec<u8> {
        (0..count)
            .flat_map(|i| [i.to_le_bytes(), (-i).to_le_bytes()].concat())
            .collect()
    }

    /// Builds result infos whose ticks count up in group and sensor order.
    fn infos() -> Vec<Vec<ResultInfo>> {
        let info = |tick| ResultInfo {
            tick,
            ..ResultInfo::default()
        };
        vec![vec![info(10), info(11)], vec![info(12), info(13)]]
    }

    #[test]
    fn payload_splits_by_group_then_sensor() {
        let measurement = decode_measurement(&two_by_two(), &infos(), &payload(15)).unwrap();
        let groups = measurement.groups();

        let ids: Vec<Vec<u8>> = groups
            .iter()
            .map(|g| g.iter().map(|r| r.sensor_id).collect())
            .collect();
        assert_eq!(ids, [[1, 2], [3, 1]]);

        let firsts: Vec<i16> = groups
            .iter()
            .flatten()
            .map(|r| r.frame().data()[0].re)
            .collect();
        assert_eq!(firsts, [0, 2, 5, 9]);
        assert_eq!(groups[1][1].frame().num_sweeps(), 3);
        assert_eq!(groups[1][1].frame().sweep(2).unwrap()[1], Iq::new(14, -14));
        assert_eq!(groups[1][0].info.tick, 12);

        assert_eq!(measurement.info().tick, 10);
        assert_eq!(measurement.frame().data().len(), 2);
        assert_eq!(measurement.into_parts().1, [Iq::new(0, 0), Iq::new(1, -1)]);
    }

    #[test]
    fn payload_size_must_match() {
        let session = two_by_two();
        assert!(matches!(
            decode_measurement(&session, &infos(), &payload(14)),
            Err(Error::Protocol(_))
        ));
        assert!(matches!(
            decode_measurement(&session, &infos(), &payload(16)),
            Err(Error::Protocol(_))
        ));
    }

    #[test]
    fn result_info_shape_must_match() {
        let mut short = infos();
        short[1].pop();
        assert!(matches!(
            decode_measurement(&two_by_two(), &short, &payload(15)),
            Err(Error::Protocol(_))
        ));
    }

    #[test]
    fn metadata_shape_must_match() {
        let session = two_by_two();
        assert!(check_metadata(&session.config, &session.metadata).is_ok());
        assert!(matches!(
            check_metadata(&session.config, &session.metadata[..1]),
            Err(Error::Protocol(_))
        ));
    }
}
