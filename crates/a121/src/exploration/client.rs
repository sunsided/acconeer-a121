//! Session handling on top of the message framing.

use std::io::{BufRead, BufReader, Read};
use std::net::{TcpStream, ToSocketAddrs};
use std::time::Duration;

use crate::{Frame, Iq, Metadata, ResultInfo, SensorConfig};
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

/// One measured frame with its status.
#[derive(Debug, Clone)]
pub struct Measurement {
    /// Status of the frame.
    pub info: ResultInfo,
    /// The IQ points in sweep-major order. The length is a multiple of `sweep_len`.
    data: Vec<Iq>,
    /// Number of points in one sweep. Never zero.
    sweep_len: usize,
}

impl Measurement {
    /// Returns a `sweeps × points` view of the frame.
    ///
    /// # Panics
    ///
    /// Never. The decoder checks that the data holds whole sweeps.
    #[must_use]
    pub fn frame(&self) -> Frame<'_> {
        Frame::new(&self.data, self.sweep_len)
            .expect("data length is a multiple of sweep_len: checked in decode_measurement")
    }

    /// Returns the status and the IQ points (sweep-major) without a copy.
    #[must_use]
    pub fn into_parts(self) -> (ResultInfo, Vec<Iq>) {
        (self.info, self.data)
    }
}

/// State of a set-up session.
#[derive(Debug)]
struct Session {
    /// Frame layout from the setup answer.
    metadata: Metadata,
    /// `true` between [`Client::start`] and [`Client::stop`].
    streaming: bool,
}

/// A connection to an Exploration Server with one A121 sensor.
///
/// # Examples
///
/// ```no_run
/// use a121::SensorConfig;
/// use a121::exploration::Client;
///
/// let mut client = Client::open_serial("/dev/ttyUSB0")?;
/// client.setup(&SensorConfig::default(), None)?;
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

    /// Returns the metadata of the set-up session.
    #[must_use]
    pub fn metadata(&self) -> Option<&Metadata> {
        self.session.as_ref().map(|s| &s.metadata)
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

    /// Validates `config` and sets up a session on sensor [`XM125_SENSOR_ID`].
    ///
    /// `update_rate` limits the frame rate on the server side, in hertz. A streaming
    /// session stops first.
    ///
    /// # Errors
    ///
    /// Returns [`Error::Config`] for an invalid config, [`Error::Server`] if the server
    /// rejects it, and link and protocol errors.
    pub fn setup(
        &mut self,
        config: &SensorConfig,
        update_rate: Option<f32>,
    ) -> Result<&Metadata, Error> {
        config.validate()?;
        self.stop()?;
        self.session = None;

        send(
            &mut self.reader,
            &wire::setup(XM125_SENSOR_ID, config, update_rate)?,
        )?;
        let metadata = match receive(&mut self.reader)? {
            Message::Setup { metadata } => single_sensor(metadata)?,
            other => return Err(unexpected(&other)),
        };

        check_layout(&metadata)?;
        let session = self.session.insert(Session {
            metadata,
            streaming: false,
        });

        Ok(&session.metadata)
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
                } => return decode_measurement(&session.metadata, &result_info, &payload),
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

/// Takes the metadata of the only sensor in the only group.
fn single_sensor(mut groups: Vec<Vec<Metadata>>) -> Result<Metadata, Error> {
    match groups.as_mut_slice() {
        [group] if group.len() == 1 => Ok(group.remove(0)),
        _ => Err(Error::Protocol("expected one group with one sensor".into())),
    }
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

/// Decodes the frame of the only sensor and checks its size against the metadata.
fn decode_measurement(
    metadata: &Metadata,
    result_info: &[Vec<ResultInfo>],
    payload: &[u8],
) -> Result<Measurement, Error> {
    let info = *result_info
        .first()
        .and_then(|group| group.first())
        .ok_or_else(|| Error::Protocol("result without result_info".into()))?;

    let points = usize::try_from(metadata.frame_data_length)
        .map_err(|_| Error::Protocol("frame length does not fit into usize".into()))?;
    if payload.len() != points.saturating_mul(crate::iq::IQ_BYTES) {
        return Err(Error::Protocol(format!(
            "payload has {} bytes, metadata needs {points} points",
            payload.len()
        )));
    }

    let mut data = vec![Iq::default(); points];
    crate::iq::decode_le(payload, &mut data);

    Ok(Measurement {
        info,
        data,
        sweep_len: usize::try_from(metadata.sweep_data_length)
            .expect("sweep length <= frame length, which fits into usize"),
    })
}

/// Builds the error for a message that is not valid in the current step.
fn unexpected(message: &Message) -> Error {
    Error::Unexpected(format!("{message:?}"))
}
