//! Round trip against the real `a121` client: the encoders feed the client, and the
//! client's command lines feed the decoder.

use core::fmt;
use std::io::{self, Cursor, Read, Write};

use a121::exploration::{Client, Link};
use a121::{IdleState, Metadata, ResultInfo, SensorConfig};

use crate::command::{self, Command, Setup};
use crate::log::{Buffer, Framer, Level};
use crate::response::{self, BYTES_PER_POINT, SystemInfo};

/// A link that replays the scripted server bytes and records what the client sends.
struct ScriptedLink {
    /// Bytes the server sends, in order.
    input: Cursor<Vec<u8>>,
    /// Bytes the client wrote.
    output: Vec<u8>,
}

impl Read for ScriptedLink {
    fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
        self.input.read(buf)
    }
}

impl Write for ScriptedLink {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        self.output.write(buf)
    }

    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

impl Link for ScriptedLink {}

/// A valid config that differs from the default in many fields.
fn test_config() -> SensorConfig {
    let mut config = SensorConfig {
        sweeps_per_frame: 2,
        sweep_rate: Some(500.0),
        inter_frame_idle_state: IdleState::Sleep,
        ..SensorConfig::default()
    };
    config.subsweeps[0].start_point = 100;
    config.subsweeps[0].num_points = 3;
    config.subsweeps[0].hwaas = 16;
    config.subsweeps[0].receiver_gain = 10;
    config.subsweeps[0].iq_imbalance_compensation = true;

    config
}

/// The metadata the server reports for [`test_config`].
fn test_metadata() -> Metadata {
    Metadata {
        frame_data_length: 6,
        sweep_data_length: 3,
        subsweep_data_offset: heapless::Vec::from_slice(&[0]).unwrap(),
        subsweep_data_length: heapless::Vec::from_slice(&[3]).unwrap(),
        calibration_temperature: 25,
        base_step_length_m: 0.0025,
        max_sweep_rate: 3000.5,
        high_speed_mode: Some(true),
        tick_period_us: 0,
    }
}

/// The server side of the link: header text through a [`Framer`], payloads raw, and
/// log lines that wait for a message boundary, as in the firmware's `Link`.
struct ServerOut {
    /// Bytes sent so far.
    bytes: Vec<u8>,
    /// The message boundaries of the header text.
    framer: Framer,
    /// The log lines that wait.
    logs: Buffer<1024>,
}

impl ServerOut {
    /// Adds an `INFO` log line with module `test`.
    fn log(&mut self, text: &str) {
        self.logs
            .push(Level::Info, 7, "test", format_args!("{text}"));
    }
}

impl fmt::Write for ServerOut {
    fn write_str(&mut self, text: &str) -> fmt::Result {
        let Self {
            bytes,
            framer,
            logs,
        } = self;
        framer.write_header(&mut Raw(bytes), text, |w| logs.take().write_to(w, 7))
    }
}

/// A byte vector as a text writer.
struct Raw<'a>(&'a mut Vec<u8>);

impl fmt::Write for Raw<'_> {
    fn write_str(&mut self, text: &str) -> fmt::Result {
        self.0.extend_from_slice(text.as_bytes());

        Ok(())
    }
}

/// Encodes the server side of a full session with one 2×3 frame.
///
/// Log lines are added at startup, between a result header and its payload, and before
/// the end. Each payload point starts with a newline byte and a `{` byte.
fn server_script() -> Vec<u8> {
    let mut out = ServerOut {
        bytes: Vec::new(),
        framer: Framer::new(),
        logs: Buffer::new(),
    };
    let info = SystemInfo {
        rss_version: "a121-v1.14.0",
        hw: "xm125",
        sensor_count: 1,
        ticks_per_second: 1000,
        max_baudrate: 2_000_000,
    };
    out.log("startup \"quoted\"");
    response::system_info(&mut out, &info).unwrap();
    response::sensor_info(&mut out, true).unwrap();
    response::baudrate_set(&mut out).unwrap();
    out.log("calibrated");
    response::setup(&mut out, &test_metadata()).unwrap();
    response::started(&mut out).unwrap();

    let result = ResultInfo {
        tick: 42,
        temperature: 31,
        calibration_needed: true,
        ..ResultInfo::default()
    };
    response::result(&mut out, &result, 6 * BYTES_PER_POINT).unwrap();
    out.log("during payload");
    for i in 0_i16..6 {
        out.bytes.extend_from_slice(&(i + 0x7b0a).to_le_bytes());
        out.bytes.extend_from_slice(&(-i).to_le_bytes());
    }

    response::stopped(&mut out).unwrap();
    out.log("before error");
    response::error(&mut out, &"no session").unwrap();

    out.bytes
}

#[test]
fn client_session_against_encoders() {
    let link = ScriptedLink {
        input: Cursor::new(server_script()),
        output: Vec::new(),
    };

    let mut client = Client::connect(link).unwrap();
    assert_eq!(client.system_info().rss_version(), Some("a121-v1.14.0"));
    assert_eq!(client.system_info().ticks_per_second(), Some(1000));
    assert_eq!(client.system_info().max_baudrate(), Some(2_000_000));
    assert!(client.sensor_info()[0].connected);
    client.set_baud_rate(2_000_000).unwrap();

    let metadata = client.setup_single(&test_config(), Some(5.0)).unwrap();
    assert_eq!(metadata, &test_metadata());

    client.start().unwrap();
    let measurement = client.next_measurement().unwrap();
    assert_eq!(measurement.info().tick, 42);
    assert_eq!(measurement.info().temperature, 31);
    assert!(measurement.info().calibration_needed);
    assert_eq!(measurement.frame().num_sweeps(), 2);
    assert_eq!(measurement.frame().sweep(1).unwrap()[2].im, -5);
    assert_eq!(measurement.frame().sweep(0).unwrap()[0].re, 0x7b0a);
    client.stop().unwrap();

    let error = client.start().unwrap_err();
    assert!(error.to_string().contains("no session"), "{error}");

    let logs = client.take_logs();
    let texts: Vec<&str> = logs.iter().map(|log| log.log.as_str()).collect();
    assert_eq!(
        texts,
        [
            "startup \"quoted\"",
            "calibrated",
            "during payload",
            "before error"
        ]
    );
    assert!(logs.iter().all(
        |log| (log.level.as_str(), log.module.as_str(), log.timestamp) == ("INFO", "test", 7)
    ));

    let output = client.into_inner().output;
    let commands: Vec<Command> = output
        .split_inclusive(|&b| b == b'\n')
        .map(|line| command::parse(line).unwrap())
        .collect();
    assert_eq!(
        commands,
        [
            Command::GetSystemInfo,
            Command::GetSensorInfo,
            Command::SetUartBaudrate(2_000_000),
            Command::Setup(Setup {
                config: test_config(),
                update_rate: Some(5.0),
            }),
            Command::StartStreaming,
            Command::StopStreaming,
            Command::StartStreaming,
        ]
    );
}
