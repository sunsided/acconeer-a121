//! Round trip against the real `a121` client: the encoders feed the client, and the
//! client's command lines feed the decoder.

use std::io::{self, Cursor, Read, Write};

use a121::exploration::{Client, Link};
use a121::{IdleState, Metadata, ResultInfo, SensorConfig};

use crate::command::{self, Command, Setup};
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

/// Encodes the server side of a full session with one 2×3 frame.
fn server_script() -> Vec<u8> {
    let mut text = String::new();
    let info = SystemInfo {
        rss_version: "a121-v1.14.0",
        hw: "xm125",
        sensor_count: 1,
        ticks_per_second: 1000,
        max_baudrate: 2_000_000,
    };
    response::system_info(&mut text, &info).unwrap();
    response::sensor_info(&mut text, true).unwrap();
    response::baudrate_set(&mut text).unwrap();
    response::setup(&mut text, &test_metadata()).unwrap();
    response::started(&mut text).unwrap();

    let result = ResultInfo {
        tick: 42,
        temperature: 31,
        calibration_needed: true,
        ..ResultInfo::default()
    };
    response::result(&mut text, &result, 6 * BYTES_PER_POINT).unwrap();

    let mut script = text.into_bytes();
    for i in 0_i16..6 {
        script.extend_from_slice(&i.to_le_bytes());
        script.extend_from_slice(&(-i).to_le_bytes());
    }

    let mut text = String::new();
    response::stopped(&mut text).unwrap();
    response::error(&mut text, &"no session").unwrap();
    script.extend_from_slice(text.as_bytes());

    script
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
    assert!(client.sensor_info().unwrap()[0].connected);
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
    client.stop().unwrap();

    let error = client.start().unwrap_err();
    assert!(error.to_string().contains("no session"), "{error}");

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
