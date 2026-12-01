//! End-to-end session tests against a scripted in-memory server.

use std::io::{self, Cursor, Read, Write};
use std::time::Duration;

use a121::exploration::{CalibrationInfo, Client, DEFAULT_TIMEOUT, Error, Link};
use a121::{Prf, SensorConfig, SensorEntry, SensorGroup, SessionConfig};

/// System info of a current XM125 server.
const SYSTEM_INFO: &str = r#"{"system_info":{"rss_version":"a121-v1.14.0","sensor":"a121","sensor_count":1,"ticks_per_second":1000,"hw":"xm125","max_baudrate":2000000}}"#;

/// Sensor list with one connected sensor.
const ONE_SENSOR: &str = r#"{"sensor_info":[{"connected":true,"serial":"X"}]}"#;

/// A link that replays scripted server bytes and records what the client sends.
struct ScriptedLink {
    /// Bytes the "server" sends, in order.
    input: Cursor<Vec<u8>>,
    /// Bytes the client wrote.
    output: Vec<u8>,
    /// Every baud rate the client set on the link, in order.
    baud_rates: Vec<u32>,
    /// Every read timeout the client set on the link, in order.
    timeouts: Vec<Duration>,
}

impl ScriptedLink {
    /// Creates a link that replays `script`.
    fn new(script: Vec<u8>) -> Self {
        Self {
            input: Cursor::new(script),
            output: Vec::new(),
            baud_rates: Vec::new(),
            timeouts: Vec::new(),
        }
    }

    /// Returns the command lines the client sent.
    fn commands(&self) -> Vec<serde_json::Value> {
        String::from_utf8(self.output.clone())
            .unwrap()
            .lines()
            .map(|line| serde_json::from_str(line).unwrap())
            .collect()
    }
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

impl Link for ScriptedLink {
    fn set_baud_rate(&mut self, baud_rate: u32) -> io::Result<()> {
        self.baud_rates.push(baud_rate);
        Ok(())
    }

    fn set_timeout(&mut self, timeout: Duration) -> io::Result<()> {
        self.timeouts.push(timeout);
        Ok(())
    }
}

/// Joins header lines into a server script, with a newline after each line.
fn lines(headers: &[&str]) -> Vec<u8> {
    headers
        .iter()
        .flat_map(|line| [line.as_bytes(), b"\n"].concat())
        .collect()
}

/// Returns the connect handshake of a current server with one sensor.
fn handshake() -> Vec<u8> {
    lines(&[SYSTEM_INFO, ONE_SENSOR])
}

/// Connects a client to a server that replays the handshake, then `rest`.
fn connect(rest: &[&str]) -> Client<ScriptedLink> {
    let mut script = handshake();
    script.extend(lines(rest));
    Client::connect(ScriptedLink::new(script)).unwrap()
}

/// Returns one metadata entry for frames of `sweeps` sweeps with `points` points.
fn metadata_json(sweeps: u32, points: u32) -> String {
    format!(
        "{{\"frame_data_length\":{},\"sweep_data_length\":{points},\
\"subsweep_data_offset\":[0],\"subsweep_data_length\":[{points}],\"calibration_temperature\":25,\
\"base_step_length_m\":0.0025,\"max_sweep_rate\":1000.0}}",
        sweeps * points
    )
}

/// Returns one result info entry with tick `tick`.
fn result_info_json(tick: u32) -> String {
    format!(
        "{{\"tick\":{tick},\"data_saturated\":false,\"frame_delayed\":false,\
\"calibration_needed\":false,\"temperature\":30}}"
    )
}

/// Returns a single-sensor setup answer for frames of `sweeps × points`.
fn setup_answer(sweeps: u32, points: u32) -> String {
    format!(
        "{{\"tick_period\":1,\"metadata\":[[{}]]}}",
        metadata_json(sweeps, points)
    )
}

/// Returns a result header for one sensor with `points` IQ points.
fn result_header(tick: u32, points: u32) -> String {
    format!(
        "{{\"result_info\":[[{}]],\"payload_size\":{}}}",
        result_info_json(tick),
        points * 4
    )
}

/// Encodes points `0..count` as IQ pairs `(i, -i)`, little endian.
fn iq_payload(count: i16) -> Vec<u8> {
    (0..count)
        .flat_map(|i| [i.to_le_bytes(), (-i).to_le_bytes()].concat())
        .collect()
}

/// Builds a sensor config with `sweeps` sweeps of `points` points.
fn points_config(sweeps: u16, points: u16) -> SensorConfig {
    let mut config = SensorConfig {
        sweeps_per_frame: sweeps,
        ..SensorConfig::default()
    };
    config.subsweeps[0].num_points = points;
    config
}

/// Builds the server side of a full session with one 2×3 frame.
fn server_script() -> Vec<u8> {
    let mut script = handshake();
    script.extend(lines(&[
        &setup_answer(2, 3),
        r#"{"status":"start"}"#,
        r#"{"status":"log","level":"INFO","timestamp":1,"module":"m","log":"hi"}"#,
        &result_header(42, 6),
    ]));
    script.extend(iq_payload(6));
    script.extend(lines(&[&result_header(43, 6)]));
    script.extend(iq_payload(6));
    script.extend(lines(&[r#"{"status":"stop"}"#]));
    script
}

#[test]
fn full_session() {
    let mut client = Client::connect(ScriptedLink::new(server_script())).unwrap();
    let info = client.system_info();
    assert_eq!(info.rss_version(), Some("a121-v1.14.0"));
    assert_eq!(info.max_baudrate(), Some(2_000_000));
    assert_eq!((info.sensor(), info.hw()), (Some("a121"), Some("xm125")));
    assert_eq!(client.sensor_info().len(), 1);

    let metadata = client.setup_single(&points_config(2, 3), None).unwrap();
    assert_eq!(metadata.sweeps_per_frame(), 2);
    assert_eq!(client.calibrations(), []);

    client.start().unwrap();
    let measurement = client.next_measurement().unwrap();
    assert_eq!(measurement.info().tick, 42);
    assert_eq!(measurement.unwrapped_tick(), 42);
    assert_eq!(measurement.info().temperature, 30);

    let frame = measurement.frame();
    assert_eq!(frame.num_sweeps(), 2);
    assert_eq!(frame.sweep(1).unwrap()[2], a121::Iq::new(5, -5));

    let logs = client.take_logs();
    assert_eq!(logs.len(), 1);
    assert_eq!(logs[0].log, "hi");

    client.stop().unwrap();

    let link = client.into_inner();
    let commands = link.commands();
    let names: Vec<&str> = commands
        .iter()
        .map(|c| c["cmd"].as_str().unwrap())
        .collect();
    assert_eq!(
        names,
        [
            "get_system_info",
            "get_sensor_info",
            "setup",
            "start_streaming",
            "stop_streaming"
        ]
    );
    assert_eq!(link.timeouts, [DEFAULT_TIMEOUT, DEFAULT_TIMEOUT]);
}

#[test]
fn connect_rejects_a_server_without_sensors() {
    let script = lines(&[SYSTEM_INFO, r#"{"sensor_info":[{"connected":false}]}"#]);
    assert!(matches!(
        Client::connect(ScriptedLink::new(script)),
        Err(Error::NoSensor)
    ));
}

#[test]
fn connect_rejects_another_sensor_generation() {
    let a111 = r#"{"system_info":{"rss_version":"a111-v2.14.0","sensor":"a111"}}"#;
    let missing = r#"{"system_info":{"rss_version":"a121-v1.14.0"}}"#;
    for system_info in [a111, missing] {
        let result = Client::connect(ScriptedLink::new(lines(&[system_info, ONE_SENSOR])));
        assert!(matches!(result, Err(Error::Unsupported(_))));
    }
}

#[test]
fn baud_rate_must_be_in_range() {
    let mut client = connect(&[r#"{"status":"ok","message":"set baudrate"}"#]);
    for wrong in [9600, 3_000_000] {
        assert!(matches!(
            client.set_baud_rate(wrong),
            Err(Error::BaudRate { max: 2_000_000, .. })
        ));
    }

    client.set_baud_rate(1_000_000).unwrap();
    let link = client.into_inner();
    assert_eq!(link.baud_rates, [1_000_000]);
    assert_eq!(link.commands()[2]["baudrate"], 1_000_000);
}

#[test]
fn calibration_reuse_across_two_setups() {
    let calibrated = format!(
        "{{\"tick_period\":1,\"metadata\":[[{}]],\"calibration_info\":\
[{{\"sensor_id\":1,\"temperature\":23,\"data\":\"Q0FM\"}}]}}",
        metadata_json(1, 3)
    );
    let mut client = connect(&[&calibrated, &calibrated]);
    let session = SessionConfig::single(1, points_config(1, 3));

    client.setup(&session).unwrap();
    let stored: Vec<CalibrationInfo> = client.calibrations().to_vec();
    assert_eq!(stored.len(), 1);
    assert_eq!((stored[0].sensor_id, stored[0].temperature), (1, 23));
    assert_eq!(stored[0].data, "Q0FM");

    client.setup_with_calibrations(&session, &stored).unwrap();

    let commands = client.into_inner().commands();
    assert!(commands[2].get("calibration_info").is_none());
    assert_eq!(
        commands[3]["calibration_info"],
        serde_json::json!([{ "sensor_id": 1, "data": "Q0FM" }])
    );
}

#[test]
fn old_server_rejects_what_it_cannot_do() {
    let old = r#"{"system_info":{"rss_version":"a121-v0.4.2-200-g1234abc","sensor":"a121"}}"#;
    let mut script = lines(&[old, ONE_SENSOR]);
    script.extend(lines(&[&setup_answer(1, 3)]));
    let mut client = Client::connect(ScriptedLink::new(script)).unwrap();

    let mut config = points_config(1, 3);
    assert!(matches!(
        client.setup(&SessionConfig::single(1, config.clone())),
        Err(Error::Unsupported(text)) if text.contains("15.6 MHz")
    ));

    config.subsweeps[0].prf = Prf::Prf13_0MHz;
    let session = SessionConfig::single(1, config);
    let calibration = CalibrationInfo {
        sensor_id: 1,
        temperature: 20,
        data: String::new(),
    };
    assert!(matches!(
        client.setup_with_calibrations(&session, &[calibration]),
        Err(Error::Unsupported(text)) if text.contains("calibration")
    ));

    client.setup(&session).unwrap();
    let commands = client.into_inner().commands();
    assert_eq!(commands.len(), 3, "rejected setups send nothing");
    let subsweep = &commands[2]["groups"][0][0]["config"]["subsweeps"][0];
    assert!(subsweep.get("iq_imbalance_compensation").is_none());
    assert_eq!(subsweep["prf"], "13_0_MHz");
}

#[test]
fn server_error_carries_the_last_error_log() {
    let mut client = connect(&[
        r#"{"status":"log","level":"ERROR","timestamp":1,"module":"rss_sensor","log":"sensor timeout"}"#,
        r#"{"status":"log","level":"ERROR","timestamp":2,"module":"exploration_server","log":"setup failed"}"#,
        r#"{"status":"error","message":"setup failed"}"#,
    ]);
    let error = client
        .setup(&SessionConfig::single(1, points_config(1, 3)))
        .unwrap_err();
    assert!(
        matches!(&error, Error::Server(text) if text == "setup failed (sensor timeout)"),
        "{error:?}"
    );
    assert_eq!(client.take_logs().len(), 2);
}

#[test]
fn empty_result_is_an_error() {
    let mut client = connect(&[
        &setup_answer(1, 3),
        r#"{"status":"start"}"#,
        r#"{"result_info":[],"payload_size":0}"#,
    ]);
    client.setup_single(&points_config(1, 3), None).unwrap();
    client.start().unwrap();
    assert!(matches!(client.next_measurement(), Err(Error::Protocol(_))));
}

#[test]
fn start_scales_the_link_timeout() {
    let mut client = connect(&[
        &setup_answer(1, 3),
        r#"{"status":"start"}"#,
        r#"{"status":"stop"}"#,
    ]);
    client
        .setup_single(&points_config(1, 3), Some(0.25))
        .unwrap();
    client.start().unwrap();
    client.stop().unwrap();

    assert_eq!(
        client.into_inner().timeouts,
        [Duration::from_secs(7), DEFAULT_TIMEOUT]
    );
}

#[test]
fn ticks_unwrap_across_the_u32_wrap() {
    let mut script = handshake();
    script.extend(lines(&[&setup_answer(1, 1), r#"{"status":"start"}"#]));
    for tick in [u32::MAX - 1, 3] {
        script.extend(lines(&[&result_header(tick, 1)]));
        script.extend(iq_payload(1));
    }

    let mut client = Client::connect(ScriptedLink::new(script)).unwrap();
    client.setup_single(&points_config(1, 1), None).unwrap();
    client.start().unwrap();

    let first = client.next_measurement().unwrap();
    let second = client.next_measurement().unwrap();
    assert_eq!(first.unwrapped_tick(), u64::from(u32::MAX - 1));
    assert_eq!(second.info().tick, 3);
    assert_eq!(second.unwrapped_tick(), (1 << 32) + 3);
}

/// Builds the server side of a 2 × 2 session with frames of 1, 2, 3 and 4 points.
fn two_by_two_script() -> Vec<u8> {
    let mut script = handshake();
    let setup = format!(
        "{{\"tick_period\":0,\"metadata\":[[{},{}],[{},{}]]}}",
        metadata_json(1, 1),
        metadata_json(1, 2),
        metadata_json(1, 3),
        metadata_json(1, 4)
    );
    let result = format!(
        "{{\"result_info\":[[{},{}],[{},{}]],\"payload_size\":40}}",
        result_info_json(1),
        result_info_json(2),
        result_info_json(3),
        result_info_json(4)
    );
    script.extend(lines(&[&setup, r#"{"status":"start"}"#, &result]));
    for i in 0_i16..10 {
        script.extend_from_slice(&i.to_le_bytes());
        script.extend_from_slice(&i.to_le_bytes());
    }
    script
}

#[test]
fn two_groups_two_sensors() {
    let mut session = SessionConfig::single(1, points_config(1, 1));
    let entry = |sensor_id, points| SensorEntry {
        sensor_id,
        config: points_config(1, points),
    };
    session.groups[0].push(entry(2, 2)).unwrap();
    let mut second = SensorGroup::new();
    second.push(entry(2, 3)).unwrap();
    second.push(entry(1, 4)).unwrap();
    session.groups.push(second).unwrap();

    let mut client = Client::connect(ScriptedLink::new(two_by_two_script())).unwrap();
    let metadata = client.setup(&session).unwrap();
    assert_eq!(metadata[1][1].frame_data_length, 4);
    assert_eq!(client.metadata().unwrap().frame_data_length, 1);

    client.start().unwrap();
    let measurement = client.next_measurement().unwrap();
    let frames: Vec<(u8, u32, u64, Vec<i16>)> = measurement
        .groups()
        .iter()
        .flatten()
        .map(|r| {
            let re = r.frame().data().iter().map(|iq| iq.re).collect();
            (r.sensor_id, r.info.tick, r.unwrapped_tick, re)
        })
        .collect();
    assert_eq!(
        frames,
        [
            (1, 1, 1, vec![0]),
            (2, 2, 2, vec![1, 2]),
            (2, 3, 3, vec![3, 4, 5]),
            (1, 4, 4, vec![6, 7, 8, 9]),
        ]
    );

    let commands = client.into_inner().commands();
    let setup = &commands[2];
    assert_eq!(setup["groups"][1][0]["sensor_id"], 2);
    assert_eq!(
        setup["groups"][1][1]["config"]["subsweeps"][0]["num_points"],
        4
    );
}
