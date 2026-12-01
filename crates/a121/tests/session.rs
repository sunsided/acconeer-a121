//! End-to-end session test against a scripted in-memory server.

use std::io::{self, Cursor, Read, Write};

use a121::exploration::{Client, Link};
use a121::{SensorConfig, SensorEntry, SensorGroup, SessionConfig};

/// A link that replays scripted server bytes and records what the client sends.
struct ScriptedLink {
    /// Bytes the "server" sends, in order.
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

/// Builds the server side of a full session with one 2×3 frame.
fn server_script() -> Vec<u8> {
    let mut script = Vec::new();
    script.extend_from_slice(
        b"{\"system_info\":{\"rss_version\":\"a121-v1.0.0\",\"max_baudrate\":2000000}}\n",
    );
    script.extend_from_slice(
        b"{\"tick_period\":1,\"metadata\":[[{\"frame_data_length\":6,\"sweep_data_length\":3,\
\"subsweep_data_offset\":[0],\"subsweep_data_length\":[3],\"calibration_temperature\":25,\
\"base_step_length_m\":0.0025,\"max_sweep_rate\":1000.0}]]}\n",
    );
    script.extend_from_slice(b"{\"status\":\"start\"}\n");
    script.extend_from_slice(b"{\"status\":\"log\",\"level\":\"INFO\",\"timestamp\":1,\"module\":\"m\",\"log\":\"hi\"}\n");
    script.extend_from_slice(
        b"{\"result_info\":[[{\"tick\":42,\"data_saturated\":false,\"frame_delayed\":false,\
\"calibration_needed\":false,\"temperature\":30}]],\"payload_size\":24}\n",
    );
    for i in 0_i16..6 {
        script.extend_from_slice(&i.to_le_bytes());
        script.extend_from_slice(&(-i).to_le_bytes());
    }
    script.extend_from_slice(b"{\"result_info\":[],\"payload_size\":0}\n");
    script.extend_from_slice(b"{\"status\":\"stop\"}\n");
    script
}

#[test]
fn full_session() {
    let link = ScriptedLink {
        input: Cursor::new(server_script()),
        output: Vec::new(),
    };
    let mut config = SensorConfig {
        sweeps_per_frame: 2,
        ..SensorConfig::default()
    };
    config.subsweeps[0].num_points = 3;

    let mut client = Client::connect(link).unwrap();
    assert_eq!(client.system_info().rss_version(), Some("a121-v1.0.0"));
    assert_eq!(client.system_info().max_baudrate(), Some(2_000_000));

    let metadata = client.setup_single(&config, None).unwrap();
    assert_eq!(metadata.sweeps_per_frame(), 2);

    client.start().unwrap();
    let measurement = client.next_measurement().unwrap();
    assert_eq!(measurement.info().tick, 42);
    assert_eq!(measurement.info().temperature, 30);

    let frame = measurement.frame();
    assert_eq!(frame.num_sweeps(), 2);
    assert_eq!(frame.sweep(1).unwrap()[2], a121::Iq::new(5, -5));

    client.stop().unwrap();

    let sent = String::from_utf8(client.into_inner().output).unwrap();
    let commands: Vec<&str> = sent.lines().collect();
    assert_eq!(commands.len(), 4);
    assert!(commands[1].starts_with("{\"cmd\":\"setup\""));
    assert_eq!(commands[3], "{\"cmd\":\"stop_streaming\"}");
}

/// Returns one metadata entry for frames of one sweep with `points` points.
fn metadata_json(points: u32) -> String {
    format!(
        "{{\"frame_data_length\":{points},\"sweep_data_length\":{points},\
\"subsweep_data_offset\":[0],\"subsweep_data_length\":[{points}],\"calibration_temperature\":25,\
\"base_step_length_m\":0.0025,\"max_sweep_rate\":1000.0}}"
    )
}

/// Returns one result info entry with tick `tick`.
fn result_info_json(tick: u32) -> String {
    format!(
        "{{\"tick\":{tick},\"data_saturated\":false,\"frame_delayed\":false,\
\"calibration_needed\":false,\"temperature\":20}}"
    )
}

/// Builds the server side of a 2 × 2 session with frames of 1, 2, 3 and 4 points.
fn two_by_two_script() -> Vec<u8> {
    let mut script = Vec::new();
    script.extend_from_slice(b"{\"system_info\":{\"rss_version\":\"a121-v1.0.0\"}}\n");
    script.extend_from_slice(
        format!(
            "{{\"tick_period\":0,\"metadata\":[[{},{}],[{},{}]]}}\n",
            metadata_json(1),
            metadata_json(2),
            metadata_json(3),
            metadata_json(4)
        )
        .as_bytes(),
    );
    script.extend_from_slice(b"{\"status\":\"start\"}\n");
    script.extend_from_slice(
        format!(
            "{{\"result_info\":[[{},{}],[{},{}]],\"payload_size\":40}}\n",
            result_info_json(1),
            result_info_json(2),
            result_info_json(3),
            result_info_json(4)
        )
        .as_bytes(),
    );
    for i in 0_i16..10 {
        script.extend_from_slice(&i.to_le_bytes());
        script.extend_from_slice(&i.to_le_bytes());
    }
    script
}

/// Builds a sensor config with one sweep of `points` points.
fn points_config(points: u16) -> SensorConfig {
    let mut config = SensorConfig::default();
    config.subsweeps[0].num_points = points;
    config
}

#[test]
fn two_groups_two_sensors() {
    let link = ScriptedLink {
        input: Cursor::new(two_by_two_script()),
        output: Vec::new(),
    };
    let mut session = SessionConfig::single(1, points_config(1));
    let entry = |sensor_id, points| SensorEntry {
        sensor_id,
        config: points_config(points),
    };
    session.groups[0].push(entry(2, 2)).unwrap();
    let mut second = SensorGroup::new();
    second.push(entry(2, 3)).unwrap();
    second.push(entry(1, 4)).unwrap();
    session.groups.push(second).unwrap();

    let mut client = Client::connect(link).unwrap();
    let metadata = client.setup(&session).unwrap();
    assert_eq!(metadata[1][1].frame_data_length, 4);
    assert_eq!(client.metadata().unwrap().frame_data_length, 1);

    client.start().unwrap();
    let measurement = client.next_measurement().unwrap();
    let frames: Vec<(u8, u32, Vec<i16>)> = measurement
        .groups()
        .iter()
        .flatten()
        .map(|r| {
            let re = r.frame().data().iter().map(|iq| iq.re).collect();
            (r.sensor_id, r.info.tick, re)
        })
        .collect();
    assert_eq!(
        frames,
        [
            (1, 1, vec![0]),
            (2, 2, vec![1, 2]),
            (2, 3, vec![3, 4, 5]),
            (1, 4, vec![6, 7, 8, 9]),
        ]
    );

    let sent = String::from_utf8(client.into_inner().output).unwrap();
    let setup: serde_json::Value = serde_json::from_str(sent.lines().nth(1).unwrap()).unwrap();
    assert_eq!(setup["groups"][1][0]["sensor_id"], 2);
    assert_eq!(
        setup["groups"][1][1]["config"]["subsweeps"][0]["num_points"],
        4
    );
}
