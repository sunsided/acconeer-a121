//! Bench checks against a real Exploration Server.
//!
//! Ignored by default. Run with the XE125 on the stock Exploration Server:
//!
//! ```sh
//! A121_PORT=/dev/ttyUSB0 cargo test -p a121 --features exploration --test hardware -- --ignored --test-threads=1
//! ```

use a121::exploration::{Client, Error};
use a121::{SensorConfig, SessionConfig};

/// Opens the serial port named by `A121_PORT`, default `/dev/ttyUSB0`.
fn open() -> Client<Box<dyn serialport::SerialPort>> {
    let port = std::env::var("A121_PORT").unwrap_or_else(|_| "/dev/ttyUSB0".into());
    Client::open_serial(&port).expect("open the Exploration Server")
}

/// Reads `n` frames and returns whether any of them asked for a new calibration.
fn stream<L: a121::exploration::Link>(client: &mut Client<L>, n: usize) -> bool {
    client.start().expect("start");
    let mut needed = false;
    for _ in 0..n {
        let measurement = client.next_measurement().expect("frame");
        needed |= measurement.info().calibration_needed;
    }
    client.stop().expect("stop");
    needed
}

#[test]
#[ignore = "needs an XE125 with the Exploration Server"]
fn connects_to_an_a121_server() {
    let client = open();
    let info = client.system_info();
    assert_eq!(info.sensor(), Some("a121"));
    assert!(info.parsed_rss_version().is_ok());
    assert!(client.sensor_info()[0].connected);
}

#[test]
#[ignore = "needs an XE125 with the Exploration Server"]
fn rejects_baud_rates_out_of_range() {
    let mut client = open();
    let max = client.system_info().max_baudrate().expect("max baud rate");
    assert!(matches!(
        client.set_baud_rate(9600),
        Err(Error::BaudRate { .. })
    ));
    assert!(matches!(
        client.set_baud_rate(max + 1),
        Err(Error::BaudRate { .. })
    ));

    client
        .setup_single(&SensorConfig::default(), None)
        .expect("setup");
    assert!(!stream(&mut client, 5));
}

#[test]
#[ignore = "needs an XE125 with the Exploration Server"]
fn reuses_a_calibration() {
    let mut client = open();
    let session = SessionConfig::single(1, SensorConfig::default());
    client.setup(&session).expect("first setup");
    let calibrations = client.calibrations().to_vec();
    assert_eq!(calibrations.len(), 1);
    assert_eq!(calibrations[0].sensor_id, 1);
    assert!((-40..=105).contains(&calibrations[0].temperature));
    assert!(!stream(&mut client, 5));

    client
        .setup_with_calibrations(&session, &calibrations)
        .expect("setup with the stored calibration");
    assert!(!stream(&mut client, 5));
}

#[test]
#[ignore = "needs an XE125 with the Exploration Server"]
fn streams_slower_than_the_default_timeout() {
    let mut client = open();
    let mut session = SessionConfig::single(1, SensorConfig::default());
    session.update_rate = Some(0.2);
    client.setup(&session).expect("setup");
    assert!(!stream(&mut client, 2));
}
