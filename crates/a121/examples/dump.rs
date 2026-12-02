//! Streams frames from an Exploration Server and prints one line per frame.
//!
//! Log messages of the server are printed as they arrive, as lines that start with `log`
//! and the server time stamp (milliseconds since boot on `xm125-fw`).
//!
//! Usage: `cargo run -p a121 --features exploration --example dump -- /dev/ttyUSB0 [frames]`

use a121::exploration::{Client, Error, Link};
use a121::{Profile, SensorConfig};

fn main() -> Result<(), Error> {
    let mut args = std::env::args().skip(1);
    let port = args.next().unwrap_or_else(|| "/dev/ttyUSB0".into());
    let frames: usize = args.next().and_then(|n| n.parse().ok()).unwrap_or(20);

    let mut client = Client::open_serial(&port)?;
    println!("system info: {:?}", client.system_info().raw);
    println!("sensors: {:?}", client.sensor_info());
    print_logs(&mut client);

    let config = demo_config();
    let metadata = client.setup_single(&config, None)?.clone();
    print_logs(&mut client);
    println!("metadata: {metadata:?}");

    client.start()?;
    for _ in 0..frames {
        let measurement = client.next_measurement()?;
        print_logs(&mut client);
        let (peak_index, peak) = strongest_point(measurement.frame().sweep(0).unwrap_or(&[]));
        let distance = config.subsweeps[0].distance_m(peak_index, metadata.base_step_length_m);
        println!(
            "tick {:>10}  temp {:>3} °C  sat {}  peak |IQ| {peak:>8.1} at {distance:.3} m",
            measurement.info().tick,
            measurement.info().temperature,
            measurement.info().data_saturated,
        );
    }

    client.stop()?;
    print_logs(&mut client);

    Ok(())
}

/// Prints the server log messages that arrived since the last call.
fn print_logs<L: Link>(client: &mut Client<L>) {
    for log in client.take_logs() {
        println!(
            "log {:>10}  {:<7} {}: {}",
            log.timestamp, log.level, log.module, log.log
        );
    }
}

/// Returns a config for 0.2 m to 1.4 m with 16 sweeps per frame at 10 Hz.
fn demo_config() -> SensorConfig {
    let mut config = SensorConfig {
        sweeps_per_frame: 16,
        frame_rate: Some(10.0),
        ..SensorConfig::default()
    };
    config.subsweeps[0].start_point = 80;
    config.subsweeps[0].num_points = 120;
    config.subsweeps[0].step_length = 4;
    config.subsweeps[0].profile = Profile::Profile2;
    config
}

/// Returns the index and amplitude of the strongest point of a sweep.
fn strongest_point(sweep: &[a121::Iq]) -> (u16, f32) {
    sweep
        .iter()
        .enumerate()
        .map(|(i, iq)| (i, f32::from(iq.re).hypot(f32::from(iq.im))))
        .max_by(|a, b| a.1.total_cmp(&b.1))
        .map_or((0, 0.0), |(i, amp)| {
            (u16::try_from(i).unwrap_or(u16::MAX), amp)
        })
}
