//! Feature `rss-distance`: runs Acconeer's distance detector instead of the Exploration
//! Server and logs each result over defmt.
//!
//! A bench check of the `a121_rss::distance` wrapper. It needs SWD for the defmt log.

use core::convert::Infallible;

use a121_rss::distance::{Config, Detector, DetectorResult};
use a121_rss::{Error, Rss, Sensor};
use xm125_fw::command::SENSOR_ID;

use crate::board::Pins;

/// Longest wait for one sensor interrupt, in milliseconds.
const TIMEOUT_MS: u32 = 2000;

/// Start of the measured range in meters.
const START_M: f32 = 0.25;

/// End of the measured range in meters.
const END_M: f32 = 3.0;

/// Runs the distance detector until an error occurs, then stops with the error.
pub fn run(rss: &Rss, pins: &mut Pins, buffer: &mut [u8]) -> ! {
    let Err(error) = measure(rss, pins, buffer);
    // Not the `Display` of `Error`: its config error text links the float formatter.
    match error {
        Error::Rss(operation) => {
            defmt::panic!("RSS call failed: {}", defmt::Debug2Format(&operation))
        }
        Error::BufferTooSmall {
            required,
            available,
        } => {
            defmt::panic!(
                "buffer too small: {=u32} of {=u32} bytes",
                available,
                required
            )
        }
        Error::InvalidParameter(name) => defmt::panic!("invalid parameter: {=str}", name),
        Error::InterruptTimeout => defmt::panic!("sensor interrupt timeout"),
        _ => defmt::panic!("distance detector failed"),
    }
}

/// Calibrates the sensor and the detector, then logs one result after the other.
///
/// A result with `calibration_needed` calibrates the sensor again and updates the
/// detector calibration.
///
/// # Errors
///
/// Returns the first error of the sensor or the detector.
fn measure(rss: &Rss, pins: &mut Pins, buffer: &mut [u8]) -> Result<Infallible, Error> {
    let config = Config {
        start_m: Some(START_M),
        end_m: Some(END_M),
        ..Config::default()
    };
    let mut detector = Detector::new(rss, &config)?;
    defmt::info!(
        "distance detector: needs buffer {=u32} B (have {=usize} B), static calibration {=u32} B, {=u8} frames per result",
        detector.buffer_size(),
        buffer.len(),
        detector.static_calibration_size(),
        detector.frames_per_result()
    );
    detector.log_config();

    let mut sensor = Sensor::create(rss, u32::from(SENSOR_ID), pins)?;
    let mut sensor_calibration = sensor.calibrate(buffer, TIMEOUT_MS)?;
    let mut calibration =
        detector.calibrate(&mut sensor, &sensor_calibration, buffer, TIMEOUT_MS)?;

    loop {
        let result = detector.measure(
            &mut sensor,
            &sensor_calibration,
            &mut calibration,
            buffer,
            TIMEOUT_MS,
        )?;
        log_result(&result);

        if result.calibration_needed {
            defmt::info!("calibration needed");
            sensor_calibration = sensor.calibrate(buffer, TIMEOUT_MS)?;
            detector.update_calibration(
                &mut sensor,
                &sensor_calibration,
                &mut calibration,
                buffer,
                TIMEOUT_MS,
            )?;
        }
    }
}

/// Logs the reflectors and the flags of one result.
fn log_result(result: &DetectorResult) {
    defmt::info!(
        "{=usize} reflectors, near edge {=bool}, {=i16} degC",
        result.reflectors.len(),
        result.near_start_edge,
        result.temperature
    );
    for reflector in &result.reflectors {
        defmt::info!(
            "  {=f32} m, {=f32} dB",
            reflector.distance_m,
            reflector.strength_db
        );
    }
}
