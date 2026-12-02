//! Feature `rss-distance`: runs Acconeer's distance detector instead of the Exploration
//! Server and logs each result.
//!
//! A bench check of the `a121_rss::distance` wrapper. The log goes to defmt and to the
//! host UART. The UART gets Exploration protocol log messages, one JSON line each, the
//! same shape as the server (see [`xm125_fw::log`]). The demo does not serve the protocol,
//! so it writes the waiting lines after each result. Read them with any serial terminal
//! at 115200 baud.

use core::convert::Infallible;

use a121_rss::distance::{Config, Detector, DetectorResult};
use a121_rss::{Error, Rss, Sensor};
use embassy_stm32::mode::Blocking;
use embassy_stm32::usart::Uart;
use xm125_fw::command::SENSOR_ID;
use xm125_fw::log::{FIRMWARE_MODULE, Level};

use crate::board::Pins;
use crate::error_text::ErrorText;
use crate::link::UartWriter;
use crate::uart_log;

/// Longest wait for one sensor interrupt, in milliseconds.
const TIMEOUT_MS: u32 = 2000;

/// Start of the measured range in meters.
const START_M: f32 = 0.25;

/// End of the measured range in meters.
const END_M: f32 = 3.0;

/// Largest absolute value that [`round`] gives.
const ROUND_LIMIT: f32 = 1.0e6;

/// Runs the distance detector until an error occurs, then stops with the error.
pub fn run(rss: &Rss, pins: &mut Pins, mut uart: Uart<'static, Blocking>, buffer: &mut [u8]) -> ! {
    let Err(error) = measure(rss, pins, &mut uart, buffer);
    // Not the `Display` of `Error`: its config error text links the float formatter.
    uart_log::event(
        Level::Error,
        FIRMWARE_MODULE,
        format_args!("distance detector failed: {}", ErrorText(error)),
    );
    flush(&mut uart);

    defmt::panic!("distance detector failed");
}

/// Calibrates the sensor and the detector, then logs one result after the other.
///
/// A result with `calibration_needed` calibrates the sensor again and updates the
/// detector calibration.
///
/// # Errors
///
/// Returns the first error of the sensor or the detector.
fn measure(
    rss: &Rss,
    pins: &mut Pins,
    uart: &mut Uart<'static, Blocking>,
    buffer: &mut [u8],
) -> Result<Infallible, Error> {
    let config = Config {
        start_m: Some(START_M),
        end_m: Some(END_M),
        ..Config::default()
    };
    let mut detector = Detector::new(rss, &config)?;
    log_sizes(&detector, buffer.len());
    detector.log_config();
    flush(uart);

    let mut sensor = Sensor::create(rss, u32::from(SENSOR_ID), pins)?;
    let mut sensor_calibration = sensor.calibrate(buffer, TIMEOUT_MS)?;
    let mut calibration =
        detector.calibrate(&mut sensor, &sensor_calibration, buffer, TIMEOUT_MS)?;
    info(format_args!("sensor and detector calibrated"));

    loop {
        let result = detector.measure(
            &mut sensor,
            &sensor_calibration,
            &mut calibration,
            buffer,
            TIMEOUT_MS,
        )?;
        log_result(&result);
        flush(uart);

        if result.calibration_needed {
            info(format_args!("calibration needed: recalibrate"));
            // Send it now; the recalibration below takes a while.
            flush(uart);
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

/// Logs the buffer sizes and the frames per result of the detector.
fn log_sizes(detector: &Detector<'_>, buffer_len: usize) {
    info(format_args!(
        "distance detector: needs buffer {} B (have {buffer_len} B), static calibration {} B, {} frames per result",
        detector.buffer_size(),
        detector.static_calibration_size(),
        detector.frames_per_result()
    ));
}

/// Logs the reflectors and the flags of one result.
///
/// Distances are in millimeters and strengths in whole dB: the `core` float formatter
/// does not fit into the flash.
fn log_result(result: &DetectorResult) {
    info(format_args!(
        "{} reflectors, near edge {}, {} degC",
        result.reflectors.len(),
        result.near_start_edge,
        result.temperature
    ));
    for reflector in &result.reflectors {
        info(format_args!(
            "  {} mm, {} dB",
            round(reflector.distance_m * 1000.0),
            round(reflector.strength_db)
        ));
    }
}

/// Logs an `INFO` event of the firmware.
fn info(message: core::fmt::Arguments<'_>) {
    uart_log::event(Level::Info, FIRMWARE_MODULE, message);
}

/// Writes the waiting log lines to the UART. Blocks while the host holds CTS.
fn flush(uart: &mut Uart<'static, Blocking>) {
    if uart_log::write_pending(&mut UartWriter(uart)).is_err() {
        defmt::warn!("UART log not sent");
    }
}

/// Rounds `value` to the nearest integer, clamped to ±[`ROUND_LIMIT`]. NaN gives 0.
fn round(value: f32) -> i32 {
    let clamped = value.clamp(-ROUND_LIMIT, ROUND_LIMIT);
    if clamped.is_nan() {
        return 0;
    }

    let shifted = if clamped < 0.0 {
        clamped - 0.5
    } else {
        clamped + 0.5
    };
    #[expect(
        clippy::cast_possible_truncation,
        reason = "|shifted| <= ROUND_LIMIT + 0.5, checked above; fits into i32"
    )]
    let rounded = shifted as i32;

    rounded
}
