//! Compares the bilateration processor with the Acconeer Python Exploration Tool.
//!
//! `tests/fixtures/generate.py` writes the golden data with `tests/fixtures/bilateration.py`.

use a121_dsp::bilateration::{Peaks, Processor, ProcessorConfig, Side};
use serde_json::Value;

/// Relative tolerance of the `f64` port. The Kalman math of `minikalman` and numpy round
/// differently.
const TOLERANCE: f64 = 1e-9;

/// Returns a JSON number as `f64`; `null` becomes NaN.
fn num(value: &Value) -> f64 {
    value.as_f64().unwrap_or(f64::NAN)
}

/// Returns a JSON array of numbers; `null` becomes NaN.
fn nums(value: &Value) -> Vec<f64> {
    value
        .as_array()
        .expect("value is an array")
        .iter()
        .map(num)
        .collect()
}

/// Asserts that two values agree to [`TOLERANCE`], relative to the larger of 1 and the
/// expected value. NaN equals NaN.
fn assert_close(actual: f64, expected: f64, what: &str) {
    let tolerance = TOLERANCE * expected.abs().max(1.0);
    let both_nan = actual.is_nan() && expected.is_nan();
    assert!(
        both_nan || (actual - expected).abs() <= tolerance,
        "{what}: {actual} != {expected}"
    );
}

/// Returns the processor config of a scenario.
fn config(scenario: &Value) -> ProcessorConfig {
    ProcessorConfig {
        sensor_spacing_m: num(&scenario["sensor_spacing_m"]),
        max_anticipated_velocity_mps: num(&scenario["max_anticipated_velocity_mps"]),
        dead_reckoning_duration_s: num(&scenario["dead_reckoning_duration_s"]),
        sensitivity: num(&scenario["sensitivity"]),
    }
}

/// Runs one scenario through the processor and compares each frame.
fn check_scenario(index: usize, scenario: &Value) {
    let mut processor =
        Processor::new(&config(scenario), num(&scenario["update_rate"])).expect("valid config");

    for (f, frame) in scenario["frames"]
        .as_array()
        .expect("frames")
        .iter()
        .enumerate()
    {
        let what = format!("scenario {index} frame {f}");
        let (ld, ls) = (
            nums(&frame["left"]["distances"]),
            nums(&frame["left"]["strengths"]),
        );
        let (rd, rs) = (
            nums(&frame["right"]["distances"]),
            nums(&frame["right"]["strengths"]),
        );
        let result = processor.process_peaks(
            Peaks {
                distances: &ld,
                strengths: &ls,
            },
            Peaks {
                distances: &rd,
                strengths: &rs,
            },
        );

        let points = frame["points"].as_array().expect("points");
        assert_eq!(result.points.len(), points.len(), "{what}: points");

        for (actual, expected) in result.points.iter().zip(points) {
            let expected = nums(expected);
            assert_close(actual.angle, expected[0], &format!("{what} angle"));
            assert_close(actual.distance, expected[1], &format!("{what} distance"));
            assert_close(actual.x_coord, expected[2], &format!("{what} x"));
            assert_close(actual.y_coord, expected[3], &format!("{what} y"));
        }

        let objects = frame["objects"].as_array().expect("objects");
        assert_eq!(
            result.objects_without_counterpart.len(),
            objects.len(),
            "{what}: objects"
        );

        for (actual, expected) in result.objects_without_counterpart.iter().zip(objects) {
            let side = match expected["position"].as_str() {
                Some("left") => Side::Left,
                _ => Side::Right,
            };
            assert_eq!(actual.sensor_position, side, "{what}: side");
            assert_close(actual.distance, num(&expected["distance"]), &what);
        }
    }
}

/// The processor gives the points and the objects of the Python tool in each frame.
#[test]
fn bilateration_matches_exptool() {
    let golden: Value = serde_json::from_str(include_str!("fixtures/bilateration.json"))
        .expect("bilateration.json is valid");

    for (index, scenario) in golden.as_array().expect("scenarios").iter().enumerate() {
        check_scenario(index, scenario);
    }
}
