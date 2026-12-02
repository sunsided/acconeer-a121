//! Compares the compensation techniques with the Acconeer Python Exploration Tool.
//!
//! `tests/fixtures/generate.py` writes the golden data with
//! `tests/fixtures/compensation.py`.

use a121::{Frame, Iq, Profile};
use a121_dsp::compensation::{
    CoherentBackground, align_to_loopback, distance_offset_m, loopback_peak_location_m,
    subtract_leakage, temperature_adjustment_factors,
};
use num_complex::Complex64;
use serde_json::Value;

/// Absolute tolerance, relative to the larger of 1 and the expected value.
const TOLERANCE: f64 = 1e-9;

/// Loads the golden data.
fn golden() -> Value {
    serde_json::from_str(include_str!("fixtures/compensation.json"))
        .expect("compensation.json is valid")
}

/// Returns a JSON number as `f64`.
fn num(value: &Value) -> f64 {
    value.as_f64().expect("value is a number")
}

/// Returns a JSON array of numbers.
fn nums(value: &Value) -> Vec<f64> {
    value
        .as_array()
        .expect("value is an array")
        .iter()
        .map(num)
        .collect()
}

/// Returns a flat JSON list `[re, im, ...]` as complex numbers.
fn complex(value: &Value) -> Vec<Complex64> {
    nums(value)
        .chunks(2)
        .map(|c| Complex64::new(c[0], c[1]))
        .collect()
}

/// Returns a profile from its number.
fn profile(value: &Value) -> Profile {
    let number = value.as_u64().expect("profile is a number");
    Profile::ALL
        .into_iter()
        .find(|p| u64::from(p.number()) == number)
        .expect("profile 1 to 5")
}

/// Asserts that two values agree to [`TOLERANCE`].
fn assert_close(actual: f64, expected: f64, what: &str) {
    assert!(
        (actual - expected).abs() <= TOLERANCE * expected.abs().max(1.0),
        "{what}: {actual} != {expected}"
    );
}

/// Asserts that two complex slices agree to [`TOLERANCE`].
fn assert_complex_close(actual: &[Complex64], expected: &[Complex64], what: &str) {
    assert_eq!(actual.len(), expected.len(), "{what}: lengths");
    for (a, e) in actual.iter().zip(expected) {
        assert_close(a.re, e.re, what);
        assert_close(a.im, e.im, what);
    }
}

#[test]
fn temperature_factors_match_python() {
    for case in golden()["temperature"].as_array().expect("cases") {
        let (signal, deviation) = temperature_adjustment_factors(
            num(&case["reference"]),
            num(&case["current"]),
            profile(&case["profile"]),
        );
        assert_close(signal, num(&case["signal"]), "signal factor");
        assert_close(deviation, num(&case["deviation"]), "deviation factor");
    }
}

#[test]
fn distance_offsets_match_python() {
    for case in golden()["offsets"].as_array().expect("cases") {
        let offset = distance_offset_m(
            case["location"].as_f64(),
            profile(&case["profile"]),
            case["temperature"].as_f64(),
        );
        assert_close(offset, num(&case["offset"]), &format!("offset {case}"));
    }
}

#[test]
fn loopback_peak_matches_python() {
    let golden = golden();
    let case = &golden["loopback_peak"];
    let values: Vec<i16> = case["iq"]
        .as_array()
        .expect("iq is an array")
        .iter()
        .map(|v| i16::try_from(v.as_i64().expect("integer")).expect("fits i16"))
        .collect();
    let data: Vec<Iq> = values
        .chunks(2)
        .map(|c| Iq { re: c[0], im: c[1] })
        .collect();
    let frame = Frame::new(&data, data.len()).expect("one sweep");
    let location = loopback_peak_location_m(&frame).expect("peak inside the sweep");
    assert_close(location, num(&case["location"]), "loopback peak");
}

#[test]
fn phase_jitter_compensation_matches_python() {
    let golden = golden();
    let case = &golden["leakage"];
    let leakage = complex(&case["leakage"]);
    let reference = nums(&case["reference"]);
    let angles = nums(&case["angles"]);
    let expected = complex(&case["compensated"]);

    let mut frame = complex(&case["frame"]);
    subtract_leakage(&mut frame, &leakage, &reference, &angles).expect("lengths match");
    assert_complex_close(&frame, &expected, "subtract_leakage");

    // One recorded frame is the leakage calibration of the Python tool.
    let mut background = CoherentBackground::new();
    background
        .add(&leakage, Some(&reference))
        .expect("first frame");
    let mut frame = complex(&case["frame"]);
    background
        .subtract(&mut frame, Some(&angles))
        .expect("lengths match");
    assert_complex_close(&frame, &expected, "CoherentBackground");
}

#[test]
fn loopback_alignment_matches_python() {
    let golden = golden();
    let case = &golden["alignment"];
    let aligned: Vec<Complex64> = complex(&case["measured"])
        .into_iter()
        .zip(complex(&case["loopback"]))
        .map(|(m, l)| align_to_loopback(m, l))
        .collect();
    assert_complex_close(&aligned, &complex(&case["aligned"]), "alignment");
}
