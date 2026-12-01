//! Compares the parking, hand motion, surface velocity and cargo applications with the
//! Acconeer Python Exploration Tool.
//!
//! `tests/fixtures/generate.py` writes the golden data with `tests/fixtures/apps3.py`.

use a121::{Frame, IdleState, Iq, Profile, SensorConfig, SubsweepConfig};
use a121_dsp::parking;
use serde_json::Value;

/// Base step length of the golden metadata, in meters.
const BASE_STEP_M: f64 = 0.0025;

/// Relative tolerance of the `f64` ports.
const TOLERANCE: f64 = 1e-6;

/// Loads the golden data.
fn golden() -> Value {
    serde_json::from_str(include_str!("fixtures/apps3.json")).expect("apps3.json is valid")
}

/// Returns a JSON number as `f64`.
fn num(value: &Value) -> f64 {
    value.as_f64().expect("value is a number")
}

/// Returns a JSON array of numbers; `null` becomes NaN.
fn nums(value: &Value) -> Vec<f64> {
    value
        .as_array()
        .expect("value is an array")
        .iter()
        .map(|v| v.as_f64().unwrap_or(f64::NAN))
        .collect()
}

/// Returns a JSON integer as `T`.
fn int<T: TryFrom<i64>>(value: &Value) -> T {
    T::try_from(value.as_i64().expect("value is an integer"))
        .ok()
        .expect("integer is in range")
}

/// Returns a JSON array of integers as `T`.
fn ints<T: TryFrom<i64>>(value: &Value) -> Vec<T> {
    value
        .as_array()
        .expect("value is an array")
        .iter()
        .map(int)
        .collect()
}

/// Returns a JSON boolean.
fn boolean(value: &Value) -> bool {
    value.as_bool().expect("value is a boolean")
}

/// Asserts that two values agree to a relative tolerance. NaN equals NaN.
fn assert_close(actual: f64, expected: f64, tolerance: f64, what: &str) {
    let tolerance = tolerance * expected.abs().max(1.0);
    let both_nan = actual.is_nan() && expected.is_nan();
    assert!(
        both_nan || (actual - expected).abs() <= tolerance,
        "{what}: {actual} != {expected}"
    );
}

/// Asserts that two slices agree element-wise to [`TOLERANCE`].
fn assert_all_close(actual: &[f64], expected: &[f64], what: &str) {
    assert_eq!(actual.len(), expected.len(), "{what}: length");
    for (i, (a, e)) in actual.iter().zip(expected).enumerate() {
        assert_close(*a, *e, TOLERANCE, &format!("{what}[{i}]"));
    }
}

/// Asserts that an optional value matches a JSON number or `null`.
fn assert_option(actual: Option<f64>, expected: &Value, what: &str) {
    match (actual, expected.as_f64()) {
        (Some(a), Some(e)) => assert_close(a, e, TOLERANCE, what),
        (None, None) => {}
        _ => panic!("{what}: {actual:?} != {expected}"),
    }
}

/// Converts a flat `[re, im, ...]` JSON array to samples.
fn samples(value: &Value) -> Vec<Iq> {
    let flat: Vec<i16> = ints(value);
    flat.as_chunks::<2>()
        .0
        .iter()
        .map(|[re, im]| Iq::new(*re, *im))
        .collect()
}

/// Returns the profile of a JSON profile number.
fn profile(value: &Value) -> Profile {
    Profile::from_number(int(value)).expect("profile is 1 to 5")
}

/// Returns the name of an idle state as the Python tool spells it.
fn idle_state_name(state: IdleState) -> &'static str {
    match state {
        IdleState::DeepSleep => "DEEP_SLEEP",
        IdleState::Sleep => "SLEEP",
        IdleState::Ready => "READY",
    }
}

/// Asserts that a subsweep matches the Python subsweep fields.
fn assert_subsweep(s: &SubsweepConfig, e: &Value, what: &str) {
    assert_eq!(s.start_point, int::<i32>(&e["start_point"]), "{what} start");
    assert_eq!(s.num_points, int::<u16>(&e["num_points"]), "{what} points");
    assert_eq!(s.step_length, int::<u16>(&e["step_length"]), "{what} step");
    assert_eq!(s.profile, profile(&e["profile"]), "{what} profile");
    assert_eq!(s.hwaas, int::<u16>(&e["hwaas"]), "{what} hwaas");
    assert_eq!(
        s.receiver_gain,
        int::<u8>(&e["receiver_gain"]),
        "{what} gain"
    );
    assert_eq!(
        s.enable_loopback,
        boolean(&e["enable_loopback"]),
        "{what} loopback"
    );
    assert_eq!(
        s.phase_enhancement,
        boolean(&e["phase_enhancement"]),
        "{what} phase enhancement"
    );
    assert_eq!(s.prf.frequency_hz(), int::<u32>(&e["prf_hz"]), "{what} prf");
}

/// Asserts that a sensor config matches the Python sensor config fields.
fn assert_sensor(sensor: &SensorConfig, e: &Value, what: &str) {
    assert_eq!(
        sensor.sweeps_per_frame,
        int::<u16>(&e["sweeps_per_frame"]),
        "{what} spf"
    );
    assert_option(
        sensor.sweep_rate.map(f64::from),
        &e["sweep_rate"],
        &format!("{what} sweep rate"),
    );
    assert_option(
        sensor.frame_rate.map(f64::from),
        &e["frame_rate"],
        &format!("{what} frame rate"),
    );
    assert_eq!(
        sensor.continuous_sweep_mode,
        boolean(&e["continuous_sweep_mode"]),
        "{what} continuous"
    );
    assert_eq!(
        sensor.double_buffering,
        boolean(&e["double_buffering"]),
        "{what} double buffering"
    );
    assert_eq!(
        idle_state_name(sensor.inter_frame_idle_state),
        e["inter_frame_idle_state"].as_str().unwrap(),
        "{what} frame idle"
    );
    assert_eq!(
        idle_state_name(sensor.inter_sweep_idle_state),
        e["inter_sweep_idle_state"].as_str().unwrap(),
        "{what} sweep idle"
    );

    let expected = e["subsweeps"].as_array().unwrap();
    assert_eq!(sensor.subsweeps.len(), expected.len(), "{what} subsweeps");
    for (i, (s, e)) in sensor.subsweeps.iter().zip(expected).enumerate() {
        assert_subsweep(s, e, &format!("{what} subsweep {i}"));
    }
}

/// Builds a parking config from the JSON fields of the generator.
fn parking_config(fields: &Value) -> parking::AppConfig {
    let mut config = parking::AppConfig::default();

    for (key, value) in fields.as_object().unwrap() {
        match key.as_str() {
            "range_start_m" => config.range_start_m = num(value),
            "range_end_m" => config.range_end_m = num(value),
            "profile" => config.profile = profile(value),
            "hwaas" => config.hwaas = int(value),
            "update_rate" => config.update_rate = num(value),
            "queue_length_n" => config.queue_length_n = int(value),
            "amplitude_threshold" => config.amplitude_threshold = num(value),
            "weighted_distance_threshold_m" => config.weighted_distance_threshold_m = num(value),
            "obstruction_detection" => config.obstruction_detection = boolean(value),
            "obstruction_start_m" => config.obstruction_start_m = num(value),
            "obstruction_end_m" => config.obstruction_end_m = num(value),
            "obstruction_distance_threshold" => {
                config.obstruction_distance_threshold = num(value);
            }
            other => panic!("unknown parking field {other}"),
        }
    }

    config
}

#[test]
fn parking_config_matches_python() {
    let golden = golden();

    for case in golden["parking"]["configs"].as_array().unwrap() {
        let (config, what) = match case["preset"].as_str() {
            Some("default") => (parking::AppConfig::default(), "default".to_owned()),
            Some("ground") => (parking::AppConfig::ground(), "ground".to_owned()),
            Some("pole") => (parking::AppConfig::pole(), "pole".to_owned()),
            Some(other) => panic!("unknown preset {other}"),
            None => (
                parking_config(&case["config"]),
                format!("parking {}", case["config"]),
            ),
        };
        let session = config.session_config(1);

        assert_sensor(&config.sensor_config(), &case["sensor"], &what);
        assert_option(
            session.update_rate.map(f64::from),
            &case["update_rate"],
            &format!("{what} update rate"),
        );
    }
}

/// Returns the samples and the temperature of a golden frame.
fn parking_frame(e: &Value) -> (Vec<Iq>, i16) {
    (samples(&e["iq"]), int(&e["temperature"]))
}

/// Calibrates a parking scenario and checks the context.
fn parking_context(config: &parking::AppConfig, scenario: &Value) -> parking::Context {
    let points = usize::try_from(config.sensor_config().sweep_points()).unwrap();
    let frames: Vec<_> = scenario["calibration"]
        .as_array()
        .unwrap()
        .iter()
        .map(|c| {
            let (tx_off, temperature) = parking_frame(&c["tx_off"]);
            let obstruction =
                (!c["obstruction"].is_null()).then(|| samples(&c["obstruction"]["iq"]));
            (tx_off, obstruction, temperature)
        })
        .collect();
    let calibration: Vec<_> = frames
        .iter()
        .map(
            |(tx_off, obstruction, temperature)| parking::CalibrationFrame {
                tx_off: Frame::new(tx_off, points).unwrap(),
                obstruction: obstruction.as_ref().map(|o| Frame::new(o, points).unwrap()),
                temperature: *temperature,
            },
        )
        .collect();
    let context = parking::Context::calibrate(config, &calibration, BASE_STEP_M).unwrap();

    assert_close(
        context.noise_level,
        num(&scenario["noise_level"]),
        TOLERANCE,
        "noise level",
    );
    assert_close(
        context.calibration_temperature,
        num(&scenario["calibration_temperature"]),
        TOLERANCE,
        "calibration temperature",
    );
    assert_option(
        context.obstruction.map(|o| o.noise_level),
        &scenario["obstruction_noise_level"],
        "obstruction noise level",
    );

    if let Some(obstruction) = context.obstruction {
        assert_all_close(
            &obstruction.center,
            &nums(&scenario["obstruction_center"]),
            "obstruction center",
        );
    }

    context
}

/// Asserts a parking result against a golden frame.
fn assert_parking(r: &parking::AppResult, e: &Value, what: &str) {
    assert_eq!(r.car_detected, boolean(&e["car_detected"]), "{what} car");
    assert_eq!(
        r.obstruction_detected,
        boolean(&e["obstruction_detected"]),
        "{what} obstruction"
    );
    assert_close(
        r.closest_object_m,
        num(&e["closest_object_m"]),
        TOLERANCE,
        &format!("{what} closest"),
    );

    let history: Vec<f64> = r
        .signature_history
        .iter()
        .flat_map(|s| [s.weighted_distance_m, s.max_energy])
        .collect();
    let expected: Vec<f64> = e["signature_history"]
        .as_array()
        .unwrap()
        .iter()
        .flat_map(nums)
        .collect();

    assert_all_close(&history, &expected, &format!("{what} history"));
    assert_all_close(
        &r.parking_data,
        &nums(&e["parking_data"]),
        &format!("{what} data"),
    );
    assert_all_close(
        &r.obstruction_data,
        &nums(&e["obstruction_data"]),
        &format!("{what} obstruction data"),
    );

    match (
        r.obstruction_signature,
        e["obstruction_signature"].is_null(),
    ) {
        (Some(signature), false) => assert_all_close(
            &signature,
            &nums(&e["obstruction_signature"]),
            &format!("{what} obstruction signature"),
        ),
        (None, true) => {}
        (actual, _) => panic!("{what} obstruction signature: {actual:?}"),
    }
}

#[test]
fn parking_app_matches_python() {
    let golden = golden();

    for scenario in golden["parking"]["scenarios"].as_array().unwrap() {
        let name = scenario["name"].as_str().unwrap();
        let config = parking_config(&scenario["config"]);
        let context = parking_context(&config, scenario);
        let mut app = parking::App::new(&config, &context, BASE_STEP_M).unwrap();
        let points = usize::try_from(config.sensor_config().sweep_points()).unwrap();

        for (index, e) in scenario["frames"].as_array().unwrap().iter().enumerate() {
            let (iq, temperature) = parking_frame(e);
            let r = app
                .process(&Frame::new(&iq, points).unwrap(), temperature)
                .unwrap();

            assert_parking(&r, e, &format!("parking {name} frame {index}"));
        }
    }
}
