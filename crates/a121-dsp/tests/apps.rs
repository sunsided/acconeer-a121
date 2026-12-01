//! Compares the phase tracking, breathing and vibration applications with the Acconeer
//! Python Exploration Tool.
//!
//! `tests/fixtures/generate.py` writes the golden data with `tests/fixtures/apps.py`.

use a121::{Frame, IdleState, Iq, Profile, SensorConfig, SubsweepConfig};
use a121_dsp::breathing::{self, AppState};
use a121_dsp::{phase_tracking, vibration};
use num_complex::Complex64;
use serde_json::Value;

/// Base step length of the golden metadata, in meters.
const BASE_STEP_M: f64 = 0.0025;

/// Relative tolerance of the `f64` ports.
const TOLERANCE: f64 = 1e-6;

/// Relative tolerance of values that the `f32` presence detector gives.
const PRESENCE_TOLERANCE: f64 = 1e-3;

/// Loads the golden data.
fn golden() -> Value {
    serde_json::from_str(include_str!("fixtures/apps.json")).expect("apps.json is valid")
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
    let flat: Vec<i16> = value.as_array().unwrap().iter().map(int).collect();
    flat.as_chunks::<2>()
        .0
        .iter()
        .map(|[re, im]| Iq::new(*re, *im))
        .collect()
}

/// Converts a flat `[re, im, ...]` JSON array with `null` for NaN to complex values.
fn complex(value: &Value) -> Vec<Complex64> {
    nums(value)
        .as_chunks::<2>()
        .0
        .iter()
        .map(|[re, im]| Complex64::new(*re, *im))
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
        e["enable_loopback"].as_bool().unwrap(),
        "{what} loopback"
    );
    assert_eq!(
        s.phase_enhancement,
        e["phase_enhancement"].as_bool().unwrap(),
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
        e["continuous_sweep_mode"].as_bool().unwrap(),
        "{what} continuous"
    );
    assert_eq!(
        sensor.double_buffering,
        e["double_buffering"].as_bool().unwrap(),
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

/// Converts a small golden value to `f32`.
#[expect(
    clippy::cast_possible_truncation,
    reason = "golden rates are small round numbers, exact in f32"
)]
fn as_f32(value: f64) -> f32 {
    value as f32
}

/// Returns a sensor config with one subsweep of the golden layout.
fn layout(golden: &Value, sweeps_per_frame: u16) -> SensorConfig {
    let mut config = SensorConfig {
        sweeps_per_frame,
        ..SensorConfig::default()
    };
    config.subsweeps[0].start_point = int(&golden["start_point"]);
    config.subsweeps[0].num_points = int(&golden["points"]);
    config.subsweeps[0].step_length = int(&golden["step_length"]);
    config
}

#[test]
fn phase_tracking_sensor_config_matches_python() {
    let golden = golden();
    assert_sensor(
        &phase_tracking::sensor_config(),
        &golden["phase_tracking"]["sensor_config"],
        "phase tracking",
    );
}

#[test]
fn phase_tracking_processor_matches_python() {
    let golden = golden();
    let pt = &golden["phase_tracking"];
    let mut config = layout(pt, 5);
    config.sweep_rate = Some(as_f32(num(&pt["sweep_rate"])));
    config.continuous_sweep_mode = true;
    config.double_buffering = true;
    let processor_config = phase_tracking::ProcessorConfig {
        threshold: num(&pt["threshold"]),
    };
    let mut processor =
        phase_tracking::Processor::new(&config, BASE_STEP_M, processor_config).unwrap();
    let points: usize = int(&pt["points"]);

    for (index, e) in pt["frames"].as_array().unwrap().iter().enumerate() {
        let what = format!("phase tracking frame {index}");
        let iq = samples(&e["iq"]);
        let r = processor
            .process(&Frame::new(&iq, points).unwrap())
            .unwrap();

        assert_all_close(
            &r.lp_abs_sweep,
            &nums(&e["lp_abs_sweep"]),
            &format!("{what} lp"),
        );
        assert_all_close(
            &r.angle_sweep,
            &nums(&e["angle_sweep"]),
            &format!("{what} angle"),
        );
        assert_all_close(
            &r.rel_time_stamps,
            &nums(&e["rel_time_stamps"]),
            &format!("{what} time"),
        );
        assert_all_close(
            &r.distance_history,
            &nums(&e["distance_history"]),
            &format!("{what} history"),
        );
        assert_option(r.peak_loc_m, &e["peak_loc_m"], &format!("{what} peak"));

        let expected = complex(&e["iq_history"]);
        assert_eq!(r.iq_history.len(), expected.len(), "{what} iq history");
        for (i, (a, e)) in r.iq_history.iter().zip(&expected).enumerate() {
            assert_close(a.re, e.re, TOLERANCE, &format!("{what} iq history[{i}].re"));
            assert_close(a.im, e.im, TOLERANCE, &format!("{what} iq history[{i}].im"));
        }
    }
}

/// Builds a breathing app config from the JSON fields of the generator.
fn breathing_app_config(fields: &Value) -> breathing::AppConfig {
    let mut config = breathing::AppConfig::default();

    for (key, value) in fields.as_object().unwrap() {
        match key.as_str() {
            "start_m" => config.start_m = num(value),
            "end_m" => config.end_m = num(value),
            "profile" => config.profile = profile(value),
            "hwaas" => config.hwaas = int(value),
            "sweeps_per_frame" => config.sweeps_per_frame = int(value),
            "frame_rate" => config.frame_rate = as_f32(num(value)),
            other => panic!("unknown breathing config field {other}"),
        }
    }

    config
}

#[test]
fn breathing_sensor_config_matches_python() {
    let golden = golden();

    for case in golden["breathing"]["configs"].as_array().unwrap() {
        let (app, what) = match case["preset"].as_str() {
            Some("sitting") => (breathing::AppConfig::sitting(), "sitting".to_owned()),
            Some("infant") => (breathing::AppConfig::infant(), "infant".to_owned()),
            Some(other) => panic!("unknown preset {other}"),
            None => (
                breathing_app_config(&case["config"]),
                format!("breathing config {}", case["config"]),
            ),
        };

        if let Some(threshold) = case["intra_detection_threshold"].as_f64() {
            assert_close(
                f64::from(app.processor.presence.intra_detection_threshold),
                threshold,
                TOLERANCE,
                &format!("{what} intra threshold"),
            );
        }

        assert_sensor(&app.sensor_config().unwrap(), &case["sensor"], &what);
    }
}

/// Returns the Python name of an app state.
fn app_state_name(state: AppState) -> &'static str {
    match state {
        AppState::Init => "INIT_STATE",
        AppState::NoPresenceDetected => "NO_PRESENCE_DETECTED",
        AppState::IntraPresenceDetected => "INTRA_PRESENCE_DETECTED",
        AppState::DetermineDistanceEstimate => "DETERMINE_DISTANCE_ESTIMATE",
        AppState::EstimateBreathingRate => "ESTIMATE_BREATHING_RATE",
    }
}

/// Asserts the visible values of a breathing result.
fn assert_breathing(r: &breathing::ProcessorResult, e: &Value, what: &str) {
    assert_eq!(
        app_state_name(r.app_state),
        e["app_state"].as_str().unwrap(),
        "{what} state"
    );
    let expected_range = e["distances"]
        .as_array()
        .map(|range| (int(&range[0]), int(&range[1])));
    assert_eq!(r.distances_being_analyzed, expected_range, "{what} range");
    assert_close(
        f64::from(r.presence.intra_presence_score),
        num(&e["intra_score"]),
        PRESENCE_TOLERANCE,
        &format!("{what} intra"),
    );
    assert_close(
        f64::from(r.presence.inter_presence_score),
        num(&e["inter_score"]),
        PRESENCE_TOLERANCE,
        &format!("{what} inter"),
    );
    assert_eq!(
        r.presence.presence_detected,
        e["detected"].as_bool().unwrap(),
        "{what} detected"
    );
    assert_option(
        r.breathing.as_ref().and_then(|b| b.breathing_rate),
        &e["breathing_rate"],
        &format!("{what} rate"),
    );
}

#[test]
fn breathing_processor_matches_python() {
    let golden = golden();
    let br = &golden["breathing"];
    let mut config = layout(br, 8);
    config.frame_rate = Some(as_f32(num(&br["frame_rate"])));
    let band = &br["breathing"];
    let processor_config = |use_presence| breathing::ProcessorConfig {
        distance_determination_duration_s: 2.0,
        use_presence_processor: use_presence,
        breathing: breathing::BreathingConfig {
            lowest_breathing_rate: num(&band["lowest_breathing_rate"]),
            highest_breathing_rate: num(&band["highest_breathing_rate"]),
            time_series_length_s: num(&band["time_series_length_s"]),
        },
        ..breathing::ProcessorConfig::default()
    };
    let mut with_presence =
        breathing::Processor::new(&config, BASE_STEP_M, processor_config(true)).unwrap();
    let mut all_points =
        breathing::Processor::new(&config, BASE_STEP_M, processor_config(false)).unwrap();
    let points: usize = int(&br["points"]);

    assert_all_close(
        with_presence.frequencies(),
        &nums(&br["frequencies"]),
        "breathing frequencies",
    );

    for (index, e) in br["frames"].as_array().unwrap().iter().enumerate() {
        let what = format!("breathing frame {index}");
        let iq = samples(&e["iq"]);
        let frame = Frame::new(&iq, points).unwrap();
        let r = with_presence.process(&frame).unwrap();
        let r_all = all_points.process(&frame).unwrap();

        assert_breathing(&r, &e["presence"], &what);
        assert_breathing(&r_all, &e["all_points"], &format!("{what} all points"));
        assert_breathing_extra(&r, e, &what);
    }
}

/// Asserts the spectrum, motion and histories where the golden frame has them.
fn assert_breathing_extra(r: &breathing::ProcessorResult, e: &Value, what: &str) {
    let fields = [
        "psd",
        "breathing_motion",
        "breathing_rate_history",
        "all_breathing_rate_history",
    ];

    for field in fields {
        if e[field].is_null() {
            continue;
        }

        let b = r
            .breathing
            .as_ref()
            .expect("golden frame has a breathing result");
        let actual = match field {
            "psd" => &b.psd,
            "breathing_motion" => &b.breathing_motion,
            "breathing_rate_history" => &b.breathing_rate_history,
            _ => &b.all_breathing_rate_history,
        };
        assert_all_close(actual, &nums(&e[field]), &format!("{what} {field}"));
    }
}

/// Builds a vibration app config from the JSON fields of the generator.
fn vibration_app_config(fields: &Value) -> vibration::AppConfig {
    let mut config = vibration::AppConfig::default();

    for (key, value) in fields.as_object().unwrap() {
        match key.as_str() {
            "measured_point" => config.measured_point = int(value),
            "profile" => config.profile = profile(value),
            "hwaas" => config.hwaas = int(value),
            "sweep_rate" => config.sweep_rate = as_f32(num(value)),
            "sweeps_per_frame" => config.sweeps_per_frame = int(value),
            "continuous_sweep_mode" => config.continuous_sweep_mode = value.as_bool().unwrap(),
            "double_buffering" => config.double_buffering = value.as_bool().unwrap(),
            "low_frequency_enhancement" => {
                config.processor.low_frequency_enhancement = value.as_bool().unwrap();
            }
            other => panic!("unknown vibration config field {other}"),
        }
    }

    config
}

#[test]
fn vibration_sensor_config_matches_python() {
    let golden = golden();

    for case in golden["vibration"]["configs"].as_array().unwrap() {
        let (app, what) = match case["preset"].as_str() {
            Some("low_frequency") => (vibration::AppConfig::low_frequency(), "low".to_owned()),
            Some("high_frequency") => (vibration::AppConfig::high_frequency(), "high".to_owned()),
            Some(other) => panic!("unknown preset {other}"),
            None => (
                vibration_app_config(&case["config"]),
                format!("vibration config {}", case["config"]),
            ),
        };

        if let Some(lp_coeff) = case["lp_coeff"].as_f64() {
            assert_close(app.processor.lp_coeff, lp_coeff, TOLERANCE, &what);
        }

        assert_sensor(&app.sensor_config().unwrap(), &case["sensor"], &what);
    }
}

/// Returns the sensor config of a vibration scenario.
fn vibration_sensor(s: &Value) -> SensorConfig {
    let continuous = s["continuous"].as_bool().unwrap();
    let mut config = SensorConfig {
        sweeps_per_frame: int(&s["spf"]),
        sweep_rate: Some(as_f32(num(&s["sweep_rate"]))),
        continuous_sweep_mode: continuous,
        double_buffering: continuous,
        inter_frame_idle_state: IdleState::Ready,
        ..SensorConfig::default()
    };
    config.subsweeps[0] = SubsweepConfig {
        start_point: 80,
        num_points: 1,
        ..SubsweepConfig::default()
    };

    if s["lfe"].as_bool().unwrap() {
        let loopback = SubsweepConfig {
            start_point: 0,
            num_points: 1,
            profile: Profile::Profile5,
            enable_loopback: true,
            ..SubsweepConfig::default()
        };
        config.subsweeps.insert(0, loopback).unwrap();
    }

    config
}

/// Builds the vibration processor config of a scenario.
fn vibration_processor(fields: &Value) -> vibration::ProcessorConfig {
    let mut config = vibration::ProcessorConfig::default();

    for (key, value) in fields.as_object().unwrap() {
        match key.as_str() {
            "time_series_length" => config.time_series_length = int(value),
            "lp_coeff" => config.lp_coeff = num(value),
            "threshold_margin" => config.threshold_margin = num(value),
            "low_frequency_enhancement" => {
                config.low_frequency_enhancement = value.as_bool().unwrap();
            }
            "reported_displacement_mode" => {
                config.reported_displacement_mode = vibration::ReportedDisplacement::PeakToPeak;
            }
            other => panic!("unknown vibration processor field {other}"),
        }
    }

    config
}

/// Asserts an optional vector against a JSON array or `null`.
fn assert_optional_all(actual: Option<&Vec<f64>>, expected: &Value, what: &str) {
    match actual {
        Some(a) => assert_all_close(a, &nums(expected), what),
        None => assert!(expected.is_null(), "{what}: missing"),
    }
}

#[test]
fn vibration_processor_matches_python() {
    let golden = golden();

    for scenario in golden["vibration"]["scenarios"].as_array().unwrap() {
        let name = scenario["name"].as_str().unwrap();
        let sensor = vibration_sensor(&scenario["sensor"]);
        let mut processor =
            vibration::Processor::new(&sensor, vibration_processor(&scenario["processor"]))
                .unwrap();
        let sweep_len = sensor.subsweeps.len();

        assert_all_close(
            processor.frequencies(),
            &nums(&scenario["frequencies"]),
            &format!("{name} frequencies"),
        );

        for (index, e) in scenario["frames"].as_array().unwrap().iter().enumerate() {
            let what = format!("vibration {name} frame {index}");
            let iq = samples(&e["iq"]);
            let r = processor
                .process(&Frame::new(&iq, sweep_len).unwrap())
                .unwrap();

            assert_close(
                r.max_sweep_amplitude,
                num(&e["max_sweep_amplitude"]),
                TOLERANCE,
                &format!("{what} amplitude"),
            );
            assert_optional_all(
                r.lp_displacements.as_ref(),
                &e["lp_displacements"],
                &format!("{what} lp"),
            );
            assert_optional_all(
                r.zm_time_series.as_ref(),
                &e["zm_time_series"],
                &format!("{what} time series"),
            );
            assert_optional_all(
                r.lp_displacements_threshold.as_ref(),
                &e["threshold"],
                &format!("{what} threshold"),
            );
            assert_option(
                r.time_series_std,
                &e["time_series_std"],
                &format!("{what} std"),
            );
            assert_all_close(
                &r.peak_displacements,
                &nums(&e["peak_displacements"]),
                &format!("{what} peaks"),
            );
            assert_all_close(
                &r.peak_frequencies,
                &nums(&e["peak_frequencies"]),
                &format!("{what} peak frequencies"),
            );
        }
    }
}
