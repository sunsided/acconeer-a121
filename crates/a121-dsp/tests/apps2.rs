//! Compares the touchless button, tank level, waste level and smart presence applications
//! and the presence detector config with the Acconeer Python Exploration Tool.
//!
//! `tests/fixtures/generate.py` writes the golden data with `tests/fixtures/apps2.py`.

use a121::{Frame, IdleState, Iq, Profile, SensorConfig, SubsweepConfig};
use a121_dsp::algo::{PeakSortingMethod, ReflectorShape};
use a121_dsp::distance::{self, ThresholdMethod};
use a121_dsp::presence::DetectorConfig;
use a121_dsp::smart_presence::{self, Mode};
use a121_dsp::{tank_level, touchless_button, waste_level};
use serde_json::Value;

/// Base step length of the golden metadata, in meters.
const BASE_STEP_M: f64 = 0.0025;

/// Relative tolerance of the `f64` ports.
const TOLERANCE: f64 = 1e-6;

/// Relative tolerance of values that the `f32` presence detector gives.
const PRESENCE_TOLERANCE: f64 = 1e-3;

/// Loads the golden data.
fn golden() -> Value {
    serde_json::from_str(include_str!("fixtures/apps2.json")).expect("apps2.json is valid")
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

/// Returns an optional JSON integer as `T`.
fn opt_int<T: TryFrom<i64>>(value: &Value) -> Option<T> {
    (!value.is_null()).then(|| int(value))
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

/// Converts a small golden value to `f32`.
#[expect(
    clippy::cast_possible_truncation,
    reason = "golden rates and thresholds are small round numbers"
)]
fn as_f32(value: f64) -> f32 {
    value as f32
}

/// Applies one JSON field of a Python presence detector config.
///
/// Returns `false` for a field that is not a detector field.
fn set_presence_field(config: &mut DetectorConfig, key: &str, value: &Value) -> bool {
    match key {
        "start_m" => config.start_m = num(value),
        "end_m" => config.end_m = num(value),
        "profile" => config.profile = Some(profile(value)),
        "step_length" => config.step_length = Some(int(value)),
        "frame_rate" => config.frame_rate = as_f32(num(value)),
        "sweeps_per_frame" => config.sweeps_per_frame = int(value),
        "automatic_subsweeps" => config.automatic_subsweeps = boolean(value),
        "signal_quality" => config.signal_quality = num(value),
        "hwaas" => config.hwaas = int(value),
        "intra_detection_threshold" => config.intra_detection_threshold = as_f32(num(value)),
        "inter_output_time_const" => config.inter_output_time_const_s = as_f32(num(value)),
        "inter_frame_presence_timeout" => config.inter_frame_presence_timeout_s = opt_int(value),
        _ => return false,
    }

    true
}

/// Builds a presence detector config from the JSON fields of the generator.
fn presence_config(fields: &Value) -> DetectorConfig {
    let mut config = DetectorConfig::default();

    for (key, value) in fields.as_object().unwrap() {
        assert!(
            set_presence_field(&mut config, key, value),
            "unknown presence field {key}"
        );
    }

    config
}

/// Asserts the processor parameters of a presence detector config.
fn assert_presence_processor(config: &DetectorConfig, e: &Value, what: &str) {
    let fields = [
        (
            config.intra_detection_threshold,
            "intra_detection_threshold",
        ),
        (
            config.inter_detection_threshold,
            "inter_detection_threshold",
        ),
        (config.inter_frame_fast_cutoff_hz, "inter_frame_fast_cutoff"),
        (config.inter_output_time_const_s, "inter_output_time_const"),
        (config.intra_frame_time_const_s, "intra_frame_time_const"),
    ];

    for (actual, key) in fields {
        assert_close(
            f64::from(actual),
            num(&e[key]),
            TOLERANCE,
            &format!("{what} {key}"),
        );
    }

    assert_eq!(
        config.inter_frame_presence_timeout_s,
        opt_int(&e["inter_frame_presence_timeout"]),
        "{what} timeout"
    );
}

#[test]
fn presence_detector_sensor_config_matches_python() {
    let golden = golden();

    for case in golden["presence"].as_array().unwrap() {
        let (config, what) = match case["preset"].as_str() {
            Some("short_range") => (DetectorConfig::short_range(), "short".to_owned()),
            Some("medium_range") => (DetectorConfig::medium_range(), "medium".to_owned()),
            Some("long_range") => (DetectorConfig::long_range(), "long".to_owned()),
            Some("low_power") => (DetectorConfig::low_power(), "low power".to_owned()),
            Some("default") => (DetectorConfig::default(), "default".to_owned()),
            Some(other) => panic!("unknown preset {other}"),
            None => (
                presence_config(&case["config"]),
                format!("presence config {}", case["config"]),
            ),
        };

        if !case["processor"].is_null() {
            assert_presence_processor(&config, &case["processor"], &what);
        }

        assert_sensor(&config.sensor_config().unwrap(), &case["sensor"], &what);
    }
}

/// Returns the measurement type of a Python name.
fn measurement_type(name: &str) -> touchless_button::MeasurementType {
    use touchless_button::MeasurementType;

    match name {
        "CLOSE_RANGE" => MeasurementType::CloseRange,
        "FAR_RANGE" => MeasurementType::FarRange,
        "CLOSE_AND_FAR_RANGE" => MeasurementType::CloseAndFarRange,
        other => panic!("unknown measurement type {other}"),
    }
}

/// Builds a touchless button processor config from the JSON fields of the generator.
fn button_processor(kind: &str, fields: &Value) -> touchless_button::ProcessorConfig {
    let mut config = touchless_button::ProcessorConfig {
        measurement_type: measurement_type(kind),
        ..touchless_button::ProcessorConfig::default()
    };

    for (key, value) in fields.as_object().unwrap() {
        match key.as_str() {
            "calibration_interval_s" => config.calibration_interval_s = num(value),
            "patience_close" => config.patience_close = int(value),
            "patience_far" => config.patience_far = int(value),
            "sensitivity_far" => config.sensitivity_far = num(value),
            other => panic!("unknown touchless button field {other}"),
        }
    }

    config
}

/// Asserts a touchless button range result against JSON or `null`.
fn assert_range(actual: Option<&touchless_button::RangeResult>, e: &Value, what: &str) {
    let Some(r) = actual else {
        assert!(e.is_null(), "{what}: missing");
        return;
    };

    assert_eq!(r.detection, boolean(&e["detection"]), "{what} detection");
    assert_close(
        r.threshold,
        num(&e["threshold"]),
        TOLERANCE,
        &format!("{what} threshold"),
    );

    if !e["score"].is_null() {
        assert_all_close(&r.score, &nums(&e["score"]), &format!("{what} score"));
    }
}

#[test]
fn touchless_button_matches_python() {
    let golden = golden();
    let button = &golden["touchless_button"];

    for case in button["configs"].as_array().unwrap() {
        let kind = case["type"].as_str().unwrap();
        assert_sensor(
            &measurement_type(kind).sensor_config(),
            &case["sensor"],
            kind,
        );
    }

    for scenario in button["scenarios"].as_array().unwrap() {
        let name = scenario["name"].as_str().unwrap();
        let kind = scenario["type"].as_str().unwrap();
        let mut sensor = measurement_type(kind).sensor_config();
        sensor.sweeps_per_frame = int(&scenario["spf"]);
        let config = button_processor(kind, &scenario["processor"]);
        let mut processor = touchless_button::Processor::new(&sensor, config).unwrap();
        let points = usize::try_from(sensor.sweep_points()).unwrap();

        for (index, e) in scenario["frames"].as_array().unwrap().iter().enumerate() {
            let what = format!("button {name} frame {index}");
            let iq = samples(&e["iq"]);
            let r = processor
                .process(&Frame::new(&iq, points).unwrap())
                .unwrap();

            assert_range(r.close.as_ref(), &e["close"], &format!("{what} close"));
            assert_range(r.far.as_ref(), &e["far"], &format!("{what} far"));
        }
    }
}

/// Returns the sensor config of the waste level scenario.
fn waste_sensor(subsweeps: &Value) -> SensorConfig {
    let mut config = SensorConfig {
        sweeps_per_frame: 8,
        frame_rate: Some(5.0),
        ..SensorConfig::default()
    };
    config.subsweeps.clear();

    for s in subsweeps.as_array().unwrap() {
        let subsweep = SubsweepConfig {
            start_point: int(&s[0]),
            step_length: int(&s[1]),
            num_points: int(&s[2]),
            profile: profile(&s[3]),
            ..SubsweepConfig::default()
        };
        config.subsweeps.push(subsweep).unwrap();
    }

    config
}

#[test]
fn waste_level_matches_python() {
    let golden = golden();
    let waste = &golden["waste_level"];

    assert_sensor(
        &waste_level::sensor_config(),
        &waste["preset"],
        "waste preset",
    );

    let sensor = waste_sensor(&waste["subsweeps"]);
    let p = &waste["processor"];
    let config = waste_level::ProcessorConfig {
        bin_start_m: num(&p["bin_start_m"]),
        bin_end_m: num(&p["bin_end_m"]),
        threshold: num(&p["threshold"]),
        distance_sequence_n: int(&p["distance_sequence_n"]),
        median_filter_length: int(&p["median_filter_length"]),
    };
    let mut processor = waste_level::Processor::new(&sensor, BASE_STEP_M, config).unwrap();
    let points = usize::try_from(sensor.sweep_points()).unwrap();

    for (index, e) in waste["frames"].as_array().unwrap().iter().enumerate() {
        let what = format!("waste frame {index}");
        let iq = samples(&e["iq"]);
        let r = processor
            .process(&Frame::new(&iq, points).unwrap())
            .unwrap();

        assert_option(r.level_m, &e["level_m"], &format!("{what} level"));
        assert_eq!(
            r.level_percent,
            opt_int(&e["level_percent"]),
            "{what} percent"
        );
        assert_option(r.distance_m, &e["distance_m"], &format!("{what} distance"));
        assert_all_close(&r.phase_std, &nums(&e["phase_std"]), &format!("{what} std"));
    }
}

/// Returns the threshold method of a Python name.
fn threshold_method(name: &str) -> ThresholdMethod {
    match name {
        "CFAR" => ThresholdMethod::Cfar,
        "FIXED" => ThresholdMethod::FixedAmplitude,
        "FIXED_STRENGTH" => ThresholdMethod::FixedStrength,
        "RECORDED" => ThresholdMethod::Recorded,
        other => panic!("unknown threshold method {other}"),
    }
}

/// Returns the peak sorting method of a Python name.
fn peak_sorting(name: &str) -> PeakSortingMethod {
    match name {
        "CLOSEST" => PeakSortingMethod::Closest,
        "STRONGEST" => PeakSortingMethod::Strongest,
        other => panic!("unknown peak sorting {other}"),
    }
}

/// Returns the reflector shape of a Python name.
fn reflector_shape(name: &str) -> ReflectorShape {
    match name {
        "GENERIC" => ReflectorShape::Generic,
        "PLANAR" => ReflectorShape::Planar,
        other => panic!("unknown reflector shape {other}"),
    }
}

/// Builds a tank level app config from the JSON fields of the generator.
fn tank_config(fields: &Value) -> tank_level::AppConfig {
    let mut config = tank_level::AppConfig::default();

    for (key, value) in fields.as_object().unwrap() {
        match key.as_str() {
            "start_m" => config.start_m = num(value),
            "end_m" => config.end_m = num(value),
            "max_step_length" => config.max_step_length = opt_int(value),
            "max_profile" => config.max_profile = profile(value),
            "level_tracking_active" => config.level_tracking_active = boolean(value),
            "partial_tracking_range_m" => config.partial_tracking_range_m = num(value),
            "threshold_method" => {
                config.threshold_method = threshold_method(value.as_str().unwrap());
            }
            "peaksorting_method" => {
                config.peak_sorting_method = peak_sorting(value.as_str().unwrap());
            }
            "reflector_shape" => config.reflector_shape = reflector_shape(value.as_str().unwrap()),
            "signal_quality" => config.signal_quality = num(value),
            "median_filter_length" => config.median_filter_length = int(value),
            other => panic!("unknown tank level field {other}"),
        }
    }

    config
}

/// Asserts that a distance detector config matches the Python fields.
fn assert_detector_config(config: &distance::DetectorConfig, e: &Value, what: &str) {
    assert_close(
        config.start_m,
        num(&e["start_m"]),
        TOLERANCE,
        &format!("{what} start"),
    );
    assert_close(
        config.end_m,
        num(&e["end_m"]),
        TOLERANCE,
        &format!("{what} end"),
    );
    assert_eq!(
        config.max_step_length,
        opt_int(&e["max_step_length"]),
        "{what} step"
    );
    assert_eq!(
        config.max_profile,
        profile(&e["max_profile"]),
        "{what} profile"
    );
    assert_detector_settings(config, e, what);
}

/// Asserts the threshold and signal settings of a distance detector config.
fn assert_detector_settings(config: &distance::DetectorConfig, e: &Value, what: &str) {
    assert_eq!(
        config.close_range_leakage_cancellation,
        boolean(&e["close_range_leakage_cancellation"]),
        "{what} close range"
    );
    assert_close(
        config.signal_quality,
        num(&e["signal_quality"]),
        TOLERANCE,
        &format!("{what} quality"),
    );
    assert_eq!(
        config.threshold_method,
        threshold_method(e["threshold_method"].as_str().unwrap()),
        "{what} threshold"
    );
    assert_eq!(
        config.peak_sorting_method,
        peak_sorting(e["peaksorting_method"].as_str().unwrap()),
        "{what} sorting"
    );
    assert_eq!(
        config.reflector_shape,
        reflector_shape(e["reflector_shape"].as_str().unwrap()),
        "{what} shape"
    );
    assert_eq!(
        config.num_frames_in_recorded_threshold,
        int::<u16>(&e["num_frames_in_recorded_threshold"]),
        "{what} recorded frames"
    );
    let values = [
        (config.fixed_threshold_value, "fixed_threshold_value"),
        (
            config.fixed_strength_threshold_value,
            "fixed_strength_threshold_value",
        ),
        (config.threshold_sensitivity, "threshold_sensitivity"),
    ];

    for (actual, key) in values {
        assert_close(actual, num(&e[key]), TOLERANCE, &format!("{what} {key}"));
    }

    assert_option(
        config.update_rate.map(f64::from),
        &e["update_rate"],
        &format!("{what} rate"),
    );
}

/// Returns the Python name of a tank level status.
fn level_status_name(status: tank_level::LevelStatus) -> &'static str {
    match status {
        tank_level::LevelStatus::InRange => "IN_RANGE",
        tank_level::LevelStatus::NoDetection => "NO_DETECTION",
        tank_level::LevelStatus::Overflow => "OVERFLOW",
        tank_level::LevelStatus::OutOfRange => "OUT_OF_RANGE",
    }
}

#[test]
fn tank_level_configs_match_python() {
    let golden = golden();

    for case in golden["tank_level"]["configs"].as_array().unwrap() {
        let (app, what) = match case["preset"].as_str() {
            Some("default") => (tank_level::AppConfig::default(), "default".to_owned()),
            Some("small") => (tank_level::AppConfig::small(), "small".to_owned()),
            Some("medium") => (tank_level::AppConfig::medium(), "medium".to_owned()),
            Some("large") => (tank_level::AppConfig::large(), "large".to_owned()),
            Some(other) => panic!("unknown preset {other}"),
            None => (
                tank_config(&case["config"]),
                format!("tank config {}", case["config"]),
            ),
        };

        assert_eq!(app.validate(), Ok(()), "{what} valid");
        assert_detector_config(&app.detector_config(), &case["detector"], &what);
        assert_eq!(
            app.detector_config().validate(),
            Ok(()),
            "{what} detector valid"
        );

        for tracking in case["tracking"].as_array().into_iter().flatten() {
            let level = num(&tracking["level"]);
            assert_detector_config(
                &app.level_tracking_detector_config(level),
                &tracking["detector"],
                &format!("{what} tracking {level}"),
            );
        }
    }
}

#[test]
fn tank_level_processor_matches_python() {
    let golden = golden();

    for (index, scenario) in golden["tank_level"]["scenarios"]
        .as_array()
        .unwrap()
        .iter()
        .enumerate()
    {
        let c = &scenario["config"];
        let config = tank_level::ProcessorConfig {
            median_filter_length: int(&c["median_filter_length"]),
            num_medians_to_average: int(&c["num_medians_to_average"]),
            tank_range_start_m: num(&c["tank_range_start_m"]),
            tank_range_end_m: num(&c["tank_range_end_m"]),
        };
        let mut processor = tank_level::Processor::new(config).unwrap();
        let detector_start_m = num(&scenario["detector_start_m"]);

        for (frame, e) in scenario["frames"].as_array().unwrap().iter().enumerate() {
            let what = format!("tank scenario {index} frame {frame}");
            let distances: Vec<f64> = e["distance"]
                .as_f64()
                .map(|d| vec![d, d + 0.3])
                .unwrap_or_default();
            let r = processor.process(&distances, boolean(&e["near_edge"]), detector_start_m);

            assert_eq!(
                r.peak_detected,
                e["peak_detected"].as_bool(),
                "{what} detected"
            );
            assert_eq!(
                r.peak_status.map(level_status_name),
                e["peak_status"].as_str(),
                "{what} status"
            );
            assert_option(r.filtered_level, &e["level"], &format!("{what} level"));
        }
    }
}

/// Builds a zone config from the JSON fields of the generator. Returns it and the zones
/// for the wake up, if the fields have them.
fn zone_config(fields: &Value) -> (smart_presence::ZoneConfig, Option<usize>) {
    let mut config = smart_presence::ZoneConfig::default();
    let mut wake_up_zones = None;

    for (key, value) in fields.as_object().unwrap() {
        match key.as_str() {
            "num_zones" => config.num_zones = int(value),
            "num_zones_for_wake_up" => wake_up_zones = Some(int(value)),
            _ => assert!(
                set_presence_field(&mut config.detector, key, value),
                "unknown zone field {key}"
            ),
        }
    }

    (config, wake_up_zones)
}

#[test]
fn smart_presence_configs_match_python() {
    let golden = golden();

    for case in golden["smart_presence"]["configs"].as_array().unwrap() {
        let name = case["preset"].as_str().unwrap();
        let app = match name {
            "short_range" => smart_presence::AppConfig::short_range(),
            "medium_range" => smart_presence::AppConfig::medium_range(),
            "long_range" => smart_presence::AppConfig::long_range(),
            "ceiling" => smart_presence::AppConfig::ceiling(),
            "low_power" => smart_presence::AppConfig::low_power(),
            other => panic!("unknown preset {other}"),
        };
        let nominal = &app.nominal;
        let wake_up = &app.wake_up;

        assert!(app.wake_up_mode, "{name} wake up mode");
        assert_eq!(
            nominal.num_zones,
            int::<usize>(&case["nominal_zones"]),
            "{name} zones"
        );
        assert_eq!(
            wake_up.zones.num_zones,
            int::<usize>(&case["wake_up_zones"]),
            "{name} wake up zones"
        );
        assert_eq!(
            wake_up.num_zones_for_wake_up,
            int::<usize>(&case["num_zones_for_wake_up"]),
            "{name} zones for wake up"
        );
        assert_presence_processor(
            &nominal.detector,
            &case["nominal_processor"],
            &format!("{name} nominal"),
        );
        assert_presence_processor(
            &wake_up.zones.detector,
            &case["wake_up_processor"],
            &format!("{name} wake up"),
        );
        assert_sensor(
            &nominal.detector.sensor_config().unwrap(),
            &case["nominal"],
            &format!("{name} nominal"),
        );
        assert_sensor(
            &wake_up.zones.detector.sensor_config().unwrap(),
            &case["wake_up"],
            &format!("{name} wake up"),
        );
    }
}

/// Returns the Python name of a mode.
fn mode_name(mode: Mode) -> &'static str {
    match mode {
        Mode::WakeUp => "WAKE_UP_CONFIG",
        Mode::Nominal => "NOMINAL_CONFIG",
    }
}

/// Asserts the zone values of a smart presence result.
fn assert_zones(r: &smart_presence::AppResult, e: &Value, what: &str) {
    let zones = &r.zones;

    assert_all_close(
        &zones.zone_limits,
        &nums(&e["zone_limits"]),
        &format!("{what} limits"),
    );
    assert_eq!(
        zones.max_presence_zone,
        opt_int(&e["max_presence_zone"]),
        "{what} max"
    );
    assert_eq!(
        zones.total_zone_detections,
        ints::<u8>(&e["total"]),
        "{what} total"
    );
    assert_eq!(
        zones.inter_zone_detections,
        ints::<u8>(&e["inter"]),
        "{what} inter"
    );
    assert_eq!(
        zones.max_inter_zone,
        opt_int(&e["max_inter_zone"]),
        "{what} max inter"
    );
    assert_eq!(
        zones.intra_zone_detections,
        ints::<u8>(&e["intra"]),
        "{what} intra"
    );
    assert_eq!(
        zones.max_intra_zone,
        opt_int(&e["max_intra_zone"]),
        "{what} max intra"
    );
}

#[test]
fn smart_presence_app_matches_python() {
    let golden = golden();
    let sp = &golden["smart_presence"];
    let (nominal, _) = zone_config(&sp["nominal"]);
    let (wake_up, wake_up_zones) = zone_config(&sp["wake_up"]);
    let config = smart_presence::AppConfig {
        nominal,
        wake_up: smart_presence::WakeUpConfig {
            zones: wake_up,
            num_zones_for_wake_up: wake_up_zones.expect("wake up config has the zones"),
        },
        wake_up_mode: true,
    };
    let mut app = smart_presence::App::new(&config, BASE_STEP_M).unwrap();
    let mut expected_mode = None;

    for (index, e) in sp["frames"].as_array().unwrap().iter().enumerate() {
        let what = format!("smart presence frame {index}");
        let points: usize = int(&e["points"]);
        assert_eq!(
            app.sensor_config().sweep_points(),
            u32::try_from(points).unwrap()
        );

        if let Some(mode) = expected_mode {
            assert_eq!(app.mode(), mode, "{what} switched mode");
        }

        let iq = samples(&e["iq"]);
        let r = app.process(&Frame::new(&iq, points).unwrap()).unwrap();

        assert_eq!(
            mode_name(r.used_config),
            e["used_config"].as_str().unwrap(),
            "{what} mode"
        );
        assert_eq!(
            r.presence_detected,
            boolean(&e["presence_detected"]),
            "{what} presence"
        );
        assert_close(
            f64::from(r.intra_presence_score),
            num(&e["intra_score"]),
            PRESENCE_TOLERANCE,
            &format!("{what} intra"),
        );
        assert_close(
            f64::from(r.inter_presence_score),
            num(&e["inter_score"]),
            PRESENCE_TOLERANCE,
            &format!("{what} inter"),
        );
        assert_zones(&r, e, &what);
        assert_eq!(
            r.wake_up_detections,
            Some(ints::<u32>(&e["wake_up_detections"])),
            "{what} wake up detections"
        );
        assert_eq!(r.switch_delay, boolean(&e["switch_delay"]), "{what} delay");
        expected_mode = Some(r.switch_to.unwrap_or(r.used_config));
    }
}
