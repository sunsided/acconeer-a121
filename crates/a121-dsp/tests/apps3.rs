//! Compares the parking, hand motion, surface velocity and cargo applications with the
//! Acconeer Python Exploration Tool.
//!
//! `tests/fixtures/generate.py` writes the golden data with `tests/fixtures/apps3.py`.

use a121::{Frame, IdleState, Iq, Profile, SensorConfig, SubsweepConfig};
use a121_dsp::algo::ReflectorShape;
use a121_dsp::cargo::{self, Measurement, Mode};
use a121_dsp::distance::DetectorResult;
use a121_dsp::hand_motion::{self, AppMode, DetectionState};
use a121_dsp::{parking, surface_velocity};
use serde_json::Value;

/// Base step length of the golden metadata, in meters.
const BASE_STEP_M: f64 = 0.0025;

/// Relative tolerance of values that the `f32` presence detector gives.
const PRESENCE_TOLERANCE: f64 = 1e-3;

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

/// Converts a small golden value to `f32`.
#[expect(
    clippy::cast_possible_truncation,
    reason = "golden rates and thresholds are small round numbers"
)]
fn as_f32(value: f64) -> f32 {
    value as f32
}

/// Builds a hand motion config from the JSON fields of the generator.
fn motion_config(fields: &Value) -> hand_motion::MotionConfig {
    let mut config = hand_motion::MotionConfig::default();

    for (key, value) in fields.as_object().unwrap() {
        match key.as_str() {
            "sensor_to_water_distance" => config.sensor_to_water_distance_m = num(value),
            "measurement_range_end" => config.measurement_range_end_m = num(value),
            "water_jet_width" => config.water_jet_width_m = num(value),
            "hwaas" => config.hwaas = int(value),
            "sweeps_per_frame" => config.sweeps_per_frame = int(value),
            "frame_rate" => config.frame_rate = as_f32(num(value)),
            "sweeps_rate" => config.sweep_rate = as_f32(num(value)),
            "detection_retention_duration" => {
                config.detection_retention_duration_s = num(value);
            }
            other => panic!("unknown hand motion field {other}"),
        }
    }

    config
}

/// Returns the Python name of a detection state.
fn detection_state_name(state: DetectionState) -> &'static str {
    match state {
        DetectionState::NoDetection => "NO_DETECTION",
        DetectionState::Detection => "DETECTION",
        DetectionState::Retention => "RETENTION",
    }
}

/// Returns the Python name of an app mode.
fn app_mode_name(mode: AppMode) -> &'static str {
    match mode {
        AppMode::Presence => "PRESENCE",
        AppMode::HandMotion => "HANDMOTION",
    }
}

#[test]
fn hand_motion_config_matches_python() {
    let golden = golden();
    let hand = &golden["hand_motion"];

    for case in hand["configs"].as_array().unwrap() {
        let config = motion_config(&case["config"]);
        let what = format!("hand motion {}", case["config"]);

        assert_sensor(&config.sensor_config().unwrap(), &case["sensor"], &what);
    }

    assert_sensor(
        &hand_motion::AppConfig::preset()
            .presence
            .sensor_config()
            .unwrap(),
        &hand["preset_presence"],
        "hand motion presence preset",
    );
}

#[test]
fn hand_motion_app_matches_python() {
    let golden = golden();
    let hand = &golden["hand_motion"];
    let config = hand_motion::AppConfig {
        motion: motion_config(&hand["motion"]),
        hand_detection_timeout_s: num(&hand["timeout_s"]),
        ..hand_motion::AppConfig::preset()
    };
    let mut app = hand_motion::App::new(&config, BASE_STEP_M).unwrap();

    for (index, e) in hand["frames"].as_array().unwrap().iter().enumerate() {
        let what = format!("hand motion frame {index}");
        let points: usize = int(&e["points"]);

        assert_eq!(
            app_mode_name(app.mode()),
            e["app_mode"].as_str().unwrap(),
            "{what} mode"
        );
        assert_eq!(
            app.sensor_config().sweep_points(),
            u32::try_from(points).unwrap(),
            "{what} points"
        );

        let iq = samples(&e["iq"]);
        let r = app.process(&Frame::new(&iq, points).unwrap()).unwrap();

        assert_eq!(
            app_mode_name(r.app_mode),
            e["app_mode"].as_str().unwrap(),
            "{what} result mode"
        );
        assert_eq!(
            r.presence_detected,
            e["presence_detected"].as_bool(),
            "{what} presence"
        );
        assert_eq!(
            r.motion.map(|m| detection_state_name(m.detection_state)),
            e["detection_state"].as_str(),
            "{what} state"
        );

        if let Some(motion) = r.motion {
            assert_close(
                f64::from(motion.max_presence_score),
                num(&e["max_presence_score"]),
                PRESENCE_TOLERANCE,
                &format!("{what} score"),
            );
        }
    }
}

/// Returns the idle state of a Python name.
fn idle_state(name: &str) -> IdleState {
    match name {
        "DEEP_SLEEP" => IdleState::DeepSleep,
        "SLEEP" => IdleState::Sleep,
        "READY" => IdleState::Ready,
        other => panic!("unknown idle state {other}"),
    }
}

/// Builds a surface velocity config from the JSON fields of the generator.
fn surface_config(fields: &Value) -> surface_velocity::AppConfig {
    let mut config = surface_velocity::AppConfig::default();

    for (key, value) in fields.as_object().unwrap() {
        match key.as_str() {
            "surface_distance" => config.surface_distance_m = num(value),
            "sensor_angle" => config.sensor_angle_deg = num(value),
            "num_points" => config.num_points = int(value),
            "step_length" => config.step_length = int(value),
            "profile" => config.profile = Some(profile(value)),
            "frame_rate" => config.frame_rate = Some(as_f32(num(value))),
            "sweep_rate" => config.sweep_rate = as_f32(num(value)),
            "sweeps_per_frame" => config.sweeps_per_frame = int(value),
            "hwaas" => config.hwaas = int(value),
            "continuous_sweep_mode" => config.continuous_sweep_mode = boolean(value),
            "double_buffering" => config.double_buffering = boolean(value),
            "inter_frame_idle_state" => {
                config.inter_frame_idle_state = idle_state(value.as_str().unwrap());
            }
            "time_series_length" => config.time_series_length = int(value),
            "cfar_guard" => config.cfar_guard = int(value),
            "cfar_win" => config.cfar_win = int(value),
            "slow_zone" => config.slow_zone = int(value),
            "velocity_lp_coeff" => config.velocity_lp_coeff = num(value),
            "max_peak_interval_s" => config.max_peak_interval_s = num(value),
            other => panic!("unknown surface velocity field {other}"),
        }
    }

    config
}

#[test]
fn surface_velocity_config_matches_python() {
    let golden = golden();

    for case in golden["surface_velocity"]["configs"].as_array().unwrap() {
        let config = surface_config(&case["config"]);
        let what = format!("surface velocity {}", case["config"]);

        assert_sensor(&config.sensor_config().unwrap(), &case["sensor"], &what);
    }
}

/// Asserts a surface velocity result against a golden frame.
fn assert_surface(r: &surface_velocity::ProcessorResult, e: &Value, what: &str) {
    assert_close(
        r.estimated_v,
        num(&e["estimated_v"]),
        TOLERANCE,
        &format!("{what} velocity"),
    );
    assert_close(
        r.distance_m,
        num(&e["distance_m"]),
        TOLERANCE,
        &format!("{what} distance"),
    );
    assert_close(
        r.peak_width,
        num(&e["peak_width"]),
        TOLERANCE,
        &format!("{what} width"),
    );
    assert_eq!(
        r.peak_index,
        e["peak_idx"].as_u64().map(|i| usize::try_from(i).unwrap()),
        "{what} peak"
    );
    assert_all_close(&r.psd, &nums(&e["psd"]), &format!("{what} psd"));
    assert_all_close(
        &r.psd_threshold,
        &nums(&e["psd_threshold"]),
        &format!("{what} threshold"),
    );
    assert_all_close(
        &r.vertical_velocities,
        &nums(&e["vertical_velocities"]),
        &format!("{what} velocities"),
    );
}

#[test]
fn surface_velocity_processor_matches_python() {
    let golden = golden();

    for scenario in golden["surface_velocity"]["scenarios"].as_array().unwrap() {
        let name = scenario["name"].as_str().unwrap();
        let config = surface_config(&scenario["config"]);
        let sensor = config.sensor_config().unwrap();
        let mut processor =
            surface_velocity::Processor::new(&sensor, BASE_STEP_M, config.processor_config())
                .unwrap();
        let points = usize::try_from(sensor.sweep_points()).unwrap();

        assert_all_close(
            &processor.max_bin_vertical_vs(),
            &nums(&scenario["max_bin_vertical_vs"]),
            &format!("surface {name} max bin velocities"),
        );

        for (index, e) in scenario["frames"].as_array().unwrap().iter().enumerate() {
            let iq = samples(&e["iq"]);
            let r = processor
                .process(&Frame::new(&iq, points).unwrap())
                .unwrap();

            assert_surface(&r, e, &format!("surface {name} frame {index}"));
        }
    }
}

/// Asserts the processor parameters of a presence detector config.
fn assert_presence_processor(config: &a121_dsp::presence::DetectorConfig, e: &Value, what: &str) {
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

    assert!(
        e["inter_frame_presence_timeout"].is_null(),
        "{what} timeout"
    );
    assert_eq!(
        config.inter_frame_presence_timeout_s, None,
        "{what} timeout"
    );
}

#[test]
fn cargo_presets_match_python() {
    let golden = golden();

    for case in golden["cargo"]["presets"].as_array().unwrap() {
        let name = case["preset"].as_str().unwrap();
        let config = match name {
            "10_ft" => cargo::AppConfig::container_10_ft(),
            "20_ft" => cargo::AppConfig::container_20_ft(),
            "40_ft" => cargo::AppConfig::container_40_ft(),
            "no_lens" => cargo::AppConfig::no_lens(),
            other => panic!("unknown preset {other}"),
        };
        let presence = config.presence_config();
        let distance = config.distance_config();
        let e = &case["distance"];

        assert_sensor(
            &presence.sensor_config().unwrap(),
            &case["presence_sensor"],
            &format!("cargo {name} presence"),
        );
        assert_presence_processor(
            &presence,
            &case["presence_processor"],
            &format!("cargo {name}"),
        );
        assert_close(distance.start_m, num(&e["start_m"]), TOLERANCE, "start");
        assert_close(distance.end_m, num(&e["end_m"]), TOLERANCE, "end");
        assert_option(
            distance.update_rate.map(f64::from),
            &e["update_rate"],
            "update rate",
        );
        assert_close(
            distance.signal_quality,
            num(&e["signal_quality"]),
            TOLERANCE,
            "signal quality",
        );
        assert_close(
            distance.threshold_sensitivity,
            num(&e["threshold_sensitivity"]),
            TOLERANCE,
            "sensitivity",
        );
        assert_eq!(e["reflector_shape"].as_str(), Some("PLANAR"));
        assert_eq!(distance.reflector_shape, ReflectorShape::Planar);
    }
}

/// Builds the cargo config of a scenario.
fn cargo_config(presence: &Value, scenario: &Value) -> cargo::AppConfig {
    let mut utilization_level = cargo::UtilizationLevelConfig::default();

    if let Some(rate) = scenario["level_config"]["update_rate"].as_f64() {
        utilization_level.update_rate = as_f32(rate);
    }

    cargo::AppConfig {
        activate_presence: boolean(&scenario["presence"]),
        presence: cargo::PresenceConfig {
            update_rate: as_f32(num(&presence["update_rate"])),
            sweeps_per_frame: int(&presence["sweeps_per_frame"]),
            burst_rate: num(&presence["burst_rate"]),
            inter_detection_threshold: as_f32(num(&presence["inter_detection_threshold"])),
            intra_detection_threshold: as_f32(num(&presence["intra_detection_threshold"])),
            ..cargo::PresenceConfig::default()
        },
        activate_utilization_level: boolean(&scenario["level"]),
        utilization_level,
        container_size: cargo::ContainerSize::Container10Ft,
    }
}

/// Returns a distance detector result with the golden distances.
fn distance_result(distances: &Value) -> DetectorResult {
    let distances = nums(distances);

    DetectorResult {
        strengths: vec![0.0; distances.len()],
        distances,
        near_edge_status: false,
        calibration_needed: false,
        temperature: 25,
        processor_results: Vec::new(),
    }
}

/// Asserts an optional `f32` score against a JSON number or `null`.
fn assert_score(actual: Option<f32>, expected: &Value, what: &str) {
    match (actual, expected.as_f64()) {
        (Some(a), Some(e)) => assert_close(f64::from(a), e, PRESENCE_TOLERANCE, what),
        (None, None) => {}
        _ => panic!("{what}: {actual:?} != {expected}"),
    }
}

/// Asserts a cargo result against a golden frame.
fn assert_cargo(r: &cargo::AppResult, e: &Value, what: &str) {
    assert_eq!(
        r.presence_detected,
        e["presence_detected"].as_bool(),
        "{what} presence"
    );
    assert_score(
        r.inter_presence_score,
        &e["inter_presence_score"],
        &format!("{what} inter"),
    );
    assert_score(
        r.intra_presence_score,
        &e["intra_presence_score"],
        &format!("{what} intra"),
    );
    assert_option(r.distance_m, &e["distance"], &format!("{what} distance"));
    assert_option(r.level_m, &e["level_m"], &format!("{what} level"));
    assert_option(
        r.level_percent,
        &e["level_percent"],
        &format!("{what} percent"),
    );
}

/// Returns the presence frames of a golden cargo scenario as `s` (no result after the
/// burst), `p` (a result) or `D` (distance).
fn cargo_pattern(golden: &Value, name: &str) -> String {
    let scenario = golden["cargo"]["scenarios"]
        .as_array()
        .unwrap()
        .iter()
        .find(|s| s["name"] == name)
        .unwrap();

    scenario["frames"]
        .as_array()
        .unwrap()
        .iter()
        .map(
            |f| match (f["mode"].as_str(), f["presence_detected"].is_null()) {
                (Some("DISTANCE"), _) => 'D',
                (_, true) => 's',
                (_, false) => 'p',
            },
        )
        .collect()
}

#[test]
fn cargo_golden_covers_the_window_after_the_burst() {
    let golden = golden();

    // Burst of 10 frames in a cycle of 20: 9 frames without a result, then the frame that
    // ends the cycle. With both detectors, exptool reports that frame; with presence
    // only, it does not.
    let steering = cargo_pattern(&golden, "presence_steering");
    assert!(steering.starts_with("Dppppppppppsssssssssp"));
    let presence_only = cargo_pattern(&golden, "presence_only");
    assert!(presence_only.starts_with(&format!("{}{}p", "p".repeat(10), "s".repeat(10))));
}

/// Returns the cargo mode of a Python mode name.
fn cargo_mode(name: &str) -> Mode {
    match name {
        "PRESENCE" => Mode::Presence,
        "DISTANCE" => Mode::Distance,
        other => panic!("unknown mode {other}"),
    }
}

#[test]
fn cargo_app_matches_python() {
    let golden = golden();
    let presence = &golden["cargo"]["presence"];

    for scenario in golden["cargo"]["scenarios"].as_array().unwrap() {
        let name = scenario["name"].as_str().unwrap();
        let config = cargo_config(presence, scenario);
        let mut app = cargo::App::new(&config, BASE_STEP_M).unwrap();

        let frames = scenario["frames"].as_array().unwrap();

        for (index, e) in frames.iter().enumerate() {
            let what = format!("cargo {name} frame {index}");
            let r = match e["mode"].as_str().unwrap() {
                "PRESENCE" => {
                    assert_eq!(app.mode(), Mode::Presence, "{what} mode");
                    let points = app.presence_sensor_config().unwrap().sweep_points();
                    let iq = samples(&e["iq"]);
                    let frame = Frame::new(&iq, usize::try_from(points).unwrap()).unwrap();
                    app.process(Measurement::Presence(&frame)).unwrap()
                }
                "DISTANCE" => {
                    assert_eq!(app.mode(), Mode::Distance, "{what} mode");
                    let result = distance_result(&e["distances"]);
                    app.process(Measurement::Distance(&result)).unwrap()
                }
                other => panic!("unknown mode {other}"),
            };

            // The next golden frame gives the mode that exptool switched to.
            if let Some(next) = frames.get(index + 1) {
                let next_mode = cargo_mode(next["mode"].as_str().unwrap());
                let expected =
                    (next_mode != cargo_mode(e["mode"].as_str().unwrap())).then_some(next_mode);

                assert_eq!(r.switch_to, expected, "{what} switch");
            }

            assert_cargo(&r, e, &what);
        }
    }
}
