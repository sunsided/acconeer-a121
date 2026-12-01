//! Compares the obstacle detector with the Acconeer Python Exploration Tool.
//!
//! `tests/fixtures/generate.py` writes the golden data with `tests/fixtures/obstacle.py`.

use a121::{Frame, IdleState, Iq, Profile, SensorConfig, SubsweepConfig};
use a121_dsp::algo::PeakSortingMethod;
use a121_dsp::obstacle::{
    CalibrationFrame, Detector, DetectorConfig, DetectorContext, ProcessorResult, SensorContext,
};
use serde_json::Value;

/// Relative tolerance of the `f64` port. The sweep rate is `f32`, which moves the speeds
/// by about 1e-7.
const TOLERANCE: f64 = 1e-6;

/// Loads the golden data.
fn golden() -> Value {
    serde_json::from_str(include_str!("fixtures/obstacle.json")).expect("obstacle.json is valid")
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

/// Asserts that two slices agree element-wise to [`TOLERANCE`].
fn assert_all_close(actual: &[f64], expected: &[f64], what: &str) {
    assert_eq!(actual.len(), expected.len(), "{what}: length");
    for (i, (a, e)) in actual.iter().zip(expected).enumerate() {
        assert_close(*a, *e, &format!("{what}[{i}]"));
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

/// Builds a subsweep from the JSON fields of the generator.
fn subsweep(fields: &Value) -> SubsweepConfig {
    SubsweepConfig {
        start_point: int(&fields["start_point"]),
        num_points: int(&fields["num_points"]),
        step_length: int(&fields["step_length"]),
        profile: profile(&fields["profile"]),
        hwaas: int(&fields["hwaas"]),
        ..SubsweepConfig::default()
    }
}

/// Builds a detector config from the JSON fields of the generator.
fn detector_config(fields: &Value) -> DetectorConfig {
    let mut config = DetectorConfig::default();

    for (key, value) in fields.as_object().unwrap() {
        match key.as_str() {
            "start_m" => config.start_m = num(value),
            "end_m" => config.end_m = num(value),
            "step_length" => config.step_length = int(value),
            "hwaas" => config.hwaas = int(value),
            "profile" => config.profile = profile(value),
            "max_robot_speed" => config.max_robot_speed = num(value),
            "sweeps_per_frame" => config.sweeps_per_frame = int(value),
            "num_frames_in_recorded_threshold" => {
                config.num_frames_in_recorded_threshold = int(value);
            }
            "update_rate" => config.update_rate = num(value),
            "peak_sorting_method" => {
                config.peak_sorting_method = match int::<u8>(value) {
                    1 => PeakSortingMethod::Closest,
                    _ => PeakSortingMethod::Strongest,
                };
            }
            "enable_close_proximity_detection" => {
                config.enable_close_proximity_detection = boolean(value);
            }
            "dead_reckoning_duration_s" => config.dead_reckoning_duration_s = num(value),
            "kalman_sensitivity" => config.kalman_sensitivity = num(value),
            "subsweep_configurations" => {
                config.subsweep_configurations =
                    Some(value.as_array().unwrap().iter().map(subsweep).collect());
            }
            other => panic!("unknown config field {other}"),
        }
    }

    config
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
    assert_close(
        f64::from(sensor.sweep_rate.expect("sweep rate is set")),
        num(&e["sweep_rate"]),
        &format!("{what} sweep rate"),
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

#[test]
fn config_translation_matches_python() {
    let golden = golden();

    for (i, case) in golden["translations"]
        .as_array()
        .unwrap()
        .iter()
        .enumerate()
    {
        let config = detector_config(&case["config"]);
        let sensor = config.sensor_config().expect("config is valid");
        assert_sensor(&sensor, &case["sensor"], &format!("translation {i}"));
    }
}

/// Returns the entry of sensor `sensor_id` in one measurement of the log.
fn entry(entries: &Value, sensor_id: u8) -> &Value {
    entries
        .as_array()
        .unwrap()
        .iter()
        .find(|e| int::<u8>(&e["sensor_id"]) == sensor_id)
        .expect("log has the sensor")
}

/// Calibrates one sensor from the logged frames and compares the context.
fn calibrate(config: &DetectorConfig, scenario: &Value, sensor_id: u8) -> SensorContext {
    let what = format!("{} sensor {sensor_id}", scenario["name"]);
    let offset = samples(&entry(&scenario["offset"], sensor_id)["iq"]);
    let offset = Frame::new(&offset, offset.len()).unwrap();
    let threshold: Vec<(Vec<Iq>, i16)> = scenario["threshold"]
        .as_array()
        .unwrap()
        .iter()
        .map(|entries| {
            let e = entry(entries, sensor_id);
            (samples(&e["iq"]), int(&e["temperature"]))
        })
        .collect();
    let sweep_len = config.obstacle_sensor_config().unwrap().sweep_points();
    let frames: Vec<CalibrationFrame<'_>> = threshold
        .iter()
        .map(|(iq, temperature)| CalibrationFrame {
            frame: Frame::new(iq, usize::try_from(sweep_len).unwrap()).unwrap(),
            temperature: *temperature,
        })
        .collect();

    let context = SensorContext::calibrate(config, sensor_id, &offset, &frames).unwrap();
    let expected = &scenario["context"][sensor_id.to_string()];
    assert_close(
        context.loopback_peak_location_m,
        num(&expected["loopback_peak_location_m"]),
        &format!("{what} loopback"),
    );
    assert_close(
        context.reference_temperature,
        num(&expected["reference_temperature"]),
        &format!("{what} temperature"),
    );
    for (i, subsweep) in context.subsweeps.iter().enumerate() {
        let mean = nums(&expected["mean_sweeps"][i]);
        let std = nums(&expected["std_sweeps"][i]);
        assert_all_close(&subsweep.mean_sweep, &mean, &format!("{what} mean {i}"));
        assert_all_close(&subsweep.std_sweep, &std, &format!("{what} std {i}"));
    }

    context
}

/// Compares a processor result with the Python result.
fn assert_result(actual: &ProcessorResult, expected: &Value, what: &str) {
    let targets = expected["targets"].as_array().unwrap();
    assert_eq!(actual.targets.len(), targets.len(), "{what} targets");
    for (i, (t, e)) in actual.targets.iter().zip(targets).enumerate() {
        assert_close(
            t.distance_m,
            num(&e[0]),
            &format!("{what} target {i} distance"),
        );
        assert_close(
            t.velocity_mps,
            num(&e[1]),
            &format!("{what} target {i} velocity"),
        );
        assert_close(
            t.strength_db,
            num(&e[2]),
            &format!("{what} target {i} strength"),
        );
    }
    assert_close(actual.dv, num(&expected["dv"]), &format!("{what} dv"));

    let Some(maps) = expected.get("subsweeps") else {
        return;
    };
    let maps = maps.as_array().unwrap();
    assert_eq!(actual.subsweeps.len(), maps.len(), "{what} subsweep maps");
    for (i, (a, e)) in actual.subsweeps.iter().zip(maps).enumerate() {
        assert_eq!(a.points, a.r.len(), "{what} points {i}");
        assert_all_close(&a.fft_map, &nums(&e["fft_map"]), &format!("{what} map {i}"));
        assert_all_close(
            &a.fft_map_threshold,
            &nums(&e["fft_map_threshold"]),
            &format!("{what} threshold {i}"),
        );
        assert_all_close(&a.r, &nums(&e["r"]), &format!("{what} r {i}"));
    }
}

/// Calibrates and runs the detector on one scenario.
fn run_scenario(scenario: &Value) {
    let name = scenario["name"].as_str().unwrap();
    let config = detector_config(&scenario["config"]);
    let sensor_ids: Vec<u8> = ints(&scenario["sensor_ids"]);
    let context = DetectorContext {
        sensors: sensor_ids
            .iter()
            .map(|&id| calibrate(&config, scenario, id))
            .collect(),
    };
    let mut detector = Detector::new(&config, &context).unwrap();
    let sweep_len = usize::try_from(config.sensor_config().unwrap().sweep_points()).unwrap();

    for (f, frame) in scenario["frames"].as_array().unwrap().iter().enumerate() {
        if let Some(speed) = frame["robot_speed"].as_f64() {
            detector.update_robot_speed(speed);
        }

        let inputs = frame["inputs"].as_array().unwrap();
        assert_eq!(inputs.len(), sensor_ids.len(), "{name} frame {f} inputs");
        for input in inputs {
            let sensor_id: u8 = int(&input["sensor_id"]);
            let iq = samples(&input["iq"]);
            let result = detector
                .process(
                    sensor_id,
                    &Frame::new(&iq, sweep_len).unwrap(),
                    int(&input["temperature"]),
                )
                .unwrap();
            let expected = &frame["results"][sensor_id.to_string()];
            let what = format!("{name} frame {f} sensor {sensor_id}");

            assert_result(&result.processor, expected, &what);
            assert_eq!(
                result.close_proximity_trig,
                expected["close_proximity_trig"].as_bool(),
                "{what} close proximity"
            );
            assert_close(
                result.current_velocity,
                num(&frame["current_velocity"]),
                &format!("{what} robot speed"),
            );
        }
    }
}

#[test]
fn detector_matches_python() {
    let golden = golden();

    for scenario in golden["scenarios"].as_array().unwrap() {
        run_scenario(scenario);
    }
}
