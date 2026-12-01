//! Compares the distance and speed detectors with the Acconeer Python Exploration Tool.
//!
//! `tests/fixtures/generate.py` writes the golden data with `tests/fixtures/detectors.py`.

use a121::{Frame, Iq, Profile, ResultInfo, SensorConfig, SessionConfig, SubsweepConfig};
use a121_dsp::algo::{PeakSortingMethod, ReflectorShape};
use a121_dsp::distance::translation::{num_far_subsweeps, processor_specs, session_config};
use a121_dsp::distance::{
    Detector, DetectorConfig, DetectorContext, DistanceError, GroupFrame, ProcessorOutput,
    ThresholdMethod,
};
use a121_dsp::speed;
use serde_json::Value;

/// Sensor ID of the golden data.
const SENSOR_ID: u8 = 1;

/// Base step length of the golden metadata, in meters.
const BASE_STEP_M: f64 = 0.0025;

/// Loads the golden data.
fn golden() -> Value {
    serde_json::from_str(include_str!("fixtures/detectors.json")).expect("detectors.json is valid")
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

/// Asserts that two values agree to a relative tolerance of 1e-6. NaN equals NaN.
fn assert_close(actual: f64, expected: f64, what: &str) {
    let tolerance = 1e-6 * expected.abs().max(1.0);
    let both_nan = actual.is_nan() && expected.is_nan();
    assert!(
        both_nan || (actual - expected).abs() <= tolerance,
        "{what}: {actual} != {expected}"
    );
}

/// Asserts that two slices agree element-wise.
fn assert_all_close(actual: &[f64], expected: &[f64], what: &str) {
    assert_eq!(actual.len(), expected.len(), "{what}: length");
    for (i, (a, e)) in actual.iter().zip(expected).enumerate() {
        assert_close(*a, *e, &format!("{what}[{i}]"));
    }
}

/// Builds a detector config from the JSON fields of the generator.
fn detector_config(fields: &Value) -> DetectorConfig {
    let mut config = DetectorConfig::default();
    let Value::Object(map) = fields else {
        panic!("config is an object");
    };

    for (key, value) in map {
        match key.as_str() {
            "start_m" => config.start_m = num(value),
            "end_m" => config.end_m = num(value),
            "max_step_length" => config.max_step_length = Some(int(value)),
            "max_profile" => config.max_profile = Profile::from_number(int(value)).unwrap(),
            "close_range_leakage_cancellation" => {
                config.close_range_leakage_cancellation = value.as_bool().unwrap();
            }
            "signal_quality" => config.signal_quality = num(value),
            "threshold_method" => config.threshold_method = threshold_method(value),
            "peaksorting_method" => {
                config.peak_sorting_method = match value.as_str().unwrap() {
                    "closest" => PeakSortingMethod::Closest,
                    _ => PeakSortingMethod::Strongest,
                };
            }
            "reflector_shape" => {
                config.reflector_shape = match value.as_str().unwrap() {
                    "planar" => ReflectorShape::Planar,
                    _ => ReflectorShape::Generic,
                };
            }
            "num_frames_in_recorded_threshold" => {
                config.num_frames_in_recorded_threshold = int(value);
            }
            "fixed_threshold_value" => config.fixed_threshold_value = num(value),
            "fixed_strength_threshold_value" => config.fixed_strength_threshold_value = num(value),
            "threshold_sensitivity" => config.threshold_sensitivity = num(value),
            other => panic!("unknown config field {other}"),
        }
    }

    config
}

/// Returns the threshold method of a JSON name.
fn threshold_method(value: &Value) -> ThresholdMethod {
    match value.as_str().unwrap() {
        "cfar" => ThresholdMethod::Cfar,
        "fixed_amplitude" => ThresholdMethod::FixedAmplitude,
        "fixed_strength" => ThresholdMethod::FixedStrength,
        "recorded" => ThresholdMethod::Recorded,
        other => panic!("unknown threshold method {other}"),
    }
}

/// Names of the compared subsweep fields, in the order of [`subsweep_values`].
const SUBSWEEP_FIELDS: [&str; 11] = [
    "start_point",
    "num_points",
    "step_length",
    "profile",
    "hwaas",
    "receiver_gain",
    "enable_tx",
    "enable_loopback",
    "phase_enhancement",
    "iq_imbalance_compensation",
    "prf_hz",
];

/// Returns the compared fields of a subsweep as integers.
fn subsweep_values(s: &SubsweepConfig) -> [i64; 11] {
    [
        i64::from(s.start_point),
        i64::from(s.num_points),
        i64::from(s.step_length),
        i64::from(s.profile.number()),
        i64::from(s.hwaas),
        i64::from(s.receiver_gain),
        i64::from(s.enable_tx),
        i64::from(s.enable_loopback),
        i64::from(s.phase_enhancement),
        i64::from(s.iq_imbalance_compensation),
        i64::from(s.prf.frequency_hz()),
    ]
}

/// Returns the compared fields of a JSON subsweep as integers.
fn expected_subsweep_values(e: &Value) -> [i64; 11] {
    SUBSWEEP_FIELDS.map(|field| {
        let v = &e[field];
        v.as_i64()
            .or_else(|| v.as_bool().map(i64::from))
            .expect("field is an integer or a bool")
    })
}

/// Asserts that a session config equals the JSON of the generator.
fn assert_session(session: &SessionConfig, expected: &Value, what: &str) {
    let groups = expected["groups"].as_array().unwrap();
    assert_eq!(session.groups.len(), groups.len(), "{what}: groups");

    for (g, (group, expected)) in session.groups.iter().zip(groups).enumerate() {
        let config = &group[0].config;
        assert_eq!(
            config.sweeps_per_frame,
            int::<u16>(&expected["sweeps_per_frame"]),
            "{what}: group {g} spf"
        );

        let actual: Vec<[i64; 11]> = config.subsweeps.iter().map(subsweep_values).collect();
        let expected: Vec<[i64; 11]> = expected["subsweeps"]
            .as_array()
            .unwrap()
            .iter()
            .map(expected_subsweep_values)
            .collect();
        assert_eq!(
            actual, expected,
            "{what}: group {g} subsweeps {SUBSWEEP_FIELDS:?}"
        );
    }
}

#[test]
fn distance_translation_matches_python() {
    let golden = golden();

    for (index, case) in golden["translation"].as_array().unwrap().iter().enumerate() {
        let what = format!("case {index} {}", case["config"]);
        let config = detector_config(&case["config"]);
        let session = session_config(&config, &[SENSOR_ID]).unwrap();
        assert_session(&session, &case["session"], &what);

        let specs = processor_specs(&config, num_far_subsweeps(&session, &config));
        let expected = case["specs"].as_array().unwrap();
        assert_eq!(specs.len(), expected.len(), "{what}: specs");

        for (spec, e) in specs.iter().zip(expected) {
            assert_eq!(
                spec.group_index,
                int::<usize>(&e["group_index"]),
                "{what}: group"
            );
            let indexes: Vec<usize> = e["subsweep_indexes"]
                .as_array()
                .unwrap()
                .iter()
                .map(int)
                .collect();
            assert_eq!(spec.subsweep_indexes, indexes, "{what}: subsweeps");
            assert_eq!(
                spec.processor_config.threshold_method,
                threshold_method(&e["threshold_method"]),
                "{what}: threshold"
            );
        }
    }
}

/// IQ samples and temperature of one group frame.
struct OwnedFrame {
    /// IQ samples, sweep-major.
    iq: Vec<Iq>,
    /// Sensor temperature in degrees Celsius.
    temperature: i16,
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

/// Converts the JSON frames of one measurement.
fn owned_frames(value: &Value) -> Vec<OwnedFrame> {
    value
        .as_array()
        .unwrap()
        .iter()
        .map(|f| OwnedFrame {
            iq: samples(&f["iq"]),
            temperature: int(&f["temperature"]),
        })
        .collect()
}

/// Returns borrowed group frames for a session layout.
fn group_frames<'a>(frames: &'a [OwnedFrame], session: &SessionConfig) -> Vec<GroupFrame<'a>> {
    frames
        .iter()
        .zip(&session.groups)
        .map(|(f, group)| GroupFrame {
            frame: Frame::new(&f.iq, sweep_len(&group[0].config)).unwrap(),
            info: ResultInfo {
                temperature: f.temperature,
                ..ResultInfo::default()
            },
        })
        .collect()
}

/// Returns the points of one sweep of a sensor config.
fn sweep_len(config: &SensorConfig) -> usize {
    usize::try_from(config.sweep_points()).unwrap()
}

/// Runs the calibration steps of a scenario and compares the context.
fn calibrate(detector: &Detector, scenario: &Value, what: &str) -> DetectorContext {
    let mut context = DetectorContext::default();
    let session = detector.session_config().clone();

    let offset = samples(&scenario["offset_iq"]);
    detector
        .calibrate_offset(
            &mut context,
            SENSOR_ID,
            &Frame::new(&offset, offset.len()).unwrap(),
        )
        .unwrap();

    let noise = owned_frames(&scenario["noise_frames"]);
    let noise_session = detector.noise_session_config();
    detector
        .calibrate_noise(
            &mut context,
            SENSOR_ID,
            &group_frames(&noise, &noise_session),
        )
        .unwrap();

    if detector.needs_close_range_calibration() {
        let frames = owned_frames(&scenario["close_range_frames"]);
        detector
            .calibrate_close_range(
                &mut context,
                SENSOR_ID,
                BASE_STEP_M,
                &group_frames(&frames, &session),
            )
            .unwrap();
    }

    if detector.needs_recorded_threshold_calibration() {
        let mut recorder = detector
            .recorded_threshold_recorder(&context, SENSOR_ID, BASE_STEP_M)
            .unwrap();
        for frames in scenario["recorded_frames"].as_array().unwrap() {
            let frames = owned_frames(frames);
            recorder.add(&group_frames(&frames, &session)).unwrap();
        }
        recorder.finish(&mut context).unwrap();
    }

    assert_context(&context, &scenario["context"], what);
    context
}

/// Asserts that the context equals the derived values of the Python context.
fn assert_context(context: &DetectorContext, expected: &Value, what: &str) {
    let sensor = context.sensor(SENSOR_ID).unwrap();
    assert_close(
        sensor.loopback_peak_location_m.unwrap(),
        num(&expected["loopback_peak_location_m"]),
        &format!("{what}: loopback"),
    );

    let bg = sensor.bg_noise_std.as_ref().unwrap();
    let expected_bg = expected["bg_noise_std"].as_array().unwrap();
    assert_eq!(bg.len(), expected_bg.len(), "{what}: bg noise specs");

    for (i, (a, e)) in bg.iter().zip(expected_bg).enumerate() {
        assert_all_close(a, &nums(e), &format!("{what}: bg noise {i}"));
    }

    if let Some(leakage) = expected.get("direct_leakage") {
        let actual: Vec<f64> = sensor
            .direct_leakage
            .as_ref()
            .unwrap()
            .iter()
            .flat_map(|c| [c.re, c.im])
            .collect();
        assert_all_close(&actual, &nums(leakage), &format!("{what}: leakage"));
        assert_all_close(
            sensor.phase_jitter_comp_ref.as_ref().unwrap(),
            &nums(&expected["phase_jitter_comp_ref"]),
            &format!("{what}: phase reference"),
        );
    }

    if let Some(means) = expected.get("recorded_threshold_mean_sweep") {
        let actual = sensor.recorded_threshold_mean_sweep.as_ref().unwrap();
        for (i, (a, e)) in actual.iter().zip(means.as_array().unwrap()).enumerate() {
            assert_all_close(a, &nums(e), &format!("{what}: recorded mean {i}"));
        }
        let actual = sensor.recorded_threshold_noise_std.as_ref().unwrap();
        for (i, (a, e)) in actual
            .iter()
            .zip(expected["recorded_threshold_noise_std"].as_array().unwrap())
            .enumerate()
        {
            assert_all_close(a, &nums(e), &format!("{what}: recorded std {i}"));
        }
        assert_eq!(
            sensor.reference_temperature,
            Some(int(&expected["reference_temperature"]))
        );
    }
}

/// Asserts that a processor output equals the JSON of the generator.
fn assert_processor(output: &ProcessorOutput, e: &Value, at: &str) {
    let ProcessorOutput::Distances(r) = output else {
        panic!("{at}: processor estimates distances");
    };

    assert_all_close(
        &r.abs_sweep,
        &nums(&e["abs_sweep"]),
        &format!("{at} abs sweep"),
    );
    assert_all_close(
        &r.used_threshold,
        &nums(&e["threshold"]),
        &format!("{at} threshold"),
    );
    assert_all_close(
        &r.estimated_distances,
        &nums(&e["distances"]),
        &format!("{at} distances"),
    );
    assert_all_close(
        &r.estimated_strengths,
        &nums(&e["strengths"]),
        &format!("{at} strengths"),
    );
    assert_eq!(
        r.near_edge_status,
        e["near_edge"].as_bool().unwrap(),
        "{at} near edge"
    );
}

#[test]
fn distance_detector_matches_python() {
    let golden = golden();

    for (index, scenario) in golden["scenarios"].as_array().unwrap().iter().enumerate() {
        let what = format!("scenario {index}");
        let mut detector =
            Detector::new(detector_config(&scenario["config"]), &[SENSOR_ID]).unwrap();
        let session = detector.session_config().clone();
        let context = calibrate(&detector, scenario, &what);
        detector.start(&context, BASE_STEP_M).unwrap();

        for (m, measurement) in scenario["measurements"]
            .as_array()
            .unwrap()
            .iter()
            .enumerate()
        {
            let what = format!("{what} measurement {m}");
            let frames = owned_frames(&measurement["frames"]);
            let result = detector
                .process(SENSOR_ID, &group_frames(&frames, &session))
                .unwrap();
            let processors = measurement["processors"].as_array().unwrap();
            assert_eq!(
                result.processor_results.len(),
                processors.len(),
                "{what} processors"
            );

            for (p, (output, e)) in result.processor_results.iter().zip(processors).enumerate() {
                assert_processor(output, e, &format!("{what} processor {p}"));
            }

            assert_all_close(
                &result.distances,
                &nums(&measurement["distances"]),
                &format!("{what} distances"),
            );
            assert_all_close(
                &result.strengths,
                &nums(&measurement["strengths"]),
                &format!("{what} strengths"),
            );
            assert_eq!(
                result.near_edge_status,
                measurement["near_edge"].as_bool().unwrap(),
                "{what} near edge"
            );
        }
    }
}

#[test]
fn recorded_threshold_rejects_short_noise_std() {
    let golden = golden();
    let scenario = &golden["scenarios"][2];
    let mut detector = Detector::new(detector_config(&scenario["config"]), &[SENSOR_ID]).unwrap();
    let mut context = calibrate(&detector, scenario, "scenario 2");
    let sensor = context.sensor_mut(SENSOR_ID);
    let noise_std = sensor.recorded_threshold_noise_std.as_mut().unwrap();
    noise_std[0].clear();

    assert_eq!(
        detector.start(&context, BASE_STEP_M),
        Err(DistanceError::MissingContext)
    );
}

/// Builds a speed detector config from the JSON fields of the generator.
fn speed_config(fields: &Value) -> speed::DetectorConfig {
    let mut config = speed::DetectorConfig::default();
    let Value::Object(map) = fields else {
        panic!("config is an object");
    };

    for (key, value) in map {
        match key.as_str() {
            "start_point" => config.start_point = int(value),
            "num_points" => config.num_points = int(value),
            "step_length" => config.step_length = Some(int(value)),
            "profile" => config.profile = Profile::from_number(int(value)),
            "frame_rate" => config.frame_rate = Some(as_f32(num(value))),
            "num_bins" => config.num_bins = int(value),
            "sweep_rate" => config.sweep_rate = Some(int(value)),
            "hwaas" => config.hwaas = Some(int(value)),
            "max_speed" => config.max_speed = num(value),
            "threshold" => config.threshold = num(value),
            other => panic!("unknown speed config field {other}"),
        }
    }

    config
}

/// Converts a small golden value to `f32`.
#[expect(
    clippy::cast_possible_truncation,
    reason = "golden rates are small round numbers, exact in f32"
)]
fn as_f32(value: f64) -> f32 {
    value as f32
}

#[test]
fn speed_sensor_config_matches_python() {
    let golden = golden();

    for case in golden["speed"]["configs"].as_array().unwrap() {
        let what = format!("speed config {}", case["config"]);
        let sensor = speed_config(&case["config"]).sensor_config().unwrap();
        let s = &sensor.subsweeps[0];

        assert_eq!(
            sensor.sweeps_per_frame,
            int::<u16>(&case["sweeps_per_frame"]),
            "{what} spf"
        );
        assert_close(
            f64::from(sensor.sweep_rate.unwrap()),
            num(&case["sweep_rate"]),
            &format!("{what} sweep rate"),
        );
        assert_eq!(
            s.start_point,
            int::<i32>(&case["start_point"]),
            "{what} start"
        );
        assert_eq!(
            s.num_points,
            int::<u16>(&case["num_points"]),
            "{what} points"
        );
        assert_eq!(
            s.step_length,
            int::<u16>(&case["step_length"]),
            "{what} step"
        );
        assert_eq!(
            s.profile.number(),
            int::<u8>(&case["profile"]),
            "{what} profile"
        );
        assert_eq!(s.hwaas, int::<u16>(&case["hwaas"]), "{what} hwaas");
        assert_eq!(
            s.prf.frequency_hz(),
            int::<u32>(&case["prf_hz"]),
            "{what} prf"
        );
    }
}

#[test]
fn speed_processor_matches_python() {
    let golden = golden();
    let speed = &golden["speed"];
    let points: usize = int(&speed["points"]);
    let processor = speed::Processor::new(
        int(&speed["spf"]),
        num(&speed["sweep_rate"]),
        int(&speed["num_segments"]),
        num(&speed["threshold"]),
    )
    .unwrap();

    for (index, expected) in speed["frames"].as_array().unwrap().iter().enumerate() {
        let what = format!("speed frame {index}");
        let iq = samples(&expected["iq"]);
        let result = processor
            .process(&Frame::new(&iq, points).unwrap())
            .unwrap();

        assert_all_close(
            &result.velocities,
            &nums(&expected["velocities"]),
            &format!("{what} velocities"),
        );
        assert_all_close(&result.psd, &nums(&expected["psd"]), &format!("{what} psd"));
        assert_all_close(
            &result.thresholds,
            &nums(&expected["thresholds"]),
            &format!("{what} thresholds"),
        );
        assert_all_close(
            &result.speed_per_depth,
            &nums(&expected["speed_per_depth"]),
            &format!("{what} speeds"),
        );
        assert_close(
            result.max_speed,
            num(&expected["max_speed"]),
            &format!("{what} max speed"),
        );
    }
}
