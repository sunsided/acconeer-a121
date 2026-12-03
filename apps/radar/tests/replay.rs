//! Deterministic replay regression suite.
//!
//! Each test replays one recording from `tests/replay/` through the processing of the
//! radar apps (presets, CFAR, clustering, tracker, presence and the detectors) and
//! compares the outputs with the golden JSON file next to it. A refactor that changes
//! a result fails here, instead of changing what the views show without notice.
//!
//! The recordings are synthetic. The scene functions in `replay/scenes.rs` generate them from a
//! fixed hash, with no sensor and no Acconeer software involved, and each test checks
//! that the committed recording is exactly what its scene function generates.
//!
//! After an intended change of the results, regenerate the recordings and the golden
//! files with `task replay:bless` (`REPLAY_BLESS=1 cargo test -p radar --test replay`)
//! and review the diff of the golden files.

#[path = "replay/scenes.rs"]
mod scenes;

use std::fs;
use std::path::{Path, PathBuf};

use a121_dsp::Grid;
use radar::cluster::{ClusterConfig, cluster_targets};
use radar::detector::{DetectorRunner, distance_profile};
use radar::record::{self, Recorder};
use radar::{DetectorOutput, DetectorView, Error, Pipeline, PipelineConfig, Setup, View};
use serde_json::{Value, json};

use scenes::Measurement;

/// Environment variable that regenerates the recordings and golden files.
const BLESS: &str = "REPLAY_BLESS";

/// Relative tolerance of the float comparison with the golden files. It absorbs a
/// reordered sum, not a changed algorithm.
const TOLERANCE: f64 = 1e-4;

#[test]
fn range_doppler_preset() {
    check("range_doppler", scenes::range_doppler);
}

#[test]
fn presence_preset() {
    check("presence", scenes::presence);
}

#[test]
fn distance_preset() {
    check("distance", scenes::distance);
}

#[test]
fn speed_detector() {
    check("speed_detector", scenes::speed_detector);
}

#[test]
fn distance_detector() {
    check("distance_detector", scenes::distance_detector);
}

/// Returns `true` if the run regenerates the fixtures.
fn blessing() -> bool {
    std::env::var_os(BLESS).is_some_and(|v| !v.is_empty() && v != "0")
}

/// Returns the directory of the fixtures.
fn fixture_dir() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/replay")
}

/// Generates the recording of `scene`, checks it against the committed one, replays the
/// committed one and checks the outputs against the golden file.
fn check(name: &str, scene: fn() -> (Setup, Vec<Measurement>)) {
    let dir = fixture_dir();
    let recording = dir.join(format!("{name}.a121rec"));
    let golden = dir.join(format!("{name}.golden.json"));

    let generated = std::env::temp_dir().join(format!(
        "radar-replay-{name}-{}.a121rec",
        std::process::id()
    ));
    let (setup, measurements) = scene();
    write_recording(&generated, &setup, &measurements);
    let generated_bytes = fs::read(&generated).expect("generated recording");
    fs::remove_file(&generated).expect("remove the generated recording");

    if blessing() {
        fs::create_dir_all(&dir).expect("fixture directory");
        fs::write(&recording, &generated_bytes).expect("write the recording");
    } else {
        let committed = fs::read(&recording)
            .unwrap_or_else(|e| panic!("{}: {e}; run `task replay:bless`", recording.display()));
        assert!(
            committed == generated_bytes,
            "{} differs from what its scene generates; run `task replay:bless` after an \
             intended change",
            recording.display()
        );
    }

    let outputs = replay(&recording);

    if blessing() {
        let mut text = serde_json::to_string_pretty(&outputs).expect("golden JSON");
        text.push('\n');
        fs::write(&golden, text).expect("write the golden file");
    } else {
        let text = fs::read_to_string(&golden)
            .unwrap_or_else(|e| panic!("{}: {e}; run `task replay:bless`", golden.display()));
        let expected: Value = serde_json::from_str(&text).expect("golden file is JSON");
        let mut differences = Vec::new();
        compare("$", &outputs, &expected, &mut differences);
        assert!(
            differences.is_empty(),
            "{name}: the replay differs from {}:\n{}\nRun `task replay:bless` after an \
             intended change and review the diff.",
            golden.display(),
            differences.join("\n")
        );
    }
}

/// Writes a recording with the format version 4 recorder of the radar apps.
fn write_recording(path: &Path, setup: &Setup, measurements: &[Measurement]) {
    let mut recorder = Recorder::create(path, setup).expect("create the recording");
    for measurement in measurements {
        recorder.write(measurement).expect("write a measurement");
    }
    recorder.flush().expect("flush the recording");
}

/// The processing of a replay, as a session runs it.
enum Processing {
    /// The range-Doppler pipeline, for setups without a detector.
    Pipeline(Box<Pipeline>),
    /// The detector of the setup.
    Detector(DetectorRunner),
}

/// Replays a recording and returns the summary of every output.
fn replay(path: &Path) -> Value {
    let mut recording = record::open(path).expect("open the recording");
    let setup = recording.setup().clone();
    let mut processing = match &setup.detector {
        Some(detector) => Processing::Detector(
            DetectorRunner::new(&setup, detector).expect("detector of the recording"),
        ),
        None => Processing::Pipeline(Box::new(
            Pipeline::new(&setup, PipelineConfig::default()).expect("pipeline"),
        )),
    };

    let mut outputs = Vec::new();
    loop {
        let measurement = match recording.next_measurement() {
            Ok(measurement) => measurement,
            Err(Error::EndOfRecording) => break,
            Err(e) => panic!("{}: {e}", path.display()),
        };
        let frames = radar::source::first_sensors(measurement).expect("frames");

        let output = match &mut processing {
            Processing::Pipeline(pipeline) => {
                let (info, data) = frames.first().expect("one group");
                pipeline_summary(&pipeline.process(*info, data).expect("pipeline output"))
            }
            Processing::Detector(runner) => {
                detector_summary(&runner.process(&frames).expect("detector output"))
            }
        };
        outputs.push(output);
    }

    Value::Array(outputs)
}

/// Returns the sum, the largest value and its index of a sequence.
fn digest(values: &[f32]) -> Value {
    let (argmax, max) =
        values
            .iter()
            .copied()
            .enumerate()
            .fold((0, f32::NEG_INFINITY), |best, (i, v)| {
                if v > best.1 { (i, v) } else { best }
            });
    let sum: f64 = values.iter().copied().map(f64::from).sum();

    json!({ "sum": sum, "max": max, "argmax": argmax })
}

/// Returns the digest of a grid, with its shape.
fn grid_digest(grid: &Grid) -> Value {
    json!({ "rows": grid.rows(), "cols": grid.cols(), "values": digest(grid.data()) })
}

/// Returns what the golden file holds of a pipeline view.
fn pipeline_summary(view: &View) -> Value {
    let targets: Vec<Value> = view
        .targets
        .iter()
        .map(|t| {
            json!({
                "distance_m": t.distance_m,
                "velocity_mps": t.velocity_mps,
                "snr_db": t.snr_db,
                "row": t.row,
                "col": t.col,
            })
        })
        .collect();
    let clusters: Vec<Value> = cluster_targets(&view.targets, &ClusterConfig::default())
        .iter()
        .map(|t| json!({ "distance_m": t.distance_m, "velocity_mps": t.velocity_mps }))
        .collect();
    let tracks: Vec<Value> = view
        .tracks
        .iter()
        .map(|t| {
            json!({
                "id": t.id,
                "distance_m": t.distance_m,
                "velocity_mps": t.velocity_mps,
                "confirmed": t.confirmed,
                "misses": t.misses,
                "history": t.history.len(),
            })
        })
        .collect();
    let presence = view.presence.as_ref().map(|p| {
        json!({
            "detected": p.presence_detected,
            "distance_m": p.presence_distance_m,
            "intra_score": p.intra_presence_score,
            "inter_score": p.inter_presence_score,
        })
    });

    json!({
        "frame_index": view.frame_index,
        "frame_rate_hz": view.frame_rate_hz,
        "amplitudes": digest(&view.amplitudes),
        "range_doppler": grid_digest(&view.range_doppler),
        "waterfall": grid_digest(&view.waterfall),
        "targets": targets,
        "clusters": clusters,
        "tracks": tracks,
        "presence": presence,
    })
}

/// Returns what the golden file holds of a detector view.
fn detector_summary(view: &DetectorView) -> Value {
    let output = match &view.output {
        DetectorOutput::Distance(result) => {
            let profile = distance_profile(result);
            let envelope: f64 = profile.iter().map(|p| p[1]).sum();
            let threshold: f64 = profile.iter().map(|p| p[2]).sum();
            json!({
                "distances_m": result.distances,
                "strengths": result.strengths,
                "near_edge": result.near_edge_status,
                "calibration_needed": result.calibration_needed,
                "temperature": result.temperature,
                "profile": { "points": profile.len(), "envelope_sum": envelope, "threshold_sum": threshold },
            })
        }
        DetectorOutput::Speed(output) => json!({
            "max_speed_mps": output.result.max_speed,
            "max_speed_hold_mps": output.max_speed_mps,
            "speed_per_depth": output.result.speed_per_depth,
            "distances_m": output.distances_m.len(),
        }),
    };

    json!({
        "frame_index": view.frame_index,
        "frame_rate_hz": view.frame_rate_hz,
        "output": output,
    })
}

/// Compares two JSON values: numbers within [`TOLERANCE`], everything else exactly.
/// Appends one line per difference, with its JSON path.
fn compare(path: &str, actual: &Value, expected: &Value, differences: &mut Vec<String>) {
    match (actual, expected) {
        (Value::Number(a), Value::Number(e)) => {
            let (a, e) = (
                a.as_f64().unwrap_or(f64::NAN),
                e.as_f64().unwrap_or(f64::NAN),
            );
            // NaN matches only NaN; a plain `>` check would accept any NaN.
            let same = (a.is_nan() && e.is_nan())
                || (a - e).abs() <= TOLERANCE * a.abs().max(e.abs()).max(1e-3);
            if !same {
                differences.push(format!("{path}: {a} != {e} (golden)"));
            }
        }
        (Value::Array(a), Value::Array(e)) => {
            if a.len() != e.len() {
                differences.push(format!(
                    "{path}: {} != {} entries (golden)",
                    a.len(),
                    e.len()
                ));
            }
            for (i, (a, e)) in a.iter().zip(e).enumerate() {
                compare(&format!("{path}[{i}]"), a, e, differences);
            }
        }
        (Value::Object(a), Value::Object(e)) => {
            for key in a.keys().filter(|k| !e.contains_key(*k)) {
                differences.push(format!("{path}.{key}: not in the golden file"));
            }
            for key in e.keys().filter(|k| !a.contains_key(*k)) {
                differences.push(format!("{path}.{key}: missing"));
            }
            for (key, a) in a {
                if let Some(e) = e.get(key) {
                    compare(&format!("{path}.{key}"), a, e, differences);
                }
            }
        }
        (a, e) if a == e => {}
        (a, e) => differences.push(format!("{path}: {a} != {e} (golden)")),
    }
}
