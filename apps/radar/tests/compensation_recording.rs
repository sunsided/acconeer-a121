//! Bench checks of the compensation techniques (roadmap M10) on recordings.
//!
//! Ignored by default. Record a still scene with the `loopback` preset, then run:
//!
//! ```sh
//! A121_LOOPBACK_RECORDING=still.a121rec \
//!     cargo test -p radar --test compensation_recording -- --ignored --test-threads=1
//! ```
//!
//! `A121_TEMPERATURE_RECORDING` names a recording of a fixed reflector at
//! `A121_REFLECTOR_M` (default `0.1`) from a cold start; without it, that test uses
//! `A121_LOOPBACK_RECORDING`. Each test runs `radar-characterize --replay`, reads the JSON
//! report back and checks it. The reports go to the temporary directory, not to
//! `docs/characterization/`.

use std::path::PathBuf;
use std::process::Command;

use serde_json::Value;

/// Returns the recording named by `name`, or panics with a hint.
fn recording(name: &str) -> String {
    std::env::var(name).unwrap_or_else(|_| panic!("set {name} to a loopback preset recording"))
}

/// Runs `radar-characterize` on `recording` with `args` and returns the measurement.
fn characterize(recording: &str, mode: &str, args: &[&str]) -> Value {
    let out: PathBuf = std::env::temp_dir().join(format!(
        "radar-characterize-m10-{}-{mode}.json",
        std::process::id()
    ));
    let status = Command::new(env!("CARGO_BIN_EXE_radar-characterize"))
        .args(["--replay", recording, "--note", "M10 recording test"])
        .arg("--out")
        .arg(&out)
        .args(args)
        .status()
        .expect("run radar-characterize");
    assert!(status.success(), "radar-characterize failed: {status}");

    let text = std::fs::read_to_string(&out).expect("read the report");
    std::fs::remove_file(&out).expect("remove the report");
    let report: Value = serde_json::from_str(&text).expect("the report is JSON");
    assert!(
        report["notice"]
            .as_str()
            .is_some_and(|n| n.contains("Not a benchmark"))
    );
    assert_eq!(report["measurement"]["mode"], mode);

    report["measurement"].clone()
}

/// Returns `measurement[key][field]` as a number.
fn number(measurement: &Value, key: &str, field: &str) -> f64 {
    measurement[key][field]
        .as_f64()
        .unwrap_or_else(|| panic!("{key}.{field} is a number in {measurement}"))
}

#[test]
#[ignore = "needs a recording of a still scene with the loopback preset"]
fn leakage_residual_is_below_the_raw_signal() {
    let m = characterize(
        &recording("A121_LOOPBACK_RECORDING"),
        "leakage-residual",
        &["--frames", "100", "leakage-residual"],
    );
    let raw = number(&m, "raw_rms", "mean");
    let residual = number(&m, "residual_rms", "mean");
    let noise = number(&m, "tx_off_rms", "mean");
    eprintln!(
        "raw {raw}, residual {residual}, without phases {}, tx off {noise}",
        m["residual_without_phases_rms"]["mean"]
    );
    assert!(residual < raw, "residual {residual} raw {raw}");
    assert!(noise > 0.0);
}

#[test]
#[ignore = "needs a recording of a still scene with the loopback preset"]
fn coherent_background_residual_falls_with_frames() {
    let m = characterize(
        &recording("A121_LOOPBACK_RECORDING"),
        "coherent-background",
        &[
            "--frames",
            "200",
            "coherent-background",
            "--background-frames",
            "1,10,50",
        ],
    );
    let residuals: Vec<f64> = m["backgrounds"]
        .as_array()
        .expect("backgrounds")
        .iter()
        .map(|run| number(run, "residual_rms", "mean"))
        .collect();
    eprintln!("residual per background of 1, 10, 50 frames: {residuals:?}");
    assert_eq!(residuals.len(), 3);
    assert!(residuals[2] <= residuals[0], "{residuals:?}");
}

#[test]
#[ignore = "needs a recording of a fixed reflector with the loopback preset"]
fn temperature_amplitude_has_bins() {
    let recording = std::env::var("A121_TEMPERATURE_RECORDING")
        .unwrap_or_else(|_| recording("A121_LOOPBACK_RECORDING"));
    let distance = std::env::var("A121_REFLECTOR_M").unwrap_or_else(|_| "0.1".into());
    let m = characterize(
        &recording,
        "temperature-amplitude",
        &[
            "--frames",
            "10000",
            "temperature-amplitude",
            "--distance-m",
            &distance,
        ],
    );
    let bins = m["bins"].as_array().expect("bins");
    assert!(!bins.is_empty(), "{m}");

    for bin in bins {
        eprintln!(
            "{} °C: {} frames, measured {}, model {}",
            bin["temperature_c"], bin["frames"], bin["measured_ratio"], bin["model_ratio"]
        );
        assert!(bin["measured_ratio"].as_f64().is_some_and(f64::is_finite));
        assert!(bin["model_ratio"].as_f64().is_some_and(f64::is_finite));
    }
}
