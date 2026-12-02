//! Bench checks of `radar-characterize` against a real Exploration Server.
//!
//! Ignored by default. Run with the XE125 on the stock Exploration Server and a reflector
//! at about 1 m (set `A121_REFLECTOR_M` for another distance):
//!
//! ```sh
//! A121_PORT=/dev/ttyUSB0 cargo test -p radar --test characterize_hardware -- --ignored --test-threads=1
//! ```
//!
//! Each test runs a short characterization, reads the JSON report back and checks that
//! the values are plausible. The reports go to the temporary directory, not to
//! `docs/characterization/`.

use std::path::PathBuf;
use std::process::Command;

use serde_json::Value;

/// Returns the serial port named by `A121_PORT`, default `/dev/ttyUSB0`.
fn port() -> String {
    std::env::var("A121_PORT").unwrap_or_else(|_| "/dev/ttyUSB0".into())
}

/// Returns the reflector distance named by `A121_REFLECTOR_M`, default `1.0`.
fn reflector_m() -> String {
    std::env::var("A121_REFLECTOR_M").unwrap_or_else(|_| "1.0".into())
}

/// Runs `radar-characterize` with 20 frames and `measure`, and returns the report.
fn characterize(name: &str, measure: &[&str]) -> Value {
    let out: PathBuf = std::env::temp_dir().join(format!(
        "radar-characterize-hil-{}-{name}.json",
        std::process::id()
    ));
    let status = Command::new(env!("CARGO_BIN_EXE_radar-characterize"))
        .args(["--port", &port(), "--frames", "20", "--note", "HIL test"])
        .args(["--firmware", "exploration-server"])
        .arg("--out")
        .arg(&out)
        .args(measure)
        .status()
        .expect("run radar-characterize");
    assert!(status.success(), "radar-characterize failed: {status}");

    let text = std::fs::read_to_string(&out).expect("read the report");
    std::fs::remove_file(&out).expect("remove the report");
    let report: Value = serde_json::from_str(&text).expect("the report is JSON");
    check_header(&report, name);

    report
}

/// Checks the fields that every report has.
fn check_header(report: &Value, mode: &str) {
    assert_eq!(report["format"], "a121-characterization");
    assert_eq!(report["version"], 1);
    assert!(
        report["notice"]
            .as_str()
            .is_some_and(|n| n.contains("Not a benchmark"))
    );
    assert!(report["tool"]["version"].is_string());
    assert!(report["setup"]["rss_version"].is_string());
    assert_eq!(report["setup"]["firmware"], "exploration-server");
    assert_eq!(report["setup"]["note"], "HIL test");
    assert_eq!(report["measurement"]["mode"], mode);
}

/// Returns `report.measurement[key][field]` as a number.
fn number(report: &Value, key: &str, field: &str) -> f64 {
    report["measurement"][key][field]
        .as_f64()
        .unwrap_or_else(|| panic!("measurement.{key}.{field} is a number"))
}

/// Checks that a temperature summary is in the sensor range.
fn check_temperature(stats: &Value) {
    let mean = stats["mean"].as_f64().expect("temperature mean");
    assert!((-40.0..=105.0).contains(&mean), "temperature {mean}");
}

#[test]
#[ignore = "needs an XE125 with the Exploration Server"]
fn timing_is_near_the_preset_rate() {
    let report = characterize("timing", &["timing"]);
    check_temperature(&report["measurement"]["temperature_c"]);
    let interval = number(&report, "interval_ms", "mean");
    // The distance preset asks for 20 Hz; a slow serial link can lower the rate.
    assert!((40.0..=200.0).contains(&interval), "interval {interval} ms");
    assert_eq!(report["measurement"]["interval_ms"]["count"], 19);
}

#[test]
#[ignore = "needs an XE125 with the Exploration Server and a reflector"]
fn distance_bias_finds_the_reflector() {
    let reference = reflector_m();
    let report = characterize(
        "distance-bias",
        &["distance-bias", "--reference-m", &reference],
    );
    check_temperature(&report["measurement"]["temperature_c"]);
    let bias = report["measurement"]["profile_bias_m"]
        .as_f64()
        .expect("bias");
    assert!(bias.abs() <= 0.15, "bias {bias} m");
}

#[test]
#[ignore = "needs an XE125 with the Exploration Server and a reflector"]
fn snr_and_phase_noise_are_plausible() {
    let distance = reflector_m();
    let snr = characterize("snr", &["snr", "--distance-m", &distance]);
    let snr_db = number(&snr, "snr_db", "mean");
    assert!((0.0..=120.0).contains(&snr_db), "snr {snr_db} dB");

    let phase = characterize("phase-noise", &["phase-noise", "--distance-m", &distance]);
    let std = phase["measurement"]["phase_std_rad"]
        .as_f64()
        .expect("phase std");
    assert!(
        (0.0..=std::f64::consts::PI).contains(&std),
        "phase std {std} rad"
    );
}

#[test]
#[ignore = "needs an XE125 with the Exploration Server"]
fn calibration_repeatability_records_each_run() {
    let report = characterize(
        "calibration-repeatability",
        &["calibration-repeatability", "--runs", "2"],
    );
    let runs = report["measurement"]["runs"].as_array().expect("runs");
    assert_eq!(runs.len(), 2);

    for run in runs {
        let temperature = run["calibration_temperature_c"]
            .as_i64()
            .expect("temperature");
        assert!(
            (-40..=105).contains(&temperature),
            "temperature {temperature}"
        );
        check_temperature(&run["temperature_c"]);
    }
}
