//! Compares the ports with the Acconeer Python Exploration Tool on the same frames.
//!
//! `tests/fixtures/generate.py` writes the golden data.

use a121::{Frame, Iq};
use a121_dsp::presence::{Presence, PresenceConfig};
use a121_dsp::sparse_iq::{AmplitudeMethod, SparseIq};
use serde::Deserialize;

/// Golden data file.
#[derive(Deserialize)]
struct Golden {
    /// Sweeps per frame.
    spf: usize,
    /// Points per sweep.
    points: usize,
    /// Frame rate in hertz.
    frame_rate: f32,
    /// Inter-frame presence timeout of the second presence run, in seconds.
    timeout_s: u32,
    /// Frames with their expected outputs.
    frames: Vec<GoldenFrame>,
}

/// One frame and the Python outputs for it.
#[derive(Deserialize)]
struct GoldenFrame {
    /// IQ points, sweep-major, as `[re, im]`.
    iq: Vec<[i16; 2]>,
    /// Expected coherent amplitudes.
    amplitudes: Vec<f32>,
    /// Expected phases in radians.
    phases: Vec<f32>,
    /// Expected distance-velocity map, row-major.
    dv_map: Vec<f32>,
    /// Expected intra presence score.
    intra_score: f32,
    /// Expected inter presence score.
    inter_score: f32,
    /// Expected intra score per point.
    intra: Vec<f32>,
    /// Expected inter score per point.
    inter: Vec<f32>,
    /// Expected presence decision.
    detected: bool,
    /// Expected presence distance in meters.
    distance: f32,
    /// Expected inter presence score of the run with a timeout.
    timeout_inter_score: f32,
    /// Expected presence decision of the run with a timeout.
    timeout_detected: bool,
}

/// Loads the golden data.
fn golden() -> Golden {
    serde_json::from_str(include_str!("fixtures/golden.json")).expect("golden.json is valid")
}

/// Asserts that two values agree to a relative tolerance of 1e-3 (f32 vs. f64 reference).
fn assert_close(actual: f32, expected: f32, what: &str) {
    let tolerance = 1e-3 * expected.abs().max(1.0);
    assert!(
        (actual - expected).abs() <= tolerance,
        "{what}: {actual} != {expected}"
    );
}

/// Asserts that two slices agree element-wise.
fn assert_all_close(actual: &[f32], expected: &[f32], what: &str) {
    assert_eq!(actual.len(), expected.len(), "{what}: length");
    for (i, (a, e)) in actual.iter().zip(expected).enumerate() {
        assert_close(*a, *e, &format!("{what}[{i}]"));
    }
}

/// Converts golden IQ pairs to samples.
fn samples(frame: &GoldenFrame) -> Vec<Iq> {
    frame.iq.iter().map(|[re, im]| Iq::new(*re, *im)).collect()
}

#[test]
fn sparse_iq_matches_python() {
    let golden = golden();
    let mut processor = SparseIq::new(golden.spf, AmplitudeMethod::Coherent).unwrap();

    for (index, expected) in golden.frames.iter().enumerate() {
        let data = samples(expected);
        let frame = Frame::new(&data, golden.points).unwrap();
        let result = processor.process(&frame, 0..golden.points).unwrap();

        assert_all_close(
            &result.amplitudes,
            &expected.amplitudes,
            &format!("frame {index} amplitudes"),
        );
        assert_all_close(
            result.distance_velocity_map.data(),
            &expected.dv_map,
            &format!("frame {index} map"),
        );
        for (a, e) in result.phases.iter().zip(&expected.phases) {
            let diff = (a - e + std::f32::consts::PI).rem_euclid(std::f32::consts::TAU)
                - std::f32::consts::PI;
            assert!(diff.abs() < 1e-3, "frame {index} phase {a} != {e}");
        }
    }
}

/// Returns the distance of each golden point: start point 100, step length 2.
#[expect(
    clippy::cast_precision_loss,
    reason = "point index below 100, exact in f32"
)]
fn distances(golden: &Golden) -> Vec<f32> {
    (0..golden.points)
        .map(|i| (100.0 + 2.0 * i as f32) * 0.0025)
        .collect()
}

#[test]
fn presence_matches_python() {
    let golden = golden();
    let mut presence = Presence::new(
        PresenceConfig::default(),
        golden.frame_rate,
        distances(&golden),
    )
    .unwrap();

    for (index, expected) in golden.frames.iter().enumerate() {
        let data = samples(expected);
        let frame = Frame::new(&data, golden.points).unwrap();
        let result = presence.process(&frame).unwrap();

        assert_all_close(
            &result.intra,
            &expected.intra,
            &format!("frame {index} intra"),
        );
        assert_all_close(
            &result.inter,
            &expected.inter,
            &format!("frame {index} inter"),
        );
        assert_close(
            result.intra_presence_score,
            expected.intra_score,
            &format!("frame {index} intra score"),
        );
        assert_close(
            result.inter_presence_score,
            expected.inter_score,
            &format!("frame {index} inter score"),
        );
        assert_eq!(
            result.presence_detected, expected.detected,
            "frame {index} detected"
        );
        assert_close(
            result.presence_distance_m,
            expected.distance,
            &format!("frame {index} distance"),
        );
    }
}

#[test]
fn presence_timeout_matches_python() {
    let golden = golden();
    let config = PresenceConfig {
        inter_frame_presence_timeout_s: Some(golden.timeout_s),
        ..PresenceConfig::default()
    };
    let mut presence = Presence::new(config, golden.frame_rate, distances(&golden)).unwrap();

    // Negative control: the timeout must change the inter score in some frames, else the
    // fixture does not test the timeout.
    let scaled = golden
        .frames
        .iter()
        .filter(|f| (f.timeout_inter_score - f.inter_score).abs() > 0.05)
        .count();
    assert!(
        scaled >= 3,
        "only {scaled} frames with a scaled inter score"
    );

    for (index, expected) in golden.frames.iter().enumerate() {
        let data = samples(expected);
        let frame = Frame::new(&data, golden.points).unwrap();
        let result = presence.process(&frame).unwrap();

        assert_close(
            result.inter_presence_score,
            expected.timeout_inter_score,
            &format!("frame {index} inter score"),
        );
        assert_eq!(
            result.presence_detected, expected.timeout_detected,
            "frame {index} detected"
        );
    }
}
