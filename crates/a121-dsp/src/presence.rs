//! Presence detector: intra-frame (fast motion) and inter-frame (slow motion) scores.
//!
//! Port of `acconeer.exptool.a121.algo.presence` (Clear BSD, Copyright Acconeer AB).
//!
//! [`Presence`] is the processor. [`DetectorConfig`] is the detector config: it gives the
//! sensor config (range, profile, step length, automatic subsweeps) and the processor
//! parameters.
//!
//! ```mermaid
//! flowchart LR
//!     Frame --> Noise[noise: 3rd order sweep difference]
//!     Frame --> Intra[intra: deviation over sweeps]
//!     Frame --> Inter[inter: fast vs. slow low-pass of mean sweep]
//!     Noise --> Norm[divide by noise]
//!     Intra --> Norm
//!     Inter --> Norm
//!     Norm --> Scores[smoothed scores, thresholds, distance]
//! ```

pub mod detector;
mod subsweeps;

use core::f32::consts::PI;
use core::fmt;

use a121::Frame;
use num_complex::Complex32;

use crate::prelude::*;

pub use detector::{DetectorConfig, DetectorMetadata, PresenceDetectorError};

/// Order of the sweep difference for the noise estimate.
const NOISE_DIFF_ORDER: usize = 3;

/// `sqrt(sum(binom(3, k)^2))` = `sqrt(1 + 9 + 9 + 1)`: noise gain of the 3rd order difference.
const NOISE_NORM_FACTOR: f32 = 4.472_136;

/// Time constant of the noise low-pass filter, in seconds.
const NOISE_TIME_CONST_S: f32 = 10.0;

/// Parameters of the presence detector.
///
/// The defaults are the defaults of the Acconeer presence processor. The Acconeer presence
/// detector sets [`PresenceConfig::inter_frame_presence_timeout_s`] to 3 s on top of them.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct PresenceConfig {
    /// Enables detection of fast motion within a frame.
    pub intra_enable: bool,
    /// Enables detection of slow motion between frames.
    pub inter_enable: bool,
    /// Intra score above which presence is detected.
    pub intra_detection_threshold: f32,
    /// Inter score above which presence is detected.
    pub inter_detection_threshold: f32,
    /// Seconds without a rising inter score after which the score decays faster.
    /// `None` disables the timeout.
    pub inter_frame_presence_timeout_s: Option<u32>,
    /// Cutoff of the fast inter-frame low-pass filter, in hertz.
    pub inter_frame_fast_cutoff_hz: f32,
    /// Cutoff of the slow inter-frame low-pass filter, in hertz.
    pub inter_frame_slow_cutoff_hz: f32,
    /// Time constant of the inter-frame deviation filter, in seconds.
    pub inter_frame_deviation_time_const_s: f32,
    /// Time constant of the inter score output filter, in seconds.
    pub inter_output_time_const_s: f32,
    /// Time constant of the intra-frame deviation filter, in seconds.
    pub intra_frame_time_const_s: f32,
    /// Time constant of the intra score output filter, in seconds.
    pub intra_output_time_const_s: f32,
}

impl Default for PresenceConfig {
    fn default() -> Self {
        Self {
            intra_enable: true,
            inter_enable: true,
            intra_detection_threshold: 1.3,
            inter_detection_threshold: 1.0,
            inter_frame_presence_timeout_s: None,
            inter_frame_fast_cutoff_hz: 20.0,
            inter_frame_slow_cutoff_hz: 0.2,
            inter_frame_deviation_time_const_s: 0.5,
            inter_output_time_const_s: 5.0,
            intra_frame_time_const_s: 0.15,
            intra_output_time_const_s: 0.5,
        }
    }
}

/// Output of one presence update.
#[derive(Debug, Clone, PartialEq)]
pub struct PresenceResult {
    /// Smoothed intra-frame (fast motion) score.
    pub intra_presence_score: f32,
    /// Intra-frame score per distance point.
    pub intra: Vec<f32>,
    /// Smoothed inter-frame (slow motion) score.
    pub inter_presence_score: f32,
    /// Inter-frame score per distance point.
    pub inter: Vec<f32>,
    /// A score is above its threshold.
    pub presence_detected: bool,
    /// Distance of the presence, in meters. 0 without presence.
    pub presence_distance_m: f32,
}

/// A configuration that the presence detector cannot use.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PresenceError {
    /// The frame rate is not a positive, finite number.
    FrameRate,
    /// The frame has 3 or fewer sweeps. The noise estimate needs more.
    TooFewSweeps,
    /// The frame has another number of points per sweep than the distances.
    PointCount,
}

impl fmt::Display for PresenceError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::FrameRate => "frame rate must be positive and finite",
            Self::TooFewSweeps => "presence detection needs more than 3 sweeps per frame",
            Self::PointCount => "frame points do not match the distances",
        })
    }
}

impl core::error::Error for PresenceError {}

/// Smoothing factors, derived from the config and the frame rate.
#[derive(Debug, Clone, Copy)]
struct Factors {
    /// Noise low-pass.
    noise: f32,
    /// Fast inter-frame low-pass.
    fast: f32,
    /// Slow inter-frame low-pass.
    slow: f32,
    /// Inter-frame deviation low-pass.
    inter_dev: f32,
    /// Intra-frame deviation low-pass.
    intra: f32,
    /// Intra score output.
    intra_output: f32,
    /// Inter score output.
    inter_output: f32,
}

/// Filter state per distance point.
#[derive(Debug, Clone)]
struct PointState {
    /// Fast low-pass of the mean sweep magnitude.
    fast_lp_mean_sweep: Vec<f32>,
    /// Slow low-pass of the mean sweep magnitude.
    slow_lp_mean_sweep: Vec<f32>,
    /// Low-pass of the inter-frame deviation.
    lp_inter_dev: Vec<f32>,
    /// Low-pass of the intra-frame deviation.
    lp_intra_dev: Vec<f32>,
    /// Low-pass of the noise estimate.
    lp_noise: Vec<f32>,
}

/// The presence detector. Feed it every frame in order with [`Presence::process`].
#[derive(Debug, Clone)]
pub struct Presence {
    /// Detector parameters.
    config: PresenceConfig,
    /// Frame rate, in hertz.
    frame_rate_hz: f32,
    /// Distance of each point, in meters.
    distances_m: Vec<f32>,
    /// Smoothing factors.
    factors: Factors,
    /// Filter state.
    state: PointState,
    /// Smoothed intra score.
    intra_presence_score: f32,
    /// Smoothed inter score.
    inter_presence_score: f32,
    /// Inter score of the previous frame, for the timeout.
    previous_presence_score: f32,
    /// Frames since the inter score last rose.
    negative_count: u32,
    /// Number of processed frames, saturating. Gives the filters a fast start.
    update_index: u16,
}

impl Presence {
    /// Creates a detector for frames at `frame_rate_hz` with one point per distance.
    ///
    /// # Errors
    ///
    /// Returns [`PresenceError::FrameRate`] for an invalid frame rate.
    pub fn new(
        config: PresenceConfig,
        frame_rate_hz: f32,
        distances_m: Vec<f32>,
    ) -> Result<Self, PresenceError> {
        if !(frame_rate_hz.is_finite() && frame_rate_hz > 0.0) {
            return Err(PresenceError::FrameRate);
        }

        let n = distances_m.len();
        let zeros = vec![0.0; n];

        Ok(Self {
            factors: factors(&config, frame_rate_hz),
            config,
            frame_rate_hz,
            distances_m,
            state: PointState {
                fast_lp_mean_sweep: zeros.clone(),
                slow_lp_mean_sweep: zeros.clone(),
                lp_inter_dev: zeros.clone(),
                lp_intra_dev: zeros.clone(),
                lp_noise: zeros,
            },
            intra_presence_score: 0.0,
            inter_presence_score: 0.0,
            previous_presence_score: 0.0,
            negative_count: 0,
            update_index: 0,
        })
    }

    /// Processes one frame. All points of each sweep are used.
    ///
    /// # Errors
    ///
    /// Returns [`PresenceError::TooFewSweeps`] for frames with 3 or fewer sweeps and
    /// [`PresenceError::PointCount`] if the sweep length does not match the distances.
    pub fn process(&mut self, frame: &Frame<'_>) -> Result<PresenceResult, PresenceError> {
        if frame.num_sweeps() <= NOISE_DIFF_ORDER {
            return Err(PresenceError::TooFewSweeps);
        }

        if frame.sweep_len() != self.distances_m.len() {
            return Err(PresenceError::PointCount);
        }

        let columns = columns(frame);
        self.update_noise(&columns);
        let intra = self.update_intra(&columns);
        let inter = self.update_inter(&columns);
        let indexes = self.update_scores(&intra, &inter);
        // The timeout scales the new inter score, so it comes after the score update.
        self.apply_timeout();
        let result = self.decide(indexes, intra, inter);
        self.update_index = self.update_index.saturating_add(1);

        Ok(result)
    }

    /// Returns `min(static_sf, 1 - 1 / (1 + update_index))`: a fast start for the filters.
    fn dynamic(&self, static_sf: f32) -> f32 {
        static_sf.min(1.0 - 1.0 / (1.0 + f32::from(self.update_index)))
    }

    /// Updates the noise estimate from the 3rd order difference over the sweeps.
    fn update_noise(&mut self, columns: &[Vec<Complex32>]) {
        let sf = self.dynamic(self.factors.noise);

        for (lp, column) in self.state.lp_noise.iter_mut().zip(columns) {
            let noise = third_difference_abs_mean(column) / NOISE_NORM_FACTOR;
            *lp = sf * *lp + (1.0 - sf) * noise;
        }
    }

    /// Updates the intra-frame deviation and returns the intra score per point.
    fn update_intra(&mut self, columns: &[Vec<Complex32>]) -> Vec<f32> {
        let sf = self.dynamic(self.factors.intra);

        for (lp, column) in self.state.lp_intra_dev.iter_mut().zip(columns) {
            *lp = sf * *lp + (1.0 - sf) * abs_dev_ddof1(column);
        }

        normalize(&self.state.lp_intra_dev, &self.state.lp_noise, 1.0)
    }

    /// Updates the inter-frame filters and returns the inter score per point.
    #[expect(
        clippy::cast_precision_loss,
        reason = "sweep count is at most 4095, which is exact in f32"
    )]
    fn update_inter(&mut self, columns: &[Vec<Complex32>]) -> Vec<f32> {
        let fast_sf = self.dynamic(self.factors.fast);
        let slow_sf = self.dynamic(self.factors.slow);
        let dev_sf = self.dynamic(self.factors.inter_dev);
        let state = &mut self.state;

        for (i, column) in columns.iter().enumerate() {
            let abs_mean = mean(column).norm();
            state.fast_lp_mean_sweep[i] =
                fast_sf * state.fast_lp_mean_sweep[i] + (1.0 - fast_sf) * abs_mean;
            state.slow_lp_mean_sweep[i] =
                slow_sf * state.slow_lp_mean_sweep[i] + (1.0 - slow_sf) * abs_mean;

            let dev = (state.fast_lp_mean_sweep[i] - state.slow_lp_mean_sweep[i]).abs();
            state.lp_inter_dev[i] = dev_sf * state.lp_inter_dev[i] + (1.0 - dev_sf) * dev;
        }

        let sweeps = columns.first().map_or(0, Vec::len) as f32;
        normalize(&state.lp_inter_dev, &state.lp_noise, sweeps.sqrt())
    }

    /// Lets the inter score decay faster after the configured timeout.
    #[expect(
        clippy::cast_precision_loss,
        reason = "frame counts stay far below 2^24 in practice; precision loss only delays the decay"
    )]
    fn apply_timeout(&mut self) {
        let Some(timeout_s) = self
            .config
            .inter_frame_presence_timeout_s
            .filter(|&t| t > 0)
        else {
            return;
        };

        if self.inter_presence_score < self.previous_presence_score {
            self.negative_count = self.negative_count.saturating_add(1);
        } else {
            self.negative_count = 0;
        }

        let frames = timeout_s as f32 * self.frame_rate_hz;
        let excess = (self.negative_count as f32 - frames).max(0.0);
        self.inter_presence_score /= (excess / frames).exp();
        self.previous_presence_score = self.inter_presence_score;
    }

    /// Updates the smoothed output scores with the largest point scores.
    ///
    /// Returns the point indexes of the largest intra and inter scores.
    fn update_scores(&mut self, intra: &[f32], inter: &[f32]) -> (usize, usize) {
        let (intra_index, intra_max) = argmax(intra);
        let (inter_index, inter_max) = argmax(inter);

        let intra_sf = self.factors.intra_output;
        self.intra_presence_score =
            intra_sf * self.intra_presence_score + (1.0 - intra_sf) * intra_max;

        let inter_sf = self.dynamic(self.factors.inter_output);
        self.inter_presence_score =
            inter_sf * self.inter_presence_score + (1.0 - inter_sf) * inter_max;

        (intra_index, inter_index)
    }

    /// Decides presence and distance from the output scores.
    ///
    /// `indexes` holds the point indexes of the largest intra and inter scores.
    fn decide(
        &self,
        (intra_index, inter_index): (usize, usize),
        intra: Vec<f32>,
        inter: Vec<f32>,
    ) -> PresenceResult {
        let config = &self.config;
        let index = if config.intra_enable
            && self.intra_presence_score > config.intra_detection_threshold
        {
            Some(intra_index)
        } else if config.inter_enable
            && self.inter_presence_score > config.inter_detection_threshold
        {
            Some(inter_index)
        } else {
            None
        };

        PresenceResult {
            intra_presence_score: self.intra_presence_score,
            intra,
            inter_presence_score: self.inter_presence_score,
            inter,
            presence_detected: index.is_some(),
            presence_distance_m: index
                .and_then(|i| self.distances_m.get(i).copied())
                .unwrap_or(0.0),
        }
    }
}

/// Returns the smoothing factors for a config and frame rate.
fn factors(config: &PresenceConfig, fs: f32) -> Factors {
    Factors {
        noise: tc_to_sf(NOISE_TIME_CONST_S, fs),
        fast: cutoff_to_sf(config.inter_frame_fast_cutoff_hz, fs),
        slow: cutoff_to_sf(config.inter_frame_slow_cutoff_hz, fs),
        inter_dev: tc_to_sf(config.inter_frame_deviation_time_const_s, fs),
        intra: tc_to_sf(config.intra_frame_time_const_s, fs),
        intra_output: tc_to_sf(config.intra_output_time_const_s, fs),
        inter_output: tc_to_sf(config.inter_output_time_const_s, fs),
    }
}

/// Converts a cutoff frequency to the smoothing factor of a first-order low-pass filter.
fn cutoff_to_sf(fc: f32, fs: f32) -> f32 {
    if fc > 0.5 * fs {
        return 0.0;
    }

    let cos_w = (2.0 * PI * (fc / fs)).cos();
    2.0 - cos_w - (cos_w * cos_w - 4.0 * cos_w + 3.0).sqrt()
}

/// Converts a time constant to a smoothing factor: `exp(-1 / (tc * fs))`.
fn tc_to_sf(tc: f32, fs: f32) -> f32 {
    if tc <= 0.0 {
        return 0.0;
    }

    (-1.0 / (tc * fs)).exp()
}

/// Splits a frame into one column (all sweeps) per distance point.
fn columns(frame: &Frame<'_>) -> Vec<Vec<Complex32>> {
    (0..frame.sweep_len())
        .map(|point| {
            frame
                .sweeps()
                .map(|sweep| Complex32::new(f32::from(sweep[point].re), f32::from(sweep[point].im)))
                .collect()
        })
        .collect()
}

/// Returns the mean of complex values.
#[expect(
    clippy::cast_precision_loss,
    reason = "sweep count is at most 4095, which is exact in f32"
)]
fn mean(values: &[Complex32]) -> Complex32 {
    values.iter().sum::<Complex32>() / values.len().max(1) as f32
}

/// Returns `mean(|x - mean(x)|) * sqrt(n / (n - 1))`. Needs 2 or more values.
#[expect(
    clippy::cast_precision_loss,
    reason = "sweep count is at most 4095, which is exact in f32"
)]
fn abs_dev_ddof1(values: &[Complex32]) -> f32 {
    let n = values.len() as f32;
    let m = mean(values);
    let mean_abs = values.iter().map(|z| (z - m).norm()).sum::<f32>() / n;

    mean_abs * (n / (n - 1.0)).sqrt()
}

/// Returns the mean magnitude of the 3rd order difference of the values.
#[expect(
    clippy::cast_precision_loss,
    reason = "sweep count is at most 4095, which is exact in f32"
)]
fn third_difference_abs_mean(values: &[Complex32]) -> f32 {
    let diffs: Vec<f32> = values
        .windows(NOISE_DIFF_ORDER + 1)
        .map(|w| (w[3] - w[2] * 3.0 + w[1] * 3.0 - w[0]).norm())
        .collect();

    diffs.iter().sum::<f32>() / diffs.len().max(1) as f32
}

/// Returns `values / noise * gain` per point, and 0 where the noise is 1 or less.
fn normalize(values: &[f32], noise: &[f32], gain: f32) -> Vec<f32> {
    values
        .iter()
        .zip(noise)
        .map(|(&v, &n)| if n > 1.0 { v / n * gain } else { 0.0 })
        .collect()
}

/// Returns the index and value of the first largest value, or `(0, 0.0)` if empty.
fn argmax(values: &[f32]) -> (usize, f32) {
    let mut best = (0, values.first().copied().unwrap_or(0.0));

    for (index, &value) in values.iter().enumerate().skip(1) {
        if value > best.1 {
            best = (index, value);
        }
    }

    best
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn smoothing_factors_match_python() {
        // Values from the Python tool for fs = 10 Hz.
        assert!((tc_to_sf(0.5, 10.0) - (-0.2_f32).exp()).abs() < 1e-6);
        assert_eq!(cutoff_to_sf(20.0, 10.0), 0.0);
        let sf = cutoff_to_sf(0.2, 10.0);
        assert!((sf - 0.882_057).abs() < 1e-5, "sf was {sf}");
    }

    #[test]
    fn noise_norm_factor() {
        assert!((NOISE_NORM_FACTOR - 20.0_f32.sqrt()).abs() < 1e-6);
    }

    #[test]
    fn rejects_short_frames() {
        let data = vec![a121::Iq::default(); 3 * 2];
        let frame = Frame::new(&data, 2).unwrap();
        let mut presence = Presence::new(PresenceConfig::default(), 10.0, vec![0.1, 0.2]).unwrap();
        assert_eq!(presence.process(&frame), Err(PresenceError::TooFewSweeps));
    }
}
