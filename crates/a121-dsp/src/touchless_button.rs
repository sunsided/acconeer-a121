//! Touchless button: detects a hand close to the sensor from the deviation of each sweep
//! against a background.
//!
//! Port of `acconeer.exptool.a121.algo.touchless_button` (Clear BSD, Copyright Acconeer
//! AB).
//!
//! The processor keeps the frames without a detection as the background, rotated so that
//! the mean of each point is real. For each sweep and point, the score is the distance of
//! the amplitude and the phase from the background mean, in background standard
//! deviations. A range has a detection when at least 2 sweeps of a point are above the
//! threshold for `patience` frames, and loses it after `patience` frames below. A new
//! background starts after the calibration interval without a background update.
//!
//! ```mermaid
//! flowchart LR
//!     Frame --> Db[double-buffering filter]
//!     Db --> Score[score against background]
//!     Score --> Sig{2 sweeps of a point above threshold?}
//!     Sig -- yes --> Count[count significant frames]
//!     Sig -- no --> Bg[previous frame into background]
//!     Count --> Det[detection with patience]
//!     Bg --> Det
//! ```

use core::fmt;

use a121::{Frame, IdleState, Iq, Profile, SensorConfig, SubsweepConfig};
use num_complex::Complex64;

use crate::algo::{count_to_f64, double_buffering_frame_filter, set_subsweeps, trunc_to_i64};
use crate::prelude::*;

/// Factor from the sensitivity to the threshold: `threshold = 10 / sensitivity`.
const THRESHOLD_FACTOR: f64 = 10.0;

/// The ranges that the processor measures.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum MeasurementType {
    /// Close range with one subsweep and the close range parameters.
    #[default]
    CloseRange,
    /// Far range with one subsweep and the far range parameters.
    FarRange,
    /// Close range in the first subsweep, far range in the second.
    CloseAndFarRange,
}

impl MeasurementType {
    /// Returns the sensor config of the Acconeer preset for this measurement type.
    ///
    /// All presets measure 16 sweeps per frame at 320 Hz in continuous sweep mode with
    /// double buffering, 3 points from the sensor on.
    #[must_use]
    pub fn sensor_config(self) -> SensorConfig {
        let mut config = SensorConfig {
            sweeps_per_frame: 16,
            sweep_rate: Some(320.0),
            continuous_sweep_mode: true,
            double_buffering: true,
            inter_frame_idle_state: IdleState::Ready,
            inter_sweep_idle_state: IdleState::Ready,
            ..SensorConfig::default()
        };
        let subsweeps: &[SubsweepConfig] = match self {
            Self::CloseRange => &[close_subsweep()],
            Self::FarRange => &[far_subsweep()],
            Self::CloseAndFarRange => &[close_subsweep(), far_subsweep()],
        };

        set_subsweeps(&mut config, subsweeps);

        config
    }
}

/// Returns the close range subsweep of the presets: profile 1, step 6, HWAAS 40.
fn close_subsweep() -> SubsweepConfig {
    SubsweepConfig {
        start_point: 0,
        num_points: 3,
        step_length: 6,
        profile: Profile::Profile1,
        hwaas: 40,
        receiver_gain: 0,
        ..SubsweepConfig::default()
    }
}

/// Returns the far range subsweep of the presets: profile 3, step 24, HWAAS 60.
fn far_subsweep() -> SubsweepConfig {
    SubsweepConfig {
        start_point: 0,
        num_points: 3,
        step_length: 24,
        profile: Profile::Profile3,
        hwaas: 60,
        receiver_gain: 5,
        ..SubsweepConfig::default()
    }
}

/// Configuration of the touchless button processor.
///
/// The defaults are the defaults of the Acconeer processor.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ProcessorConfig {
    /// The ranges to measure. Sets the number of subsweeps: 1, or 2 for both ranges.
    pub measurement_type: MeasurementType,
    /// Sensitivity of the close range. A higher sensitivity lowers the threshold. Must be
    /// positive.
    pub sensitivity_close: f64,
    /// Sensitivity of the far range. A higher sensitivity lowers the threshold. Must be
    /// positive.
    pub sensitivity_far: f64,
    /// Frames in a row above the threshold for a close range detection, and frames in a
    /// row below the threshold to end it.
    pub patience_close: u32,
    /// Frames in a row above the threshold for a far range detection, and frames in a
    /// row below the threshold to end it.
    pub patience_far: u32,
    /// Length of the background, in seconds. Must hold at least one frame.
    pub calibration_duration_s: f64,
    /// Time without a background update after which a new background starts, in
    /// seconds. Use a value longer than the longest detection.
    pub calibration_interval_s: f64,
}

impl Default for ProcessorConfig {
    fn default() -> Self {
        Self {
            measurement_type: MeasurementType::CloseRange,
            sensitivity_close: 1.9,
            sensitivity_far: 2.0,
            patience_close: 2,
            patience_far: 2,
            calibration_duration_s: 0.6,
            calibration_interval_s: 20.0,
        }
    }
}

/// An error of the touchless button processor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TouchlessButtonError {
    /// The sweep rate is not set, not positive or not finite.
    SweepRate,
    /// The number of subsweeps does not fit the measurement type: 1 for one range, 2 for
    /// both.
    Subsweeps,
    /// The calibration duration is not finite, or holds fewer sweeps than a frame. A
    /// frame needs 1 sweep or more.
    CalibrationDuration,
    /// A sensitivity is not positive and finite.
    Sensitivity,
    /// The frame has another number of sweeps or points than the config.
    FrameLayout,
}

impl fmt::Display for TouchlessButtonError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::SweepRate => "sweep rate must be set, positive and finite",
            Self::Subsweeps => "close and far range needs 2 subsweeps, one range needs 1",
            Self::CalibrationDuration => "calibration duration must hold at least one frame",
            Self::Sensitivity => "sensitivities must be positive and finite",
            Self::FrameLayout => "frame has another number of sweeps or points",
        })
    }
}

impl core::error::Error for TouchlessButtonError {}

/// Output of one range.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct RangeResult {
    /// The range detects a hand.
    pub detection: bool,
    /// Score threshold: 10 divided by the sensitivity of the range.
    pub threshold: f64,
    /// Score per sweep and point of the range, sweep-major (sweeps × `points`). 0 while
    /// the background is incomplete.
    pub score: Vec<f64>,
    /// Number of points of the range: the columns of `score`.
    pub points: usize,
}

/// Output of one frame.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ProcessorResult {
    /// Close range result. `None` if the measurement type has no close range.
    pub close: Option<RangeResult>,
    /// Far range result. `None` if the measurement type has no far range.
    pub far: Option<RangeResult>,
}

/// Index of the close range in the counters.
const CLOSE: usize = 0;

/// Index of the far range in the counters.
const FAR: usize = 1;

/// The touchless button processor. Feed it every frame in order.
#[derive(Debug, Clone)]
pub struct Processor {
    /// Configuration.
    config: ProcessorConfig,
    /// Applies the double-buffering frame filter.
    double_buffering: bool,
    /// Sweeps per frame.
    sweeps_per_frame: usize,
    /// Points per sweep, all subsweeps.
    sweep_len: usize,
    /// Points of the close range with both ranges: the first subsweep.
    close_points: usize,
    /// Threshold per point.
    thresholds: Vec<f64>,
    /// Frames without a background update after which a new background starts.
    cal_interval_frames: i64,
    /// Number of sweeps in the background. At least the sweeps per frame.
    background_sweeps: usize,
    /// Background sweeps, sweep-major. NaN until the background is complete.
    background: Vec<Complex64>,
    /// Previous frame without a detection. It goes into the background when the next
    /// frame also has no detection.
    guard: Option<Vec<Complex64>>,
    /// Frames since the last background update.
    frames_since_last_cal: i64,
    /// Detection of the close and the far range.
    detection: [bool; 2],
    /// Frames in a row with a significant point, per range.
    sig_count: [u32; 2],
    /// Frames in a row without a significant point, per range.
    nonsig_count: [u32; 2],
}

impl Processor {
    /// Creates a processor for a sensor config.
    ///
    /// # Errors
    ///
    /// Returns [`TouchlessButtonError::SweepRate`] without a valid sweep rate,
    /// [`TouchlessButtonError::Subsweeps`] if the subsweeps do not fit the measurement
    /// type, [`TouchlessButtonError::Sensitivity`] for a sensitivity that is not
    /// positive, and [`TouchlessButtonError::CalibrationDuration`] if the background is
    /// shorter than a frame.
    pub fn new(
        sensor_config: &SensorConfig,
        config: ProcessorConfig,
    ) -> Result<Self, TouchlessButtonError> {
        let num_subsweeps = sensor_config.subsweeps.len();
        let expected = match config.measurement_type {
            MeasurementType::CloseAndFarRange => 2,
            MeasurementType::CloseRange | MeasurementType::FarRange => 1,
        };

        if num_subsweeps != expected {
            return Err(TouchlessButtonError::Subsweeps);
        }

        let sweep_rate = sensor_config
            .sweep_rate
            .map(f64::from)
            .filter(|rate| rate.is_finite() && *rate > 0.0)
            .ok_or(TouchlessButtonError::SweepRate)?;
        let spf = f64::from(sensor_config.sweeps_per_frame);
        let background_sweeps = background_sweeps(
            config.calibration_duration_s,
            sweep_rate,
            sensor_config.sweeps_per_frame,
        )?;

        let sensitivities_ok = [config.sensitivity_close, config.sensitivity_far]
            .iter()
            .all(|s| s.is_finite() && *s > 0.0);

        if !sensitivities_ok {
            return Err(TouchlessButtonError::Sensitivity);
        }

        let points: Vec<usize> = sensor_config
            .subsweeps
            .iter()
            .map(|s| usize::from(s.num_points))
            .collect();
        let sweep_len = points.iter().sum();

        Ok(Self {
            double_buffering: sensor_config.double_buffering,
            sweeps_per_frame: usize::from(sensor_config.sweeps_per_frame),
            sweep_len,
            close_points: points[0],
            thresholds: thresholds(&config, &points),
            cal_interval_frames: trunc_to_i64(config.calibration_interval_s * sweep_rate / spf),
            background_sweeps,
            background: nan_sweeps(background_sweeps * sweep_len),
            guard: None,
            frames_since_last_cal: 0,
            detection: [false; 2],
            sig_count: [0; 2],
            nonsig_count: [
                config.patience_close.saturating_add(1),
                config.patience_far.saturating_add(1),
            ],
            config,
        })
    }

    /// Processes one frame.
    ///
    /// # Errors
    ///
    /// Returns [`TouchlessButtonError::FrameLayout`] if the frame has another number of
    /// sweeps or points than the config.
    pub fn process(&mut self, frame: &Frame<'_>) -> Result<ProcessorResult, TouchlessButtonError> {
        if frame.num_sweeps() != self.sweeps_per_frame || frame.sweep_len() != self.sweep_len {
            return Err(TouchlessButtonError::FrameLayout);
        }

        let frame = self.filtered(frame);
        let score = self.score(&frame);
        let significant = self.significant_points(&score);

        match self.config.measurement_type {
            MeasurementType::CloseRange => self.update_single(CLOSE, significant.any(), frame),
            MeasurementType::FarRange => self.update_single(FAR, significant.any(), frame),
            MeasurementType::CloseAndFarRange => self.update_both(significant, frame),
        }

        Ok(self.result(score))
    }

    /// Returns the frame as complex values, after the double-buffering filter if the
    /// config uses double buffering.
    fn filtered(&self, frame: &Frame<'_>) -> Vec<Complex64> {
        let filtered = self
            .double_buffering
            .then(|| double_buffering_frame_filter(frame))
            .flatten();
        let data = filtered.as_deref().unwrap_or(frame.data());

        data.iter().copied().map(to_complex).collect()
    }

    /// Returns the score per sweep and point, and starts a new background after the
    /// calibration interval.
    ///
    /// The score is 0 while the background is incomplete.
    fn score(&mut self, frame: &[Complex64]) -> Vec<f64> {
        if self.frames_since_last_cal > self.cal_interval_frames {
            self.reset_background();
        } else if !self.background.iter().any(|z| z.is_nan()) {
            return self.deviation(frame);
        }

        vec![0.0; frame.len()]
    }

    /// Returns the distance of each sample from the background, in background standard
    /// deviations of amplitude and phase.
    fn deviation(&self, frame: &[Complex64]) -> Vec<f64> {
        let mut score = vec![0.0; frame.len()];

        for point in 0..self.sweep_len {
            let stats = BackgroundStats::new(&self.background, self.sweep_len, point);

            for (sweep, value) in frame.iter().skip(point).step_by(self.sweep_len).enumerate() {
                score[sweep * self.sweep_len + point] = stats.score(*value);
            }
        }

        score
    }

    /// Returns which ranges have a point with 2 or more sweeps above the threshold.
    fn significant_points(&self, score: &[f64]) -> Significant {
        let mut significant = Significant::default();

        for (point, threshold) in self.thresholds.iter().enumerate() {
            let count = score
                .iter()
                .skip(point)
                .step_by(self.sweep_len)
                .filter(|&&s| s > *threshold)
                .count();

            if count > 1 {
                if point < self.close_points {
                    significant.close = true;
                } else {
                    significant.far = true;
                }
            }
        }

        significant
    }

    /// Updates the counters and the detection of one range.
    fn update_single(&mut self, range: usize, significant: bool, frame: Vec<Complex64>) {
        if significant {
            self.count_significant(range);
            self.skip_background();
        } else {
            self.count_quiet(range);
            self.store_background(frame);
        }

        self.detection[range] = self.detection(range);
    }

    /// Updates the counters and the detections of both ranges.
    fn update_both(&mut self, significant: Significant, frame: Vec<Complex64>) {
        for (range, sig) in [(CLOSE, significant.close), (FAR, significant.far)] {
            if sig {
                self.count_significant(range);
            } else {
                self.count_quiet(range);
            }
        }

        if significant.any() {
            self.skip_background();
        } else {
            self.store_background(frame);
        }

        self.detection = [self.detection(CLOSE), self.detection(FAR)];
    }

    /// Counts a frame with a significant point.
    fn count_significant(&mut self, range: usize) {
        self.sig_count[range] = self.sig_count[range].saturating_add(1);
        self.nonsig_count[range] = 0;
    }

    /// Counts a frame without a significant point.
    fn count_quiet(&mut self, range: usize) {
        self.sig_count[range] = 0;
        self.nonsig_count[range] = self.nonsig_count[range].saturating_add(1);
    }

    /// Drops the waiting frame: a frame next to a detection does not go into the
    /// background.
    fn skip_background(&mut self) {
        self.guard = None;
        self.frames_since_last_cal = self.frames_since_last_cal.saturating_add(1);
    }

    /// Moves the waiting frame into the background, and lets `frame` wait.
    fn store_background(&mut self, frame: Vec<Complex64>) {
        if let Some(guard) = self.guard.take() {
            // The background holds at least one frame, checked in `new`.
            self.background.drain(..guard.len());
            self.background.extend(guard);
            self.frames_since_last_cal = 0;
        }

        self.guard = Some(frame);
    }

    /// Starts a new, empty background.
    fn reset_background(&mut self) {
        self.background = nan_sweeps(self.background_sweeps * self.sweep_len);
        self.guard = None;
        self.frames_since_last_cal = 0;
    }

    /// Returns the new detection of a range from its counters.
    fn detection(&self, range: usize) -> bool {
        let patience = match range {
            CLOSE => self.config.patience_close,
            _ => self.config.patience_far,
        };
        let current = self.detection[range];
        let new_detection = !current && self.sig_count[range] >= patience;
        let keep_detection = current && self.nonsig_count[range] <= patience;

        new_detection || keep_detection
    }

    /// Builds the result of the measured ranges.
    fn result(&self, score: Vec<f64>) -> ProcessorResult {
        let close = |score, points| RangeResult {
            detection: self.detection[CLOSE],
            threshold: THRESHOLD_FACTOR / self.config.sensitivity_close,
            score,
            points,
        };
        let far = |score, points| RangeResult {
            detection: self.detection[FAR],
            threshold: THRESHOLD_FACTOR / self.config.sensitivity_far,
            score,
            points,
        };

        match self.config.measurement_type {
            MeasurementType::CloseRange => ProcessorResult {
                close: Some(close(score, self.sweep_len)),
                far: None,
            },
            MeasurementType::FarRange => ProcessorResult {
                close: None,
                far: Some(far(score, self.sweep_len)),
            },
            MeasurementType::CloseAndFarRange => {
                let (close_score, far_score) =
                    split_columns(&score, self.sweep_len, self.close_points);
                ProcessorResult {
                    close: Some(close(close_score, self.close_points)),
                    far: Some(far(far_score, self.sweep_len - self.close_points)),
                }
            }
        }
    }
}

/// Returns the number of sweeps in the background: `calibration_duration_s` of sweeps,
/// truncated, as the Python tool does.
///
/// # Errors
///
/// Returns [`TouchlessButtonError::CalibrationDuration`] if the duration is not finite,
/// the frame has no sweeps, or the background holds fewer sweeps than a frame. Then the
/// background could not take a frame.
fn background_sweeps(
    calibration_duration_s: f64,
    sweep_rate: f64,
    sweeps_per_frame: u16,
) -> Result<usize, TouchlessButtonError> {
    let sweeps = calibration_duration_s * sweep_rate;

    if !sweeps.is_finite() {
        return Err(TouchlessButtonError::CalibrationDuration);
    }

    usize::try_from(trunc_to_i64(sweeps))
        .ok()
        .filter(|&n| sweeps_per_frame > 0 && n >= usize::from(sweeps_per_frame))
        .ok_or(TouchlessButtonError::CalibrationDuration)
}

/// Ranges with a significant point in a frame.
#[derive(Debug, Clone, Copy, Default)]
struct Significant {
    /// The close range, or the only range, has a significant point.
    close: bool,
    /// The far range of both ranges has a significant point.
    far: bool,
}

impl Significant {
    /// Returns `true` if a range has a significant point.
    fn any(self) -> bool {
        self.close || self.far
    }
}

/// Amplitude and phase statistics of the background of one point, rotated so that the
/// mean is real.
///
/// A background mean of exactly 0 gives a NaN rotation, and a standard deviation of 0
/// gives an infinite or NaN score. The Python tool does the same: a NaN score is never
/// above the threshold, so the point cannot detect. Real IQ data with noise does not
/// get there.
#[derive(Debug, Clone, Copy)]
struct BackgroundStats {
    /// Unit phasor that rotates the background mean onto the real axis.
    rotation: Complex64,
    /// Mean amplitude.
    amplitude_mean: f64,
    /// Standard deviation of the amplitude.
    amplitude_std: f64,
    /// Mean phase, in radians.
    phase_mean: f64,
    /// Standard deviation of the phase, in radians.
    phase_std: f64,
}

impl BackgroundStats {
    /// Computes the statistics of one point of a complete background.
    fn new(background: &[Complex64], sweep_len: usize, point: usize) -> Self {
        let column: Vec<Complex64> = background
            .iter()
            .skip(point)
            .step_by(sweep_len)
            .copied()
            .collect();
        let n = count_to_f64(column.len());
        let mean = column.iter().fold(Complex64::default(), |acc, z| acc + z) / n;
        let rotation = mean.conj() / mean.norm();
        let rotated: Vec<Complex64> = column.iter().map(|z| z * rotation).collect();
        let amplitudes: Vec<f64> = rotated.iter().map(|z| z.norm()).collect();
        let phases: Vec<f64> = rotated.iter().map(|z| z.arg()).collect();
        let (amplitude_mean, amplitude_std) = mean_std(&amplitudes);
        let (phase_mean, phase_std) = mean_std(&phases);

        Self {
            rotation,
            amplitude_mean,
            amplitude_std,
            phase_mean,
            phase_std,
        }
    }

    /// Returns the score of one sample: the hypotenuse of the normalized amplitude and
    /// phase deviations.
    fn score(&self, value: Complex64) -> f64 {
        let rotated = value * self.rotation;

        ((rotated.norm() - self.amplitude_mean) / self.amplitude_std)
            .hypot((rotated.arg() - self.phase_mean) / self.phase_std)
    }
}

/// Returns the mean and the population standard deviation, as `numpy.mean` and
/// `numpy.std`. The values are not empty.
fn mean_std(values: &[f64]) -> (f64, f64) {
    let n = count_to_f64(values.len());
    let mean = values.iter().sum::<f64>() / n;
    let variance = values.iter().map(|v| (v - mean) * (v - mean)).sum::<f64>() / n;

    (mean, variance.sqrt())
}

/// Returns the threshold of each point: 10 divided by the sensitivity of its range.
fn thresholds(config: &ProcessorConfig, points: &[usize]) -> Vec<f64> {
    let close = THRESHOLD_FACTOR / config.sensitivity_close;
    let far = THRESHOLD_FACTOR / config.sensitivity_far;
    let per_subsweep: &[f64] = match config.measurement_type {
        MeasurementType::CloseRange => &[close],
        MeasurementType::FarRange => &[far],
        MeasurementType::CloseAndFarRange => &[close, far],
    };

    per_subsweep
        .iter()
        .zip(points)
        .flat_map(|(&threshold, &n)| core::iter::repeat_n(threshold, n))
        .collect()
}

/// Splits sweep-major values into the first `left` columns and the other columns.
fn split_columns(values: &[f64], sweep_len: usize, left: usize) -> (Vec<f64>, Vec<f64>) {
    let mut first = Vec::new();
    let mut second = Vec::new();

    for sweep in values.chunks(sweep_len) {
        let (a, b) = sweep.split_at(left.min(sweep.len()));
        first.extend_from_slice(a);
        second.extend_from_slice(b);
    }

    (first, second)
}

/// Returns `n` unknown samples: NaN in both parts, as `numpy.full(n, nan, complex)`.
fn nan_sweeps(n: usize) -> Vec<Complex64> {
    vec![Complex64::new(f64::NAN, f64::NAN); n]
}

/// Converts an IQ point to `Complex64`.
fn to_complex(iq: Iq) -> Complex64 {
    Complex64::new(f64::from(iq.re), f64::from(iq.im))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn presets_are_valid() {
        for kind in [
            MeasurementType::CloseRange,
            MeasurementType::FarRange,
            MeasurementType::CloseAndFarRange,
        ] {
            let sensor = kind.sensor_config();
            assert_eq!(sensor.validate(), Ok(()));
            let config = ProcessorConfig {
                measurement_type: kind,
                ..ProcessorConfig::default()
            };
            assert!(Processor::new(&sensor, config).is_ok());
        }
    }

    #[test]
    fn rejects_a_background_shorter_than_a_frame() {
        let sensor = MeasurementType::CloseRange.sensor_config();

        for duration in [0.001, 0.04, f64::NAN, f64::INFINITY] {
            let config = ProcessorConfig {
                calibration_duration_s: duration,
                ..ProcessorConfig::default()
            };
            assert_eq!(
                Processor::new(&sensor, config).err(),
                Some(TouchlessButtonError::CalibrationDuration),
                "duration {duration}"
            );
        }

        let mut no_sweeps = sensor.clone();
        no_sweeps.sweeps_per_frame = 0;
        assert_eq!(
            Processor::new(&no_sweeps, ProcessorConfig::default()).err(),
            Some(TouchlessButtonError::CalibrationDuration)
        );
    }

    #[test]
    fn rejects_wrong_subsweep_count() {
        let sensor = MeasurementType::CloseRange.sensor_config();
        let config = ProcessorConfig {
            measurement_type: MeasurementType::CloseAndFarRange,
            ..ProcessorConfig::default()
        };
        assert_eq!(
            Processor::new(&sensor, config).err(),
            Some(TouchlessButtonError::Subsweeps)
        );
    }
}
