//! Tank level: liquid level of a tank from the distance detector.
//!
//! Port of `acconeer.exptool.a121.algo.tank_level` (Clear BSD, Copyright Acconeer AB).
//!
//! The application runs the [distance detector](crate::distance) over the tank range
//! with a small margin. The [`Processor`] turns the closest or strongest distance of each
//! frame into a level, takes the median over `median_filter_length` frames and the mean
//! of `num_medians_to_average` medians. It reports a level only after each mean.
//!
//! With level tracking, [`App`] measures only a part of the range around the last level
//! to save power, and goes back to the full range when it loses the level. The app does
//! not talk to a sensor: each result says which detector config to run next.
//!
//! ```mermaid
//! stateDiagram-v2
//!     [*] --> FullRange
//!     FullRange --> PartialRange: level in range, tracking on
//!     PartialRange --> PartialRange: level in range (new window)
//!     PartialRange --> FullRange: no level, overflow or out of range
//! ```

use core::fmt;

use crate::algo::{PeakSortingMethod, ReflectorShape, envelope_fwhm_m};
use crate::distance::{self, DetectorResult, DistanceError, ThresholdMethod};
use crate::prelude::*;

/// Smallest start of the tank range, in meters, for the overflow check.
const CLOSE_RANGE_START_M: f64 = 0.07;

/// Smallest partial range, in envelope widths of the highest profile.
const PARTIAL_RANGE_FWHM_FACTOR: f64 = 2.0;

/// Margin before the tank range that the detector also measures, in meters.
const START_MARGIN_M: f64 = 0.015;

/// Factor of the tank range end that the detector measures to.
const END_FACTOR: f64 = 1.05;

/// An error of the tank level application.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TankLevelError {
    /// The range start is not before the range end, before 0.015 m, or the end is after
    /// 23 m.
    Range,
    /// Level tracking needs a partial range wider than twice the envelope width of the
    /// highest profile and narrower than the tank range, the CFAR or a fixed threshold,
    /// and no close range leakage cancellation.
    LevelTracking,
    /// The median filter length or the number of medians to average is 0.
    FilterLength,
    /// The distance detector rejects the config.
    Distance(DistanceError),
}

impl fmt::Display for TankLevelError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Range => f.write_str(
                "range start must be before range end, start at least 0.015 m, end at most 23 m",
            ),
            Self::LevelTracking => f.write_str(
                "level tracking needs a valid partial range, no recorded threshold \
                 and no close range leakage cancellation",
            ),
            Self::FilterLength => f.write_str("filter lengths must be 1 or more"),
            Self::Distance(error) => write!(f, "distance detector: {error}"),
        }
    }
}

impl core::error::Error for TankLevelError {}

impl From<DistanceError> for TankLevelError {
    fn from(error: DistanceError) -> Self {
        Self::Distance(error)
    }
}

/// Configuration of the tank level application.
///
/// The defaults are the defaults of the Acconeer tank level reference application.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct AppConfig {
    /// Distance from the sensor to the top of the tank (full), in meters. Must be 0.015 m
    /// or more: the detector starts 1.5 cm before it.
    pub start_m: f64,
    /// Distance from the sensor to the bottom of the tank (empty), in meters.
    pub end_m: f64,
    /// Upper limit of the step length, in base points. `None` lets the profile decide.
    pub max_step_length: Option<u16>,
    /// Highest profile of the distance detector.
    pub max_profile: a121::Profile,
    /// Measures closer than about 10 cm by subtracting the calibrated direct leakage.
    pub close_range_leakage_cancellation: bool,
    /// Measures only a partial range around the last level to save power.
    pub level_tracking_active: bool,
    /// Smallest width of the partial range, in meters.
    pub partial_tracking_range_m: f64,
    /// Signal quality of the distance detector, in dB.
    pub signal_quality: f64,
    /// Threshold method of the distance detector.
    pub threshold_method: ThresholdMethod,
    /// Order of the detected distances. The first distance is the level.
    pub peak_sorting_method: PeakSortingMethod,
    /// Reflector shape for the strength and the HWAAS.
    pub reflector_shape: ReflectorShape,
    /// Number of frames of the recorded threshold calibration.
    pub num_frames_in_recorded_threshold: u16,
    /// Amplitude of the fixed amplitude threshold.
    pub fixed_threshold_value: f64,
    /// Strength in dB of the fixed strength threshold.
    pub fixed_strength_threshold_value: f64,
    /// Sensitivity of the threshold, 0 to 1.
    pub threshold_sensitivity: f64,
    /// Update rate of the application, in hertz. The Python application pauses the
    /// sensor between updates; this port leaves the timing to the caller. The detector
    /// always measures as fast as possible.
    pub update_rate: Option<f32>,
    /// Number of frames in the median filter of the level. Must be 1 or more.
    pub median_filter_length: usize,
    /// Number of medians in the mean of the level. Must be 1 or more.
    pub num_medians_to_average: usize,
}

impl Default for AppConfig {
    fn default() -> Self {
        Self {
            start_m: 0.03,
            end_m: 0.5,
            max_step_length: None,
            max_profile: a121::Profile::Profile5,
            close_range_leakage_cancellation: false,
            level_tracking_active: false,
            partial_tracking_range_m: 1.0,
            signal_quality: 15.0,
            threshold_method: ThresholdMethod::Cfar,
            peak_sorting_method: PeakSortingMethod::Strongest,
            reflector_shape: ReflectorShape::Generic,
            num_frames_in_recorded_threshold: 100,
            fixed_threshold_value: 100.0,
            fixed_strength_threshold_value: 0.0,
            threshold_sensitivity: 0.5,
            update_rate: Some(50.0),
            median_filter_length: 5,
            num_medians_to_average: 1,
        }
    }
}

impl AppConfig {
    /// Returns the preset for small tanks: 3 cm to 50 cm, profile 3 at most, closest
    /// peak.
    #[must_use]
    pub fn small() -> Self {
        Self {
            median_filter_length: 3,
            num_medians_to_average: 2,
            max_step_length: Some(12),
            max_profile: a121::Profile::Profile3,
            num_frames_in_recorded_threshold: 50,
            peak_sorting_method: PeakSortingMethod::Closest,
            reflector_shape: ReflectorShape::Planar,
            threshold_sensitivity: 0.0,
            signal_quality: 3.0,
            update_rate: None,
            ..Self::default()
        }
    }

    /// Returns the preset for medium tanks: 5 cm to 6 m.
    #[must_use]
    pub fn medium() -> Self {
        Self {
            median_filter_length: 3,
            start_m: 0.05,
            end_m: 6.0,
            num_frames_in_recorded_threshold: 50,
            reflector_shape: ReflectorShape::Planar,
            fixed_strength_threshold_value: 3.0,
            threshold_sensitivity: 0.0,
            signal_quality: 19.0,
            update_rate: None,
            ..Self::default()
        }
    }

    /// Returns the preset for large tanks: 10 cm to 15 m.
    #[must_use]
    pub fn large() -> Self {
        Self {
            median_filter_length: 1,
            start_m: 0.1,
            end_m: 15.0,
            num_frames_in_recorded_threshold: 50,
            reflector_shape: ReflectorShape::Planar,
            fixed_strength_threshold_value: 5.0,
            threshold_sensitivity: 0.0,
            signal_quality: 20.0,
            update_rate: None,
            ..Self::default()
        }
    }

    /// Checks the config.
    ///
    /// # Errors
    ///
    /// Returns [`TankLevelError::Range`], [`TankLevelError::FilterLength`],
    /// [`TankLevelError::LevelTracking`], and [`TankLevelError::Distance`] if the
    /// distance detector rejects its config.
    pub fn validate(&self) -> Result<(), TankLevelError> {
        let range_ok = self.start_m.is_finite()
            && self.end_m.is_finite()
            && self.detector_start_m() >= distance::MIN_DIST_M
            && self.end_m <= distance::MAX_DIST_M
            && self.start_m < self.end_m;

        if !range_ok {
            return Err(TankLevelError::Range);
        }

        if self.median_filter_length == 0 || self.num_medians_to_average == 0 {
            return Err(TankLevelError::FilterLength);
        }

        if self.level_tracking_active && !self.level_tracking_ok() {
            return Err(TankLevelError::LevelTracking);
        }

        self.detector_config().validate()?;

        Ok(())
    }

    /// Returns `true` if the level tracking settings are valid.
    fn level_tracking_ok(&self) -> bool {
        self.threshold_method != ThresholdMethod::Recorded
            && !self.close_range_leakage_cancellation
            && self.partial_tracking_range_m > self.min_partial_range_m()
            && self.partial_tracking_range_m < self.end_m - self.start_m
    }

    /// Returns the smallest width of the partial range: twice the envelope width of the
    /// highest profile, in meters.
    fn min_partial_range_m(&self) -> f64 {
        envelope_fwhm_m(self.max_profile) * PARTIAL_RANGE_FWHM_FACTOR
    }

    /// Returns the start of the detector range, 1.5 cm before the tank start.
    fn detector_start_m(&self) -> f64 {
        self.start_m - START_MARGIN_M
    }

    /// Returns the distance detector config of the full tank range.
    ///
    /// The range starts 1.5 cm before the tank start and ends 5 % after the tank end, at
    /// most at 23 m. The detector measures as fast as possible.
    #[must_use]
    pub fn detector_config(&self) -> distance::DetectorConfig {
        self.detector_config_for(
            self.detector_start_m(),
            (self.end_m * END_FACTOR).min(distance::MAX_DIST_M),
        )
    }

    /// Returns the distance detector config of the partial range around `level_m`.
    ///
    /// The range is centered on the surface and stays within the full range.
    #[must_use]
    pub fn level_tracking_detector_config(&self, level_m: f64) -> distance::DetectorConfig {
        let full = self.detector_config();
        let distance_m = self.end_m - level_m;
        let half_width_m = self
            .partial_tracking_range_m
            .max(self.min_partial_range_m())
            / 2.0;

        self.detector_config_for(
            (distance_m - half_width_m).max(full.start_m),
            (distance_m + half_width_m).min(full.end_m),
        )
    }

    /// Returns a distance detector config with the settings of the app and a range.
    fn detector_config_for(&self, start_m: f64, end_m: f64) -> distance::DetectorConfig {
        distance::DetectorConfig {
            start_m,
            end_m,
            max_step_length: self.max_step_length,
            max_profile: self.max_profile,
            close_range_leakage_cancellation: self.close_range_leakage_cancellation,
            signal_quality: self.signal_quality,
            threshold_method: self.threshold_method,
            peak_sorting_method: self.peak_sorting_method,
            reflector_shape: self.reflector_shape,
            num_frames_in_recorded_threshold: self.num_frames_in_recorded_threshold,
            fixed_threshold_value: self.fixed_threshold_value,
            fixed_strength_threshold_value: self.fixed_strength_threshold_value,
            threshold_sensitivity: self.threshold_sensitivity,
            update_rate: None,
        }
    }

    /// Returns the processor config of the app.
    #[must_use]
    pub fn processor_config(&self) -> ProcessorConfig {
        ProcessorConfig {
            median_filter_length: self.median_filter_length,
            num_medians_to_average: self.num_medians_to_average,
            tank_range_start_m: self.start_m,
            tank_range_end_m: self.end_m,
        }
    }
}

/// Configuration of the tank level processor.
///
/// The defaults are the defaults of the Acconeer processor.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ProcessorConfig {
    /// Number of frames in the median filter of the level. Must be 1 or more.
    pub median_filter_length: usize,
    /// Number of medians in the mean of the level. Must be 1 or more.
    pub num_medians_to_average: usize,
    /// Distance from the sensor to the top of the tank, in meters.
    pub tank_range_start_m: f64,
    /// Distance from the sensor to the bottom of the tank, in meters. After the start.
    pub tank_range_end_m: f64,
}

impl Default for ProcessorConfig {
    fn default() -> Self {
        Self {
            median_filter_length: 5,
            num_medians_to_average: 5,
            tank_range_start_m: 0.03,
            tank_range_end_m: 0.5,
        }
    }
}

/// Where the level is relative to the tank range.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum LevelStatus {
    /// The level is in the tank range.
    InRange,
    /// The detector finds no surface.
    NoDetection,
    /// The level is above the tank range, or the surface is close to the sensor.
    Overflow,
    /// The level is below the tank bottom.
    OutOfRange,
}

/// Output of the processor for one frame.
///
/// All fields are `None` between two means.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ProcessorResult {
    /// The mean has a level, also one out of range.
    pub peak_detected: Option<bool>,
    /// Where the level is.
    pub peak_status: Option<LevelStatus>,
    /// Level above the tank bottom, in meters. `None` without a level and for an
    /// overflow or a level out of range (the Python tool gives NaN).
    pub filtered_level: Option<f64>,
}

/// The tank level processor. Feed it the distance detector result of every frame.
#[derive(Debug, Clone)]
pub struct Processor {
    /// Configuration.
    config: ProcessorConfig,
    /// Frames since the last median.
    median_counter: usize,
    /// Medians since the last mean.
    mean_counter: usize,
    /// Level of the last frames, NaN without a distance. Always `median_filter_length`
    /// values.
    level_history: Vec<f64>,
    /// The last medians, NaN where unknown. Always `num_medians_to_average` values.
    median_vector: Vec<f64>,
    /// Near edge status per frame since the last median.
    near_edge_status: Vec<bool>,
    /// Per median: most frames had the near edge status.
    peak_status: Vec<bool>,
}

impl Processor {
    /// Creates a processor.
    ///
    /// # Errors
    ///
    /// Returns [`TankLevelError::Range`] if the tank start is not before the end, and
    /// [`TankLevelError::FilterLength`] for a length of 0.
    pub fn new(config: ProcessorConfig) -> Result<Self, TankLevelError> {
        if config.tank_range_start_m >= config.tank_range_end_m
            || !config.tank_range_start_m.is_finite()
            || !config.tank_range_end_m.is_finite()
        {
            return Err(TankLevelError::Range);
        }

        if config.median_filter_length == 0 || config.num_medians_to_average == 0 {
            return Err(TankLevelError::FilterLength);
        }

        Ok(Self {
            median_counter: 0,
            mean_counter: 0,
            level_history: vec![f64::NAN; config.median_filter_length],
            median_vector: vec![f64::NAN; config.num_medians_to_average],
            near_edge_status: Vec::with_capacity(config.median_filter_length),
            peak_status: Vec::with_capacity(config.num_medians_to_average),
            config,
        })
    }

    /// Processes the distance detector result of one frame.
    ///
    /// `distances` are the distances in meters in the order of the detector; the first
    /// one is the surface. `detector_start_m` is the start of the detector range.
    pub fn process(
        &mut self,
        distances: &[f64],
        near_edge_status: bool,
        detector_start_m: f64,
    ) -> ProcessorResult {
        self.update_level_history(distances, near_edge_status);

        if self.mean_counter < self.config.num_medians_to_average {
            return ProcessorResult {
                peak_detected: None,
                peak_status: None,
                filtered_level: None,
            };
        }

        self.mean_counter = 0;
        let result = self.assess(detector_start_m);
        self.peak_status.clear();

        result
    }

    /// Processes a distance detector result.
    pub fn process_result(
        &mut self,
        result: &DetectorResult,
        detector_start_m: f64,
    ) -> ProcessorResult {
        self.process(&result.distances, result.near_edge_status, detector_start_m)
    }

    /// Adds the level of a frame. After `median_filter_length` frames, adds their median
    /// and their near edge majority.
    fn update_level_history(&mut self, distances: &[f64], near_edge_status: bool) {
        self.median_counter += 1;
        let level = distances
            .first()
            .map_or(f64::NAN, |d| self.config.tank_range_end_m - d);
        self.level_history.rotate_left(1);
        *self
            .level_history
            .last_mut()
            .expect("the history holds median_filter_length values, 1 or more") = level;
        self.near_edge_status.push(near_edge_status);

        if self.median_counter < self.config.median_filter_length {
            return;
        }

        self.median_counter = 0;
        self.median_vector.rotate_left(1);
        *self
            .median_vector
            .last_mut()
            .expect("the vector holds num_medians_to_average values, 1 or more") =
            median(&self.level_history);
        self.peak_status.push(majority(&self.near_edge_status));
        self.near_edge_status.clear();
        self.mean_counter += 1;
    }

    /// Returns the level and its status from the mean of the medians.
    fn assess(&self, detector_start_m: f64) -> ProcessorResult {
        let level = nan_mean(&self.median_vector);
        let near_overflow = detector_start_m <= self.config.tank_range_start_m
            && majority(&self.peak_status)
            && self.config.tank_range_start_m >= CLOSE_RANGE_START_M;
        let tank_height_m = self.config.tank_range_end_m - self.config.tank_range_start_m;

        let (peak_detected, status) = match level {
            None if near_overflow => (false, LevelStatus::Overflow),
            None => (false, LevelStatus::NoDetection),
            Some(level) if level < 0.0 => (true, LevelStatus::OutOfRange),
            Some(level) if level > tank_height_m || near_overflow => (true, LevelStatus::Overflow),
            Some(_) => (true, LevelStatus::InRange),
        };
        let filtered_level =
            level.filter(|_| !matches!(status, LevelStatus::Overflow | LevelStatus::OutOfRange));

        ProcessorResult {
            peak_detected: Some(peak_detected),
            peak_status: Some(status),
            filtered_level,
        }
    }
}

/// Returns `true` if more than half of the values are `true`.
fn majority(values: &[bool]) -> bool {
    let count = values.iter().filter(|&&v| v).count();

    count * 2 > values.len()
}

/// Returns the median, as `numpy.median`: NaN if a value is NaN.
fn median(values: &[f64]) -> f64 {
    if values.iter().any(|v| v.is_nan()) {
        return f64::NAN;
    }

    let mut sorted = values.to_vec();
    sorted.sort_by(f64::total_cmp);
    let middle = sorted.len() / 2;

    if sorted.len() % 2 == 1 {
        sorted[middle]
    } else {
        f64::midpoint(sorted[middle - 1], sorted[middle])
    }
}

/// Returns the mean of the values that are not NaN, or `None` if all are NaN.
fn nan_mean(values: &[f64]) -> Option<f64> {
    let known: Vec<f64> = values.iter().copied().filter(|v| !v.is_nan()).collect();

    #[expect(
        clippy::cast_precision_loss,
        reason = "the number of medians is small, far below 2^53"
    )]
    let count = known.len() as f64;

    (!known.is_empty()).then(|| known.iter().sum::<f64>() / count)
}

/// Range mode of the level tracking.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum RangeMode {
    /// The detector measures the full tank range.
    FullRange,
    /// The detector measures a partial range around the last level.
    PartialRange,
}

/// Output of the application for one mean of the processor.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct AppResult {
    /// The mean has a level, also one out of range.
    pub peak_detected: bool,
    /// Where the level is.
    pub peak_status: LevelStatus,
    /// Level above the tank bottom, in meters. `None` without a level in range.
    pub level: Option<f64>,
    /// The distance detector config to measure from now on: calibrate a distance
    /// detector for it and send it the next frames. `None` keeps the current detector.
    pub next_detector_config: Option<distance::DetectorConfig>,
}

/// The tank level application: the processor and the level tracking state machine.
///
/// Feed it the distance detector result of every frame. Measure with
/// [`App::detector_config`] at the start, and switch the detector when a result gives a
/// new config.
#[derive(Debug, Clone)]
pub struct App {
    /// Configuration.
    config: AppConfig,
    /// Level processor. It keeps its state when the detector changes.
    processor: Processor,
    /// Current range mode.
    range_mode: RangeMode,
    /// Detector config that the caller measures with.
    detector_config: distance::DetectorConfig,
}

impl App {
    /// Creates the application in the full range mode.
    ///
    /// # Errors
    ///
    /// Returns the errors of [`AppConfig::validate`].
    pub fn new(config: AppConfig) -> Result<Self, TankLevelError> {
        config.validate()?;

        Ok(Self {
            processor: Processor::new(config.processor_config())?,
            range_mode: RangeMode::FullRange,
            detector_config: config.detector_config(),
            config,
        })
    }

    /// Returns the distance detector config to measure with.
    #[must_use]
    pub fn detector_config(&self) -> &distance::DetectorConfig {
        &self.detector_config
    }

    /// Returns the current range mode.
    #[must_use]
    pub fn range_mode(&self) -> RangeMode {
        self.range_mode
    }

    /// Processes the distance detector result of one frame.
    ///
    /// Returns `None` until the processor has a new mean: after `median_filter_length`
    /// times `num_medians_to_average` frames.
    pub fn process(&mut self, result: &DetectorResult) -> Option<AppResult> {
        let processed = self
            .processor
            .process_result(result, self.detector_config.start_m);
        let status = processed.peak_status?;
        let next = self.next_detector_config(status, processed.filtered_level);

        if let Some(config) = &next {
            self.detector_config = config.clone();
        }

        Some(AppResult {
            peak_detected: processed.peak_detected.unwrap_or(false),
            peak_status: status,
            level: processed.filtered_level,
            next_detector_config: next,
        })
    }

    /// Runs the level tracking state machine.
    ///
    /// Returns the detector config of the new range, or `None` to keep the range.
    fn next_detector_config(
        &mut self,
        status: LevelStatus,
        level: Option<f64>,
    ) -> Option<distance::DetectorConfig> {
        let tracked = level.filter(|_| status == LevelStatus::InRange);

        match (self.range_mode, tracked) {
            (RangeMode::FullRange, Some(level)) if self.config.level_tracking_active => {
                self.range_mode = RangeMode::PartialRange;
                Some(self.config.level_tracking_detector_config(level))
            }
            (RangeMode::FullRange, _) => None,
            (RangeMode::PartialRange, Some(level)) => {
                Some(self.config.level_tracking_detector_config(level))
            }
            (RangeMode::PartialRange, None) => {
                self.range_mode = RangeMode::FullRange;
                Some(self.config.detector_config())
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Returns a detector result with one distance or none.
    fn detection(distance: Option<f64>) -> DetectorResult {
        DetectorResult {
            distances: distance.into_iter().collect(),
            strengths: distance.map(|_| 0.0).into_iter().collect(),
            near_edge_status: false,
            calibration_needed: false,
            temperature: 25,
            processor_results: Vec::new(),
        }
    }

    #[test]
    fn presets_are_valid() {
        for config in [
            AppConfig::default(),
            AppConfig::small(),
            AppConfig::medium(),
            AppConfig::large(),
        ] {
            assert_eq!(config.validate(), Ok(()), "{config:?}");
        }
    }

    #[test]
    fn rejects_an_empty_range_and_a_start_before_the_margin() {
        for (start_m, end_m) in [(0.3, 0.3), (0.01, 0.5)] {
            let config = AppConfig {
                start_m,
                end_m,
                ..AppConfig::default()
            };
            assert_eq!(config.validate(), Err(TankLevelError::Range), "{start_m}");
            assert_eq!(App::new(config).err(), Some(TankLevelError::Range));
        }
    }

    #[test]
    fn level_tracking_switches_ranges() {
        let config = AppConfig {
            start_m: 0.1,
            end_m: 4.0,
            level_tracking_active: true,
            median_filter_length: 2,
            ..AppConfig::default()
        };
        let mut app = App::new(config).unwrap();

        assert!(app.process(&detection(Some(1.0))).is_none());
        let result = app.process(&detection(Some(1.0))).unwrap();
        assert_eq!(result.peak_status, LevelStatus::InRange);
        assert_eq!(app.range_mode(), RangeMode::PartialRange);
        let partial = result.next_detector_config.unwrap();
        assert!((partial.start_m - 0.5).abs() < 1e-12);
        assert!((partial.end_m - 1.5).abs() < 1e-12);
        assert_eq!(app.detector_config(), &partial);

        app.process(&detection(None));
        let result = app.process(&detection(None)).unwrap();
        assert_eq!(result.peak_status, LevelStatus::NoDetection);
        assert_eq!(app.range_mode(), RangeMode::FullRange);
        assert_eq!(app.detector_config(), &config_full());
    }

    /// Returns the full range detector config of the tracking test.
    fn config_full() -> distance::DetectorConfig {
        AppConfig {
            start_m: 0.1,
            end_m: 4.0,
            level_tracking_active: true,
            median_filter_length: 2,
            ..AppConfig::default()
        }
        .detector_config()
    }
}
