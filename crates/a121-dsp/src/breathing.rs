//! Breathing: breathing rate of a person from the phase of the chest motion.
//!
//! Port of `acconeer.exptool.a121.algo.breathing` (Clear BSD, Copyright Acconeer AB).
//!
//! The [`Processor`] runs the [`Presence`] detector on every frame. It finds the distance
//! of the person from the presence distance, then analyzes a few points around it. The
//! rate estimator removes the static part of each point with a low-pass filter, unwraps
//! the phase, band-pass filters it to the breathing band, and finds the peak of the
//! amplitude-weighted spectrum of the last `time_series_length_s` seconds.
//!
//! ```mermaid
//! stateDiagram-v2
//!     [*] --> NoPresenceDetected
//!     NoPresenceDetected --> IntraPresenceDetected: fast motion
//!     NoPresenceDetected --> DetermineDistanceEstimate: presence
//!     IntraPresenceDetected --> DetermineDistanceEstimate: fast motion stops
//!     DetermineDistanceEstimate --> EstimateBreathingRate: distance stable for the duration
//!     EstimateBreathingRate --> DetermineDistanceEstimate: distance moves
//!     EstimateBreathingRate --> NoPresenceDetected: no presence
//!     EstimateBreathingRate --> IntraPresenceDetected: fast motion
//! ```

mod butter;
mod rate;

use core::fmt;

use a121::{Frame, Profile, SensorConfig};

use crate::algo::{
    APPROX_BASE_STEP_LENGTH_M, envelope_fwhm_m, exponential_smoothing_coefficient, trunc_to_i64,
};
use crate::prelude::*;
use crate::presence::{Presence, PresenceConfig, PresenceError, PresenceResult};

pub use rate::BreathingResult;

/// Step lengths that the application chooses from, ascending.
const VALID_STEP_LENGTHS: [u16; 7] = [1, 2, 4, 6, 8, 12, 24];

/// An error of the breathing application.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BreathingError {
    /// The frame rate is not set, not positive or not finite.
    FrameRate,
    /// The breathing rates are not in `0 < lowest < highest < frame_rate / 2`, or the time
    /// series is shorter than 1 frame.
    BreathingBand,
    /// The end of the range is before the start, or the range does not fit the sensor.
    Range,
    /// The frame has another number of points than the config.
    FrameLayout,
    /// The presence detector rejects the config or the frame.
    Presence(PresenceError),
}

impl fmt::Display for BreathingError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::FrameRate => f.write_str("frame rate must be set, positive and finite"),
            Self::BreathingBand => f.write_str(
                "breathing rates must be 0 < lowest < highest < frame rate / 2 and the time series at least 1 frame",
            ),
            Self::Range => f.write_str("range must not end before the start"),
            Self::FrameLayout => f.write_str("frame has another number of points"),
            Self::Presence(error) => write!(f, "presence: {error}"),
        }
    }
}

impl core::error::Error for BreathingError {}

impl From<PresenceError> for BreathingError {
    fn from(error: PresenceError) -> Self {
        Self::Presence(error)
    }
}

/// State of the breathing application.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub enum AppState {
    /// No frame processed yet.
    #[default]
    Init,
    /// No presence detected.
    NoPresenceDetected,
    /// Fast motion detected. The application waits for it to stop.
    IntraPresenceDetected,
    /// The application finds the distance of the person from the presence distance.
    DetermineDistanceEstimate,
    /// The application estimates the breathing rate.
    EstimateBreathingRate,
}

/// Configuration of the breathing rate estimator.
///
/// The defaults are the defaults of the Acconeer breathing processor.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct BreathingConfig {
    /// Lowest expected breathing rate, in breaths per minute.
    pub lowest_breathing_rate: f64,
    /// Highest expected breathing rate, in breaths per minute.
    pub highest_breathing_rate: f64,
    /// Length of the analyzed time series, in seconds.
    pub time_series_length_s: f64,
}

impl Default for BreathingConfig {
    fn default() -> Self {
        Self {
            lowest_breathing_rate: 6.0,
            highest_breathing_rate: 60.0,
            time_series_length_s: 20.0,
        }
    }
}

/// Configuration of the breathing processor.
///
/// The defaults are the defaults of the Acconeer breathing application.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct ProcessorConfig {
    /// Number of points to analyze, centered on the presence distance.
    pub num_distances_to_analyze: usize,
    /// Time that the presence distance must stay stable, in seconds.
    pub distance_determination_duration_s: f64,
    /// Finds the distance with the presence detector. Without it, the processor analyzes
    /// all points.
    pub use_presence_processor: bool,
    /// Configuration of the rate estimator.
    pub breathing: BreathingConfig,
    /// Configuration of the presence detector. The intra threshold is 4 by default.
    pub presence: PresenceConfig,
}

impl Default for ProcessorConfig {
    fn default() -> Self {
        Self {
            num_distances_to_analyze: 3,
            distance_determination_duration_s: 5.0,
            use_presence_processor: true,
            breathing: BreathingConfig::default(),
            presence: PresenceConfig {
                intra_detection_threshold: 4.0,
                ..PresenceConfig::default()
            },
        }
    }
}

/// Configuration of the breathing application: the range, the sensor settings and the
/// processor.
///
/// The defaults are the defaults of the Acconeer breathing reference application.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct AppConfig {
    /// Start of the range, in meters.
    pub start_m: f64,
    /// End of the range, in meters.
    pub end_m: f64,
    /// HWAAS.
    pub hwaas: u16,
    /// Profile.
    pub profile: Profile,
    /// Frame rate, in hertz.
    pub frame_rate: f32,
    /// Sweeps per frame.
    pub sweeps_per_frame: u16,
    /// Configuration of the processor.
    pub processor: ProcessorConfig,
}

impl Default for AppConfig {
    fn default() -> Self {
        Self {
            start_m: 0.3,
            end_m: 1.5,
            hwaas: 32,
            profile: Profile::Profile3,
            frame_rate: 20.0,
            sweeps_per_frame: 16,
            processor: ProcessorConfig::default(),
        }
    }
}

impl AppConfig {
    /// Returns the preset for a sitting person: range to 1.5 m, intra threshold 6.
    #[must_use]
    pub fn sitting() -> Self {
        Self::preset(1.5, 6.0)
    }

    /// Returns the preset for an infant: range to 1.0 m, intra threshold 4.
    #[must_use]
    pub fn infant() -> Self {
        Self::preset(1.0, 4.0)
    }

    /// Returns the default config with another range end and intra threshold.
    fn preset(end_m: f64, intra_detection_threshold: f32) -> Self {
        let mut config = Self {
            end_m,
            ..Self::default()
        };
        config.processor.presence = PresenceConfig {
            intra_detection_threshold,
            ..PresenceConfig::default()
        };

        config
    }

    /// Returns the sensor config of the application.
    ///
    /// The step length is about half the pulse width. The points cover the range.
    ///
    /// # Errors
    ///
    /// Returns [`BreathingError::Range`] if the range ends before the start or does not fit
    /// the sensor.
    pub fn sensor_config(&self) -> Result<SensorConfig, BreathingError> {
        if self.end_m < self.start_m {
            return Err(BreathingError::Range);
        }

        let step_length = step_length(self.profile);
        let start_point = trunc_to_i64(py_floordiv(self.start_m, APPROX_BASE_STEP_LENGTH_M));
        let span =
            (self.end_m - self.start_m) / (f64::from(step_length) * APPROX_BASE_STEP_LENGTH_M);
        let num_points = trunc_to_i64(span.ceil() + 1.0);

        let mut config = SensorConfig {
            sweeps_per_frame: self.sweeps_per_frame,
            frame_rate: Some(self.frame_rate),
            ..SensorConfig::default()
        };
        let subsweep = &mut config.subsweeps[0];
        subsweep.start_point = i32::try_from(start_point).map_err(|_| BreathingError::Range)?;
        subsweep.num_points = u16::try_from(num_points).map_err(|_| BreathingError::Range)?;
        subsweep.step_length = step_length;
        subsweep.hwaas = self.hwaas;
        subsweep.profile = self.profile;

        Ok(config)
    }
}

/// Returns the step length for a profile: the valid step length at or below half the
/// pulse width, or a multiple of 24.
fn step_length(profile: Profile) -> u16 {
    let half_fwhm = trunc_to_i64(envelope_fwhm_m(profile) / APPROX_BASE_STEP_LENGTH_M / 2.0);
    let largest = i64::from(VALID_STEP_LENGTHS[VALID_STEP_LENGTHS.len() - 1]);

    if half_fwhm < largest {
        VALID_STEP_LENGTHS
            .into_iter()
            .rev()
            .find(|&s| i64::from(s) <= half_fwhm)
            .unwrap_or(VALID_STEP_LENGTHS[0])
    } else {
        u16::try_from(half_fwhm / largest * largest).unwrap_or(u16::MAX)
    }
}

/// Returns `a // b` for floats, as Python computes it from `fmod`.
fn py_floordiv(a: f64, b: f64) -> f64 {
    let modulo = a % b;
    let mut div = (a - modulo) / b;

    if modulo != 0.0 && (b < 0.0) != (modulo < 0.0) {
        div -= 1.0;
    }

    let floor = div.floor();

    if div - floor > 0.5 {
        floor + 1.0
    } else {
        floor
    }
}

/// Output of one frame.
#[derive(Debug, Clone, PartialEq)]
pub struct ProcessorResult {
    /// State of the application after this frame.
    pub app_state: AppState,
    /// The analyzed point range `start..end`, while the rate is estimated.
    pub distances_being_analyzed: Option<(usize, usize)>,
    /// Result of the presence detector.
    pub presence: PresenceResult,
    /// Result of the rate estimator, while the rate is estimated.
    pub breathing: Option<BreathingResult>,
}

/// The breathing processor. Feed it every frame in order.
#[derive(Debug, Clone)]
pub struct Processor {
    /// The presence detector.
    presence: Presence,
    /// The rate estimator.
    breathing: rate::RateEstimator,
    /// Configuration.
    config: ProcessorConfig,
    /// Point numbers of the sweep, in base points.
    points: Vec<i64>,
    /// Distance between base points, in meters.
    base_step_length_m: f64,
    /// Largest distance move, in meters, that keeps the base distance: twice the pulse
    /// width.
    presence_threshold_m: f64,
    /// Frames that the presence distance must stay stable.
    distance_determination_frames: f64,
    /// Smoothing coefficient of the presence distance.
    sf: f64,
    /// Smoothed presence distance, in meters. `None` before the first frame.
    presence_distance: Option<f64>,
    /// Frames in the distance determination state.
    distance_determination_counter: u32,
    /// Current state.
    app_state: AppState,
    /// State of the previous frame.
    prev_app_state: AppState,
    /// Distance of the person, in meters, once it is stable.
    base_presence_distance: Option<f64>,
}

impl Processor {
    /// Creates a processor for a sensor config with one subsweep and a frame rate.
    ///
    /// `base_step_length_m` is the distance between base points, in meters, as the
    /// session metadata gives it.
    ///
    /// # Errors
    ///
    /// Returns [`BreathingError::FrameRate`] without a valid frame rate,
    /// [`BreathingError::BreathingBand`] for an invalid breathing config and
    /// [`BreathingError::Presence`] if the presence detector rejects the config.
    pub fn new(
        sensor_config: &SensorConfig,
        base_step_length_m: f64,
        config: ProcessorConfig,
    ) -> Result<Self, BreathingError> {
        let frame_rate = sensor_config
            .frame_rate
            .filter(|rate| rate.is_finite() && *rate > 0.0)
            .ok_or(BreathingError::FrameRate)?;
        let fs = f64::from(frame_rate);
        let subsweep = &sensor_config.subsweeps[0];
        let points: Vec<i64> = (0..i64::from(subsweep.num_points))
            .map(|i| i64::from(subsweep.start_point) + i * i64::from(subsweep.step_length))
            .collect();
        let distances_m = points
            .iter()
            .map(|&p| to_f32(point_to_f64(p) * base_step_length_m))
            .collect();

        Ok(Self {
            presence: Presence::new(config.presence, frame_rate, distances_m)?,
            breathing: rate::RateEstimator::new(&config.breathing, fs, points.len())?,
            presence_threshold_m: envelope_fwhm_m(subsweep.profile) * 2.0,
            distance_determination_frames: config.distance_determination_duration_s * fs,
            sf: exponential_smoothing_coefficient(
                fs,
                config.distance_determination_duration_s / 4.0,
            ),
            config,
            points,
            base_step_length_m,
            presence_distance: None,
            distance_determination_counter: 0,
            app_state: AppState::Init,
            prev_app_state: AppState::Init,
            base_presence_distance: None,
        })
    }

    /// Returns the frequency of each spectrum bin, in hertz.
    #[must_use]
    pub fn frequencies(&self) -> &[f64] {
        self.breathing.frequencies()
    }

    /// Processes one frame.
    ///
    /// # Errors
    ///
    /// Returns [`BreathingError::FrameLayout`] if the frame has another number of points,
    /// and [`BreathingError::Presence`] if the presence detector rejects the frame.
    pub fn process(&mut self, frame: &Frame<'_>) -> Result<ProcessorResult, BreathingError> {
        if frame.sweep_len() != self.points.len() {
            return Err(BreathingError::FrameLayout);
        }

        let presence = self.presence.process(frame)?;
        self.determine_app_state(&presence);
        self.update_presence_distance(f64::from(presence.presence_distance_m));

        let mut result = ProcessorResult {
            app_state: self.app_state,
            distances_being_analyzed: None,
            presence,
            breathing: None,
        };
        self.act(frame, &mut result);
        self.prev_app_state = self.app_state;

        Ok(result)
    }

    /// Selects the next state from the presence result.
    fn determine_app_state(&mut self, presence: &PresenceResult) {
        let use_presence = self.config.use_presence_processor;

        if !presence.presence_detected {
            self.app_state = AppState::NoPresenceDetected;
        } else if self.config.presence.intra_detection_threshold < presence.intra_presence_score {
            self.app_state = AppState::IntraPresenceDetected;
        } else if self.base_presence_distance.is_none() && use_presence {
            self.app_state = AppState::DetermineDistanceEstimate;
        } else if !use_presence
            || self.distance_determination_frames <= f64::from(self.distance_determination_counter)
        {
            self.app_state = AppState::EstimateBreathingRate;
        }
    }

    /// Smooths the presence distance and forgets the base distance if the person moved.
    fn update_presence_distance(&mut self, presence_distance_m: f64) {
        let previous = *self.presence_distance.get_or_insert(presence_distance_m);
        let smoothed = previous * self.sf + presence_distance_m * (1.0 - self.sf);
        self.presence_distance = Some(smoothed);

        if self
            .base_presence_distance
            .is_some_and(|base| self.presence_threshold_m < (base - smoothed).abs())
        {
            self.base_presence_distance = None;
        }
    }

    /// Runs the action of the current state.
    fn act(&mut self, frame: &Frame<'_>, result: &mut ProcessorResult) {
        match self.app_state {
            AppState::Init => {}
            AppState::NoPresenceDetected | AppState::IntraPresenceDetected => {
                self.base_presence_distance = None;
            }
            AppState::DetermineDistanceEstimate => {
                if self.app_state == self.prev_app_state {
                    self.distance_determination_counter =
                        self.distance_determination_counter.saturating_add(1);
                    self.base_presence_distance = self.presence_distance;
                } else {
                    self.distance_determination_counter = 0;
                }
            }
            AppState::EstimateBreathingRate => {
                if self.app_state != self.prev_app_state {
                    let (start, end) = self.analyzed_range();
                    self.breathing.reinitialize(start, end);
                }

                result.distances_being_analyzed = Some(self.breathing.range());
                result.breathing = Some(self.breathing.process(frame));
            }
        }
    }

    /// Returns the point range to analyze: around the base distance, or all points.
    fn analyzed_range(&self) -> (usize, usize) {
        let num_points = self.points.len();

        let Some(base) = self
            .base_presence_distance
            .filter(|_| self.config.use_presence_processor)
        else {
            return (0, num_points);
        };

        let half_width = self.config.num_distances_to_analyze / 2;
        let center = self.closest_point(base);

        (
            center.saturating_sub(half_width),
            (center + half_width + 1).min(num_points),
        )
    }

    /// Returns the index of the first point closest to a distance in meters.
    fn closest_point(&self, distance_m: f64) -> usize {
        let center = trunc_to_i64(distance_m / self.base_step_length_m);

        self.points
            .iter()
            .enumerate()
            .min_by_key(|&(i, &p)| ((p - center).unsigned_abs(), i))
            .map_or(0, |(i, _)| i)
    }
}

/// Converts a point number to `f64`.
#[expect(
    clippy::cast_precision_loss,
    reason = "point numbers stay far below 2^53, which is exact in f64"
)]
fn point_to_f64(point: i64) -> f64 {
    point as f64
}

/// Rounds a distance in meters to `f32`.
#[expect(
    clippy::cast_possible_truncation,
    reason = "sensor distances are a few meters; f32 keeps them to about 1e-7 m"
)]
fn to_f32(value: f64) -> f32 {
    value as f32
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn step_lengths_match_python() {
        assert_eq!(step_length(Profile::Profile1), 8);
        assert_eq!(step_length(Profile::Profile2), 12);
        assert_eq!(step_length(Profile::Profile3), 24);
        assert_eq!(step_length(Profile::Profile5), 48);
    }

    #[test]
    fn floordiv_matches_python() {
        // 0.3 // 0.0025 == 119.0 in Python, although 0.3 / 0.0025 rounds to 120.
        assert!((py_floordiv(0.3, 0.0025) - 119.0).abs() < 1e-12);
        assert!((py_floordiv(7.0, 2.0) - 3.0).abs() < 1e-12);
    }

    #[test]
    fn default_sensor_config_is_valid() {
        let config = AppConfig::default().sensor_config().unwrap();
        assert_eq!(config.validate(), Ok(()));
    }
}
