//! Distance detector: distances and strengths of the reflectors in a range.
//!
//! Port of `acconeer.exptool.a121.algo.distance` (Clear BSD, Copyright Acconeer AB).
//!
//! The detector splits the range into parts with different profiles, so that each part is
//! free of direct leakage and has the best SNR ([`translation`]). Each part has a
//! [`Processor`] that filters the mean sweep with a matched filter, compares its envelope
//! with a threshold and interpolates the peaks. The [`Aggregator`] merges the peaks of all
//! parts and sorts them.
//!
//! The detector does not talk to a sensor. [`Detector`] returns the session configs to
//! measure, takes the frames of the calibration steps and then the frames of the
//! measurement.
//!
//! ```mermaid
//! flowchart LR
//!     Config[DetectorConfig] --> Translation
//!     Translation --> Session[SessionConfig]
//!     Translation --> Specs[processor specs]
//!     Frames --> Calibration --> Context[DetectorContext]
//!     Specs --> Processors
//!     Context --> Processors
//!     Frames --> Processors
//!     Processors --> Aggregator[merge and sort peaks]
//!     Aggregator --> Result[distances, strengths]
//! ```

pub mod aggregator;
pub mod calibration;
pub mod detector;
pub mod processor;
pub mod translation;

use core::fmt;

pub use aggregator::{Aggregator, AggregatorResult, GroupFrame};
pub use calibration::{DetectorContext, SensorContext};
pub use detector::{Detector, DetectorResult, RecordedThresholdRecorder};
pub use processor::{
    MeasurementType, Processor, ProcessorConfig, ProcessorContext, ProcessorMode, ProcessorOutput,
    ProcessorResult, ThresholdMethod,
};
pub use translation::ProcessorSpec;

use crate::algo::{PeakSortingMethod, ReflectorShape};

/// Closest start of the range, in meters.
pub const MIN_DIST_M: f64 = 0.0;

/// Farthest end of the range, in meters.
pub const MAX_DIST_M: f64 = 23.0;

/// Configuration of the distance detector.
///
/// The defaults are the defaults of the Acconeer distance detector.
#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct DetectorConfig {
    /// Start of the range, in meters. Must be [`MIN_DIST_M`] or more.
    pub start_m: f64,
    /// End of the range, in meters. Must be [`MAX_DIST_M`] or less, and not before `start_m`.
    pub end_m: f64,
    /// Upper limit of the step length, in base points. `None` lets the profile decide.
    ///
    /// The step length is rounded down to a divisor or a multiple of 24. Must be 1 or more.
    pub max_step_length: Option<u16>,
    /// Highest profile to use. Higher profiles give more SNR and less distance resolution.
    pub max_profile: a121::Profile,
    /// Measures closer than about 10 cm by subtracting the calibrated direct leakage.
    ///
    /// The calibration needs free space in front of the sensor.
    pub close_range_leakage_cancellation: bool,
    /// Signal quality in dB. A higher quality sets more HWAAS: better SNR, more power.
    pub signal_quality: f64,
    /// How the threshold is made.
    pub threshold_method: ThresholdMethod,
    /// Order of the detected distances.
    pub peak_sorting_method: PeakSortingMethod,
    /// Reflector shape for the strength and the HWAAS.
    pub reflector_shape: ReflectorShape,
    /// Number of frames of the recorded threshold calibration.
    pub num_frames_in_recorded_threshold: u16,
    /// Amplitude of [`ThresholdMethod::FixedAmplitude`].
    pub fixed_threshold_value: f64,
    /// Strength in dB of [`ThresholdMethod::FixedStrength`].
    pub fixed_strength_threshold_value: f64,
    /// Sensitivity from 0 to 1. A higher sensitivity lowers the CFAR and recorded thresholds.
    pub threshold_sensitivity: f64,
    /// Update rate of the session, in hertz. `None` measures as fast as possible.
    pub update_rate: Option<f32>,
}

impl Default for DetectorConfig {
    fn default() -> Self {
        Self {
            start_m: 0.25,
            end_m: 3.0,
            max_step_length: None,
            max_profile: a121::Profile::Profile5,
            close_range_leakage_cancellation: false,
            signal_quality: 15.0,
            threshold_method: ThresholdMethod::Cfar,
            peak_sorting_method: PeakSortingMethod::Strongest,
            reflector_shape: ReflectorShape::Generic,
            num_frames_in_recorded_threshold: 100,
            fixed_threshold_value: processor::DEFAULT_FIXED_AMPLITUDE_THRESHOLD,
            fixed_strength_threshold_value: processor::DEFAULT_FIXED_STRENGTH_THRESHOLD,
            threshold_sensitivity: processor::DEFAULT_THRESHOLD_SENSITIVITY,
            update_rate: Some(50.0),
        }
    }
}

impl DetectorConfig {
    /// Checks the range, the step length limit, the signal quality and the sensitivity.
    ///
    /// # Errors
    ///
    /// Returns [`DistanceError::Range`], [`DistanceError::StepLength`],
    /// [`DistanceError::SignalQuality`] or [`DistanceError::Sensitivity`].
    pub fn validate(&self) -> Result<(), DistanceError> {
        let range_ok = self.start_m.is_finite()
            && self.end_m.is_finite()
            && self.start_m >= MIN_DIST_M
            && self.end_m <= MAX_DIST_M
            && self.start_m <= self.end_m;

        if !range_ok {
            return Err(DistanceError::Range);
        }

        if self.max_step_length == Some(0) {
            return Err(DistanceError::StepLength);
        }

        if !self.signal_quality.is_finite() {
            return Err(DistanceError::SignalQuality);
        }

        if !(0.0..=1.0).contains(&self.threshold_sensitivity) {
            return Err(DistanceError::Sensitivity);
        }

        Ok(())
    }
}

/// An error of the distance detector.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DistanceError {
    /// The range is not finite, starts before 0 m, ends after 23 m or ends before it starts.
    Range,
    /// The step length limit is 0.
    StepLength,
    /// The signal quality is not finite.
    SignalQuality,
    /// The threshold sensitivity is not in `0..=1`.
    Sensitivity,
    /// No PRF reaches the end of the range.
    NoPrf,
    /// A session needs more groups or sensors than [`a121::SessionConfig`] holds.
    SessionCapacity,
    /// The subsweeps of a processor do not exist, differ in profile or step length, have
    /// gaps, or lack phase enhancement.
    Subsweeps,
    /// The distance filter has no valid cutoff for the profile and step length.
    Filter,
    /// The subsweeps have too few points for the distance filter and its margins.
    TooFewPoints,
    /// The frame does not match the sensor config.
    FrameLayout,
    /// The processor context lacks a calibration value that the config needs.
    MissingContext,
    /// The context was calibrated with another session config.
    ConfigMismatch,
    /// The detector has no context for a sensor.
    UnknownSensor,
    /// The measurement has another number of groups than the session.
    GroupCount,
}

impl fmt::Display for DistanceError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Range => "range must be finite, within 0 m to 23 m, and end after its start",
            Self::StepLength => "step length limit must be 1 or more",
            Self::SignalQuality => "signal quality must be finite",
            Self::Sensitivity => "threshold sensitivity must be from 0 to 1",
            Self::NoPrf => "no PRF reaches the end of the range",
            Self::SessionCapacity => "too many groups or sensors for one session",
            Self::Subsweeps => "processor subsweeps are not valid",
            Self::Filter => "distance filter has no valid cutoff",
            Self::TooFewPoints => "subsweeps have too few points for the distance filter",
            Self::FrameLayout => "frame does not match the sensor config",
            Self::MissingContext => "processor context lacks a calibration value",
            Self::ConfigMismatch => "context was calibrated with another session config",
            Self::UnknownSensor => "no context for this sensor",
            Self::GroupCount => "measurement has another number of groups than the session",
        })
    }
}

impl core::error::Error for DistanceError {}
